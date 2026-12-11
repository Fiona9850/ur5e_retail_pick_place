"""Suction gripper driver (ROS 2 side of the simulated vacuum gripper).

Service  /gripper/set_suction  (ur5e_retail_interfaces/srv/SetSuction)
Topic    /gripper/held_item    (std_msgs/String, latched: "" when empty)

How "suction" works in simulation:
  * Gazebo has one DetachableJoint per item (see suction_gripper.xacro). Publishing
    std_msgs/Empty on /suction/<item>/attach (bridged to Gazebo) glues the item to the cup,
    /suction/<item>/detach releases it. Gazebo reports the result on /suction/<item>/state.
  * Like a real vacuum cup, it only grips an item that touches the cup: the node takes the
    true item poses from Gazebo (gz-transport, /world/<world>/pose/info) and the cup position from TF
    (world -> suction_tcp), and refuses if the item's surface is more than max_gap away.
    The poses are read only when suction is switched on.
"""
import threading
import time
from typing import Dict, Optional

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener

from ur5e_retail_gazebo.scene import load_scene
from ur5e_retail_interfaces.srv import SetSuction


def quat_to_matrix(x, y, z, w) -> np.ndarray:
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class GripperNode(Node):
    def __init__(self):
        super().__init__('suction_gripper')
        self.declare_parameter('scene_file', '')
        self.declare_parameter('tcp_frame', 'suction_tcp')
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('max_gap', 0.02)          # cup face to item surface [m]
        self.declare_parameter('check_contact', True)
        self.declare_parameter('confirm_timeout', 3.0)   # wait for Gazebo's state reply [s]
        scene = load_scene(self.get_parameter('scene_file').value or None)
        # half extents of each item in its own frame (x, y, z)
        self.half = {}
        for it in scene.items:
            if it.shape == 'box':
                self.half[it.name] = np.array(it.dims) / 2.0
            else:
                r, length = it.dims
                self.half[it.name] = np.array([r, r, length / 2.0])

        self.tcp_frame = self.get_parameter('tcp_frame').value
        self.world = self.get_parameter('world_frame').value

        cb = ReentrantCallbackGroup()
        self.attach_pub = {n: self.create_publisher(Empty, f'/suction/{n}/attach', 10) for n in self.half}
        self.detach_pub = {n: self.create_publisher(Empty, f'/suction/{n}/detach', 10) for n in self.half}
        self.gz_state: Dict[str, str] = {}
        for n in self.half:
            self.create_subscription(String, f'/suction/{n}/state',
                                     lambda m, n=n: self.gz_state.__setitem__(n, m.data), 10,
                                     callback_group=cb)
        # True item poses straight from Gazebo (gz-transport). The ROS bridge would drop the
        # entity names from gz.msgs.Pose_V, and we need to know which pose belongs to which item.
        # Gazebo sends this topic at every physics step (~1 kHz), so we only listen to it for
        # a moment when suction is switched on (listening all the time cost a third of a CPU).
        self.item_poses: Dict[str, tuple] = {}
        self.poses_ready = threading.Event()
        world = self.declare_parameter('world_name', 'retail_store').value
        self.pose_topic = f'/world/{world}/pose/info'
        self.gz_node = GzNode()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.held_pub = self.create_publisher(String, '/gripper/held_item', latched)
        self.held: Optional[str] = None
        self.lock = threading.Lock()
        self.publish_held()
        self.create_service(SetSuction, '/gripper/set_suction', self.on_set,
                            callback_group=MutuallyExclusiveCallbackGroup())
        # Gazebo's DetachableJoint ATTACHES its item as soon as the robot spawns (there is no
        # "start detached" option), so all items would hang on the cup. Keep releasing every
        # item we do not hold during start-up, until the first suction command arrives.
        self.startup_release_until = time.time() + self.declare_parameter(
            'startup_release_time', 120.0).value
        self.create_timer(0.5, self.startup_release, callback_group=cb)
        self.get_logger().info(f'suction gripper ready, items: {sorted(self.half)}')

    # ------------------------------------------------------------------ inputs
    def on_gz_poses(self, msg):
        """gz.msgs.Pose_V of the whole world; item models are direct children of the world."""
        if self.poses_ready.is_set():
            return
        poses = {}
        for p in msg.pose:
            if p.name in self.half:
                q = p.orientation
                poses[p.name] = (np.array([p.position.x, p.position.y, p.position.z]),
                                 quat_to_matrix(q.x, q.y, q.z, q.w))
        if poses:
            self.item_poses = poses
            self.poses_ready.set()

    def read_item_poses(self, timeout: float = 3.0) -> bool:
        """Listen to Gazebo until one pose message with the items arrives."""
        self.poses_ready.clear()
        self.gz_node.subscribe(Pose_V, self.pose_topic, self.on_gz_poses)
        ok = self.poses_ready.wait(timeout)
        self.gz_node.unsubscribe(self.pose_topic)
        return ok

    def tcp_position(self, timeout: float = 3.0) -> np.ndarray:
        """Cup position from TF. We listen to /tf only now (it changes hundreds of times per
        second while the arm moves, which costs a lot of CPU in a Python node)."""
        buffer = Buffer()
        listener = TransformListener(buffer, self)
        try:
            end = time.time() + timeout
            while time.time() < end:
                if buffer.can_transform(self.world, self.tcp_frame, Time()):
                    t = buffer.lookup_transform(self.world, self.tcp_frame, Time()).transform
                    return np.array([t.translation.x, t.translation.y, t.translation.z])
                time.sleep(0.05)
            raise RuntimeError(f'no transform {self.world} -> {self.tcp_frame}')
        finally:
            listener.unregister()

    def gap_to(self, name: str, p: np.ndarray) -> float:
        """Distance from point p to the surface of item `name` (0 if inside)."""
        centre, R = self.item_poses[name]
        local = R.T @ (p - centre)
        outside = np.maximum(np.abs(local) - self.half[name], 0.0)
        return float(np.linalg.norm(outside))

    def publish_held(self):
        self.held_pub.publish(String(data=self.held or ''))

    # ------------------------------------------------------------------ actions
    def wait_state(self, name: str, wanted: str) -> bool:
        end = time.time() + self.get_parameter('confirm_timeout').value
        while time.time() < end:
            if self.gz_state.get(name) == wanted:
                return True
            time.sleep(0.05)
        return False

    def grip(self, req, res):
        max_gap = self.get_parameter('max_gap').value
        if self.held:
            res.success, res.message = False, f'already holding {self.held}'
            return res
        target = req.item or None
        if self.get_parameter('check_contact').value:
            if not self.read_item_poses():
                res.success, res.message = False, 'no item poses from Gazebo'
                return res
            try:
                p = self.tcp_position()
            except Exception as e:  # TF not available
                res.success, res.message = False, f'no TF for {self.tcp_frame}: {e}'
                return res
            gaps = {n: self.gap_to(n, p) for n in self.item_poses}
            if target is None:
                target = min(gaps, key=gaps.get)
            if target not in gaps:
                res.success, res.message = False, f'unknown item "{target}"'
                return res
            if gaps[target] > max_gap:
                res.success = False
                res.message = (f'{target} is {gaps[target] * 1000:.0f} mm from the cup '
                               f'(max {max_gap * 1000:.0f} mm): no suction contact')
                return res
        elif target is None or target not in self.half:
            res.success, res.message = False, 'item name needed when check_contact is false'
            return res

        self.gz_state.pop(target, None)
        self.attach_pub[target].publish(Empty())
        confirmed = self.wait_state(target, 'attached')
        self.held = target
        self.publish_held()
        res.success = True
        res.message = f'holding {target}' + ('' if confirmed else ' (no confirmation from Gazebo)')
        return res

    def release(self, res):
        if not self.held:
            res.success, res.message = True, 'nothing held'
            return res
        name = self.held
        self.gz_state.pop(name, None)
        self.detach_pub[name].publish(Empty())
        confirmed = self.wait_state(name, 'detached')
        self.held = None
        self.publish_held()
        res.success = True
        res.message = f'released {name}' + ('' if confirmed else ' (no confirmation from Gazebo)')
        return res

    def on_set(self, req, res):
        self.startup_release_until = 0.0   # from now on, only commanded attach/detach
        with self.lock:
            res = self.grip(req, res) if req.enable else self.release(res)
            res.held_item = self.held or ''
        log = self.get_logger().info if res.success else self.get_logger().warn
        log(f'suction {"ON" if req.enable else "OFF"}: {res.message}')
        return res

    def startup_release(self):
        if time.time() > self.startup_release_until:
            return
        with self.lock:
            for name, pub in self.detach_pub.items():
                if name != self.held:
                    pub.publish(Empty())


def main():
    rclpy.init()
    node = GripperNode()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

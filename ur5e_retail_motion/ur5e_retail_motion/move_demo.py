"""Milestone-1 demo: MoveIt autonomously plans to goals derived from the shelf layout.

For each item: move to a pre-grasp pose in front of it (tool pointing into the shelf),
approach in a straight line, retreat, then visit the tote and return to "ready".
No gripper yet, so the tool stops short of the item.

    ros2 run ur5e_retail_motion move_demo
    ros2 run ur5e_retail_motion move_demo --ros-args -p items:="['red_can']"
"""
import rclpy
from rclpy.node import Node

from ur5e_retail_gazebo.scene import load_scene
from ur5e_retail_motion.moveit_client import (TOOL_DOWN, TOOL_FORWARD, MoveItClient,
                                              MoveItError, make_pose)


class MoveDemo(Node):
    def __init__(self):
        super().__init__('move_demo')
        self.declare_parameter('scene_file', '')
        self.declare_parameter('items', [''])
        self.declare_parameter('tool_length', 0.10)   # future gripper length beyond tool0 [m]
        self.declare_parameter('standoff', 0.08)      # pre-grasp distance in front of item [m]
        self.declare_parameter('approach_gap', 0.02)  # how close the approach gets [m]

    def run(self) -> bool:
        scene = load_scene(self.get_parameter('scene_file').value or None)
        wanted = [n for n in self.get_parameter('items').value if n]
        items = [scene.item(n) for n in wanted] if wanted else scene.items
        tool = self.get_parameter('tool_length').value
        standoff = self.get_parameter('standoff').value
        gap = self.get_parameter('approach_gap').value

        moveit = MoveItClient(self)
        moveit.wait_ready()
        ok = True
        try:
            moveit.move_to_named('ready')
            for it in items:
                x_touch = it.front_x - tool
                pre = make_pose((x_touch - standoff, it.xyz[1], it.xyz[2]), TOOL_FORWARD)
                near = make_pose((x_touch - gap, it.xyz[1], it.xyz[2]), TOOL_FORWARD)
                self.get_logger().info(f'[{it.name}] pre-grasp at x={pre.position.x:.3f} '
                                       f'y={pre.position.y:.3f} z={pre.position.z:.3f}')
                moveit.move_to_pose(pre)
                self.get_logger().info(f'[{it.name}] straight-line approach')
                moveit.move_linear([near])
                moveit.move_linear([pre])
            dx, dy, dz = scene.drop_xyz
            self.get_logger().info('moving over the tote')
            moveit.move_to_pose(make_pose((dx, dy, dz + 0.12 + tool + 0.10), TOOL_DOWN))
            moveit.move_to_named('ready')
            self.get_logger().info('demo finished OK')
        except MoveItError as e:
            self.get_logger().error(str(e))
            ok = False
        return ok


def main():
    rclpy.init()
    node = MoveDemo()
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()

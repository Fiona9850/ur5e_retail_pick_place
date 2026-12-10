"""Perception node: finds shelf items in the RGB-D camera and returns their 6D grasp poses.

Service  /perception/locate_items   (ur5e_retail_interfaces/srv/LocateItems)
Topics   /perception/detections     (ur5e_retail_interfaces/msg/DetectedItemArray)
         /perception/debug_image    (sensor_msgs/Image, boxes + labels)
         /perception/markers        (visualization_msgs/MarkerArray, for RViz)
"""
import copy
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import Vector3
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from ur5e_retail_gazebo.scene import load_scene
from ur5e_retail_interfaces.msg import DetectedItem, DetectedItemArray
from ur5e_retail_interfaces.srv import LocateItems

from .camera_input import CameraInput
from .detector import ItemDetector, draw_detections


def default_model_path() -> str:
    return os.path.join(get_package_share_directory('ur5e_retail_perception'),
                        'models', 'item_classifier.joblib')


class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception')
        p = self.declare_parameter
        p('scene_file', '')
        p('model_path', '')
        p('image_topic', '/shelf_camera/image')
        p('depth_topic', '/shelf_camera/depth_image')
        p('info_topic', '/shelf_camera/camera_info')
        p('world_frame', 'world')
        p('camera_frame', '')
        p('min_confidence', 0.6)
        p('publish_rate', 1.0)
        g = self.get_parameter

        scene = load_scene(g('scene_file').value or None)
        self.detector = ItemDetector(scene)
        model_path = g('model_path').value or default_model_path()
        if os.path.exists(model_path):
            self.detector.load_model(model_path)
            self.get_logger().info(f'classifier loaded: {model_path} classes={self.detector.classes}')
        else:
            self.get_logger().warn(f'no classifier at {model_path}: detections will be unlabelled')
        self.world_frame = g('world_frame').value
        self.min_conf = g('min_confidence').value

        self.cam = CameraInput(self, g('image_topic').value, g('depth_topic').value,
                               g('info_topic').value, self.world_frame, g('camera_frame').value)
        self.bridge = CvBridge()
        self.pub_det = self.create_publisher(DetectedItemArray, '/perception/detections', 10)
        self.pub_img = self.create_publisher(Image, '/perception/debug_image', 2)
        self.pub_mk = self.create_publisher(MarkerArray, '/perception/markers', 2)
        self.create_service(LocateItems, '/perception/locate_items', self.on_locate,
                            callback_group=MutuallyExclusiveCallbackGroup())
        rate = g('publish_rate').value
        if rate > 0:
            self.create_timer(1.0 / rate, self.on_timer,
                              callback_group=MutuallyExclusiveCallbackGroup())

    # ------------------------------------------------------------------ core
    def run_detection(self, highlight=None):
        if not self.cam.ready():
            raise RuntimeError('no camera data yet')
        rgb, depth, K, R, t = self.cam.snapshot()
        cands = self.detector.detect(rgb, depth, K, R, t)
        stamp = self.get_clock().now().to_msg()
        items = []
        for c in cands:
            if not c.label or c.confidence < self.min_conf:
                continue
            d = DetectedItem(name=c.label, confidence=c.confidence)
            d.pose.header.frame_id = self.world_frame
            d.pose.header.stamp = stamp
            d.pose.pose.position.x, d.pose.pose.position.y, d.pose.pose.position.z = \
                (float(v) for v in c.grasp_xyz)
            d.pose.pose.orientation.w = 1.0   # approach along +x (into the shelf), z up
            d.size = Vector3(x=float(c.size[0]), y=float(c.size[1]), z=float(c.size[2]))
            items.append(d)
        # keep the best detection per label
        best = {}
        for d in items:
            if d.name not in best or d.confidence > best[d.name].confidence:
                best[d.name] = d
        self.publish_debug(rgb, cands, list(best.values()), stamp, highlight)
        return list(best.values())

    def publish_debug(self, rgb, cands, items, stamp, highlight):
        img = self.bridge.cv2_to_imgmsg(draw_detections(rgb, cands, self.min_conf, highlight), 'bgr8')
        img.header.stamp = stamp
        img.header.frame_id = self.cam.frame_id
        self.pub_img.publish(img)
        ma = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for i, d in enumerate(items):
            for kind in (Marker.SPHERE, Marker.TEXT_VIEW_FACING):
                m = Marker(ns='items', id=2 * i + (kind == Marker.TEXT_VIEW_FACING), type=kind)
                m.header = d.pose.header
                # copy: assigning the message object would share it, and moving the text
                # label up would then also move the detected item pose
                m.pose = copy.deepcopy(d.pose.pose)
                if kind == Marker.SPHERE:
                    m.scale = Vector3(x=0.025, y=0.025, z=0.025)
                    m.color = ColorRGBA(r=1.0, g=0.0, b=1.0, a=0.9)
                else:
                    m.pose.position.z += 0.08
                    m.scale.z = 0.035
                    m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
                    m.text = f'{d.name} {d.confidence:.2f}'
                ma.markers.append(m)
        self.pub_mk.publish(ma)

    # ------------------------------------------------------------------ callbacks
    def on_timer(self):
        try:
            items = self.run_detection()
        except Exception as e:  # camera/TF not ready yet
            self.get_logger().debug(str(e))
            return
        msg = DetectedItemArray(items=items)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.world_frame
        self.pub_det.publish(msg)

    def on_locate(self, req, res):
        try:
            highlight = req.names[0] if len(req.names) == 1 else None
            items = self.run_detection(highlight)
        except Exception as e:
            res.success, res.message = False, f'perception error: {e}'
            return res
        if req.names:
            found = {d.name: d for d in items}
            res.items = [found[n] for n in req.names if n in found]
            missing = [n for n in req.names if n not in found]
            res.success = not missing
            res.message = 'ok' if not missing else f'not found: {missing}'
        else:
            res.items, res.success, res.message = items, True, f'{len(items)} items'
        self.get_logger().info(f'locate {list(req.names) or "all"} -> {res.message}')
        return res


def main():
    rclpy.init()
    node = PerceptionNode()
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

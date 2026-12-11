"""Keeps the latest RGB + depth + intrinsics and the camera pose (TF) for a node."""
from typing import Optional, Tuple

import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from .detector import quat_to_matrix


class CameraInput:
    def __init__(self, node: Node, image_topic: str, depth_topic: str, info_topic: str,
                 world_frame: str = 'world', camera_frame: str = ''):
        self.node = node
        self.world_frame = world_frame
        self.camera_frame = camera_frame
        self.bridge = CvBridge()
        self.rgb: Optional[np.ndarray] = None
        self.depth: Optional[np.ndarray] = None
        self.K: Optional[np.ndarray] = None
        self.rgb_stamp = self.depth_stamp = None
        self.frame_id = camera_frame
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self._camera_pose = None
        node.create_subscription(Image, image_topic, self._on_rgb, qos_profile_sensor_data)
        node.create_subscription(Image, depth_topic, self._on_depth, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, info_topic, self._on_info, qos_profile_sensor_data)

    def _on_rgb(self, msg: Image):
        self.rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        self.rgb_stamp = Time.from_msg(msg.header.stamp)

    def _on_depth(self, msg: Image):
        self.depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
        self.depth_stamp = Time.from_msg(msg.header.stamp)
        if not self.camera_frame:
            self.frame_id = msg.header.frame_id

    def _on_info(self, msg: CameraInfo):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def ready(self) -> bool:
        return self.rgb is not None and self.depth is not None and self.K is not None

    def newer_than(self, t: Time) -> bool:
        # compare nanoseconds: image stamps and node clock may have different clock types
        return (self.ready() and self.rgb_stamp is not None and self.depth_stamp is not None
                and self.rgb_stamp.nanoseconds > t.nanoseconds
                and self.depth_stamp.nanoseconds > t.nanoseconds)

    def camera_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        # The camera is fixed: read its pose once, then stop listening to /tf, which changes
        # hundreds of times per second while the arm moves (a big CPU cost for a Python node).
        if self._camera_pose is None:
            tf = self.tf_buffer.lookup_transform(self.world_frame, self.frame_id, Time())
            q, tr = tf.transform.rotation, tf.transform.translation
            self._camera_pose = (quat_to_matrix(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z]))
            self.tf_listener.unregister()
        return self._camera_pose

    def snapshot(self):
        """(rgb, depth, K, R, t) of the latest frames."""
        R, t = self.camera_pose()
        return self.rgb.copy(), self.depth.copy(), self.K.copy(), R, t

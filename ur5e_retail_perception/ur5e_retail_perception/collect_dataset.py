"""Automatic training-data collection in simulation (run while the simulation is up).

For each sample scene the items are moved to random places on the shelf with Gazebo's
set_pose service. The detector segments the camera image into blobs, and each blob is
labelled with the item whose (known) position is closest. Features + labels go to an .npz.
At the end the items are put back to their layout positions.

    ros2 run ur5e_retail_perception collect_dataset --ros-args -p scenes:=40 -p out:=/tmp/items.npz
"""
import math
import random
import re
import subprocess
import time

import numpy as np
import rclpy
import rclpy.duration
from rclpy.node import Node
from rclpy.parameter import Parameter

from ur5e_retail_gazebo.scene import load_scene

from .camera_input import CameraInput
from .detector import FEATURE_NAMES, ItemDetector


def set_pose(world: str, name: str, xyz, yaw: float, tries: int = 3) -> bool:
    req = (f'name: "{name}" position: {{x: {xyz[0]:.4f}, y: {xyz[1]:.4f}, z: {xyz[2]:.4f}}} '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2):.5f}, w: {math.cos(yaw / 2):.5f}}}')
    for _ in range(tries):
        r = subprocess.run(['gz', 'service', '-s', f'/world/{world}/set_pose',
                            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                            '--timeout', '5000', '--req', req], capture_output=True, text=True)
        if 'true' in r.stdout:
            return True
    return False


def get_pose(name: str):
    """True model pose from Gazebo: ((x, y, z), (roll, pitch, yaw)) or None."""
    r = subprocess.run(['gz', 'model', '-m', name, '-p'], capture_output=True, text=True, timeout=20)
    rows = re.findall(r'\[\s*(-?[\d.e+-]+)\s+(-?[\d.e+-]+)\s+(-?[\d.e+-]+)\s*\]', r.stdout)
    if len(rows) < 2:
        return None
    return tuple(map(float, rows[0])), tuple(map(float, rows[1]))


class Collector(Node):
    def __init__(self):
        # sim time, so "now" can be compared with the image time stamps
        super().__init__('collect_dataset',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.declare_parameter('scene_file', '')
        self.declare_parameter('scenes', 40)
        self.declare_parameter('out', '/tmp/ur5e_retail_items.npz')
        self.declare_parameter('world', 'retail_store')
        self.declare_parameter('seed', 1)
        self.scene = load_scene(self.get_parameter('scene_file').value or None)
        self.detector = ItemDetector(self.scene)
        self.cam = CameraInput(self, '/shelf_camera/image', '/shelf_camera/depth_image',
                               '/shelf_camera/camera_info')

    def wait_frames(self, after, timeout=15.0) -> bool:
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.cam.newer_than(after):
                return True
        return False

    def random_layout(self, rng):
        sc = self.scene
        y_lim = sc.shelf_width / 2 - sc.shelf_thickness - 0.07
        placed = {0: [], 1: []}
        layout = {}
        for it in sc.items:
            for _ in range(200):
                board = rng.choice([0, 1])
                y = rng.uniform(-y_lim, y_lim)
                if all(abs(y - o) > 0.13 for o in placed[board]):
                    break
            placed[board].append(y)
            inset = rng.uniform(0.08, 0.15)
            yaw = rng.uniform(-0.4, 0.4) if it.shape == 'box' else 0.0
            z = sc.board_tops[board] + it.height / 2 + 0.002
            layout[it.name] = ((sc.shelf_front_x + inset, y, z), yaw)
        return layout

    def apply(self, layout):
        world = self.get_parameter('world').value
        # park everything on the floor far away first, so items never collide while moving
        for i, name in enumerate(layout):
            set_pose(world, name, (2.5, -1.0 + 0.5 * i, 0.10), 0.0)
        for name, (xyz, yaw) in layout.items():
            if not set_pose(world, name, xyz, yaw):
                self.get_logger().warn(f'set_pose failed for {name}')

    def true_positions(self):
        """Item centres from Gazebo; items that fell over or off the shelf are left out."""
        out = {}
        for it in self.scene.items:
            p = get_pose(it.name)
            if p is None:
                continue
            (x, y, z), (r, pch, _) = p
            upright = abs(r) < 0.2 and abs(pch) < 0.2
            on_board = any(abs(z - (top + it.height / 2)) < 0.02 for top in self.scene.board_tops)
            if upright and on_board:
                out[it.name] = (x, y, z)
        return out

    def run(self):
        rng = random.Random(self.get_parameter('seed').value)
        n_scenes = self.get_parameter('scenes').value
        X, y = [], []
        self.get_logger().info('waiting for camera ...')
        if not self.wait_frames(rclpy.time.Time(), 60.0):
            self.get_logger().error('no camera frames')
            return
        for s in range(n_scenes):
            layout = self.random_layout(rng)
            self.apply(layout)
            # While apply() ran we did not spin: old frames are queued and our sim clock is
            # stale. Drain the queue first so "now" is current, then wait for a newer frame.
            end = time.time() + 1.5
            while time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.05)
            after = self.get_clock().now() + rclpy.duration.Duration(seconds=0.3)
            if not self.wait_frames(after, 20.0):
                self.get_logger().warn('no fresh frames, skipping scene')
                continue
            try:
                cands = self.detector.segment(*self.cam.snapshot())
            except Exception as e:
                self.get_logger().warn(f'segment failed: {e}')
                continue
            truth = self.true_positions()
            labelled = 0
            for c in cands:
                if not truth:
                    break
                dists = {n: math.hypot(c.grasp_xyz[1] - xyz[1], c.grasp_xyz[2] - xyz[2])
                         for n, xyz in truth.items()}
                name = min(dists, key=dists.get)
                if dists[name] < 0.05:
                    X.append(c.features)
                    y.append(name)
                    labelled += 1
            self.get_logger().info(f'scene {s + 1}/{n_scenes}: {len(cands)} blobs, '
                                   f'{len(truth)} items upright, {labelled} labelled')
            self.get_logger().debug('blobs ' + str([np.round(c.grasp_xyz, 2).tolist() for c in cands]))
            self.get_logger().debug('truth ' + str({n: np.round(v, 2).tolist() for n, v in truth.items()}))
        # put items back where the layout file says
        self.apply({it.name: (it.xyz, 0.0) for it in self.scene.items})
        out = self.get_parameter('out').value
        np.savez(out, X=np.array(X), y=np.array(y), feature_names=np.array(FEATURE_NAMES))
        self.get_logger().info(f'saved {len(y)} samples to {out}')


def main():
    rclpy.init()
    node = Collector()
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

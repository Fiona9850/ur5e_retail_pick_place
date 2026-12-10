"""Evaluate perception on NEW random shelf layouts (run while the simulation is up).

For every scene: shuffle items (Gazebo set_pose), run detector + trained classifier, and
compare with the true poses from Gazebo:
  * classification: was each item found and named correctly?
  * position: grasp point vs. the true front-face centre (x = centre - depth/2), in mm.

    ros2 run ur5e_retail_perception evaluate_perception --ros-args -p scenes:=10 -p seed:=100
"""
import math
import time

import numpy as np
import rclpy
import rclpy.duration

from .collect_dataset import Collector
from .perception_node import default_model_path


class Evaluator(Collector):
    def __init__(self):
        super().__init__()
        self.declare_parameter('model_path', '')
        self.declare_parameter('min_confidence', 0.6)
        self.detector.load_model(self.get_parameter('model_path').value or default_model_path())

    def run(self):
        import random
        rng = random.Random(self.get_parameter('seed').value)
        n = self.get_parameter('scenes').value
        min_conf = self.get_parameter('min_confidence').value
        items = {it.name: it for it in self.scene.items}
        found = correct = total = 0
        errs = []
        if not self.wait_frames(rclpy.time.Time(), 60.0):
            self.get_logger().error('no camera frames')
            return
        for s in range(n):
            self.apply(self.random_layout(rng))
            end = time.time() + 1.5
            while time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.05)
            if not self.wait_frames(self.get_clock().now() + rclpy.duration.Duration(seconds=0.3)):
                continue
            cands = [c for c in self.detector.detect(*self.cam.snapshot()) if c.confidence >= min_conf]
            truth = self.true_positions()
            for name, (x, y, z) in truth.items():
                total += 1
                # the blob closest to this item's true position
                best = min(cands, key=lambda c: math.hypot(c.grasp_xyz[1] - y, c.grasp_xyz[2] - z),
                           default=None)
                if best is None or math.hypot(best.grasp_xyz[1] - y, best.grasp_xyz[2] - z) > 0.05:
                    continue
                found += 1
                if best.label == name:
                    correct += 1
                    front = np.array([x - items[name].depth_x / 2.0, y, z])
                    errs.append(best.grasp_xyz - front)
            self.get_logger().info(f'scene {s + 1}/{n}: {correct}/{total} correct so far')
        self.apply({it.name: (it.xyz, 0.0) for it in self.scene.items})
        e = np.abs(np.array(errs)) * 1000 if errs else np.zeros((1, 3))
        report = (f'\n===== perception evaluation ({n} new scenes, {total} item views) =====\n'
                  f'found (segmentation):      {found}/{total} = {100 * found / max(total, 1):.1f}%\n'
                  f'correctly named:           {correct}/{total} = {100 * correct / max(total, 1):.1f}%\n'
                  f'grasp point error [mm]  mean  x {e[:, 0].mean():.1f}  y {e[:, 1].mean():.1f}  '
                  f'z {e[:, 2].mean():.1f}   |  max  x {e[:, 0].max():.1f}  y {e[:, 1].max():.1f}  '
                  f'z {e[:, 2].max():.1f}\n')
        self.get_logger().info(report)
        print(report, flush=True)


def main():
    rclpy.init()
    node = Evaluator()
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

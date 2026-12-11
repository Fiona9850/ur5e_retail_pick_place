"""Put every item back on the shelf where retail_scene.yaml says (simulation running).

    ros2 run ur5e_retail_gazebo reset_items
    ros2 run ur5e_retail_gazebo reset_items red_can        # only some items

Uses Gazebo's /world/<world>/set_pose service through the `gz` command line tool.
"""
import subprocess
import sys

from .scene import load_scene


def set_pose(world: str, name: str, xyz) -> bool:
    req = (f'name: "{name}" position: {{x: {xyz[0]:.4f}, y: {xyz[1]:.4f}, z: {xyz[2] + 0.002:.4f}}} '
           f'orientation: {{w: 1}}')
    for _ in range(3):
        r = subprocess.run(['gz', 'service', '-s', f'/world/{world}/set_pose',
                            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                            '--timeout', '5000', '--req', req], capture_output=True, text=True)
        if 'true' in r.stdout:
            return True
    return False


def main():
    names = [a for a in sys.argv[1:] if not a.startswith('-')]
    scene = load_scene()
    items = [scene.item(n) for n in names] if names else scene.items
    # park them away first so they cannot knock each other over while moving
    for i, it in enumerate(items):
        set_pose('retail_store', it.name, (2.5, -1.0 + 0.5 * i, 0.10))
    ok = True
    for it in items:
        done = set_pose('retail_store', it.name, it.xyz)
        ok &= done
        print(f'{it.name:13s} -> {tuple(round(v, 3) for v in it.xyz)}  {"OK" if done else "FAILED"}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())

# UR5e Vision-Guided Pick-and-Place (ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2)

A UR5e arm picks retail items from a shelf and places them in a tote, in simulation.

> Status: **Milestone 1 done** (world, robot, MoveIt planning, launch files).
> Camera/perception, orchestration and gripper are in progress.

## Packages

| Package | What it does |
|---|---|
| `ur5e_retail_gazebo` | Store layout in **one YAML file** (`config/retail_scene.yaml`); generates the Gazebo world (shelf, items, tote) from it |
| `ur5e_retail_description` | UR5e URDF/xacro mounted on a pedestal, with `gz_ros2_control` |
| `ur5e_retail_moveit_config` | MoveIt 2 config: official `ur_moveit_config` + our SRDF |
| `ur5e_retail_motion` | MoveIt client (joint / pose / straight-line motions), planning-scene publisher, motion demo |
| `ur5e_retail_bringup` | One launch file that starts everything |

**Design idea:** the shelf, items and tote are described once in `retail_scene.yaml`.
The same file generates the Gazebo world *and* MoveIt's collision objects, so what the
robot "thinks" is there always matches the simulation.

## Requirements

Ubuntu 24.04, ROS 2 Jazzy, and:

```bash
sudo apt install ros-jazzy-ur ros-jazzy-ur-simulation-gz ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-moveit
```

## Build

```bash
mkdir -p ~/ur5e_ws/src && cd ~/ur5e_ws/src
git clone <this-repo-url> ur5e_retail_pick_place
cd ~/ur5e_ws && colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
# Gazebo + UR5e + controllers + MoveIt + RViz + collision scene
ros2 launch ur5e_retail_bringup sim.launch.py

# In a second terminal: MoveIt plans to every item on the shelf, then to the tote
ros2 run ur5e_retail_motion move_demo
```

Lighter mode for slow PCs: `ros2 launch ur5e_retail_bringup sim.launch.py launch_rviz:=false`

## Layout (world frame)

- UR5e `base_link` at (0, 0, 0.40) on a pedestal
- Shelf front at x = 0.45 m, boards at z = 0.30 / 0.65 / 1.00 m
- Items: `red_can`, `blue_box` (lower board), `green_bottle`, `yellow_box` (middle board)
- Tote on a packing table at (0.05, -0.60)

## How motion works

`MoveItClient` (in `ur5e_retail_motion`) talks to `move_group` through its standard interfaces:
`/compute_ik` → joint goal on `/move_action` for free-space moves, and
`/compute_cartesian_path` + `/execute_trajectory` for straight-line approach/retreat.
Solving IK first and then planning in joint space proved much more reliable than letting OMPL
sample a pose goal (which timed out for poses close to the robot base).

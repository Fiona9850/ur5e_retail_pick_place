# UR5e Vision-Guided Pick-and-Place (ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2)

A UR5e arm picks retail items from a shelf and places them in a tote, in simulation.

> Status: **Milestone 1 done** (world, robot, MoveIt planning, launch files).
> **Milestone 2 done** (RGB-D camera, ROS bridge, TF, trained perception → 6D grasp poses).
> Orchestration and gripper are in progress.

## Packages

| Package | What it does |
|---|---|
| `ur5e_retail_gazebo` | Store layout in **one YAML file** (`config/retail_scene.yaml`); generates the Gazebo world (shelf, items, tote) from it |
| `ur5e_retail_description` | UR5e URDF/xacro mounted on a pedestal, with `gz_ros2_control` |
| `ur5e_retail_moveit_config` | MoveIt 2 config: official `ur_moveit_config` + our SRDF |
| `ur5e_retail_motion` | MoveIt client (joint / pose / straight-line motions), planning-scene publisher, motion demo |
| `ur5e_retail_interfaces` | Our messages and services: `Order`, `OrderStatus`, `DetectedItem(Array)`, `LocateItems` |
| `ur5e_retail_perception` | RGB-D perception node, automatic dataset collection, classifier training and evaluation |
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

## Perception (Milestone 2)

**Camera.** A fixed RGB-D camera (640×480, 60° FOV, 5 Hz) on a pole behind the robot looks
down at the shelf. Its pose is set in `retail_scene.yaml`; the launch file publishes the same
pose as TF (`world → camera_link → camera_optical_frame`), and `ros_gz_bridge` brings
`/shelf_camera/image`, `/shelf_camera/depth_image` and `/shelf_camera/camera_info` into ROS 2.
Before looking, the arm parks in the `observe` pose (low over the tote) so it doesn't block the view.

**Pipeline** (`ur5e_retail_perception/detector.py`, no ROS inside, so it is easy to test):

1. Depth + camera intrinsics → a 3D point for every pixel; TF → points in the `world` frame.
2. Keep only points that stand **on a shelf board, inside the shelf** (the shelf geometry
   comes from the same YAML file). The boards, walls and back panel drop out.
3. Connected components → one blob per item.
4. Features per blob: 12-bin hue histogram, saturation/brightness, mean RGB, and the blob's
   **3D size** (width, height, visible depth) measured from the depth data.
5. A **Random Forest classifier** (scikit-learn) names the blob, with a confidence.
6. **6D grasp pose:** the position is the centre of the item's front face (the closest
   points to the robot). The orientation has x pointing into the shelf (the approach direction)
   and z up. It is returned in the robot's `world` frame.

**Training data is collected automatically.** `collect_dataset` moves the items to random
places on the shelf with Gazebo's `set_pose` service. It labels each blob with the item whose
true Gazebo pose is nearest, and saves the features. `train_classifier` trains the model and
prints its held-out accuracy, the confusion matrix and the most important features.
`evaluate_perception` tests on new random layouts and reports the grasp-point error in mm.

**Interfaces:**

| Name | Type | |
|---|---|---|
| `/perception/locate_items` | service `LocateItems` | ask for items by name; returns their 6D poses |
| `/perception/detections` | topic `DetectedItemArray` | everything seen, 1 Hz |
| `/perception/debug_image` | topic `Image` | camera image with boxes, labels, 3D positions |
| `/perception/markers` | topic `MarkerArray` | grasp points in RViz |

```bash
# where is the red can?
ros2 service call /perception/locate_items ur5e_retail_interfaces/srv/LocateItems "{names: [red_can]}"

# re-train (simulation running)
ros2 run ur5e_retail_perception collect_dataset --ros-args -p scenes:=30 -p out:=/tmp/items.npz
ros2 run ur5e_retail_perception train_classifier /tmp/items.npz \
  --out src/ur5e_retail_pick_place/ur5e_retail_perception/models/item_classifier.joblib
ros2 run ur5e_retail_perception evaluate_perception --ros-args -p scenes:=10 -p seed:=100
```

### Problems met (and fixes)

- **The arm hid the items.** In the `ready` pose the arm stands between the camera and the
  shelf. Fix: a separate `observe` pose, found with IK, that parks the arm low over the tote.
- **Stale camera frames while collecting data.** The script did not spin while it moved items,
  so old images waited in the subscriber queue and the node's sim clock stopped. Old frames then
  looked "new", and every scene got the first scene's blobs. Fix: drain the queue before
  taking the time stamp, then wait for a frame that is really newer.
- **Service returned z 8 cm too high**, while the debug image was correct. The RViz text
  marker got `m.pose = item.pose` (the *same* object), and lifting the label by 8 cm lifted the
  item pose too. Fix: `copy.deepcopy`. Found by checking the service output against Gazebo.
- **Items knocked each other over** when one was moved onto another's spot. Fix: park all
  items away from the shelf first, then place them; label with the *true* Gazebo poses and skip
  items that fell over.

# UR5e Vision-Guided Pick-and-Place (ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2)

A UR5e arm picks retail items from a shelf and places them in a tote, in simulation.

> Status: **Milestone 1 done** (world, robot, MoveIt planning, launch files).
> **Milestone 2 done** (RGB-D camera, ROS bridge, TF, trained perception → 6D grasp poses).
> **Milestone 3 done** (suction gripper in the URDF, driven from ROS 2; `py_trees` orchestrator
> that takes orders on `/order`).

## Submission material

| What | File |
|---|---|
| Demo video (2 min 12 s): world, perception, a 4-item order (4 of 4 in the tote, shown at 5x), behaviour tree, failure handling | [`docs/demo_video.mp4`](docs/demo_video.mp4) |
| Report, readable here on GitHub (same text, tables and figures as the PDF) | [`docs/REPORT.md`](docs/REPORT.md) |
| Report as PDF (14 pages): design, results, problems met and fixes | [`docs/report.pdf`](docs/report.pdf) |

The video was recorded from the running simulation (Gazebo screenshots + ROS topics).

## Packages

| Package | What it does |
|---|---|
| `ur5e_retail_gazebo` | Store layout in **one YAML file** (`config/retail_scene.yaml`); generates the Gazebo world (shelf, items, tote) from it; `reset_items` tool |
| `ur5e_retail_description` | UR5e URDF/xacro mounted on a pedestal, with `gz_ros2_control` and the **suction gripper** |
| `ur5e_retail_moveit_config` | MoveIt 2 config: official `ur_moveit_config` + our SRDF |
| `ur5e_retail_motion` | MoveIt client (joint / pose / straight-line motions), planning-scene publisher and client, **pick & place** sequence, motion demo |
| `ur5e_retail_interfaces` | Our messages and services: `Order`, `OrderStatus`, `DetectedItem(Array)`, `LocateItems`, `SetSuction` |
| `ur5e_retail_perception` | RGB-D perception node, automatic dataset collection, classifier training and evaluation |
| `ur5e_retail_gripper` | Suction gripper node: `/gripper/set_suction` service → Gazebo attach/detach |
| `ur5e_retail_orchestrator` | `py_trees` behaviour-tree node that fulfils orders from `/order`; `send_order` tool |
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
# Gazebo + UR5e + controllers + MoveIt + RViz + collision scene + camera + perception
# + gripper + orchestrator
ros2 launch ur5e_retail_bringup sim.launch.py

# In a second terminal: send an order and watch its progress
ros2 run ur5e_retail_orchestrator send_order red_can yellow_box

# Put all items back on the shelf (e.g. before the next order)
ros2 run ur5e_retail_gazebo reset_items
```

Lighter mode for slow PCs: `ros2 launch ur5e_retail_bringup sim.launch.py launch_rviz:=false`

**Demo** (the scenes of the demo video, with a pause before each one): with the simulation
running, `bash scripts/demo.sh`. It resets the items, opens the camera view, shows the
perception result, sends an order (`--items "red_can yellow_box"`), then an order for an
unknown item to show failure handling.

> **Do not press the reset button in the Gazebo window.** A world reset stops the robot
> controller inside Gazebo (`gz_ros2_control`), and every motion then fails. To put the items
> back, use `ros2 run ur5e_retail_gazebo reset_items`; after a reset, restart the launch.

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

## Gripper (Milestone 3)

**Model.** `urdf/suction_gripper.xacro` adds a suction tool on `tool0`: a housing, a stem and
a rubber cup (`suction_body`, with visual, collision and inertia), and a frame `suction_tcp`
at the cup face, 10 cm along the tool axis. MoveIt sees the gripper, so plans avoid
collisions with it. The SRDF disables the gripper's collision checks with the wrist links it
touches.

**Simulation.** Gazebo's `DetachableJoint` system makes a fixed joint between the wrist and an
item, and removes it again. The xacro macro `suction_attachments` adds one such plugin per
item. The item list comes from `retail_scene.yaml` through the `suction_items` xacro argument,
so a new item needs no URDF change. Each plugin listens on `/suction/<item>/attach` and
`/suction/<item>/detach`, and reports `/suction/<item>/state`. `ros_gz_bridge` connects these
topics to ROS 2.

**ROS 2 interface:** the `gripper_node` (package `ur5e_retail_gripper`).

| Name | Type | |
|---|---|---|
| `/gripper/set_suction` | service `SetSuction` | `{enable: true, item: red_can}` = suck, `{enable: false}` = release |
| `/gripper/held_item` | topic `String` (latched) | name of the held item, `''` when empty |

A real suction cup only holds an item it touches. So the node checks this before it attaches.
It reads the item poses from Gazebo (gz-transport, `/world/retail_store/pose/info`) and the cup
pose from TF (`world → suction_tcp`). It refuses when the cup is more than 2 cm from the item.
It then waits until Gazebo confirms `attached` / `detached`.

```bash
ros2 service call /gripper/set_suction ur5e_retail_interfaces/srv/SetSuction "{enable: true, item: red_can}"
# -> success: false, message: 'red_can is 526 mm from the cup (max 20 mm): no suction contact'
```

## Orchestration (Milestone 3)

**Orders.** `Order` = `order_id` + list of item names, published on `/order`.
The `orchestrator` node queues orders and works on one at a time. It reports progress on
`/order_status` (`OrderStatus`: state `PERCEIVING / PICKING / PLACING / DONE / FAILED`, the
current item, completed and failed items, and a message).

```bash
ros2 topic pub --once /order ur5e_retail_interfaces/msg/Order "{order_id: 'A1', items: [red_can, blue_box]}"
ros2 topic echo /order_status
```

**Behaviour tree** (`py_trees`), built for each order:

```mermaid
flowchart TD
    O["Sequence: Order"] --> G["go to observe pose"]
    O --> I1["Selector: item 1"]
    O --> I2["Selector: item 2 ..."]
    O --> B["back to observe pose"]
    I1 --> R["Retry x2"]
    I1 --> GU["give up on item (mark failed)"]
    R --> A["Selector: attempt"]
    A --> PP["Sequence: pick & place"]
    A --> RC["Sequence: recover"]
    PP --> P1["observe"] & P2["locate (perception service)"] & P3["pick"] & P4["place"] & P5["mark done"]
    RC --> R1["release + back to observe"] & R2["fail -> retry"]
```

- A failed item is tried again (`Retry`). Each attempt starts with a fresh camera look, because
  the item may have moved. If it still fails, the tree marks it failed and **goes on with the
  next item**, so one bad item does not stop the whole order.
- An item that is not in the catalogue fails at once.
- Long actions (`Job` behaviours) run in a thread and return `RUNNING`, so the tree keeps
  ticking (2 Hz) and status messages keep coming.
- The tree is printed in the log after each order and saved as a picture in
  `/tmp/ur5e_order_trees/`.

**Pick & place** (`ur5e_retail_motion/pick_place.py`), all planned by MoveIt:

1. Put the item's collision object where perception saw it.
2. Go to the `shelf_front` pose (a via point), then to the pre-grasp: cup 10 cm in front of the
   item's front face, pointing into the shelf.
3. Straight-line approach to 3 mm from the face → `set_suction(on)` → attach the item to
   `suction_tcp` in MoveIt too (so plans now avoid collisions with the held item).
4. Lift 1.5 cm, straight-line retreat 20 cm out of the shelf.
5. Plan to a free slot over the tote (cup down), straight down, `set_suction(off)`, up.

### Problems met (and fixes)

- **The gripper held every item at start.** Gazebo's `DetachableJoint` attaches as soon as the
  world loads, and there is no "start detached" option. All items hung on the wrist. Fix: at
  startup the gripper node sends `detach` to every item until the first suction request.
- **Item names were lost.** The `pose/info` message through `ros_gz_bridge` becomes a
  `TFMessage` with empty frame names. Fix: the gripper node reads poses with gz-transport's
  Python API, which keeps the names.
- **`{on: true}` did not parse.** In YAML, `on` means `true`, so the service call failed.
  Fix: the field is called `enable`.
- **The first move of every order did nothing** ("Executor is already spinning"). The worker
  waited for MoveIt with the global executor, which the orchestrator node already used. Fix:
  the MoveIt and planning-scene clients spin their own private executor.
- **The upright start pose put the cup into the shelf** in MoveIt's model, so every plan was
  refused (`START_STATE_IN_COLLISION`). Fix: the robot now starts in the `observe` pose.
- **Plans from the tote to the shelf hit the camera pole** (the arm swung backwards). Fix: the
  `shelf_front` via pose. It is between two boards, so it is also safe with an item in the cup.
- **Plans with an item in the cup went through the shelf.** MoveIt's final check refused them,
  but the item was lost. Fixes: a longer retreat (20 cm), finer collision checks along OMPL
  paths (`longest_valid_segment_fraction: 0.005`), and planning again when a plan is refused.
- **Items on the left of the shelf never reached the tote.** IK returned strange arm shapes for
  the tote pose (base joint turned "the long way round", flipped wrist), so no path existed.
  Fix: IK starts its search from a reference pose (`observe` for the tote, `shelf_front` for
  the shelf), and each joint is moved by ±2π to the value nearest that reference.
- **Very slow PC (4 cores):** the load was ~30 and MoveIt timed out. Python nodes that listened
  to `/clock`, `/tf` or Gazebo's pose stream (all ~1 kHz) wasted CPU. Fixes: the gripper reads
  poses and TF only when suction is switched on; perception reads the (fixed) camera pose once;
  the gripper and orchestrator use the wall clock. Load went down to ~12. On a slow PC, start
  with `launch_rviz:=false` (Gazebo still shows everything).

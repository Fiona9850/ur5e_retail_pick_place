# UR5e vision-guided pick-and-place in simulation

11 December 2026

> **Also in this folder:** the demo video [`demo_video.mp4`](demo_video.mp4) (2 min 12 s) and the same report as a PDF, [`report.pdf`](report.pdf).

## Contents

1. [Abstract](#abstract)
2. [Introduction](#introduction)
3. [System architecture](#system-architecture)
4. [Milestone 1: world, robot and motion](#milestone-1-world-robot-and-motion)
5. [Milestone 2: perception](#milestone-2-perception)
6. [Milestone 3: suction gripper](#milestone-3-suction-gripper)
7. [Milestone 3: order orchestrator](#milestone-3-order-orchestrator)
8. [Results](#results)
9. [Problems met and solutions](#problems-met-and-solutions)
10. [Limitations and future work](#limitations-and-future-work)
11. [How to build and run](#how-to-build-and-run)
12. [Conclusion](#conclusion)

## Abstract

A simulated UR5e arm fulfils shop orders: it finds the ordered items on a shelf with an RGB-D camera, picks each one with a suction gripper and drops it into a tote. The system runs on ROS 2 Jazzy, Gazebo Harmonic and MoveIt 2, and is split into nine ROS 2 packages.

Perception segments items from depth data and names them with a Random Forest classifier. It found and named 13 of 13 items in new random layouts, with a mean grasp-point error of 4–6 mm. A `py_trees` behaviour tree takes orders on the `/order` topic, retries failed items and reports progress on `/order_status`. In the final recorded test, an order for all four items put 4 of 4 into the tote with no retries, in 4 min 43 s on a 4-core laptop.

## Introduction

The task is to build, in simulation, a robot cell that picks retail items from a shelf by vision and places them in a tote when an order arrives. The work was done in three milestones:

| Milestone | Goal | Main parts |
| --- | --- | --- |
| M1 | World and motion | Store world in Gazebo, UR5e on a pedestal, MoveIt 2 planning and collision scene |
| M2 | Perception | Fixed RGB-D camera, ROS bridge and TF, item detection and classification, 6D grasp pose |
| M3 | Gripper and orchestration | Suction gripper in the URDF driven from ROS 2, `py_trees` orchestrator on `/order` |

**Software:** Ubuntu 24.04 (WSL 2 on Windows 11), ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8), MoveIt 2, `ros_gz_bridge`, `gz_ros2_control`, `py_trees`, OpenCV, scikit-learn.

**Hardware:** AMD Ryzen 3 3200U laptop (4 threads), 4 GB RAM for WSL. Speed results below are for this machine.

**Code:** [github.com/Fiona9850/ur5e_retail_pick_place](https://github.com/Fiona9850/ur5e_retail_pick_place) (public repository). The demo video and this report are in its `docs` folder.

## System architecture

The system is nine ROS 2 packages that talk only through standard ROS interfaces; the orchestrator is the only part that knows the order of the steps.

![System architecture: ROS 2 nodes and the topics, services and actions between them](images/architecture.png)

*Figure: system architecture. ROS 2 nodes and the topics, services and actions between them.*

The orchestrator calls three nodes: perception to locate an item, move_group to plan and move, and the gripper to switch suction. Those nodes reach the simulation through `ros_gz_bridge` and `gz_ros2_control`. One file, `retail_scene.yaml`, generates the Gazebo world and also feeds MoveIt's collision scene, the perception shelf filter and the gripper's item list.

## Milestone 1: world, robot and motion

The whole store is described once, in `retail_scene.yaml`. A generator turns it into the Gazebo world, and the same data becomes MoveIt's collision objects, so the robot's model of the world always matches the simulation.

| Object | Where (world frame, m) | Details |
| --- | --- | --- |
| UR5e `base_link` | (0, 0, 0.40) | On a pedestal; `gz_ros2_control` with the UR scaled joint trajectory controller |
| Shelf | Front at x = 0.45 | 1.0 m wide, 0.35 m deep; boards at z = 0.30, 0.65, 1.00 |
| red_can | (0.55, +0.22) on the lower board | Cylinder, radius 33 mm, height 120 mm |
| blue_box | (0.55, −0.22) on the lower board | Box 60 × 60 × 120 mm |
| green_bottle | (0.55, +0.20) on the middle board | Cylinder, radius 30 mm, height 160 mm |
| yellow_box | (0.55, −0.20) on the middle board | Box 60 × 80 × 100 mm |
| Tote | (0.05, −0.60) | On a packing table to the robot's right |
| Camera | (−0.15, 0, 1.35), pitched down 0.85 rad | On a pole behind the robot |

**Motion.** A small Python client, `MoveItClient`, uses move_group's standard interfaces. It needs no extra MoveIt Python bindings.

- **Free-space moves:** `/compute_ik`, then a joint-space goal on `/move_action`. Solving IK first proved much more reliable than letting OMPL sample a pose goal near the robot base.
- **Straight-line moves:** `/compute_cartesian_path`, then `/execute_trajectory`. These are used for the approach and the retreat.
- **Named poses:** `observe` (parked over the tote, out of the camera's view; also the start pose) and `shelf_front` (a via point in front of the shelf).

## Milestone 2: perception

Perception finds every item on the shelf and returns a 6D grasp pose in the robot's `world` frame, with a mean error of 4–6 mm.

**Camera.** A fixed RGB-D camera (640 × 480, 60° field of view, 5 Hz) looks down at the shelf. `ros_gz_bridge` brings its colour image, depth image and camera info into ROS 2. The launch file publishes the camera's pose as TF (`world → camera_link → camera_optical_frame`), taken from the same YAML file. Before looking, the arm parks in the `observe` pose so it does not hide the items.

**Pipeline** (`detector.py`, plain Python, so it can be tested without ROS):

1. Depth image + camera intrinsics → a 3D point for every pixel; TF → points in the `world` frame.
2. Keep only points standing on a shelf board, inside the shelf. Boards, side walls and the back panel drop out, because the shelf geometry is known from the YAML file.
3. Connected components → one blob per item.
4. Features per blob: a 12-bin hue histogram, mean saturation and brightness, mean RGB, and the blob's 3D width, height and visible depth.
5. A Random Forest classifier (scikit-learn) names the blob and gives a confidence.
6. **Grasp pose:** the position is the centre of the item's front face (its points closest to the robot). The orientation has x pointing into the shelf (the approach direction) and z up.

**Training data is collected automatically.** `collect_dataset` moves the items to random places with Gazebo's `set_pose` service and labels each blob with the item whose true Gazebo pose is nearest. This gave 91 labelled samples (22–23 per item). On 23 held-out samples the classifier was 100% correct. Its most important features were mean colour (R, G, B), saturation, and the measured width and height.

**Evaluation on new layouts** (`evaluate_perception`, 6 new random scenes, 13 item views, compared with Gazebo's true poses):

| Measure | x | y | z |
| --- | --- | --- | --- |
| Mean grasp-point error (mm) | 3.6 | 4.5 | 5.5 |
| Largest grasp-point error (mm) | 9.2 | 13.3 | 5.9 |

All 13 items were found by segmentation and named correctly. The suction cup only needs to touch the face within 20 mm, so this error is small enough for picking.

**Interfaces:** service `/perception/locate_items` (`LocateItems`: names in, 6D poses out), topic `/perception/detections` (`DetectedItemArray`, 1 Hz), `/perception/debug_image` (camera image with boxes, names and 3D positions) and `/perception/markers` (RViz).

![Perception debug image: all four items boxed, named with confidence, and their 3D grasp points](images/perception_debug.png)

*Figure: `/perception/debug_image` with the arm in the `observe` pose. Each item is boxed and named with its confidence (0.98–1.00) and its grasp point in metres.*

## Milestone 3: suction gripper

The gripper is part of the robot model and is switched on and off through one ROS 2 service, `/gripper/set_suction`.

**Robot model.** `suction_gripper.xacro` adds a suction tool on `tool0`. The tool has a housing, a stem and a rubber cup (`suction_body`, with visual, collision and inertia). A frame, `suction_tcp`, sits at the cup face, 10 cm along the tool axis. MoveIt sees the gripper, so its plans avoid collisions with it. The SRDF disables collision checks between the gripper and the wrist links it touches.

**Simulation.** Gazebo's `DetachableJoint` system creates a fixed joint between the wrist and an item, and removes it again. The xacro macro `suction_attachments` adds one such plugin per item. The item list comes from `retail_scene.yaml` through a xacro argument, so a new item needs no URDF change. Each plugin listens on `/suction/<item>/attach` and `/suction/<item>/detach` and reports on `/suction/<item>/state`. `ros_gz_bridge` connects these topics to ROS 2.

**ROS 2 interface** (`gripper_node`, package `ur5e_retail_gripper`):

| Name | Type | Use |
| --- | --- | --- |
| `/gripper/set_suction` | service `SetSuction` | `{enable: true, item: red_can}` grips; `{enable: false}` releases |
| `/gripper/held_item` | topic `std_msgs/String`, latched | Name of the held item; empty when nothing is held |

**Contact check.** A real suction cup only holds an item it touches, so the node checks this before it attaches. It reads the true item poses from Gazebo (gz-transport) and the cup position from TF (`world → suction_tcp`). It refuses when the item's surface is more than 20 mm from the cup, for example: “red_can is 526 mm from the cup (max 20 mm): no suction contact”. After a command it waits until Gazebo confirms `attached` or `detached`.

**MoveIt side.** When the item is gripped, its collision object is attached to `suction_tcp`. Later plans then also keep the held item clear of the shelf and the robot. On release it is detached and removed.

## Milestone 3: order orchestrator

The `orchestrator` node turns each order into a `py_trees` behaviour tree. One failed item is retried, then skipped, so it never stops the rest of the order.

**Order interface** (package `ur5e_retail_interfaces`):

| Name | Type | Content |
| --- | --- | --- |
| `/order` | topic `Order` | `order_id`, list of item names |
| `/order_status` | topic `OrderStatus`, latched | `state` (PERCEIVING, PICKING, PLACING, DONE, FAILED), current item, completed items, failed items, message |

Orders wait in a queue and are handled one at a time. An item that is not in the store catalogue fails at once. The command-line tool `send_order` publishes an order and prints its status until it ends.

![Behaviour tree of the order red_can, yellow_box (py_trees)](images/behaviour_tree.png)

*Figure: behaviour tree of the order red_can, yellow_box (`py_trees`).*

If any step of pick and place fails, recovery releases the gripper and fails on purpose, so the retry decorator starts a fresh attempt with a new camera look. After two failed attempts the item is marked failed and the order continues.

**How the tree runs.** Long actions (moving, perceiving, picking) are `Job` behaviours: each runs in its own thread and returns RUNNING until it ends. The tree is ticked at 2 Hz, so status messages keep flowing while the arm moves. After each order the final tree, with the result of every node, is printed in the log and saved as a picture.

**Pick and place sequence** (`pick_place.py`; every motion is planned by MoveIt):

1. Put the item's collision object where perception saw it.
2. Move to `shelf_front`, then to the pre-grasp pose: the cup 10 cm in front of the item's front face, pointing into the shelf.
3. Straight-line approach to 3 mm from the face; switch suction on; attach the item to `suction_tcp` in MoveIt.
4. Lift 1.5 cm, then a straight-line retreat of 20 cm (at least 15 cm) out of the shelf.
5. Plan to a free slot over the tote with the cup pointing down, lower in a straight line, switch suction off, and rise again.

IK goals are seeded from a reference pose (`observe` for the tote, `shelf_front` for the shelf), so the arm keeps a simple shape. A plan that fails or is refused by MoveIt's final collision check is planned again, up to three times; the move to the tote with an item held gets six tries, because a failure there makes recovery drop the item.

## Results

The final system delivered every item of a four-item order (4 of 4, no retries) in 4 min 43 s; this run is the one in the demo video. Each order test below exposed one problem, which was fixed before the next test. All tests ran on 11 December 2026, latest first.

| Test | Items ordered | In the tote | What failed | Fix before the next test |
| --- | --- | --- | --- | --- |
| 11 (video recording) | all four; then milk | 4 of 4 in 4 min 43 s; milk refused at once | Nothing | — |
| 10 (video rehearsal) | all four; then milk | 3 of 4 | green_bottle: all 3 plans to the tote were refused (the held bottle touched the shelf); recovery dropped it, so the retry could not find it | Six planning tries for the move to the tote with an item held |
| 9 (demo script) | red_can, yellow_box; then milk | 2 of 2; milk refused at once | Nothing | — |
| 8 | all four | 4 of 4, no retries | Nothing | — |
| 7 | all four | 3 of 4 | blue_box: IK gave a flipped-wrist goal over the tote | IK seeded from the `observe` pose |
| 6 | all four | 1 of 4 | Cylinders (left side): IK goal “the long way round”; yellow_box: retreat only 89% possible | Goal joints moved by ±2π nearest a reference; retreat of at least 15 cm accepted |
| 5 | all four | 0 of 3 tried, stopped | PC overloaded (load about 30 on 4 cores): planning timed out | CPU savings in the Python nodes; RViz off |
| 4 | red_can, yellow_box | 1 of 2 | Plan for the held can went through the shelf (refused) | Finer collision checks; plan again when refused |
| 3 | red_can | 0 of 1 | No plan to the tote via `shelf_front` with the can held | Retreat 20 cm, then plan straight to the tote |
| 2 | red_can | 0 of 1 | Plan to the shelf hit the camera pole | `shelf_front` via pose |
| 1 | red_can | 0 of 1 | First move did nothing (“Executor is already spinning”) | Private executor for the MoveIt client |

**Timing.** In the recorded run an item took about 70 s on average (4 items in 4 min 43 s). An earlier step-by-step timed run for red_can, with more load on the PC, took about 3 minutes; its steps took: move to the pre-grasp pose 33 s, approach 9 s, retreat 11 s, move to the tote and release 90 s, back to `observe` 31 s. The robot moves at 30% of its speed limits; the PC, not the robot, sets most of the time.

**Failure handling.** In tests 5–7 and 10 the tree retried each failed item once, marked it failed and went on with the next item, and every order ended with a correct `DONE` or `FAILED` status. An unknown item (`milk`) was refused before any motion.

![The shelf seen by the camera after the four-item order: all boards empty](images/shelf_after_order.png)

*Figure: the same camera after test 8. All four items have left the shelf; Gazebo placed every one of them inside the tote at (0.05, −0.60).*

## Problems met and solutions

Most problems came from simulator behaviour that is not documented, or from the slow PC. Motion-planning problems found in the order tests are listed in the Results table; the others are below.

| Milestone | Problem | Cause | Solution |
| --- | --- | --- | --- |
| M2 | The arm hid the items from the camera | The upright start pose stands between the camera and the shelf | An `observe` pose over the tote, found with IK |
| M2 | Dataset scenes all got the first scene's blobs | The collector did not spin while moving items, so old frames waited in the queue and looked new | Drain the queue, then wait for a frame that is really newer |
| M2 | Service returned z 8 cm too high, while the debug image was right | The RViz label marker shared the item's pose object, and lifting the label lifted the pose | `copy.deepcopy`; found by checking the service against Gazebo |
| M2 | Items knocked each other over during data collection | An item was moved onto another's spot | Park all items away first, then place them; skip items that fell |
| M3 | Every item hung on the gripper at start | Gazebo's `DetachableJoint` attaches as soon as the world loads; there is no “start detached” option | The gripper node sends `detach` to every item until the first suction command |
| M3 | Item names were lost | The pose stream through `ros_gz_bridge` becomes a `TFMessage` with empty frame names | The gripper node reads poses with gz-transport's Python API |
| M3 | `{on: true}` in a service call did not parse | In YAML, `on` means `true` | The field is called `enable` |
| M3 | Every plan was refused (`START_STATE_IN_COLLISION`) | In the upright start pose the new cup touched the shelf in MoveIt's model | The robot starts in the `observe` pose |
| M3 | All motions failed after a while | The Gazebo window's reset button stops the controller inside Gazebo | Warning in the README; items are reset with `reset_items` instead |
| M3 | Python nodes used 25–33% of a CPU each | They listened to `/clock`, `/tf` or Gazebo's pose stream, each about 1 kHz | Gripper reads poses and TF only when gripping; perception reads the fixed camera pose once; orchestrator and gripper use the wall clock |

## Limitations and future work

- **Speed.** An item takes about 1–3 minutes on this PC. A faster PC, a lighter Gazebo GUI, or a time-parameterised plan cache for the fixed moves (observe ↔ shelf_front) would shorten it.
- **Simple items.** Four rigid items with clear colours on a tidy shelf. Similar-looking or touching items, or items behind others, would need instance segmentation and a learned model with more data.
- **Front grasp only.** Items are gripped on their front face, so an item must stand with a flat or round face towards the robot. A top grasp would allow items lying down.
- **Simulated suction.** The gripper attaches by a fixed joint after a distance check; there is no vacuum, force or slip model. A real gripper would also need a pressure sensor to confirm the grip.
- **Tote placement.** Items are dropped into five fixed slots without checking what is already in the tote; a camera over the tote could choose free space.
- **Gazebo reset.** A world reset stops the robot controller; the launch must be restarted. Handling a reset in the bringup would make long runs safer.

## How to build and run

Everything starts with one launch file; the [README](../README.md) in the repository has the same steps.

1. Install (Ubuntu 24.04, ROS 2 Jazzy):

```bash
sudo apt install ros-jazzy-ur ros-jazzy-ur-simulation-gz ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-moveit ros-jazzy-py-trees
```

2. Build:

```bash
mkdir -p ~/ur5e_ws/src && cd ~/ur5e_ws/src
git clone https://github.com/Fiona9850/ur5e_retail_pick_place.git
cd ~/ur5e_ws && colcon build --symlink-install && source install/setup.bash
```

3. Start the simulation: Gazebo, robot, controllers, MoveIt, camera, perception, gripper and orchestrator. On a slow PC, leave RViz off.

```bash
ros2 launch ur5e_retail_bringup sim.launch.py launch_rviz:=false
```

4. In a second terminal, send an order, or run the whole demo:

```bash
ros2 run ur5e_retail_orchestrator send_order red_can yellow_box
bash ~/ur5e_ws/src/ur5e_retail_pick_place/scripts/demo.sh
```

5. Put the items back on the shelf: `ros2 run ur5e_retail_gazebo reset_items`. Do not use the reset button in the Gazebo window.

**Packages:**

| Package | Role |
| --- | --- |
| `ur5e_retail_gazebo` | Scene YAML, world generator, `reset_items` |
| `ur5e_retail_description` | UR5e on a pedestal, suction gripper, `gz_ros2_control` |
| `ur5e_retail_moveit_config` | MoveIt 2 launch and SRDF (named poses, gripper collisions) |
| `ur5e_retail_motion` | MoveIt client, planning-scene publisher and client, pick and place |
| `ur5e_retail_interfaces` | `Order`, `OrderStatus`, `DetectedItem(Array)`, `LocateItems`, `SetSuction` |
| `ur5e_retail_perception` | Perception node, dataset collection, training, evaluation |
| `ur5e_retail_gripper` | Suction gripper node |
| `ur5e_retail_orchestrator` | Behaviour-tree orchestrator, `send_order` |
| `ur5e_retail_bringup` | The one launch file |

## Conclusion

All three milestones work together in one launch: an order on `/order` ends with the items in the tote and a `DONE` status. The final four-item order succeeded 4 of 4 without retries, and perception located items within 4–6 mm on average.

Three design choices helped most. One YAML file describes the store for Gazebo, MoveIt and perception, so they never disagree. Small ROS interfaces (`LocateItems`, `SetSuction`, `Order`, `OrderStatus`) keep each package testable on its own. The behaviour tree makes retries and failure handling explicit, so one bad item never stops an order.

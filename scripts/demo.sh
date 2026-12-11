#!/usr/bin/env bash
# Demo for the video: runs the scenes one after another, with a pause before each one.
#
# 1) Start the simulation first (in another terminal) and wait until Gazebo shows the robot:
#      ros2 launch ur5e_retail_bringup sim.launch.py launch_rviz:=false
# 2) Then run:
#      bash ~/ur5e_ws/src/ur5e_retail_pick_place/scripts/demo.sh
#    Options:  --no-pause         run all scenes without waiting for Enter
#              --items "a b c"    items to order (default: red_can yellow_box)
#              --no-viewer        do not open the camera window

PAUSE=1
VIEWER=1
ITEMS="red_can yellow_box"
while [ $# -gt 0 ]; do
  case "$1" in
    --no-pause) PAUSE=0 ;;
    --no-viewer) VIEWER=0 ;;
    --items) shift; ITEMS="$1" ;;
    *) echo "unknown option: $1"; exit 2 ;;
  esac
  shift
done

set +u
source /opt/ros/jazzy/setup.bash
source ~/ur5e_ws/install/setup.bash

BOLD=$(tput bold 2>/dev/null); NORM=$(tput sgr0 2>/dev/null)
scene() {
  echo
  echo "${BOLD}==================================================================${NORM}"
  echo "${BOLD}  $1${NORM}"
  echo "${BOLD}==================================================================${NORM}"
  if [ "$PAUSE" = 1 ]; then read -r -p "  (press Enter to start) " _; fi
}

# ------------------------------------------------------------------ checks
echo "Waiting for the simulation (perception, gripper, orchestrator) ..."
for i in $(seq 1 60); do
  services=$(ros2 service list 2>/dev/null)
  if echo "$services" | grep -q /perception/locate_items && \
     echo "$services" | grep -q /gripper/set_suction; then
    break
  fi
  if [ "$i" = 60 ]; then
    echo "Simulation not found. Start it first:"
    echo "  ros2 launch ur5e_retail_bringup sim.launch.py launch_rviz:=false"
    exit 1
  fi
  sleep 3
done
echo "Simulation is running."

# ------------------------------------------------------------------ scenes
scene "Setup: put all items on the shelf"
ros2 run ur5e_retail_gazebo reset_items

if [ "$VIEWER" = 1 ]; then
  ros2 run rqt_image_view rqt_image_view /perception/debug_image >/dev/null 2>&1 &
  echo "Camera window opened (perception result: boxes, names, 3D positions)."
fi

scene "Scene: the world (M1) - show the shelf, items, tote, camera and robot in Gazebo"
echo "  Turn the Gazebo view with the mouse. Items:"
python3 - <<'EOF'
from ur5e_retail_gazebo.scene import load_scene
s = load_scene()
for it in s.items:
    print(f'    {it.name:13s} {it.shape:9s} at ({it.xyz[0]:.2f}, {it.xyz[1]:+.2f}, {it.xyz[2]:.2f})')
print(f'    tote at ({s.drop_xyz[0]:.2f}, {s.drop_xyz[1]:+.2f})')
EOF

scene "Scene: perception (M2) - where are the items? (6D grasp poses from the RGB-D camera)"
python3 - <<'EOF'
import rclpy
from ur5e_retail_interfaces.srv import LocateItems
rclpy.init()
node = rclpy.create_node('demo_locate')
cli = node.create_client(LocateItems, '/perception/locate_items')
cli.wait_for_service(timeout_sec=30)
fut = cli.call_async(LocateItems.Request(names=[]))
rclpy.spin_until_future_complete(node, fut, timeout_sec=30)
res = fut.result()
if res is None:
    print('  no answer from perception')
else:
    for it in res.items:
        p = it.pose.pose.position
        print(f'    {it.name:13s} confidence {it.confidence:.2f}   grasp point '
              f'({p.x:.3f}, {p.y:+.3f}, {p.z:.3f}) in {it.pose.header.frame_id}')
node.destroy_node()
rclpy.shutdown()
EOF

scene "Scene: an order (M3) - ${ITEMS}"
echo "  Command:  ros2 run ur5e_retail_orchestrator send_order ${ITEMS}"
# shellcheck disable=SC2086
ros2 run ur5e_retail_orchestrator send_order ${ITEMS}
order_tree=$(ls -t /tmp/ur5e_order_trees/*.png 2>/dev/null | head -n 1)

scene "Scene: failure handling - an item that is not in the store (milk)"
echo "  Command:  ros2 run ur5e_retail_orchestrator send_order milk"
ros2 run ur5e_retail_orchestrator send_order milk

scene "Scene: the behaviour tree"
echo "  The full tree of every order is printed in the simulation terminal (scroll up)."
if [ -n "$order_tree" ]; then
  echo "  Picture of the order's behaviour tree: $order_tree"
  if [ "$VIEWER" = 1 ]; then
    python3 -c "import cv2,sys; i=cv2.imread(sys.argv[1]); cv2.imshow('behaviour tree', i); cv2.waitKey(0)" \
      "$order_tree" >/dev/null 2>&1 &
    echo "  (opened in a window; close it with any key)"
  fi
fi

echo
echo "${BOLD}Demo finished.${NORM}"

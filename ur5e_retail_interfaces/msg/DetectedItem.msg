# One item found by the perception pipeline.
string name                          # class label, e.g. "red_can"
float32 confidence                   # classifier probability, 0..1
# 6D grasp pose in the robot's world frame:
#   position    = centre of the item's visible front face (where the suction cup goes)
#   orientation = x-axis points INTO the item (approach direction), z-axis up
geometry_msgs/PoseStamped pose
geometry_msgs/Vector3 size           # estimated visible extent: x=depth seen, y=width, z=height [m]

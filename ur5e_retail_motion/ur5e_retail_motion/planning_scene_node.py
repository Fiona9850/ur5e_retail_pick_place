"""Publish the retail cell (pedestal, shelf, items, tote) as MoveIt collision objects.

Reads the same retail_scene.yaml that generated the Gazebo world, so MoveIt's collision
model always matches the simulation. Runs once and exits.
"""
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA

from ur5e_retail_gazebo.scene import load_scene


def _pose(xyz) -> Pose:
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in xyz)
    p.orientation.w = 1.0
    return p


def _color(obj_id, rgba) -> ObjectColor:
    return ObjectColor(id=obj_id, color=ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3]))


def build_planning_scene(scene, frame: str, include_items: bool) -> PlanningScene:
    ps = PlanningScene(is_diff=True)

    floor = CollisionObject(id='floor', operation=CollisionObject.ADD)
    floor.header.frame_id = frame
    floor.pose.orientation.w = 1.0
    floor.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[4.0, 4.0, 0.01]))
    floor.primitive_poses.append(_pose((0.0, 0.0, -0.006)))
    ps.world.collision_objects.append(floor)

    for model, boxes in scene.static_models.items():
        co = CollisionObject(id=model, operation=CollisionObject.ADD)
        co.header.frame_id = frame
        co.pose.orientation.w = 1.0
        for b in boxes:
            co.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(b.size)))
            co.primitive_poses.append(_pose(b.xyz))
        ps.world.collision_objects.append(co)
        ps.object_colors.append(_color(model, boxes[0].rgba))

    if include_items:
        for it in scene.items:
            co = CollisionObject(id=it.name, operation=CollisionObject.ADD)
            co.header.frame_id = frame
            co.pose.orientation.w = 1.0
            if it.shape == 'box':
                prim = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(it.dims))
            else:
                radius, length = it.dims
                prim = SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[length, radius])
            co.primitives.append(prim)
            co.primitive_poses.append(_pose(it.xyz))
            ps.world.collision_objects.append(co)
            ps.object_colors.append(_color(it.name, it.rgba))
    return ps


class PlanningScenePublisher(Node):
    def __init__(self):
        super().__init__('retail_planning_scene')
        self.declare_parameter('scene_file', '')
        self.declare_parameter('frame_id', 'world')
        self.declare_parameter('include_items', True)
        self.client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

    def run(self) -> bool:
        scene_file = self.get_parameter('scene_file').value or None
        frame = self.get_parameter('frame_id').value
        include_items = self.get_parameter('include_items').value
        ps = build_planning_scene(load_scene(scene_file), frame, include_items)

        self.get_logger().info('waiting for /apply_planning_scene (move_group) ...')
        if not self.client.wait_for_service(timeout_sec=300.0):
            self.get_logger().error('/apply_planning_scene not available')
            return False
        future = self.client.call_async(ApplyPlanningScene.Request(scene=ps))
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        ok = future.done() and future.result() is not None and future.result().success
        names = [co.id for co in ps.world.collision_objects]
        if ok:
            self.get_logger().info(f'planning scene applied: {names}')
        else:
            self.get_logger().error('failed to apply planning scene')
        return ok


def main():
    rclpy.init()
    node = PlanningScenePublisher()
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()

"""Small client to change MoveIt's planning scene (/apply_planning_scene).

Used during pick and place:
  * update_item: move an item's collision object to where the camera saw it
  * attach:      the item now moves with the gripper (MoveIt plans with it in hand)
  * detach + remove: the item was dropped into the tote
Like MoveItClient, it spins the node it was given while waiting.
"""
from typing import Optional, Sequence

import rclpy
from rclpy.executors import Executor, SingleThreadedExecutor
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, PlanningScene,
                             PlanningSceneWorld)
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

from .moveit_client import MoveItError


def item_primitive(item) -> SolidPrimitive:
    """Collision shape of a scene Item (cylinders: MoveIt wants [height, radius])."""
    if item.shape == 'box':
        return SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in item.dims])
    radius, length = item.dims
    return SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[float(length), float(radius)])


class PlanningSceneClient:
    def __init__(self, node: Node, frame: str = 'world', executor: Optional[Executor] = None):
        self.node = node
        self.frame = frame
        self.executor = executor or SingleThreadedExecutor()
        self._client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')

    def _apply(self, scene: PlanningScene, what: str) -> None:
        if not self._client.wait_for_service(timeout_sec=30.0):
            raise MoveItError('/apply_planning_scene not available')
        future = self._client.call_async(ApplyPlanningScene.Request(scene=scene))
        rclpy.spin_until_future_complete(self.node, future, executor=self.executor,
                                         timeout_sec=30.0)
        if not future.done() or future.result() is None or not future.result().success:
            raise MoveItError(f'planning scene update failed: {what}')

    def update_item(self, item, centre: Sequence[float]) -> None:
        """(Re)place the item's collision object, centred at `centre` (world frame)."""
        co = CollisionObject(id=item.name, operation=CollisionObject.ADD)
        co.header.frame_id = self.frame
        co.pose.orientation.w = 1.0
        p = Pose()
        p.position.x, p.position.y, p.position.z = (float(v) for v in centre)
        p.orientation.w = 1.0
        co.primitives.append(item_primitive(item))
        co.primitive_poses.append(p)
        self._apply(PlanningScene(is_diff=True, world=_world([co])), f'update {item.name}')

    def attach(self, name: str, link: str, touch_links: Sequence[str]) -> None:
        """Attach the existing world object `name` to `link` (it keeps its current pose)."""
        aco = AttachedCollisionObject(link_name=link, touch_links=list(touch_links))
        aco.object.id = name
        aco.object.operation = CollisionObject.ADD
        aco.object.header.frame_id = self.frame
        ps = PlanningScene(is_diff=True)
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects.append(aco)
        self._apply(ps, f'attach {name}')

    def detach_and_remove(self, name: str, link: str) -> None:
        """Detach `name` from the robot and delete it from the scene."""
        aco = AttachedCollisionObject(link_name=link)
        aco.object.id = name
        aco.object.operation = CollisionObject.REMOVE
        ps = PlanningScene(is_diff=True)
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects.append(aco)
        self._apply(ps, f'detach {name}')
        self.remove(name)

    def remove(self, name: str) -> None:
        co = CollisionObject(id=name, operation=CollisionObject.REMOVE)
        co.header.frame_id = self.frame
        try:
            self._apply(PlanningScene(is_diff=True, world=_world([co])), f'remove {name}')
        except MoveItError:
            pass   # it was not there: fine


def _world(objects) -> PlanningSceneWorld:
    return PlanningSceneWorld(collision_objects=list(objects))

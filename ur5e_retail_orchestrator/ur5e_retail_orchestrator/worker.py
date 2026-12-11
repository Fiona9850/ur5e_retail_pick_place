"""Everything the behaviour tree can DO, as plain blocking functions.

The worker owns its own ROS node. It is only used from one job thread at a time (the tree is
sequential), and it is never added to an executor: each call spins it until the reply arrives.
"""
import time
from typing import Dict, List, Optional

import rclpy
from rclpy.executors import SingleThreadedExecutor

from ur5e_retail_interfaces.srv import LocateItems, SetSuction
from ur5e_retail_motion.moveit_client import MoveItClient
from ur5e_retail_motion.pick_place import PickPlace, PickPlaceError
from ur5e_retail_motion.scene_client import PlanningSceneClient


class Worker:
    def __init__(self, scene, log, observe_pose: str = 'observe'):
        # wall clock on purpose: this node only waits for services/actions (see sim.launch.py)
        self.node = rclpy.create_node('orchestrator_worker')
        self.log = log
        self.scene = scene
        self.observe_pose = observe_pose
        # private executor: the orchestrator's main node already runs in the global one
        self.executor = SingleThreadedExecutor()
        self.moveit = MoveItClient(self.node, executor=self.executor)
        self.scene_client = PlanningSceneClient(self.node, executor=self.executor)
        self.pick_place = PickPlace(self.moveit, self.scene_client, scene, self.suction, log)
        self._locate = self.node.create_client(LocateItems, '/perception/locate_items')
        self._suction = self.node.create_client(SetSuction, '/gripper/set_suction')
        self.grasp: Dict[str, List[float]] = {}
        self._ready = False

    # ------------------------------------------------------------------ plumbing
    def _call(self, client, request, timeout: float, what: str):
        if not client.wait_for_service(timeout_sec=30.0):
            raise PickPlaceError(f'{what}: service not available')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, executor=self.executor,
                                         timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise PickPlaceError(f'{what}: no reply')
        return future.result()

    def ensure_ready(self) -> None:
        if not self._ready:
            self.log.info('waiting for MoveIt ...')
            self.moveit.wait_ready()
            self._ready = True

    # ------------------------------------------------------------------ actions
    def suction(self, on: bool, item: str) -> str:
        res = self._call(self._suction, SetSuction.Request(enable=on, item=item), 15.0, 'suction')
        if not res.success:
            raise PickPlaceError(f'suction {"on" if on else "off"}: {res.message}')
        return res.held_item

    def move_named(self, name: Optional[str] = None) -> None:
        self.ensure_ready()
        self.moveit.move_to_named(name or self.observe_pose)

    def locate(self, item: str, attempts: int = 3, settle: float = 1.5) -> List[float]:
        """Ask perception for the item's grasp point (camera needs a still arm)."""
        last = ''
        for _ in range(attempts):
            time.sleep(settle)   # let the camera deliver a frame taken after the arm stopped
            res = self._call(self._locate, LocateItems.Request(names=[item]), 30.0, 'locate')
            if res.success and res.items:
                p = res.items[0].pose.pose.position
                self.grasp[item] = [p.x, p.y, p.z]
                self.log.info(f'{item} seen at ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) '
                              f'confidence {res.items[0].confidence:.2f}')
                return self.grasp[item]
            last = res.message
        raise PickPlaceError(f'perception could not find {item}: {last}')

    def pick(self, item: str, on_step) -> None:
        self.ensure_ready()
        if item not in self.grasp:
            raise PickPlaceError(f'{item} has not been located')
        self.pick_place.pick(item, self.grasp.pop(item), on_step)

    def place(self, item: str, on_step) -> None:
        self.pick_place.place(item, on_step)

    def recover(self, item: Optional[str]) -> None:
        self.pick_place.recover(item)
        try:
            self.move_named()
        except Exception:
            # e.g. stuck near the shelf: go through the via point first
            self.move_named('shelf_front')
            self.move_named()

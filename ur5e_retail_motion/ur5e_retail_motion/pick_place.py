"""Pick an item from the shelf with the suction gripper and drop it into the tote.

Geometry (world frame, shelf in +x):
  grasp point g  = centre of the item's front face (from perception)
  via            = named pose "shelf_front" (between the tote side and the shelf)
  pre-grasp      = cup 10 cm in front of g, tool pointing into the shelf (+x)
  approach       = straight line until the cup is `gap` (3 mm) from the face
  suction ON     -> the gripper node checks contact and attaches the item in Gazebo
  MoveIt attach  -> the item's collision object now moves with the gripper
  lift + retreat = 1.5 cm up, then straight back out of the shelf
  place          = cup pointing down over a free slot of the tote, suction OFF

MoveIt plans for tool0; the cup face (suction_tcp) is `tool_length` further along tool z.
"""
from typing import Callable, Optional, Sequence

import numpy as np
from geometry_msgs.msg import Pose

from .moveit_client import (NAMED_POSES, TOOL_DOWN, TOOL_FORWARD, MoveItClient, MoveItError,
                            make_pose)
from .scene_client import PlanningSceneClient

TCP_LINK = 'suction_tcp'
TOUCH_LINKS = ['suction_body', 'suction_tcp', 'wrist_3_link']

# tote slots (x, y offsets from the tote centre): items lie along x after being turned down
TOTE_SLOTS = [(-0.04, -0.07), (0.04, 0.07), (-0.04, 0.07), (0.04, -0.07), (0.0, 0.0)]


class PickPlaceError(RuntimeError):
    pass


class PickPlace:
    def __init__(self, moveit: MoveItClient, scene_client: PlanningSceneClient, scene,
                 suction: Callable[[bool, str], str], log,
                 tool_length: float = 0.10, standoff: float = 0.10, gap: float = 0.003,
                 lift: float = 0.015, retreat: float = 0.20):
        """suction(on, item) -> held item name; raises PickPlaceError on failure."""
        self.moveit = moveit
        self.ps = scene_client
        self.scene = scene
        self.suction = suction
        self.log = log
        self.L = tool_length
        self.standoff = standoff
        self.gap = gap
        self.lift = lift
        self.retreat = retreat
        self.placed = 0

    # --------------------------------------------------------------- helpers
    def _tool0_forward(self, tcp: Sequence[float]) -> Pose:
        """tool0 pose that puts the cup face at `tcp`, tool pointing +x."""
        return make_pose((tcp[0] - self.L, tcp[1], tcp[2]), TOOL_FORWARD)

    def _tool0_down(self, tcp: Sequence[float]) -> Pose:
        """tool0 pose that puts the cup face at `tcp`, tool pointing down."""
        return make_pose((tcp[0], tcp[1], tcp[2] + self.L), TOOL_DOWN)

    # --------------------------------------------------------------- pick
    def pick(self, name: str, grasp_xyz: Sequence[float],
             on_step: Optional[Callable[[str], None]] = None) -> None:
        step = on_step or (lambda s: None)
        item = self.scene.item(name)
        g = np.asarray(grasp_xyz, dtype=float)
        # 1) tell MoveIt where the item really is (perceived pose). The item stands on a board,
        #    so never put its collision object into the board (that would block the retreat).
        board = max((t for t in self.scene.board_tops if t < g[2]), default=0.0)
        cz = max(g[2], board + item.height / 2.0 + 0.002)
        self.ps.update_item(item, (g[0] + item.depth_x / 2.0, g[1], cz))
        # 2) free-space move to the pre-grasp pose, via the point in front of the shelf
        step('pre-grasp')
        self.moveit.move_to_named('shelf_front')
        self.moveit.move_to_pose(self._tool0_forward(g - [self.standoff, 0, 0]),
                                 near=NAMED_POSES['shelf_front'])
        # 3) straight-line approach until the cup almost touches the front face
        step('approach')
        self.moveit.move_linear([self._tool0_forward(g - [self.gap, 0, 0])])
        # 4) suction on (the gripper node checks the contact)
        step('suction on')
        held = self.suction(True, name)
        if held != name:
            self.suction(False, '')
            raise PickPlaceError(f'gripper picked "{held}" instead of "{name}"')
        self.ps.attach(name, TCP_LINK, TOUCH_LINKS)
        # 5) lift a little, then pull straight out of the shelf
        step('retreat')
        up = g + [-self.gap, 0, self.lift]
        out = g + [-self.retreat, 0, self.lift]
        # 20 cm is the goal; at least 75% (15 cm, the item is then out of the shelf) is enough:
        # on the middle board the arm cannot pull back the full 20 cm
        self.moveit.move_linear([self._tool0_forward(up), self._tool0_forward(out)],
                                min_fraction=0.75)

    # --------------------------------------------------------------- place
    def place(self, name: str, on_step: Optional[Callable[[str], None]] = None) -> None:
        step = on_step or (lambda s: None)
        item = self.scene.item(name)
        dx, dy, dz = self.scene.drop_xyz
        ox, oy = TOTE_SLOTS[self.placed % len(TOTE_SLOTS)]
        # held by its front face and turned down, the item hangs depth_x below the cup;
        # release it ~8 cm above the tote floor
        release_z = dz + item.depth_x + 0.08
        step('move to tote')
        # straight to the tote: the retreat already pulled the item well out of the shelf
        # (going through "shelf_front" with an item in the cup failed: narrow space).
        # More planning time and tries: the item near the shelf makes this the hardest plan.
        # OMPL is random; a plan whose path brushes the shelf is refused and planned again.
        # Failing here costs the item (recovery drops it), so 6 tries instead of 3.
        self.moveit.move_to_pose(self._tool0_down((dx + ox, dy + oy, release_z + 0.06)),
                                 near=NAMED_POSES['observe'], planning_time=20.0, plan_tries=6)
        self.moveit.move_linear([self._tool0_down((dx + ox, dy + oy, release_z))])
        step('suction off')
        self.suction(False, '')
        self.ps.detach_and_remove(name, TCP_LINK)
        self.placed += 1
        step('leave tote')
        self.moveit.move_linear([self._tool0_down((dx + ox, dy + oy, release_z + 0.10))])

    # --------------------------------------------------------------- recovery
    def recover(self, name: Optional[str]) -> None:
        """After a failure: let go of everything and forget the item in MoveIt."""
        try:
            self.suction(False, '')
        except Exception as e:  # keep recovering
            self.log.warn(f'recover: suction off failed: {e}')
        if name:
            try:
                self.ps.detach_and_remove(name, TCP_LINK)
            except MoveItError as e:
                self.log.warn(f'recover: {e}')

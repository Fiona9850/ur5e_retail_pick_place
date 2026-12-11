"""Small synchronous client for MoveIt's move_group (no extra MoveIt Python bindings needed).

Uses the standard move_group interfaces:
  * /move_action             (moveit_msgs/action/MoveGroup)        plan + execute to a goal
  * /compute_cartesian_path  (moveit_msgs/srv/GetCartesianPath)    straight-line paths
  * /execute_trajectory      (moveit_msgs/action/ExecuteTrajectory)

The client spins the node it was given while waiting, with its OWN executor (not the global
one), so it also works inside a program whose main node is spun by rclpy.spin(). That node
must not be added to another executor.
"""
import math
import time
from typing import Callable, Dict, List, Optional, Sequence

import rclpy
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.executors import Executor, SingleThreadedExecutor
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

GROUP = 'ur_manipulator'
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

# Named joint configurations (radians), same order as JOINTS.
NAMED_POSES: Dict[str, Sequence[float]] = {
    # Parked over the tote, cup pointing down (tool0 27 cm above the tote floor): out of the
    # shelf camera's view, and high enough not to touch items already in the tote.
    # Found with IK. Also the start pose of the robot (see ur5e_retail.urdf.xacro).
    'observe': [-1.711, -1.095, 1.823, -2.298, -1.571, -3.282],
    # In front of the shelf, cup pointing into it (tool0 at 0.30, 0, 0.47), at a height between
    # two shelf boards so that a HELD item touches nothing either. Via point between the tote
    # and the shelf: a direct plan swung the arm backwards into the camera pole.
    'shelf_front': [-0.728, -1.222, 2.782, -1.56, 0.843, -1.571],
}
NAMED_POSES['ready'] = NAMED_POSES['observe']   # start / home pose

# MoveIt error codes worth simply trying again (planning starts from the current state):
# -1 PLANNING_FAILED, -2 INVALID_MOTION_PLAN, 99999 FAILURE: no good plan, nothing executed;
# -4 CONTROL_FAILED: on a busy PC MoveIt sometimes still thinks the previous trajectory is
#    running ("Cannot push a new trajectory while another is being executed")
RETRY_ERRORS = (-1, -2, -4, 99999)


def closest_equivalent(q: Sequence[float], ref: Sequence[float]) -> List[float]:
    """UR joints turn +-2 pi, so a joint value and the same value +-2 pi give the same pose.
    IK may return the 'long way round' one (e.g. base +4.6 rad instead of -1.7 rad); the plan
    to it then swings the arm behind the robot. Pick, per joint, the value nearest to `ref`.
    The elbow (+-pi limit) is never shifted."""
    out = []
    for i, (v, r) in enumerate(zip(q, ref)):
        if i != 2:
            v += 2 * math.pi * round((r - v) / (2 * math.pi))
        out.append(v)
    return out


def quat_from_rpy(roll: float, pitch: float, yaw: float) -> Quaternion:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return Quaternion(x=sr * cp * cy - cr * sp * sy,
                      y=cr * sp * cy + sr * cp * sy,
                      z=cr * cp * sy - sr * sp * cy,
                      w=cr * cp * cy + sr * sp * sy)


# Tool orientations in the world frame
TOOL_FORWARD = quat_from_rpy(0.0, math.pi / 2, 0.0)   # tool z-axis -> +x (into the shelf)
TOOL_DOWN = quat_from_rpy(math.pi, 0.0, 0.0)          # tool z-axis -> -z (into the tote)


def make_pose(xyz: Sequence[float], q: Quaternion) -> Pose:
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in xyz)
    p.orientation = q
    return p


class MoveItError(RuntimeError):
    pass


class MoveItClient:
    def __init__(self, node: Node, frame: str = 'world', ee_link: str = 'tool0',
                 velocity_scaling: float = 0.3, acceleration_scaling: float = 0.3,
                 executor: Optional[Executor] = None):
        self.node = node
        self.executor = executor or SingleThreadedExecutor()
        self.frame = frame
        self.ee_link = ee_link
        self.velocity_scaling = velocity_scaling
        self.acceleration_scaling = acceleration_scaling
        self._move = ActionClient(node, MoveGroup, '/move_action')
        self._execute = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
        self._cartesian = node.create_client(GetCartesianPath, '/compute_cartesian_path')
        self._ik = node.create_client(GetPositionIK, '/compute_ik')
        self.log = node.get_logger()

    # ------------------------------------------------------------------ helpers
    def wait_ready(self, timeout: float = 120.0) -> None:
        if not self._move.wait_for_server(timeout_sec=timeout):
            raise MoveItError('/move_action not available (is move_group running?)')
        if not self._execute.wait_for_server(timeout_sec=timeout):
            raise MoveItError('/execute_trajectory not available')
        if not self._cartesian.wait_for_service(timeout_sec=timeout):
            raise MoveItError('/compute_cartesian_path not available')
        if not self._ik.wait_for_service(timeout_sec=timeout):
            raise MoveItError('/compute_ik not available')

    def _spin(self, future, timeout: float, what: str):
        rclpy.spin_until_future_complete(self.node, future, executor=self.executor,
                                         timeout_sec=timeout)
        if not future.done():
            raise MoveItError(f'{what}: timed out after {timeout:.0f}s')
        return future.result()

    def _run_action(self, client: ActionClient, goal, timeout: float, what: str):
        handle = self._spin(client.send_goal_async(goal), 30.0, what + ' (send)')
        if handle is None or not handle.accepted:
            raise MoveItError(f'{what}: goal rejected')
        result = self._spin(handle.get_result_async(), timeout, what)
        code = result.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise MoveItError(f'{what}: failed with MoveIt error code {code}')
        return result.result

    def _base_request(self, goal: MoveGroup.Goal, planning_time: float) -> None:
        req = goal.request
        req.group_name = GROUP
        req.num_planning_attempts = 5
        req.allowed_planning_time = planning_time
        req.max_velocity_scaling_factor = self.velocity_scaling
        req.max_acceleration_scaling_factor = self.acceleration_scaling
        req.start_state.is_diff = True
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 2

    # ------------------------------------------------------------------ motions
    def move_to_joints(self, positions: Sequence[float], planning_time: float = 10.0,
                       timeout: float = 120.0, plan_tries: int = 3) -> None:
        goal = MoveGroup.Goal()
        self._base_request(goal, planning_time)
        c = Constraints(name='joint_goal')
        for name, pos in zip(JOINTS, positions):
            c.joint_constraints.append(JointConstraint(
                joint_name=name, position=float(pos), tolerance_above=0.005,
                tolerance_below=0.005, weight=1.0))
        goal.request.goal_constraints.append(c)
        # OMPL is random: when no plan is found, or the found plan fails MoveIt's final
        # collision check, plan again from the current state
        self._retry(lambda: self._run_action(self._move, goal, timeout, 'move_to_joints'),
                    plan_tries)

    def _retry(self, attempt: Callable[[], object], tries: int) -> None:
        for i in range(tries):
            try:
                attempt()
                return
            except MoveItError as e:
                if i == tries - 1 or not any(f'code {c}' in str(e) for c in RETRY_ERRORS):
                    raise
                self.log.warn(f'{e}; trying again ({i + 2}/{tries})')
                time.sleep(1.0)

    def move_to_named(self, name: str, **kw) -> None:
        self.log.info(f'moving to named pose "{name}"')
        self.move_to_joints(NAMED_POSES[name], **kw)

    def compute_ik(self, pose: Pose, link: Optional[str] = None, attempts: int = 5,
                   avoid_collisions: bool = True,
                   seed: Optional[Sequence[float]] = None) -> List[float]:
        """Collision-free joint solution for `link` at `pose`. The solver starts from `seed`
        (or the current state) and usually returns the solution closest to it."""
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = GROUP
        r.ik_link_name = link or self.ee_link
        r.avoid_collisions = avoid_collisions
        r.robot_state.is_diff = True   # keeps attached items in the collision check
        if seed is not None:
            r.robot_state.joint_state.name = list(JOINTS)
            r.robot_state.joint_state.position = [float(v) for v in seed]
        r.pose_stamped.header.frame_id = self.frame
        r.pose_stamped.pose = pose
        r.timeout.sec = 1
        for _ in range(attempts):
            res = self._spin(self._ik.call_async(req), 10.0, 'compute_ik')
            if res is not None and res.error_code.val == MoveItErrorCodes.SUCCESS:
                js = res.solution.joint_state
                by_name = dict(zip(js.name, js.position))
                return [by_name[j] for j in JOINTS]
        p = pose.position
        raise MoveItError(f'no IK solution for {r.ik_link_name} at ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})')

    def move_to_pose(self, pose: Pose, link: Optional[str] = None,
                     near: Optional[Sequence[float]] = None, **kw) -> None:
        """IK first, then a joint-space plan: more reliable than OMPL goal sampling.
        `near`: reference joints. IK starts its search there (so it finds the similar arm
        shape, not e.g. a flipped wrist), and the result is turned to the equivalent nearest it."""
        q = self.compute_ik(pose, link, seed=near)
        if near is not None:
            q = closest_equivalent(q, near)
        self.log.info(f'pose goal joints: {[round(v, 2) for v in q]}')
        self.move_to_joints(q, **kw)

    def move_to_pose_constraints(self, pose: Pose, link: Optional[str] = None,
                                 pos_tol: float = 0.005, ori_tol: float = 0.03,
                                 planning_time: float = 10.0, timeout: float = 120.0) -> None:
        """Alternative: let OMPL sample the goal from pose constraints."""
        link = link or self.ee_link
        goal = MoveGroup.Goal()
        self._base_request(goal, planning_time)
        pc = PositionConstraint(link_name=link, weight=1.0)
        pc.header.frame_id = self.frame
        region = BoundingVolume()
        region.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol]))
        region.primitive_poses.append(make_pose(
            (pose.position.x, pose.position.y, pose.position.z), Quaternion(w=1.0)))
        pc.constraint_region = region
        oc = OrientationConstraint(link_name=link, orientation=pose.orientation, weight=1.0,
                                   absolute_x_axis_tolerance=ori_tol,
                                   absolute_y_axis_tolerance=ori_tol,
                                   absolute_z_axis_tolerance=ori_tol)
        oc.header.frame_id = self.frame
        goal.request.goal_constraints.append(
            Constraints(name='pose_goal', position_constraints=[pc], orientation_constraints=[oc]))
        self._run_action(self._move, goal, timeout, f'move_to_pose({link})')

    def move_linear(self, waypoints: Sequence[Pose], link: Optional[str] = None,
                    min_fraction: float = 0.95, avoid_collisions: bool = True,
                    timeout: float = 60.0, tries: int = 2) -> None:
        """Straight-line (Cartesian) motion of `link` through the given poses.
        A retry computes the line again from wherever the arm is now."""
        self._retry(lambda: self._move_linear_once(waypoints, link, min_fraction,
                                                   avoid_collisions, timeout), tries)

    def _move_linear_once(self, waypoints, link, min_fraction, avoid_collisions, timeout):
        req = GetCartesianPath.Request()
        req.header.frame_id = self.frame
        req.start_state.is_diff = True
        req.group_name = GROUP
        req.link_name = link or self.ee_link
        req.waypoints = list(waypoints)
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = avoid_collisions
        req.max_velocity_scaling_factor = self.velocity_scaling * 0.5
        req.max_acceleration_scaling_factor = self.acceleration_scaling * 0.5
        res = self._spin(self._cartesian.call_async(req), 30.0, 'compute_cartesian_path')
        if res is None or res.fraction < min_fraction:
            frac = 0.0 if res is None else res.fraction
            raise MoveItError(f'cartesian path only {frac * 100:.0f}% feasible')
        goal = ExecuteTrajectory.Goal(trajectory=res.solution)
        self._run_action(self._execute, goal, timeout, 'execute_trajectory')

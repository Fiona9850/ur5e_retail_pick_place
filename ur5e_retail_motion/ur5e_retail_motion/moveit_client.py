"""Small synchronous client for MoveIt's move_group (no extra MoveIt Python bindings needed).

Uses the standard move_group interfaces:
  * /move_action             (moveit_msgs/action/MoveGroup)        plan + execute to a goal
  * /compute_cartesian_path  (moveit_msgs/srv/GetCartesianPath)    straight-line paths
  * /execute_trajectory      (moveit_msgs/action/ExecuteTrajectory)

The client spins the node it was given while waiting, so that node must NOT be added to
another executor.
"""
import math
from typing import Dict, List, Optional, Sequence

import rclpy
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

GROUP = 'ur_manipulator'
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

# Named joint configurations (radians), same order as JOINTS.
NAMED_POSES: Dict[str, Sequence[float]] = {
    # upright, clear of the shelf and of the camera's view
    'ready': [0.0, -1.57, 1.2, -1.2, -1.57, 0.0],
    # arm turned towards the tote
    # arm parked low over the tote, out of the shelf camera's view (found with IK, tested)
    'observe': [-1.711, -0.913, 1.865, -2.522, -1.571, -3.282],
}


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
                 velocity_scaling: float = 0.3, acceleration_scaling: float = 0.3):
        self.node = node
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
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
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
                       timeout: float = 120.0) -> None:
        goal = MoveGroup.Goal()
        self._base_request(goal, planning_time)
        c = Constraints(name='joint_goal')
        for name, pos in zip(JOINTS, positions):
            c.joint_constraints.append(JointConstraint(
                joint_name=name, position=float(pos), tolerance_above=0.005,
                tolerance_below=0.005, weight=1.0))
        goal.request.goal_constraints.append(c)
        self._run_action(self._move, goal, timeout, 'move_to_joints')

    def move_to_named(self, name: str, **kw) -> None:
        self.log.info(f'moving to named pose "{name}"')
        self.move_to_joints(NAMED_POSES[name], **kw)

    def compute_ik(self, pose: Pose, link: Optional[str] = None, attempts: int = 5,
                   avoid_collisions: bool = True) -> List[float]:
        """Collision-free joint solution for `link` at `pose` (seeded from the current state)."""
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = GROUP
        r.ik_link_name = link or self.ee_link
        r.avoid_collisions = avoid_collisions
        r.robot_state.is_diff = True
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

    def move_to_pose(self, pose: Pose, link: Optional[str] = None, **kw) -> None:
        """IK first, then a joint-space plan: more reliable than OMPL goal sampling."""
        self.move_to_joints(self.compute_ik(pose, link), **kw)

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
                    timeout: float = 60.0) -> None:
        """Straight-line (Cartesian) motion of `link` through the given poses."""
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

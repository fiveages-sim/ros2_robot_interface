"""Cartesian and joint-trajectory action clients."""

import logging
import math
import threading
import time
from typing import Any, Callable, List, NamedTuple, Optional, Tuple
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from arms_ros2_control_msgs.action import (
    CartesianTrajectory as CartesianTrajectoryAction,
    ExecuteLinear,
    JointTrajectory as JointTrajectoryAction,
    MovecUseIK,
)
from arms_ros2_control_msgs.msg import CartesianWaypoint, CircleMessage, JointWaypoint, LinearMessage
from arms_ros2_control_msgs.srv import ExecuteCircle
from ..utils.exceptions import ROS2NotConnectedError
from ..utils.quat_pose import quat_multiply, quat_normalize, rotate_vector_by_quat

logger = logging.getLogger(__name__)

_CIRCLE_MIN_ANGLE_RAD = 1.0e-3
_CIRCLE_MIN_DURATION_SEC = 0.01
_CIRCLE_MIN_RADIUS_M = 1.0e-4
_CIRCLE_MIN_POINT_DIST_M = 1.0e-5
_CIRCLE_MIN_CROSS_NORM = 1.0e-6

_CIRCLE_LIMIT_FIELDS = (
    "max_linear_velocity",
    "max_linear_acceleration",
    "max_linear_jerk",
    "max_angular_velocity",
    "max_angular_acceleration",
    "max_angular_jerk",
)


class CircleExecutionResult(NamedTuple):
    """Result of an OCS2/WBC ``ExecuteCircle`` service call.

    Inherits from ``tuple`` so ``ok, estimated_duration, message = iface.execute_circle(...)``
    unpacking remains compatible alongside attribute access.
    """

    success: bool
    estimated_duration: float
    message: str


class MotionActionMixin:
    """Cartesian and joint-trajectory action clients."""

    def wait_for_circle_service(self, arm: str = "left", timeout: float = 5.0) -> bool:
        """Wait for the OCS2/WBC ``ExecuteCircle`` service of the given arm."""
        _, client, _, _ = self._resolve_circle_arm(arm)
        if client is None:
            return False
        if client.service_is_ready():
            return True
        if timeout <= 0.0:
            return False
        return bool(client.wait_for_service(timeout_sec=float(timeout)))

    def wait_for_movel_action_server(self, timeout: float = 5.0) -> bool:
        """Wait for the configured parameterized MOVL action server."""
        if self.movel_action_client is None:
            return False
        return self.movel_action_client.wait_for_server(timeout_sec=timeout)

    def wait_for_movec_action_server(self, timeout: float = 5.0) -> bool:
        """Wait for the configured parameterized MOVC action server."""
        if self.movec_action_client is None:
            return False
        return self.movec_action_client.wait_for_server(timeout_sec=timeout)

    def wait_for_waist_lifting_pose_action_server(self, timeout: float = 5.0) -> bool:
        """等待腰部位姿 action server 可用。"""
        if not self._waist_lifting_control_allowed():
            return False
        if self.waist_lifting_pose_action_client is None:
            return False
        return self.waist_lifting_pose_action_client.wait_for_server(timeout_sec=timeout)

    def wait_for_joint_trajectory_action_server(self, timeout: float = 5.0) -> bool:
        """Wait for the configured parameterized MoveJ action server."""
        if self.joint_trajectory_action_client is None:
            return False
        return self.joint_trajectory_action_client.wait_for_server(timeout_sec=timeout)

    def wait_for_cartesian_trajectory_action_server(self, timeout: float = 5.0) -> bool:
        """Wait for the configured multi-point Cartesian trajectory action server."""
        if self.cartesian_trajectory_action_client is None:
            return False
        return self.cartesian_trajectory_action_client.wait_for_server(timeout_sec=timeout)

    def _wait_for_future_done(self, future: Any, timeout: float) -> bool:
        """Wait for a rclpy future while this interface node is spun by its executor."""
        if future.done():
            return True
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        return event.wait(timeout=max(0.0, timeout))

    def _send_motion_action_goal(
        self,
        action_client: ActionClient | None,
        goal_msg: Any,
        *,
        action_label: str,
        control_type: Optional[str] = "arm_joint",
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 30.0,
        wait_for_server_timeout: float = 5.0,
    ) -> Any:
        """Send a motion action goal and return the action result object."""
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        if action_client is None:
            raise ROS2NotConnectedError(f"{action_label} action client not initialized")
        if not action_client.wait_for_server(timeout_sec=wait_for_server_timeout):
            raise ROS2NotConnectedError(f"{action_label} action server is not available")

        if control_type is not None:
            self.auto_switch_fsm_for_control(control_type)

        def _feedback_adapter(feedback_msg: Any) -> None:
            if feedback_callback is not None:
                feedback_callback(feedback_msg.feedback)

        send_goal_future = action_client.send_goal_async(
            goal_msg,
            feedback_callback=_feedback_adapter if feedback_callback is not None else None,
        )
        if not self._wait_for_future_done(send_goal_future, wait_for_server_timeout):
            logger.error("%s action goal send timed out", action_label)
            return None

        goal_handle = send_goal_future.result()
        if goal_handle is None or not goal_handle.accepted:
            logger.error("%s action goal rejected", action_label)
            return None

        result_future = goal_handle.get_result_async()
        if not self._wait_for_future_done(result_future, timeout):
            logger.error("%s action result timed out, canceling goal", action_label)
            cancel_future = goal_handle.cancel_goal_async()
            self._wait_for_future_done(cancel_future, 2.0)
            return None

        result_response = result_future.result()
        result = result_response.result
        message = getattr(result, "message", "")
        estimated_duration = getattr(result, "estimated_duration", None)
        actual_duration = getattr(result, "actual_duration", None)
        if result_response.status != GoalStatus.STATUS_SUCCEEDED:
            logger.error(
                "%s action failed: status=%s, message=%s, estimated_duration=%s, actual_duration=%s",
                action_label,
                result_response.status,
                message,
                estimated_duration,
                actual_duration,
            )
        else:
            logger.info(
                "%s action succeeded: message=%s, estimated_duration=%s, actual_duration=%s",
                action_label,
                message,
                estimated_duration,
                actual_duration,
            )
        return result

    def convert_ee_frame_pose(
        self,
        pose: Pose,
        ee_frame: str,
        command_frame: str,
        timeout: float | None = None,
    ) -> Pose:
        return self._convert_eef_pose_to_tcp(
            pose, ee_frame, command_frame, timeout=timeout
        )

    def _convert_eef_pose_to_tcp(
        self,
        eef_pose_in_ref: Pose,
        eef_frame_name: str,
        tcp_frame_name: str,
        timeout: float | None = None,
    ) -> Pose:
        if eef_frame_name == tcp_frame_name:
            return eef_pose_in_ref
        tcp_in_eef = self.lookup_transform(
            eef_frame_name, tcp_frame_name, timeout=timeout
        )
        if tcp_in_eef is None:
            raise ValueError(
                f"无法查询 {tcp_frame_name} 在 {eef_frame_name} 下的变换，"
                "请确认 TF 树中存在该静态变换"
            )
        tcp_in_eef_translation = (
            tcp_in_eef.transform.translation.x,
            tcp_in_eef.transform.translation.y,
            tcp_in_eef.transform.translation.z,
        )
        tcp_in_eef_quaternion = (
            tcp_in_eef.transform.rotation.x,
            tcp_in_eef.transform.rotation.y,
            tcp_in_eef.transform.rotation.z,
            tcp_in_eef.transform.rotation.w,
        )
        eef_quaternion = (
            eef_pose_in_ref.orientation.x,
            eef_pose_in_ref.orientation.y,
            eef_pose_in_ref.orientation.z,
            eef_pose_in_ref.orientation.w,
        )
        offset_in_ref = rotate_vector_by_quat(tcp_in_eef_translation, eef_quaternion)
        tcp_quaternion = quat_normalize(quat_multiply(eef_quaternion, tcp_in_eef_quaternion))
        tcp_pose = Pose()
        tcp_pose.position.x = eef_pose_in_ref.position.x + offset_in_ref[0]
        tcp_pose.position.y = eef_pose_in_ref.position.y + offset_in_ref[1]
        tcp_pose.position.z = eef_pose_in_ref.position.z + offset_in_ref[2]
        tcp_pose.orientation.x = tcp_quaternion[0]
        tcp_pose.orientation.y = tcp_quaternion[1]
        tcp_pose.orientation.z = tcp_quaternion[2]
        tcp_pose.orientation.w = tcp_quaternion[3]
        return tcp_pose

    @staticmethod
    def _pose_from_pose_like(pose: Pose | PoseStamped) -> Pose:
        return pose.pose if isinstance(pose, PoseStamped) else pose

    @staticmethod
    def _point_from_value(value: Point | Tuple[float, float, float]) -> Point:
        if isinstance(value, Point):
            return value
        return Point(x=float(value[0]), y=float(value[1]), z=float(value[2]))

    @staticmethod
    def _vector3_from_value(value: Vector3 | Tuple[float, float, float]) -> Vector3:
        if isinstance(value, Vector3):
            return value
        return Vector3(x=float(value[0]), y=float(value[1]), z=float(value[2]))

    @staticmethod
    def _set_optional_float_field(msg: Any, field_name: str, value: Optional[float]) -> None:
        if value is not None:
            setattr(msg, field_name, float(value))

    @staticmethod
    def _set_optional_string_field(msg: Any, field_name: str, value: Optional[str]) -> None:
        if value is not None:
            setattr(msg, field_name, str(value))

    @staticmethod
    def _optional_float_array(value: Any, length: int, field_name: str) -> Optional[List[float]]:
        if value is None:
            return None
        if isinstance(value, (int, float)):
            return [float(value)] * length
        values = [float(v) for v in value]
        if len(values) != length:
            raise ValueError(
                f"{field_name} length mismatch: got {len(values)}, expected {length}"
            )
        return values

    def _build_joint_trajectory_goal(
        self, joint_names, waypoints, *, time_mode, movej_trajectory_duration, time_from_start,
        max_velocity, max_acceleration, max_jerk, blend_ratio_percent,
    ) -> Any:
        if not joint_names:
            raise ValueError("joint_names cannot be empty")
        if not waypoints:
            raise ValueError("waypoints cannot be empty")

        joint_count = len(joint_names)
        goal_msg = JointTrajectoryAction.Goal()
        goal_msg.joint_names = list(joint_names)
        goal_msg.time_mode = bool(time_mode)
        total = 0.0 if movej_trajectory_duration is None else float(movej_trajectory_duration)
        if not math.isfinite(total) or total < 0.0:
            raise ValueError("movej_trajectory_duration must be finite and nonnegative")
        goal_msg.movej_trajectory_duration = total
        stamps = None
        if time_from_start is not None:
            if len(time_from_start) != len(waypoints):
                raise ValueError("time_from_start length must match waypoints")
            stamps = []
            previous = 0
            previous_seconds = 0.0
            for value in time_from_start:
                seconds = float(value)
                if not math.isfinite(seconds) or not 0.0 <= seconds < 2_147_483_648 or seconds < previous_seconds:
                    raise ValueError("time_from_start must be finite and nonnegative")
                nanoseconds = round(seconds * 1_000_000_000)
                if nanoseconds < previous or nanoseconds // 1_000_000_000 > 2_147_483_647:
                    raise ValueError("time_from_start must be nondecreasing and fit ROS Duration")
                stamps.append(nanoseconds)
                previous = nanoseconds
                previous_seconds = seconds
        specified = stamps is not None and any(stamps)
        if total > 0.0 and specified:
            raise ValueError("movej_trajectory_duration and time_from_start are mutually exclusive")
        if not time_mode and (total > 0.0 or specified):
            raise ValueError("Constraint mode does not accept timing fields")

        velocity = self._optional_float_array(max_velocity, joint_count, "max_velocity")
        acceleration = self._optional_float_array(
            max_acceleration, joint_count, "max_acceleration"
        )
        jerk = self._optional_float_array(max_jerk, joint_count, "max_jerk")

        if blend_ratio_percent is None or np.isscalar(blend_ratio_percent):
            blend_ratios = [blend_ratio_percent] * len(waypoints)
        else:
            blend_ratios = list(blend_ratio_percent)
            if len(blend_ratios) != len(waypoints):
                raise ValueError("blend_ratio_percent length must match waypoints")
        goal_msg.use_waypoint_blend_ratio = blend_ratio_percent is not None
        for i, value in enumerate(blend_ratios):
            if goal_msg.use_waypoint_blend_ratio and value is None:
                raise ValueError("blend_ratio_percent list cannot contain None")
            if value is not None:
                value = float(value)
                if not math.isfinite(value) or not 0.0 <= value <= 1.0:
                    raise ValueError("blend_ratio_percent must be finite and within [0, 1]")
                blend_ratios[i] = value

        for i, positions in enumerate(waypoints):
            if len(positions) != joint_count:
                raise ValueError(
                    f"Waypoint {i} length mismatch: got {len(positions)}, expected {joint_count}"
                )
            waypoint = JointWaypoint()
            if blend_ratios[i] is not None:
                waypoint.blend_ratio_percent = blend_ratios[i]
            waypoint.position = [float(p) for p in positions]
            if stamps is not None:
                waypoint.time_from_start.sec, waypoint.time_from_start.nanosec = divmod(stamps[i], 1_000_000_000)
            if velocity is not None:
                waypoint.max_velocity = list(velocity)
            if acceleration is not None:
                waypoint.max_acceleration = list(acceleration)
            if jerk is not None:
                waypoint.max_jerk = list(jerk)
            goal_msg.waypoints.append(waypoint)

        return goal_msg

    def execute_joint_trajectory_action(
        self,
        joint_names: List[str],
        waypoints: List[List[float]],
        *,
        time_mode: bool = True,
        blend_ratio_percent: Any = None,
        movej_trajectory_duration: Optional[float] = None,
        time_from_start: Optional[List[float]] = None,
        max_velocity: Any = None,
        max_acceleration: Any = None,
        max_jerk: Any = None,
        auto_switch_fsm: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 30.0,
        wait_for_server_timeout: float = 5.0,
    ) -> Any:
        goal_msg = self._build_joint_trajectory_goal(
            joint_names, waypoints, time_mode=time_mode, movej_trajectory_duration=movej_trajectory_duration, time_from_start=time_from_start,
            max_velocity=max_velocity, max_acceleration=max_acceleration, max_jerk=max_jerk,
            blend_ratio_percent=blend_ratio_percent,
        )

        return self._send_motion_action_goal(
            self.joint_trajectory_action_client,
            goal_msg,
            action_label="MoveJ",
            control_type="arm_joint" if auto_switch_fsm else None,
            feedback_callback=feedback_callback,
            timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def wait_for_body_joint_trajectory_action_server(self, timeout: float = 5.0) -> bool:
        """等待独立分体腰部关节轨迹 Action。"""
        client = self.body_joint_trajectory_action_client
        return not self.is_wbc and client is not None and client.wait_for_server(timeout_sec=timeout)

    def execute_body_joint_trajectory_action(
        self, joint_names: List[str], waypoints: List[List[float]], *,
        blend_ratio_percent: Any = None,
        time_mode: bool = True, movej_trajectory_duration: Optional[float] = None,
        time_from_start: Optional[List[float]] = None,
        max_velocity: Any = None, max_acceleration: Any = None, max_jerk: Any = None,
        auto_switch_fsm: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 30.0, wait_for_server_timeout: float = 5.0,
    ) -> Any:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        if self.is_wbc:
            raise ValueError("WBC body trajectory requires execute_joint_trajectory_action()")
        goal_msg = self._build_joint_trajectory_goal(
            joint_names, waypoints, time_mode=time_mode, movej_trajectory_duration=movej_trajectory_duration, time_from_start=time_from_start,
            max_velocity=max_velocity, max_acceleration=max_acceleration, max_jerk=max_jerk,
            blend_ratio_percent=blend_ratio_percent,
        )

        return self._send_motion_action_goal(
            self.body_joint_trajectory_action_client, goal_msg,
            action_label="Body MoveJ",
            control_type="body_joint" if auto_switch_fsm else None,
            feedback_callback=feedback_callback, timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def execute_dual_arm_movej_action(
        self,
        left_arm_positions: List[float],
        right_arm_positions: List[float],
        *,
        duration: Optional[float] = None,
        time_mode: bool = True,
        blend_ratio_percent: Any = None,
        left_joint_names: Optional[List[str]] = None,
        right_joint_names: Optional[List[str]] = None,
        max_velocity: Any = None,
        max_acceleration: Any = None,
        max_jerk: Any = None,
        auto_switch_fsm: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 30.0,
        wait_for_server_timeout: float = 5.0,
    ) -> Any:
        if left_joint_names is None:
            left_joint_names = [
                "left_joint1", "left_joint2", "left_joint3", "left_joint4",
                "left_joint5", "left_joint6", "left_joint7",
            ]
        if right_joint_names is None:
            right_joint_names = [
                "right_joint1", "right_joint2", "right_joint3", "right_joint4",
                "right_joint5", "right_joint6", "right_joint7",
            ]
        joint_names = list(left_joint_names) + list(right_joint_names)
        positions = list(left_arm_positions) + list(right_arm_positions)
        return self.execute_joint_trajectory_action(
            joint_names,
            [positions],
            time_mode=time_mode,
            blend_ratio_percent=blend_ratio_percent,
            movej_trajectory_duration=duration,
            max_velocity=max_velocity,
            max_acceleration=max_acceleration,
            max_jerk=max_jerk,
            auto_switch_fsm=auto_switch_fsm,
            feedback_callback=feedback_callback,
            timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def execute_movel_action(
        self,
        arm_name: str,
        endpoint_pose: Pose | PoseStamped,
        *,
        # eef_frame_name: str,
        duration: float = 3.0,
        time_mode: bool = True,
        frame_id: Optional[str] = None,
        ik_type: Optional[str] = None,
        right_endpoint_pose: Optional[Pose | PoseStamped] = None,
        max_linear_velocity: Optional[float] = None,
        max_linear_acceleration: Optional[float] = None,
        max_linear_jerk: Optional[float] = None,
        max_angular_velocity: Optional[float] = None,
        max_angular_acceleration: Optional[float] = None,
        max_angular_jerk: Optional[float] = None,
        auto_switch_fsm: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 30.0,
        wait_for_server_timeout: float = 5.0,
    ) -> Any:
        goal_msg = ExecuteLinear.Goal()
        linear = LinearMessage()
        linear.arm_name = arm_name
        linear.duration = float(duration)
        linear.time_mode = bool(time_mode)
        self._set_optional_string_field(linear, "frame_id", frame_id)
        self._set_optional_string_field(linear, "ik_type", ik_type)
        self._set_optional_float_field(linear, "max_linear_velocity", max_linear_velocity)
        self._set_optional_float_field(linear, "max_linear_acceleration", max_linear_acceleration)
        self._set_optional_float_field(linear, "max_linear_jerk", max_linear_jerk)
        self._set_optional_float_field(linear, "max_angular_velocity", max_angular_velocity)
        self._set_optional_float_field(linear, "max_angular_acceleration", max_angular_acceleration)
        self._set_optional_float_field(linear, "max_angular_jerk", max_angular_jerk)
        # 直接赋值，不做坐标转换
        linear.endpoint = self._pose_from_pose_like(endpoint_pose)
        if right_endpoint_pose is not None:
            linear.right_endpoint = self._pose_from_pose_like(right_endpoint_pose)
        goal_msg.linear_params = linear
        return self._send_motion_action_goal(
            self.movel_action_client,
            goal_msg,
            action_label="MOVL",
            control_type="arm_joint" if auto_switch_fsm else None,
            feedback_callback=feedback_callback,
            timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def execute_movec_action_three_point(
        self,
        arm_name: str,
        midpoint_pose: Pose | PoseStamped,
        endpoint_pose: Pose | PoseStamped,
        rotate_angle: float = 0.0,
        *,
        duration: float = 6.0,
        time_mode: bool = False,
        frame_id: Optional[str] = None,
        ik_type: Optional[str] = None,
        use_slerp_for_orientation: bool = False,
        right_midpoint_pose: Optional[Pose | PoseStamped] = None,
        right_endpoint_pose: Optional[Pose | PoseStamped] = None,
        right_rotate_angle: float = 0.0,
        max_linear_velocity: Optional[float] = None,
        max_linear_acceleration: Optional[float] = None,
        max_linear_jerk: Optional[float] = None,
        max_angular_velocity: Optional[float] = None,
        max_angular_acceleration: Optional[float] = None,
        max_angular_jerk: Optional[float] = None,
        auto_switch_fsm: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 60.0,
        wait_for_server_timeout: float = 5.0,
    ) -> Any:
        """Execute parameterized MOVC through ``MovecUseIK`` action using three-point mode."""
        goal_msg = MovecUseIK.Goal()
        circle = CircleMessage()
        circle.arm_name = arm_name
        circle.duration = float(duration)
        circle.time_mode = bool(time_mode)
        self._set_optional_string_field(circle, "frame_id", frame_id)
        self._set_optional_string_field(circle, "ik_type", ik_type)
        circle.use_three_point_method = True
        circle.use_slerp_for_orientation = bool(use_slerp_for_orientation)
        circle.midpoint = self._pose_from_pose_like(midpoint_pose)
        circle.endpoint = self._pose_from_pose_like(endpoint_pose)
        circle.rotate_angle = float(rotate_angle)
        self._set_optional_float_field(circle, "max_linear_velocity", max_linear_velocity)
        self._set_optional_float_field(circle, "max_linear_acceleration", max_linear_acceleration)
        self._set_optional_float_field(circle, "max_linear_jerk", max_linear_jerk)
        self._set_optional_float_field(circle, "max_angular_velocity", max_angular_velocity)
        self._set_optional_float_field(circle, "max_angular_acceleration", max_angular_acceleration)
        self._set_optional_float_field(circle, "max_angular_jerk", max_angular_jerk)
        if right_midpoint_pose is not None:
            circle.right_midpoint = self._pose_from_pose_like(right_midpoint_pose)
        if right_endpoint_pose is not None:
            circle.right_endpoint = self._pose_from_pose_like(right_endpoint_pose)
        circle.right_rotate_angle = float(right_rotate_angle)
        goal_msg.circle_params = circle
        return self._send_motion_action_goal(
            self.movec_action_client,
            goal_msg,
            action_label="MOVC",
            control_type="arm_joint" if auto_switch_fsm else None,
            feedback_callback=feedback_callback,
            timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def execute_movec_action_parametric(
        self,
        arm_name: str,
        center: Point | Tuple[float, float, float],
        axis: Vector3 | Tuple[float, float, float],
        rotate_angle: float,
        *,
        endpoint_pose: Optional[Pose | PoseStamped] = None,
        duration: float = 6.0,
        time_mode: bool = False,
        frame_id: Optional[str] = None,
        ik_type: Optional[str] = None,
        use_slerp_for_orientation: bool = False,
        right_center: Optional[Point | Tuple[float, float, float]] = None,
        right_axis: Optional[Vector3 | Tuple[float, float, float]] = None,
        right_rotate_angle: float = 0.0,
        right_endpoint_pose: Optional[Pose | PoseStamped] = None,
        max_linear_velocity: Optional[float] = None,
        max_linear_acceleration: Optional[float] = None,
        max_linear_jerk: Optional[float] = None,
        max_angular_velocity: Optional[float] = None,
        max_angular_acceleration: Optional[float] = None,
        max_angular_jerk: Optional[float] = None,
        auto_switch_fsm: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 60.0,
        wait_for_server_timeout: float = 5.0,
    ) -> Any:
        """Execute parameterized MOVC through ``MovecUseIK`` action using center/axis/angle mode."""
        goal_msg = MovecUseIK.Goal()
        circle = CircleMessage()
        circle.arm_name = arm_name
        circle.duration = float(duration)
        circle.time_mode = bool(time_mode)
        self._set_optional_string_field(circle, "frame_id", frame_id)
        self._set_optional_string_field(circle, "ik_type", ik_type)
        circle.use_three_point_method = False
        circle.use_slerp_for_orientation = bool(use_slerp_for_orientation)
        circle.center = self._point_from_value(center)
        circle.axis = self._vector3_from_value(axis)
        circle.rotate_angle = float(rotate_angle)
        self._set_optional_float_field(circle, "max_linear_velocity", max_linear_velocity)
        self._set_optional_float_field(circle, "max_linear_acceleration", max_linear_acceleration)
        self._set_optional_float_field(circle, "max_linear_jerk", max_linear_jerk)
        self._set_optional_float_field(circle, "max_angular_velocity", max_angular_velocity)
        self._set_optional_float_field(circle, "max_angular_acceleration", max_angular_acceleration)
        self._set_optional_float_field(circle, "max_angular_jerk", max_angular_jerk)
        circle.endpoint.position = Point(x=0.0, y=0.0, z=0.0)
        if endpoint_pose is not None:
            circle.endpoint.orientation = self._pose_from_pose_like(endpoint_pose).orientation
        else:
            circle.endpoint.orientation = Quaternion(w=1.0, x=0.0, y=0.0, z=0.0)
        if right_center is not None:
            circle.right_center = self._point_from_value(right_center)
        if right_axis is not None:
            circle.right_axis = self._vector3_from_value(right_axis)
        circle.right_rotate_angle = float(right_rotate_angle)
        circle.right_endpoint.position = Point(x=0.0, y=0.0, z=0.0)
        if right_endpoint_pose is not None:
            circle.right_endpoint.orientation = self._pose_from_pose_like(right_endpoint_pose).orientation
        elif arm_name == "both":
            circle.right_endpoint.orientation = Quaternion(w=1.0, x=0.0, y=0.0, z=0.0)
        goal_msg.circle_params = circle
        return self._send_motion_action_goal(
            self.movec_action_client,
            goal_msg,
            action_label="MOVC",
            control_type="arm_joint" if auto_switch_fsm else None,
            feedback_callback=feedback_callback,
            timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def _copy_pose(self, src: Pose, dst: Pose) -> None:
        """Copy pose data from src to dst."""
        dst.position.x = src.position.x
        dst.position.y = src.position.y
        dst.position.z = src.position.z
        dst.orientation.x = src.orientation.x
        dst.orientation.y = src.orientation.y
        dst.orientation.z = src.orientation.z
        dst.orientation.w = src.orientation.w

    def _build_cartesian_trajectory_goal(
        self,
        left_poses: List[Pose | PoseStamped],
        right_poses: List[Pose | PoseStamped],
        *,
        frame_id: Optional[str] = "arm_base",
        time_mode: bool = True,
        trajectory_duration: Optional[float] = None,
        blend_ratio_percent: Any = None,
        left_time_from_start: Optional[List[float]] = None,
        right_time_from_start: Optional[List[float]] = None,
        max_linear_velocity: Optional[float] = None,
        max_linear_acceleration: Optional[float] = None,
        max_linear_jerk: Optional[float] = None,
        max_angular_velocity: Optional[float] = None,
        max_angular_acceleration: Optional[float] = None,
        max_angular_jerk: Optional[float] = None,
        ik_type: Optional[str] = None,
    ) -> Any:
        if not left_poses and not right_poses:
            raise ValueError("At least one of left_poses or right_poses must not be empty")

        goal_msg = CartesianTrajectoryAction.Goal()
        goal_msg.time_mode = bool(time_mode)
        total = 0.0 if trajectory_duration is None else float(trajectory_duration)
        if not math.isfinite(total) or total < 0.0:
            raise ValueError("trajectory_duration must be finite and nonnegative")
        goal_msg.trajectory_duration = total
        if ik_type is not None:
            goal_msg.ik_type = str(ik_type)

        def _parse_stamps(stamps_in: Optional[List[float]], count: int, label: str) -> Optional[List[int]]:
            if stamps_in is None:
                return None
            if len(stamps_in) != count:
                raise ValueError(f"{label} length must match waypoints ({len(stamps_in)} != {count})")
            stamps_ns: List[int] = []
            prev_ns = 0
            prev_s = 0.0
            for val in stamps_in:
                sec = float(val)
                if not math.isfinite(sec) or not 0.0 <= sec < 2_147_483_648 or sec < prev_s:
                    raise ValueError(f"{label} must be finite, nonnegative, and nondecreasing")
                ns = round(sec * 1_000_000_000)
                if ns < prev_ns or ns // 1_000_000_000 > 2_147_483_647:
                    raise ValueError(f"{label} must be nondecreasing and fit ROS Duration")
                stamps_ns.append(ns)
                prev_ns = ns
                prev_s = sec
            return stamps_ns

        left_stamps = _parse_stamps(left_time_from_start, len(left_poses), "left_time_from_start")
        right_stamps = _parse_stamps(right_time_from_start, len(right_poses), "right_time_from_start")
        has_stamps = (left_stamps is not None and any(left_stamps)) or (
            right_stamps is not None and any(right_stamps)
        )
        if total > 0.0 and has_stamps:
            raise ValueError("trajectory_duration and time_from_start are mutually exclusive")
        if not time_mode and (total > 0.0 or has_stamps):
            raise ValueError("Constraint mode does not accept timing fields")

        def _resolve_blend_ratios(count: int, raw_blend: Any) -> List[Optional[float]]:
            if count == 0:
                return []
            if raw_blend is None or np.isscalar(raw_blend):
                vals = [raw_blend] * count
            else:
                vals = list(raw_blend)
                if len(vals) != count:
                    raise ValueError(f"blend_ratio_percent length must match waypoints ({len(vals)} != {count})")
            resolved: List[Optional[float]] = []
            for v in vals:
                if v is None:
                    resolved.append(None)
                else:
                    fv = float(v)
                    if not math.isfinite(fv) or not 0.0 <= fv <= 1.0:
                        raise ValueError("blend_ratio_percent must be finite and within [0, 1]")
                    resolved.append(fv)
            return resolved

        if isinstance(blend_ratio_percent, tuple) and len(blend_ratio_percent) == 2:
            left_blend_raw, right_blend_raw = blend_ratio_percent
            use_wp_blend = left_blend_raw is not None or right_blend_raw is not None
        else:
            use_wp_blend = blend_ratio_percent is not None
            left_blend_raw = blend_ratio_percent if left_poses else None
            right_blend_raw = blend_ratio_percent if right_poses else None

        left_blends = _resolve_blend_ratios(len(left_poses), left_blend_raw)
        right_blends = _resolve_blend_ratios(len(right_poses), right_blend_raw)
        if use_wp_blend and (
            any(v is None for v in left_blends) or any(v is None for v in right_blends)
        ):
            raise ValueError("blend_ratio_percent cannot contain None when explicitly specified")
        goal_msg.use_waypoint_blend_ratio = use_wp_blend

        stamp_now = (
            self.robot_node.get_clock().now().to_msg()
            if getattr(self, "robot_node", None) is not None
            else None
        )

        def _build_waypoints(
            poses: List[Pose | PoseStamped],
            blends: List[Optional[float]],
            stamps: Optional[List[int]],
        ) -> List[CartesianWaypoint]:
            result_wps: List[CartesianWaypoint] = []
            for idx, pose in enumerate(poses):
                ps = PoseStamped()
                if frame_id is not None:
                    ps.header.frame_id = frame_id
                elif isinstance(pose, PoseStamped):
                    ps.header.frame_id = pose.header.frame_id
                else:
                    ps.header.frame_id = ""
                if stamp_now is not None:
                    ps.header.stamp = stamp_now
                ps.pose = pose.pose if isinstance(pose, PoseStamped) else pose

                wp = CartesianWaypoint()
                wp.pose = ps
                if blends[idx] is not None:
                    wp.blend_ratio_percent = blends[idx]
                if stamps is not None:
                    wp.time_from_start.sec, wp.time_from_start.nanosec = divmod(
                        stamps[idx], 1_000_000_000
                    )
                self._set_optional_float_field(wp, "max_linear_velocity", max_linear_velocity)
                self._set_optional_float_field(wp, "max_linear_acceleration", max_linear_acceleration)
                self._set_optional_float_field(wp, "max_linear_jerk", max_linear_jerk)
                self._set_optional_float_field(wp, "max_angular_velocity", max_angular_velocity)
                self._set_optional_float_field(wp, "max_angular_acceleration", max_angular_acceleration)
                self._set_optional_float_field(wp, "max_angular_jerk", max_angular_jerk)
                result_wps.append(wp)
            return result_wps

        goal_msg.left_waypoints = _build_waypoints(left_poses, left_blends, left_stamps)
        goal_msg.right_waypoints = _build_waypoints(right_poses, right_blends, right_stamps)
        return goal_msg

    def execute_cartesian_trajectory_action(
        self,
        left_poses: List[Pose | PoseStamped],
        right_poses: List[Pose | PoseStamped],
        *,
        frame_id: Optional[str] = "arm_base",
        time_mode: bool = True,
        trajectory_duration: Optional[float] = None,
        blend_ratio_percent: Any = None,
        left_time_from_start: Optional[List[float]] = None,
        right_time_from_start: Optional[List[float]] = None,
        max_linear_velocity: Optional[float] = None,
        max_linear_acceleration: Optional[float] = None,
        max_linear_jerk: Optional[float] = None,
        max_angular_velocity: Optional[float] = None,
        max_angular_acceleration: Optional[float] = None,
        max_angular_jerk: Optional[float] = None,
        use_ik: bool = False,
        ik_type: Optional[str] = None,
        auto_switch_fsm: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 60.0,
        wait_for_server_timeout: float = 5.0,
    ) -> Any:
        """Execute a multi-waypoint SE(3) Cartesian trajectory with automatic corner smoothing."""
        goal_msg = self._build_cartesian_trajectory_goal(
            left_poses,
            right_poses,
            frame_id=frame_id,
            time_mode=time_mode,
            trajectory_duration=trajectory_duration,
            blend_ratio_percent=blend_ratio_percent,
            left_time_from_start=left_time_from_start,
            right_time_from_start=right_time_from_start,
            max_linear_velocity=max_linear_velocity,
            max_linear_acceleration=max_linear_acceleration,
            max_linear_jerk=max_linear_jerk,
            max_angular_velocity=max_angular_velocity,
            max_angular_acceleration=max_angular_acceleration,
            max_angular_jerk=max_angular_jerk,
            ik_type=ik_type,
        )

        if left_poses and self.left_arm_handler:
            self.left_arm_handler.latest_target_pose = None
        if right_poses and self.right_arm_handler:
            self.right_arm_handler.latest_target_pose = None

        control_type = None
        if auto_switch_fsm:
            control_type = "arm_joint" if use_ik else "arm_pose"

        return self._send_motion_action_goal(
            self.cartesian_trajectory_action_client,
            goal_msg,
            action_label="CartesianTrajectory",
            control_type=control_type,
            feedback_callback=feedback_callback,
            timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def execute_path(
        self,
        left_poses: List[Pose | PoseStamped],
        right_poses: List[Pose | PoseStamped],
        trajectory_duration: float = 0.0,
        frame_id: Optional[str] = "arm_base",
        *,
        blend_ratio_percent: Any = None,
        time_mode: bool = True,
        use_ik: bool = False,
        ik_type: Optional[str] = None,
        auto_switch_fsm: bool = True,
        wait_for_result: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 60.0,
        wait_for_server_timeout: float = 5.0,
    ) -> bool:
        """Execute a multi-waypoint Cartesian path via the CartesianTrajectory action."""
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        if right_poses and not self.config.right_end_effector_target_topic:
            raise ROS2NotConnectedError(
                "Right arm Cartesian path requires dual-arm mode. Right end-effector target topic not configured."
            )

        if wait_for_result:
            result = self.execute_cartesian_trajectory_action(
                left_poses=left_poses,
                right_poses=right_poses,
                frame_id=frame_id,
                time_mode=time_mode,
                trajectory_duration=trajectory_duration,
                blend_ratio_percent=blend_ratio_percent,
                use_ik=use_ik,
                ik_type=ik_type,
                auto_switch_fsm=auto_switch_fsm,
                feedback_callback=feedback_callback,
                timeout=timeout,
                wait_for_server_timeout=wait_for_server_timeout,
            )
            return bool(result is not None and getattr(result, "success", False))

        client = self.cartesian_trajectory_action_client
        if client is None:
            raise ROS2NotConnectedError("CartesianTrajectory action client not initialized")
        if not client.wait_for_server(timeout_sec=wait_for_server_timeout):
            raise ROS2NotConnectedError("CartesianTrajectory action server is not available")

        goal_msg = self._build_cartesian_trajectory_goal(
            left_poses,
            right_poses,
            frame_id=frame_id,
            time_mode=time_mode,
            trajectory_duration=trajectory_duration,
            blend_ratio_percent=blend_ratio_percent,
            ik_type=ik_type,
        )
        if auto_switch_fsm:
            self.auto_switch_fsm_for_control("arm_joint" if use_ik else "arm_pose")
        if left_poses and self.left_arm_handler:
            self.left_arm_handler.latest_target_pose = None
        if right_poses and self.right_arm_handler:
            self.right_arm_handler.latest_target_pose = None

        send_future = client.send_goal_async(goal_msg)
        if not self._wait_for_future_done(send_future, wait_for_server_timeout):
            logger.error("CartesianTrajectory action goal send timed out")
            return False
        goal_handle = send_future.result()
        return bool(goal_handle is not None and goal_handle.accepted)

    def execute_left_path(
        self,
        left_poses: List[Pose | PoseStamped],
        trajectory_duration: float = 0.0,
        frame_id: Optional[str] = "arm_base",
        *,
        blend_ratio_percent: Any = None,
        time_mode: bool = True,
        use_ik: bool = False,
        ik_type: Optional[str] = None,
        auto_switch_fsm: bool = True,
        wait_for_result: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 60.0,
        wait_for_server_timeout: float = 5.0,
    ) -> bool:
        """Execute a left-arm Cartesian path while the right arm keeps its current reference."""
        return self.execute_path(
            left_poses=left_poses,
            right_poses=[],
            trajectory_duration=trajectory_duration,
            frame_id=frame_id,
            blend_ratio_percent=blend_ratio_percent,
            time_mode=time_mode,
            use_ik=use_ik,
            ik_type=ik_type,
            auto_switch_fsm=auto_switch_fsm,
            wait_for_result=wait_for_result,
            feedback_callback=feedback_callback,
            timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def execute_right_path(
        self,
        right_poses: List[Pose | PoseStamped],
        trajectory_duration: float = 0.0,
        frame_id: Optional[str] = "arm_base",
        *,
        blend_ratio_percent: Any = None,
        time_mode: bool = True,
        use_ik: bool = False,
        ik_type: Optional[str] = None,
        auto_switch_fsm: bool = True,
        wait_for_result: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 60.0,
        wait_for_server_timeout: float = 5.0,
    ) -> bool:
        """Execute a right-arm Cartesian path while the left arm keeps its current reference."""
        return self.execute_path(
            left_poses=[],
            right_poses=right_poses,
            trajectory_duration=trajectory_duration,
            frame_id=frame_id,
            blend_ratio_percent=blend_ratio_percent,
            time_mode=time_mode,
            use_ik=use_ik,
            ik_type=ik_type,
            auto_switch_fsm=auto_switch_fsm,
            wait_for_result=wait_for_result,
            feedback_callback=feedback_callback,
            timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def _resolve_circle_arm(self, arm: str) -> Tuple[str, Any, Any, str]:
        arm_norm = str(arm).strip().lower()
        if arm_norm == "left":
            return (
                "left",
                self.left_circle_client,
                self.left_arm_handler,
                self.config.left_circle_service_name or "execute_left_circle",
            )
        if arm_norm == "right":
            return (
                "right",
                self.right_circle_client,
                self.right_arm_handler,
                self.config.right_circle_service_name or "execute_right_circle",
            )
        raise ValueError(f"arm must be 'left' or 'right', got {arm!r}")

    @staticmethod
    def _normalize_frame_id(frame_id: Optional[str]) -> Optional[str]:
        if frame_id is None:
            return None
        cleaned = str(frame_id).strip().lstrip("/")
        return cleaned or None

    @staticmethod
    def _finite_vec3(value: Any, field_name: str) -> Tuple[float, float, float]:
        if isinstance(value, (Point, Vector3)):
            coords = (float(value.x), float(value.y), float(value.z))
        else:
            try:
                if len(value) != 3:
                    raise ValueError
                coords = (float(value[0]), float(value[1]), float(value[2]))
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{field_name} must be a 3D vector or Point/Vector3") from exc
        if not all(math.isfinite(v) for v in coords):
            raise ValueError(f"{field_name} must contain only finite numbers, got {coords!r}")
        return coords

    @classmethod
    def _finite_pose_parts(
        cls, pose_like: Pose | PoseStamped, field_name: str
    ) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
        pose = cls._pose_from_pose_like(pose_like)
        pos = (float(pose.position.x), float(pose.position.y), float(pose.position.z))
        quat_raw = (
            float(pose.orientation.x),
            float(pose.orientation.y),
            float(pose.orientation.z),
            float(pose.orientation.w),
        )
        if not all(math.isfinite(v) for v in pos + quat_raw):
            raise ValueError(f"{field_name} contains non-finite position or orientation values")
        q_norm = math.sqrt(sum(c * c for c in quat_raw))
        if q_norm < 1e-9:
            raise ValueError(f"{field_name} orientation quaternion cannot have zero norm")
        quat = (
            quat_raw[0] / q_norm,
            quat_raw[1] / q_norm,
            quat_raw[2] / q_norm,
            quat_raw[3] / q_norm,
        )
        return pos, quat

    @staticmethod
    def _tf_translation_and_quat(
        transform: Any,
    ) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
        t = transform.transform.translation
        r = transform.transform.rotation
        return (
            (float(t.x), float(t.y), float(t.z)),
            quat_normalize((float(r.x), float(r.y), float(r.z), float(r.w))),
        )

    @classmethod
    def _transform_point_with_tf(
        cls, point: Tuple[float, float, float], transform: Any
    ) -> Tuple[float, float, float]:
        trans, q_tf = cls._tf_translation_and_quat(transform)
        rot = rotate_vector_by_quat(point, q_tf)
        return (rot[0] + trans[0], rot[1] + trans[1], rot[2] + trans[2])

    @classmethod
    def _transform_vector_with_tf(
        cls, vec: Tuple[float, float, float], transform: Any
    ) -> Tuple[float, float, float]:
        _, q_tf = cls._tf_translation_and_quat(transform)
        return rotate_vector_by_quat(vec, q_tf)

    @classmethod
    def _transform_quat_with_tf(
        cls, quat_xyzw: Tuple[float, float, float, float], transform: Any
    ) -> Tuple[float, float, float, float]:
        _, q_tf = cls._tf_translation_and_quat(transform)
        return quat_normalize(quat_multiply(q_tf, quat_xyzw))

    def _wait_for_circle_arrival(
        self,
        arm_norm: str,
        svc_label: str,
        result: CircleExecutionResult,
        *,
        fallback_duration: float,
        wait_timeout: Optional[float],
        min_wait_ratio: float,
        pose_threshold: Optional[float],
        orient_threshold: Optional[float],
        poll_period: float,
        time_now_fn: Optional[Callable[[], float]],
        sleep_fn: Optional[Callable[[float], None]],
    ) -> CircleExecutionResult:
        now_fn = time_now_fn or time.monotonic
        wait_fn = sleep_fn or time.sleep
        est_eff = result.estimated_duration if result.estimated_duration > 0.0 else float(fallback_duration)
        ratio = max(0.0, min(1.0, float(min_wait_ratio)))
        min_wait = max(0.0, est_eff * ratio)
        total_timeout = (
            float(wait_timeout)
            if wait_timeout is not None
            else max(min_wait + 0.5, est_eff + 3.0)
        )
        if not math.isfinite(total_timeout) or total_timeout < 0.0:
            raise ValueError(f"wait_timeout must be finite and nonnegative, got {wait_timeout!r}")
        step = max(0.01, float(poll_period))

        start = float(now_fn())
        capped_min_wait = min(min_wait, total_timeout)
        while True:
            elapsed = max(0.0, float(now_fn()) - start)
            if elapsed >= capped_min_wait:
                break
            wait_fn(min(step, capped_min_wait - elapsed))

        elapsed = max(0.0, float(now_fn()) - start)
        remaining = max(0.0, total_timeout - elapsed)
        arrival = self.wait_until_arrive(
            part=f"{arm_norm}_arm",
            timeout=remaining,
            poll_period=step,
            arm_pose_threshold=pose_threshold,
            arm_orient_threshold=orient_threshold,
            time_now_fn=now_fn,
            sleep_fn=wait_fn,
        )
        if arrival.get("arrived"):
            return result

        elapsed_total = max(0.0, float(now_fn()) - start)
        detail = arrival.get("result") if isinstance(arrival, dict) else None
        extra = ""
        if isinstance(detail, dict):
            pos_d = detail.get("position_distance")
            ori_d = detail.get("orientation_angle_deg")
            if pos_d is not None and ori_d is not None:
                extra = f", pos_err={pos_d:.4f}m, ori_err={ori_d:.2f}deg"
        timeout_msg = (
            f"{svc_label} timed out waiting for {arm_norm} arm arrival "
            f"after {elapsed_total:.2f}s (est={est_eff:.2f}s{extra})"
        )
        logger.warning(timeout_msg)
        return CircleExecutionResult(False, result.estimated_duration, timeout_msg)

    def execute_circle(
        self,
        arm: str,
        *,
        center: Optional[Point | Tuple[float, float, float]] = None,
        axis: Optional[Vector3 | Tuple[float, float, float]] = None,
        rotate_angle: float = 0.0,
        midpoint_pose: Optional[Pose | PoseStamped] = None,
        endpoint_pose: Optional[Pose | PoseStamped] = None,
        use_three_point: bool = False,
        use_slerp_for_orientation: bool = False,
        project_center_to_start_plane: bool = True,
        duration: float = 3.0,
        time_mode: bool = True,
        frame_id: Optional[str] = None,
        max_linear_velocity: Optional[float] = None,
        max_linear_acceleration: Optional[float] = None,
        max_linear_jerk: Optional[float] = None,
        max_angular_velocity: Optional[float] = None,
        max_angular_acceleration: Optional[float] = None,
        max_angular_jerk: Optional[float] = None,
        auto_switch_fsm: bool = True,
        service_timeout: float = 5.0,
        tf_timeout: float = 0.5,
        wait: bool = False,
        wait_timeout: Optional[float] = None,
        min_wait_ratio: float = 0.8,
        pose_threshold: Optional[float] = None,
        orient_threshold: Optional[float] = None,
        poll_period: float = 0.05,
        time_now_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
    ) -> CircleExecutionResult:
        """Execute a smooth OCS2/WBC circular-arc trajectory via ``execute_{left,right}_circle``.

        Calls ``PoseBasedReferenceManager``'s ``ExecuteCircle`` service, which
        plans a jerk-limited Double-S circular trajectory (``CircularCurver``)
        and publishes a continuous ``TargetTrajectories`` to OCS2/WBC.

        Client-side safeguards compensate for ``PoseBasedReferenceManager`` /
        ``CircularCurver`` quirks without modifying C++:
        - Resolves default ``frame_id`` from ``PoseStamped`` or the arm handler's
          controller frame, and pre-transforms cross-frame inputs (including
          ``endpoint_pose`` orientation) into the controller frame before calling.
        - Accepts signed ``rotate_angle`` in parametric mode (negative angle flips
          ``axis``) and optionally projects ``center`` onto the start-pose plane
          orthogonal to ``axis`` so ``CircularCurver`` uses an orthonormal frame.
        - Validates degenerate radii, tiny angles, collinear three-point inputs,
          and speed-mode limits before dispatch.
        - Returns :class:`CircleExecutionResult` (tuple-compatible
          ``(success, estimated_duration, message)``); pass ``wait=True`` to block
          until arrival.
        """
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        arm_norm, client, handler, svc_label = self._resolve_circle_arm(arm)
        if client is None:
            raise ROS2NotConnectedError(f"{svc_label} client not initialized")

        # Validate timing and motion limits before touching FSM or ROS state.
        duration_f = float(duration)
        if not math.isfinite(duration_f):
            raise ValueError(f"duration must be finite, got {duration!r}")
        if time_mode and duration_f <= _CIRCLE_MIN_DURATION_SEC:
            raise ValueError(
                f"time_mode=True requires duration > {_CIRCLE_MIN_DURATION_SEC}s, got {duration_f}"
            )
        if not time_mode and duration_f < 0.0:
            raise ValueError(f"duration must be nonnegative, got {duration_f}")

        limit_values: dict[str, Optional[float]] = {
            "max_linear_velocity": max_linear_velocity,
            "max_linear_acceleration": max_linear_acceleration,
            "max_linear_jerk": max_linear_jerk,
            "max_angular_velocity": max_angular_velocity,
            "max_angular_acceleration": max_angular_acceleration,
            "max_angular_jerk": max_angular_jerk,
        }
        provided_limits: list[str] = []
        for field_name in _CIRCLE_LIMIT_FIELDS:
            val = limit_values[field_name]
            if val is not None:
                val_f = float(val)
                if not math.isfinite(val_f) or val_f <= 0.0:
                    raise ValueError(f"{field_name} must be finite and > 0, got {val!r}")
                limit_values[field_name] = val_f
                provided_limits.append(field_name)

        if not time_mode:
            missing = [f for f in _CIRCLE_LIMIT_FIELDS if limit_values[f] is None]
            if missing:
                raise ValueError(
                    "time_mode=False (speed mode) requires all six positive motion limits; "
                    f"missing: {', '.join(missing)}"
                )
        elif 0 < len(provided_limits) < len(_CIRCLE_LIMIT_FIELDS):
            logger.warning(
                "%s: only %d/6 max_* limits provided in time_mode=True (%s); "
                "PoseBasedReferenceManager applies limit overrides only when all 6 are positive",
                svc_label,
                len(provided_limits),
                ", ".join(provided_limits),
            )

        service_timeout_f = float(service_timeout)
        if not math.isfinite(service_timeout_f) or service_timeout_f <= 0.0:
            raise ValueError(f"service_timeout must be finite and > 0, got {service_timeout!r}")

        # Validate geometry inputs before FSM switch.
        angle_f = float(rotate_angle)
        if not math.isfinite(angle_f):
            raise ValueError(f"rotate_angle must be finite, got {rotate_angle!r}")

        stamped_frames: list[str] = []
        for pose_arg in (midpoint_pose, endpoint_pose):
            if isinstance(pose_arg, PoseStamped):
                sf = self._normalize_frame_id(pose_arg.header.frame_id)
                if sf is not None:
                    stamped_frames.append(sf)

        explicit_frame = self._normalize_frame_id(frame_id)
        if explicit_frame is None and len(set(stamped_frames)) > 1:
            raise ValueError(
                f"Conflicting PoseStamped frame_ids ({sorted(set(stamped_frames))}); "
                "pass explicit frame_id or use a consistent frame"
            )

        center_xyz: Optional[Tuple[float, float, float]] = None
        axis_unit: Optional[Tuple[float, float, float]] = None
        mid_pos: Optional[Tuple[float, float, float]] = None
        mid_quat: Optional[Tuple[float, float, float, float]] = None
        end_pos: Optional[Tuple[float, float, float]] = None
        end_quat: Optional[Tuple[float, float, float, float]] = None

        if use_three_point:
            if midpoint_pose is None or endpoint_pose is None:
                raise ValueError("use_three_point=True requires both midpoint_pose and endpoint_pose")
            mid_pos, mid_quat = self._finite_pose_parts(midpoint_pose, "midpoint_pose")
            end_pos, end_quat = self._finite_pose_parts(endpoint_pose, "endpoint_pose")
            if angle_f < 0.0 or (0.0 < angle_f < _CIRCLE_MIN_ANGLE_RAD):
                raise ValueError(
                    "use_three_point=True requires rotate_angle == 0.0 (auto) or "
                    f">= {_CIRCLE_MIN_ANGLE_RAD} rad, got {angle_f}"
                )
        else:
            if center is None or axis is None:
                raise ValueError("Parametric execute_circle requires both center and axis")
            center_xyz = self._finite_vec3(center, "center")
            ax_raw = self._finite_vec3(axis, "axis")
            ax_norm = math.sqrt(ax_raw[0] ** 2 + ax_raw[1] ** 2 + ax_raw[2] ** 2)
            if ax_norm < 1e-9:
                raise ValueError("axis vector cannot be zero")
            axis_unit = (ax_raw[0] / ax_norm, ax_raw[1] / ax_norm, ax_raw[2] / ax_norm)
            if abs(angle_f) < _CIRCLE_MIN_ANGLE_RAD:
                raise ValueError(
                    f"Parametric execute_circle requires |rotate_angle| >= {_CIRCLE_MIN_ANGLE_RAD} rad, "
                    f"got {angle_f}"
                )
            if angle_f < 0.0:
                axis_unit = (-axis_unit[0], -axis_unit[1], -axis_unit[2])
                angle_f = -angle_f
            if endpoint_pose is not None:
                end_pos, end_quat = self._finite_pose_parts(endpoint_pose, "endpoint_pose")
            elif use_slerp_for_orientation:
                raise ValueError(
                    "use_slerp_for_orientation=True in parametric mode requires endpoint_pose"
                )
            else:
                # CircularCurver normalizes endpoint.orientation even when use_slerp=False.
                end_pos = (0.0, 0.0, 0.0)
                end_quat = (0.0, 0.0, 0.0, 1.0)

        wait_sec = max(0.1, min(service_timeout_f, 2.0))
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=wait_sec):
            raise ROS2NotConnectedError(f"{svc_label} service not available")

        if auto_switch_fsm:
            self.auto_switch_fsm_for_control("arm_pose")

        controller_frame: Optional[str] = None
        if handler is not None and callable(getattr(handler, "get_frame_id", None)):
            controller_frame = self._normalize_frame_id(handler.get_frame_id())

        input_frame = explicit_frame or (stamped_frames[0] if stamped_frames else controller_frame)
        effective_frame = input_frame

        # Pre-transform into the controller's base frame so C++ takes its identity
        # fast-path (avoids C++ pre-transform validation, dropped endpoint.orientation
        # transform in parametric+SLERP mode, and swallowed TF exceptions).
        if input_frame and controller_frame and input_frame != controller_frame:
            transform = self.lookup_transform(controller_frame, input_frame, timeout=tf_timeout)
            if transform is None:
                raise ValueError(
                    f"{svc_label}: failed to lookup TF transform from '{input_frame}' "
                    f"to controller frame '{controller_frame}'"
                )
            if use_three_point:
                assert mid_pos is not None and mid_quat is not None
                assert end_pos is not None and end_quat is not None
                mid_pos = self._transform_point_with_tf(mid_pos, transform)
                mid_quat = self._transform_quat_with_tf(mid_quat, transform)
                end_pos = self._transform_point_with_tf(end_pos, transform)
                end_quat = self._transform_quat_with_tf(end_quat, transform)
            else:
                assert center_xyz is not None and axis_unit is not None
                center_xyz = self._transform_point_with_tf(center_xyz, transform)
                axis_unit = self._transform_vector_with_tf(axis_unit, transform)
                ax_n = math.sqrt(axis_unit[0] ** 2 + axis_unit[1] ** 2 + axis_unit[2] ** 2)
                if ax_n > 1e-9:
                    axis_unit = (axis_unit[0] / ax_n, axis_unit[1] / ax_n, axis_unit[2] / ax_n)
                if endpoint_pose is not None and end_quat is not None:
                    end_quat = self._transform_quat_with_tf(end_quat, transform)
            effective_frame = controller_frame

        # Start-pose geometry validation & optional center projection when in controller frame.
        start_pose: Optional[Pose] = None
        if handler is not None and (controller_frame is None or effective_frame == controller_frame):
            get_tgt = getattr(handler, "get_target_pose", None)
            if callable(get_tgt):
                start_pose = get_tgt()
            if start_pose is None and callable(getattr(handler, "get_pose", None)):
                start_pose = handler.get_pose()

        if start_pose is not None:
            p0 = (
                float(start_pose.position.x),
                float(start_pose.position.y),
                float(start_pose.position.z),
            )
            if use_three_point:
                assert mid_pos is not None and end_pos is not None
                v1 = (mid_pos[0] - p0[0], mid_pos[1] - p0[1], mid_pos[2] - p0[2])
                v2 = (end_pos[0] - mid_pos[0], end_pos[1] - mid_pos[1], end_pos[2] - mid_pos[2])
                v3 = (end_pos[0] - p0[0], end_pos[1] - p0[1], end_pos[2] - p0[2])
                if (
                    math.sqrt(v1[0] ** 2 + v1[1] ** 2 + v1[2] ** 2) < _CIRCLE_MIN_POINT_DIST_M
                    or math.sqrt(v2[0] ** 2 + v2[1] ** 2 + v2[2] ** 2) < _CIRCLE_MIN_POINT_DIST_M
                    or math.sqrt(v3[0] ** 2 + v3[1] ** 2 + v3[2] ** 2) < _CIRCLE_MIN_POINT_DIST_M
                ):
                    raise ValueError(
                        "Three-point circle start, midpoint, and endpoint must be distinct"
                    )
                cross = (
                    v1[1] * v2[2] - v1[2] * v2[1],
                    v1[2] * v2[0] - v1[0] * v2[2],
                    v1[0] * v2[1] - v1[1] * v2[0],
                )
                cross_norm = math.sqrt(cross[0] ** 2 + cross[1] ** 2 + cross[2] ** 2)
                if cross_norm < _CIRCLE_MIN_CROSS_NORM:
                    raise ValueError(
                        "Three-point circle start, midpoint, and endpoint are collinear"
                    )
            else:
                assert center_xyz is not None and axis_unit is not None
                diff = (p0[0] - center_xyz[0], p0[1] - center_xyz[1], p0[2] - center_xyz[2])
                axial = diff[0] * axis_unit[0] + diff[1] * axis_unit[1] + diff[2] * axis_unit[2]
                if project_center_to_start_plane:
                    center_xyz = (
                        center_xyz[0] + axial * axis_unit[0],
                        center_xyz[1] + axial * axis_unit[1],
                        center_xyz[2] + axial * axis_unit[2],
                    )
                    r_perp = (p0[0] - center_xyz[0], p0[1] - center_xyz[1], p0[2] - center_xyz[2])
                else:
                    r_perp = (
                        diff[0] - axial * axis_unit[0],
                        diff[1] - axial * axis_unit[1],
                        diff[2] - axial * axis_unit[2],
                    )
                    if abs(axial) > 1e-3:
                        logger.warning(
                            "%s: center is %.4fm off the start plane orthogonal to axis; "
                            "set project_center_to_start_plane=True for a planar arc",
                            svc_label,
                            abs(axial),
                        )
                radius = math.sqrt(r_perp[0] ** 2 + r_perp[1] ** 2 + r_perp[2] ** 2)
                if radius < _CIRCLE_MIN_RADIUS_M:
                    raise ValueError(
                        f"Start pose {p0} lies on the rotation axis through center {center_xyz} "
                        f"(radius={radius:.6f}m < {_CIRCLE_MIN_RADIUS_M}m)"
                    )

        circle = CircleMessage()
        circle.arm_name = arm_norm
        circle.duration = duration_f
        circle.time_mode = bool(time_mode)
        self._set_optional_string_field(circle, "frame_id", effective_frame)
        circle.use_three_point_method = bool(use_three_point)
        circle.use_slerp_for_orientation = bool(use_slerp_for_orientation)
        for field_name in _CIRCLE_LIMIT_FIELDS:
            self._set_optional_float_field(circle, field_name, limit_values[field_name])

        if use_three_point:
            assert mid_pos is not None and mid_quat is not None
            assert end_pos is not None and end_quat is not None
            circle.midpoint.position = Point(x=mid_pos[0], y=mid_pos[1], z=mid_pos[2])
            circle.midpoint.orientation = Quaternion(
                x=mid_quat[0], y=mid_quat[1], z=mid_quat[2], w=mid_quat[3]
            )
            circle.endpoint.position = Point(x=end_pos[0], y=end_pos[1], z=end_pos[2])
            circle.endpoint.orientation = Quaternion(
                x=end_quat[0], y=end_quat[1], z=end_quat[2], w=end_quat[3]
            )
            circle.rotate_angle = angle_f
        else:
            assert center_xyz is not None and axis_unit is not None and end_quat is not None
            circle.center = Point(x=center_xyz[0], y=center_xyz[1], z=center_xyz[2])
            circle.axis = Vector3(x=axis_unit[0], y=axis_unit[1], z=axis_unit[2])
            circle.rotate_angle = angle_f
            circle.endpoint.position = Point(x=0.0, y=0.0, z=0.0)
            circle.endpoint.orientation = Quaternion(
                x=end_quat[0], y=end_quat[1], z=end_quat[2], w=end_quat[3]
            )

        prev_target_pose = handler.latest_target_pose if handler is not None else None
        if handler is not None:
            handler.latest_target_pose = None

        request = ExecuteCircle.Request()
        request.circle_params = circle

        future = client.call_async(request)
        if not self._wait_for_future_done(future, service_timeout_f):
            if handler is not None and handler.latest_target_pose is None:
                handler.latest_target_pose = prev_target_pose
            raise ROS2NotConnectedError(f"{svc_label} service call timed out")

        response = future.result()
        if response is None:
            if handler is not None and handler.latest_target_pose is None:
                handler.latest_target_pose = prev_target_pose
            raise ROS2NotConnectedError(f"{svc_label} service call failed")

        result = CircleExecutionResult(
            bool(response.success),
            float(response.estimated_duration),
            str(response.message),
        )
        if not result.success and handler is not None and handler.latest_target_pose is None:
            handler.latest_target_pose = prev_target_pose

        logger.info(
            "%s: success=%s, duration=%.2fs, msg=%s",
            svc_label,
            result.success,
            result.estimated_duration,
            result.message,
        )
        if not result.success or not wait:
            return result

        return self._wait_for_circle_arrival(
            arm_norm,
            svc_label,
            result,
            fallback_duration=duration_f,
            wait_timeout=wait_timeout,
            min_wait_ratio=min_wait_ratio,
            pose_threshold=pose_threshold,
            orient_threshold=orient_threshold,
            poll_period=poll_period,
            time_now_fn=time_now_fn,
            sleep_fn=sleep_fn,
        )

    def execute_circle_parametric(
        self,
        arm: str,
        center: Point | Tuple[float, float, float],
        axis: Vector3 | Tuple[float, float, float],
        rotate_angle: float,
        *,
        endpoint_pose: Optional[Pose | PoseStamped] = None,
        use_slerp_for_orientation: bool = False,
        project_center_to_start_plane: bool = True,
        duration: float = 3.0,
        time_mode: bool = True,
        frame_id: Optional[str] = None,
        max_linear_velocity: Optional[float] = None,
        max_linear_acceleration: Optional[float] = None,
        max_linear_jerk: Optional[float] = None,
        max_angular_velocity: Optional[float] = None,
        max_angular_acceleration: Optional[float] = None,
        max_angular_jerk: Optional[float] = None,
        auto_switch_fsm: bool = True,
        service_timeout: float = 5.0,
        tf_timeout: float = 0.5,
        wait: bool = False,
        wait_timeout: Optional[float] = None,
        min_wait_ratio: float = 0.8,
        pose_threshold: Optional[float] = None,
        orient_threshold: Optional[float] = None,
        poll_period: float = 0.05,
        time_now_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
    ) -> CircleExecutionResult:
        """Execute a parametric (center / axis / angle) OCS2/WBC circular arc."""
        return self.execute_circle(
            arm,
            center=center,
            axis=axis,
            rotate_angle=rotate_angle,
            endpoint_pose=endpoint_pose,
            use_three_point=False,
            use_slerp_for_orientation=use_slerp_for_orientation,
            project_center_to_start_plane=project_center_to_start_plane,
            duration=duration,
            time_mode=time_mode,
            frame_id=frame_id,
            max_linear_velocity=max_linear_velocity,
            max_linear_acceleration=max_linear_acceleration,
            max_linear_jerk=max_linear_jerk,
            max_angular_velocity=max_angular_velocity,
            max_angular_acceleration=max_angular_acceleration,
            max_angular_jerk=max_angular_jerk,
            auto_switch_fsm=auto_switch_fsm,
            service_timeout=service_timeout,
            tf_timeout=tf_timeout,
            wait=wait,
            wait_timeout=wait_timeout,
            min_wait_ratio=min_wait_ratio,
            pose_threshold=pose_threshold,
            orient_threshold=orient_threshold,
            poll_period=poll_period,
            time_now_fn=time_now_fn,
            sleep_fn=sleep_fn,
        )

    def execute_circle_three_point(
        self,
        arm: str,
        midpoint_pose: Pose | PoseStamped,
        endpoint_pose: Pose | PoseStamped,
        rotate_angle: float = 0.0,
        *,
        use_slerp_for_orientation: bool = False,
        duration: float = 3.0,
        time_mode: bool = True,
        frame_id: Optional[str] = None,
        max_linear_velocity: Optional[float] = None,
        max_linear_acceleration: Optional[float] = None,
        max_linear_jerk: Optional[float] = None,
        max_angular_velocity: Optional[float] = None,
        max_angular_acceleration: Optional[float] = None,
        max_angular_jerk: Optional[float] = None,
        auto_switch_fsm: bool = True,
        service_timeout: float = 5.0,
        tf_timeout: float = 0.5,
        wait: bool = False,
        wait_timeout: Optional[float] = None,
        min_wait_ratio: float = 0.8,
        pose_threshold: Optional[float] = None,
        orient_threshold: Optional[float] = None,
        poll_period: float = 0.05,
        time_now_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
    ) -> CircleExecutionResult:
        """Execute a three-point (start / midpoint / endpoint) OCS2/WBC circular arc."""
        return self.execute_circle(
            arm,
            midpoint_pose=midpoint_pose,
            endpoint_pose=endpoint_pose,
            rotate_angle=rotate_angle,
            use_three_point=True,
            use_slerp_for_orientation=use_slerp_for_orientation,
            duration=duration,
            time_mode=time_mode,
            frame_id=frame_id,
            max_linear_velocity=max_linear_velocity,
            max_linear_acceleration=max_linear_acceleration,
            max_linear_jerk=max_linear_jerk,
            max_angular_velocity=max_angular_velocity,
            max_angular_acceleration=max_angular_acceleration,
            max_angular_jerk=max_angular_jerk,
            auto_switch_fsm=auto_switch_fsm,
            service_timeout=service_timeout,
            tf_timeout=tf_timeout,
            wait=wait,
            wait_timeout=wait_timeout,
            min_wait_ratio=min_wait_ratio,
            pose_threshold=pose_threshold,
            orient_threshold=orient_threshold,
            poll_period=poll_period,
            time_now_fn=time_now_fn,
            sleep_fn=sleep_fn,
        )

    def execute_left_circle(self, **kwargs: Any) -> CircleExecutionResult:
        """Execute a left-arm OCS2/WBC circular-arc trajectory via ``execute_left_circle``."""
        return self.execute_circle("left", **kwargs)

    def execute_right_circle(self, **kwargs: Any) -> CircleExecutionResult:
        """Execute a right-arm OCS2/WBC circular-arc trajectory via ``execute_right_circle``."""
        return self.execute_circle("right", **kwargs)

    def send_dual_arm_target_stamped(
        self,
        left_pose: Pose,
        right_pose: Pose,
        frame_id: str = "arm_base",
        body_pose: Optional[Pose] = None,
        body_frame_id: str = "base_footprint",
        body_mode: Optional[str] = None,
        movel_duration: Optional[float] = None,
    ) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        if not self.config.right_end_effector_target_topic:
            raise ROS2NotConnectedError("Dual arm target requires dual-arm mode. Right end-effector target topic not configured.")
        if self.dual_target_stamped_pub is None:
            raise ROS2NotConnectedError("Dual target stamped publisher not initialized")

        if body_pose is not None and not self.is_wbc:
            raise ValueError(
                "body_pose is only supported in WBC mode for send_dual_arm_target_stamped(). "
                "Current interface is not in WBC mode."
            )

        if body_pose is not None and body_mode is not None:
            requested_body_mode = body_mode.strip().upper()
            if requested_body_mode != "BODY_TRACKING":
                raise ValueError(
                    "body_pose requires body_mode='BODY_TRACKING' in "
                    "send_dual_arm_target_stamped(); other body modes do not track body_pose."
                )

        self.auto_switch_fsm_for_control("arm_pose")

        if movel_duration is not None:
            if movel_duration <= 0:
                raise ValueError(
                    "movel_duration must be positive when provided to "
                    "send_dual_arm_target_stamped()."
                )

            controller_node = self.arm_controller
            if not controller_node:
                raise ROS2NotConnectedError(
                    "Cannot set movel_duration: arm controller node is not available."
                )

            if not self.set_node_parameters(
                full_node_name=controller_node,
                parameters={"movel_duration": float(movel_duration)},
            ):
                raise RuntimeError(
                    f"Failed to set movel_duration={movel_duration:.3f}s on {controller_node}"
                )

            print(f"Set movel_duration to {movel_duration:.3f}s", flush=True)

        stamp = self.robot_node.get_clock().now().to_msg()
        path_msg = Path()
        path_msg.header.stamp = stamp
        path_msg.header.frame_id = frame_id
        
        for pose in [left_pose, right_pose]:
            pose_stamped = PoseStamped()
            pose_stamped.header.stamp = stamp
            pose_stamped.header.frame_id = frame_id
            pose_stamped.pose = pose
            path_msg.poses.append(pose_stamped)

        desired_body_mode = self._normalize_body_mode(body_mode, body_pose)
        self._switch_body_mode_if_needed(desired_body_mode)

        if body_pose is not None and desired_body_mode == "BODY_TRACKING":
            print("Body mode switched to BODY_TRACKING for body_pose target", flush=True)

        # Only BODY_TRACKING needs body target in dual_target/stamped.
        if body_pose is not None and desired_body_mode == "BODY_TRACKING":
            body_pose_stamped = PoseStamped()
            body_pose_stamped.header.stamp = stamp
            body_pose_stamped.header.frame_id = body_frame_id
            body_pose_stamped.pose = body_pose
            path_msg.poses.append(body_pose_stamped)
        
        if self.left_arm_handler:
            self.left_arm_handler.latest_target_pose = None
        if self.right_arm_handler:
            self.right_arm_handler.latest_target_pose = None
        if body_pose is not None and desired_body_mode == "BODY_TRACKING":
            self.body_current_target_pose = None
        
        self.dual_target_stamped_pub.publish(path_msg)
        if len(path_msg.poses) == 2:
            logger.info(f"Published dual arm target to /dual_target/stamped (frame_id: {frame_id})")
        else:
            logger.info(
                "Published dual-arm + body target to /dual_target/stamped "
                f"(arm_frame_id: {frame_id}, body_frame_id: {body_frame_id})"
            )
        logger.debug(f"Left arm pose: ({left_pose.position.x:.4f}, {left_pose.position.y:.4f}, {left_pose.position.z:.4f})")
        logger.debug(f"Right arm pose: ({right_pose.position.x:.4f}, {right_pose.position.y:.4f}, {right_pose.position.z:.4f})")
        if len(path_msg.poses) == 3:
            logger.debug(
                f"Body pose: ({body_pose.position.x:.4f}, {body_pose.position.y:.4f}, {body_pose.position.z:.4f})"
            )

    def send_cartesian_velocity(self, linear: Tuple[float, float, float], angular: Tuple[float, float, float]) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        
        logger.warning("Cartesian velocity control not implemented yet")


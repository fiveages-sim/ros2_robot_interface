"""Cartesian and joint-trajectory action clients."""

import logging
import math
import threading
from typing import Any, Callable, List, Optional, Tuple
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
from ..utils.exceptions import ROS2NotConnectedError
from ..utils.quat_pose import quat_multiply, quat_normalize, rotate_vector_by_quat

logger = logging.getLogger(__name__)


class MotionActionMixin:
    """Cartesian and joint-trajectory action clients."""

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


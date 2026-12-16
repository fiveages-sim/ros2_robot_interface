"""Body, head, waist, and hand joint publishers."""

import logging
import time
from typing import Any, Callable, List, Optional, Tuple
from geometry_msgs.msg import Pose, PoseStamped, Twist, TwistStamped
from std_msgs.msg import Float64, Float64MultiArray
from arms_ros2_control_msgs.action import WaistLiftingPose
from ..utils.exceptions import ROS2NotConnectedError
from ..utils.quat_pose import euler_rpy_to_quat_xyzw

logger = logging.getLogger(__name__)


class BodyHeadMixin:
    """Body, head, waist, and hand joint publishers."""

    def get_waist_lifting_enabled(self) -> bool | None:
        """Whether the body or WBC controller has a lifting waist.

        Reads ``waist_lifting_enabled`` from the body controller, then from
        ``body_joint_controller`` and ``ocs2_wbc_controller``. A confirmed true
        or false is cached. ``None`` means no candidate declared the parameter.
        """
        if self._waist_lifting_enabled is not None:
            return self._waist_lifting_enabled

        enabled, node = self._query_waist_lifting_enabled()
        if node is None:
            return None
        self._waist_lifting_enabled = enabled
        self._waist_lifting_node = node
        logger.info("waist_lifting_enabled=%s on %s", enabled, node)
        return enabled

    def _waist_lifting_control_allowed(self) -> bool:
        """Lifting, turning, and phi commands exist only when the controller enables them."""
        if self.get_waist_lifting_enabled() is True:
            return True
        logger.warning(
            "Waist lifting control refused: waist_lifting_enabled is not true"
        )
        return False

    def _query_waist_lifting_enabled(self) -> tuple[bool, str | None]:
        candidates: List[str] = []
        for raw in (
            getattr(self, "body_controller", "") or "",
            "/body_joint_controller",
            "/ocs2_wbc_controller",
        ):
            qualified = self._qualify_controller_node(raw)
            if qualified and qualified not in candidates:
                candidates.append(qualified)
        try:
            known = {
                node.get("full_name")
                for node in self.list_nodes()
            }
        except Exception as exc:
            logger.warning("Failed to list nodes for waist lifting lookup: %s", exc)
            return False, None
        for node_name in candidates:
            if node_name not in known:
                continue
            try:
                params = self.list_node_parameters(node_name)
            except Exception:
                continue
            for param in params:
                if param.get("name") == "waist_lifting_enabled":
                    return bool(param.get("value")), node_name
        return False, None

    def _qualify_controller_node(self, node_name: str) -> str:
        """Absolute controller name under this interface's robot namespace."""
        name = (node_name or "").strip()
        if not name:
            return ""
        if not name.startswith("/"):
            name = "/" + name
        config = getattr(self, "config", None)
        raw = ""
        if config is not None:
            raw = getattr(config, "namespace", None) or getattr(config, "topic_prefix", None) or ""
        namespace = str(raw).strip("/")
        if not namespace:
            return name
        prefix = f"/{namespace}/"
        if name == f"/{namespace}" or name.startswith(prefix):
            return name
        return f"/{namespace}{name}"

    def _normalize_body_mode(self, body_mode: Optional[str], body_pose: Optional[Pose]) -> Optional[str]:
        """Normalize/validate body mode and preserve backward compatibility."""
        desired_body_mode = body_mode.strip().upper() if body_mode else None
        if desired_body_mode is None and body_pose is not None:
            return "BODY_TRACKING"
        if desired_body_mode is None:
            return None
        if desired_body_mode not in self.BODY_MODE_TO_STATE:
            raise ValueError(
                "Invalid body_mode='{}', must be one of {}".format(
                    desired_body_mode, sorted(self.BODY_MODE_TO_STATE.keys())
                )
            )
        return desired_body_mode

    def _switch_body_mode_if_needed(self, desired_body_mode: Optional[str]) -> None:
        """Switch body mode only when current WBC state does not match target mode."""
        if desired_body_mode is None:
            return

        desired_state = self.BODY_MODE_TO_STATE[desired_body_mode]
        if self.wbc_state is not None and self.wbc_state.body_state == desired_state:
            return

        self.send_mode_command(self.BODY_MODE_TO_COMMAND[desired_body_mode])
        time.sleep(self.MODE_SWITCH_SETTLE_TIME_SEC)

    def _switch_base_mode_if_needed(self, desired_base_mode: Optional[str]) -> bool:
        """Switch base mode when current WBC state does not match target mode."""
        if desired_base_mode is None:
            return True
        if desired_base_mode not in self.BASE_MODE_TO_STATE:
            raise ValueError(
                "Invalid base_mode='{}', must be one of {}".format(
                    desired_base_mode, sorted(self.BASE_MODE_TO_STATE.keys())
                )
            )
        cap = getattr(self, "wbc_capability", None)
        if desired_base_mode == "BASE_TRACK" and cap is not None:
            if not getattr(cap, "base_tracking_enabled", False):
                logger.warning("Base tracking refused: controller capability base_tracking_enabled is false")
                return False

        desired_state = self.BASE_MODE_TO_STATE[desired_base_mode]
        if self.wbc_state is not None and self.wbc_state.base_state == desired_state:
            return True

        self.send_mode_command(self.BASE_MODE_TO_COMMAND[desired_base_mode])
        time.sleep(self.MODE_SWITCH_SETTLE_TIME_SEC)
        return True

    def send_head_joint_positions(self, positions: List[float]) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        
        if self.head_joint_controller_pub is None:
            logger.warning("Head joint controller publisher not initialized. Set head_joint_controller_topic in config.")
            return

        self.auto_switch_fsm_for_control("head_joint")
        self._warn_split_position_count("head", positions)
        
        msg = Float64MultiArray()
        msg.data = positions
        self.head_joint_controller_pub.publish(msg)
        logger.debug(f"Published head joint positions: {positions}")
        
        self.head_target_positions = positions.copy() if positions else None

    def send_body_joint_positions(self, positions: List[float]) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        
        if self.body_joint_controller_pub is None:
            logger.warning("Body joint controller publisher not initialized. Set body_joint_controller_topic in config.")
            return

        self.auto_switch_fsm_for_control("body_joint")
        self._warn_split_position_count("body", positions)
        
        msg = Float64MultiArray()
        msg.data = positions
        self.body_joint_controller_pub.publish(msg)
        logger.debug(f"Published body joint positions: {positions}")
        
        self.body_target_positions = positions.copy() if positions else None

    def send_body_relative(
        self,
        dx: float,
        dy: float,
        dz: float,
        droll: float = 0.0,
        dpitch: float = 0.0,
        dyaw: float = 0.0,
        frame_id: str = "",
    ) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if self.body_target_relative_pub is None:
            logger.warning(
                "Body target relative publisher not initialized. "
                "Set body_target_relative_topic in config."
            )
            return

        self.auto_switch_fsm_for_control("arm_pose")
        self._switch_body_mode_if_needed("BODY_TRACKING")

        self.body_current_target_pose = None

        msg = TwistStamped()
        msg.header.frame_id = frame_id
        msg.header.stamp = self.robot_node.get_clock().now().to_msg()
        msg.twist.linear.x = float(dx)
        msg.twist.linear.y = float(dy)
        msg.twist.linear.z = float(dz)
        msg.twist.angular.x = float(droll)
        msg.twist.angular.y = float(dpitch)
        msg.twist.angular.z = float(dyaw)
        self.body_target_relative_pub.publish(msg)
        logger.debug(
            f"Published body relative in frame '{frame_id}': "
            f"linear=({dx}, {dy}, {dz}) angular=({droll}, {dpitch}, {dyaw})"
        )

    def send_body_velocity(
        self,
        linear: Tuple[float, float, float],
        angular: Tuple[float, float, float],
        frame_id: str = "",
    ) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if frame_id:
            if self.body_target_twist_stamped_pub is None:
                logger.warning(
                    "Body target twist_stamped publisher not initialized. "
                    "Set body_target_topic in config."
                )
                return
        elif self.body_target_twist_pub is None:
            logger.warning(
                "Body target twist publisher not initialized. "
                "Set body_target_topic in config."
            )
            return

        if any(abs(float(v)) >= 1e-9 for v in (*linear, *angular)):
            self.auto_switch_fsm_for_control("arm_pose")
            self._switch_body_mode_if_needed("BODY_TRACKING")

        self.body_current_target_pose = None

        if frame_id:
            msg = TwistStamped()
            msg.header.frame_id = frame_id
            msg.header.stamp = self.robot_node.get_clock().now().to_msg()
            msg.twist.linear.x = float(linear[0])
            msg.twist.linear.y = float(linear[1])
            msg.twist.linear.z = float(linear[2])
            msg.twist.angular.x = float(angular[0])
            msg.twist.angular.y = float(angular[1])
            msg.twist.angular.z = float(angular[2])
            self.body_target_twist_stamped_pub.publish(msg)
            logger.debug(
                f"Published body twist/stamped in frame '{frame_id}': "
                f"linear={tuple(linear)} angular={tuple(angular)}"
            )
            return

        msg = Twist()
        msg.linear.x = float(linear[0])
        msg.linear.y = float(linear[1])
        msg.linear.z = float(linear[2])
        msg.angular.x = float(angular[0])
        msg.angular.y = float(angular[1])
        msg.angular.z = float(angular[2])
        self.body_target_twist_pub.publish(msg)
        logger.debug(f"Published body twist: linear={tuple(linear)} angular={tuple(angular)}")

    def send_body_target(self, pose: Pose) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if self.body_target_pub is None:
            logger.warning(
                "Body target publisher not initialized. Set body_target_topic in config."
            )
            return

        self.auto_switch_fsm_for_control("arm_pose")
        self._switch_body_mode_if_needed("BODY_TRACKING")

        self.body_current_target_pose = None

        self.body_target_pub.publish(pose)
        logger.debug(f"Published body target: {pose}")

    def send_body_target_stamped(self, frame_id: str = "", pose: Optional[Pose] = None) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if self.body_target_stamped_pub is None:
            logger.warning(
                "Body target stamped publisher not initialized. Set body_target_topic in config."
            )
            return

        if pose is None:
            raise ValueError("pose is required in send_body_target_stamped()")

        self.auto_switch_fsm_for_control("arm_pose")
        self._switch_body_mode_if_needed("BODY_TRACKING")

        self.body_current_target_pose = None

        msg = PoseStamped()
        msg.header.frame_id = frame_id
        msg.header.stamp = self.robot_node.get_clock().now().to_msg()
        msg.pose = pose
        self.body_target_stamped_pub.publish(msg)
        logger.debug(f"Published body target (stamped) in frame '{frame_id}': {pose}")

    def send_head_target(self, pose: Pose) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if self.head_target_pub is None:
            logger.warning(
                "Head target publisher not initialized. Set head_target_topic in config."
            )
            return

        self.head_current_target_pose = None
        self.head_target_pub.publish(pose)
        logger.debug(f"Published head target: {pose}")

    def send_head_target_stamped(self, frame_id: str = "", pose: Optional[Pose] = None) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if self.head_target_stamped_pub is None:
            logger.warning(
                "Head target stamped publisher not initialized. Set head_target_topic in config."
            )
            return

        if pose is None:
            raise ValueError("pose is required in send_head_target_stamped()")

        self.head_current_target_pose = None

        msg = PoseStamped()
        msg.header.frame_id = frame_id
        msg.header.stamp = self.robot_node.get_clock().now().to_msg()
        msg.pose = pose
        self.head_target_stamped_pub.publish(msg)
        logger.debug(f"Published head target (stamped) in frame '{frame_id}': {pose}")

    def send_head_relative(
        self,
        dx: float,
        dy: float,
        dz: float,
        droll: float = 0.0,
        dpitch: float = 0.0,
        dyaw: float = 0.0,
        frame_id: str = "",
    ) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if self.head_target_relative_pub is None:
            logger.warning(
                "Head target relative publisher not initialized. "
                "Set head_target_topic in config."
            )
            return

        self.head_current_target_pose = None

        msg = TwistStamped()
        msg.header.frame_id = frame_id
        msg.header.stamp = self.robot_node.get_clock().now().to_msg()
        msg.twist.linear.x = float(dx)
        msg.twist.linear.y = float(dy)
        msg.twist.linear.z = float(dz)
        msg.twist.angular.x = float(droll)
        msg.twist.angular.y = float(dpitch)
        msg.twist.angular.z = float(dyaw)
        self.head_target_relative_pub.publish(msg)
        logger.debug(
            f"Published head relative in frame '{frame_id}': "
            f"linear=({dx}, {dy}, {dz}) angular=({droll}, {dpitch}, {dyaw})"
        )

    def send_head_velocity(
        self,
        linear: Tuple[float, float, float],
        angular: Tuple[float, float, float],
        frame_id: str = "",
    ) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if frame_id:
            if self.head_target_twist_stamped_pub is None:
                logger.warning(
                    "Head target twist_stamped publisher not initialized. "
                    "Set head_target_topic in config."
                )
                return
        elif self.head_target_twist_pub is None:
            logger.warning(
                "Head target twist publisher not initialized. "
                "Set head_target_topic in config."
            )
            return

        self.head_current_target_pose = None

        if frame_id:
            msg = TwistStamped()
            msg.header.frame_id = frame_id
            msg.header.stamp = self.robot_node.get_clock().now().to_msg()
            msg.twist.linear.x = float(linear[0])
            msg.twist.linear.y = float(linear[1])
            msg.twist.linear.z = float(linear[2])
            msg.twist.angular.x = float(angular[0])
            msg.twist.angular.y = float(angular[1])
            msg.twist.angular.z = float(angular[2])
            self.head_target_twist_stamped_pub.publish(msg)
            logger.debug(
                f"Published head twist/stamped in frame '{frame_id}': "
                f"linear={tuple(linear)} angular={tuple(angular)}"
            )
            return

        msg = Twist()
        msg.linear.x = float(linear[0])
        msg.linear.y = float(linear[1])
        msg.linear.z = float(linear[2])
        msg.angular.x = float(angular[0])
        msg.angular.y = float(angular[1])
        msg.angular.z = float(angular[2])
        self.head_target_twist_pub.publish(msg)
        logger.debug(f"Published head twist: linear={tuple(linear)} angular={tuple(angular)}")

    def send_base_target(self, pose: Pose) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if self.base_target_pub is None:
            logger.warning(
                "Base target publisher not initialized. Set base_target_topic in config."
            )
            return

        self.auto_switch_fsm_for_control("arm_pose")
        if not self._switch_base_mode_if_needed("BASE_TRACK"):
            return

        self.base_current_target_pose = None
        self.base_target_pub.publish(pose)
        logger.debug(f"Published base target: {pose}")

    def send_base_target_stamped(self, frame_id: str = "", pose: Optional[Pose] = None) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if self.base_target_stamped_pub is None:
            logger.warning(
                "Base target stamped publisher not initialized. Set base_target_topic in config."
            )
            return

        if pose is None:
            raise ValueError("pose is required in send_base_target_stamped()")

        self.auto_switch_fsm_for_control("arm_pose")
        if not self._switch_base_mode_if_needed("BASE_TRACK"):
            return

        self.base_current_target_pose = None

        msg = PoseStamped()
        msg.header.frame_id = frame_id
        msg.header.stamp = self.robot_node.get_clock().now().to_msg()
        msg.pose = pose
        self.base_target_stamped_pub.publish(msg)
        logger.debug(f"Published base target (stamped) in frame '{frame_id}': {pose}")

    def send_base_pose_2d(
        self,
        x: float,
        y: float,
        yaw: float,
        *,
        frame_id: str = "",
        stamped: bool = True,
    ) -> None:
        """Send a planar (x, y, yaw) base target pose."""
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = 0.0
        qx, qy, qz, qw = euler_rpy_to_quat_xyzw(0.0, 0.0, float(yaw))
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        if stamped:
            self.send_base_target_stamped(frame_id=frame_id, pose=pose)
        else:
            self.send_base_target(pose)

    def send_waist_lifting_pose_relative(self, dx: float, dz: float, dphi: float) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        if not self._waist_lifting_control_allowed():
            return

        if self.waist_lifting_pose_relative_pub is None:
            logger.warning(
                "Waist lifting pose relative publisher not initialized. "
                "Set waist_lifting_pose_relative_topic in config."
            )
            return

        self.auto_switch_fsm_for_control("body_joint")

        msg = Float64MultiArray()
        msg.data = [dx, dz, dphi]
        self.waist_lifting_pose_relative_pub.publish(msg)
        logger.debug(f"Published waist lifting pose relative: {[dx, dz, dphi]}")

    def send_waist_lifting_pose_absolute(self, x: float, z: float, phi: float) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        if not self._waist_lifting_control_allowed():
            return

        if self.waist_lifting_pose_absolute_pub is None:
            logger.warning(
                "Waist lifting pose absolute publisher not initialized. "
                "Set waist_lifting_pose_absolute_topic in config."
            )
            return

        self.auto_switch_fsm_for_control("body_joint")

        msg = Float64MultiArray()
        msg.data = [x, z, phi]
        self.waist_lifting_pose_absolute_pub.publish(msg)
        logger.debug(f"Published waist lifting pose absolute: {[x, z, phi]}")

    def execute_waist_lifting_pose_action(
        self,
        mode: int,
        x: float,
        z: float,
        phi: float,
        *,
        auto_switch_fsm: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 30.0,
        wait_for_server_timeout: float = 5.0,
    ) -> Any:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        if not self._waist_lifting_control_allowed():
            return None

        goal_msg = WaistLiftingPose.Goal()
        goal_msg.mode = int(mode)
        goal_msg.x = float(x)
        goal_msg.z = float(z)
        goal_msg.phi = float(phi)
        return self._send_motion_action_goal(
            self.waist_lifting_pose_action_client,
            goal_msg,
            action_label="WaistLiftingPose",
            control_type="body_joint" if auto_switch_fsm else None,
            feedback_callback=feedback_callback,
            timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def execute_waist_lifting_pose_absolute_action(
        self,
        x: float,
        z: float,
        phi: float,
        *,
        auto_switch_fsm: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 30.0,
        wait_for_server_timeout: float = 5.0,
    ) -> Any:
        """腰部绝对位姿运动（等待到位/可达结果）。x/z/phi 为 body_base 下绝对目标。"""
        return self.execute_waist_lifting_pose_action(
            WaistLiftingPose.Goal.MODE_ABSOLUTE,
            x, z, phi,
            auto_switch_fsm=auto_switch_fsm,
            feedback_callback=feedback_callback,
            timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def execute_waist_lifting_pose_relative_action(
        self,
        dx: float,
        dz: float,
        dphi: float,
        *,
        auto_switch_fsm: bool = True,
        feedback_callback: Optional[Callable[[Any], None]] = None,
        timeout: float = 30.0,
        wait_for_server_timeout: float = 5.0,
    ) -> Any:
        """腰部相对位姿运动（等待到位/可达结果）。dx/dz/dphi 为相对增量。"""
        return self.execute_waist_lifting_pose_action(
            WaistLiftingPose.Goal.MODE_RELATIVE,
            dx, dz, dphi,
            auto_switch_fsm=auto_switch_fsm,
            feedback_callback=feedback_callback,
            timeout=timeout,
            wait_for_server_timeout=wait_for_server_timeout,
        )

    def send_waist_lifting_velocity_scale(self, velocity_scale: float) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        if not self._waist_lifting_control_allowed():
            return
        
        if self.waist_lifting_command_pub is None:
            logger.warning("Waist lifting command publisher not initialized. Set waist_lifting_command_topic in config.")
            return

        
        velocity_scale = max(min(velocity_scale, 1),-1)
        
        msg = Float64()
        msg.data = velocity_scale
        self.waist_lifting_command_pub.publish(msg)
        logger.debug(f"Published waist lifting velocity_scale: {velocity_scale}")

    def send_waist_turning_velocity_scale(self, velocity_scale: float) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        if not self._waist_lifting_control_allowed():
            return
        
        if self.waist_turning_command_pub is None:
            logger.warning("Waist turning command publisher not initialized. Set waist_turning_command_topic in config.")
            return

        
        velocity_scale = max(min(velocity_scale, 1),-1)
        
        msg = Float64()
        msg.data = velocity_scale
        self.waist_turning_command_pub.publish(msg)
        logger.debug(f"Published waist turning velocity_scale: {velocity_scale}")

    def send_waist_phi_velocity_scale(self, velocity_scale: float) -> None:
        """Send target velocity scale for body_joint3 phi control.

        Non-zero values start continuous speed control. Send 0.0 to stop.
        """
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        if not self._waist_lifting_control_allowed():
            return

        if self.waist_phi_command_pub is None:
            logger.warning("Waist phi command publisher not initialized. Set waist_phi_command_topic in config.")
            return


        velocity_scale = max(min(velocity_scale, 1), -1)

        msg = Float64()
        msg.data = velocity_scale
        self.waist_phi_command_pub.publish(msg)
        logger.debug(f"Published waist phi velocity_scale: {velocity_scale}")

    def send_left_hand_joint_positions(self, positions: List[float]) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if self.left_hand_joint_controller_pub is None:
            logger.warning("Left hand joint controller publisher not initialized. Set left_hand_joint_controller_topic in config.")
            return

        msg = Float64MultiArray()
        msg.data = positions
        self.left_hand_joint_controller_pub.publish(msg)
        logger.debug(f"Published left hand joint positions: {positions}")

    def send_right_hand_joint_positions(self, positions: List[float]) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if self.right_hand_joint_controller_pub is None:
            logger.warning("Right hand joint controller publisher not initialized. Set right_hand_joint_controller_topic in config.")
            return

        msg = Float64MultiArray()
        msg.data = positions
        self.right_hand_joint_controller_pub.publish(msg)
        logger.debug(f"Published right hand joint positions: {positions}")


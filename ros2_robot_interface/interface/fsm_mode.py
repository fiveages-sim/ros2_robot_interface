"""FSM transitions, WBC mode commands, force, and tactile reads."""

import logging
import math
import threading
import time
from typing import Callable, Dict, Optional, Sequence
from std_msgs.msg import Int32, String, UInt8MultiArray
from std_srvs.srv import Trigger
from ..constants import FSM_COMPLIANCE, FSM_HOLD, FSM_HOME, FSM_MOVEJ, FSM_OCS2
from ..utils.exceptions import ROS2InterfaceError, ROS2NotConnectedError
from ..handler import HandTactileHandler

logger = logging.getLogger(__name__)


class FsmModeMixin:
    """FSM transitions, WBC mode commands, force, and tactile reads."""

    def send_fsm_command(self, command: int) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        
        if self.fsm_command_pub is None:
            logger.warning("FSM command publisher not initialized")
            return

        def _publish_and_wait(cmd: int) -> None:
            fsm_msg = Int32()
            fsm_msg.data = cmd
            self.fsm_command_pub.publish(fsm_msg)
            # 等待状态机完成切换，避免后续指令在旧状态下执行
            time.sleep(self.config.fsm_state_switch_settle_time)

        # 约束：HOME/OCS2/MOVEJ/COMPLIANCE 只能由 HOLD 切换而来
        hold_required_targets = {FSM_HOME, FSM_OCS2, FSM_MOVEJ, FSM_COMPLIANCE}
        current_state = self.get_fsm_state()
        if (
            command in hold_required_targets
            and current_state != FSM_HOLD
            and current_state != command
        ):
            logger.debug(
                f"FSM transition requires HOLD first: current={current_state}, target={command}"
            )
            _publish_and_wait(FSM_HOLD)

        _publish_and_wait(command)

    def _get_cached_wrench(
        self,
        side: str,
        *,
        topic: str | None,
        cache: dict | None,
        kind: str,
    ) -> dict:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        side_key = side.lower()
        if side_key not in ("left", "right"):
            raise ValueError(f"side must be 'left' or 'right', got: {side!r}")
        if not topic:
            raise ROS2InterfaceError(
                f"No FT {kind} wrench topic configured for side={side_key!r}"
            )
        if cache is None:
            raise ROS2InterfaceError(
                f"No {kind} wrench message received yet on {topic} (side={side_key})"
            )
        return {
            "force": list(cache["force"]),
            "torque": list(cache["torque"]),
            "frame_id": cache["frame_id"],
            "stamp": cache["stamp"],
        }

    def get_original_wrench(self, side: str) -> dict:
        """Latest raw FT wrench (/…/wrench)."""
        side_key = side.lower()
        if side_key not in ("left", "right"):
            raise ValueError(f"side must be 'left' or 'right', got: {side!r}")
        topic = (
            self.config.left_ft_wrench_topic
            if side_key == "left"
            else self.config.right_ft_wrench_topic
        )
        cache = self._latest_wrench_left if side_key == "left" else self._latest_wrench_right
        return self._get_cached_wrench(side, topic=topic, cache=cache, kind="original")

    def get_filtered_wrench(self, side: str) -> dict:
        """Latest filtered FT wrench (/…/wrench_filtered; COMPLIANCE only)."""
        side_key = side.lower()
        if side_key not in ("left", "right"):
            raise ValueError(f"side must be 'left' or 'right', got: {side!r}")
        topic = (
            self.config.left_ft_wrench_filtered_topic
            if side_key == "left"
            else self.config.right_ft_wrench_filtered_topic
        )
        cache = (
            self._latest_wrench_filtered_left
            if side_key == "left"
            else self._latest_wrench_filtered_right
        )
        return self._get_cached_wrench(side, topic=topic, cache=cache, kind="filtered")

    def _get_hand_tactile_handler(self, side: str) -> HandTactileHandler:
        """Resolve the tactile handler for one side, with unified guards."""
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        side_key = str(side).strip().lower()
        if side_key not in ("left", "right"):
            raise ValueError(f"side must be 'left' or 'right', got: {side!r}")
        handler = (
            self.left_hand_tactile_handler
            if side_key == "left"
            else self.right_hand_tactile_handler
        )
        if handler is None:
            raise ROS2InterfaceError(
                f"No hand tactile handler for side={side_key!r}; start "
                f"can-ros2-control with read_tactile:=true, or set config."
                f"{side_key}_hand_tactile_topic_prefix before connect()"
            )
        return handler

    def get_hand_tactile(
        self, side: str, finger: str
    ) -> "UInt8MultiArray | Dict[str, UInt8MultiArray]":
        return self._get_hand_tactile_handler(side).get(finger)

    def enter_compliance(self) -> None:
        """Enter COMPLIANCE FSM (auto HOLD transit via send_fsm_command)."""
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        self.send_fsm_command(FSM_COMPLIANCE)

    def set_compliance_force(
        self,
        task_selection: Sequence[float],
        force_setpoint: Sequence[float],
        force_xmax_lin: float | None = None,
        force_xmax_ang: float | None = None,
    ) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        sel = [float(x) for x in task_selection]
        fdes = [float(x) for x in force_setpoint]
        if len(sel) != 6 or len(fdes) != 6:
            raise ValueError(
                "task_selection and force_setpoint must each have length 6 "
                f"[Fx,Fy,Fz,Mx,My,Mz] (got {len(sel)}, {len(fdes)})"
            )

        params: dict[str, object] = {
            "compliance_task_selection": sel,
            "compliance_force_setpoint": fdes,
        }

        if force_xmax_lin is not None:
            lin = float(force_xmax_lin)
            if not math.isfinite(lin) or lin < 0.0:
                raise ValueError(
                    f"force_xmax_lin must be a finite float >= 0 (meters), got {force_xmax_lin!r}"
                )
            params["compliance_hybrid_force_xmax_lin"] = lin

        if force_xmax_ang is not None:
            ang = float(force_xmax_ang)
            if not math.isfinite(ang) or ang < 0.0:
                raise ValueError(
                    f"force_xmax_ang must be a finite float >= 0 (radians), got {force_xmax_ang!r}"
                )
            params["compliance_hybrid_force_xmax_ang"] = ang

        ctrl = self.arm_controller
        if not ctrl:
            raise ROS2InterfaceError("Cannot resolve arm_controller node for set_parameters")
        ok = self.set_node_parameters(ctrl, params)
        if not ok:
            raise ROS2InterfaceError(f"Failed to set compliance force parameters on {ctrl}")

    def call_compliance_zero_wrench(self, timeout_sec: float = 5.0) -> None:
        """Request FT zero calibration (Trigger). Does not wait for zero_cal_done."""
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        client = self.compliance_zero_wrench_client
        if client is None:
            raise ROS2InterfaceError("compliance_zero_wrench client not initialized")
        if not client.wait_for_service(timeout_sec=2.0):
            raise ROS2InterfaceError(
                "/compliance_zero_wrench not available; enter COMPLIANCE first"
            )
        future = client.call_async(Trigger.Request())
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout=timeout_sec):
            raise ROS2InterfaceError("compliance_zero_wrench service call timed out")
        response = future.result()
        if response is None:
            raise ROS2InterfaceError("compliance_zero_wrench service call failed")
        if not response.success:
            raise ROS2InterfaceError(
                f"compliance_zero_wrench rejected: {response.message}"
            )

    def send_mode_command(self, command: str) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if self.mode_command_pub is None:
            logger.warning("Mode command publisher not initialized")
            return

        mode_msg = String()
        mode_msg.data = str(command)
        self.mode_command_pub.publish(mode_msg)
        time.sleep(self.MODE_SWITCH_SETTLE_TIME_SEC)

    def mode_command_matches_wbc_state(self, command: str) -> bool | None:
        return self.mode_commands_match_wbc_state([command])

    def mode_commands_match_wbc_state(self, commands: list[str] | tuple[str, ...]) -> bool | None:
        """对照 ``current_state`` 判断一组 mode 是否全部生效。

        同一字段若有多条命令，以最后一条为准。全部无映射时返回 None。
        """
        expects: Dict[str, int] = {}
        for raw in commands:
            key = str(raw).strip().upper()
            expect = self.MODE_COMMAND_TO_WBC_EXPECT.get(key)
            if expect is None:
                continue
            field, value = expect
            expects[field] = int(value)
        if not expects:
            return None
        if self.wbc_state is None:
            return None
        for field, value in expects.items():
            if int(getattr(self.wbc_state, field)) != value:
                return False
        return True

    def wait_until_mode_command_applied(
        self,
        command: str,
        *,
        timeout: float = 5.0,
        poll_period: float = 0.05,
        time_now_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
    ) -> bool:
        """等待 ``/ocs2_wbc_controller/current_state`` 反映给定 mode command。"""
        return self.wait_until_mode_commands_applied(
            [command],
            timeout=timeout,
            poll_period=poll_period,
            time_now_fn=time_now_fn,
            sleep_fn=sleep_fn,
        )

    def wait_until_mode_commands_applied(
        self,
        commands: list[str] | tuple[str, ...],
        *,
        timeout: float = 5.0,
        poll_period: float = 0.05,
        time_now_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
    ) -> bool:
        keys = [str(c).strip().upper() for c in commands if str(c).strip()]
        expects: Dict[str, int] = {}
        for key in keys:
            expect = self.MODE_COMMAND_TO_WBC_EXPECT.get(key)
            if expect is None:
                continue
            field, value = expect
            expects[field] = int(value)
        if not expects:
            logger.debug(f"No WBC current_state mapping for modes={keys!r}; skip wait")
            return True

        now_fn = time_now_fn or time.monotonic
        wait_fn = sleep_fn or time.sleep
        start = now_fn()
        while (now_fn() - start) <= max(0.0, float(timeout)):
            matched = self.mode_commands_match_wbc_state(keys)
            if matched is True:
                logger.debug(
                    f"Modes {keys!r} confirmed on /ocs2_wbc_controller/current_state "
                    f"(expect {expects})"
                )
                return True
            wait_fn(max(0.0, float(poll_period)))

        cur: Dict[str, int | None] = {}
        for field in expects:
            if self.wbc_state is not None:
                cur[field] = int(getattr(self.wbc_state, field))
            else:
                cur[field] = None
        logger.warning(
            f"Timeout waiting for modes {keys!r} on current_state "
            f"(expect {expects}, got {cur})"
        )
        return False

    def auto_switch_fsm_state(self, target_state: int) -> bool:
        valid_state_codes = {1, 2, 3, 4}
        if target_state not in valid_state_codes:
            raise ValueError(
                f"Invalid target_state={target_state}, must be one of {sorted(valid_state_codes)}"
            )

        current_state = self.get_fsm_state()
        if current_state == target_state:
            logger.debug(f"FSM already in target state {target_state}, skipping switch")
            return False

        self.send_fsm_command(target_state)
        logger.debug(f"Auto-switched FSM state: {current_state} -> {target_state}")
        return True

    def auto_switch_fsm_for_control(self, control_type: str) -> bool:
        """Auto-switch FSM state based on control category rules."""
        if not self._auto_switch_fsm_before_control:
            return False
        if self._defer_individual_joint_fsm_switch:
            return False

        normalized_type = control_type.strip().lower()
        valid_types = {"arm_pose", "arm_joint", "body_joint", "head_joint", "other"}
        if normalized_type not in valid_types:
            raise ValueError(
                f"Invalid control_type='{control_type}', must be one of {sorted(valid_types)}"
            )

        if normalized_type == "other":
            return False

        if normalized_type == "arm_pose":
            return self.auto_switch_fsm_state(FSM_OCS2)

        if normalized_type in ("arm_joint", "body_joint", "head_joint"):
            return self.auto_switch_fsm_state(FSM_MOVEJ)

        return False

    def _auto_switch_fsm_for_coordinated_joint_motion(
        self,
        *,
        has_body: bool,
        has_left: bool,
        has_right: bool,
        has_head: bool,
    ) -> bool:
        """``send_coordinated_joint_positions`` 入口：按本次下发的关节组选 FSM（WBC / 分体统一走 MoveJ）。"""
        if has_left or has_right:
            return self.auto_switch_fsm_for_control("arm_joint")
        if has_body:
            return self.auto_switch_fsm_for_control("body_joint")
        if has_head:
            return self.auto_switch_fsm_for_control("head_joint")
        return False

    def get_fsm_state(self) -> int:
        return self._current_fsm_state


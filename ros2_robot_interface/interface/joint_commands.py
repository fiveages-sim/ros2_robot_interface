"""Dual-arm, coordinated, and trajectory joint commands."""

import logging
import math
from typing import Dict, List, Optional
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from ..constants import is_body_joint_name, is_head_joint_name
from ..utils.exceptions import ROS2NotConnectedError

logger = logging.getLogger(__name__)


class JointCommandMixin:
    """Dual-arm, coordinated, and trajectory joint commands."""

    def _cache_wbc_joint_targets(
        self,
        joint_names: List[str],
        explicit_positions: Optional[List[float]],
        name_to_cmd: Dict[str, float],
        state_name_to_pos: Dict[str, float],
        cache_attr: str,
    ) -> None:
        """Cache resolved body/head targets for check_arrive after WBC unified publish."""
        if not joint_names:
            return
        if explicit_positions is not None:
            setattr(self, cache_attr, list(explicit_positions))
            return
        resolved: List[float] = []
        for joint_name in joint_names:
            if joint_name in name_to_cmd:
                resolved.append(name_to_cmd[joint_name])
            elif joint_name in state_name_to_pos:
                resolved.append(state_name_to_pos[joint_name])
            else:
                return
        if len(resolved) == len(joint_names):
            setattr(self, cache_attr, resolved)

    def _assemble_wbc_command_from_lists(
        self,
        left_arm_positions: List[float],
        right_arm_positions: List[float],
        body_positions: Optional[List[float]],
        head_positions: Optional[List[float]],
        *,
        include_body: bool,
        include_head: bool,
    ) -> List[float]:
        self.ensure_joint_categories()
        slots = [(name, self._limb_slot(name)) for name in self._controller_joint_order]
        groups: Dict[str, List[str]] = {"left": [], "right": [], "body": [], "head": []}
        for name, slot in slots:
            if slot in groups:
                groups[slot].append(name)

        if len(left_arm_positions) != len(groups["left"]):
            raise ValueError(
                "Left arm position count does not match controller joints: "
                f"got {len(left_arm_positions)}, expected {len(groups['left'])}"
            )
        if len(right_arm_positions) != len(groups["right"]):
            raise ValueError(
                "Right arm position count does not match controller joints: "
                f"got {len(right_arm_positions)}, expected {len(groups['right'])}"
            )
        if include_body and body_positions is not None and len(body_positions) != len(groups["body"]):
            raise ValueError(
                "Body position count does not match controller joints: "
                f"got {len(body_positions)}, expected {len(groups['body'])}"
            )
        if include_head and head_positions is not None and len(head_positions) != len(groups["head"]):
            raise ValueError(
                "Head position count does not match controller joints: "
                f"got {len(head_positions)}, expected {len(groups['head'])}"
            )

        latest_state = self.get_joint_state(categorized=False)
        state_name_to_pos: Dict[str, float] = {}
        if latest_state:
            names = latest_state.get("names", [])
            positions = latest_state.get("positions", [])
            for index, name in enumerate(names):
                if index < len(positions):
                    state_name_to_pos[name] = positions[index]

        supplied = {
            "left": list(left_arm_positions),
            "right": list(right_arm_positions),
            "body": list(body_positions) if include_body and body_positions is not None else None,
            "head": list(head_positions) if include_head and head_positions is not None else None,
        }
        cursors = {key: 0 for key in supplied}
        combined: List[float] = []
        for name, slot in slots:
            command = supplied.get(slot)
            if command is not None:
                combined.append(command[cursors[slot]])
                cursors[slot] += 1
                continue
            if name in state_name_to_pos:
                combined.append(state_name_to_pos[name])
                continue
            logger.warning("Joint '%s' unavailable, using 0.0 for WBC command", name)
            combined.append(0.0)

        if include_body:
            self._cache_wbc_joint_targets(
                groups["body"],
                list(body_positions) if body_positions is not None else None,
                {},
                state_name_to_pos,
                "body_target_positions",
            )
        if include_head:
            self._cache_wbc_joint_targets(
                groups["head"],
                list(head_positions) if head_positions is not None else None,
                {},
                state_name_to_pos,
                "head_target_positions",
            )
        return combined

    def send_dual_arm_joint_positions(
        self,
        left_arm_positions: List[float],
        right_arm_positions: List[float],
        body_positions: Optional[List[float]] = None,
        head_positions: Optional[List[float]] = None,
    ) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if not (self.config.right_end_effector_target_topic or self.config.right_arm_joint_controller_topic):
            raise ValueError(
                "Dual-arm joint control requires right-side configuration. "
                "Neither right_end_effector_target_topic nor right_arm_joint_controller_topic is configured."
            )

        if self.unified_arm_joint_controller_pub is None:
            raise ROS2NotConnectedError(
                "Unified arm joint controller publisher not initialized. "
                "Unified arm joint controller topic not found. "
                "Please ensure /ocs2_wbc_controller/target_joint_position or "
                "/ocs2_arm_controller/target_joint_position topic exists."
            )

        if not left_arm_positions or not right_arm_positions:
            raise ValueError("Both left_arm_positions and right_arm_positions must not be empty")

        self.auto_switch_fsm_for_control("arm_joint")
        # In async-parameter mode make sure controller joint lists are loaded
        # before deciding between controller-order and name-based assembly.
        self.ensure_joint_categories()

        unified_topic = self.config.unified_arm_joint_controller_topic
        is_wbc_controller = unified_topic and "ocs2_wbc_controller" in unified_topic
        use_controller_lists = bool(
            is_wbc_controller and self._controller_joint_order and self._exhaustive_categories
        )
        if not use_controller_lists and len(left_arm_positions) != len(right_arm_positions):
            raise ValueError(
                f"Left and right arm must have the same number of joints. "
                f"Got {len(left_arm_positions)} and {len(right_arm_positions)}"
            )

        if use_controller_lists:
            combined_positions = self._assemble_wbc_command_from_lists(
                left_arm_positions,
                right_arm_positions,
                body_positions,
                head_positions,
                include_body=bool(self._wbc_has_body_joint_topic),
                include_head=bool(self._wbc_has_head_joint_topic),
            )
        elif is_wbc_controller:
            include_body_in_unified = bool(self._wbc_has_body_joint_topic)
            include_head_in_unified = bool(self._wbc_has_head_joint_topic)
            configured_joint_names = list(self.config.joint_names or [])
            if not configured_joint_names:
                logger.warning(
                    "config.joint_names is empty for WBC controller, falling back to "
                    "body + left + right ordering (head joints will be ignored)"
                )
                combined_positions = list(left_arm_positions) + list(right_arm_positions)
                if include_body_in_unified:
                    resolved_body: Optional[List[float]] = body_positions
                    if resolved_body is None:
                        categorized_state = self.get_joint_state(categorized=True)
                        if categorized_state and categorized_state.get('body', {}).get('positions'):
                            resolved_body = list(categorized_state['body']['positions'])
                    if resolved_body is None:
                        logger.warning("Body joint positions not available, using zeros for WBC controller")
                        resolved_body = [0.0] * 4
                    combined_positions = list(resolved_body) + combined_positions
                    self.body_target_positions = list(resolved_body)
            else:
                body_joint_names: List[str] = []
                left_arm_joint_names: List[str] = []
                right_arm_joint_names: List[str] = []
                head_joint_names: List[str] = []
                ignored_joint_names: List[str] = []

                for joint_name in configured_joint_names:
                    name_lower = joint_name.lower()
                    if "gripper" in name_lower or "hand" in name_lower:
                        continue
                    if name_lower.startswith("left_"):
                        left_arm_joint_names.append(joint_name)
                    elif name_lower.startswith("right_"):
                        right_arm_joint_names.append(joint_name)
                    elif is_body_joint_name(joint_name):
                        # body* / lift_joint / leg_*：与 StateMoveJ body 前缀及 _categorize_joints 一致
                        body_joint_names.append(joint_name)
                    elif is_head_joint_name(joint_name):
                        head_joint_names.append(joint_name)
                    else:
                        ignored_joint_names.append(joint_name)

                if ignored_joint_names:
                    logger.warning(
                        "Ignoring unsupported joint names in config.joint_names for WBC: %s",
                        ignored_joint_names,
                    )

                if len(left_arm_positions) != len(left_arm_joint_names):
                    raise ValueError(
                        "Left arm position count does not match config.joint_names: "
                        f"got {len(left_arm_positions)}, expected {len(left_arm_joint_names)}"
                    )
                if len(right_arm_positions) != len(right_arm_joint_names):
                    raise ValueError(
                        "Right arm position count does not match config.joint_names: "
                        f"got {len(right_arm_positions)}, expected {len(right_arm_joint_names)}"
                    )

                if (
                    include_body_in_unified
                    and body_positions is not None
                    and len(body_positions) != len(body_joint_names)
                ):
                    raise ValueError(
                        "Body position count does not match config.joint_names: "
                        f"got {len(body_positions)}, expected {len(body_joint_names)}"
                    )
                if (
                    include_head_in_unified
                    and head_positions is not None
                    and len(head_positions) != len(head_joint_names)
                ):
                    raise ValueError(
                        "Head position count does not match config.joint_names: "
                        f"got {len(head_positions)}, expected {len(head_joint_names)}"
                    )

                latest_state = self.get_joint_state(categorized=False)
                state_name_to_pos: Dict[str, float] = {}
                if latest_state:
                    names = latest_state.get("names", [])
                    positions = latest_state.get("positions", [])
                    for i, name in enumerate(names):
                        if i < len(positions):
                            state_name_to_pos[name] = positions[i]

                left_name_to_cmd = dict(zip(left_arm_joint_names, left_arm_positions))
                right_name_to_cmd = dict(zip(right_arm_joint_names, right_arm_positions))
                body_name_to_cmd = dict(zip(body_joint_names, body_positions or [])) if include_body_in_unified else {}
                head_name_to_cmd = dict(zip(head_joint_names, head_positions or [])) if include_head_in_unified else {}

                target_joint_names: List[str] = []
                if include_body_in_unified:
                    target_joint_names.extend(body_joint_names)
                target_joint_names.extend(left_arm_joint_names)
                target_joint_names.extend(right_arm_joint_names)
                if include_head_in_unified:
                    target_joint_names.extend(head_joint_names)
                ordered_joint_names: List[str] = list(target_joint_names)

                missing_in_state = [n for n in ordered_joint_names if n not in state_name_to_pos]
                if missing_in_state:
                    logger.warning(
                        "Some WBC joints are missing in latest joint_states, using config order fallback "
                        "and/or zeros for: %s",
                        missing_in_state,
                    )

                combined_positions = []
                for joint_name in ordered_joint_names:
                    if joint_name in left_name_to_cmd:
                        combined_positions.append(left_name_to_cmd[joint_name])
                    elif joint_name in right_name_to_cmd:
                        combined_positions.append(right_name_to_cmd[joint_name])
                    elif joint_name in body_name_to_cmd:
                        combined_positions.append(body_name_to_cmd[joint_name])
                    elif joint_name in head_name_to_cmd:
                        combined_positions.append(head_name_to_cmd[joint_name])
                    elif joint_name in state_name_to_pos:
                        combined_positions.append(state_name_to_pos[joint_name])
                    else:
                        logger.warning("Joint '%s' unavailable, using 0.0 for WBC command", joint_name)
                        combined_positions.append(0.0)

                expected_total = len(target_joint_names)
                if len(combined_positions) != expected_total:
                    raise ValueError(
                        "WBC command dimension mismatch: "
                        f"got {len(combined_positions)}, expected {expected_total}"
                    )

                if include_body_in_unified:
                    self._cache_wbc_joint_targets(
                        body_joint_names,
                        body_positions,
                        body_name_to_cmd,
                        state_name_to_pos,
                        "body_target_positions",
                    )
                if include_head_in_unified:
                    self._cache_wbc_joint_targets(
                        head_joint_names,
                        head_positions,
                        head_name_to_cmd,
                        state_name_to_pos,
                        "head_target_positions",
                    )

            logger.debug(
                "WBC controller: left=%s, right=%s, body=%s, head=%s, total=%s",
                len(left_arm_positions),
                len(right_arm_positions),
                len(body_positions) if body_positions is not None else "auto",
                len(head_positions) if head_positions is not None else "auto",
                len(combined_positions),
            )
        else:
            # ARM 控制器只需要左臂 + 右臂
            if body_positions is not None or head_positions is not None:
                logger.warning(
                    "send_dual_arm_joint_positions: body_positions/head_positions are ignored "
                    "under non-WBC unified arm controller (%s). "
                    "Only left+right arm joints are published. "
                    "Use send_body_joint_positions / send_head_joint_positions "
                    "(or send_coordinated_joint_positions) for body/head.",
                    unified_topic,
                )
                print(
                    "[warn] send_dual_arm_joint_positions: body/head targets will NOT execute "
                    f"on non-WBC stack ({unified_topic}); only left+right arms are sent.",
                    flush=True,
                )
            combined_positions = left_arm_positions + right_arm_positions
            logger.debug(f"ARM controller: left={len(left_arm_positions)}, right={len(right_arm_positions)}, total={len(combined_positions)}")

        msg = Float64MultiArray()
        msg.data = combined_positions
        self.unified_arm_joint_controller_pub.publish(msg)

    def _is_wbc_unified_joint_topic(self) -> bool:
        ut = self.config.unified_arm_joint_controller_topic or ""
        return "ocs2_wbc_controller" in ut

    def send_coordinated_joint_positions(
        self,
        body_positions: Optional[List[float]] = None,
        left_arm_positions: Optional[List[float]] = None,
        right_arm_positions: Optional[List[float]] = None,
        head_positions: Optional[List[float]] = None,
        *,
        auto_switch_fsm: bool = True,
    ) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        def _as_vec(xs: Optional[List[float]]) -> Optional[List[float]]:
            if xs is None or len(xs) == 0:
                return None
            return [float(x) for x in xs]

        body = _as_vec(body_positions)
        left = _as_vec(left_arm_positions)
        right = _as_vec(right_arm_positions)
        head = _as_vec(head_positions)

        if body is None and left is None and right is None and head is None:
            raise ValueError(
                "send_coordinated_joint_positions: at least one of body_positions, "
                "left_arm_positions, right_arm_positions, head_positions must be non-empty"
            )

        if auto_switch_fsm:
            self._auto_switch_fsm_for_coordinated_joint_motion(
                has_body=body is not None,
                has_left=left is not None,
                has_right=right is not None,
                has_head=head is not None,
            )

        prev_defer = self._defer_individual_joint_fsm_switch
        self._defer_individual_joint_fsm_switch = True
        try:
            self._send_coordinated_joint_positions_routed(
                body=body,
                left=left,
                right=right,
                head=head,
            )
        finally:
            self._defer_individual_joint_fsm_switch = prev_defer

    def _held_arm_joint_positions(self, side: str) -> Optional[List[float]]:
        cat = self.get_joint_state(categorized=True) or {}
        positions = (cat.get(f"{side}_arm") or {}).get("positions")
        if not positions or len(positions) < 7:
            return None
        return [float(value) for value in positions[:7]]

    def _route_wbc_coordinated_joints(
        self,
        *,
        body: Optional[List[float]],
        left: Optional[List[float]],
        right: Optional[List[float]],
        head: Optional[List[float]],
    ) -> bool:
        """Send through the WBC unified topic when body/head subtopics allow it."""
        unified_topic = self.config.unified_arm_joint_controller_topic or ""
        has_unified = self.unified_arm_joint_controller_pub is not None
        dual_mode = bool(
            self.config.right_end_effector_target_topic or self.config.right_arm_joint_controller_topic
        )
        using_wbc_controller = "ocs2_wbc_controller" in unified_topic
        if not (using_wbc_controller and has_unified and dual_mode):
            return False
        wbc_body = body if self._wbc_has_body_joint_topic else None
        wbc_head = head if self._wbc_has_head_joint_topic else None
        if left and right:
            self.send_dual_arm_joint_positions(
                left, right, body_positions=wbc_body, head_positions=wbc_head
            )
            if body is not None and not self._wbc_has_body_joint_topic:
                if self.body_joint_controller_pub is not None:
                    self.send_body_joint_positions(body)
                else:
                    logger.warning(
                        "send_coordinated_joint_positions: WBC topic has no /body channel and "
                        "body_joint_controller_pub is not initialized; body command skipped"
                    )
            if head is not None and not self._wbc_has_head_joint_topic:
                if self.head_joint_controller_pub is not None:
                    self.send_head_joint_positions(head)
                else:
                    logger.warning(
                        "send_coordinated_joint_positions: WBC topic has no /head channel and "
                        "head_joint_controller_pub is not initialized; head command skipped"
                    )
            return True
        if left and not right:
            rh = self._held_arm_joint_positions("right")
            if not rh:
                raise ValueError(
                    "send_coordinated_joint_positions (WBC): right arm omitted and "
                    "right arm positions unavailable from joint_states"
                )
            self.send_dual_arm_joint_positions(
                left, rh, body_positions=wbc_body, head_positions=wbc_head
            )
            if body is not None and not self._wbc_has_body_joint_topic:
                if self.body_joint_controller_pub is not None:
                    self.send_body_joint_positions(body)
                else:
                    logger.warning(
                        "send_coordinated_joint_positions: WBC topic has no /body channel and "
                        "body_joint_controller_pub is not initialized; body command skipped"
                    )
            if head is not None and not self._wbc_has_head_joint_topic:
                if self.head_joint_controller_pub is not None:
                    self.send_head_joint_positions(head)
                else:
                    logger.warning(
                        "send_coordinated_joint_positions: WBC topic has no /head channel and "
                        "head_joint_controller_pub is not initialized; head command skipped"
                    )
            return True
        if right and not left:
            lh = self._held_arm_joint_positions("left")
            if not lh:
                raise ValueError(
                    "send_coordinated_joint_positions (WBC): left arm omitted and "
                    "left arm positions unavailable from joint_states"
                )
            self.send_dual_arm_joint_positions(
                lh, right, body_positions=wbc_body, head_positions=wbc_head
            )
            if body is not None and not self._wbc_has_body_joint_topic:
                if self.body_joint_controller_pub is not None:
                    self.send_body_joint_positions(body)
                else:
                    logger.warning(
                        "send_coordinated_joint_positions: WBC topic has no /body channel and "
                        "body_joint_controller_pub is not initialized; body command skipped"
                    )
            if head is not None and not self._wbc_has_head_joint_topic:
                if self.head_joint_controller_pub is not None:
                    self.send_head_joint_positions(head)
                else:
                    logger.warning(
                        "send_coordinated_joint_positions: WBC topic has no /head channel and "
                        "head_joint_controller_pub is not initialized; head command skipped"
                    )
            return True
        if body is not None or head is not None:
            lh = self._held_arm_joint_positions("left")
            rh = self._held_arm_joint_positions("right")
            if not lh or not rh:
                raise ValueError(
                    "send_coordinated_joint_positions (WBC): only body/head given but "
                    "could not read both arms from joint_states"
                )
            self.send_dual_arm_joint_positions(
                lh, rh, body_positions=wbc_body, head_positions=wbc_head
            )
            if body is not None and not self._wbc_has_body_joint_topic:
                if self.body_joint_controller_pub is not None:
                    self.send_body_joint_positions(body)
                else:
                    logger.warning(
                        "send_coordinated_joint_positions: WBC topic has no /body channel and "
                        "body_joint_controller_pub is not initialized; body command skipped"
                    )
            if head is not None and not self._wbc_has_head_joint_topic:
                if self.head_joint_controller_pub is not None:
                    self.send_head_joint_positions(head)
                else:
                    logger.warning(
                        "send_coordinated_joint_positions: WBC topic has no /head channel and "
                        "head_joint_controller_pub is not initialized; head command skipped"
                    )
            return True

        return False

    def _route_arm_unified_coordinated_joints(
        self,
        *,
        body: Optional[List[float]],
        left: Optional[List[float]],
        right: Optional[List[float]],
        head: Optional[List[float]],
    ) -> bool:
        """Arm controller: unified arm command, body and head on split topics."""
        unified_topic = self.config.unified_arm_joint_controller_topic or ""
        has_unified = self.unified_arm_joint_controller_pub is not None
        dual_mode = bool(
            self.config.right_end_effector_target_topic or self.config.right_arm_joint_controller_topic
        )
        using_arm_controller = "ocs2_arm_controller" in unified_topic
        if not (using_arm_controller and has_unified and dual_mode and left and right):
            return False
        self.send_dual_arm_joint_positions(left, right)
        if body is not None:
            if self.body_joint_controller_pub is not None:
                self.send_body_joint_positions(body)
            else:
                logger.warning(
                    "send_coordinated_joint_positions: body_positions set but "
                    "body_joint_controller_pub is not initialized; body command skipped"
                )
        if head is not None and self.head_joint_controller_pub is not None:
            self.send_head_joint_positions(head)
        elif head is not None:
            logger.warning(
                "send_coordinated_joint_positions: head_positions set but "
                "head_joint_controller_pub is not initialized; head command skipped"
            )
        return True


    def _route_split_coordinated_joints(
        self,
        *,
        body: Optional[List[float]],
        left: Optional[List[float]],
        right: Optional[List[float]],
        head: Optional[List[float]],
    ) -> None:
        """Per-arm handlers plus split body and head publishers."""
        sent_any = False
        if left and self.left_arm_handler is not None:
            self.left_arm_handler.send_joint_positions(left)
            sent_any = True
        if right and self.right_arm_handler is not None:
            self.right_arm_handler.send_joint_positions(right)
            sent_any = True
        if body is not None:
            if self.body_joint_controller_pub is not None:
                self.send_body_joint_positions(body)
                sent_any = True
            else:
                logger.warning(
                    "send_coordinated_joint_positions: body_positions set but "
                    "body_joint_controller_pub is not initialized; body command skipped"
                )
        if head is not None and self.head_joint_controller_pub is not None:
            self.send_head_joint_positions(head)
            sent_any = True
        elif head is not None:
            logger.warning(
                "send_coordinated_joint_positions: head_positions set but "
                "head_joint_controller_pub is not initialized; head command skipped"
            )

        if not sent_any:
            raise ValueError(
                "send_coordinated_joint_positions: could not send any targets "
                "(check dual-arm mode, unified topic, and arm handlers)"
            )

    def _send_coordinated_joint_positions_routed(
        self,
        *,
        body: Optional[List[float]],
        left: Optional[List[float]],
        right: Optional[List[float]],
        head: Optional[List[float]],
    ) -> None:
        if self._route_wbc_coordinated_joints(body=body, left=left, right=right, head=head):
            return
        if self._route_arm_unified_coordinated_joints(body=body, left=left, right=right, head=head):
            return
        self._route_split_coordinated_joints(body=body, left=left, right=right, head=head)

    def send_joint_trajectory(self,
                             joint_names: List[str],
                             waypoints: List[List[float]],
                             movej_trajectory_duration: float | None = None,
                             movej_trajectory_blend_ratio: float | None = None) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        
        if not waypoints or len(waypoints) < 2:
            raise ValueError("At least 2 waypoints are required (current position will be added as first waypoint)")
        
        if len(joint_names) == 0:
            raise ValueError("joint_names cannot be empty")
        
        if self.arm_trajectory_pub is None:
            raise ROS2NotConnectedError("Arm trajectory publisher not initialized. "
                                       "Arm joint controller topic not configured.")

        self.auto_switch_fsm_for_control("arm_joint")
        
        # Check waypoint dimensions
        for i, waypoint in enumerate(waypoints):
            if len(waypoint) != len(joint_names):
                raise ValueError(f"Waypoint {i} has {len(waypoint)} positions, but expected {len(joint_names)}")

        parameters = {}
        if movej_trajectory_duration is not None:
            if not math.isfinite(movej_trajectory_duration) or movej_trajectory_duration <= 0:
                raise ValueError("movej_trajectory_duration must be finite and positive")
            parameters["movej_trajectory_duration"] = float(movej_trajectory_duration)
        if movej_trajectory_blend_ratio is not None:
            if not math.isfinite(movej_trajectory_blend_ratio) or not 0 <= movej_trajectory_blend_ratio <= 1:
                raise ValueError("movej_trajectory_blend_ratio must be finite and within [0, 1]")
            parameters["movej_trajectory_blend_ratio"] = float(movej_trajectory_blend_ratio)
        if parameters:
            ctrl = self.arm_controller
            if not ctrl:
                raise ROS2NotConnectedError("Controller node unknown; cannot set trajectory parameters")
            if not self.set_node_parameters(ctrl, parameters):
                logger.warning("Failed to set trajectory parameters on %s", ctrl)

        # Create JointTrajectory message
        trajectory_msg = JointTrajectory()
        trajectory_msg.header.stamp = self.robot_node.get_clock().now().to_msg()
        trajectory_msg.header.frame_id = ""
        trajectory_msg.joint_names = joint_names
        
        # Add waypoints (current position will be added as first point by the controller)
        for i, waypoint in enumerate(waypoints):
            point = JointTrajectoryPoint()
            point.positions = waypoint
            # ponytail: temporary positive, increasing times for controller validation;
            # planning still uses movej_trajectory_duration. Unify timing semantics later.
            point.time_from_start.sec = i + 1
            trajectory_msg.points.append(point)
        
        # Publish trajectory
        self.arm_trajectory_pub.publish(trajectory_msg)
        
        # Determine which arm(s) are being controlled based on joint names
        left_arm_joints = [name for name in joint_names if name.lower().startswith('left_')]
        right_arm_joints = [name for name in joint_names if name.lower().startswith('right_')]
        
        if left_arm_joints and right_arm_joints:
            arm_info = "dual-arm"
        elif left_arm_joints:
            arm_info = "left arm"
        elif right_arm_joints:
            arm_info = "right arm"
        else:
            arm_info = "arms (joint names don't match left_/right_ pattern)"
        
        logger.info(f"Published {arm_info} joint trajectory with {len(waypoints)} waypoints "
                   f"for {len(joint_names)} joints")
        logger.debug(f"Joint names: {joint_names}")
        logger.debug(f"Waypoints: {len(waypoints)} points")

    def send_body_joint_trajectory(self,
                                   joint_names: List[str],
                                   waypoints: List[List[float]],
                                   movej_trajectory_duration: float | None = None,
                             movej_trajectory_blend_ratio: float | None = None) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if not waypoints or len(waypoints) < 2:
            raise ValueError("At least 2 waypoints are required (current position will be added as first waypoint)")

        if len(joint_names) == 0:
            raise ValueError("joint_names cannot be empty")

        if self.body_joint_trajectory_pub is None:
            logger.warning(
                "Body joint trajectory publisher not initialized. Set body_joint_trajectory_topic in config."
            )
            return

        self.auto_switch_fsm_for_control("body_joint")

        for i, waypoint in enumerate(waypoints):
            if len(waypoint) != len(joint_names):
                raise ValueError(f"Waypoint {i} has {len(waypoint)} positions, but expected {len(joint_names)}")

        parameters = {}
        if movej_trajectory_duration is not None:
            if not math.isfinite(movej_trajectory_duration) or movej_trajectory_duration <= 0:
                raise ValueError("movej_trajectory_duration must be finite and positive")
            parameters["movej_trajectory_duration"] = float(movej_trajectory_duration)
        if movej_trajectory_blend_ratio is not None:
            if not math.isfinite(movej_trajectory_blend_ratio) or not 0 <= movej_trajectory_blend_ratio <= 1:
                raise ValueError("movej_trajectory_blend_ratio must be finite and within [0, 1]")
            parameters["movej_trajectory_blend_ratio"] = float(movej_trajectory_blend_ratio)
        if parameters:
            ctrl = self.body_controller
            if not ctrl:
                raise ROS2NotConnectedError("Controller node unknown; cannot set trajectory parameters")
            if not self.set_node_parameters(ctrl, parameters):
                logger.warning("Failed to set trajectory parameters on %s", ctrl)

        trajectory_msg = JointTrajectory()
        trajectory_msg.header.stamp = self.robot_node.get_clock().now().to_msg()
        trajectory_msg.header.frame_id = ""
        trajectory_msg.joint_names = joint_names

        for waypoint in waypoints:
            point = JointTrajectoryPoint()
            point.positions = waypoint
            trajectory_msg.points.append(point)

        self.body_joint_trajectory_pub.publish(trajectory_msg)

        self.body_target_positions = waypoints[-1].copy()

        logger.info(f"Published body joint trajectory with {len(waypoints)} waypoints for {len(joint_names)} joints")
        logger.debug(f"Joint names: {joint_names}")
        logger.debug(f"Waypoints: {len(waypoints)} points")

    def send_head_joint_trajectory(self,
                                   joint_names: List[str],
                                   waypoints: List[List[float]],
                                   movej_trajectory_duration: float | None = None,
                             movej_trajectory_blend_ratio: float | None = None) -> None:
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")

        if not waypoints or len(waypoints) < 2:
            raise ValueError("At least 2 waypoints are required (current position will be added as first waypoint)")

        if len(joint_names) == 0:
            raise ValueError("joint_names cannot be empty")

        if self.head_joint_trajectory_pub is None:
            logger.warning(
                "Head joint trajectory publisher not initialized. Set head_joint_trajectory_topic in config."
            )
            return

        self.auto_switch_fsm_for_control("head_joint")

        for i, waypoint in enumerate(waypoints):
            if len(waypoint) != len(joint_names):
                raise ValueError(f"Waypoint {i} has {len(waypoint)} positions, but expected {len(joint_names)}")

        parameters = {}
        if movej_trajectory_duration is not None:
            if not math.isfinite(movej_trajectory_duration) or movej_trajectory_duration <= 0:
                raise ValueError("movej_trajectory_duration must be finite and positive")
            parameters["movej_trajectory_duration"] = float(movej_trajectory_duration)
        if movej_trajectory_blend_ratio is not None:
            if not math.isfinite(movej_trajectory_blend_ratio) or not 0 <= movej_trajectory_blend_ratio <= 1:
                raise ValueError("movej_trajectory_blend_ratio must be finite and within [0, 1]")
            parameters["movej_trajectory_blend_ratio"] = float(movej_trajectory_blend_ratio)
        if parameters:
            ctrl = self._controller_node_from_topic(self.config.head_joint_controller_topic)
            if not ctrl:
                raise ROS2NotConnectedError("Controller node unknown; cannot set trajectory parameters")
            if not self.set_node_parameters(ctrl, parameters):
                logger.warning("Failed to set trajectory parameters on %s", ctrl)

        trajectory_msg = JointTrajectory()
        trajectory_msg.header.stamp = self.robot_node.get_clock().now().to_msg()
        trajectory_msg.header.frame_id = ""
        trajectory_msg.joint_names = joint_names

        for waypoint in waypoints:
            point = JointTrajectoryPoint()
            point.positions = waypoint
            trajectory_msg.points.append(point)

        self.head_joint_trajectory_pub.publish(trajectory_msg)

        self.head_target_positions = waypoints[-1].copy()

        logger.info(f"Published head joint trajectory with {len(waypoints)} waypoints for {len(joint_names)} joints")
        logger.debug(f"Joint names: {joint_names}")
        logger.debug(f"Waypoints: {len(waypoints)} points")


"""Arrival checks for poses, joints, and grippers."""

import logging
import math
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple
from ..utils.quat_pose import check_planar_pose_arrival, check_pose_arrival

logger = logging.getLogger(__name__)


class ArrivalMixin:
    """Arrival checks for poses, joints, and grippers."""

    def _check_joint_arrival(self, part_name: str, target_positions: Optional[List[float]], 
                            current_positions: Optional[List[float]], threshold: float) -> Dict[str, Any]:
        """Check if joint positions have arrived at target."""
        arrived = False
        distance = float('inf')
        
        if target_positions is not None and current_positions is not None:
            if len(current_positions) == len(target_positions):
                distance = sum((c - t) ** 2 for c, t in zip(current_positions, target_positions)) ** 0.5
                arrived = distance < threshold
                
                print(f"  [位置检查-{part_name}] 当前位置: {[f'{p:.4f}' for p in current_positions]}")
                print(f"  [位置检查-{part_name}] 目标位置: {[f'{p:.4f}' for p in target_positions]}")
                print(f"  [位置检查-{part_name}] 距离: {distance:.4f} 弧度 (阈值: {threshold:.4f})")
                print(f"  [位置检查-{part_name}] {'✓ 已到达目标位置' if arrived else '✗ 未到达目标位置'}")
                print()
        
        return {'arrived': arrived, 'distance': distance}

    def check_arrive(
        self,
        part: Optional[str] = None,
        position_threshold: Optional[float] = None,
        *,
        arm_pose_threshold: Optional[float] = None,
        arm_orient_threshold: Optional[float] = None,
    ) -> Optional[Dict[str, Any]]:
        """Check if head, body, arms, or grippers have arrived at target."""
        if not self.is_connected:
            return None
        
        is_dual_arm = self.config.right_end_effector_pose_topic is not None
        
        if part == 'arm' and not is_dual_arm:
            part = 'left_arm'
        if part == 'gripper' and not is_dual_arm:
            part = 'left_gripper'
        
        threshold = position_threshold if position_threshold is not None else self.config.position_threshold
        result = {}
        
        categorized_state = self.get_joint_state(categorized=True)
        
        if part is None or part == 'head':
            head_data = categorized_state.get('head', {})
            head_result = self._check_joint_arrival('HEAD', self.head_target_positions, 
                                                   head_data.get('positions'), threshold)
            if part == 'head':
                return head_result
            result['head'] = head_result
        
        if part is None or part == 'body':
            body_data = categorized_state.get('body', {})
            body_result = self._check_joint_arrival('BODY', self.body_target_positions,
                                                   body_data.get('positions'), threshold)
            if part == 'body':
                return body_result
            result['body'] = body_result

        if part is None or part == 'body_pose':
            body_pose_result = check_pose_arrival(
                'BODY_POSE',
                self.get_body_current_pose(),
                self.get_body_current_target_pose(),
                arm_pose_threshold if arm_pose_threshold is not None else self.config.pose_position_threshold,
                arm_orient_threshold if arm_orient_threshold is not None else self.config.pose_orientation_threshold,
            )
            if part == 'body_pose':
                return body_pose_result
            result['body_pose'] = body_pose_result

        if part is None or part == 'head_pose':
            head_pose_result = check_pose_arrival(
                'HEAD_POSE',
                self.get_head_current_pose(),
                self.get_head_current_target_pose(),
                arm_pose_threshold if arm_pose_threshold is not None else self.config.pose_position_threshold,
                arm_orient_threshold if arm_orient_threshold is not None else self.config.pose_orientation_threshold,
            )
            if part == 'head_pose':
                return head_pose_result
            result['head_pose'] = head_pose_result

        if part is None or part == 'base_pose':
            base_pose_result = check_planar_pose_arrival(
                'BASE_POSE',
                self.get_base_current_pose(),
                self.get_base_current_target_pose(),
                arm_pose_threshold if arm_pose_threshold is not None else self.config.pose_position_threshold,
                arm_orient_threshold if arm_orient_threshold is not None else self.config.pose_orientation_threshold,
            )
            if part == 'base_pose':
                return base_pose_result
            result['base_pose'] = base_pose_result
        
        if part is None or part == 'left_arm':
            arm_result = self.left_arm_handler.check_arrival(arm_pose_threshold, arm_orient_threshold)
            if part == 'left_arm':
                return arm_result
            result['left_arm' if is_dual_arm else 'arm'] = arm_result
        
        if is_dual_arm and (part is None or part == 'right_arm'):
            right_arm_result = self.right_arm_handler.check_arrival(arm_pose_threshold, arm_orient_threshold)
            if part == 'right_arm':
                return right_arm_result
            result['right_arm'] = right_arm_result
        
        if part is None or part == 'left_gripper':
            if self.left_gripper_handler:
                gripper_category = 'left_gripper' if is_dual_arm else 'gripper'
                gripper_data = categorized_state.get(gripper_category, {})
                gripper_current = gripper_data.get('positions', [None])[0] if gripper_data.get('positions') else None
                
                left_gripper_result = self.left_gripper_handler.check_arrival(gripper_current)
                
                if part == 'left_gripper':
                    return left_gripper_result
                result['left_gripper' if is_dual_arm else 'gripper'] = left_gripper_result
        
        if is_dual_arm and (part is None or part == 'right_gripper'):
            if self.right_gripper_handler:
                right_gripper_data = categorized_state.get('right_gripper', {})
                right_gripper_current = right_gripper_data.get('positions', [None])[0] if right_gripper_data.get('positions') else None
                
                right_gripper_result = self.right_gripper_handler.check_arrival(right_gripper_current)
                
                if part == 'right_gripper':
                    return right_gripper_result
                result['right_gripper'] = right_gripper_result
        
        return result

    def wait_until_arrive(
        self,
        part: str = "arm",
        timeout: float = 3.0,
        poll_period: float = 0.05,
        position_threshold: Optional[float] = None,
        *,
        arm_pose_threshold: Optional[float] = None,
        arm_orient_threshold: Optional[float] = None,
        time_now_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
        wall_timeout_guard: Optional[float] = None,
        on_poll: Optional[Callable[[Optional[Dict[str, Any]], float], None]] = None,
    ) -> Dict[str, Any]:
        """Wait until the specified part arrives at target."""
        now_fn = time_now_fn or time.monotonic
        wait_fn = sleep_fn or time.sleep

        if timeout <= 0.0:
            result = self.check_arrive(
                part=part,
                position_threshold=position_threshold,
                arm_pose_threshold=arm_pose_threshold,
                arm_orient_threshold=arm_orient_threshold,
            )
            return {"arrived": bool(result and result.get("arrived", False)), "elapsed": 0.0, "result": result}

        start = now_fn()
        wall_start = time.monotonic()
        last_result: Optional[Dict[str, Any]] = None
        while (now_fn() - start) <= timeout:
            result = self.check_arrive(
                part=part,
                position_threshold=position_threshold,
                arm_pose_threshold=arm_pose_threshold,
                arm_orient_threshold=arm_orient_threshold,
            )
            if isinstance(result, dict):
                last_result = result
                if on_poll is not None:
                    try:
                        on_poll(result, now_fn() - start)
                    except Exception:
                        pass
                if result.get("arrived", False):
                    return {
                        "arrived": True,
                        "elapsed": now_fn() - start,
                        "result": result,
                    }
            elif on_poll is not None:
                try:
                    on_poll(None, now_fn() - start)
                except Exception:
                    pass
            if wall_timeout_guard is not None and (time.monotonic() - wall_start) > wall_timeout_guard:
                break
            wait_fn(max(0.0, poll_period))

        return {
            "arrived": False,
            "elapsed": now_fn() - start,
            "result": last_result,
        }

    def _extract_arm_positions_from_joint_state(
        self,
        joint_state: Dict[str, Any],
        *,
        categorized: bool,
    ) -> Tuple[Optional[List[float]], Optional[List[float]]]:
        """Extract left/right arm joint arrays from a joint-state snapshot."""
        if categorized:
            left_positions = joint_state.get("left_arm", {}).get("positions")
            right_positions = joint_state.get("right_arm", {}).get("positions")
            if left_positions is None:
                left_positions = joint_state.get("arm", {}).get("positions")
            left = list(left_positions) if left_positions else None
            right = list(right_positions) if right_positions else None
            return left, right

        names = joint_state.get("names") or []
        positions = joint_state.get("positions") or []
        if not names or not positions or len(names) != len(positions):
            return None, None
        left: List[float] = []
        right: List[float] = []
        for name, pos in zip(names, positions):
            n = str(name).lower()
            if "gripper" in n or "hand" in n or "head" in n or "body" in n:
                continue
            if "joint" not in n:
                continue
            if n.startswith("left_"):
                left.append(float(pos))
            elif n.startswith("right_"):
                right.append(float(pos))
        return (left or None), (right or None)

    def _get_current_arm_joint_positions(self) -> Tuple[Optional[List[float]], Optional[List[float]]]:
        """Get latest left/right arm joints from categorized or raw state."""
        try:
            categorized_state = self._get_joint_state_ref(categorized=True) or {}
            left, right = self._extract_arm_positions_from_joint_state(categorized_state, categorized=True)
            if left is not None or right is not None:
                return left, right
        except Exception:
            pass
        try:
            raw_state = self._get_joint_state_ref(categorized=False) or {}
            return self._extract_arm_positions_from_joint_state(raw_state, categorized=False)
        except Exception:
            return None, None

    def wait_until_joint_arrive(
        self,
        *,
        left_target_positions: Optional[List[float]] = None,
        right_target_positions: Optional[List[float]] = None,
        body_target_positions: Optional[List[float]] = None,
        head_target_positions: Optional[List[float]] = None,
        left_check_indices: Optional[Sequence[int]] = None,
        right_check_indices: Optional[Sequence[int]] = None,
        body_check_indices: Optional[Sequence[int]] = None,
        head_check_indices: Optional[Sequence[int]] = None,
        timeout: float = 3.0,
        poll_period: float = 0.05,
        joint_tolerance: float = 0.03,
        angular_wrap: bool = True,
        time_now_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
        on_poll: Optional[Callable[[Dict[str, Any], float], None]] = None,
    ) -> Dict[str, Any]:
        """Wait until joints reach target positions (MoveJ-friendly)."""
        now_fn = time_now_fn or time.monotonic
        wait_fn = sleep_fn or time.sleep

        if (
            left_target_positions is None
            and right_target_positions is None
            and body_target_positions is None
            and head_target_positions is None
        ):
            return {
                "arrived": False,
                "elapsed": 0.0,
                "left_error_max_abs": None,
                "right_error_max_abs": None,
                "body_error_max_abs": None,
                "head_error_max_abs": None,
                "reason": "no_target",
            }

        def _joint_error(cur: float, tgt: float) -> float:
            diff = abs(float(cur) - float(tgt))
            if angular_wrap:
                return min(diff, abs(2.0 * math.pi - diff))
            return diff

        def _max_abs_error(
            current: Optional[List[float]],
            target: Optional[List[float]],
            check_indices: Optional[Sequence[int]] = None,
        ) -> tuple[Optional[float], dict[int, float]]:
            if target is None:
                return 0.0, {}
            if current is None or len(current) != len(target) or len(target) == 0:
                return None, {}
            indices = list(check_indices) if check_indices is not None else list(range(len(target)))
            per_joint: dict[int, float] = {}
            for i in indices:
                if i < 0 or i >= len(target):
                    continue
                per_joint[i] = _joint_error(current[i], target[i])
            if not per_joint:
                return None, {}
            return max(per_joint.values()), per_joint

        def _positions_from_state(state: Optional[dict], category: str) -> Optional[List[float]]:
            if not state:
                return None
            positions = state.get(category, {}).get("positions")
            return list(positions) if positions else None

        start = now_fn()
        last_result: Dict[str, Any] = {
            "arrived": False,
            "elapsed": 0.0,
            "left_error_max_abs": None,
            "right_error_max_abs": None,
            "body_error_max_abs": None,
            "head_error_max_abs": None,
            "left_current_len": 0,
            "right_current_len": 0,
            "body_current_len": 0,
            "head_current_len": 0,
            "left_target_len": len(left_target_positions) if left_target_positions is not None else 0,
            "right_target_len": len(right_target_positions) if right_target_positions is not None else 0,
            "body_target_len": len(body_target_positions) if body_target_positions is not None else 0,
            "head_target_len": len(head_target_positions) if head_target_positions is not None else 0,
            "reason": "timeout",
        }
        need_categorized = (
            body_target_positions is not None or head_target_positions is not None
        )

        while (now_fn() - start) <= timeout:
            left_current, right_current = self._get_current_arm_joint_positions()
            categorized = None
            if need_categorized:
                try:
                    categorized = self._get_joint_state_ref(categorized=True) or {}
                except Exception:
                    categorized = None
            body_current = (
                _positions_from_state(categorized, "body")
                if body_target_positions is not None
                else None
            )
            head_current = (
                _positions_from_state(categorized, "head")
                if head_target_positions is not None
                else None
            )

            left_err, left_per = _max_abs_error(
                left_current, left_target_positions, left_check_indices
            )
            right_err, right_per = _max_abs_error(
                right_current, right_target_positions, right_check_indices
            )
            body_err, body_per = _max_abs_error(
                body_current, body_target_positions, body_check_indices
            )
            head_err, head_per = _max_abs_error(
                head_current, head_target_positions, head_check_indices
            )

            left_ok = (
                (left_err is not None and left_err <= joint_tolerance)
                if left_target_positions is not None
                else True
            )
            right_ok = (
                (right_err is not None and right_err <= joint_tolerance)
                if right_target_positions is not None
                else True
            )
            body_ok = (
                (body_err is not None and body_err <= joint_tolerance)
                if body_target_positions is not None
                else True
            )
            head_ok = (
                (head_err is not None and head_err <= joint_tolerance)
                if head_target_positions is not None
                else True
            )

            elapsed = now_fn() - start
            all_ok = bool(left_ok and right_ok and body_ok and head_ok)
            last_result = {
                "arrived": all_ok,
                "elapsed": elapsed,
                "left_error_max_abs": left_err,
                "right_error_max_abs": right_err,
                "body_error_max_abs": body_err,
                "head_error_max_abs": head_err,
                "left_joint_errors": left_per,
                "right_joint_errors": right_per,
                "body_joint_errors": body_per,
                "head_joint_errors": head_per,
                "left_current_len": len(left_current) if left_current is not None else 0,
                "right_current_len": len(right_current) if right_current is not None else 0,
                "body_current_len": len(body_current) if body_current is not None else 0,
                "head_current_len": len(head_current) if head_current is not None else 0,
                "left_target_len": len(left_target_positions) if left_target_positions is not None else 0,
                "right_target_len": len(right_target_positions) if right_target_positions is not None else 0,
                "body_target_len": len(body_target_positions) if body_target_positions is not None else 0,
                "head_target_len": len(head_target_positions) if head_target_positions is not None else 0,
                "reason": "ok" if all_ok else "waiting",
            }
            if on_poll is not None:
                try:
                    on_poll(last_result, elapsed)
                except Exception:
                    pass
            if all_ok:
                return last_result
            wait_fn(max(0.0, poll_period))

        last_result["reason"] = "timeout"
        last_result["elapsed"] = now_fn() - start
        return last_result


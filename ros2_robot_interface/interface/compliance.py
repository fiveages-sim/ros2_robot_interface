"""COMPLIANCE 模式、六维力读取与校准、力控设置和轨迹执行。"""

from __future__ import annotations

import logging
import math
import threading
import time
from concurrent.futures import Future
from typing import Callable, Sequence

from geometry_msgs.msg import Point, Pose, PoseStamped
from rclpy.action import ActionClient
from std_srvs.srv import Trigger

from ..constants import FSM_COMPLIANCE
from ..utils.exceptions import ROS2InterfaceError, ROS2NotConnectedError

try:
    from arms_ros2_control_msgs.action import ExecuteCompliancePath
except ImportError:  # Older deployments still support the other motion actions.
    ExecuteCompliancePath = None

logger = logging.getLogger(__name__)


def _number(value, name, *, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} must be numeric")
    if not math.isfinite(value) or value < 0 or (positive and not value):
        raise ValueError(f"Invalid {name}: {value}")
    return float(value)


def _build_goal(arm, points, frame_id, kinds, via, speed, accel, lat_accel,
                blend_radius, duration, closed, loops):
    if len(points) < 2:
        raise ValueError("At least two path points are required")
    if not isinstance(frame_id, str) or not isinstance(closed, bool):
        raise TypeError("Expected frame_id: str and closed: bool")
    if type(loops) is not int:
        raise TypeError("loops must be int")
    if not 0 <= loops <= 0xFFFFFFFF:
        raise ValueError("loops must be uint32")
    kinds = list(kinds) if kinds is not None else []
    via = list(via) if via is not None else []
    if any(type(k) is not int for k in kinds):
        raise TypeError("kinds elements must be int")
    if kinds and (len(kinds) != len(points) or kinds[0] != 0 or
                  any(k not in (0, 1) for k in kinds)):
        raise ValueError("kinds must have one 0/1 per point, starting with 0")
    if len(via) != kinds.count(1):
        raise ValueError("Each arc needs exactly one via point")

    goal = ExecuteCompliancePath.Goal()
    goal.arm = arm
    path = goal.path
    path.speed = _number(speed, "speed")
    path.accel = _number(accel, "accel")
    path.lat_accel = _number(lat_accel, "lat_accel")
    path.blend_radius = _number(blend_radius, "blend_radius")
    path.duration = _number(duration, "duration")
    if path.blend_radius and not closed and loops > 1:
        raise ValueError("Open blended paths cannot repeat")
    path.closed, path.loops = closed, loops
    path.kinds = kinds
    coords = []
    for pose in points:
        if isinstance(pose, PoseStamped):
            frame = pose.header.frame_id
            if frame and frame_id and frame != frame_id:
                raise ValueError("All points must use the same frame_id")
            frame_id = frame_id or frame
            pose = pose.pose
        if not isinstance(pose, Pose):
            raise TypeError("points must contain Pose or PoseStamped")
        p, q = pose.position, pose.orientation
        if not abs(math.hypot(q.x, q.y, q.z, q.w) - 1) <= 1e-3:
            raise ValueError("Expected a unit quaternion")
        coords.extend((p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    if not all(isinstance(v, Point) for v in via):
        raise TypeError("via must contain Point")
    mids = [x for v in via for x in (v.x, v.y, v.z)]
    if not all(map(math.isfinite, coords)) or not all(map(math.isfinite, mids)):
        raise ValueError("Path coordinates must be finite")
    path.header.frame_id = frame_id
    path.points, path.via = coords, mids
    return goal


def _cancel_late(reply):
    try:
        handle = reply.result()
        if handle and handle.accepted:
            handle.cancel_goal_async()
    except Exception:
        logger.exception("Cannot confirm cancellation of late COMPLIANCE goal")


class ComplianceMixin:
    """力位混合控制及末端六维力接口。"""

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

    def _create_compliance_path_client(self):
        if ExecuteCompliancePath is None:
            return
        prefix = (self.config.topic_prefix or "").strip("/")
        name = self.config.compliance_path_action_name or (
            f"/{prefix}/compliance_send_path" if prefix else "compliance_send_path"
        )
        self.compliance_path_action_client = ActionClient(
            self.robot_node, ExecuteCompliancePath, name
        )
        logger.info("Created COMPLIANCE path action client: %s", name)

    def _path_client(self, arm):
        if not self.is_connected:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        if not isinstance(arm, str):
            raise TypeError("arm must be str")
        if arm not in ("left", "right"):
            raise ValueError("arm must be left or right")
        if ExecuteCompliancePath is None:
            raise ROS2NotConnectedError("Requires arms_ros2_control_msgs/action/ExecuteCompliancePath")
        if self.compliance_path_action_client is None:
            raise ROS2NotConnectedError("COMPLIANCE path action client not initialized (ExecuteCompliancePath)")
        return self.compliance_path_action_client

    def execute_compliance_path_action(
        self, arm: str, points: Sequence[Pose | PoseStamped], *,
        frame_id: str = "", kinds: Sequence[int] | None = None,
        via: Sequence[Point] | None = None, speed: float = 0.0,
        accel: float = 0.0, lat_accel: float = 0.0, blend_radius: float = 0.0,
        duration: float = 0.0, closed: bool = False, loops: int = 1,
        wait: bool = True,
        feedback_callback: Callable[[ExecuteCompliancePath.Feedback], None] | None = None,
        timeout: float | None = None, wait_for_server_timeout: float = 5.0,
    ) -> ExecuteCompliancePath.Result | Future[ExecuteCompliancePath.Result]:
        """提交单臂轨迹，需先进入 COMPLIANCE。wait=False 在受理后返回结果 Future。

        kinds 与路点逐项对应，首项为 0。每个 1 消耗一个 via。
        duration 不含入段，timeout 包含入段。异步请使用 Future.result(timeout)。
        """
        client = self._path_client(arm)
        if not isinstance(wait, bool) or (feedback_callback is not None and not callable(feedback_callback)):
            raise TypeError("Expected bool wait and callable feedback_callback")
        budget = _number(wait_for_server_timeout, "wait_for_server_timeout", positive=True)
        if timeout is not None:
            if not wait:
                raise ValueError("Use future.result(timeout=...) for async execution")
            timeout = _number(timeout, "timeout", positive=True)
        goal = _build_goal(arm, points, frame_id, kinds, via, speed, accel, lat_accel,
                           blend_radius, duration, closed, loops)

        def feedback(msg):
            try:
                feedback_callback(msg.feedback)
            except Exception:
                logger.exception("COMPLIANCE feedback callback failed")

        with self._path_submit[arm]:
            if not client.wait_for_server(timeout_sec=budget):
                raise ROS2NotConnectedError("COMPLIANCE path server unavailable; check FSM and namespace")
            with self._path_lock:
                if client is not self._path_client(arm):
                    raise ROS2NotConnectedError("Connection changed")
                reply = client.send_goal_async(goal, feedback_callback=feedback if feedback_callback else None)
            if not self._wait_for_future_done(reply, budget):
                reply.add_done_callback(_cancel_late)
                raise TimeoutError("Goal acceptance unknown; late acceptance will trigger cancellation")
            try:
                handle = reply.result()
            except Exception as exc:
                raise ROS2InterfaceError("COMPLIANCE goal response unavailable") from exc
            if not handle or not handle.accepted:
                raise ROS2InterfaceError("COMPLIANCE path goal rejected")
            result = Future()
            result.set_running_or_notify_cancel()
            with self._path_lock:
                disconnected = not self.is_connected or client is not self.compliance_path_action_client
                if not disconnected:
                    self._path_active[arm] = handle
                    self._path_pending[result] = handle
            if disconnected:
                _cancel_late(reply)
                raise ROS2NotConnectedError("Disconnected while submitting path")
            try:
                handle.get_result_async().add_done_callback(
                    lambda response: self._finish_path(arm, result, response)
                )
            except Exception as exc:
                _cancel_late(reply)
                self._finish_path(arm, result, None)
                raise ROS2InterfaceError("Cannot request path result") from exc
        if not wait:
            return result
        try:
            return result.result(timeout)
        except TimeoutError:
            try:
                accepted = self._cancel_path_handle(handle, 2.0)
            except TimeoutError:
                raise TimeoutError("Path timed out; cancellation timed out, stop unconfirmed") from None
            except Exception as exc:
                raise TimeoutError(f"Path timed out; cancellation failed ({exc}), stop unconfirmed") from None
            raise TimeoutError(f"Path timed out; cancellation accepted={accepted}, stop unconfirmed") from None

    def _finish_path(self, arm, result, response):
        with self._path_lock:
            handle = self._path_pending.pop(result, None)
            if handle is None:
                return
            if self._path_active.get(arm) is handle:
                del self._path_active[arm]
        try:
            wrapped = response.result()
            if wrapped.result is None:
                raise ValueError("Missing result")
            logger.debug("COMPLIANCE %s status=%s", arm, wrapped.status)
        except Exception as exc:
            result.set_exception(ROS2InterfaceError(f"Path result unavailable: {exc}"))
        else:
            result.set_result(wrapped.result)

    def _cancel_path_handle(self, handle, timeout):
        reply = handle.cancel_goal_async()
        if not self._wait_for_future_done(reply, timeout):
            raise TimeoutError("Cancellation response timed out; stop unconfirmed")
        try:
            res = reply.result()
        except Exception as exc:
            raise ROS2InterfaceError(f"Cancellation response unavailable: {exc}") from exc
        if res is None:
            raise ROS2InterfaceError("Cancellation response unavailable")
        return any(item.goal_id == handle.goal_id for item in res.goals_canceling)

    def cancel_compliance_path_action(self, arm: str, *, timeout: float = 2.0) -> bool:
        """取消本实例该臂最新活动目标。True 仅表示已受理取消请求。"""
        self._path_client(arm)
        timeout = _number(timeout, "timeout", positive=True)
        with self._path_lock:
            handle = self._path_active.get(arm)
        return handle is not None and self._cancel_path_handle(handle, timeout)

    def _close_compliance_paths(self):
        with self._path_lock:
            pending = self._path_pending
            self._path_pending = {}
            self._path_active.clear()
        replies = []
        for handle in pending.values():
            try:
                replies.append(handle.cancel_goal_async())
            except Exception:
                logger.exception("Failed to request cancellation on disconnect")
        executor_thread = getattr(self, "executor_thread", None)
        if executor_thread is None or executor_thread.is_alive():
            deadline = time.monotonic() + 2.0
            for reply in replies:
                if not self._wait_for_future_done(reply, max(0.0, deadline - time.monotonic())):
                    logger.warning("COMPLIANCE cancellation unconfirmed on disconnect")
        for result in pending:
            result.set_exception(ROS2InterfaceError("Disconnected; path stop unconfirmed"))

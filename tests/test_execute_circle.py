"""Unit tests for OCS2/WBC ExecuteCircle service support in ROS2RobotInterface."""

from __future__ import annotations

import math
from types import SimpleNamespace
from typing import Any

import pytest

geometry_msgs = pytest.importorskip(
    "geometry_msgs.msg", reason="needs a sourced ROS 2 workspace"
)
pytest.importorskip("arms_ros2_control_msgs.srv", reason="needs a sourced ROS 2 workspace")

Pose = geometry_msgs.Pose
PoseStamped = geometry_msgs.PoseStamped
TransformStamped = geometry_msgs.TransformStamped

from ros2_robot_interface import (  # noqa: E402
    CircleExecutionResult,
    FSM_OCS2,
    ROS2NotConnectedError,
    ROS2RobotInterface,
    ROS2RobotInterfaceConfig,
)
from ros2_robot_interface.utils.quat_pose import euler_rpy_to_quat_xyzw  # noqa: E402


def _pose(
    x: float = 0.0,
    y: float = 0.0,
    z: float = 0.0,
    roll: float = 0.0,
    pitch: float = 0.0,
    yaw: float = 0.0,
) -> Pose:
    p = Pose()
    p.position.x = x
    p.position.y = y
    p.position.z = z
    qx, qy, qz, qw = euler_rpy_to_quat_xyzw(roll, pitch, yaw)
    p.orientation.x = qx
    p.orientation.y = qy
    p.orientation.z = qz
    p.orientation.w = qw
    return p


def _pose_stamped(frame_id: str, pose: Pose) -> PoseStamped:
    ps = PoseStamped()
    ps.header.frame_id = frame_id
    ps.pose = pose
    return ps


def _tf(
    tx: float = 0.0,
    ty: float = 0.0,
    tz: float = 0.0,
    roll: float = 0.0,
    pitch: float = 0.0,
    yaw: float = 0.0,
) -> TransformStamped:
    tf = TransformStamped()
    tf.transform.translation.x = tx
    tf.transform.translation.y = ty
    tf.transform.translation.z = tz
    qx, qy, qz, qw = euler_rpy_to_quat_xyzw(roll, pitch, yaw)
    tf.transform.rotation.x = qx
    tf.transform.rotation.y = qy
    tf.transform.rotation.z = qz
    tf.transform.rotation.w = qw
    return tf


class _FakeFuture:
    def __init__(self, response: Any = None, *, done: bool = True) -> None:
        self._done = done
        self._response = response

    def done(self) -> bool:
        return self._done

    def add_done_callback(self, cb: Any) -> None:
        if self._done:
            cb(self)

    def result(self) -> Any:
        return self._response


class _FakeCircleClient:
    def __init__(
        self,
        *,
        ready: bool = True,
        wait_ok: bool = True,
        response: Any = None,
        future_done: bool = True,
    ) -> None:
        self._ready = ready
        self._wait_ok = wait_ok
        self._future_done = future_done
        self._response = response or SimpleNamespace(
            success=True, estimated_duration=2.5, message="ok"
        )
        self.requests: list[Any] = []
        self.wait_calls: list[float] = []

    def service_is_ready(self) -> bool:
        return self._ready

    def wait_for_service(self, timeout_sec: float = 1.0) -> bool:
        self.wait_calls.append(float(timeout_sec))
        return self._wait_ok

    def call_async(self, request: Any) -> _FakeFuture:
        self.requests.append(request)
        return _FakeFuture(self._response, done=self._future_done)


class _FakeArmHandler:
    def __init__(
        self,
        pose: Pose | None = None,
        target: Pose | None = None,
        frame_id: str | None = "world",
    ) -> None:
        self.latest_pose = pose
        self.latest_target_pose = target
        self.frame_id = frame_id

    def get_pose(self) -> Pose | None:
        return self.latest_pose

    def get_target_pose(self) -> Pose | None:
        return self.latest_target_pose

    def get_frame_id(self) -> str | None:
        return self.frame_id


def _make_iface(
    *,
    left_client: _FakeCircleClient | None = None,
    right_client: _FakeCircleClient | None = None,
    left_handler: _FakeArmHandler | None = None,
    right_handler: _FakeArmHandler | None = None,
) -> ROS2RobotInterface:
    iface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    iface._connected = True
    iface.robot_node = SimpleNamespace()
    iface._auto_switch_fsm_before_control = True
    iface._current_fsm_state = FSM_OCS2
    iface.left_circle_client = left_client if left_client is not None else _FakeCircleClient()
    iface.right_circle_client = right_client if right_client is not None else _FakeCircleClient()
    iface.left_arm_handler = (
        left_handler
        if left_handler is not None
        else _FakeArmHandler(pose=_pose(0.5, 0.0, 1.0), target=_pose(0.5, 0.0, 1.0))
    )
    iface.right_arm_handler = (
        right_handler
        if right_handler is not None
        else _FakeArmHandler(pose=_pose(0.5, -0.3, 1.0), target=_pose(0.5, -0.3, 1.0))
    )
    return iface


def test_wait_for_circle_service_probes_clients():
    left_cli = _FakeCircleClient(ready=False, wait_ok=True)
    iface = _make_iface(left_client=left_cli)
    iface.right_circle_client = None

    assert iface.wait_for_circle_service("left", timeout=0.0) is False
    assert iface.wait_for_circle_service("left", timeout=1.5) is True
    assert left_cli.wait_calls == [1.5]
    assert iface.wait_for_circle_service("right", timeout=1.0) is False
    with pytest.raises(ValueError, match="arm must be"):
        iface.wait_for_circle_service("middle")


def test_parametric_circle_signed_angle_center_projection_and_result_unpacking():
    client = _FakeCircleClient(
        response=SimpleNamespace(success=True, estimated_duration=2.4, message="started")
    )
    # Start pose at z=1.10; hinge center provided at z=1.35 (off-plane) with unnormalized axis.
    handler = _FakeArmHandler(
        pose=_pose(0.68, -0.10, 1.10),
        target=_pose(0.68, -0.10, 1.10),
        frame_id="world",
    )
    iface = _make_iface(right_client=client, right_handler=handler)

    res = iface.execute_circle_parametric(
        "right",
        center=(0.91, -0.56, 1.35),
        axis=(0.0, 0.0, 2.0),
        rotate_angle=-math.radians(60.0),
        duration=2.4,
    )
    assert isinstance(res, CircleExecutionResult)
    assert res.success is True
    assert res.estimated_duration == pytest.approx(2.4)
    assert res.message == "started"
    # Tuple unpacking remains backward-compatible.
    ok, dur, msg = res
    assert (ok, dur, msg) == (True, 2.4, "started")

    assert len(client.requests) == 1
    c = client.requests[0].circle_params
    assert c.arm_name == "right"
    assert c.frame_id == "world"  # defaulted from handler, never empty
    assert c.use_three_point_method is False
    # Negative angle automatically flips axis and normalizes it.
    assert (c.axis.x, c.axis.y, c.axis.z) == pytest.approx((0.0, 0.0, -1.0))
    assert c.rotate_angle == pytest.approx(math.radians(60.0))
    # Center projected onto start plane z=1.10.
    assert (c.center.x, c.center.y, c.center.z) == pytest.approx((0.91, -0.56, 1.10))
    # Stale target cleared on success.
    assert handler.latest_target_pose is None


def test_cross_frame_pretransform_transforms_center_axis_and_slerp_endpoint(monkeypatch):
    client = _FakeCircleClient()
    # Controller frame is "world"; caller supplies circle in "cabinet" rotated +90deg around +Z,
    # translated by (1.0, 2.0, 0.5). In "world", center=(1, 2, 0.5) and axis=(0, 1, 0),
    # so start_pose=(1.5, 2.0, 0.5) has radius 0.5m orthogonal to axis.
    handler = _FakeArmHandler(
        pose=_pose(1.5, 2.0, 0.5),
        target=_pose(1.5, 2.0, 0.5),
        frame_id="world",
    )
    iface = _make_iface(left_client=client, left_handler=handler)
    monkeypatch.setattr(
        iface,
        "lookup_transform",
        lambda tgt, src, timeout=None: _tf(1.0, 2.0, 0.5, yaw=math.pi / 2.0)
        if (tgt, src) == ("world", "cabinet")
        else None,
    )

    # In "cabinet": center=(0,0,0), axis=(1,0,0), endpoint_ori=identity.
    # Under +90deg Z + (1,2,0.5) to "world":
    #   center -> (1, 2, 0.5), axis -> (0, 1, 0), endpoint_ori -> +90deg Z.
    res = iface.execute_left_circle(
        center=(0.0, 0.0, 0.0),
        axis=(1.0, 0.0, 0.0),
        rotate_angle=math.radians(45.0),
        endpoint_pose=_pose_stamped("cabinet", _pose(0.0, 0.0, 0.0)),
        use_slerp_for_orientation=True,
        project_center_to_start_plane=False,
        duration=2.0,
    )
    assert res.success is True
    c = client.requests[0].circle_params
    assert c.frame_id == "world"
    assert (c.center.x, c.center.y, c.center.z) == pytest.approx((1.0, 2.0, 0.5), abs=1e-6)
    assert (c.axis.x, c.axis.y, c.axis.z) == pytest.approx((0.0, 1.0, 0.0), abs=1e-6)
    expected_q = euler_rpy_to_quat_xyzw(0.0, 0.0, math.pi / 2.0)
    assert (
        c.endpoint.orientation.x,
        c.endpoint.orientation.y,
        c.endpoint.orientation.z,
        c.endpoint.orientation.w,
    ) == pytest.approx(expected_q, abs=1e-6)


def test_cross_frame_missing_tf_fails_fast(monkeypatch):
    client = _FakeCircleClient()
    iface = _make_iface(left_client=client)
    monkeypatch.setattr(iface, "lookup_transform", lambda tgt, src, timeout=None: None)

    with pytest.raises(ValueError, match="failed to lookup TF transform"):
        iface.execute_left_circle(
            center=(0.0, 0.0, 1.0),
            axis=(0.0, 0.0, 1.0),
            rotate_angle=0.5,
            frame_id="missing_frame",
        )
    assert client.requests == []


def test_validation_guards_catch_degenerate_and_invalid_inputs(monkeypatch):
    client = _FakeCircleClient()
    iface = _make_iface(left_client=client)

    # Disconnected
    iface._connected = False
    with pytest.raises(ROS2NotConnectedError):
        iface.execute_left_circle(center=(0.0, 0.0, 1.0), axis=(0.0, 0.0, 1.0), rotate_angle=0.5)
    iface._connected = True

    # Tiny angle rejected before calling C++ (avoids CircularCurver silent failure)
    with pytest.raises(ValueError, match="rotate_angle"):
        iface.execute_left_circle(center=(0.0, 0.0, 1.0), axis=(0.0, 0.0, 1.0), rotate_angle=1e-4)

    # Zero-radius (start pose (0.5, 0.0, 1.0) lies on axis through (0.5, 0.0, 0.0))
    with pytest.raises(ValueError, match="rotation axis"):
        iface.execute_left_circle(center=(0.5, 0.0, 0.0), axis=(0.0, 0.0, 1.0), rotate_angle=0.5)

    # Parametric SLERP without endpoint_pose
    with pytest.raises(ValueError, match="requires endpoint_pose"):
        iface.execute_left_circle(
            center=(0.0, 0.0, 1.0),
            axis=(0.0, 0.0, 1.0),
            rotate_angle=0.5,
            use_slerp_for_orientation=True,
        )

    # Speed mode missing limits
    with pytest.raises(ValueError, match="all six positive motion limits"):
        iface.execute_left_circle(
            center=(0.0, 0.0, 1.0),
            axis=(0.0, 0.0, 1.0),
            rotate_angle=0.5,
            time_mode=False,
            max_linear_velocity=0.2,
        )

    # Time mode duration too small
    with pytest.raises(ValueError, match="duration > 0.01"):
        iface.execute_left_circle(
            center=(0.0, 0.0, 1.0),
            axis=(0.0, 0.0, 1.0),
            rotate_angle=0.5,
            duration=0.005,
        )

    # Three-point collinear rejection (start=(0.5,0,1), mid=(0.6,0,1), end=(0.7,0,1))
    with pytest.raises(ValueError, match="collinear"):
        iface.execute_circle_three_point(
            "left",
            midpoint_pose=_pose(0.6, 0.0, 1.0),
            endpoint_pose=_pose(0.7, 0.0, 1.0),
        )

    # Conflicting PoseStamped frames
    with pytest.raises(ValueError, match="Conflicting PoseStamped"):
        iface.execute_circle_three_point(
            "left",
            midpoint_pose=_pose_stamped("frame_a", _pose(0.5, 0.2, 1.0)),
            endpoint_pose=_pose_stamped("frame_b", _pose(0.3, 0.2, 1.0)),
        )

    assert client.requests == []

    # Partial limits in time_mode=True emit a warning but still execute
    import ros2_robot_interface.interface.motion_actions as motion_actions_mod

    warnings: list[str] = []
    monkeypatch.setattr(
        motion_actions_mod.logger,
        "warning",
        lambda msg, *args: warnings.append(msg % args if args else str(msg)),
    )
    res = iface.execute_left_circle(
        center=(0.0, 0.0, 1.0),
        axis=(0.0, 0.0, 1.0),
        rotate_angle=0.5,
        max_linear_velocity=0.2,
    )
    assert res.success is True
    assert any("only 1/6 max_* limits provided" in w for w in warnings)


def test_three_point_and_target_restore_on_service_reject():
    prev_target = _pose(0.5, 0.0, 1.0)
    handler = _FakeArmHandler(pose=_pose(0.5, 0.0, 1.0), target=prev_target)
    client = _FakeCircleClient(
        response=SimpleNamespace(success=False, estimated_duration=0.0, message="arm disabled")
    )
    iface = _make_iface(left_client=client, left_handler=handler)

    res = iface.execute_circle_three_point(
        "left",
        midpoint_pose=_pose(0.4, 0.2, 1.0),
        endpoint_pose=_pose(0.2, 0.2, 1.0),
        duration=2.0,
    )
    assert res == CircleExecutionResult(False, 0.0, "arm disabled")
    # Rejected call restores previous target cache instead of leaving it None.
    assert handler.latest_target_pose is prev_target


def test_blocking_wait_respects_min_wait_ratio_and_handles_timeout(monkeypatch):
    client = _FakeCircleClient(
        response=SimpleNamespace(success=True, estimated_duration=2.0, message="ok")
    )
    iface = _make_iface(left_client=client)

    clock = {"t": 0.0}
    wait_calls: list[dict[str, Any]] = []

    def now_fn() -> float:
        return clock["t"]

    def sleep_fn(dt: float) -> None:
        clock["t"] += dt

    def fake_wait_until_arrive(**kwargs: Any) -> dict[str, Any]:
        wait_calls.append({"t_enter": clock["t"], **kwargs})
        clock["t"] += 0.25
        return {"arrived": True, "elapsed": 0.25, "result": {"arrived": True}}

    monkeypatch.setattr(iface, "wait_until_arrive", fake_wait_until_arrive)

    res = iface.execute_left_circle(
        center=(0.0, 0.0, 1.0),
        axis=(0.0, 0.0, 1.0),
        rotate_angle=2.0 * math.pi,
        duration=2.0,
        wait=True,
        min_wait_ratio=0.8,
        time_now_fn=now_fn,
        sleep_fn=sleep_fn,
    )
    assert res.success is True
    assert len(wait_calls) == 1
    # Did not poll arrival until at least 0.8 * 2.0 = 1.6s elapsed (safe for 360deg circles).
    assert wait_calls[0]["t_enter"] == pytest.approx(1.6, abs=1e-6)
    assert wait_calls[0]["part"] == "left_arm"

    # Now test timeout path when wait_until_arrive returns arrived=False.
    monkeypatch.setattr(
        iface,
        "wait_until_arrive",
        lambda **kwargs: {
            "arrived": False,
            "elapsed": 1.0,
            "result": {"position_distance": 0.08, "orientation_angle_deg": 4.2},
        },
    )
    res_to = iface.execute_left_circle(
        center=(0.0, 0.0, 1.0),
        axis=(0.0, 0.0, 1.0),
        rotate_angle=0.5,
        duration=2.0,
        wait=True,
        wait_timeout=2.2,
        min_wait_ratio=0.5,
        time_now_fn=now_fn,
        sleep_fn=sleep_fn,
    )
    assert res_to.success is False
    assert "timed out waiting for left arm arrival" in res_to.message
    assert "pos_err=0.0800m" in res_to.message


def test_service_timeout_restores_target_cache_and_raises():
    prev_target = _pose(0.5, 0.0, 1.0)
    handler = _FakeArmHandler(pose=_pose(0.5, 0.0, 1.0), target=prev_target)
    client = _FakeCircleClient(future_done=False)
    iface = _make_iface(left_client=client, left_handler=handler)

    with pytest.raises(ROS2NotConnectedError, match="timed out"):
        iface.execute_left_circle(
            center=(0.0, 0.0, 1.0),
            axis=(0.0, 0.0, 1.0),
            rotate_angle=0.5,
            service_timeout=0.05,
        )
    assert handler.latest_target_pose is prev_target


def test_service_unavailable_raises_without_switching_fsm(monkeypatch):
    client = _FakeCircleClient(ready=False, wait_ok=False)
    iface = _make_iface(left_client=client)
    switched: list[str] = []
    monkeypatch.setattr(iface, "auto_switch_fsm_for_control", lambda ct: switched.append(ct))

    with pytest.raises(ROS2NotConnectedError, match="service not available"):
        iface.execute_left_circle(
            center=(0.0, 0.0, 1.0),
            axis=(0.0, 0.0, 1.0),
            rotate_angle=0.5,
            service_timeout=0.1,
        )
    assert switched == []
    assert client.requests == []

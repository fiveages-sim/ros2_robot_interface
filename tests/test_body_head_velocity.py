"""Unit tests for BodyHeadMixin body/head velocity & head relative publishing."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

geometry_msgs = pytest.importorskip(
    "geometry_msgs.msg", reason="needs a sourced ROS 2 workspace"
)
Twist = geometry_msgs.Twist
TwistStamped = geometry_msgs.TwistStamped

from ros2_robot_interface.interface.body_head import BodyHeadMixin  # noqa: E402
from ros2_robot_interface.utils.exceptions import ROS2NotConnectedError  # noqa: E402


class _FakeTime:
    def to_msg(self):
        return SimpleNamespace(sec=56, nanosec=78)


class _FakeClock:
    def now(self):
        return _FakeTime()


class _FakePublisher:
    def __init__(self):
        self.published: list[object] = []

    def publish(self, msg) -> None:
        self.published.append(msg)


class _DummyInterface(BodyHeadMixin):
    BODY_MODE_TO_STATE = {"BODY_TRACKING": 2}
    BODY_MODE_TO_COMMAND = {"BODY_TRACKING": "BODY_TRACKING"}

    def __init__(self, connected: bool = True):
        self.is_connected = connected
        self.robot_node = SimpleNamespace(get_clock=lambda: _FakeClock())
        self.body_target_twist_pub = _FakePublisher()
        self.body_target_twist_stamped_pub = _FakePublisher()
        self.head_target_relative_pub = _FakePublisher()
        self.head_target_twist_pub = _FakePublisher()
        self.head_target_twist_stamped_pub = _FakePublisher()
        self.body_current_target_pose = object()
        self.head_current_target_pose = object()
        self.wbc_state = None
        self.fsm_switches: list[str] = []
        self.mode_commands: list[str] = []

    def auto_switch_fsm_for_control(self, control_type: str) -> bool:
        self.fsm_switches.append(control_type)
        return True

    def _switch_body_mode_if_needed(self, desired_body_mode: str | None) -> None:
        if desired_body_mode is not None:
            self.mode_commands.append(desired_body_mode)


def test_send_body_velocity_unstamped_and_stamped():
    iface = _DummyInterface()

    iface.send_body_velocity((0.1, -0.2, 0.3), (0.01, 0.02, 0.03))
    assert iface.body_current_target_pose is None
    assert iface.fsm_switches == ["arm_pose"]
    assert iface.mode_commands == ["BODY_TRACKING"]
    assert len(iface.body_target_twist_pub.published) == 1
    assert len(iface.body_target_twist_stamped_pub.published) == 0
    msg = iface.body_target_twist_pub.published[0]
    assert isinstance(msg, Twist)
    assert (msg.linear.x, msg.linear.y, msg.linear.z) == pytest.approx((0.1, -0.2, 0.3))
    assert (msg.angular.x, msg.angular.y, msg.angular.z) == pytest.approx((0.01, 0.02, 0.03))

    iface.body_current_target_pose = object()
    iface.send_body_velocity((0.2, 0.0, 0.0), (0.0, 0.0, 0.1), frame_id="body_link")
    assert iface.body_current_target_pose is None
    assert len(iface.body_target_twist_stamped_pub.published) == 1
    stamped = iface.body_target_twist_stamped_pub.published[0]
    assert isinstance(stamped, TwistStamped)
    assert stamped.header.frame_id == "body_link"
    assert (stamped.header.stamp.sec, stamped.header.stamp.nanosec) == (56, 78)
    assert (stamped.twist.linear.x, stamped.twist.angular.z) == pytest.approx((0.2, 0.1))


def test_send_body_velocity_zero_stop_skips_fsm_and_mode_switch():
    iface = _DummyInterface()

    iface.send_body_velocity((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))

    assert iface.fsm_switches == []
    assert iface.mode_commands == []
    assert iface.body_current_target_pose is None
    assert len(iface.body_target_twist_pub.published) == 1


def test_send_head_velocity_unstamped_and_stamped():
    iface = _DummyInterface()

    iface.send_head_velocity((0.05, 0.0, -0.02), (0.0, 0.1, 0.2))
    assert iface.head_current_target_pose is None
    assert len(iface.head_target_twist_pub.published) == 1
    assert len(iface.head_target_twist_stamped_pub.published) == 0
    msg = iface.head_target_twist_pub.published[0]
    assert isinstance(msg, Twist)
    assert (msg.linear.x, msg.linear.z) == pytest.approx((0.05, -0.02))
    assert (msg.angular.y, msg.angular.z) == pytest.approx((0.1, 0.2))

    iface.head_current_target_pose = object()
    iface.send_head_velocity((0.0, 0.04, 0.0), (0.0, 0.0, 0.0), frame_id="head_link2")
    assert iface.head_current_target_pose is None
    assert len(iface.head_target_twist_stamped_pub.published) == 1
    stamped = iface.head_target_twist_stamped_pub.published[0]
    assert isinstance(stamped, TwistStamped)
    assert stamped.header.frame_id == "head_link2"
    assert (stamped.header.stamp.sec, stamped.header.stamp.nanosec) == (56, 78)
    assert stamped.twist.linear.y == pytest.approx(0.04)


def test_send_head_relative_publishes_twist_stamped():
    iface = _DummyInterface()

    iface.send_head_relative(0.01, -0.02, 0.03, 0.1, 0.2, 0.3, frame_id="head_link2")

    assert iface.head_current_target_pose is None
    assert len(iface.head_target_relative_pub.published) == 1
    msg = iface.head_target_relative_pub.published[0]
    assert isinstance(msg, TwistStamped)
    assert msg.header.frame_id == "head_link2"
    assert (msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z) == pytest.approx(
        (0.01, -0.02, 0.03)
    )
    assert (msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z) == pytest.approx(
        (0.1, 0.2, 0.3)
    )


def test_body_head_velocity_missing_publishers_and_disconnected():
    iface = _DummyInterface()
    iface.body_target_twist_pub = None
    iface.body_target_twist_stamped_pub = None
    iface.head_target_twist_pub = None
    iface.head_target_twist_stamped_pub = None
    iface.head_target_relative_pub = None

    # Should warn and return without raising when publisher is None.
    iface.send_body_velocity((0.1, 0.0, 0.0), (0.0, 0.0, 0.0))
    iface.send_body_velocity((0.1, 0.0, 0.0), (0.0, 0.0, 0.0), frame_id="body_link")
    iface.send_head_velocity((0.1, 0.0, 0.0), (0.0, 0.0, 0.0))
    iface.send_head_velocity((0.1, 0.0, 0.0), (0.0, 0.0, 0.0), frame_id="head_link2")
    iface.send_head_relative(0.01, 0.0, 0.0)

    disconnected = _DummyInterface(connected=False)
    with pytest.raises(ROS2NotConnectedError):
        disconnected.send_body_velocity((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    with pytest.raises(ROS2NotConnectedError):
        disconnected.send_head_velocity((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    with pytest.raises(ROS2NotConnectedError):
        disconnected.send_head_relative(0.01, 0.0, 0.0)

"""Unit tests for ArmHandler.send_velocity() unstamped and stamped publishing."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

geometry_msgs = pytest.importorskip(
    "geometry_msgs.msg", reason="needs a sourced ROS 2 workspace"
)
Twist = geometry_msgs.Twist
TwistStamped = geometry_msgs.TwistStamped

from ros2_robot_interface.config import ROS2RobotInterfaceConfig  # noqa: E402
from ros2_robot_interface.handler.arm_handler import ArmHandler, ArmType  # noqa: E402
from ros2_robot_interface.utils.exceptions import ROS2NotConnectedError  # noqa: E402


class _FakeTime:
    def to_msg(self):
        return SimpleNamespace(sec=12, nanosec=34)


class _FakeClock:
    def now(self):
        return _FakeTime()


class _FakePublisher:
    def __init__(self, msg_type, topic: str, qos: int):
        self.msg_type = msg_type
        self.topic = topic
        self.qos = qos
        self.published: list[object] = []
        self.destroyed = False

    def publish(self, msg) -> None:
        self.published.append(msg)

    def destroy(self) -> None:
        self.destroyed = True


class _FakeNode:
    def __init__(self):
        self.publishers: dict[str, _FakePublisher] = {}
        self.subscriptions: list[tuple[object, str]] = []
        self._clock = _FakeClock()

    def create_publisher(self, msg_type, topic: str, qos: int):
        pub = _FakePublisher(msg_type, topic, qos)
        self.publishers[topic] = pub
        return pub

    def create_subscription(self, msg_type, topic: str, callback, qos: int):
        self.subscriptions.append((msg_type, topic))
        return SimpleNamespace(destroy=lambda: None)

    def get_clock(self):
        return self._clock


def _make_handler(auto_switch: bool = False):
    node = _FakeNode()
    cfg = ROS2RobotInterfaceConfig(
        end_effector_pose_topic="/left_current_pose",
        end_effector_target_topic="/left_target",
        end_effector_current_target_topic="/left_current_target",
        auto_switch_fsm_before_control=auto_switch,
    )
    handler = ArmHandler(node, ArmType.LEFT, cfg)
    handler.initialize()
    return node, handler


def test_initialize_registers_twist_and_twist_stamped_publishers():
    node, _ = _make_handler()
    assert "/left_target/twist" in node.publishers
    assert node.publishers["/left_target/twist"].msg_type is Twist
    assert "/left_target/twist/stamped" in node.publishers
    assert node.publishers["/left_target/twist/stamped"].msg_type is TwistStamped


def test_send_velocity_default_publishes_unstamped_twist():
    node, handler = _make_handler()
    handler.latest_target_pose = object()

    handler.send_velocity((0.1, -0.2, 0.3), (0.01, 0.02, 0.03))

    assert handler.latest_target_pose is None
    twist_msgs = node.publishers["/left_target/twist"].published
    stamped_msgs = node.publishers["/left_target/twist/stamped"].published
    assert len(twist_msgs) == 1
    assert len(stamped_msgs) == 0

    msg = twist_msgs[0]
    assert isinstance(msg, Twist)
    assert (msg.linear.x, msg.linear.y, msg.linear.z) == pytest.approx((0.1, -0.2, 0.3))
    assert (msg.angular.x, msg.angular.y, msg.angular.z) == pytest.approx((0.01, 0.02, 0.03))


def test_send_velocity_with_frame_id_publishes_twist_stamped():
    node, handler = _make_handler()
    handler.latest_target_pose = object()

    handler.send_velocity((0.1, -0.2, 0.3), (0.01, 0.02, 0.03), frame_id="left_eef")

    assert handler.latest_target_pose is None
    twist_msgs = node.publishers["/left_target/twist"].published
    stamped_msgs = node.publishers["/left_target/twist/stamped"].published
    assert len(twist_msgs) == 0
    assert len(stamped_msgs) == 1

    msg = stamped_msgs[0]
    assert isinstance(msg, TwistStamped)
    assert msg.header.frame_id == "left_eef"
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (12, 34)
    assert (msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z) == pytest.approx(
        (0.1, -0.2, 0.3)
    )
    assert (msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z) == pytest.approx(
        (0.01, 0.02, 0.03)
    )


def test_send_velocity_raises_when_publishers_missing():
    node = _FakeNode()
    cfg = ROS2RobotInterfaceConfig(end_effector_target_topic=None)
    handler = ArmHandler(node, ArmType.LEFT, cfg)

    with pytest.raises(ROS2NotConnectedError):
        handler.send_velocity((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))

    with pytest.raises(ROS2NotConnectedError):
        handler.send_velocity((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), frame_id="left_eef")


def test_cleanup_destroys_both_twist_publishers():
    node, handler = _make_handler()
    twist_pub = node.publishers["/left_target/twist"]
    stamped_pub = node.publishers["/left_target/twist/stamped"]

    handler.cleanup()

    assert twist_pub.destroyed is True
    assert stamped_pub.destroyed is True
    assert handler.twist_pub is None
    assert handler.twist_stamped_pub is None

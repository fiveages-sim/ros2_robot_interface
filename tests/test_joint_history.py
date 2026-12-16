"""Unit tests for multi-publisher JointStateHistory and ROS2RobotInterface sampling."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

sensor_msgs = pytest.importorskip(
    "sensor_msgs.msg", reason="needs a sourced ROS 2 workspace"
)
JointState = sensor_msgs.JointState

from ros2_robot_interface import ROS2RobotInterface, ROS2RobotInterfaceConfig  # noqa: E402
from ros2_robot_interface.utils.joint_history import JointStateHistory  # noqa: E402


def test_joint_history_interpolates_and_clamps_without_extrapolation():
    history = JointStateHistory(window_sec=1.0)
    history.record(["j1", "j2"], [0.0, 1.0], stamp_ns=1_000_000_000)
    history.record(["j1", "j2"], [1.0, 3.0], stamp_ns=1_100_000_000)

    mid = history.sample(1_050_000_000)
    assert mid["j1"] == pytest.approx(0.5)
    assert mid["j2"] == pytest.approx(2.0)

    # Past newest stamp clamps to newest (never extrapolates).
    future = history.sample(1_500_000_000)
    assert future["j1"] == pytest.approx(1.0)
    assert future["j2"] == pytest.approx(3.0)

    # Before oldest cached stamp clamps to oldest.
    past = history.sample(900_000_000)
    assert past["j1"] == pytest.approx(0.0)


def test_joint_history_merges_multiple_publishers_and_resets_on_regression():
    history = JointStateHistory(window_sec=1.0, clock_regression_sec=0.5)
    history.record(["arm_j1"], [0.1], stamp_ns=2_000_000_000)
    history.record(["hand_j1"], [0.8], stamp_ns=2_020_000_000)
    history.record(["arm_j1"], [0.3], stamp_ns=2_040_000_000)

    # Disjoint publisher joints are preserved together in one sample.
    sampled = history.sample(2_020_000_000)
    assert sampled["arm_j1"] == pytest.approx(0.2)
    assert sampled["hand_j1"] == pytest.approx(0.8)
    assert history.latest_stamp_ns == 2_040_000_000

    # Simulator restart (clock goes backwards by > 0.5 s) clears old history.
    history.record(["arm_j1"], [0.5], stamp_ns=100_000_000)
    assert history.latest_stamp_ns == 100_000_000
    assert history.sample(100_000_000)["arm_j1"] == pytest.approx(0.5)


def test_interface_joint_state_callback_feeds_history_sampling():
    iface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    iface._connected = True
    iface.robot_node = SimpleNamespace()
    iface._watch_clock_regression = lambda msg: None

    for sec, nanosec, arm_q in ((10, 0, 0.0), (10, 100_000_000, 1.0)):
        msg = JointState()
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = nanosec
        msg.name = ["arm_j1"]
        msg.position = [arm_q]
        iface._joint_state_callback(msg)

    # Second publisher sends hand_j1 without wiping arm_j1.
    hand_msg = JointState()
    hand_msg.header.stamp.sec = 10
    hand_msg.header.stamp.nanosec = 50_000_000
    hand_msg.name = ["hand_j1"]
    hand_msg.position = [0.42]
    iface._joint_state_callback(hand_msg)

    assert iface.get_latest_joint_state_stamp_ns() == 10_100_000_000
    sampled = iface.sample_joint_positions(10_050_000_000, joint_names=["arm_j1", "hand_j1"])
    assert sampled is not None
    assert sampled["arm_j1"] == pytest.approx(0.5)
    assert sampled["hand_j1"] == pytest.approx(0.42)

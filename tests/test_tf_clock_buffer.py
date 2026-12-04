"""Exercise real tf2 storage and the existing interface reset path, without a node."""

from types import SimpleNamespace as NS

import pytest

pytest.importorskip("arms_ros2_control_msgs")

from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from ros2_robot_interface.ros_interface import (
    ROS2RobotInterface, _ClockWatchTfBuffer, note_stamp_regression,
)


def tf(parent, child, sec, x):
    t = TransformStamped()
    t.header.frame_id = parent
    t.child_frame_id = child
    t.header.stamp.sec = sec
    t.transform.translation.x = float(x)
    t.transform.rotation.w = 1.0
    return t


def test_real_buffer_still_forwards_dynamic_and_static_transforms_and_callbacks():
    calls = []
    b = _ClockWatchTfBuffer(on_transform=lambda: calls.append(1))
    b.set_transform(tf("world", "base", 100, 1), "base_publisher")
    b.set_transform(tf("base", "wrist", 95, 2), "joint_publisher")
    b.set_transform_static(tf("wrist", "tool", 0, .1), "static_publisher")
    assert not b.clock_regressed
    assert len(calls) == 2
    assert b.lookup_transform("base", "tool", Time()).transform.translation.x == pytest.approx(2.1)
    b.set_transform(tf("base", "wrist", 96, 3), "joint_publisher")
    assert b.lookup_transform("base", "tool", Time()).transform.translation.x == pytest.approx(3.1)
    b.set_transform(tf("base", "wrist", 1, 0), "joint_publisher")
    assert b.clock_regressed  # Actual same-edge reset is still detected.


def test_callback_failure_does_not_drop_transform():
    def broken_callback():
        raise RuntimeError("host callback failed")
    b = _ClockWatchTfBuffer(on_transform=broken_callback)
    b.set_transform(tf("world", "base", 1, 4), "publisher")
    assert b.lookup_transform("world", "base", Time()).transform.translation.x == 4


def test_joint_clock_and_tf_clock_still_trigger_existing_reset_hook():
    resets = []
    iface = NS(_last_header_stamp=100.0, tf_buffer=NS(clock_regressed=False),
               _reset_tf_buffer=lambda: resets.append(1))
    ROS2RobotInterface._watch_clock_regression(iface, tf("a", "b", 101, 0))
    assert resets == []
    ROS2RobotInterface._watch_clock_regression(iface, tf("a", "b", 1, 0))
    assert len(resets) == 1
    iface.tf_buffer.clock_regressed = True
    ROS2RobotInterface._watch_clock_regression(iface, tf("a", "b", 2, 0))
    assert len(resets) == 2
    # The old import location remains available to callers.
    assert note_stamp_regression(100, NS(sec=1, nanosec=0)) == (100, True)


def test_split_modules_share_corrected_buffer_for_connect_and_reset(monkeypatch):
    from ros2_robot_interface.interface import clock_watch, connection, transforms

    assert clock_watch._ClockWatchTfBuffer is _ClockWatchTfBuffer
    assert connection._ClockWatchTfBuffer is _ClockWatchTfBuffer
    assert transforms._ClockWatchTfBuffer is _ClockWatchTfBuffer
    assert clock_watch.note_stamp_regression is note_stamp_regression
    released = []
    monkeypatch.setattr(transforms.tf2_ros, "TransformListener", lambda buffer, node: NS(buffer=buffer))
    iface = NS(robot_node=object(), _release_tf_listener=lambda: released.append(1),
               _note_tf_message=lambda: None, _tf_reset_count=0)
    ROS2RobotInterface._reset_tf_buffer(iface)
    assert released == [1]
    assert iface._tf_reset_count == 1
    assert iface.tf_listener.buffer is iface.tf_buffer
    iface.tf_buffer.set_transform(tf("world", "base", 100, 1), "base_publisher")
    iface.tf_buffer.set_transform(tf("base", "wrist", 95, 2), "joint_publisher")
    assert not iface.tf_buffer.clock_regressed

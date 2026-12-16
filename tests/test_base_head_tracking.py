"""Unit tests for base-tracking and head-pose feedback support."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

geometry_msgs = pytest.importorskip(
    "geometry_msgs.msg", reason="needs a sourced ROS 2 workspace"
)
msgs = pytest.importorskip(
    "arms_ros2_control_msgs.msg", reason="needs a sourced ROS 2 workspace"
)
Pose = geometry_msgs.Pose
PoseStamped = geometry_msgs.PoseStamped
WbcCurrentState = msgs.WbcCurrentState

from ros2_robot_interface import ROS2RobotInterface, ROS2RobotInterfaceConfig  # noqa: E402
from ros2_robot_interface.interface.auto_detect import detect_configuration  # noqa: E402
from ros2_robot_interface.utils.quat_pose import (  # noqa: E402
    check_planar_pose_arrival,
    euler_rpy_to_quat_xyzw,
    quat_xyzw_to_yaw,
)


class _FakeTime:
    def to_msg(self):
        return SimpleNamespace(sec=12, nanosec=34)


class _FakeClock:
    def now(self):
        return _FakeTime()


class _FakePublisher:
    def __init__(self):
        self.published: list[object] = []

    def publish(self, msg) -> None:
        self.published.append(msg)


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


def test_base_track_mode_command_mapping():
    iface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    assert iface.MODE_COMMAND_TO_WBC_EXPECT["BASE_TRACK"] == (
        "base_state",
        WbcCurrentState.BASE_TRACKING,
    )
    iface.wbc_state = SimpleNamespace(base_state=WbcCurrentState.BASE_TRACKING)
    assert iface.mode_command_matches_wbc_state("BASE_TRACK") is True
    iface.wbc_state = SimpleNamespace(base_state=WbcCurrentState.BASE_LOCKED)
    assert iface.mode_command_matches_wbc_state("BASE_TRACK") is False


def test_auto_detect_picks_up_base_and_head_pose_topics():
    cfg = ROS2RobotInterfaceConfig()
    topics = [
        "/ocs2_wbc_controller/target_joint_position",
        "/head_current_pose",
        "/head_current_target",
        "/base_target",
        "/base_current_target",
    ]
    res = detect_configuration(cfg, topics, [])
    assert res.is_wbc is True
    assert cfg.head_current_pose_topic == "/head_current_pose"
    assert cfg.head_current_target_pose_topic == "/head_current_target"
    assert cfg.base_target_topic == "/base_target"
    assert cfg.base_current_target_pose_topic == "/base_current_target"


def test_send_base_targets_and_capability_guard():
    iface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    iface._connected = True
    iface._auto_switch_fsm_before_control = False
    iface.robot_node = SimpleNamespace(get_clock=lambda: _FakeClock())
    iface.base_target_pub = _FakePublisher()
    iface.base_target_stamped_pub = _FakePublisher()
    iface.mode_command_pub = _FakePublisher()
    iface.MODE_SWITCH_SETTLE_TIME_SEC = 0.0
    iface.wbc_state = SimpleNamespace(base_state=WbcCurrentState.BASE_LOCKED)
    iface.wbc_capability = SimpleNamespace(base_tracking_enabled=True)
    iface.base_current_target_pose = _pose(x=9.0)

    iface.send_base_pose_2d(1.2, -0.4, math.pi / 2.0, frame_id="world", stamped=True)
    assert iface.base_current_target_pose is None
    assert [m.data for m in iface.mode_command_pub.published] == ["BASE_TRACK"]
    assert len(iface.base_target_stamped_pub.published) == 1
    stamped = iface.base_target_stamped_pub.published[0]
    assert isinstance(stamped, PoseStamped)
    assert stamped.header.frame_id == "world"
    assert (stamped.pose.position.x, stamped.pose.position.y, stamped.pose.position.z) == pytest.approx(
        (1.2, -0.4, 0.0)
    )
    assert quat_xyzw_to_yaw(
        (
            stamped.pose.orientation.x,
            stamped.pose.orientation.y,
            stamped.pose.orientation.z,
            stamped.pose.orientation.w,
        )
    ) == pytest.approx(math.pi / 2.0, abs=1e-6)

    iface.wbc_state = SimpleNamespace(base_state=WbcCurrentState.BASE_TRACKING)
    iface.send_base_pose_2d(0.3, 0.5, 0.0, stamped=False)
    assert len(iface.mode_command_pub.published) == 1  # already in BASE_TRACKING
    assert len(iface.base_target_pub.published) == 1

    # Capability false blocks sending.
    iface.wbc_capability = SimpleNamespace(base_tracking_enabled=False)
    iface.send_base_target(_pose(x=2.0))
    assert len(iface.base_target_pub.published) == 1


def test_get_base_and_head_poses_and_check_arrive():
    iface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    iface._connected = True
    iface.robot_node = SimpleNamespace()
    iface.head_current_pose = _pose(x=0.1, y=0.0, z=1.5)
    iface.head_current_target_pose = _pose(x=0.11, y=0.0, z=1.5)
    assert iface.get_head_current_pose() is iface.head_current_pose
    assert iface.get_head_current_target_pose() is iface.head_current_target_pose

    head_res = iface.check_arrive(part="head_pose", arm_pose_threshold=0.05, arm_orient_threshold=5.0)
    assert head_res is not None and head_res["arrived"] is True

    # Mock TF for get_base_current_pose
    q_cur = euler_rpy_to_quat_xyzw(0.2, -0.1, -math.pi + 0.02)
    iface.lookup_transform = lambda target, source: SimpleNamespace(
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=1.0, y=2.0, z=0.45),
            rotation=SimpleNamespace(x=q_cur[0], y=q_cur[1], z=q_cur[2], w=q_cur[3]),
        )
    )
    iface.base_current_target_pose = _pose(x=1.01, y=2.01, z=0.0, yaw=math.pi - 0.01)
    iface.base_current_target_pose_frame_id = "world"

    cur_base = iface.get_base_current_pose()
    assert cur_base is not None
    assert cur_base.position.x == pytest.approx(1.0)
    assert iface.get_base_current_target_pose() is iface.base_current_target_pose

    base_res = iface.check_arrive(part="base_pose", arm_pose_threshold=0.05, arm_orient_threshold=5.0)
    assert base_res is not None
    assert base_res["arrived"] is True
    assert base_res["position_distance"] == pytest.approx(math.hypot(0.01, 0.01))
    assert base_res["orientation_angle_deg"] == pytest.approx(math.degrees(0.03), abs=1e-4)

    miss = check_planar_pose_arrival(
        "BASE_POSE",
        _pose(x=0.0, y=0.0, z=5.0, yaw=0.0),
        _pose(x=0.1, y=0.0, z=0.0, yaw=0.0),
        pose_threshold=0.05,
        orient_threshold=5.0,
    )
    assert miss["arrived"] is False
    assert miss["position_distance"] == pytest.approx(0.1)


def test_auto_detect_fills_both_right_topics_from_partial_graph():
    cfg_target_only = ROS2RobotInterfaceConfig()
    res_target_only = detect_configuration(cfg_target_only, ["/right_target"], [])
    assert res_target_only.is_dual_arm is True
    assert cfg_target_only.right_end_effector_pose_topic == "/right_current_pose"
    assert cfg_target_only.right_end_effector_target_topic == "/right_target"

    cfg_pose_only = ROS2RobotInterfaceConfig()
    res_pose_only = detect_configuration(cfg_pose_only, ["/right_current_pose"], [])
    assert res_pose_only.is_dual_arm is True
    assert cfg_pose_only.right_end_effector_pose_topic == "/right_current_pose"
    assert cfg_pose_only.right_end_effector_target_topic == "/right_target"

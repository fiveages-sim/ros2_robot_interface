"""Unit tests for CartesianTrajectory action goal construction and auto-detection."""

from __future__ import annotations

import pytest

pytest.importorskip(
    "arms_ros2_control_msgs.action", reason="needs a sourced ROS 2 workspace"
)

from geometry_msgs.msg import Pose, PoseStamped  # noqa: E402

from ros2_robot_interface import ROS2RobotInterface, ROS2RobotInterfaceConfig  # noqa: E402
from ros2_robot_interface.interface.auto_detect import detect_configuration  # noqa: E402


def _make_pose(x: float, y: float, z: float) -> Pose:
    p = Pose()
    p.position.x = x
    p.position.y = y
    p.position.z = z
    p.orientation.w = 1.0
    return p


def test_build_cartesian_goal_defaults_and_blend_ratio():
    iface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    left = [_make_pose(0.4, 0.2, 0.3), _make_pose(0.5, 0.2, 0.35)]
    right = [_make_pose(0.4, -0.2, 0.3)]

    goal = iface._build_cartesian_trajectory_goal(left, right, trajectory_duration=2.5)
    assert goal.time_mode is True
    assert goal.use_waypoint_blend_ratio is False
    assert goal.trajectory_duration == pytest.approx(2.5)
    assert len(goal.left_waypoints) == 2
    assert len(goal.right_waypoints) == 1
    assert goal.left_waypoints[0].pose.header.frame_id == "arm_base"

    # Explicit scalar blend ratio applies to all waypoints.
    goal_blend = iface._build_cartesian_trajectory_goal(
        left,
        [],
        time_mode=False,
        blend_ratio_percent=0.15,
        max_linear_velocity=0.25,
        ik_type="DLS",
    )
    assert goal_blend.time_mode is False
    assert goal_blend.use_waypoint_blend_ratio is True
    assert goal_blend.ik_type == "DLS"
    assert [wp.blend_ratio_percent for wp in goal_blend.left_waypoints] == pytest.approx([0.15, 0.15])
    assert goal_blend.left_waypoints[0].max_linear_velocity == pytest.approx(0.25)

    # Explicit per-waypoint list including 0.0 (stop) works.
    goal_list = iface._build_cartesian_trajectory_goal(
        left, [], blend_ratio_percent=[0.0, 0.2], left_time_from_start=[1.0, 2.5]
    )
    assert goal_list.use_waypoint_blend_ratio is True
    assert [wp.blend_ratio_percent for wp in goal_list.left_waypoints] == pytest.approx([0.0, 0.2])
    assert goal_list.left_waypoints[0].time_from_start.sec == 1
    assert goal_list.left_waypoints[1].time_from_start.sec == 2
    assert goal_list.left_waypoints[1].time_from_start.nanosec == 500_000_000


def test_build_cartesian_goal_validation_errors():
    iface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    p = [_make_pose(0.4, 0.2, 0.3)]

    with pytest.raises(ValueError, match="empty"):
        iface._build_cartesian_trajectory_goal([], [])
    with pytest.raises(ValueError, match="mutually exclusive"):
        iface._build_cartesian_trajectory_goal(p, [], trajectory_duration=2.0, left_time_from_start=[1.0])
    with pytest.raises(ValueError, match="Constraint mode"):
        iface._build_cartesian_trajectory_goal(p, [], time_mode=False, trajectory_duration=1.0)
    with pytest.raises(ValueError, match=r"\[0, 1\]"):
        iface._build_cartesian_trajectory_goal(p, [], blend_ratio_percent=1.5)


def test_build_cartesian_goal_preserves_pose_stamped_frame_when_frame_id_none():
    iface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    ps = PoseStamped()
    ps.header.frame_id = "world"
    ps.pose = _make_pose(0.1, 0.2, 0.3)

    goal = iface._build_cartesian_trajectory_goal([ps], [], frame_id=None)
    assert goal.left_waypoints[0].pose.header.frame_id == "world"


@pytest.mark.parametrize(
    ("is_wbc", "topics", "actions", "expected"),
    [
        (
            True,
            ["/ocs2_wbc_controller/target_joint_position", "/left_current_pose", "/right_current_pose"],
            ["/ocs2_wbc_controller/joint_trajectory_with_para", "/ocs2_wbc_controller/cartesian_trajectory"],
            "/ocs2_wbc_controller/cartesian_trajectory",
        ),
        (
            False,
            ["/ocs2_arm_controller/target_joint_position", "/left_current_pose"],
            ["/ocs2_arm_controller/joint_trajectory_with_para", "/ocs2_arm_controller/cartesian_trajectory"],
            "/ocs2_arm_controller/cartesian_trajectory",
        ),
    ],
)
def test_auto_detect_cartesian_trajectory_action(is_wbc, topics, actions, expected):
    cfg = ROS2RobotInterfaceConfig()
    detect_configuration(cfg, topics, actions)
    assert cfg.cartesian_trajectory_action_name == expected


def test_legacy_target_path_and_execute_path_srv_removed():
    iface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    assert not hasattr(iface, "send_target_path")
    assert not hasattr(iface, "target_path_pub")
    assert not hasattr(iface, "execute_path_client")
    assert hasattr(iface, "cartesian_trajectory_action_client")
    assert hasattr(iface, "execute_cartesian_trajectory_action")

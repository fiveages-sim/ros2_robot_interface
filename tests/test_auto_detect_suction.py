"""Unit tests for suction_controller discovery in detect_configuration."""

from __future__ import annotations

import pytest

pytest.importorskip(
    "arms_ros2_control_msgs.msg", reason="needs a sourced ROS 2 workspace"
)

from ros2_robot_interface.config import ROS2RobotInterfaceConfig  # noqa: E402
from ros2_robot_interface.interface.auto_detect import detect_configuration  # noqa: E402


def test_detects_dual_suction_controllers():
    cfg = ROS2RobotInterfaceConfig()
    detect_configuration(
        cfg,
        [
            "/left_suction_controller/target_command",
            "/right_suction_controller/target_command",
        ],
    )
    assert cfg.left_gripper_controller_name == "left_suction_controller"
    assert cfg.right_gripper_controller_name == "right_suction_controller"


def test_detects_asymmetric_suction_and_gripper():
    cfg_lr = ROS2RobotInterfaceConfig()
    detect_configuration(
        cfg_lr,
        [
            "/left_suction_controller/target_command",
            "/right_gripper_controller/target_command",
        ],
    )
    assert cfg_lr.left_gripper_controller_name == "left_suction_controller"
    assert cfg_lr.right_gripper_controller_name == "right_gripper_controller"

    cfg_rl = ROS2RobotInterfaceConfig()
    detect_configuration(
        cfg_rl,
        [
            "/left_gripper_controller/target_command",
            "/right_suction_controller/target_command",
        ],
    )
    assert cfg_rl.left_gripper_controller_name == "left_gripper_controller"
    assert cfg_rl.right_gripper_controller_name == "right_suction_controller"


def test_detects_single_arm_suction_controller():
    cfg = ROS2RobotInterfaceConfig()
    detect_configuration(cfg, ["/suction_controller/target_command"])
    assert cfg.left_gripper_controller_name == "suction_controller"
    assert cfg.right_gripper_controller_name is None


def test_suction_priority_respects_gripper_and_dual_before_single():
    cfg_prio = ROS2RobotInterfaceConfig()
    detect_configuration(
        cfg_prio,
        [
            "/left_gripper_controller/target_command",
            "/left_suction_controller/target_command",
        ],
    )
    assert cfg_prio.left_gripper_controller_name == "left_gripper_controller"

    cfg_dual_over_single = ROS2RobotInterfaceConfig()
    detect_configuration(
        cfg_dual_over_single,
        [
            "/suction_controller/target_command",
            "/left_suction_controller/target_command",
        ],
    )
    assert cfg_dual_over_single.left_gripper_controller_name == "left_suction_controller"

"""Exhaustive controller joint lists override name heuristics."""

import time

from ros2_robot_interface.config import ROS2RobotInterfaceConfig
from ros2_robot_interface.ros_interface import ROS2RobotInterface


def _interface() -> ROS2RobotInterface:
    robot = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    robot._load_joint_category_config()
    return robot


def test_lists_classify_nonstandard_names_and_block_name_matches():
    robot = _interface()
    robot._absorb_joint_category_values(
        {
            "joints": ["torso_yaw", "torso_pitch", "left_shoulder", "camera_tilt"],
            "body_joints": ["torso_yaw", "torso_pitch"],
            "head_joints": ["camera_tilt"],
        },
        dedicated=None,
        record_command_order=True,
    )
    robot._rebuild_category_orders()

    categories = robot._categorize_joints(
        ["body_extra", "camera_tilt", "torso_pitch", "torso_yaw", "left_shoulder"],
        [0.0, 0.4, 0.2, 0.1, 0.3],
        [],
        [],
    )

    assert categories["body"]["names"] == ["torso_yaw", "torso_pitch"]
    assert categories["body"]["positions"] == [0.1, 0.2]
    assert categories["head"]["names"] == ["camera_tilt"]
    assert "body_extra" in categories["other"]["names"]
    assert "body_extra" not in categories["body"]["names"]


def test_duplicate_list_entry_keeps_the_later_category():
    robot = _interface()
    robot._absorb_joint_category_values(
        {
            "joints": ["shared_joint"],
            "head_joints": ["shared_joint"],
            "body_joints": ["shared_joint"],
        },
        dedicated=None,
        record_command_order=True,
    )
    robot._rebuild_category_orders()

    assert robot._joint_category_of["shared_joint"] == "body"
    assert robot._category_joint_order["body"] == ["shared_joint"]
    assert robot._category_joint_order["head"] == []


def test_dedicated_controller_joints_are_the_category_when_no_list_is_set():
    robot = _interface()
    robot._absorb_joint_category_values(
        {"joints": ["torso_yaw", "torso_pitch"]},
        dedicated="body",
        record_command_order=False,
    )
    robot._rebuild_category_orders()

    assert robot._category_joint_order["body"] == ["torso_yaw", "torso_pitch"]
    assert robot._controller_joint_order == []


def test_unified_command_follows_controller_joint_order():
    robot = _interface()
    robot.is_wbc = True
    robot._wbc_has_body_joint_topic = True
    robot._wbc_has_head_joint_topic = True
    robot._absorb_joint_category_values(
        {
            "joints": ["torso_yaw", "left_shoulder", "grip_hand", "right_shoulder", "camera_tilt"],
            "body_joints": ["torso_yaw"],
            "head_joints": ["camera_tilt"],
        },
        dedicated=None,
        record_command_order=True,
    )
    robot._rebuild_category_orders()
    robot._connected = True
    robot.robot_node = object()
    robot.last_joint_state_time = time.time()
    robot.latest_joint_state = {
        "names": ["torso_yaw", "left_shoulder", "grip_hand", "right_shoulder", "camera_tilt"],
        "positions": [0.0, 0.0, 9.0, 0.0, 0.0],
        "velocities": [],
        "efforts": [],
    }

    command = robot._assemble_wbc_command_from_lists(
        [0.2],
        [0.3],
        [1.5],
        [0.4],
        include_body=True,
        include_head=True,
    )

    assert command == [1.5, 0.2, 9.0, 0.3, 0.4]
    assert robot.body_target_positions == [1.5]
    assert robot.head_target_positions == [0.4]


def test_name_heuristic_remains_when_no_list_is_configured():
    robot = _interface()
    robot.config.right_end_effector_pose_topic = "/right_current_pose"
    categories = robot._categorize_joints(
        ["body_joint1", "neck_yaw_joint", "waist_yaw_joint", "left_shoulder"],
        [1.0, 2.0, 0.2, 3.0],
        [],
        [],
    )
    assert categories["body"]["names"] == ["body_joint1"]
    assert categories["head"]["names"] == []
    assert categories["other"]["names"] == ["neck_yaw_joint", "waist_yaw_joint"]
    assert categories["left_arm"]["names"] == ["left_shoulder"]


def test_empty_category_lists_are_filled_from_controller_joints():
    robot = _interface()
    robot.config.right_end_effector_pose_topic = "/right_current_pose"
    robot._absorb_joint_category_values(
        {
            "joints": [
                "waist_yaw_joint",
                "waist_pitch_joint",
                "left_shoulder_pitch_joint",
                "neck_yaw_joint",
                "neck_pitch_joint",
                "right_shoulder_pitch_joint",
            ],
        },
        dedicated=None,
        record_command_order=True,
    )
    robot._rebuild_category_orders()

    categories = robot._categorize_joints(
        [
            "neck_pitch_joint",
            "left_shoulder_pitch_joint",
            "waist_yaw_joint",
            "right_shoulder_pitch_joint",
            "neck_yaw_joint",
            "waist_pitch_joint",
        ],
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
        [],
        [],
    )
    assert categories["body"]["names"] == []
    assert categories["head"]["names"] == []
    assert categories["other"]["names"] == [
        "neck_pitch_joint",
        "waist_yaw_joint",
        "neck_yaw_joint",
        "waist_pitch_joint",
    ]
    assert "body" not in robot._exhaustive_categories
    assert "head" not in robot._exhaustive_categories


def test_waist_lifting_enabled_is_read_from_the_controller_and_cached():
    robot = _interface()
    calls = {"n": 0}

    def list_nodes(include_hidden_nodes=False):
        return [{"full_name": "/ocs2_wbc_controller"}]

    def list_node_parameters(full_node_name):
        calls["n"] += 1
        assert full_node_name == "/ocs2_wbc_controller"
        return [{"name": "waist_lifting_enabled", "value": False}]

    robot.list_nodes = list_nodes
    robot.list_node_parameters = list_node_parameters

    assert robot.get_waist_lifting_enabled() is False
    assert robot.get_waist_lifting_enabled() is False
    assert calls["n"] == 1


def test_waist_commands_are_refused_unless_lifting_is_enabled():
    robot = _interface()
    robot._connected = True
    robot.robot_node = object()
    published: list = []

    class _Publisher:
        def publish(self, msg):
            published.append(msg.data)

    for name in (
        "waist_lifting_pose_relative_pub",
        "waist_lifting_pose_absolute_pub",
        "waist_lifting_command_pub",
        "waist_turning_command_pub",
        "waist_phi_command_pub",
    ):
        setattr(robot, name, _Publisher())
    robot.auto_switch_fsm_for_control = lambda *_args, **_kwargs: None
    robot.list_nodes = lambda include_hidden_nodes=False: [
        {"full_name": "/ocs2_wbc_controller"}
    ]
    robot.list_node_parameters = lambda _name: [
        {"name": "waist_lifting_enabled", "value": False}
    ]

    robot.send_waist_lifting_pose_relative(0.0, 0.1, 0.0)
    robot.send_waist_lifting_pose_absolute(0.1, 0.2, 0.3)
    robot.send_waist_lifting_velocity_scale(0.5)
    robot.send_waist_turning_velocity_scale(0.5)
    robot.send_waist_phi_velocity_scale(0.5)
    assert robot.execute_waist_lifting_pose_action(0, 0.0, 0.1, 0.0) is None
    assert robot.wait_for_waist_lifting_pose_action_server() is False
    assert published == []

    robot._waist_lifting_enabled = True
    robot.send_waist_lifting_velocity_scale(0.2)
    assert published == [0.2]

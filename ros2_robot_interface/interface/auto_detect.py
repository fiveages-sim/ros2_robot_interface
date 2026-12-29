"""Topic and action discovery that fills ROS2RobotInterfaceConfig."""

from __future__ import annotations

import logging
import re
from dataclasses import dataclass
from typing import Dict, List, Optional

from ..config import ROS2RobotInterfaceConfig

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class DetectionResult:
    """Flags discovered from the ROS graph. ``config`` is mutated in place."""

    is_dual_arm: bool
    is_wbc: bool
    wbc_has_body_joint_topic: bool
    wbc_has_head_joint_topic: bool


def detect_configuration(
    config: ROS2RobotInterfaceConfig,
    topic_names: List[str],
    action_names: Optional[List[str]] = None,
) -> DetectionResult:
    """Fill unset config paths from the current graph.

    A joint-only stack with a right-arm MoveJ topic and no right Cartesian
    target still counts as dual-arm. Unified and per-arm joint topics may both
    be present; each is stored on its own config field. Filtered wrench topics
    are derived from the raw topic because they are only published while the
    controller is in COMPLIANCE and are usually absent at connect time.
    """
    is_dual_arm = False
    is_wbc = "/ocs2_wbc_controller/target_joint_position" in topic_names
    wbc_has_body_joint_topic = False
    wbc_has_head_joint_topic = False

    if "/right_target" in topic_names or "/right_current_pose" in topic_names:
        is_dual_arm = True
        if config.right_end_effector_pose_topic is None:
            config.right_end_effector_pose_topic = "/right_current_pose"
        if config.right_end_effector_target_topic is None:
            config.right_end_effector_target_topic = "/right_target"
    # Joint-only dual-arm stacks may not expose right Cartesian targets.
    # Fall back to right arm MoveJ topics so coordinated joint commands can
    # still route through dual-arm/unified paths.
    if not is_dual_arm and (
        "/ocs2_wbc_controller/target_joint_position/right" in topic_names
        or "/ocs2_arm_controller/target_joint_position/right" in topic_names
    ):
        is_dual_arm = True

    if "/left_current_target" in topic_names:
        config.end_effector_current_target_topic = "/left_current_target"
    if "/right_current_target" in topic_names:
        config.right_end_effector_current_target_topic = "/right_current_target"

    if "/left_gripper_joint/position_command" in topic_names:
        config.gripper_command_topic = "/left_gripper_joint/position_command"
    if "/right_gripper_joint/position_command" in topic_names:
        config.right_gripper_command_topic = "/right_gripper_joint/position_command"

    if "/left_hand_controller/target_command" in topic_names:
        config.left_gripper_controller_name = "left_hand_controller"
        logger.info("Detected left gripper controller: left_hand_controller")
    elif "/left_gripper_controller/target_command" in topic_names:
        config.left_gripper_controller_name = "left_gripper_controller"
        logger.info("Detected left gripper controller: left_gripper_controller")
    elif "/left_suction_controller/target_command" in topic_names:
        config.left_gripper_controller_name = "left_suction_controller"
        logger.info("Detected left suction controller: left_suction_controller")
    elif "/hand_controller/target_command" in topic_names:
        config.left_gripper_controller_name = "hand_controller"
        logger.info("Detected left gripper controller: hand_controller (single-arm mode)")
    elif "/gripper_controller/target_command" in topic_names:
        config.left_gripper_controller_name = "gripper_controller"
        logger.info("Detected left gripper controller: gripper_controller (single-arm mode)")
    elif "/suction_controller/target_command" in topic_names:
        config.left_gripper_controller_name = "suction_controller"
        logger.info("Detected suction controller: suction_controller (single-arm mode)")

    if "/right_hand_controller/target_command" in topic_names:
        config.right_gripper_controller_name = "right_hand_controller"
        logger.info("Detected right gripper controller: right_hand_controller")
    elif "/right_gripper_controller/target_command" in topic_names:
        config.right_gripper_controller_name = "right_gripper_controller"
        logger.info("Detected right gripper controller: right_gripper_controller")
    elif "/right_suction_controller/target_command" in topic_names:
        config.right_gripper_controller_name = "right_suction_controller"
        logger.info("Detected right suction controller: right_suction_controller")

    if "/left_gripper_controller/target_percent" in topic_names:
        config.left_gripper_target_percent_topic = "/left_gripper_controller/target_percent"
        logger.info("Detected left gripper target_percent topic")
    elif "/gripper_controller/target_percent" in topic_names:
        config.left_gripper_target_percent_topic = "/gripper_controller/target_percent"
        logger.info("Detected left gripper target_percent topic (single-arm gripper_controller)")
    if "/right_gripper_controller/target_percent" in topic_names:
        config.right_gripper_target_percent_topic = "/right_gripper_controller/target_percent"
        logger.info("Detected right gripper target_percent topic")

    if "/ocs2_wbc_controller/target_joint_position/body" in topic_names:
        config.body_joint_controller_topic = (
            "/ocs2_wbc_controller/target_joint_position/body"
        )
        logger.info("Detected WBC body joint topic: /ocs2_wbc_controller/target_joint_position/body")
    elif "/body_joint_controller/target_joint_position" in topic_names:
        config.body_joint_controller_topic = (
            "/body_joint_controller/target_joint_position"
        )
        logger.info("Detected split body joint topic: /body_joint_controller/target_joint_position")
    elif "/ocs2_arm_controller/target_joint_position/body" in topic_names:
        config.body_joint_controller_topic = (
            "/ocs2_arm_controller/target_joint_position/body"
        )
        logger.info(
            "Detected arm body joint topic: /ocs2_arm_controller/target_joint_position/body"
        )

    if "/ocs2_wbc_controller/target_joint_position/head" in topic_names:
        config.head_joint_controller_topic = (
            "/ocs2_wbc_controller/target_joint_position/head"
        )
        logger.info("Detected WBC head joint topic: /ocs2_wbc_controller/target_joint_position/head")
    elif "/head_joint_controller/target_joint_position" in topic_names:
        config.head_joint_controller_topic = (
            "/head_joint_controller/target_joint_position"
        )
        logger.info("Detected split head joint topic: /head_joint_controller/target_joint_position")
    elif "/ocs2_arm_controller/target_joint_position/head" in topic_names:
        config.head_joint_controller_topic = (
            "/ocs2_arm_controller/target_joint_position/head"
        )
        logger.info(
            "Detected arm head joint topic: /ocs2_arm_controller/target_joint_position/head"
        )

    # split 拓扑的多路点轨迹话题（WBC 复用统一 WBC trajectory，不在此检测）
    if config.body_joint_trajectory_topic is None and "/body_joint_controller/target_joint_trajectory" in topic_names:
        config.body_joint_trajectory_topic = "/body_joint_controller/target_joint_trajectory"
        logger.info("Detected split body joint trajectory topic: /body_joint_controller/target_joint_trajectory")

    if config.head_joint_trajectory_topic is None and "/head_joint_controller/target_joint_trajectory" in topic_names:
        config.head_joint_trajectory_topic = "/head_joint_controller/target_joint_trajectory"
        logger.info("Detected split head joint trajectory topic: /head_joint_controller/target_joint_trajectory")

    if "/body_joint_controller/current_target_joint" in topic_names:
        config.body_joint_current_target_topic = "/body_joint_controller/current_target_joint"

    if config.body_current_pose_topic is None and "/body_current_pose" in topic_names:
        config.body_current_pose_topic = "/body_current_pose"
        logger.info("Detected body current pose topic: /body_current_pose")

    if config.body_current_target_pose_topic is None and "/body_current_target" in topic_names:
        config.body_current_target_pose_topic = "/body_current_target"
        logger.info("Detected body current target pose topic: /body_current_target")

    if config.body_target_relative_topic is None and "/body_target/relative" in topic_names:
        config.body_target_relative_topic = "/body_target/relative"
        logger.info("Detected body target relative topic: /body_target/relative")

    if config.body_target_topic is None and "/body_target" in topic_names:
        config.body_target_topic = "/body_target"
        logger.info("Detected body target topic: /body_target")

    if config.head_target_topic is None and "/head_target" in topic_names:
        config.head_target_topic = "/head_target"
        logger.info("Detected head target topic: /head_target")

    if config.head_current_pose_topic is None and "/head_current_pose" in topic_names:
        config.head_current_pose_topic = "/head_current_pose"
        logger.info("Detected head current pose topic: /head_current_pose")

    if (
        config.head_current_target_pose_topic is None
        and "/head_current_target" in topic_names
    ):
        config.head_current_target_pose_topic = "/head_current_target"
        logger.info("Detected head current target pose topic: /head_current_target")

    if config.base_target_topic is None and "/base_target" in topic_names:
        config.base_target_topic = "/base_target"
        logger.info("Detected base target topic: /base_target")

    if (
        config.base_current_target_pose_topic is None
        and "/base_current_target" in topic_names
    ):
        config.base_current_target_pose_topic = "/base_current_target"
        logger.info("Detected base current target pose topic: /base_current_target")

    if "/body_joint_controller/waist_lifting_pose_relative" in topic_names:
        config.waist_lifting_pose_relative_topic = "/body_joint_controller/waist_lifting_pose_relative"
    elif "/ocs2_wbc_controller/waist_lifting_pose_relative" in topic_names:
        config.waist_lifting_pose_relative_topic = (
            "/ocs2_wbc_controller/waist_lifting_pose_relative"
        )
        logger.info("Detected WBC waist lifting pose relative topic")

    if "/body_joint_controller/waist_lifting_pose_absolute" in topic_names:
        config.waist_lifting_pose_absolute_topic = "/body_joint_controller/waist_lifting_pose_absolute"
    elif "/ocs2_wbc_controller/waist_lifting_pose_absolute" in topic_names:
        config.waist_lifting_pose_absolute_topic = (
            "/ocs2_wbc_controller/waist_lifting_pose_absolute"
        )
        logger.info("Detected WBC waist lifting pose absolute topic")

    # 腰部位姿 action：只使用 action 发现结果精确匹配。
    action_name_list = action_names or []
    if config.joint_trajectory_action_name is None:
        controller = "ocs2_wbc_controller" if is_wbc else "ocs2_arm_controller"
        candidate = f"/{controller}/joint_trajectory_with_para"
        if candidate in action_name_list:
            config.joint_trajectory_action_name = candidate
            logger.info(f"Detected joint trajectory action: {candidate}")
        else:
            logger.warning(f"Joint trajectory action unavailable: {candidate}")

    if config.cartesian_trajectory_action_name is None:
        controller = "ocs2_wbc_controller" if is_wbc else "ocs2_arm_controller"
        candidate = f"/{controller}/cartesian_trajectory"
        if candidate in action_name_list:
            config.cartesian_trajectory_action_name = candidate
            logger.info(f"Detected cartesian trajectory action: {candidate}")
        else:
            logger.debug(f"Cartesian trajectory action unavailable: {candidate}")

    if config.body_joint_trajectory_action_name is None and not is_wbc:
        candidate = "/body_joint_controller/joint_trajectory_with_para"
        if candidate in action_name_list:
            config.body_joint_trajectory_action_name = candidate
            logger.info(f"Detected body joint trajectory action: {candidate}")

    if config.waist_lifting_pose_action_name is None:
        for candidate in (
            "/ocs2_wbc_controller/waist_lifting_pose",
            "/body_joint_controller/waist_lifting_pose",
        ):
            if candidate in action_name_list:
                config.waist_lifting_pose_action_name = candidate
                logger.info(f"Detected waist lifting pose action: {candidate}")
                break

    # Follow the detected controller mode; publisher-only split topics may
    # remain visible in a WBC deployment and must not win discovery.
    waist_prefix = "/ocs2_wbc_controller" if is_wbc else "/body_joint_controller"
    for field, suffix in (
        ("waist_lifting_command_topic", "waist_lifting_command"),
        ("waist_turning_command_topic", "waist_turning_command"),
        ("waist_phi_command_topic", "waist_phi_command"),
    ):
        if getattr(config, field) is None:
            candidate = f"{waist_prefix}/{suffix}"
            if candidate in topic_names:
                setattr(config, field, candidate)
                logger.info(f"Detected waist command topic: {candidate}")

    if "/left_hand_controller/target_joint_position" in topic_names:
        config.left_hand_joint_controller_topic = "/left_hand_controller/target_joint_position"

    if "/right_hand_controller/target_joint_position" in topic_names:
        config.right_hand_joint_controller_topic = "/right_hand_controller/target_joint_position"

    # 仅在尚未手动/预置 left_arm_joint_controller_topic 时写入，避免覆盖单臂无后缀 topic 配置
    if "/ocs2_wbc_controller/target_joint_position/left" in topic_names:
        if config.left_arm_joint_controller_topic is None:
            config.left_arm_joint_controller_topic = (
                "/ocs2_wbc_controller/target_joint_position/left"
            )
        if "/ocs2_wbc_controller/target_joint_position/right" in topic_names:
            is_dual_arm = True
            config.right_arm_joint_controller_topic = "/ocs2_wbc_controller/target_joint_position/right"
    elif "/ocs2_arm_controller/target_joint_position/left" in topic_names:
        if config.left_arm_joint_controller_topic is None:
            config.left_arm_joint_controller_topic = "/ocs2_arm_controller/target_joint_position/left"
        if "/ocs2_arm_controller/target_joint_position/right" in topic_names:
            is_dual_arm = True
            config.right_arm_joint_controller_topic = "/ocs2_arm_controller/target_joint_position/right"

    # 单臂模式下无后缀的 topic 应该设置为 left_arm_joint_controller_topic，而不是统一 topic
    if "/ocs2_wbc_controller/target_joint_position" in topic_names:
        is_wbc = True
        wbc_has_body_joint_topic = "/ocs2_wbc_controller/target_joint_position/body" in topic_names
        wbc_has_head_joint_topic = "/ocs2_wbc_controller/target_joint_position/head" in topic_names

    if is_dual_arm:
        if "/ocs2_wbc_controller/target_joint_position" in topic_names:
            config.unified_arm_joint_controller_topic = "/ocs2_wbc_controller/target_joint_position"
        elif "/ocs2_arm_controller/target_joint_position" in topic_names:
            config.unified_arm_joint_controller_topic = "/ocs2_arm_controller/target_joint_position"
    else:
        # 单臂模式：优先无后缀 `/ocs2_arm_controller/target_joint_position`（常见单链 OCS2）
        if "/ocs2_arm_controller/target_joint_position" in topic_names:
            if config.left_arm_joint_controller_topic is None:
                config.left_arm_joint_controller_topic = "/ocs2_arm_controller/target_joint_position"
        # 若无后缀话题（图中尚未出现或仿真仅广告 /left），退回分臂 topic，供 MoveJ 使用
        elif config.left_arm_joint_controller_topic is None:
            if "/ocs2_arm_controller/target_joint_position/left" in topic_names:
                config.left_arm_joint_controller_topic = (
                    "/ocs2_arm_controller/target_joint_position/left"
                )

    # 坤维六维力 FT broadcaster wrench（可自动检测；未启用 FT 时话题可能不存在）
    if config.left_ft_wrench_topic is None and "/left_ft_broadcaster/wrench" in topic_names:
        config.left_ft_wrench_topic = "/left_ft_broadcaster/wrench"
        logger.info("Detected left FT wrench topic: /left_ft_broadcaster/wrench")
    if config.right_ft_wrench_topic is None and "/right_ft_broadcaster/wrench" in topic_names:
        config.right_ft_wrench_topic = "/right_ft_broadcaster/wrench"
        logger.info("Detected right FT wrench topic: /right_ft_broadcaster/wrench")

    # filtered 仅在 COMPLIANCE 期间发布，connect 时通常不在 graph → 按 original 对称推导，提前订阅
    def _default_filtered_topic(original: str | None, fallback: str) -> str | None:
        if not original:
            return None
        if original.endswith("/wrench"):
            return original[: -len("/wrench")] + "/wrench_filtered"
        return fallback

    if config.left_ft_wrench_filtered_topic is None:
        config.left_ft_wrench_filtered_topic = _default_filtered_topic(
            config.left_ft_wrench_topic,
            "/left_ft_broadcaster/wrench_filtered",
        )
    if config.right_ft_wrench_filtered_topic is None:
        config.right_ft_wrench_filtered_topic = _default_filtered_topic(
            config.right_ft_wrench_topic,
            "/right_ft_broadcaster/wrench_filtered",
        )

    # 灵巧手五指触觉（can-ros2-control 以 read_tactile:=true 启动时才发布）
    # 话题形如 /<o6|l6|o7>_hand/<left|right>/tactile/<finger>，型号段从图中反推
    tactile_pattern = re.compile(
        r"^/([a-z0-9]+(?:[_-][a-z0-9]+)*)_hand/(left|right)/tactile/"
        r"(thumb|index|middle|ring|pinky)$"
    )
    detected_tactile_prefix: Dict[str, str] = {}
    for topic_name in topic_names:
        tactile_match = tactile_pattern.match(topic_name)
        if tactile_match:
            model, side = tactile_match.group(1), tactile_match.group(2)
            detected_tactile_prefix[side] = f"/{model}_hand/{side}/tactile"

    if (
        config.left_hand_tactile_topic_prefix is None
        and "left" in detected_tactile_prefix
    ):
        config.left_hand_tactile_topic_prefix = detected_tactile_prefix["left"]
        logger.info(
            f"Detected left hand tactile topic prefix: "
            f"{detected_tactile_prefix['left']}"
        )
    if (
        config.right_hand_tactile_topic_prefix is None
        and "right" in detected_tactile_prefix
    ):
        config.right_hand_tactile_topic_prefix = detected_tactile_prefix["right"]
        logger.info(
            f"Detected right hand tactile topic prefix: "
            f"{detected_tactile_prefix['right']}"
        )

    return DetectionResult(
        is_dual_arm=is_dual_arm,
        is_wbc=is_wbc,
        wbc_has_body_joint_topic=wbc_has_body_joint_topic,
        wbc_has_head_joint_topic=wbc_has_head_joint_topic,
    )

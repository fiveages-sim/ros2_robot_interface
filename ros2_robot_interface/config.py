"""
ROS 2 机器人接口配置

ROS 2 机器人接口的配置类。
"""

from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Sequence


class ControlType(Enum):
    """机器人控制类型"""
    CARTESIAN_POSE = "cartesian_pose"


@dataclass
class ROS2RobotInterfaceConfig:
    """Configuration for ROS 2 robot interface.
    
    此配置类独立于 LeRobot，可在任何 ROS 2 环境中使用。
    
    Example:
        ```python
        from ros2_robot_interface import ROS2RobotInterfaceConfig, ControlType
        
        config = ROS2RobotInterfaceConfig(
            joint_states_topic="/joint_states",
            end_effector_pose_topic="/left_current_pose",
            end_effector_target_topic="/left_target",
            control_type=ControlType.CARTESIAN_POSE,
            joint_names=["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
        )
        ```
    """
    
    # ============================================================================
    # ROS 2 话题配置（必需，手动配置）
    # ============================================================================
    joint_states_topic: str = "/joint_states"  # 【必需】关节状态订阅话题
    end_effector_pose_topic: str = "/left_current_pose"  # 【必需】左臂末端执行器当前位姿话题
    end_effector_target_topic: str = "/left_target"  # 【必需】左臂末端执行器目标位姿话题
    
    # ============================================================================
    # 双臂配置（可选，可自动检测）
    # ============================================================================
    # 【可自动检测】系统会在 connect() 时自动检测这些话题，如果检测到会自动设置
    # 也可以手动配置这些话题来显式启用双臂模式
    right_end_effector_pose_topic: str | None = None  # 【可自动检测】右臂末端执行器位姿话题，例如 "/right_current_pose"
    right_end_effector_target_topic: str | None = None  # 【可自动检测】右臂末端执行器目标话题，例如 "/right_target"
    right_gripper_command_topic: str | None = None  # 【可自动检测】右臂夹爪控制话题，例如 "/right_gripper_joint/position_command"
    
    # ============================================================================
    # 目标位置订阅话题（可选，可自动检测）
    # ============================================================================
    # 【可自动检测】用于从话题订阅获取目标位置，而不是从内部存储获取
    # 如果配置了这些话题，check_arrival 将从订阅的话题获取目标位置
    end_effector_current_target_topic: str | None = None  # 【可自动检测】左臂当前目标位置话题，例如 "/left_current_target"
    right_end_effector_current_target_topic: str | None = None  # 【可自动检测】右臂当前目标位置话题，例如 "/right_current_target"
    
    # ============================================================================
    # 头部和身体关节控制器话题（可选，可自动检测）
    # ============================================================================
    # 【可自动检测】系统会在 connect() 时自动检测这些话题，如果检测到会自动设置
    # 也可以手动配置
    head_joint_controller_topic: str | None = None  # 【可自动检测】头部关节；WBC: /ocs2_wbc_controller/target_joint_position/head，split: /head_joint_controller/target_joint_position
    body_joint_controller_topic: str | None = None  # 【可自动检测】躯干关节；WBC: /ocs2_wbc_controller/target_joint_position/body，split: /body_joint_controller/target_joint_position
    head_joint_trajectory_topic: str | None = None  # 【可自动检测】split 头部多路点轨迹话题（JointTrajectory），例如 "/head_joint_controller/target_joint_trajectory"；WBC 复用统一 WBC trajectory，不检测
    body_joint_trajectory_topic: str | None = None  # 【可自动检测】split 躯干多路点轨迹话题（JointTrajectory），例如 "/body_joint_controller/target_joint_trajectory"；WBC 复用统一 WBC trajectory，不检测
    left_hand_joint_controller_topic: str | None = None  # 【可自动检测】左灵巧手关节控制器话题，例如 "/left_hand_controller/target_joint_position"
    right_hand_joint_controller_topic: str | None = None  # 【可自动检测】右灵巧手关节控制器话题，例如 "/right_hand_controller/target_joint_position"
    waist_lifting_pose_relative_topic: str | None = None  # 【可自动检测】腰部局部 x/z/phi 相对移动话题，例如 "/body_joint_controller/waist_lifting_pose_relative" 或 "/ocs2_wbc_controller/waist_lifting_pose_relative"
    waist_lifting_pose_absolute_topic: str | None = None  # 【可自动检测】腰部 x/z/phi 绝对目标话题，例如 "/body_joint_controller/waist_lifting_pose_absolute" 或 "/ocs2_wbc_controller/waist_lifting_pose_absolute"
    waist_lifting_command_topic: str | None = None  # 【可自动检测】腰部升降速度控制话题，例如 "/body_joint_controller/waist_lifting_command"
    waist_turning_command_topic: str | None = None  # 【可自动检测】腰部旋转速度控制话题，例如 "/body_joint_controller/waist_turning_command"
    waist_phi_command_topic: str | None = None  # 【可自动检测】body_joint3 phi 速度控制话题，例如 "/body_joint_controller/waist_phi_command" 或 "/ocs2_wbc_controller/waist_phi_command"
    body_joint_current_target_topic: str | None = None  # 【可自动检测】腰部关节控制器话题，例如 "/body_joint_controller/target_joint_position"
    body_current_pose_topic: str | None = None  # 【可自动检测】body 当前笛卡尔位姿话题（PoseStamped），例如 "/body_current_pose"，用于 body pose 到位判定
    body_current_target_pose_topic: str | None = None  # 【可自动检测】body 目标笛卡尔位姿话题（PoseStamped），例如 "/body_current_target"，用于 body pose 到位判定
    body_target_relative_topic: str | None = None  # 【可自动检测】body 一次笛卡尔相对位移话题（TwistStamped），例如 "/body_target/relative"
    body_target_topic: str | None = None  # 【可自动检测】body 绝对位姿目标话题（Pose），例如 "/body_target"；/stamped、/twist、/twist/stamped 由 f"{body_target_topic}/..." 推导
    head_target_topic: str | None = None  # 【可自动检测】head 绝对位姿目标话题（Pose），例如 "/head_target"；/relative、/stamped、/twist、/twist/stamped 由 f"{head_target_topic}/..." 推导
    head_current_pose_topic: str | None = None  # 【可自动检测】head 当前笛卡尔位姿话题（PoseStamped），例如 "/head_current_pose"
    head_current_target_pose_topic: str | None = None  # 【可自动检测】head 目标笛卡尔位姿反馈（PoseStamped），例如 "/head_current_target"
    head_marker_link_name: str | None = "head_link2"  # WBC 头部 marker 初始化用的 TF link（与 ATM 默认一致）
    base_target_topic: str | None = None  # 【可自动检测】base 平面绝对位姿目标话题（Pose），例如 "/base_target"；/stamped 由 f"{base_target_topic}/stamped" 推导
    base_current_target_pose_topic: str | None = None  # 【可自动检测】base 目标笛卡尔位姿反馈（PoseStamped），例如 "/base_current_target"
    base_marker_link_name: str | None = "base_footprint"  # WBC 底盘位姿查询与 marker 初始化用的 TF link（与 ATM base_link_name 默认一致）

    # ============================================================================
    # 六维力 FT wrench 话题（可自动检测；robot.local.yaml 中 left_ft/right_ft 为 none 时可能不存在）
    # ============================================================================
    # original：原始 wrench，由 ft_broadcaster 持续发布
    left_ft_wrench_topic: str | None = None   # 【可自动检测】original，默认探测 /left_ft_broadcaster/wrench
    right_ft_wrench_topic: str | None = None  # 【可自动检测】original，默认探测 /right_ft_broadcaster/wrench
    # filtered：仅在 COMPLIANCE 期间由控制器发布；connect 时未必已出现在 graph 中
    left_ft_wrench_filtered_topic: str | None = None   # 【可随 original 默认】/left_ft_broadcaster/wrench_filtered
    right_ft_wrench_filtered_topic: str | None = None  # 【可随 original 默认】/right_ft_broadcaster/wrench_filtered

    # ============================================================================
    # 灵巧手五指触觉话题前缀（可自动检测；仅当 can-ros2-control 以 read_tactile:=true 启动时存在）
    # ============================================================================
    # 完整话题为 <prefix>/<finger>，finger 取 thumb / index / middle / ring / pinky
    # 前缀中的型号段由 connect() 从 ROS 图反推（o6 / l6 / o7），无需手动区分型号
    left_hand_tactile_topic_prefix: str | None = None   # 【可自动检测】例如 "/o7_hand/left/tactile"
    right_hand_tactile_topic_prefix: str | None = None  # 【可自动检测】例如 "/o7_hand/right/tactile"

    # ============================================================================
    # 手臂关节控制器话题（自动检测，无需手动配置）
    # ============================================================================
    # 【自动检测】系统会在 connect() 时自动检测这些话题，不应手动设置
    left_arm_joint_controller_topic: str | None = None  # 【自动检测或可手动】左臂/单臂链关节 MoveJ 话题；单臂 OCS2 常为 /ocs2_arm_controller/target_joint_position
    right_arm_joint_controller_topic: str | None = None  # 【自动检测】右臂关节控制器话题（双臂模式时自动检测）
    unified_arm_joint_controller_topic: str | None = None  # 【自动检测】统一双臂关节控制器话题（如 /ocs2_wbc_controller/target_joint_position 或 /ocs2_arm_controller/target_joint_position）

    # ============================================================================
    # 参数化笛卡尔轨迹 Action（可选，手动配置）
    # ============================================================================
    joint_trajectory_action_name: str | None = None  # 【可自动检测】WBC/split MoveJ action，显式地址优先
    body_joint_trajectory_action_name: str | None = None  # 【可自动检测】分体腰部 JointTrajectory Action，WBC 使用统一接口
    compliance_path_action_name: str | None = None  # 【可选】COMPLIANCE 轨迹 action 名称；为 None 时按 topic_prefix 或节点相对名使用 compliance_send_path（不依赖 connect() 图发现）
    movel_action_name: str | None = "/ocs2_arm_controller/execute_linear"  # 带参数/反馈的 MOVEL action
    movec_action_name: str | None = "/ocs2_arm_controller/execute_circle_use_ik"  # 带参数/反馈的 MOVEC action
    waist_lifting_pose_action_name: str | None = None  # 【可自动检测】腰部位姿 action，例如 "/ocs2_wbc_controller/waist_lifting_pose" 或 "/body_joint_controller/waist_lifting_pose"

    # ============================================================================
    # OCS2/WBC 笛卡尔轨迹 Service（可选，可配置覆盖或设为 None 禁用）
    # ============================================================================
    execute_path_service_name: str | None = "execute_path"  # 双臂/单臂连续路点 ExecutePath service
    left_circle_service_name: str | None = "execute_left_circle"  # 左臂 OCS2/WBC 圆弧 ExecuteCircle service
    right_circle_service_name: str | None = "execute_right_circle"  # 右臂 OCS2/WBC 圆弧 ExecuteCircle service
    
    # ============================================================================
    # 关节配置（未使用，预留）
    # ============================================================================
    # 【未使用】此参数目前未被代码使用，代码实际使用的是从 ROS 2 topic 接收到的关节名称
    # 保留此参数用于未来可能的验证或过滤功能
    joint_names: list[str] = field(default_factory=lambda: [
                    "body_joint1",
                    "body_joint2",
                    "body_joint3",
                    "body_joint4",
                    "left_joint1",
                    "left_joint2",
                    "left_joint3",
                    "left_joint4",
                    "left_joint5",
                    "left_joint6",
                    "left_joint7",
                    "right_joint1",
                    "right_joint2",
                    "right_joint3",
                    "right_joint4",
                    "right_joint5",
                    "right_joint6",
                    "right_joint7",
                    "head_joint1",
                    "head_joint2",      
    ])  # 【未使用】关节名称列表（预留，目前代码使用从 /joint_states topic 接收的实际关节名称）
    
    # ============================================================================
    # 夹爪配置（手动配置）
    # ============================================================================
    gripper_enabled: bool = True  # 【可选】是否启用夹爪控制
    gripper_joint_name: str = "gripper_joint"  # 【未使用】夹爪关节名称（预留，目前代码使用从 /joint_states topic 接收的实际关节名称）
    gripper_state_topic: str = "/gripper_state"  # 【未使用】夹爪状态订阅话题（预留，目前未实现单独的状态话题订阅）
    gripper_command_topic: str = "/gripper_joint/position_command"  # 【自动检测到会覆盖当前值】夹爪控制发布话题（必需，用于夹爪控制）
    # ⚠️ 重要：使用夹爪前必须根据实际硬件正确配置以下两个参数。
    # 这两个值直接影响：
    #   1. send_joint_positions() 的位置限幅（clamping）
    #   2. send_position_percent() 的百分比 → 实际行程换算
    #   3. check_arrival() / wait_until_arrive() 的到位检测精度
    # 默认值仅为示例，不同夹爪型号的行程范围差异较大，请务必替换为实测值。
    gripper_min_position: float = 0.0     # 夹爪完全闭合时的关节位置（最小行程，单位：rad 或 m，取决于硬件）
    gripper_max_position: float = 0.0384  # 夹爪完全打开时的关节位置（最大行程，单位：rad 或 m，取决于硬件）
    # 【自动检测】夹爪控制器名称（系统会在 connect() 时自动检测，不应手动设置）
    left_gripper_controller_name: str | None = None  # 【自动检测】左臂夹爪/吸盘控制器名称（hand_controller、left_hand_controller、left_gripper_controller、left_suction_controller、suction_controller）
    right_gripper_controller_name: str | None = None  # 【自动检测】右臂夹爪/吸盘控制器名称（right_hand_controller、right_gripper_controller、right_suction_controller）
    left_gripper_target_percent_topic: str | None = None  # 【自动检测】左臂夹爪百分比控制话题，例如 "/left_gripper_controller/target_percent"
    right_gripper_target_percent_topic: str | None = None  # 【自动检测】右臂夹爪百分比控制话题，例如 "/right_gripper_controller/target_percent"
    
    # ============================================================================
    # 控制参数（未使用，预留）
    # ============================================================================
    control_type: ControlType = ControlType.CARTESIAN_POSE  # 【未使用】控制类型（预留，目前代码中未使用）
    
    # ============================================================================
    # 安全限制参数（未使用，预留）
    # ============================================================================
    # 【未使用】以下参数用于速度限制，但 send_cartesian_velocity 方法尚未实现
    max_linear_velocity: float = 0.1  # 【未使用】最大线性速度（单位：m/s），预留用于速度控制功能
    max_angular_velocity: float = 0.5  # 【未使用】最大角速度（单位：rad/s），预留用于速度控制功能
    
    # ============================================================================
    # 关节限位（未使用，预留）
    # ============================================================================
    # 【未使用】以下参数预留用于关节限位检查功能，目前代码中未实现
    min_joint_positions: list[float] | None = None  # 【未使用】关节最小位置限制（列表），预留用于关节限位检查
    max_joint_positions: list[float] | None = None  # 【未使用】关节最大位置限制（列表），预留用于关节限位检查
    
    # ============================================================================
    # 超时设置（可选，手动配置）
    # ============================================================================
    # 设置为 0 表示禁用超时检查（适用于 ROS2 节点可能重启的场景）
    joint_state_timeout: float = 0.0  # 【可选】关节状态超时时间（单位：秒）
    end_effector_pose_timeout: float = 0.0  # 【可选】末端执行器位姿超时时间（单位：秒）

    # ============================================================================
    # 启动/发现耗时（可选，手动配置）
    # ============================================================================
    # connect() 只用一次图快照做自动发现：先等 discovery_settle 秒让图稳定，
    # 同时最多等 discovery_timeout 秒直到 joint_states 出现（栈刚启动时有用）。
    # 栈已就绪时通常 <100ms 返回；空图/无关图最多多等 discovery_timeout。
    discovery_settle: float = 0.05  # 【可选】图快照 settle 窗口（秒）
    discovery_timeout: float = 1.0  # 【可选】等待必需话题（joint_states）的上限（秒）
    # connect() 返回前等待首帧 joint_states / robot_description 的时间；
    # 0 表示立即返回（调用方自行轮询）。默认 0.2s 兼顾兼容性与速度。
    connect_ready_timeout: float = 0.2  # 【可选】connect() 就绪等待（秒）
    # 调用方（如 ros2-viser）已经用 utils.discovery.GraphSnapshot 取过的图快照；
    # 传入后 connect() 跳过重复的图发现，直接用这份列表做自动检测/订阅。
    prefetched_topics: list[str] | None = None  # 【内部】预取的 topic 名列表
    prefetched_actions: list[str] | None = None  # 【内部】预取的 action 名列表
    # 控制器参数（joints/head_joints/... 名单）读取方式：
    # True=connect() 内同步读取（WBC 命令顺序最稳）；False=后台异步读取，
    # 首次发送依赖顺序的命令前由 ensure_joint_categories() 等待。
    sync_controller_params: bool = True  # 【可选】同步读取控制器参数
    # 同一控制器参数的进程级缓存时间；0 表示不缓存。
    category_params_cache_ttl: float = 30.0  # 【可选】参数缓存 TTL（秒）
    
    # ============================================================================
    # 状态机切换（可选，手动配置）
    # ============================================================================
    auto_switch_fsm_before_control: bool = True  # 【可选】是否在发送部分控制指令前自动发送 FSM 切换命令，默认关闭
    fsm_state_switch_settle_time: float = 0.3  # 【可选】发送 FSM 状态切换命令后的等待时间（单位：秒），用于确保对端完成状态切换
    
    # ============================================================================
    # ROS 2 节点配置（可选，手动配置）
    # ============================================================================
    namespace: str = ""  # 【可选】ROS 2 节点命名空间，默认为空字符串
    node_name: str | None = None  # 【可选】ROS 2 节点名称，未配置时根据单臂/双臂模式自动生成
    # 【可选】话题命名空间前缀（与节点 namespace 独立）。例如 "/cr5" 使自动发现与
    # /robot_description、/fsm_* 等订阅限定在 /cr5/... 下；空字符串保持全局行为。
    topic_prefix: str = ""
    # 选定机器人的 robot_description 全名；空则使用 topic_prefix + "/robot_description"
    robot_description_topic: str = "/robot_description"
    # 【可选】WBC 状态/能力话题在命名空间下不存在时，是否回退订阅全局
    # `/ocs2_wbc_controller/...`。多机器人场景下回退可能绑到别的机器人的控制器上，
    # 因此默认关闭；仅在确认图里只有一个 WBC 控制器时打开。
    wbc_allow_global_fallback: bool = False
    
    # ============================================================================
    # Nav2 导航配置（可选，自动检测）
    # ============================================================================
    # connect() 时自动检测：nav2_msgs 已安装 且 controller_server 节点正在运行时启用导航支持
    nav_action_server: str = "navigate_to_pose"  # 【可选】Nav2 NavigateToPose action server 名称
    nav_enabled: bool | None = None  # 【可选】None=自动检测，True=强制启用，False=强制禁用

    # ============================================================================
    # 阈值参数（可选，手动配置）
    # ============================================================================
    # 用于到达检测和稳定性检查的阈值参数
    position_threshold: float = 0.05  # 【可选】关节位置阈值（单位：弧度），用于 check_arrive 检查头部、身体关节是否到达目标位置
    gripper_position_threshold: float = 0.01  # 【可选】夹爪位置阈值（单位：0.0-1.0），用于 check_arrive 检查夹爪是否到达目标位置
    pose_position_threshold: float = 0.05  # 【可选】位姿位置阈值（单位：米），用于 arm_handler.check_arrival 检查末端执行器位置是否到达目标
    pose_orientation_threshold: float = 5.0  # 【可选】位姿姿态阈值（单位：度），用于 arm_handler.check_arrival 检查末端执行器姿态是否到达目标
    gripper_stability_history_size: int = 20  # 【可选】夹爪位置历史记录数量，用于夹爪稳定性检查
    gripper_stability_threshold: float = 0.0001  # 【可选】夹爪位置稳定性阈值，用于判断夹爪位置是否稳定

    @classmethod
    def default_single_arm(
        cls,
        *,
        joint_states_topic: str = "/joint_states",
        current_pose_topic: str = "/left_current_pose",
        target_pose_topic: str = "/left_target",
        current_target_topic: str | None = "/left_current_target",
        joint_names: Sequence[str] | None = None,
        gripper_joint_name: str = "left_gripper_joint",
        gripper_command_topic: str = "/left_gripper_joint/position_command",
        **kwargs: object,
    ) -> "ROS2RobotInterfaceConfig":
        """Create a practical default preset for single-arm robots.

        Extra keyword arguments are forwarded to the dataclass constructor,
        allowing overrides such as ``pose_position_threshold``.
        """
        return cls(
            joint_states_topic=joint_states_topic,
            end_effector_pose_topic=current_pose_topic,
            end_effector_target_topic=target_pose_topic,
            end_effector_current_target_topic=current_target_topic,
            joint_names=list(joint_names) if joint_names is not None else [],
            gripper_enabled=True,
            gripper_joint_name=gripper_joint_name,
            gripper_command_topic=gripper_command_topic,
            control_type=ControlType.CARTESIAN_POSE,
            **kwargs,
        )

    @classmethod
    def default_single_arm_ocs2_arm_controller(
        cls,
        *,
        arm_joint_topic: str = "/ocs2_arm_controller/target_joint_position",
        **kwargs: object,
    ) -> "ROS2RobotInterfaceConfig":
        """单臂 + ``ocs2_arm_controller`` 典型栈（如 Isaac Sim / 本仓库 OCS2 关节命令）。

        预先设置 ``left_arm_joint_controller_topic``，避免仅依赖 ``connect()`` 时 ROS 图探测
        尚未列出该话题而导致 MoveJ 发布器未创建。若控制器带命名空间，传入
        ``arm_joint_topic="/namespace/ocs2_arm_controller/target_joint_position"`` 覆盖即可。

        其余参数与 :meth:`default_single_arm` 相同，经 ``**kwargs`` 传入.
        """
        merged: dict[str, object] = {
            "left_arm_joint_controller_topic": arm_joint_topic,
        }
        merged.update(kwargs)
        return cls.default_single_arm(**merged)

    @classmethod
    def default_bimanual(
        cls,
        *,
        joint_states_topic: str = "/joint_states",
        left_current_pose_topic: str = "/left_current_pose",
        right_current_pose_topic: str = "/right_current_pose",
        left_target_topic: str = "/left_target",
        right_target_topic: str = "/right_target",
        left_current_target_topic: str | None = "/left_current_target",
        right_current_target_topic: str | None = "/right_current_target",
        joint_names: Sequence[str] | None = None,
        left_gripper_joint_name: str = "left_gripper_joint",
        left_gripper_command_topic: str = "/left_gripper_joint/position_command",
        right_gripper_command_topic: str = "/right_gripper_joint/position_command",
        **kwargs: object,
    ) -> "ROS2RobotInterfaceConfig":
        """Create a practical default preset for bimanual robots.

        Extra keyword arguments are forwarded to the dataclass constructor,
        allowing overrides such as ``pose_position_threshold``.
        """
        return cls(
            joint_states_topic=joint_states_topic,
            end_effector_pose_topic=left_current_pose_topic,
            end_effector_target_topic=left_target_topic,
            right_end_effector_pose_topic=right_current_pose_topic,
            right_end_effector_target_topic=right_target_topic,
            end_effector_current_target_topic=left_current_target_topic,
            right_end_effector_current_target_topic=right_current_target_topic,
            joint_names=list(joint_names) if joint_names is not None else [],
            gripper_enabled=True,
            gripper_joint_name=left_gripper_joint_name,
            gripper_command_topic=left_gripper_command_topic,
            right_gripper_command_topic=right_gripper_command_topic,
            control_type=ControlType.CARTESIAN_POSE,
            **kwargs,
        )
    

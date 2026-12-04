# ROS2 Robot Interface

[English](README.md)

独立的 Python 包，通过话题与 ROS 2 机器人通信。不依赖 LeRobot，可在任意 ROS 2 环境中使用。

## 功能

- 订阅关节状态和末端位姿
- 发布末端目标位姿和关节命令
- 参数化 MoveJ / MoveL / MoveC（速度、加速度、加加速度可省略，由控制器填默认值）
- 控制夹爪和灵巧手
- 按控制器参数分类身体、头部和手臂关节
- 线程安全的数据访问，超时可配置

## 安装

### 从源码安装（开发）

```bash
# Activate the workspace environment created by ./init.sh env
# (conda name / venv comes from the workspace .fa-env.toml)
cd ~/libraries/ros2_robot_interface/
pip install -e .   # this directory has pyproject.toml; run after ROS env is sourced
```

## 使用

### 基本示例

```python
from ros2_robot_interface import ROS2RobotInterface, ROS2RobotInterfaceConfig
from geometry_msgs.msg import Pose

# 创建配置
config = ROS2RobotInterfaceConfig(
    joint_states_topic="/joint_states",
    end_effector_pose_topic="/left_current_pose",
    end_effector_target_topic="/left_target",
    joint_names=["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
)

# 创建并连接
interface = ROS2RobotInterface(config)
interface.connect()

# 读取关节状态
joint_state = interface.get_joint_state()
if joint_state:
    print(f"Joint positions: {joint_state['positions']}")

# 读取末端位姿（未连接时返回 None）
pose = interface.left_arm_handler.get_pose()
if pose:
    print(f"End-effector position: ({pose.position.x}, {pose.position.y}, {pose.position.z})")
else:
    print("Interface not connected or pose not available")

# 发送目标位姿
target_pose = Pose()
target_pose.position.x = 0.5
target_pose.position.y = 0.0
target_pose.position.z = 0.3
target_pose.orientation.w = 1.0
interface.left_arm_handler.send_target(target_pose)

# 控制夹爪。0.5 是行程/开度目标，不是“50%”的比例语义。
interface.left_gripper_handler.send_joint_positions(0.5)

# 断开
interface.disconnect()
```

### 质心

当前环境安装了 Pinocchio Python 时，`ROS2RobotInterface` 可以用缓存的 `/robot_description` 和 `/joint_states` 计算机器人质心。

```python
from ros2_robot_interface import ROS2RobotInterface, ROS2RobotInterfaceConfig

robot = ROS2RobotInterface(ROS2RobotInterfaceConfig(joint_states_topic="/joint_states"))
robot.connect()
try:
    com = robot.get_center_of_mass()
    if com is not None:
        print(com.xyz, com.frame_id)
finally:
    robot.disconnect()
```

### 配置项

```python
from ros2_robot_interface import ROS2RobotInterfaceConfig, ControlType

config = ROS2RobotInterfaceConfig(
    # ROS 2 话题
    joint_states_topic="/joint_states",
    end_effector_pose_topic="/left_current_pose",
    end_effector_target_topic="/left_target",

    # 关节名
    joint_names=["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"],

    # 夹爪
    gripper_enabled=True,
    gripper_joint_name="gripper_joint",
    gripper_command_topic="gripper_joint/position_command",
    gripper_min_position=0.0,
    gripper_max_position=1.0,

    # 控制方式
    control_type=ControlType.CARTESIAN_POSE,

    # 安全限幅
    max_linear_velocity=0.1,  # m/s
    max_angular_velocity=0.5,  # rad/s

    # 超时（0 表示关闭）
    joint_state_timeout=0.0,  # 秒
    end_effector_pose_timeout=0.0,  # 秒

    # ROS 2 命名空间
    namespace=""
)
```

## 关节分类

`connect()` 从拥有该部位的控制器读取 `body_joints`、`head_joints`、`left_joints`、`right_joints`。某一类名单非空时，该类只包含名单中的关节，名字启发式不再补进去。没进名单、但名字仍像该类的关节会被排除。同一个关节出现在多份名单里时保留后出现的类别。

名单顺序不是消息顺序。消息顺序是控制器参数 `joints` 里这些成员的相对顺序。不在 `joints` 里的名单项会被忽略。

- WBC：四份名单和 `joints` 都读 `ocs2_wbc_controller`。`send_dual_arm_joint_positions()` 按完整 `joints` 发布到 `/ocs2_wbc_controller/target_joint_position`。名单中的关节使用传入目标，其余关节保持当前角度。`send_body_joint_positions()` / `send_head_joint_positions()` 仍只转发调用方数组，长度必须等于该类在 `joints` 中的成员数。
- 独立 `body_joint_controller` / `head_joint_controller`：对应名单非空就用名单；没有名单时，用该控制器自己的 `joints` 整表作为该类别。
- 名单都没配置时，按控制器同一套名字规则归类：以 `body` 开头、以及 `lift_joint`、`leg_` 归身体；以 `head` 开头归头部；`left_` / `right_` 前缀归左右臂。控制器启动时也会用这套规则把空的分类名单填进参数。

`get_joint_state(categorized=True)` 和 `check_arrive(part='body'|'head')` 使用同一套成员和顺序。

## API 参考

详细说明见 [API_REFERENCE.md](API_REFERENCE.md)，其中包括：

- 每个部分（手臂、夹爪、头部、身体）的函数说明
- 每个函数的功能、参数、返回值
- 使用示例
- 各部分功能总结表

### 快速参考

#### ROS2RobotInterface 主要方法

**连接与发现**

- `connect()` / `disconnect()` — 连接 / 断开 ROS 2
- `list_nodes()` — 查询当前运行的 ROS 2 节点
- `get_joint_state(categorized=False)` — 获取关节状态

**FSM / Mode**

- `send_fsm_command(command)` — 发送 FSM 状态切换命令
- `send_mode_command(command)` — 向 `/mode_command` 发布 WBC / 底盘模式
- `wait_until_mode_commands_applied(commands, ...)` — 对照 `/ocs2_wbc_controller/current_state` 确认一组 mode

**六维力 / COMPLIANCE**

- `get_original_wrench(side)` — 读取左右 FT 原始 wrench 缓存
- `get_filtered_wrench(side)` — 读取左右 FT 滤波 wrench 缓存（通常 COMPLIANCE 下有数据）
- `call_compliance_zero_wrench()` — 请求零力校准（不等待 `zero_cal_done`）
- `enter_compliance()` — 进入 COMPLIANCE FSM（自动 HOLD 中转）
- `set_compliance_force(task_selection, force_setpoint, force_xmax_lin=None, force_xmax_ang=None)` — 写入 6 维任务选择与目标力，可选平移/旋转最大位移软限，单位 m / rad

**运动下发**

- `send_coordinated_joint_positions(...)` — 一次性协调下发臂/躯干/头关节（默认隐式 MOVEJ）
- `send_head_joint_positions(positions)` / `send_body_joint_positions(positions)` — 头部 / 身体关节
- `send_dual_arm_target_stamped(left_pose, right_pose, frame_id)` — 双臂笛卡尔目标 pose
- `execute_joint_trajectory_action(...)` / `execute_dual_arm_movej_action(...)` — 参数化 MoveJ Action；`max_velocity` / `max_acceleration` / `max_jerk` 可省略，由运控节点 `movej_max_*` 补齐（默认 2.0 / 4.0 / 20.0）
- `execute_movel_action(...)` / `execute_movec_action_*` — 参数化 MoveL / MoveC Action；笛卡尔 `max_*` 可省略，回退 `cartesian_defaults.*`

**到达检查**

- `check_arrive(part, ...)` / `wait_until_arrive(...)` — 按 part 检查/等待（臂为笛卡尔位姿；头身为缓存关节目标）
- `wait_until_joint_arrive(...)` — 按显式关节角目标等待（left / right / body / head，支持部分索引 / 角距离，适合 MoveJ）

#### 属性

- `is_connected` — 接口是否已连接
- `left_arm_handler` / `right_arm_handler` — `ArmHandler`。右臂处理器在双臂模式下可用
- `left_gripper_handler` / `right_gripper_handler` — `GripperHandler`。右夹爪处理器在双臂模式下可用

#### 各部分 Handler 方法

**ArmHandler（手臂）**

- `get_pose()` — 获取当前 pose
- `get_target_pose()` — 获取目标 pose
- `send_target(pose)` — 发送目标 pose
- `send_target_stamped(frame_id, pose)` / `send_target_stamped(pose)` — 发送带坐标系的目标 pose
- `send_joint_positions(positions)` — 发送关节位置（MoveJ 模式）
- `check_arrival(pose_threshold, orient_threshold)` — 检查到达状态

**GripperHandler（夹爪）**

- `send_joint_positions(position)` — 发送夹爪关节位置命令
- `send_target_command(target_value)` — 发送开关命令（0 = 关闭，1 = 打开）
- `check_arrival(current_position, threshold)` — 检查到达状态
- `get_target_position()` — 获取目标位置

控制器名称（`hand_controller` 或 `gripper_controller`）在 `connect()` 时自动检测，无需手动配置。

### ROS2RobotInterfaceConfig

配置数据类，用于设置上面的接口参数。

### 异常

- `ROS2NotConnectedError` — 接口未连接时调用
- `ROS2AlreadyConnectedError` — 已连接时再次调用 `connect()`

## 依赖

- Python >= 3.10
- ROS 2（在 Humble 及之后的版本上测试过）
- rclpy
- sensor-msgs
- geometry-msgs
- std-msgs
- numpy

## 开发

本地开发时以可编辑方式安装：

```bash
cd ros2_robot_interface
pip install -e .
```

## 许可证

Apache-2.0

# ROS2 Robot Interface

[中文](README_CN.md)

A standalone Python package for communicating with ROS 2 robots through topics. This package is independent of LeRobot and can be used in any ROS 2 environment.

## Features

- Subscribe to joint states and end-effector poses
- Publish target end-effector poses and joint commands
- Parameterized MoveJ / MoveL / MoveC actions (velocity, acceleration, and jerk may be omitted; the controller fills defaults)
- Control grippers and hands
- Classify body, head, and arm joints from controller parameters
- Thread-safe data access, with configurable timeouts

## Installation

### From Source (Development)

```bash
# Activate the workspace environment created by ./init.sh env
# (conda name / venv comes from the workspace .fa-env.toml)
cd ~/libraries/ros2_robot_interface/
pip install -e .   # this directory has pyproject.toml; run after ROS env is sourced
```

## Usage

### Basic Example

```python
from ros2_robot_interface import ROS2RobotInterface, ROS2RobotInterfaceConfig
from geometry_msgs.msg import Pose

# Create configuration
config = ROS2RobotInterfaceConfig(
    joint_states_topic="/joint_states",
    end_effector_pose_topic="/left_current_pose",
    end_effector_target_topic="/left_target",
    joint_names=["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
)

# Create and connect interface
interface = ROS2RobotInterface(config)
interface.connect()

# Get joint state
joint_state = interface.get_joint_state()
if joint_state:
    print(f"Joint positions: {joint_state['positions']}")

# Get end-effector pose (returns None if not connected)
pose = interface.left_arm_handler.get_pose()
if pose:
    print(f"End-effector position: ({pose.position.x}, {pose.position.y}, {pose.position.z})")
else:
    print("Interface not connected or pose not available")

# Send target pose
target_pose = Pose()
target_pose.position.x = 0.5
target_pose.position.y = 0.0
target_pose.position.z = 0.3
target_pose.orientation.w = 1.0
interface.left_arm_handler.send_target(target_pose)

# Control gripper. 0.5 is an opening target, not a 50% scale.
interface.left_gripper_handler.send_joint_positions(0.5)

# Disconnect
interface.disconnect()
```

### Center of Mass

`ROS2RobotInterface` can compute the robot center of mass from cached `/robot_description` and `/joint_states` when Pinocchio Python is available in the current environment.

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

### Configuration Options

```python
from ros2_robot_interface import ROS2RobotInterfaceConfig, ControlType

config = ROS2RobotInterfaceConfig(
    # ROS 2 topics
    joint_states_topic="/joint_states",
    end_effector_pose_topic="/left_current_pose",
    end_effector_target_topic="/left_target",

    # Joint names
    joint_names=["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"],

    # Gripper configuration
    gripper_enabled=True,
    gripper_joint_name="gripper_joint",
    gripper_command_topic="gripper_joint/position_command",
    gripper_min_position=0.0,
    gripper_max_position=1.0,

    # Control parameters
    control_type=ControlType.CARTESIAN_POSE,

    # Safety limits
    max_linear_velocity=0.1,  # m/s
    max_angular_velocity=0.5,  # rad/s

    # Timeout settings (0 = disabled)
    joint_state_timeout=0.0,  # seconds
    end_effector_pose_timeout=0.0,  # seconds

    # ROS 2 namespace
    namespace=""
)
```

## Joint Classification

`connect()` reads `body_joints`, `head_joints`, `left_joints`, and `right_joints` from the controller that owns that part. A non-empty list is exhaustive for that category: name matching does not add joints to it. A joint whose name still looks like the category, but is not in the list, is excluded. When the same joint appears in more than one list, the later list wins.

List order is not message order. Message order is the relative order of those members in the controller parameter `joints`. Category-list entries that are not in `joints` are ignored.

- WBC: the four lists and `joints` all come from `ocs2_wbc_controller`. `send_dual_arm_joint_positions()` publishes the full `joints` order to `/ocs2_wbc_controller/target_joint_position`. Joints named in the lists use the supplied targets; the rest hold their current angles. `send_body_joint_positions()` and `send_head_joint_positions()` still forward the caller array as-is. Its length must equal the number of that category's members in `joints`.
- Standalone `body_joint_controller` / `head_joint_controller`: a non-empty list is that category. With no list, that controller's own `joints` parameter is the whole category.
- When no lists are configured, joints are classified with the same name rule as the controller: a name starting with `body`, or equal to `lift_joint`, or starting with `leg_`, is body; a name starting with `head` is head; a `left_` / `right_` prefix selects the arm. At startup the controller also fills empty category lists with this rule.

`get_joint_state(categorized=True)` and `check_arrive(part='body'|'head')` use the same members and the same order.

## API Reference

The detailed reference is in [API_REFERENCE.md](API_REFERENCE.md) (Chinese). It covers each part (arm, gripper, head, body), every function's behavior, arguments, and return value, plus examples and summary tables.

### Quick Reference

#### ROS2RobotInterface

**Connection and discovery**

- `connect()` / `disconnect()` — connect to or disconnect from ROS 2
- `list_nodes()` — list running ROS 2 nodes
- `get_joint_state(categorized=False)` — read joint state

**FSM / mode**

- `send_fsm_command(command)` — switch the FSM state
- `send_mode_command(command)` — publish a WBC or base mode on `/mode_command`
- `wait_until_mode_commands_applied(commands, ...)` — confirm a set of modes against `/ocs2_wbc_controller/current_state`

**Wrench / compliance**

- `get_original_wrench(side)` — cached raw left or right FT wrench
- `get_filtered_wrench(side)` — cached filtered FT wrench (usually available in COMPLIANCE)
- `call_compliance_zero_wrench()` — request a zero-wrench calibration; does not wait for `zero_cal_done`
- `enter_compliance()` — enter the COMPLIANCE FSM, passing through HOLD automatically
- `set_compliance_force(task_selection, force_setpoint, force_xmax_lin=None, force_xmax_ang=None)` — write the 6-D task selection and force setpoint, with optional linear and angular soft limits in meters and radians

**Motion**

- `send_coordinated_joint_positions(...)` — send arm, body, and head joints together (MOVEJ by default)
- `send_head_joint_positions(positions)` / `send_body_joint_positions(positions)` — head or body joints
- `send_dual_arm_target_stamped(left_pose, right_pose, frame_id)` — dual-arm Cartesian target
- `execute_joint_trajectory_action(...)` / `execute_dual_arm_movej_action(...)` — parameterized MoveJ. Omitted `max_velocity`, `max_acceleration`, and `max_jerk` are filled from the controller `movej_max_*` parameters (defaults 2.0 / 4.0 / 20.0)
- `execute_movel_action(...)` / `execute_movec_action_*` — parameterized MoveL / MoveC. Omitted Cartesian `max_*` values fall back to `cartesian_defaults.*`

**Arrival**

- `check_arrive(part, ...)` / `wait_until_arrive(...)` — check or wait by part. Arms use Cartesian pose; head and body use the cached joint target
- `wait_until_joint_arrive(...)` — wait for an explicit joint target (`left`, `right`, `body`, or `head`). Partial indexes and angular distance are supported, which fits MoveJ

#### Properties

- `is_connected` — whether the interface is connected
- `left_arm_handler` / `right_arm_handler` — `ArmHandler` instances. The right handler exists in dual-arm mode
- `left_gripper_handler` / `right_gripper_handler` — `GripperHandler` instances. The right handler exists in dual-arm mode

#### Handler Methods

**ArmHandler**

- `get_pose()` — current pose
- `get_target_pose()` — target pose
- `send_target(pose)` — send a target pose
- `send_target_stamped(frame_id, pose)` / `send_target_stamped(pose)` — send a target pose with a frame
- `send_joint_positions(positions)` — send joint positions in MoveJ
- `check_arrival(pose_threshold, orient_threshold)` — check arrival

**GripperHandler**

- `send_joint_positions(position)` — position command
- `send_target_command(target_value)` — open/close command (`0` closes, `1` opens)
- `check_arrival(current_position, threshold)` — check arrival
- `get_target_position()` — last target position

`hand_controller` or `gripper_controller` is detected during `connect()`. It does not need to be configured by hand.

### ROS2RobotInterfaceConfig

Dataclass for the interface settings shown above.

### Exceptions

- `ROS2NotConnectedError` — a call was made while the interface is disconnected
- `ROS2AlreadyConnectedError` — `connect()` was called while already connected

## Requirements

- Python >= 3.10
- ROS 2 (tested with Humble and later)
- rclpy
- sensor-msgs
- geometry-msgs
- std-msgs
- numpy

## Development

For local development, install in editable mode:

```bash
cd ros2_robot_interface
pip install -e .
```

## License

Apache-2.0

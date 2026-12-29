"""
ROS 2 Robot Interface

Interface class for communicating with ROS 2 robots through topics.
This is a standalone implementation independent of LeRobot.
"""

import logging
import threading
import time
from typing import TYPE_CHECKING, Any, Dict, List, Optional, Sequence
from geometry_msgs.msg import Pose, PoseStamped, WrenchStamped
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.client import Client
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.subscription import Subscription
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Int32, String
import tf2_ros
from arms_ros2_control_msgs.msg import WbcCapability, WbcCurrentState
from .config import ROS2RobotInterfaceConfig
from .handler import ArmHandler, GripperHandler, HandTactileHandler
from .utils.discovery import list_nodes as _list_nodes, list_node_parameters as _list_node_parameters, set_node_parameters as _set_node_parameters
from .utils.joint_history import JointStateHistory
from .interface.arrival import ArrivalMixin
from .interface.body_head import BodyHeadMixin
from .interface.compliance import ComplianceMixin
from .interface.connection import ConnectionMixin
# Compatibility imports retained after the interface module split.
from .interface.clock_watch import (
    CLOCK_REGRESSION_THRESHOLD_SEC,
    _ClockWatchTfBuffer,
    note_stamp_regression,
)
from .interface.fsm_mode import FsmModeMixin
from .interface.joint_categories import JointCategoryMixin
from .interface.joint_commands import JointCommandMixin
from .interface.motion_actions import MotionActionMixin
from .interface.navigation import NavigationMixin
from .interface.transforms import TransformMixin
if TYPE_CHECKING:
    from .dynamics.com_estimator import ComEstimate, ComEstimator

logger = logging.getLogger(__name__)


class ROS2RobotInterface(
    ConnectionMixin,
    MotionActionMixin,
    ComplianceMixin,
    JointCommandMixin,
    BodyHeadMixin,
    ArrivalMixin,
    NavigationMixin,
    TransformMixin,
    FsmModeMixin,
    JointCategoryMixin,
):
    """Interface for communicating with ROS 2 robots."""

    BODY_MODE_TO_STATE: Dict[str, int] = {
        "BODY_FREE": WbcCurrentState.BODY_FREE,
        "BODY_RELATIVE": WbcCurrentState.BODY_VERTICAL,
        "BODY_VERTICAL": WbcCurrentState.BODY_VERTICAL,  # backward-compatible alias
        "BODY_TRACKING": WbcCurrentState.BODY_TRACKING,
        "BODY_LOCK": WbcCurrentState.BODY_LOCKED,
        "BODY_CUSTOM_LOCK": WbcCurrentState.BODY_CUSTOM_LOCKED,
    }
    BODY_MODE_TO_COMMAND: Dict[str, str] = {
        "BODY_FREE": "BODY_FREE",
        "BODY_RELATIVE": "BODY_RELATIVE",
        "BODY_VERTICAL": "BODY_RELATIVE",  # backward-compatible alias
        "BODY_TRACKING": "BODY_TRACKING",
        "BODY_LOCK": "BODY_LOCK",
        "BODY_CUSTOM_LOCK": "BODY_CUSTOM_LOCK",
    }
    BASE_MODE_TO_STATE: Dict[str, int] = {
        "BASE_LOCK": WbcCurrentState.BASE_LOCKED,
        "BASE_UNLOCK": WbcCurrentState.BASE_UNLOCKED,
        "BASE_TRACK": WbcCurrentState.BASE_TRACKING,
    }
    BASE_MODE_TO_COMMAND: Dict[str, str] = {
        "BASE_LOCK": "BASE_LOCK",
        "BASE_UNLOCK": "BASE_UNLOCK",
        "BASE_TRACK": "BASE_TRACK",
    }
    # /mode_command 字符串 → (WbcCurrentState 字段名, 期望常量值)
    # BODY_* 由 BODY_MODE_TO_STATE 派生，避免双份维护
    MODE_COMMAND_TO_WBC_EXPECT: Dict[str, tuple[str, int]] = {
        **{k: ("body_state", v) for k, v in BODY_MODE_TO_STATE.items()},
        **{k: ("base_state", v) for k, v in BASE_MODE_TO_STATE.items()},
        "ARMS_COUPLED": ("bimanual_state", WbcCurrentState.BIMANUAL_COUPLED),
        "ARMS_INDEPENDENT": ("bimanual_state", WbcCurrentState.BIMANUAL_INDEPENDENT),
        "HEAD_DISABLE": ("head_state", WbcCurrentState.HEAD_DISABLED),
        "HEAD_TRACKING": ("head_state", WbcCurrentState.HEAD_TRACKING),
        "HEAD_GAZE": ("head_state", WbcCurrentState.HEAD_GAZE),
        "HEAD_FORWARD": ("head_state", WbcCurrentState.HEAD_FORWARD),
        "LEFT_ARM_ENABLE": ("left_arm_state", WbcCurrentState.ARM_ENABLED),
        "LEFT_ARM_DISABLE": ("left_arm_state", WbcCurrentState.ARM_DISABLED),
        "RIGHT_ARM_ENABLE": ("right_arm_state", WbcCurrentState.ARM_ENABLED),
        "RIGHT_ARM_DISABLE": ("right_arm_state", WbcCurrentState.ARM_DISABLED),
        "HOME_JOINT_ON": ("home_joint_reference_enabled", 1),
        "HOME_JOINT_OFF": ("home_joint_reference_enabled", 0),
    }
    MODE_SWITCH_SETTLE_TIME_SEC: float = 0.1
    
    def __init__(self, config: ROS2RobotInterfaceConfig):
        self.config = config
        self.robot_node: Node | None = None
        self.executor: SingleThreadedExecutor | None = None
        self.executor_thread: threading.Thread | None = None
        # Set while tearing down so the spin thread treats faults as expected.
        self._disconnecting = False
        
        self.joint_state_sub: Subscription | None = None
        self.fsm_state_sub: Subscription | None = None
        self.robot_description_sub: Subscription | None = None
        self.body_current_target_sub: Subscription | None = None
        self.body_current_pose_sub: Subscription | None = None
        self.body_current_target_pose_sub: Subscription | None = None
        self.head_current_pose_sub: Subscription | None = None
        self.head_current_target_pose_sub: Subscription | None = None
        self.base_current_target_pose_sub: Subscription | None = None
        self.wbc_state_sub: Subscription | None = None
        self.wbc_capability_sub: Subscription | None = None
        self.left_ft_wrench_sub: Subscription | None = None
        self.right_ft_wrench_sub: Subscription | None = None
        self._latest_wrench_left: Dict[str, Any] | None = None
        self._latest_wrench_right: Dict[str, Any] | None = None
        self.left_ft_wrench_filtered_sub: Subscription | None = None
        self.right_ft_wrench_filtered_sub: Subscription | None = None
        self._latest_wrench_filtered_left: Dict[str, Any] | None = None
        self._latest_wrench_filtered_right: Dict[str, Any] | None = None
        self.compliance_zero_wrench_client: Client | None = None
        self.target_path_pub: Publisher | None = None
        self.execute_path_client: Client | None = None
        self.left_circle_client: Client | None = None
        self.right_circle_client: Client | None = None
        self.body_joint_trajectory_action_client: ActionClient | None = None
        self.joint_trajectory_action_client: ActionClient | None = None
        self.compliance_path_action_client: ActionClient | None = None
        self._path_lock = threading.Lock()
        self._path_submit = {side: threading.Lock() for side in ("left", "right")}
        self._path_active = {}
        self._path_pending = {}
        self.movel_action_client: ActionClient | None = None
        self.movec_action_client: ActionClient | None = None
        self.waist_lifting_pose_action_client: ActionClient | None = None
        self.dual_target_stamped_pub: Publisher | None = None
        self.body_target_relative_pub: Publisher | None = None
        self.body_target_pub: Publisher | None = None
        self.body_target_stamped_pub: Publisher | None = None
        self.body_target_twist_pub: Publisher | None = None
        self.body_target_twist_stamped_pub: Publisher | None = None
        self.head_target_relative_pub: Publisher | None = None
        self.head_target_pub: Publisher | None = None
        self.head_target_stamped_pub: Publisher | None = None
        self.head_target_twist_pub: Publisher | None = None
        self.head_target_twist_stamped_pub: Publisher | None = None
        self.base_target_pub: Publisher | None = None
        self.base_target_stamped_pub: Publisher | None = None
        self.fsm_command_pub: Publisher | None = None
        self.mode_command_pub: Publisher | None = None
        self.head_joint_controller_pub: Publisher | None = None
        self.body_joint_controller_pub: Publisher | None = None
        self.head_joint_trajectory_pub: Publisher | None = None
        self.body_joint_trajectory_pub: Publisher | None = None
        self.left_hand_joint_controller_pub: Publisher | None = None
        self.right_hand_joint_controller_pub: Publisher | None = None
        self.arm_trajectory_pub: Publisher | None = None  # Unified trajectory publisher for both arms
        self.unified_arm_joint_controller_pub: Publisher | None = None  # Unified joint position publisher for both arms

        self.waist_lifting_pose_relative_pub: Publisher | None = None
        self.waist_lifting_pose_absolute_pub: Publisher | None = None
        self.waist_lifting_command_pub: Publisher | None = None
        self.waist_turning_command_pub: Publisher | None = None
        self.waist_phi_command_pub: Publisher | None = None
        # None until a controller actually declares waist_lifting_enabled.
        self._waist_lifting_enabled: bool | None = None
        self._waist_lifting_node: str | None = None

        self.latest_joint_state: Dict[str, Any] | None = None
        self.latest_categorized_joint_state: Dict[str, Any] | None = None  # Cached categorized state
        self._joint_history = JointStateHistory()
        
        # FSM state tracking
        self._current_fsm_state: int = 2  # Default to HOLD
        self._auto_switch_fsm_before_control: bool = bool(self.config.auto_switch_fsm_before_control)
        self._defer_individual_joint_fsm_switch: bool = False
        self.is_wbc: bool = False
        # WBC unified joint topic capabilities discovered from ROS graph.
        # Some deployments expose body/head as dedicated sub-topics, and we use
        # this to decide whether body/head should go via WBC unified path or
        # fallback split publishers.
        self._wbc_has_body_joint_topic: bool = False
        self._wbc_has_head_joint_topic: bool = False
        self._joint_category_of: Dict[str, str] = {}
        self._exhaustive_categories: set[str] = set()
        self._controller_joint_order: List[str] = []
        self._category_joint_order: Dict[str, List[str]] = {}
        self._category_order_hints: Dict[str, List[str]] = {}
        self._excluded_joint_warnings: set[str] = set()
        
        # Robot description tracking
        self.latest_robot_description: Optional[str] = None
        self._robot_description_received = False
        self._com_estimator: Optional["ComEstimator"] = None
        self._com_estimator_urdf: Optional[str] = None
        self._connected = False
        # Set on the first joint-state / robot-description message; connect()
        # optionally waits on it instead of a fixed sleep.
        self._ready_event = threading.Event()
        # Async controller-parameter read state (sync_controller_params=False).
        self._category_params_event = threading.Event()
        self._category_params_event.set()
        self._category_params_thread: threading.Thread | None = None
        
        self.last_joint_state_time = 0.0
        
        self._had_joint_state = False
        
        self.head_target_positions: Optional[List[float]] = None
        self.body_target_positions: Optional[List[float]] = None
        self.body_current_target: Optional[List[float]] = None
        self.body_current_pose: Optional[Pose] = None
        self.body_current_pose_frame_id: Optional[str] = None
        self.body_current_target_pose: Optional[Pose] = None
        self.body_current_target_pose_frame_id: Optional[str] = None
        self.head_current_pose: Optional[Pose] = None
        self.head_current_pose_frame_id: Optional[str] = None
        self.head_current_target_pose: Optional[Pose] = None
        self.head_current_target_pose_frame_id: Optional[str] = None
        self.base_current_target_pose: Optional[Pose] = None
        self.base_current_target_pose_frame_id: Optional[str] = None
        self.wbc_state: Optional[WbcCurrentState] = None
        self.wbc_capability: Optional[WbcCapability] = None
        
        self.tf_buffer: Optional[tf2_ros.Buffer] = None
        self.tf_listener: Optional[tf2_ros.TransformListener] = None
        # Last message stamp seen (sim clock watchdog for simulator restarts).
        self._last_header_stamp: Optional[float] = None
        self._tf_reset_count: int = 0
        # Wall-clock time of the last TF message received (liveness signal).
        self.tf_last_msg_time: float = 0.0
        # Per child-frame wall-clock times: shared /tf graphs (multiple robots in
        # the root namespace) must not make one robot look alive because another
        # robot keeps publishing transforms.
        self.tf_frame_last_time: Dict[str, float] = {}
        
        # Arm handlers
        self.left_arm_handler: Optional[ArmHandler] = None
        self.right_arm_handler: Optional[ArmHandler] = None
        
        # Gripper handlers
        self.left_gripper_handler: Optional[GripperHandler] = None
        self.right_gripper_handler: Optional[GripperHandler] = None

        # Hand tactile handlers（灵巧手五指触觉，仅当检测到触觉话题时创建）
        self.left_hand_tactile_handler: Optional[HandTactileHandler] = None
        self.right_hand_tactile_handler: Optional[HandTactileHandler] = None

        # Nav2 navigation state（软依赖，connect() 时自动检测）
        self._nav_enabled: bool = False
        self._nav_action_client: Any = None   # rclpy.action.ActionClient 或 None
        self._nav_goal_future: Any = None      # send_goal_async future
        self._nav_goal_handle: Any = None      # GoalHandle
        self._nav_result_future: Any = None    # get_result_async future

    @property
    def is_connected(self) -> bool:
        return self._connected and self.robot_node is not None

    @staticmethod
    def _controller_node_from_topic(topic: str | None) -> str:
        if not isinstance(topic, str):
            return ""
        t = topic.strip()
        if not t:
            return ""
        suffix = "/target_joint_position"
        if t.endswith(suffix):
            node = t[: -len(suffix)]
            return node if node else ""
        # WBC 分通道，如 /ocs2_wbc_controller/target_joint_position/body
        sub_channel = "/target_joint_position/"
        if sub_channel in t:
            node = t.split(sub_channel, 1)[0]
            return node if node else ""
        i = t.rfind("/")
        if i <= 0:
            return ""
        return t[:i]

    @property
    def body_controller(self) -> str:
        node = self._controller_node_from_topic(self.config.body_joint_controller_topic)
        if node:
            return node

        if self.is_wbc and (
            self._wbc_has_body_joint_topic or self.config.unified_arm_joint_controller_topic
        ):
            return self.arm_controller
        return ""

    @property
    def arm_controller(self) -> str:
        for topic in (
            self.config.unified_arm_joint_controller_topic,
            self.config.left_arm_joint_controller_topic,
        ):
            n = self._controller_node_from_topic(topic)
            if n:
                return n
        return ""

    def _graph_node(self) -> Node | None:
        # None asks discovery to create a temporary node. The interface node is
        # reused as soon as it exists (even before _connected flips True), so
        # connect()/nav2 detection does not create extra DDS participants.
        return self.robot_node

    def list_nodes(self, include_hidden_nodes: bool = False) -> List[Dict[str, str]]:
        return _list_nodes(node=self._graph_node(), include_hidden_nodes=include_hidden_nodes)
    
    def list_node_parameters(self, full_node_name: str) -> List[Dict[str, Any]]:
        """查询指定节点的可动态配置参数。详见 utils.discovery.list_node_parameters() 的文档。"""
        return _list_node_parameters(
            full_node_name=full_node_name,
            node=self._graph_node(),
        )
    
    def set_node_parameters(
        self,
        full_node_name: str,
        parameters: Dict[str, Any]
    ) -> bool:
        """设置指定节点的参数值。详见 utils.discovery.set_node_parameters() 的文档。"""
        ok = _set_node_parameters(
            full_node_name=full_node_name,
            parameters=parameters,
            node=self._graph_node(),
            namespace="",
        )
        if ok and "waist_lifting_enabled" in parameters:
            self._waist_lifting_enabled = bool(parameters["waist_lifting_enabled"])
            self._waist_lifting_node = full_node_name
        return ok
    
    def _fsm_state_callback(self, msg: Int32) -> None:
        """Callback for FSM state topic (/fsm_state)."""
        try:
            state_code = int(msg.data)
            valid_state_codes = {1, 2, 3, 4, 5}
            if state_code not in valid_state_codes:
                logger.debug(f"Ignored unknown FSM state code from /fsm_state: {state_code}")
                return

            self._current_fsm_state = state_code
            logger.debug(f"FSM state received (code={state_code})")
        except Exception as e:
            logger.error(f"Error in FSM state callback: {e}", exc_info=True)
    
    def _robot_description_callback(self, msg: String) -> None:
        """Callback for robot description (URDF) messages."""
        try:
            self.latest_robot_description = msg.data
            self._robot_description_received = True
            self._ready_event.set()
            logger.debug(f"Robot description received (length: {len(msg.data) if msg.data else 0})")
        except Exception as e:
            logger.error(f"Error in robot description callback: {e}", exc_info=True)
    
    def _body_current_target_callback(self, msg: Float64MultiArray) -> None:
        """Callback for body current target joint messages."""
        try:
            self.body_current_target = list(msg.data) if msg.data else None
            logger.debug(f"Body current target updated: {self.body_current_target}")
        except Exception as e:
            logger.error(f"Error in body current target callback: {e}", exc_info=True)

    def _body_current_pose_callback(self, msg: PoseStamped) -> None:
        """Callback for body current cartesian pose messages."""
        try:
            self.body_current_pose = msg.pose
            self.body_current_pose_frame_id = msg.header.frame_id or None
        except Exception as e:
            logger.error(f"Error in body current pose callback: {e}", exc_info=True)

    def _body_current_target_pose_callback(self, msg: PoseStamped) -> None:
        """Callback for body target cartesian pose messages."""
        try:
            self.body_current_target_pose = msg.pose
            self.body_current_target_pose_frame_id = msg.header.frame_id or None
        except Exception as e:
            logger.error(f"Error in body current target pose callback: {e}", exc_info=True)

    def _head_current_pose_callback(self, msg: PoseStamped) -> None:
        """Callback for head current cartesian pose messages."""
        try:
            self.head_current_pose = msg.pose
            self.head_current_pose_frame_id = msg.header.frame_id or None
        except Exception as e:
            logger.error(f"Error in head current pose callback: {e}", exc_info=True)

    def _head_current_target_pose_callback(self, msg: PoseStamped) -> None:
        """Callback for head target cartesian pose messages."""
        try:
            self.head_current_target_pose = msg.pose
            self.head_current_target_pose_frame_id = msg.header.frame_id or None
        except Exception as e:
            logger.error(f"Error in head current target pose callback: {e}", exc_info=True)

    def _base_current_target_pose_callback(self, msg: PoseStamped) -> None:
        """Callback for base target cartesian pose messages."""
        try:
            self.base_current_target_pose = msg.pose
            self.base_current_target_pose_frame_id = msg.header.frame_id or None
        except Exception as e:
            logger.error(f"Error in base current target pose callback: {e}", exc_info=True)

    def _wbc_state_callback(self, msg: WbcCurrentState) -> None:
        """Callback for /ocs2_wbc_controller/current_state."""
        try:
            self.wbc_state = msg
        except Exception as e:
            logger.error(f"Error in WBC state callback: {e}", exc_info=True)

    def _wbc_capability_callback(self, msg: WbcCapability) -> None:
        """Callback for /ocs2_wbc_controller/wbc_capabilities."""
        try:
            self.wbc_capability = msg
        except Exception as e:
            logger.error(f"Error in WBC capability callback: {e}", exc_info=True)

    @staticmethod
    def _wrench_stamped_to_dict(msg: WrenchStamped) -> Dict[str, Any]:
        stamp = msg.header.stamp
        return {
            "force": [msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z],
            "torque": [msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z],
            "frame_id": msg.header.frame_id,
            "stamp": stamp.sec + stamp.nanosec / 1e9,
        }

    def _left_ft_wrench_callback(self, msg: WrenchStamped) -> None:
        """Callback for left FT WrenchStamped."""
        try:
            self._latest_wrench_left = self._wrench_stamped_to_dict(msg)
        except Exception as e:
            logger.error(f"Error in left FT wrench callback: {e}", exc_info=True)

    def _right_ft_wrench_callback(self, msg: WrenchStamped) -> None:
        """Callback for right FT WrenchStamped."""
        try:
            self._latest_wrench_right = self._wrench_stamped_to_dict(msg)
        except Exception as e:
            logger.error(f"Error in right FT wrench callback: {e}", exc_info=True)

    def _left_ft_wrench_filtered_callback(self, msg: WrenchStamped) -> None:
        """Callback for left FT filtered WrenchStamped."""
        try:
            self._latest_wrench_filtered_left = self._wrench_stamped_to_dict(msg)
        except Exception as e:
            logger.error(f"Error in left FT filtered wrench callback: {e}", exc_info=True)

    def _right_ft_wrench_filtered_callback(self, msg: WrenchStamped) -> None:
        """Callback for right FT filtered WrenchStamped."""
        try:
            self._latest_wrench_filtered_right = self._wrench_stamped_to_dict(msg)
        except Exception as e:
            logger.error(f"Error in right FT filtered wrench callback: {e}", exc_info=True)

    def _joint_state_callback(self, msg: JointState) -> None:
        """Callback for joint state messages."""
        current_time = time.time()
        was_recovering = False
        
        if not self._had_joint_state:
            was_recovering = True
        elif self.latest_joint_state is None:
            was_recovering = True
        elif self.config.joint_state_timeout > 0:
            time_since_last = current_time - self.last_joint_state_time
            if time_since_last > self.config.joint_state_timeout:
                was_recovering = True
        
        if msg.header.stamp.sec > 0 or msg.header.stamp.nanosec > 0:
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            msg_timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        else:
            stamp_ns = 0
            msg_timestamp = current_time
            logger.debug("JointState message has invalid timestamp, using system time as fallback")
        
        self._joint_history.record(msg.name, msg.position, stamp_ns=stamp_ns)

        # Store raw joint state (quick operation)
        self.latest_joint_state = {
            "names": list(msg.name),
            "positions": list(msg.position),
            "velocities": list(msg.velocity),
            "efforts": list(msg.effort),
            "timestamp": msg_timestamp,
            "stamp_ns": stamp_ns,
        }
        self.last_joint_state_time = current_time
        self._had_joint_state = True
        self._ready_event.set()

        # Simulator restarts reset sim time; tf2 would then reject every TF
        # message as "from the past" and spam TF_OLD_DATA. Rebuild on a jump.
        self._watch_clock_regression(msg)
        
        # If we were disconnected due to timeout, restore connection when new data arrives
        if not self._connected and self.robot_node is not None:
            self._connected = True
            logger.info("Joint state data recovered - connection restored")
        
        # Update gripper position history OUTSIDE lock to avoid blocking
        self._update_gripper_position_history_from_joint_state(msg.name, msg.position)
        
        # Categorize joints OUTSIDE lock to avoid blocking (this is expensive)
        # Cache the result for get_joint_state(categorized=True)
        try:
            categorized = self._categorize_joints(
                msg.name,
                msg.position,
                msg.velocity,
                msg.effort
            )
            categorized['timestamp'] = msg_timestamp
            
            # Update cached categorized state (quick operation)
            self.latest_categorized_joint_state = categorized
        except Exception as e:
            logger.debug(f"Error categorizing joints: {e}")
        
        if was_recovering:
            logger.info("Joint state data recovery: Started receiving joint state messages again")
    
    def _update_gripper_position_history_from_joint_state(self, joint_names: List[str], positions: List[float]) -> None:
        is_dual_arm = self.config.right_end_effector_pose_topic is not None
        
        for i, name in enumerate(joint_names):
            name_lower = name.lower()
            is_gripper_or_hand = 'gripper' in name_lower or 'hand' in name_lower
            if is_gripper_or_hand and i < len(positions):
                gripper_position = positions[i]
                
                if is_dual_arm:
                    if name_lower.startswith('left_'):
                        if self.left_gripper_handler:
                            self.left_gripper_handler.update_position_history(gripper_position)
                    elif name_lower.startswith('right_'):
                        if self.right_gripper_handler:
                            self.right_gripper_handler.update_position_history(gripper_position)
                    else:
                        if self.left_gripper_handler:
                            self.left_gripper_handler.update_position_history(gripper_position)
                else:
                    if self.left_gripper_handler:
                        self.left_gripper_handler.update_position_history(gripper_position)
    
    def _get_joint_state_ref(self, categorized: bool = False) -> Dict[str, Any] | None:
        """Get latest joint-state cache by reference (no copy, internal use only)."""
        if not self.is_connected or self.latest_joint_state is None:
            return None
        
        # Check timeout if enabled
        if self.config.joint_state_timeout > 0:
            current_time = time.time()
            if (current_time - self.last_joint_state_time) > self.config.joint_state_timeout:
                # Set connected to False when timeout detected
                if self._connected:
                    logger.warning("Joint state data is stale - setting connected to False")
                    self._connected = False
                return None
        
        if not categorized:
            return self.latest_joint_state
        
        # Return cached categorized state (already computed in callback)
        if self.latest_categorized_joint_state is not None:
            return self.latest_categorized_joint_state
        
        # Fallback: categorize on demand if cache is not available
        # (should not happen in normal operation)
        logger.debug("Categorized joint state cache not available, categorizing on demand")
        categories = self._categorize_joints(
            self.latest_joint_state['names'],
            self.latest_joint_state['positions'],
            self.latest_joint_state['velocities'],
            self.latest_joint_state.get('efforts', [])
        )
        categories['timestamp'] = self.latest_joint_state.get('timestamp', 0.0)
        return categories

    def get_joint_state(self, categorized: bool = False) -> Dict[str, Any] | None:
        state_ref = self._get_joint_state_ref(categorized=categorized)
        if state_ref is None:
            return None
        # Keep public API defensive: return a copy to avoid external modifications.
        return state_ref.copy()
    
    def get_last_joint_state_time(self) -> Optional[float]:
        if not self.is_connected:
            return None
        
        return self.last_joint_state_time if self.last_joint_state_time > 0.0 else None

    def get_latest_joint_state_stamp_ns(self) -> int:
        """Return the latest valid ``JointState.header.stamp`` in nanoseconds (0 if unavailable)."""
        if not self.is_connected:
            return 0
        return self._joint_history.latest_stamp_ns

    def sample_joint_positions(
        self,
        query_stamp_ns: Optional[int] = None,
        joint_names: Optional[Sequence[str]] = None,
    ) -> Optional[Dict[str, float]]:
        """Sample merged/interpolated joint positions at ``query_stamp_ns`` (clamped to latest)."""
        if not self.is_connected or not self._joint_history.has_data:
            return None
        return self._joint_history.sample(query_stamp_ns, joint_names=joint_names)

    def get_body_current_target(self) -> Optional[List[float]]:
        """Get latest body current target."""
        if self.body_current_target is None:
            return None
        return list(self.body_current_target)

    def get_body_current_pose(self) -> Optional[Pose]:
        """Get latest body current cartesian pose (PoseStamped.pose)."""
        return self.body_current_pose

    def get_body_current_target_pose(self) -> Optional[Pose]:
        """Get latest body target cartesian pose (PoseStamped.pose)."""
        return self.body_current_target_pose

    def get_head_current_pose(self) -> Optional[Pose]:
        """Get latest head current cartesian pose (PoseStamped.pose)."""
        return self.head_current_pose

    def get_head_current_target_pose(self) -> Optional[Pose]:
        """Get latest head target cartesian pose (PoseStamped.pose)."""
        return self.head_current_target_pose

    def get_base_current_target_pose(self) -> Optional[Pose]:
        """Get latest base target cartesian pose (PoseStamped.pose)."""
        return self.base_current_target_pose

    def get_base_current_pose(self, frame_id: Optional[str] = None) -> Optional[Pose]:
        """Get current base pose in ``frame_id`` from TF (``base_marker_link_name``)."""
        target_frame = (
            frame_id
            or self.base_current_target_pose_frame_id
            or "world"
        ).strip() or "world"
        base_link = (
            getattr(self.config, "base_marker_link_name", None) or "base_footprint"
        ).strip() or "base_footprint"
        if target_frame == base_link:
            pose = Pose()
            pose.orientation.w = 1.0
            return pose
        tf = self.lookup_transform(target_frame, base_link)
        if tf is None:
            return None
        pose = Pose()
        pose.position.x = float(tf.transform.translation.x)
        pose.position.y = float(tf.transform.translation.y)
        pose.position.z = float(tf.transform.translation.z)
        pose.orientation.x = float(tf.transform.rotation.x)
        pose.orientation.y = float(tf.transform.rotation.y)
        pose.orientation.z = float(tf.transform.rotation.z)
        pose.orientation.w = float(tf.transform.rotation.w)
        return pose
    
    def get_robot_description(self) -> Optional[str]:
        return self.latest_robot_description
    
    def has_robot_description(self) -> bool:
        return self._robot_description_received

    def _latest_joint_positions_by_name(self) -> Dict[str, float]:
        """Return latest joint positions keyed by joint name."""
        if not self.latest_joint_state:
            return {}
        names = self.latest_joint_state.get("names") or []
        positions = self.latest_joint_state.get("positions") or []
        return {
            str(name): float(position)
            for name, position in zip(names, positions)
        }

    def get_center_of_mass(
        self,
        *,
        frame_id: str = "base_footprint",
        allow_missing_with_neutral: bool = False,
    ) -> Optional["ComEstimate"]:
        from .dynamics.com_estimator import ComEstimator

        if not self.latest_robot_description:
            logger.warning("Cannot compute CoM: /robot_description has not been received")
            return None

        joint_positions = self._latest_joint_positions_by_name()
        if not joint_positions:
            logger.warning("Cannot compute CoM: /joint_states has not been received")
            return None

        if (
            self._com_estimator is None
            or self._com_estimator_urdf != self.latest_robot_description
            or self._com_estimator.frame_id != frame_id
        ):
            self._com_estimator = ComEstimator(self.latest_robot_description, frame_id=frame_id)
            self._com_estimator_urdf = self.latest_robot_description

        return self._com_estimator.compute(
            joint_positions,
            allow_missing_with_neutral=allow_missing_with_neutral,
        )

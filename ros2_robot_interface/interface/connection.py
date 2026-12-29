"""ROS graph discovery, topic wiring, and teardown."""

import logging
import os
import threading
import time
from typing import List, NamedTuple, Optional
import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist, TwistStamped, WrenchStamped
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, Int32, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory
import tf2_ros
from arms_ros2_control_msgs.action import (
    CartesianTrajectory as CartesianTrajectoryAction,
    ExecuteLinear,
    JointTrajectory as JointTrajectoryAction,
    MovecUseIK,
    WaistLiftingPose,
)
from arms_ros2_control_msgs.msg import WbcCapability, WbcCurrentState
from arms_ros2_control_msgs.srv import ExecuteCircle
from ..utils.exceptions import ROS2AlreadyConnectedError, ROS2NotConnectedError
from ..handler import ArmHandler, ArmType, GripperHandler, GripperType, HandTactileHandler, HandType
from ..utils.discovery import (
    create_temp_node as _create_temp_node,
    destroy_temp_node as _destroy_temp_node,
    discover_actions as _discover_actions,
    discover_topics as _discover_topics,
)
from ..utils.topic_namespace import (
    apply_prefix_to_config_paths,
    relativize_config_topics_for_namespace,
    resolve_core_topic,
    resolve_scoped_or_global,
    resolve_service_name,
    robot_description_topic_for_prefix,
    scope_names,
    to_node_relative_topic,
)
from ..utils.rclpy_context import ensure_rclpy_context
from .auto_detect import detect_configuration
from .clock_watch import _ClockWatchTfBuffer

logger = logging.getLogger(__name__)


class _CoreTopics(NamedTuple):
    node_namespace: str
    fsm_state_topic: str
    fsm_command_topic: str
    mode_command_topic: str
    robot_description_topic: str

class ConnectionMixin:
    """ROS graph discovery, topic wiring, and teardown."""

    def _auto_detect_configuration(
        self, topic_names: List[str], action_names: Optional[List[str]] = None
    ) -> bool:
        """Auto-detect robot configuration from topics. Returns True if dual-arm detected."""
        result = detect_configuration(self.config, topic_names, action_names)
        self.is_wbc = result.is_wbc
        self._wbc_has_body_joint_topic = result.wbc_has_body_joint_topic
        self._wbc_has_head_joint_topic = result.wbc_has_head_joint_topic
        return result.is_dual_arm

    def connect(self, *, wait_ready_timeout: Optional[float] = None) -> None:
        """Connect to ROS 2 and create subscriptions/publishers.

        The interface node is the **only** DDS participant this method creates:
        it is created first, then used (through a temporary executor) for the
        bounded graph snapshot and the controller-parameter read. No temporary
        discovery node is created or destroyed.

        ``config.discovery_settle`` / ``config.discovery_timeout`` bound the
        graph snapshot (skipped entirely when ``config.prefetched_topics`` /
        ``prefetched_actions`` were supplied by a caller such as ros2-viser).
        ``wait_ready_timeout`` (default ``config.connect_ready_timeout``)
        optionally waits for the first ``/joint_states`` or
        ``/robot_description`` message. When
        ``config.sync_controller_params`` is False the parameter read happens
        in the background after the executor starts.
        """
        if self.is_connected:
            raise ROS2AlreadyConnectedError("ROS2RobotInterface already connected")

        self._ready_event.clear()
        startup_begin = time.perf_counter()
        discovery_seconds = None
        params_seconds = None
        boot_executor: Optional[SingleThreadedExecutor] = None
        try:
            ensure_rclpy_context()
            node_namespace = self.config.namespace if self.config.namespace else ""
            self._create_interface_node(node_namespace)

            # The interface node doubles as the discovery node: spin it with a
            # throw-away executor while settling the graph and reading params.
            boot_executor = SingleThreadedExecutor()
            boot_executor.add_node(self.robot_node)
            try:
                discovery_begin = time.perf_counter()
                is_dual_arm_detected, topic_prefix, topic_names_full = (
                    self._discover_and_configure(
                        node=self.robot_node, executor=boot_executor
                    )
                )
                discovery_seconds = time.perf_counter() - discovery_begin
                if self.config.sync_controller_params:
                    params_begin = time.perf_counter()
                    self._load_joint_category_config(
                        node=self.robot_node, executor=boot_executor
                    )
                    params_seconds = time.perf_counter() - params_begin
                core = self._resolve_core_topics(topic_prefix, topic_names_full)
            finally:
                if boot_executor is not None:
                    try:
                        boot_executor.remove_node(self.robot_node)
                    except Exception as exc:  # pragma: no cover - rclpy internal
                        logger.debug("Boot executor remove_node failed: %s", exc)
                    boot_executor.shutdown()
                    boot_executor = None

            logger.info(
                f"{'DUAL-ARM' if is_dual_arm_detected else 'SINGLE-ARM'} MODE DETECTED"
            )
            self._subscribe_core(core)
            self._create_body_head_io()
            self._create_action_clients()
            self._subscribe_wbc_and_force(topic_prefix, topic_names_full)
            self._create_handlers(is_dual_arm_detected, topic_prefix, topic_names_full, core)
            self._create_joint_publishers()
            self._start_executor()
            if not self.config.sync_controller_params:
                self._start_async_category_params()
            self._try_init_nav2()
            self._connected = True
            timeout = (
                self.config.connect_ready_timeout
                if wait_ready_timeout is None
                else float(wait_ready_timeout)
            )
            if timeout > 0.0 and not self._ready_event.wait(timeout):
                logger.debug(
                    "connect(): no /joint_states or /robot_description within %.2fs; "
                    "returning anyway",
                    timeout,
                )
            if os.environ.get("ROS2_INTERFACE_STARTUP_LOG"):
                logger.info(
                    "[startup] connect() total=%.3fs discovery=%s params=%s "
                    "participants=1 ready_timeout=%.2fs",
                    time.perf_counter() - startup_begin,
                    "n/a" if discovery_seconds is None else f"{discovery_seconds:.3f}s",
                    "async" if not self.config.sync_controller_params
                    else ("n/a" if params_seconds is None else f"{params_seconds:.3f}s"),
                    timeout,
                )
            logger.info("Connected to ROS 2 robot interface")
        except Exception as e:
            logger.error(f"Failed to connect to ROS 2 robot interface: {e}")
            if boot_executor is not None:
                try:
                    boot_executor.shutdown()
                except Exception:
                    pass
            self.disconnect()
            raise

    def _discover_and_configure(
        self,
        *,
        node: Optional[Node] = None,
        executor: Optional[SingleThreadedExecutor] = None,
        use_prefetched: bool = True,
    ) -> tuple[bool, str, list[str]]:
        # Re-discover an automatically selected address on reconnect, while
        # preserving an address explicitly changed by the caller.
        previous_auto = getattr(self, "_auto_joint_trajectory_action_name", None)
        if previous_auto is not None and self.config.joint_trajectory_action_name == previous_auto:
            self.config.joint_trajectory_action_name = None
        previous_cartesian_auto = getattr(self, "_auto_cartesian_trajectory_action_name", None)
        if previous_cartesian_auto is not None and self.config.cartesian_trajectory_action_name == previous_cartesian_auto:
            self.config.cartesian_trajectory_action_name = None
        previous_body_auto = getattr(self, "_auto_body_joint_trajectory_action_name", None)
        if previous_body_auto is not None and self.config.body_joint_trajectory_action_name == previous_body_auto:
            self.config.body_joint_trajectory_action_name = None
        explicit_body_action = self.config.body_joint_trajectory_action_name
        self._auto_body_joint_trajectory_action_name = None
        explicit_joint_action = self.config.joint_trajectory_action_name
        auto_joint_action = explicit_joint_action is None
        self._auto_joint_trajectory_action_name = None
        explicit_cartesian_action = self.config.cartesian_trajectory_action_name
        auto_cartesian_action = explicit_cartesian_action is None
        self._auto_cartesian_trajectory_action_name = None
        is_dual_arm_detected = False
        topic_prefix = self.config.topic_prefix or ""
        topic_names_full: list[str] = []
        action_names_full: list[str] = []
        try:
            prefetched_topics = self.config.prefetched_topics if use_prefetched else None
            prefetched_actions = self.config.prefetched_actions if use_prefetched else None
            if prefetched_topics is not None:
                topic_names_full = list(prefetched_topics)
            else:
                required = self._discovery_required_topics()
                topic_names_full = _discover_topics(
                    settle_s=self.config.discovery_settle,
                    deadline_s=self.config.discovery_timeout,
                    required=required,
                    node=node,
                    executor=executor,
                )
            if prefetched_actions is not None:
                action_names_full = list(prefetched_actions)
            else:
                try:
                    action_names_full = _discover_actions(
                        settle_s=self.config.discovery_settle,
                        deadline_s=self.config.discovery_timeout,
                        node=node,
                        executor=executor,
                    )
                except Exception as action_exc:
                    logger.warning(f"Failed to discover actions: {action_exc}")
                    action_names_full = []
            detect_topics = scope_names(topic_names_full, topic_prefix)
            detect_actions = scope_names(action_names_full, topic_prefix)
            if topic_prefix:
                logger.info(
                    f"Auto-detect scoped to topic_prefix={topic_prefix!r} "
                    f"({len(detect_topics)} topics, {len(detect_actions)} actions)"
                )
            is_dual_arm_detected = self._auto_detect_configuration(
                detect_topics, detect_actions
            )
            available_paths = set(topic_names_full) | set(action_names_full)
            apply_prefix_to_config_paths(self.config, topic_prefix, available_paths)
            if explicit_body_action is None:
                self._auto_body_joint_trajectory_action_name = self.config.body_joint_trajectory_action_name
            else:
                self.config.body_joint_trajectory_action_name = explicit_body_action
            if auto_joint_action:
                self._auto_joint_trajectory_action_name = self.config.joint_trajectory_action_name
            else:
                self.config.joint_trajectory_action_name = explicit_joint_action
            if auto_cartesian_action:
                self._auto_cartesian_trajectory_action_name = self.config.cartesian_trajectory_action_name
            else:
                self.config.cartesian_trajectory_action_name = explicit_cartesian_action
        except Exception as e:
            logger.warning(f"Failed to auto-detect configuration: {e}")
            is_dual_arm_detected = False
        return is_dual_arm_detected, topic_prefix, topic_names_full

    def _discovery_required_topics(self) -> tuple[str, ...]:
        """Topics that should exist before a connect() snapshot is considered ready.

        Only the joint-state topic is required: it is the interface's primary
        data source and every supported robot stack publishes it. The match is
        suffix-based, so ``/joint_states`` also accepts ``/{ns}/joint_states``.
        """
        joint_states = self.config.joint_states_topic or "/joint_states"
        if not joint_states.startswith("/"):
            joint_states = "/" + joint_states
        return (joint_states,)

    def refresh_detection(self) -> dict:
        """Re-run auto-detection against the live graph without reconnecting.

        Useful when the controller stack came up after the interface (the
        connect-time snapshot then misses WBC/action topics). Subscriptions are
        not rewired — callers should reconnect for that — but the detected
        mode flags, topic/action names and controller joint lists are refreshed.

        Returns a small summary dict (``is_wbc``, ``is_dual_arm``,
        ``topic_count``, ``action_count``).
        """
        if self.robot_node is None:
            raise ROS2NotConnectedError("ROS2RobotInterface is not connected")
        try:
            is_dual, _prefix, topics = self._discover_and_configure(
                node=self.robot_node, use_prefetched=False
            )
        except Exception as exc:
            logger.warning("refresh_detection() discovery failed: %s", exc)
            return {}
        self._load_joint_category_config(force_params=True)
        summary = {
            "is_wbc": bool(self.is_wbc),
            "is_dual_arm": bool(is_dual),
            "topic_count": len(topics),
        }
        logger.info(
            "refresh_detection(): is_wbc=%s is_dual_arm=%s topics=%d",
            summary["is_wbc"], summary["is_dual_arm"], summary["topic_count"],
        )
        return summary

    def _resolve_core_topics(self, topic_prefix: str, topic_names_full: list[str]) -> _CoreTopics:
        # When the interface lives in a robot namespace (multi-robot TF remap),
        # do NOT fall back to global /joint_states — that would mix robots or
        # miss /{ns}/joint_states entirely.
        node_namespace = self.config.namespace if self.config.namespace else ""
        allow_global_core = not bool(node_namespace)

        # Core topics: prefer prefixed names; global fallback only without namespace.
        self.config.joint_states_topic = resolve_core_topic(
            self.config.joint_states_topic or "/joint_states",
            topic_prefix,
            topic_names_full,
            allow_global_fallback=allow_global_core,
        )
        if (
            self.config.robot_description_topic
            and self.config.robot_description_topic != "/robot_description"
        ):
            robot_description_topic = self.config.robot_description_topic
        else:
            robot_description_topic = robot_description_topic_for_prefix(topic_prefix)
        self.config.robot_description_topic = robot_description_topic
        fsm_state_topic = resolve_core_topic(
            "/fsm_state", topic_prefix, topic_names_full,
            allow_global_fallback=allow_global_core,
        )
        fsm_command_topic = resolve_core_topic(
            "/fsm_command", topic_prefix, topic_names_full,
            allow_global_fallback=allow_global_core,
        )
        mode_command_topic = resolve_core_topic(
            "/mode_command", topic_prefix, topic_names_full,
            allow_global_fallback=allow_global_core,
        )

        # Node already in /{ns}: use relative names so subscriptions resolve to
        # /{ns}/joint_states (same pattern as /tf:=tf remapping). Absolute
        # /{ns}/foo still works, but relative avoids accidental global roots.
        if node_namespace:
            relativize_config_topics_for_namespace(self.config, node_namespace)
            fsm_state_topic = to_node_relative_topic(fsm_state_topic, node_namespace)
            fsm_command_topic = to_node_relative_topic(fsm_command_topic, node_namespace)
            mode_command_topic = to_node_relative_topic(mode_command_topic, node_namespace)
            robot_description_topic = self.config.robot_description_topic
        return _CoreTopics(
            node_namespace=node_namespace,
            fsm_state_topic=fsm_state_topic,
            fsm_command_topic=fsm_command_topic,
            mode_command_topic=mode_command_topic,
            robot_description_topic=robot_description_topic,
        )

    def _create_interface_node(self, node_namespace: str) -> None:
        """Create the interface node (the only DDS participant connect() owns).

        The name is resolved from config before auto-detection, so a dual-arm
        topology detected later cannot rename the node. Explicit
        ``config.node_name`` always wins; otherwise an explicitly configured
        right-arm endpoint keeps the historical ``_dual_arm`` suffix and
        everything else uses the neutral name.
        """
        if self.config.node_name:
            node_name = self.config.node_name
        elif self.config.right_end_effector_pose_topic is not None:
            node_name = "ros2_robot_interface_dual_arm"
        else:
            node_name = "ros2_robot_interface"

        # When the interface lives in a robot namespace, remap absolute /tf and
        # /tf_static to relative names so TransformListener reads
        # /{namespace}/tf instead of the global /tf tree (multi-robot stacks).
        node_cli_args = None
        if node_namespace:
            node_cli_args = [
                "--ros-args",
                "-r",
                "/tf:=tf",
                "-r",
                "/tf_static:=tf_static",
            ]
        self.robot_node = Node(
            node_name,
            namespace=node_namespace,
            cli_args=node_cli_args,
        )
        if node_namespace:
            ns = node_namespace.strip("/")
            logger.info(
                f"TF remapped into namespace '{node_namespace}' "
                f"(/tf -> /{ns}/tf); core topics are relative under that namespace"
            )

    def _subscribe_core(self, core: _CoreTopics) -> None:
        node_namespace = core.node_namespace
        fsm_state_topic = core.fsm_state_topic
        robot_description_topic = core.robot_description_topic
        # Prefer BEST_EFFORT so we match SensorDataQoS broadcasters; also
        # accepts RELIABLE publishers (common on some namespaced stacks).
        from rclpy.qos import (
            QoSProfile,
            DurabilityPolicy,
            HistoryPolicy,
            ReliabilityPolicy,
        )
        joint_state_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.joint_state_sub = self.robot_node.create_subscription(
            JointState,
            self.config.joint_states_topic,
            self._joint_state_callback,
            joint_state_qos,
        )
        js_fqn = (
            f"/{node_namespace.strip('/')}/{self.config.joint_states_topic.lstrip('/')}"
            if node_namespace and not self.config.joint_states_topic.startswith("/")
            else self.config.joint_states_topic
        )
        logger.info(
            f"✅ Subscribed to joint states as {self.config.joint_states_topic!r} "
            f"(effective {js_fqn})"
        )

        fsm_state_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST
        )
        self.fsm_state_sub = self.robot_node.create_subscription(
            Int32,
            fsm_state_topic,
            self._fsm_state_callback,
            fsm_state_qos
        )
        logger.info(f"✅ Subscribed to {fsm_state_topic} for actual FSM state tracking")

        robot_desc_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,  # Receive latched messages
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST
        )
        self.robot_description_sub = self.robot_node.create_subscription(
            String,
            robot_description_topic,
            self._robot_description_callback,
            robot_desc_qos
        )
        logger.info(f"✅ Subscribed to {robot_description_topic} for URDF tracking")

    def _create_body_head_io(self) -> None:
        if self.config.body_joint_current_target_topic:
            self.body_current_target_sub = self.robot_node.create_subscription(
                Float64MultiArray,
                self.config.body_joint_current_target_topic,
                self._body_current_target_callback,
                10
            )
            logger.info("✅ Subscribed to {} for body target tracking".format(self.config.body_joint_current_target_topic))

        if self.config.body_current_pose_topic:
            self.body_current_pose_sub = self.robot_node.create_subscription(
                PoseStamped,
                self.config.body_current_pose_topic,
                self._body_current_pose_callback,
                10
            )
            logger.info("✅ Subscribed to {} for body current pose tracking".format(self.config.body_current_pose_topic))

        if self.config.body_current_target_pose_topic:
            self.body_current_target_pose_sub = self.robot_node.create_subscription(
                PoseStamped,
                self.config.body_current_target_pose_topic,
                self._body_current_target_pose_callback,
                10
            )
            logger.info("✅ Subscribed to {} for body target pose tracking".format(self.config.body_current_target_pose_topic))

        if self.config.body_target_relative_topic:
            self.body_target_relative_pub = self.robot_node.create_publisher(
                TwistStamped, self.config.body_target_relative_topic, 10
            )
            logger.info(f"Created body target relative publisher: {self.config.body_target_relative_topic}")

        # WBC body/head cartesian targets (ATM BodyMarker / HeadMarker contract).
        # Defaults are set after topic relativization, so keep them node-relative
        # when the interface lives under a robot namespace.
        node_ns = self.config.namespace if self.config.namespace else ""
        if self.is_wbc and self.config.body_target_topic is None:
            self.config.body_target_topic = (
                to_node_relative_topic("/body_target", node_ns)
                if node_ns
                else "/body_target"
            )

        if self.config.body_target_topic:
            self.body_target_pub = self.robot_node.create_publisher(
                Pose, self.config.body_target_topic, 10
            )
            self.body_target_stamped_pub = self.robot_node.create_publisher(
                PoseStamped, f"{self.config.body_target_topic}/stamped", 10
            )
            self.body_target_twist_pub = self.robot_node.create_publisher(
                Twist, f"{self.config.body_target_topic}/twist", 10
            )
            self.body_target_twist_stamped_pub = self.robot_node.create_publisher(
                TwistStamped, f"{self.config.body_target_topic}/twist/stamped", 10
            )
            logger.info(
                f"Created body target publishers: {self.config.body_target_topic} "
                "(+ /stamped, /twist, /twist/stamped)"
            )

        if self.is_wbc and self.config.head_target_topic is None:
            self.config.head_target_topic = (
                to_node_relative_topic("/head_target", node_ns)
                if node_ns
                else "/head_target"
            )
        if self.is_wbc and self.config.head_current_pose_topic is None:
            self.config.head_current_pose_topic = (
                to_node_relative_topic("/head_current_pose", node_ns)
                if node_ns
                else "/head_current_pose"
            )

        if self.config.head_current_pose_topic:
            self.head_current_pose_sub = self.robot_node.create_subscription(
                PoseStamped,
                self.config.head_current_pose_topic,
                self._head_current_pose_callback,
                10,
            )
            logger.info(
                "✅ Subscribed to {} for head pose tracking".format(
                    self.config.head_current_pose_topic
                )
            )

        if self.is_wbc and self.config.head_current_target_pose_topic is None:
            self.config.head_current_target_pose_topic = (
                to_node_relative_topic("/head_current_target", node_ns)
                if node_ns
                else "/head_current_target"
            )

        if self.config.head_current_target_pose_topic:
            self.head_current_target_pose_sub = self.robot_node.create_subscription(
                PoseStamped,
                self.config.head_current_target_pose_topic,
                self._head_current_target_pose_callback,
                10,
            )
            logger.info(
                "✅ Subscribed to {} for head target pose tracking".format(
                    self.config.head_current_target_pose_topic
                )
            )

        if self.config.head_target_topic:
            self.head_target_relative_pub = self.robot_node.create_publisher(
                TwistStamped, f"{self.config.head_target_topic}/relative", 10
            )
            self.head_target_pub = self.robot_node.create_publisher(
                Pose, self.config.head_target_topic, 10
            )
            self.head_target_stamped_pub = self.robot_node.create_publisher(
                PoseStamped, f"{self.config.head_target_topic}/stamped", 10
            )
            self.head_target_twist_pub = self.robot_node.create_publisher(
                Twist, f"{self.config.head_target_topic}/twist", 10
            )
            self.head_target_twist_stamped_pub = self.robot_node.create_publisher(
                TwistStamped, f"{self.config.head_target_topic}/twist/stamped", 10
            )
            logger.info(
                f"Created head target publishers: {self.config.head_target_topic} "
                "(+ /relative, /stamped, /twist, /twist/stamped)"
            )

        if self.is_wbc and self.config.base_target_topic is None:
            self.config.base_target_topic = (
                to_node_relative_topic("/base_target", node_ns)
                if node_ns
                else "/base_target"
            )
        if self.is_wbc and self.config.base_current_target_pose_topic is None:
            self.config.base_current_target_pose_topic = (
                to_node_relative_topic("/base_current_target", node_ns)
                if node_ns
                else "/base_current_target"
            )

        if self.config.base_current_target_pose_topic:
            self.base_current_target_pose_sub = self.robot_node.create_subscription(
                PoseStamped,
                self.config.base_current_target_pose_topic,
                self._base_current_target_pose_callback,
                10,
            )
            logger.info(
                "✅ Subscribed to {} for base target pose tracking".format(
                    self.config.base_current_target_pose_topic
                )
            )

        if self.config.base_target_topic:
            self.base_target_pub = self.robot_node.create_publisher(
                Pose, self.config.base_target_topic, 10
            )
            self.base_target_stamped_pub = self.robot_node.create_publisher(
                PoseStamped, f"{self.config.base_target_topic}/stamped", 10
            )
            logger.info(
                f"Created base target publishers: {self.config.base_target_topic} "
                "(+ /stamped)"
            )

    def _create_action_clients(self) -> None:
        if self.config.body_joint_trajectory_action_name and not self.is_wbc:
            self.body_joint_trajectory_action_client = ActionClient(
                self.robot_node, JointTrajectoryAction,
                self.config.body_joint_trajectory_action_name,
            )
            logger.info(f"Created body MoveJ action client: {self.config.body_joint_trajectory_action_name}")

        if self.config.joint_trajectory_action_name:
            self.joint_trajectory_action_client = ActionClient(
                self.robot_node,
                JointTrajectoryAction,
                self.config.joint_trajectory_action_name,
            )
            logger.info(
                f"Created MoveJ action client: {self.config.joint_trajectory_action_name}"
            )

        if self.config.cartesian_trajectory_action_name:
            self.cartesian_trajectory_action_client = ActionClient(
                self.robot_node,
                CartesianTrajectoryAction,
                self.config.cartesian_trajectory_action_name,
            )
            logger.info(
                f"Created CartesianTrajectory action client: {self.config.cartesian_trajectory_action_name}"
            )

        if self.config.movel_action_name:
            self.movel_action_client = ActionClient(
                self.robot_node,
                ExecuteLinear,
                self.config.movel_action_name,
            )
            logger.info(f"Created MOVL action client: {self.config.movel_action_name}")

        if self.config.movec_action_name:
            self.movec_action_client = ActionClient(
                self.robot_node,
                MovecUseIK,
                self.config.movec_action_name,
            )
            logger.info(f"Created MOVC action client: {self.config.movec_action_name}")

        if self.config.waist_lifting_pose_action_name:
            self.waist_lifting_pose_action_client = ActionClient(
                self.robot_node,
                WaistLiftingPose,
                self.config.waist_lifting_pose_action_name,
            )
            logger.info(
                f"Created waist lifting pose action client: {self.config.waist_lifting_pose_action_name}"
            )

    def _subscribe_wbc_and_force(self, topic_prefix: str, topic_names_full: list[str]) -> None:
        # Subscribe WBC current state / capabilities for mode-aware UI & timing.
        if self.is_wbc:
            from rclpy.qos import (
                DurabilityPolicy,
                HistoryPolicy,
                QoSProfile,
                ReliabilityPolicy,
            )

            # The WBC controller latches both topics (transient_local), so we can
            # read the last state right after connecting. Note: this QoS is only
            # compatible if the publisher is also transient_local — a volatile
            # publisher would be silently dropped (surfaced as "waiting for WBC
            # state" in the GUI; check with `ros2 topic info -v`).
            # Namespaced topic wins; the global fallback is opt-in via config
            # because it may bind to another robot's controller.
            wbc_latched_qos = QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            wbc_allow_global_fallback = bool(
                getattr(self.config, "wbc_allow_global_fallback", False)
            )
            wbc_state_topic = resolve_scoped_or_global(
                "/ocs2_wbc_controller/current_state",
                topic_prefix,
                topic_names_full,
                allow_global_fallback=wbc_allow_global_fallback,
            )
            self.wbc_state_sub = self.robot_node.create_subscription(
                WbcCurrentState,
                wbc_state_topic,
                self._wbc_state_callback,
                wbc_latched_qos,
            )
            logger.info(f"✅ Subscribed to {wbc_state_topic} for WBC mode tracking")

            wbc_capability_topic = resolve_scoped_or_global(
                "/ocs2_wbc_controller/wbc_capabilities",
                topic_prefix,
                topic_names_full,
                allow_global_fallback=wbc_allow_global_fallback,
            )
            self.wbc_capability_sub = self.robot_node.create_subscription(
                WbcCapability,
                wbc_capability_topic,
                self._wbc_capability_callback,
                wbc_latched_qos,
            )
            logger.info(
                f"✅ Subscribed to {wbc_capability_topic} for WBC capability tracking"
            )

        # FT publishers (sensor + COMPLIANCE filtered) use SensorDataQoS (BEST_EFFORT).
        from rclpy.qos import qos_profile_sensor_data

        if self.config.left_ft_wrench_topic:
            self.left_ft_wrench_sub = self.robot_node.create_subscription(
                WrenchStamped,
                self.config.left_ft_wrench_topic,
                self._left_ft_wrench_callback,
                qos_profile_sensor_data,
            )
            logger.info(f"✅ Subscribed to {self.config.left_ft_wrench_topic} for left FT wrench")
        else:
            logger.info("No left FT wrench topic configured; skipping left FT subscription")

        if self.config.right_ft_wrench_topic:
            self.right_ft_wrench_sub = self.robot_node.create_subscription(
                WrenchStamped,
                self.config.right_ft_wrench_topic,
                self._right_ft_wrench_callback,
                qos_profile_sensor_data,
            )
            logger.info(f"✅ Subscribed to {self.config.right_ft_wrench_topic} for right FT wrench")
        else:
            logger.info("No right FT wrench topic configured; skipping right FT subscription")

        if self.config.left_ft_wrench_filtered_topic:
            self.left_ft_wrench_filtered_sub = self.robot_node.create_subscription(
                WrenchStamped,
                self.config.left_ft_wrench_filtered_topic,
                self._left_ft_wrench_filtered_callback,
                qos_profile_sensor_data,
            )
            logger.info(
                f"✅ Subscribed to {self.config.left_ft_wrench_filtered_topic} for left FT filtered wrench"
            )
        else:
            logger.info("No left FT filtered wrench topic configured; skipping left FT filtered subscription")

        if self.config.right_ft_wrench_filtered_topic:
            self.right_ft_wrench_filtered_sub = self.robot_node.create_subscription(
                WrenchStamped,
                self.config.right_ft_wrench_filtered_topic,
                self._right_ft_wrench_filtered_callback,
                qos_profile_sensor_data,
            )
            logger.info(
                f"✅ Subscribed to {self.config.right_ft_wrench_filtered_topic} for right FT filtered wrench"
            )
        else:
            logger.info("No right FT filtered wrench topic configured; skipping right FT filtered subscription")

        compliance_zero_wrench_service = resolve_scoped_or_global(
            "/compliance_zero_wrench",
            topic_prefix,
            topic_names_full,
            allow_global_fallback=True,
        )
        self.compliance_zero_wrench_client = self.robot_node.create_client(
            Trigger, compliance_zero_wrench_service
        )

    def _create_handlers(
        self,
        is_dual_arm_detected: bool,
        topic_prefix: str,
        topic_names_full: list[str],
        core: _CoreTopics,
    ) -> None:
        fsm_command_topic = core.fsm_command_topic
        mode_command_topic = core.mode_command_topic
        # Initialize TF buffer first (needed by ArmHandler)
        self.tf_buffer = _ClockWatchTfBuffer(on_transform=self._note_tf_message)
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.robot_node)

        self.left_arm_handler = ArmHandler(
            self.robot_node,
            ArmType.LEFT,
            self.config,
            self.send_fsm_command,
            self.get_fsm_state,
        )
        self.left_arm_handler.initialize()
        if self.config.left_circle_service_name:
            left_circle_service = resolve_service_name(
                self.config.left_circle_service_name,
                namespace=core.node_namespace,
                topic_prefix=topic_prefix,
            )
            self.left_circle_client = self.robot_node.create_client(
                ExecuteCircle, left_circle_service
            )
            logger.debug(f"Created left circle service client: {left_circle_service}")

        if is_dual_arm_detected and self.config.right_end_effector_pose_topic:
            self.right_arm_handler = ArmHandler(
                self.robot_node,
                ArmType.RIGHT,
                self.config,
                self.send_fsm_command,
                self.get_fsm_state,
            )
            self.right_arm_handler.initialize()
            dual_target_stamped_topic = resolve_scoped_or_global(
                "/dual_target/stamped",
                topic_prefix,
                topic_names_full,
                allow_global_fallback=False,
            )
            if self.config.right_circle_service_name:
                right_circle_service = resolve_service_name(
                    self.config.right_circle_service_name,
                    namespace=core.node_namespace,
                    topic_prefix=topic_prefix,
                )
                self.right_circle_client = self.robot_node.create_client(
                    ExecuteCircle, right_circle_service
                )
                logger.debug(f"Created right circle service client: {right_circle_service}")
            self.dual_target_stamped_pub = self.robot_node.create_publisher(
                Path, dual_target_stamped_topic, 10
            )

        if self.config.gripper_enabled and self.config.left_gripper_controller_name:
            self.left_gripper_handler = GripperHandler(
                self.robot_node,
                GripperType.LEFT,
                self.config
            )
            self.left_gripper_handler.initialize()
            logger.info("Created left gripper handler")
        elif self.config.gripper_enabled:
            logger.debug("Left gripper handler not created: no controller detected")
        else:
            logger.debug("Left gripper handler not created: gripper_enabled=False")

        if self.config.gripper_enabled and self.config.right_gripper_controller_name:
            self.right_gripper_handler = GripperHandler(
                self.robot_node,
                GripperType.RIGHT,
                self.config
            )
            self.right_gripper_handler.initialize()
            logger.info("Created right gripper handler")
        elif self.config.gripper_enabled:
            logger.debug("Right gripper handler not created: no controller detected")
        else:
            logger.debug("Right gripper handler not created: gripper_enabled=False")

        if self.config.left_hand_tactile_topic_prefix:
            self.left_hand_tactile_handler = HandTactileHandler(
                self.robot_node,
                HandType.LEFT,
                self.config
            )
            self.left_hand_tactile_handler.initialize()
            logger.info(
                f"✅ Subscribed to {self.config.left_hand_tactile_topic_prefix}"
                f"/<finger> for left hand tactile"
            )
        else:
            logger.debug("Left hand tactile handler not created: no tactile topic detected")

        if self.config.right_hand_tactile_topic_prefix:
            self.right_hand_tactile_handler = HandTactileHandler(
                self.robot_node,
                HandType.RIGHT,
                self.config
            )
            self.right_hand_tactile_handler.initialize()
            logger.info(
                f"✅ Subscribed to {self.config.right_hand_tactile_topic_prefix}"
                f"/<finger> for right hand tactile"
            )
        else:
            logger.debug("Right hand tactile handler not created: no tactile topic detected")

        self.fsm_command_pub = self.robot_node.create_publisher(Int32, fsm_command_topic, 10)
        self.mode_command_pub = self.robot_node.create_publisher(String, mode_command_topic, 10)
        logger.info(
            f"✅ FSM/mode publishers: {fsm_command_topic}, {mode_command_topic}"
        )

    def _create_joint_publishers(self) -> None:
        if self.config.head_joint_controller_topic:
            self.head_joint_controller_pub = self.robot_node.create_publisher(
                Float64MultiArray, self.config.head_joint_controller_topic, 10
            )

        if self.config.body_joint_controller_topic:
            self.body_joint_controller_pub = self.robot_node.create_publisher(
                Float64MultiArray, self.config.body_joint_controller_topic, 10
            )

        if self.config.body_joint_trajectory_topic:
            self.body_joint_trajectory_pub = self.robot_node.create_publisher(
                JointTrajectory, self.config.body_joint_trajectory_topic, 10
            )
            logger.info(f"Created body joint trajectory publisher: {self.config.body_joint_trajectory_topic}")

        if self.config.head_joint_trajectory_topic:
            self.head_joint_trajectory_pub = self.robot_node.create_publisher(
                JointTrajectory, self.config.head_joint_trajectory_topic, 10
            )
            logger.info(f"Created head joint trajectory publisher: {self.config.head_joint_trajectory_topic}")

        if self.config.waist_lifting_pose_relative_topic:
            self.waist_lifting_pose_relative_pub = self.robot_node.create_publisher(
                Float64MultiArray, self.config.waist_lifting_pose_relative_topic, 10
            )

        if self.config.waist_lifting_pose_absolute_topic:
            self.waist_lifting_pose_absolute_pub = self.robot_node.create_publisher(
                Float64MultiArray, self.config.waist_lifting_pose_absolute_topic, 10
            )

        if self.config.waist_lifting_command_topic:
            self.waist_lifting_command_pub = self.robot_node.create_publisher(
                Float64, self.config.waist_lifting_command_topic, 10
            )

        if self.config.waist_turning_command_topic:
            self.waist_turning_command_pub = self.robot_node.create_publisher(
                Float64, self.config.waist_turning_command_topic, 10
            )

        if self.config.waist_phi_command_topic:
            self.waist_phi_command_pub = self.robot_node.create_publisher(
                Float64, self.config.waist_phi_command_topic, 10
            )

        if self.config.left_hand_joint_controller_topic:
            self.left_hand_joint_controller_pub = self.robot_node.create_publisher(
                Float64MultiArray, self.config.left_hand_joint_controller_topic, 10
            )
            logger.info(f"Created left hand joint controller publisher: {self.config.left_hand_joint_controller_topic}")

        if self.config.right_hand_joint_controller_topic:
            self.right_hand_joint_controller_pub = self.robot_node.create_publisher(
                Float64MultiArray, self.config.right_hand_joint_controller_topic, 10
            )
            logger.info(f"Created right hand joint controller publisher: {self.config.right_hand_joint_controller_topic}")

        if self.config.unified_arm_joint_controller_topic:
            self.unified_arm_joint_controller_pub = self.robot_node.create_publisher(
                Float64MultiArray, self.config.unified_arm_joint_controller_topic, 10
            )
            logger.info(f"Created unified arm joint position publisher: {self.config.unified_arm_joint_controller_topic}")

        # Create trajectory publishers for joint space multi-node trajectory planning
        # Create unified trajectory publisher for joint space multi-node trajectory planning
        # The topic is shared for both arms, controlled by joint_names in the message
        # Try to detect controller name from left_arm_joint_controller_topic or right_arm_joint_controller_topic
        controller_name = None
        if self.config.left_arm_joint_controller_topic:
            topic_parts = self.config.left_arm_joint_controller_topic.strip("/").split("/")
            controller_name = topic_parts[0]
        elif self.config.right_arm_joint_controller_topic:
            topic_parts = self.config.right_arm_joint_controller_topic.strip("/").split("/")
            controller_name = topic_parts[0]

        if controller_name:
            trajectory_topic = f"/{controller_name}/target_joint_trajectory"
            self.arm_trajectory_pub = self.robot_node.create_publisher(
                JointTrajectory, trajectory_topic, 10
            )
            logger.info(f"Created unified arm trajectory publisher: {trajectory_topic} "
                       f"(supports single-arm and dual-arm via joint_names)")

    def _start_executor(self) -> None:
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.robot_node)
        self.executor_thread = threading.Thread(
            target=self._spin_executor,
            daemon=True,
            name="ros2-interface-spin",
        )
        self.executor_thread.start()

    def _spin_executor(self) -> None:
        """Run the executor's spin loop without leaking teardown faults.

        ``disconnect()`` shuts the executor down and destroys entities while the
        wait set is being rebuilt; rclpy may then raise from inside ``spin()``
        (e.g. ``InvalidHandle`` or ``StopIteration`` from the callback generator).
        Those are expected during teardown and used to surface as an unhandled
        "Exception in thread Thread-N (spin)" traceback on Ctrl+C.
        """
        executor = self.executor
        if executor is None:
            return
        try:
            executor.spin()
        except ExternalShutdownException:
            logger.debug("Executor spin ended: external shutdown")
        except Exception as e:
            if self._disconnecting or not rclpy.ok() or self.executor is None:
                logger.debug("Executor spin ended during teardown: %s", e)
            else:
                logger.error("Executor spin failed: %s", e, exc_info=True)

    def disconnect(self) -> None:
        """Disconnect from ROS 2 and cleanup resources (idempotent)."""
        if self._disconnecting:
            logger.debug("disconnect() ignored: already in progress")
            return
        self._disconnecting = True
        try:
            self._disconnect_resources()
        finally:
            self._disconnecting = False

    def _destroy_named(self, *names: str) -> None:
        for name in names:
            entity = getattr(self, name, None)
            if entity:
                entity.destroy()
                setattr(self, name, None)

    def _cleanup_named(self, *names: str) -> None:
        for name in names:
            entity = getattr(self, name, None)
            if entity:
                entity.cleanup()
                setattr(self, name, None)

    def _disconnect_resources(self) -> None:
        """Release nodes, executors, subscriptions, publishers and handlers."""
        self._connected = False
        # Unblock any caller waiting for async controller parameters.
        event = getattr(self, "_category_params_event", None)
        if event is not None:
            event.set()

        # Stop the spin thread before touching any entity: destroying subscriptions
        # or the node while the executor iterates its wait set raises from inside
        # the spin loop (and racing destroy/shutdown was the noisy Ctrl+C traceback).
        if self.executor and self.robot_node:
            self.executor.remove_node(self.robot_node)
        if self.executor:
            self.executor.shutdown()
            self.executor = None
        if self.executor_thread:
            self.executor_thread.join(timeout=2.0)
            if self.executor_thread.is_alive():  # pragma: no cover - stuck callback
                logger.warning(
                    "Executor spin thread did not stop within 2s; continuing teardown"
                )
            self.executor_thread = None

        # TF listener owns its own /tf subscriptions; detach them explicitly now
        # that the executor is gone.
        self._release_tf_listener()

        self._destroy_named(
            "joint_state_sub",
            "fsm_state_sub",
            "robot_description_sub",
            "body_current_target_sub",
            "body_current_pose_sub",
            "head_current_pose_sub",
            "head_current_target_pose_sub",
            "body_current_target_pose_sub",
            "base_current_target_pose_sub",
            "body_target_relative_pub",
            "body_target_pub",
            "body_target_stamped_pub",
            "body_target_twist_pub",
            "body_target_twist_stamped_pub",
            "head_target_relative_pub",
            "head_target_pub",
            "head_target_stamped_pub",
            "head_target_twist_pub",
            "head_target_twist_stamped_pub",
            "base_target_pub",
            "base_target_stamped_pub",
        )
        self.body_current_pose = None
        self.body_current_pose_frame_id = None
        self.body_current_target_pose = None
        self.body_current_target_pose_frame_id = None
        self.head_current_pose = None
        self.head_current_pose_frame_id = None
        self.head_current_target_pose = None
        self.head_current_target_pose_frame_id = None
        self.base_current_target_pose = None
        self.base_current_target_pose_frame_id = None

        self._destroy_named(
            "wbc_state_sub",
            "wbc_capability_sub",
            "left_ft_wrench_sub",
            "right_ft_wrench_sub",
        )
        self._latest_wrench_left = None
        self._latest_wrench_right = None

        self._destroy_named(
            "left_ft_wrench_filtered_sub",
            "right_ft_wrench_filtered_sub",
        )
        self._latest_wrench_filtered_left = None
        self._latest_wrench_filtered_right = None

        self._destroy_named("compliance_zero_wrench_client")
        self._cleanup_named("left_arm_handler", "right_arm_handler")
        self._destroy_named(
            "left_circle_client",
            "right_circle_client",
            "body_joint_trajectory_action_client",
            "joint_trajectory_action_client",
            "cartesian_trajectory_action_client",
            "movel_action_client",
            "movec_action_client",
            "waist_lifting_pose_action_client",
            "dual_target_stamped_pub",
        )
        self._cleanup_named(
            "left_gripper_handler",
            "right_gripper_handler",
            "left_hand_tactile_handler",
            "right_hand_tactile_handler",
        )
        self._destroy_named(
            "fsm_command_pub",
            "mode_command_pub",
            "head_joint_controller_pub",
            "body_joint_controller_pub",
            "head_joint_trajectory_pub",
            "body_joint_trajectory_pub",
            "left_hand_joint_controller_pub",
            "right_hand_joint_controller_pub",
            "unified_arm_joint_controller_pub",
            "waist_lifting_pose_relative_pub",
            "waist_lifting_pose_absolute_pub",
            "waist_lifting_command_pub",
            "waist_turning_command_pub",
            "waist_phi_command_pub",
        )

        if self._nav_action_client is not None:
            self._nav_action_client.destroy()
            self._nav_action_client = None
        self._nav_enabled = False
        self._nav_goal_future = None
        self._nav_goal_handle = None
        self._nav_result_future = None

        if self.robot_node:
            try:
                self.robot_node.destroy_node()
            except Exception as e:
                # A partially torn-down node must not abort the remaining cleanup.
                logger.debug("Failed to destroy robot node: %s", e)
            self.robot_node = None

        self.latest_joint_state = None
        self.latest_categorized_joint_state = None
        if hasattr(self, "_joint_history") and self._joint_history is not None:
            self._joint_history.clear()
        self.wbc_state = None
        self.wbc_capability = None
        logger.info("Disconnected from ROS 2 robot interface")


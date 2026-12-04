"""
ROS 2 Discovery and Query Utilities

Utility functions for discovering and querying ROS 2 nodes, topics, and parameters.
These functions can be used independently or with ROS2RobotInterface.

Startup latency policy
-----------------------
Graph queries are synchronous snapshots: a graph snapshot is available within a
few milliseconds of creating the node, and a short settle window is enough for
topics of a just-started participant to show up. The previous implementation
polled the graph for a "stable topic count" (0.5 s + up to 30 × 0.55 s), which
did not add any correctness (stale topics are filtered by publisher count
below) but made ``connect()`` take 3–17 s. The helpers here therefore always
return by ``deadline_s`` and only wait for explicitly required topics.
"""

import logging
import time
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

import rclpy
from rcl_interfaces.srv import ListParameters, DescribeParameters, GetParameters, SetParameters
from rcl_interfaces.msg import ParameterType, Parameter, ParameterValue
from rclpy.action import get_action_names_and_types
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from .topic_namespace import list_robot_description_topics
from .rclpy_context import ensure_rclpy_context

logger = logging.getLogger(__name__)

# 系统内部参数列表，这些参数在查询时会被自动过滤掉
_SYSTEM_INTERNAL_PARAMS = {
    'use_sim_time',
    'start_type_description_service',
}

# 系统内部参数前缀列表，以这些前缀开头的参数也会被过滤掉
_SYSTEM_INTERNAL_PARAM_PREFIXES = {
    'qos_overrides.',
}

# Graph snapshot defaults (seconds). Callers that need the graph to be fully
# populated while a stack is still starting can raise ``deadline_s``.
DEFAULT_SETTLE_S = 0.05
DEFAULT_DEADLINE_S = 0.3
DEFAULT_SERVICE_TIMEOUT_S = 0.5
DEFAULT_CALL_TIMEOUT_S = 0.5


# ---------------------------------------------------------------------------
# Temporary nodes
# ---------------------------------------------------------------------------


def create_temp_node(
    name: str, namespace: str = ""
) -> Tuple[Node, SingleThreadedExecutor]:
    """Create a temporary node plus its own executor.

    Callers should use this when several graph queries can share one node /
    DDS participant: creating and destroying a participant is the dominant
    fixed cost of each query on a busy ROS graph.
    """
    ensure_rclpy_context()
    temp_node = Node(name, namespace=namespace if namespace else "")
    temp_executor = SingleThreadedExecutor()
    temp_executor.add_node(temp_node)
    return temp_node, temp_executor


def destroy_temp_node(node: Optional[Node], executor: Optional[SingleThreadedExecutor]) -> None:
    """Tear down a node returned by :func:`create_temp_node` (idempotent)."""
    if executor is not None:
        try:
            executor.shutdown()
        except Exception as exc:  # pragma: no cover - rclpy internal
            logger.debug("Executor shutdown failed: %s", exc)
    if node is not None:
        try:
            node.destroy_node()
        except Exception as exc:  # pragma: no cover - rclpy internal
            logger.debug("Node destroy failed: %s", exc)


# Backwards-compatible alias (used by a few in-repo call sites).
_create_temp_node = create_temp_node


class GraphSnapshot:
    """One temporary node/participant shared by several graph queries.

    ``connect()`` no longer needs this (it queries through its own interface
    node), but callers that need robot lists *before* creating an interface —
    e.g. ros2-viser's robot picker — can reuse one snapshot node for the topic
    list, the action list, publisher filtering, and node names. The resulting
    topic/action lists can then be passed to
    ``ROS2RobotInterfaceConfig.prefetched_topics/_actions`` so the interface
    does not repeat the graph settle.

    Usage::

        with GraphSnapshot("my_picker") as snap:
            topics = snap.topics()          # [(name, [types]), ...]
            actions = snap.actions()
            robots = snap.robot_description_topics()
    """

    def __init__(self, name: str = "ros2_robot_interface_snapshot", namespace: str = ""):
        self._name = name
        self._namespace = namespace
        self.node: Optional[Node] = None
        self._executor: Optional[SingleThreadedExecutor] = None

    # -- lifecycle ---------------------------------------------------------
    def open(self) -> "GraphSnapshot":
        if self.node is None:
            self.node, self._executor = create_temp_node(self._name, self._namespace)
        return self

    def close(self) -> None:
        node, executor = self.node, self._executor
        self.node = None
        self._executor = None
        destroy_temp_node(node, executor)

    def __enter__(self) -> "GraphSnapshot":
        return self.open()

    def __exit__(self, *exc_info) -> None:
        self.close()

    def _ensure_open(self) -> Node:
        if self.node is None:
            raise RuntimeError("GraphSnapshot is not open; call open() or use 'with'")
        return self.node

    # -- queries -----------------------------------------------------------
    def topics(
        self,
        *,
        settle_s: float = DEFAULT_SETTLE_S,
        deadline_s: float = DEFAULT_DEADLINE_S,
        required: Iterable[str] = (),
    ) -> List[Tuple[str, List[str]]]:
        return settle_graph(
            self._ensure_open(),
            self._executor,
            settle_s=settle_s,
            deadline_s=deadline_s,
            required=required,
        )

    def topic_names(
        self,
        *,
        settle_s: float = DEFAULT_SETTLE_S,
        deadline_s: float = DEFAULT_DEADLINE_S,
        required: Iterable[str] = (),
    ) -> List[str]:
        return [name for name, _ in self.topics(
            settle_s=settle_s, deadline_s=deadline_s, required=required
        )]

    def cached_topic_names(self) -> List[str]:
        """Topic names from the node's current graph cache (no extra spin)."""
        return [name for name, _ in self._ensure_open().get_topic_names_and_types()]

    def actions(self) -> List[str]:
        return [name for name, _ in get_action_names_and_types(self._ensure_open())]

    def robot_description_topics(self, *, require_publishers: bool = True) -> List[str]:
        """Publisher-filtered ``*/robot_description`` topics (stale entries removed)."""
        node = self._ensure_open()
        topics = list_robot_description_topics(node.get_topic_names_and_types())
        if topics and require_publishers:
            return filter_topics_with_publishers(topics, node.count_publishers)
        return topics

    def node_names(self, *, include_hidden_nodes: bool = False) -> List[Dict[str, str]]:
        return _collect_nodes(self._ensure_open(), include_hidden_nodes)


# ---------------------------------------------------------------------------
# Graph snapshots
# ---------------------------------------------------------------------------


def _required_name_matches(graph_name: str, required: str) -> bool:
    """Required topics may be given absolutly or as a suffix (prefix-agnostic)."""
    req = required if required.startswith("/") else f"/{required}"
    return graph_name == req or graph_name.endswith(req)


def _copy_topics(
    topics: Sequence[Tuple[str, Sequence[str]]],
) -> List[Tuple[str, List[str]]]:
    return [(name, list(types)) for name, types in topics]


def settle_graph(
    node: Node,
    executor: Optional[SingleThreadedExecutor] = None,
    *,
    settle_s: float = DEFAULT_SETTLE_S,
    deadline_s: float = DEFAULT_DEADLINE_S,
    required: Iterable[str] = (),
) -> List[Tuple[str, List[str]]]:
    """Wait briefly for the ROS graph and return ``(topic, types)`` pairs.

    The wait ends as soon as:

    * every name in ``required`` is present in the graph (suffix match, so
      ``/joint_states`` also matches ``/robot/joint_states``), or
    * ``settle_s`` elapsed when ``required`` is empty (a short settle window
      lets participants that were just created advertise their topics), or
    * ``deadline_s`` elapsed, whichever comes first.

    ``executor`` is the executor that owns ``node``; when omitted (node is part
    of a running executor) only ``time.sleep`` is used to let graph events
    arrive, which is enough for already-running stacks.
    """
    required = tuple(t for t in required if t)
    settle_s = max(0.0, float(settle_s))
    deadline_s = max(0.0, float(deadline_s))
    start = time.perf_counter()
    deadline = start + deadline_s

    while True:
        raw = node.get_topic_names_and_types()
        topics = _copy_topics(raw)
        now = time.perf_counter()

        if required:
            names = {name for name, _ in topics}
            if all(
                any(_required_name_matches(name, req) for name in names)
                for req in required
            ):
                return topics
        elif now - start >= settle_s:
            return topics

        remaining = deadline - now
        if remaining <= 0:
            return topics

        if executor is not None:
            # Short spin keeps the graph cache fresh without adding latency.
            try:
                executor.spin_once(timeout_sec=min(0.02, remaining))
            except Exception as exc:  # pragma: no cover - rclpy internal
                logger.debug("Graph settle spin failed: %s", exc)
                time.sleep(min(0.01, remaining))
        else:
            time.sleep(min(0.01, remaining))


def discover_topics_with_types(
    max_attempts: Optional[int] = None,
    *,
    settle_s: float = DEFAULT_SETTLE_S,
    deadline_s: float = DEFAULT_DEADLINE_S,
    required: Iterable[str] = (),
    node: Optional[Node] = None,
    executor: Optional[SingleThreadedExecutor] = None,
) -> List[Tuple[str, List[str]]]:
    """Discover available ROS 2 topics with types.

    Returns as soon as the graph has settled or the required topics are present;
    never blocks longer than ``deadline_s``. ``max_attempts`` is accepted for
    backwards compatibility but no longer used (the old count-stability loop is
    gone — publisher filtering, not polling, is what removes stale topics).
    """
    del max_attempts  # legacy parameter, intentionally unused
    use_temp_node = node is None
    if use_temp_node:
        node, executor = create_temp_node("ros2_robot_interface_temp")
    try:
        return settle_graph(
            node,
            executor,
            settle_s=settle_s,
            deadline_s=deadline_s,
            required=required,
        )
    finally:
        if use_temp_node:
            destroy_temp_node(node, executor)


def discover_topics(
    max_attempts: Optional[int] = None,
    *,
    settle_s: float = DEFAULT_SETTLE_S,
    deadline_s: float = DEFAULT_DEADLINE_S,
    required: Iterable[str] = (),
    node: Optional[Node] = None,
    executor: Optional[SingleThreadedExecutor] = None,
) -> List[str]:
    """Discover available ROS 2 topic names (see :func:`discover_topics_with_types`)."""
    return [
        name
        for name, _ in discover_topics_with_types(
            max_attempts,
            settle_s=settle_s,
            deadline_s=deadline_s,
            required=required,
            node=node,
            executor=executor,
        )
    ]


def filter_topics_with_publishers(
    topics: Iterable[str], count_publishers: Callable[[str], int]
) -> List[str]:
    """Keep only topics that still have at least one publisher.

    ``get_topic_names_and_types()`` also lists topics that merely have subscribers
    (e.g. our own URDF subscription, or a tool left running from a previous run),
    so a topic can outlive the node that used to publish it.
    """
    kept: List[str] = []
    for topic in topics:
        try:
            if int(count_publishers(topic)) > 0:
                kept.append(topic)
        except Exception:
            # Keep on query failure: better to show a dead robot than to hide a live one.
            kept.append(topic)
    return kept


def discover_robot_description_topics(
    max_attempts: Optional[int] = None,
    *,
    settle_s: float = DEFAULT_SETTLE_S,
    deadline_s: float = DEFAULT_DEADLINE_S,
    node: Optional[Node] = None,
    executor: Optional[SingleThreadedExecutor] = None,
) -> List[str]:
    """Discover ``*/robot_description`` topics that still have a publisher.

    Uses a single temporary node for both the graph snapshot and the publisher
    check (the old implementation created a second one, which cost another DDS
    participant create/destroy cycle).
    """
    del max_attempts  # legacy parameter, intentionally unused
    use_temp_node = node is None
    if use_temp_node:
        node, executor = create_temp_node("ros2_robot_interface_rd_temp")
    try:
        topics_and_types = settle_graph(
            node, executor, settle_s=settle_s, deadline_s=deadline_s
        )
        topics = list_robot_description_topics(topics_and_types)
        if not topics:
            return topics
        return filter_topics_with_publishers(topics, node.count_publishers)
    finally:
        if use_temp_node:
            destroy_temp_node(node, executor)


def discover_actions(
    settle_spins: Optional[int] = None,
    *,
    settle_s: float = DEFAULT_SETTLE_S,
    deadline_s: float = DEFAULT_DEADLINE_S,
    node: Optional[Node] = None,
    executor: Optional[SingleThreadedExecutor] = None,
) -> List[str]:
    """Discover available ROS 2 action names.

    Action metadata is part of the same graph snapshot as topics, so a short
    settle window is enough; the snapshot itself takes microseconds.
    ``settle_spins`` is accepted for backwards compatibility but no longer used.
    """
    del settle_spins  # legacy parameter, intentionally unused
    use_temp_node = node is None
    if use_temp_node:
        node, executor = create_temp_node("ros2_robot_interface_action_temp")
    try:
        settle_graph(node, executor, settle_s=settle_s, deadline_s=deadline_s)
        return [name for name, _ in get_action_names_and_types(node)]
    finally:
        if use_temp_node:
            destroy_temp_node(node, executor)


def _is_hidden_node(node_name: str, namespace: str) -> bool:
    """True when ``ros2 node list`` would hide this node.

    A node is hidden when its name, or any namespace segment, starts with ``_``.
    This matches ``ros2node.api.get_node_names(include_hidden_nodes=False)``.
    """
    if node_name.startswith("_"):
        return True
    return any(segment.startswith("_") for segment in namespace.split("/") if segment)


def list_nodes(
    node: Optional[Node] = None,
    namespace: str = "",
    include_hidden_nodes: bool = False,
    *,
    settle_s: float = DEFAULT_SETTLE_S,
    deadline_s: float = DEFAULT_DEADLINE_S,
) -> List[Dict[str, str]]:
    """查询当前运行的 ROS 2 节点列表。

    默认与 ``ros2 node list`` 一致：不返回隐藏节点（节点名或命名空间任一段以
    ``_`` 开头）。``include_hidden_nodes=True`` 等价于 ``ros2 node list -a``。

    此函数可以在连接或未连接状态下使用。如果提供了节点，会使用现有节点；
    如果未提供，会创建一个临时节点来查询（短暂 settle 后即返回，不再固定 sleep）。

    Args:
        node: 可选的 ROS 2 节点实例。如果为 None，将创建临时节点。
        namespace: 命名空间，用于临时节点创建。
        include_hidden_nodes: 为 True 时包含隐藏节点。默认 False。
        settle_s: 临时节点的图 settle 时间（已有节点时忽略）。
        deadline_s: 临时节点等待图的上限。

    Returns:
        List[Dict[str, str]]: 节点信息列表，每个字典包含：
            - 'name': 节点名称（不含命名空间）
            - 'namespace': 节点命名空间
            - 'full_name': 完整节点名称（命名空间 + 名称）

    Example:
        ```python
        # 使用现有节点查询（不含隐藏节点）
        nodes = list_nodes(node=my_node)

        # 创建临时节点查询，并包含隐藏节点
        nodes = list_nodes(include_hidden_nodes=True)
        for node in nodes:
            print(f"节点: {node['full_name']}")
        ```
    """
    use_temp_node = node is None
    if use_temp_node:
        node, executor = create_temp_node(
            "ros2_robot_interface_node_list_temp", namespace=namespace
        )
        try:
            settle_graph(node, executor, settle_s=settle_s, deadline_s=deadline_s)
            return _collect_nodes(node, include_hidden_nodes)
        except Exception as exc:
            logger.warning(f"Failed to list nodes: {exc}")
            return []
        finally:
            destroy_temp_node(node, executor)

    try:
        return _collect_nodes(node, include_hidden_nodes)
    except Exception as exc:
        logger.warning(f"Failed to list nodes: {exc}")
        return []


def _collect_nodes(node: Node, include_hidden_nodes: bool) -> List[Dict[str, str]]:
    node_names_and_namespaces = node.get_node_names_and_namespaces()
    nodes: List[Dict[str, str]] = []
    for node_name, ns in node_names_and_namespaces:
        if not include_hidden_nodes and _is_hidden_node(node_name, ns or ""):
            continue
        # 确保命名空间以 / 开头（如果没有）
        if ns and not ns.startswith('/'):
            ns = '/' + ns
        elif not ns:
            ns = '/'

        if ns == '/':
            full_name = '/' + node_name
        else:
            full_name = ns + '/' + node_name

        nodes.append({
            'name': node_name,
            'namespace': ns,
            'full_name': full_name
        })

    nodes.sort(key=lambda x: x['full_name'])
    return nodes


def list_node_parameters(
    full_node_name: str,
    node: Optional[Node] = None,
    namespace: str = "",
    *,
    executor: Optional[SingleThreadedExecutor] = None,
    service_timeout: float = DEFAULT_SERVICE_TIMEOUT_S,
    call_timeout: float = DEFAULT_CALL_TIMEOUT_S,
) -> List[Dict[str, Any]]:
    """查询指定节点的可动态配置参数。

    参数服务调用本身只有毫秒级开销，这里不再使用固定 sleep：先短暂等待服务
    可用（``service_timeout``），随后按 ``call_timeout`` 等待响应。

    此函数可以在连接或未连接状态下使用。如果提供了节点，会使用现有节点；
    如果未提供，会创建一个临时节点来查询。

    Args:
        full_node_name: 完整节点名称（包含命名空间），例如 "/my_namespace/my_node" 或 "/my_node"
        node: 可选的 ROS 2 节点实例。如果为 None，将创建临时节点。
        namespace: 命名空间，用于临时节点创建。
        executor: 节点所属 executor（与 node 一起传入时用于驱动服务响应）。
        service_timeout: 等待参数服务上线的时间（秒）。
        call_timeout: 单次参数服务调用的超时（秒）。

    Returns:
        List[Dict[str, Any]]: 参数信息列表，每个字典包含：
            - 'name': 参数名称
            - 'type': 参数类型（'bool', 'int', 'double', 'string', 'byte_array', 'bool_array', 'int_array', 'double_array', 'string_array'）
            - 'value': 参数当前值
            - 'description': 参数描述（如果有）
            - 'read_only': 是否为只读参数
            - 'dynamic_typing': 是否支持动态类型

    Example:
        ```python
        # 使用现有节点查询
        params = list_node_parameters("/my_namespace/my_node", node=my_node)

        # 创建临时节点查询
        params = list_node_parameters("/my_namespace/my_node")
        for param in params:
            print(f"参数: {param['name']}")
            print(f"  类型: {param['type']}")
            print(f"  值: {param['value']}")
        ```
    """
    use_temp_node = node is None
    if use_temp_node:
        node, executor = create_temp_node(
            "ros2_robot_interface_param_list_temp", namespace=namespace
        )
    try:
        if not full_node_name.startswith('/'):
            full_node_name = '/' + full_node_name

        if use_temp_node:
            # Give the participant a moment to discover the server endpoint.
            settle_graph(node, executor, settle_s=0.03, deadline_s=0.1)

        list_params_client = node.create_client(
            ListParameters,
            f"{full_node_name}/list_parameters"
        )
        describe_params_client = node.create_client(
            DescribeParameters,
            f"{full_node_name}/describe_parameters"
        )
        get_params_client = node.create_client(
            GetParameters,
            f"{full_node_name}/get_parameters"
        )

        try:
            if not _wait_for_service(
                list_params_client, node, executor, timeout_sec=service_timeout
            ):
                logger.warning(f"Parameter service not available for node: {full_node_name}")
                return []

            param_names = _call_service(
                list_params_client,
                _make_list_request(),
                node,
                executor,
                timeout_sec=call_timeout,
            )
            if param_names is None:
                logger.warning(
                    f"Timeout waiting for list_parameters response from {full_node_name}"
                )
                return []
            param_names = list(param_names)
            if not param_names:
                return []

            descriptors = _call_service(
                describe_params_client,
                _make_describe_request(param_names),
                node,
                executor,
                timeout_sec=call_timeout,
            )
            values = _call_service(
                get_params_client,
                _make_get_request(param_names),
                node,
                executor,
                timeout_sec=call_timeout,
            )

            parameters = _build_parameter_infos(param_names, descriptors, values)
            return parameters
        finally:
            for client in (list_params_client, describe_params_client, get_params_client):
                try:
                    node.destroy_client(client)
                except Exception as exc:  # pragma: no cover - teardown race
                    logger.debug("Failed to destroy parameter client: %s", exc)
    except Exception as e:
        logger.warning(f"Failed to list parameters for node {full_node_name}: {e}", exc_info=True)
        return []
    finally:
        if use_temp_node:
            destroy_temp_node(node, executor)


def _make_list_request() -> ListParameters.Request:
    request = ListParameters.Request()
    request.depth = 0  # 0 表示只列出直接参数，不递归
    return request


def _make_describe_request(names: Sequence[str]) -> DescribeParameters.Request:
    request = DescribeParameters.Request()
    request.names = list(names)
    return request


def _make_get_request(names: Sequence[str]) -> GetParameters.Request:
    request = GetParameters.Request()
    request.names = list(names)
    return request


def _wait_for_service(client: Any, node: Node, executor: Optional[SingleThreadedExecutor], *, timeout_sec: float) -> bool:
    """Wait for a service without blocking the caller for long."""
    if client.service_is_ready():
        return True
    if executor is not None:
        try:
            return bool(client.wait_for_service(timeout_sec=timeout_sec))
        except Exception as exc:  # pragma: no cover - rclpy internal
            logger.debug("wait_for_service failed: %s", exc)
            return False
    return bool(client.wait_for_service(timeout_sec=timeout_sec))


def _call_service(
    client: Any,
    request: Any,
    node: Node,
    executor: Optional[SingleThreadedExecutor],
    *,
    timeout_sec: float,
) -> Any:
    """Call a service and return ``response`` (or None on timeout).

    A response is driven by the executor that owns ``node``. When the node is
    part of a host application's already-running executor (``executor is None``)
    the future is polled; otherwise ``spin_until_future_complete`` is used so a
    caller-supplied idle executor can be driven directly.
    """
    future = client.call_async(request)
    deadline = time.perf_counter() + max(0.0, float(timeout_sec))
    if executor is not None:
        try:
            rclpy.spin_until_future_complete(
                node, future, executor=executor, timeout_sec=max(0.0, deadline - time.perf_counter())
            )
        except Exception as exc:  # pragma: no cover - rclpy internal
            logger.debug("spin_until_future_complete failed: %s", exc)
    else:
        while not future.done() and time.perf_counter() < deadline:
            time.sleep(0.002)
    if not future.done():
        return None
    response = future.result()
    if response is None:
        return None
    if hasattr(response, "result") and hasattr(response.result, "names"):
        return list(response.result.names)
    if hasattr(response, "descriptors"):
        return list(response.descriptors)
    if hasattr(response, "values"):
        return list(response.values)
    if hasattr(response, "results"):
        return list(response.results)
    return response


_TYPE_MAP = {
    ParameterType.PARAMETER_NOT_SET: 'not_set',
    ParameterType.PARAMETER_BOOL: 'bool',
    ParameterType.PARAMETER_INTEGER: 'int',
    ParameterType.PARAMETER_DOUBLE: 'double',
    ParameterType.PARAMETER_STRING: 'string',
    ParameterType.PARAMETER_BYTE_ARRAY: 'byte_array',
    ParameterType.PARAMETER_BOOL_ARRAY: 'bool_array',
    ParameterType.PARAMETER_INTEGER_ARRAY: 'int_array',
    ParameterType.PARAMETER_DOUBLE_ARRAY: 'double_array',
    ParameterType.PARAMETER_STRING_ARRAY: 'string_array',
}


def _is_system_param(param_name: str) -> bool:
    """检查参数是否为系统内部参数"""
    if param_name in _SYSTEM_INTERNAL_PARAMS:
        return True
    for prefix in _SYSTEM_INTERNAL_PARAM_PREFIXES:
        if param_name.startswith(prefix):
            return True
    return False


def _build_parameter_infos(
    param_names: Sequence[str],
    descriptors: Optional[Sequence[Any]],
    values: Optional[Sequence[Any]],
) -> List[Dict[str, Any]]:
    parameters: List[Dict[str, Any]] = []
    for i, param_name in enumerate(param_names):
        param_info: Dict[str, Any] = {
            'name': param_name,
            'type': 'unknown',
            'value': None,
            'description': '',
            'read_only': False,
            'dynamic_typing': False,
        }
        if descriptors and i < len(descriptors):
            descriptor = descriptors[i]
            param_info['type'] = _TYPE_MAP.get(descriptor.type, 'unknown')
            param_info['description'] = descriptor.description or ''
            param_info['read_only'] = descriptor.read_only
            param_info['dynamic_typing'] = descriptor.dynamic_typing
        if values and i < len(values):
            param_value = values[i]
            param_info['type'] = _TYPE_MAP.get(param_value.type, 'unknown')
            if param_value.type == ParameterType.PARAMETER_BOOL:
                param_info['value'] = param_value.bool_value
            elif param_value.type == ParameterType.PARAMETER_INTEGER:
                param_info['value'] = param_value.integer_value
            elif param_value.type == ParameterType.PARAMETER_DOUBLE:
                param_info['value'] = param_value.double_value
            elif param_value.type == ParameterType.PARAMETER_STRING:
                param_info['value'] = param_value.string_value
            elif param_value.type == ParameterType.PARAMETER_BYTE_ARRAY:
                param_info['value'] = list(param_value.byte_array_value)
            elif param_value.type == ParameterType.PARAMETER_BOOL_ARRAY:
                param_info['value'] = list(param_value.bool_array_value)
            elif param_value.type == ParameterType.PARAMETER_INTEGER_ARRAY:
                param_info['value'] = list(param_value.integer_array_value)
            elif param_value.type == ParameterType.PARAMETER_DOUBLE_ARRAY:
                param_info['value'] = list(param_value.double_array_value)
            elif param_value.type == ParameterType.PARAMETER_STRING_ARRAY:
                param_info['value'] = list(param_value.string_array_value)
        parameters.append(param_info)

    parameters = [p for p in parameters if not _is_system_param(p['name'])]
    parameters.sort(key=lambda x: x['name'])
    return parameters


def set_node_parameters(
    full_node_name: str,
    parameters: Dict[str, Any],
    node: Optional[Node] = None,
    namespace: str = "",
    *,
    executor: Optional[SingleThreadedExecutor] = None,
    service_timeout: float = DEFAULT_SERVICE_TIMEOUT_S,
    call_timeout: float = DEFAULT_CALL_TIMEOUT_S,
) -> bool:
    """设置指定节点的参数值。

    与 :func:`list_node_parameters` 一样不再使用固定 sleep；服务不可用时快速返回 False。
    可以在连接或未连接状态下使用：提供节点则复用，否则创建临时节点。

    Args:
        full_node_name: 完整节点名称（包含命名空间），例如 "/my_namespace/my_node" 或 "/my_node"
        parameters: 参数字典，键为参数名，值为参数值
        node: 可选的 ROS 2 节点实例。如果为 None，将创建临时节点。
        namespace: 命名空间，用于临时节点创建。
        executor: 节点所属 executor（与 node 一起传入时用于驱动服务响应）。
        service_timeout: 等待参数服务上线的时间（秒）。
        call_timeout: 参数服务调用的超时（秒）。

    Returns:
        bool: 如果所有参数设置成功返回 True，否则返回 False

    Example:
        ```python
        # 使用现有节点设置参数
        success = set_node_parameters("/my_namespace/my_node", {"param1": 10, "param2": "value"}, node=my_node)

        # 创建临时节点设置参数
        success = set_node_parameters("/my_namespace/my_node", {"param1": 10, "param2": "value"})
        ```
    """
    ensure_rclpy_context()
    use_temp_node = node is None
    if use_temp_node:
        node, executor = create_temp_node(
            "ros2_robot_interface_param_set_temp", namespace=namespace
        )
    try:
        if not full_node_name.startswith('/'):
            full_node_name = '/' + full_node_name

        if use_temp_node:
            settle_graph(node, executor, settle_s=0.03, deadline_s=0.1)

        set_params_client = node.create_client(
            SetParameters,
            f"{full_node_name}/set_parameters"
        )
        try:
            if not _wait_for_service(
                set_params_client, node, executor, timeout_sec=service_timeout
            ):
                logger.warning(f"Set parameter service not available for node: {full_node_name}")
                return False

            request = SetParameters.Request()
            request.parameters = [_to_parameter(name, value) for name, value in parameters.items()]

            results = _call_service(
                set_params_client,
                request,
                node,
                executor,
                timeout_sec=call_timeout,
            )
            if results is None:
                logger.warning(f"Timeout waiting for set_parameters response from {full_node_name}")
                return False

            all_success = True
            for i, result in enumerate(results):
                if not result.successful:
                    param_name = request.parameters[i].name
                    logger.warning(f"Failed to set parameter {param_name}: {result.reason}")
                    all_success = False
            return all_success
        finally:
            try:
                node.destroy_client(set_params_client)
            except Exception as exc:  # pragma: no cover - teardown race
                logger.debug("Failed to destroy set-parameter client: %s", exc)
    except Exception as e:
        logger.warning(f"Failed to set parameters for node {full_node_name}: {e}", exc_info=True)
        return False
    finally:
        if use_temp_node:
            destroy_temp_node(node, executor)


def _to_parameter(name: str, value: Any) -> Parameter:
    param = Parameter()
    param.name = name
    if isinstance(value, bool):
        param.value.type = ParameterType.PARAMETER_BOOL
        param.value.bool_value = value
    elif isinstance(value, int):
        param.value.type = ParameterType.PARAMETER_INTEGER
        param.value.integer_value = value
    elif isinstance(value, float):
        param.value.type = ParameterType.PARAMETER_DOUBLE
        param.value.double_value = value
    elif isinstance(value, str):
        param.value.type = ParameterType.PARAMETER_STRING
        param.value.string_value = value
    elif isinstance(value, (list, tuple)):
        if len(value) == 0:
            param.value.type = ParameterType.PARAMETER_INTEGER_ARRAY
            param.value.integer_array_value = []
        elif isinstance(value[0], bool):
            param.value.type = ParameterType.PARAMETER_BOOL_ARRAY
            param.value.bool_array_value = list(value)
        elif isinstance(value[0], int):
            param.value.type = ParameterType.PARAMETER_INTEGER_ARRAY
            param.value.integer_array_value = list(value)
        elif isinstance(value[0], float):
            param.value.type = ParameterType.PARAMETER_DOUBLE_ARRAY
            param.value.double_array_value = list(value)
        elif isinstance(value[0], str):
            param.value.type = ParameterType.PARAMETER_STRING_ARRAY
            param.value.string_array_value = list(value)
        else:
            logger.warning(f"Unsupported array element type for parameter {name}, using string array")
            param.value.type = ParameterType.PARAMETER_STRING_ARRAY
            param.value.string_array_value = [str(v) for v in value]
    else:
        logger.warning(f"Unsupported parameter type for {name}: {type(value)}, converting to string")
        param.value.type = ParameterType.PARAMETER_STRING
        param.value.string_value = str(value)
    return param

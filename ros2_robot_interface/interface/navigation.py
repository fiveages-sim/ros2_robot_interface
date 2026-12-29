"""Optional Nav2 NavigateToPose support."""

import logging
import math
import time
from typing import Callable, Optional
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.time import Time

logger = logging.getLogger(__name__)


class NavigationMixin:
    """Optional Nav2 NavigateToPose support."""

    def _try_init_nav2(self) -> bool:
        """尝试检测并初始化 Nav2 NavigateToPose action client。

        检测条件（全部满足才启用）：
          1. ``config.nav_enabled`` 不为 ``False``
          2. ``nav2_msgs`` 已安装（否则 ImportError 静默跳过）
          3. ROS 图中存在名称含 ``controller_server`` 的节点，或 ``config.nav_enabled=True`` 强制启用

        返回 ``True`` 表示导航已启用。
        """
        if self.config.nav_enabled is False:
            logger.info("Nav2 navigation disabled by config (nav_enabled=False)")
            return False

        try:
            from nav2_msgs.action import NavigateToPose  # type: ignore[import]
            from rclpy.action import ActionClient as _ActionClient  # type: ignore[import]
        except ImportError:
            logger.info("nav2_msgs not installed — navigation support disabled")
            return False

        if self.config.nav_enabled is not True:
            # 自动检测：检查 controller_server 是否在运行
            try:
                nodes = self.list_nodes()
                nav2_running = any(
                    "controller_server" in (n.get("name") or "") for n in nodes
                )
            except Exception as e:
                logger.warning(f"Nav2 node detection failed: {e}")
                nav2_running = False

            if not nav2_running:
                logger.info(
                    "Nav2 not detected (no controller_server node running) — navigation disabled"
                )
                return False

        server = self.config.nav_action_server
        self._nav_action_client = _ActionClient(
            self.robot_node, NavigateToPose, server
        )
        self._nav_enabled = True
        logger.info(f"✅ Nav2 detected — NavigateToPose action client ready (server={server!r})")
        return True

    @property
    def nav_enabled(self) -> bool:
        """True 表示 Nav2 已检测到并可用。"""
        return self._nav_enabled

    def send_nav_goal(
        self,
        x: float,
        y: float,
        yaw: float,
        *,
        frame_id: str = "map",
    ) -> None:
        if not self._nav_enabled or self._nav_action_client is None:
            raise RuntimeError(
                "Navigation not available — nav2_msgs not installed or "
                "controller_server not detected. Set nav_enabled=True in config to force-enable."
            )

        from geometry_msgs.msg import PoseStamped
        import math

        from builtin_interfaces.msg import Time as TimeMsg

        goal_pose = PoseStamped()
        goal_pose.header.frame_id = frame_id
        # Time(0) = "latest TF". Wall-clock stamps break Isaac GT (sim TF at t≈19s vs
        # wall t≈1.7e9) → Nav2 ABORT status=6 when transforming base_footprint→map.
        goal_pose.header.stamp = TimeMsg(sec=0, nanosec=0)
        goal_pose.pose.position.x = float(x)
        goal_pose.pose.position.y = float(y)
        goal_pose.pose.position.z = 0.0
        half = yaw / 2.0
        goal_pose.pose.orientation.z = math.sin(half)
        goal_pose.pose.orientation.w = math.cos(half)

        try:
            from nav2_msgs.action import NavigateToPose  # type: ignore[import]
        except ImportError:
            raise RuntimeError("nav2_msgs not available")

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = goal_pose

        self._nav_goal_handle = None
        self._nav_result_future = None

        self._nav_goal_future = self._nav_action_client.send_goal_async(nav_goal)
        logger.info(f"Nav goal sent → x={x:.3f} y={y:.3f} yaw={yaw:.3f} frame={frame_id!r}")

    def check_nav_arrived(self) -> Optional[bool]:
        if self._nav_goal_future is None:
            return None

        if not self._nav_goal_future.done():
            return None

        if self._nav_goal_handle is None:
            goal_handle = self._nav_goal_future.result()
            if goal_handle is None or not goal_handle.accepted:
                logger.warning("Nav2 goal was rejected by action server")
                return False
            self._nav_goal_handle = goal_handle
            self._nav_result_future = goal_handle.get_result_async()

        if self._nav_result_future is None or not self._nav_result_future.done():
            return None

        try:
            from action_msgs.msg import GoalStatus  # type: ignore[import]
            result_response = self._nav_result_future.result()
            status = result_response.status
            if status == GoalStatus.STATUS_SUCCEEDED:
                logger.info("Nav2 navigation SUCCEEDED")
                return True
            else:
                logger.warning(f"Nav2 navigation ended with status={status}")
                return False
        except Exception as e:
            logger.warning(f"Nav2 result parse error: {e}")
            return False

    def wait_nav_arrived(
        self,
        timeout: float = 60.0,
        poll_period: float = 0.1,
        time_now_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
        goal_accept_timeout: float = 3.0,
    ) -> bool:
        now_fn = time_now_fn or time.monotonic
        wait_fn = sleep_fn or time.sleep

        start = now_fn()
        while (now_fn() - start) <= timeout:
            status = self.check_nav_arrived()
            if status is True:
                return True
            if status is False:
                return False
            if (
                goal_accept_timeout > 0.0
                and self._nav_goal_handle is None
                and self._nav_goal_future is not None
                and not self._nav_goal_future.done()
                and (now_fn() - start) > goal_accept_timeout
            ):
                logger.warning(
                    f"Nav2 goal acceptance timed out after {goal_accept_timeout:.1f}s "
                    "(action server may be resetting)"
                )
                return False
            wait_fn(max(0.0, poll_period))

        logger.warning(f"Navigation timed out after {timeout:.1f}s")
        return False

    def navigate_to_pose(
        self,
        x: float,
        y: float,
        yaw: float,
        *,
        frame_id: str = "map",
        timeout: float = 60.0,
        poll_period: float = 0.1,
        time_now_fn: Optional[Callable[[], float]] = None,
        sleep_fn: Optional[Callable[[float], None]] = None,
    ) -> bool:
        self.send_nav_goal(x, y, yaw, frame_id=frame_id)
        return self.wait_nav_arrived(
            timeout=timeout,
            poll_period=poll_period,
            time_now_fn=time_now_fn,
            sleep_fn=sleep_fn,
        )


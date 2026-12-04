"""TF lookup, pose transforms, and simulator clock-reset handling."""

import logging
import time
from typing import Any, Optional
from geometry_msgs.msg import Pose, TransformStamped
from rclpy.duration import Duration
from rclpy.time import Time
import tf2_ros
from tf2_ros import TransformException
from tf2_geometry_msgs import do_transform_pose
from .clock_watch import CLOCK_REGRESSION_THRESHOLD_SEC, _ClockWatchTfBuffer

logger = logging.getLogger(__name__)


class TransformMixin:
    """TF lookup, pose transforms, and simulator clock-reset handling."""

    def _note_tf_message(self, child_frame_id: Optional[str] = None) -> None:
        """Record that a TF message arrived (used as a liveness signal)."""
        now = time.time()
        self.tf_last_msg_time = now
        if child_frame_id:
            frame_times = getattr(self, "tf_frame_last_time", None)
            if frame_times is None:
                frame_times = self.tf_frame_last_time = {}
            frame_times[str(child_frame_id)] = now

    def get_last_tf_time(self, frames: Optional[Any] = None) -> float:
        """Wall-clock time of the newest TF message for ``frames`` (or any frame).

        Passing the robot's link names scopes liveness to that robot so a shared
        ``/tf`` topic with other robots cannot keep a stopped robot "alive".
        """
        frame_times = getattr(self, "tf_frame_last_time", None) or {}
        if frames:
            latest = 0.0
            for frame in frames:
                latest = max(latest, float(frame_times.get(str(frame), 0.0) or 0.0))
            return latest
        return float(getattr(self, "tf_last_msg_time", 0.0) or 0.0)

    def _watch_clock_regression(self, msg: Any) -> None:
        """Rebuild the TF buffer when the time base jumps backwards.

        tf2 caches the newest stamp per frame, so after a simulator restart every
        message looks older than the cache and tf2 logs ``TF_OLD_DATA`` for each
        transform (and lookups stay stale). Recreating buffer + listener drops the
        stale cache and re-subscribes to ``/tf_static`` so latched transforms come
        back.

        Two signals are checked because the message clock and the TF clock are not
        guaranteed to come from the same publisher: the stamps of the messages this
        callback sees, and the stamps the TF buffer records for itself.
        """
        stamp_regressed = False
        header = getattr(msg, "header", None)
        stamp = getattr(header, "stamp", None)
        if stamp is not None:
            sec = float(stamp.sec) + float(stamp.nanosec) * 1e-9
            if sec > 0.0:
                previous = self._last_header_stamp
                self._last_header_stamp = sec
                if previous is not None and previous - sec >= CLOCK_REGRESSION_THRESHOLD_SEC:
                    logger.warning(
                        "Message clock jumped backwards (%.3fs -> %.3fs); "
                        "simulator restarted?",
                        previous,
                        sec,
                    )
                    stamp_regressed = True
        if stamp_regressed:
            self._reset_tf_buffer()
            return
        if getattr(self.tf_buffer, "clock_regressed", False):
            # TF data went backwards even though the message stamps did not.
            logger.warning("TF data time base jumped backwards; rebuilding TF buffer")
            self._reset_tf_buffer()

    def _reset_tf_buffer(self) -> None:
        """Drop cached TF data and re-subscribe (after a clock jump)."""
        node = self.robot_node
        if node is None:
            return
        self._release_tf_listener()
        try:
            self.tf_buffer = _ClockWatchTfBuffer(on_transform=self._note_tf_message)
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, node)
        except Exception as e:
            logger.error(f"Failed to rebuild TF buffer: {e}", exc_info=True)
            return
        self._tf_reset_count += 1
        logger.info(f"TF buffer rebuilt after clock jump (#{self._tf_reset_count})")

    def _release_tf_listener(self) -> None:
        """Destroy the TF subscriptions and buffer (idempotent)."""
        listener = self.tf_listener
        buffer = self.tf_buffer
        self.tf_listener = None
        self.tf_buffer = None
        if listener is not None:
            for attr in ("tf_sub", "tf_static_sub"):
                sub = getattr(listener, attr, None)
                if sub is None:
                    continue
                try:
                    sub.destroy()
                except Exception as e:
                    logger.debug(f"Failed to destroy TF subscriber {attr}: {e}")
                setattr(listener, attr, None)
        if buffer is not None:
            jump_handle = getattr(buffer, "jump_handle", None)
            if jump_handle is not None:
                try:
                    jump_handle.unregister()
                except Exception as e:
                    logger.debug(f"Failed to unregister TF jump callback: {e}")

    def lookup_transform(self, target_frame: str, source_frame: str, 
                        timeout: Optional[float] = None) -> Optional[TransformStamped]:
        if not self.is_connected:
            logger.warning("ROS2RobotInterface is not connected")
            return None
        
        if self.tf_buffer is None:
            logger.warning("TF buffer is not initialized")
            return None
        
        try:
            time_arg = Time()
            
            # 注意：tf_buffer.lookup_transform(target_frame, source_frame) 返回的是
            # source_frame → target_frame 的变换（source_frame 在 target_frame 坐标系下的位姿）
            if timeout is not None:
                timeout_arg = Duration(seconds=timeout)
                transform = self.tf_buffer.lookup_transform(
                    target_frame, source_frame, time_arg, timeout=timeout_arg
                )
            else:
                transform = self.tf_buffer.lookup_transform(
                    target_frame, source_frame, time_arg
                )
            return transform
        except TransformException as ex:
            logger.warning(
                f"Failed to lookup transform from '{source_frame}' to '{target_frame}': {ex}"
            )
            return None

    def transform_pose(self, pose: Pose, source_frame: str, target_frame: str,
                      timeout: Optional[float] = None) -> Optional[Pose]:
        if not self.is_connected:
            logger.warning("ROS2RobotInterface is not connected")
            return None
        
        if self.tf_buffer is None:
            logger.warning("TF buffer is not initialized")
            return None
        
        if source_frame == target_frame:
            result_pose = Pose()
            self._copy_pose(pose, result_pose)
            return result_pose
        
        try:
            time_arg = Time()
            
            if timeout is not None:
                timeout_arg = Duration(seconds=timeout)
                transform = self.tf_buffer.lookup_transform(
                    target_frame, source_frame, time_arg, timeout=timeout_arg
                )
            else:
                transform = self.tf_buffer.lookup_transform(
                    target_frame, source_frame, time_arg
                )
            
            transformed_pose = do_transform_pose(pose, transform)
            
            result_pose = Pose()
            self._copy_pose(transformed_pose, result_pose)
            return result_pose
        except TransformException as ex:
            logger.warning(
                f"Failed to transform pose from '{source_frame}' to '{target_frame}': {ex}"
            )
            return None


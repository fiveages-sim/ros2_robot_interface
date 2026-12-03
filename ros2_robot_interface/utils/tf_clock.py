"""ROS-independent timestamp bookkeeping for dynamic TF edges."""

import math
from typing import Any


CLOCK_REGRESSION_THRESHOLD_SEC = 1.0


def note_stamp_regression(newest_stamp: float, stamp: Any) -> tuple[float, bool]:
    """Ignore unset/invalid stamps; flag a large backwards jump in one stream."""
    try:
        sec = float(stamp.sec) + float(stamp.nanosec) * 1e-9
    except (AttributeError, TypeError, ValueError, OverflowError):
        return newest_stamp, False
    if not math.isfinite(sec) or sec <= 0.0:
        return newest_stamp, False
    if newest_stamp - sec >= CLOCK_REGRESSION_THRESHOLD_SEC:
        return newest_stamp, True
    return max(newest_stamp, sec), False


class TransformStampTracker:
    """Compare timestamps only within the same parent/child TF edge.

    Independent publishers can have different rates and delays. Comparing a
    slow edge against another edge's newest stamp spuriously resets the buffer.
    A true backwards jump on one edge still signals the existing reset path.
    This does not correct mismatched clocks or duplicate publishers of an edge.
    """

    def __init__(self) -> None:
        self._newest_by_edge: dict[tuple[str, str], float] = {}
        self.newest_stamp = 0.0

    def observe(self, transform: Any) -> bool:
        header = getattr(transform, "header", None)
        parent = getattr(header, "frame_id", "")
        child = getattr(transform, "child_frame_id", "")
        if not parent or not child:
            return False
        edge = (parent, child)
        newest, regressed = note_stamp_regression(
            self._newest_by_edge.get(edge, 0.0), getattr(header, "stamp", None)
        )
        self._newest_by_edge[edge] = newest
        self.newest_stamp = max(self.newest_stamp, newest)
        return regressed

"""Watch each TF edge so publisher delays do not resemble simulator restarts."""

from typing import Any

import tf2_ros

from ..utils.tf_clock import (
    CLOCK_REGRESSION_THRESHOLD_SEC,
    TransformStampTracker,
    note_stamp_regression,
)


class _ClockWatchTfBuffer(tf2_ros.Buffer):
    """TF buffer that flags a backwards jump in the data time base.

    After a simulator restart every incoming transform looks older than the
    newest cached stamp on the same edge, so tf2 logs ``TF_OLD_DATA`` and
    lookups go stale. Tracking the newest stamp here lets the interface rebuild the buffer
    on the first sign of the jump instead of waiting for the spam.
    """

    def __init__(self, *args: Any, on_transform: Any = None, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self.newest_stamp: float = 0.0
        self._stamp_tracker = TransformStampTracker()
        self.clock_regressed: bool = False
        # Called for every incoming transform (used for "is this robot alive?")
        self._on_transform = on_transform

    def set_transform(self, transform: Any, authority: str) -> None:  # type: ignore[override]
        if self._stamp_tracker.observe(transform):
            self.clock_regressed = True
        self.newest_stamp = self._stamp_tracker.newest_stamp
        if self._on_transform is not None:
            try:
                self._on_transform(getattr(transform, "child_frame_id", None))
            except TypeError:
                # Backwards-compatible callback without the frame argument.
                try:
                    self._on_transform()
                except Exception:  # pragma: no cover
                    pass
            except Exception:  # pragma: no cover - callback must never break TF
                pass
        super().set_transform(transform, authority)


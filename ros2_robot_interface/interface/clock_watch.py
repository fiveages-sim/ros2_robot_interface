"""Watch the TF time base so a simulator restart can drop a stale buffer."""

from typing import Any

import tf2_ros

# A backwards jump in the message/TF time base larger than this means the
# simulator was restarted (sim time reset); cached TF data must be dropped.
CLOCK_REGRESSION_THRESHOLD_SEC: float = 1.0


class _ClockWatchTfBuffer(tf2_ros.Buffer):
    """TF buffer that flags a backwards jump in the data time base.

    After a simulator restart every incoming transform looks older than the
    newest cached stamp, so tf2 logs ``TF_OLD_DATA`` per message and lookups go
    stale. Tracking the newest stamp here lets the interface rebuild the buffer
    on the first sign of the jump instead of waiting for the spam.
    """

    def __init__(self, *args: Any, on_transform: Any = None, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self.newest_stamp: float = 0.0
        self.clock_regressed: bool = False
        # Called for every incoming transform (used for "is this robot alive?")
        self._on_transform = on_transform

    def _note_stamp(self, stamp: Any) -> None:
        """Record one message stamp and flag a large backwards jump."""
        self.newest_stamp, regressed = note_stamp_regression(
            self.newest_stamp, stamp
        )
        if regressed:
            self.clock_regressed = True

    def set_transform(self, transform: Any, authority: str) -> None:  # type: ignore[override]
        self._note_stamp(getattr(getattr(transform, "header", None), "stamp", None))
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


def note_stamp_regression(newest_stamp: float, stamp: Any) -> tuple[float, bool]:
    """Track the newest message stamp and report a large backwards jump.

    Returns ``(newest_stamp, regressed)`` so callers can keep the running max
    without allocating state of their own. Stamps of zero are ignored (some
    publishers leave them unset).
    """
    if stamp is None:
        return newest_stamp, False
    try:
        sec = float(stamp.sec) + float(stamp.nanosec) * 1e-9
    except (TypeError, ValueError):
        return newest_stamp, False
    if sec <= 0.0:
        return newest_stamp, False
    if newest_stamp - sec >= CLOCK_REGRESSION_THRESHOLD_SEC:
        return newest_stamp, True
    if sec > newest_stamp:
        return sec, False
    return newest_stamp, False


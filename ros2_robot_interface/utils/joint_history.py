"""Multi-publisher joint state merge and linear interpolation buffer.

Pure Python (no rclpy dependency) so it can be unit-tested offline.
"""

from __future__ import annotations

from collections import deque
import threading
from typing import Dict, Iterable, Optional, Sequence


class JointStateHistory:
    """Thread-safe per-joint timestamped buffer for synchronized rendering."""

    def __init__(
        self,
        *,
        window_sec: float = 1.0,
        max_samples_per_joint: int = 256,
        clock_regression_sec: float = 0.5,
    ) -> None:
        self._window_ns = max(0, int(float(window_sec) * 1_000_000_000))
        self._max_samples = max(2, int(max_samples_per_joint))
        self._regression_ns = max(0, int(float(clock_regression_sec) * 1_000_000_000))
        self._lock = threading.Lock()
        self._latest_by_joint: Dict[str, float] = {}
        self._history: Dict[str, deque[tuple[int, float]]] = {}
        self._latest_stamp_ns: int = 0

    @property
    def latest_stamp_ns(self) -> int:
        with self._lock:
            return self._latest_stamp_ns

    @property
    def has_data(self) -> bool:
        with self._lock:
            return bool(self._latest_by_joint)

    def clear(self) -> None:
        with self._lock:
            self._latest_by_joint.clear()
            self._history.clear()
            self._latest_stamp_ns = 0

    def record(
        self,
        names: Sequence[str],
        positions: Sequence[float],
        stamp_ns: int = 0,
    ) -> None:
        stamp = int(stamp_ns)
        with self._lock:
            if (
                stamp > 0
                and self._latest_stamp_ns > 0
                and (self._latest_stamp_ns - stamp) > self._regression_ns
            ):
                self._history.clear()
                self._latest_stamp_ns = 0

            cutoff = stamp - self._window_ns if (stamp > 0 and self._window_ns > 0) else 0
            for raw_name, raw_pos in zip(names, positions):
                name = str(raw_name)
                val = float(raw_pos)
                self._latest_by_joint[name] = val
                if stamp <= 0:
                    continue
                dq = self._history.get(name)
                if dq is None:
                    dq = deque(maxlen=self._max_samples)
                    self._history[name] = dq
                if dq and dq[-1][0] == stamp:
                    dq[-1] = (stamp, val)
                elif not dq or stamp > dq[-1][0]:
                    dq.append((stamp, val))
                else:
                    # Out-of-order message: insert in sorted position.
                    items = list(dq)
                    inserted = False
                    for idx, (ts, _) in enumerate(items):
                        if ts == stamp:
                            items[idx] = (stamp, val)
                            inserted = True
                            break
                        if stamp < ts:
                            items.insert(idx, (stamp, val))
                            inserted = True
                            break
                    if not inserted:
                        items.append((stamp, val))
                    dq.clear()
                    dq.extend(items[-self._max_samples :])
                if cutoff > 0:
                    while len(dq) > 2 and dq[0][0] < cutoff:
                        dq.popleft()

            if stamp > self._latest_stamp_ns:
                self._latest_stamp_ns = stamp

    def sample(
        self,
        query_stamp_ns: Optional[int] = None,
        joint_names: Optional[Iterable[str]] = None,
    ) -> Dict[str, float]:
        with self._lock:
            if not self._latest_by_joint:
                return {}
            if joint_names is None:
                keys = list(self._latest_by_joint.keys())
            else:
                keys = [n for n in joint_names if n in self._latest_by_joint]

            if query_stamp_ns is None or query_stamp_ns <= 0:
                return {n: self._latest_by_joint[n] for n in keys}

            q_ns = int(query_stamp_ns)
            out: Dict[str, float] = {}
            for name in keys:
                dq = self._history.get(name)
                if not dq:
                    out[name] = self._latest_by_joint[name]
                    continue
                if q_ns >= dq[-1][0]:
                    out[name] = dq[-1][1]
                    continue
                if q_ns <= dq[0][0]:
                    out[name] = dq[0][1]
                    continue
                # Scan backwards (queries typically sit near the recent tail).
                val = dq[-1][1]
                for idx in range(len(dq) - 1, 0, -1):
                    t0, q0 = dq[idx - 1]
                    t1, q1 = dq[idx]
                    if t0 <= q_ns <= t1:
                        dt = t1 - t0
                        if dt <= 0:
                            val = q1
                        else:
                            alpha = (q_ns - t0) / float(dt)
                            val = q0 + alpha * (q1 - q0)
                        break
                out[name] = float(val)
            return out

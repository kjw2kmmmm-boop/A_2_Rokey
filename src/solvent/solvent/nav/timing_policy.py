"""ROS-independent timing checks; timestamps in ns and durations in seconds."""
import math
from dataclasses import dataclass


def timestamp_valid(stamp_ns: int, now_ns: int, past_sec: float,
                    future_sec: float) -> bool:
    """Check a positive sensor stamp against bounded past/future tolerances."""
    return (all(map(math.isfinite, (stamp_ns, now_ns, past_sec, future_sec)))
            and stamp_ns > 0 and now_ns > 0 and past_sec > 0
            and future_sec >= 0
            and -future_sec * 1e9 <= now_ns - stamp_ns <= past_sec * 1e9)


def yaw_progress_ok(previous: float, current: float, minimum: float) -> bool:
    """Require residual absolute yaw error to decrease by minimum radians."""
    return (all(map(math.isfinite, (previous, current, minimum)))
            and minimum > 0 and abs(previous) - abs(current) >= minimum)


@dataclass
class ClockMonitor:
    """Watch sampled ROS clock progress against a monotonic wall clock."""

    last_ns: int | None = None
    advance_wall: float | None = None
    reset_detected: bool = False

    def observe(self, stamp_ns: int, wall_sec: float,
                stall_sec: float) -> str | None:
        """Return a blocking reason or None; latch a sampled backward jump."""
        if self.last_ns is not None and stamp_ns < self.last_ns:
            self.reset_detected = True
        if self.reset_detected:
            return 'Simulation clock moved backwards; inspect before restart'
        if self.last_ns is None or stamp_ns > self.last_ns:
            self.advance_wall = wall_sec
        self.last_ns = stamp_ns
        if (stamp_ns <= 0 or self.advance_wall is None
                or wall_sec - self.advance_wall > stall_sec):
            return '/clock missing or not advancing'
        return None

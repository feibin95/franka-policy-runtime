"""Monitor one goal using measured position and velocity at each control tick."""

from math import isfinite


class GoalMonitor:
    """Confirm arrival or final hold for one target."""

    POSITION_TOLERANCE = 0.01
    VELOCITY_TOLERANCE = 0.01
    SETTLED_SECONDS = 0.50
    FEEDBACK_TIMEOUT = 2.0
    PROGRESS_TIMEOUT = 10.0
    PROGRESS_DISTANCE = 0.001

    def __init__(self, target: float | None, now: float, dt: float = 0.01):
        """Start monitoring a target at the given monotonic time."""
        if target is not None and not isfinite(target):
            raise ValueError('target must be finite')
        if not isfinite(now):
            raise ValueError('time must be finite')
        if not isfinite(dt) or dt <= 0:
            raise ValueError('control period must be finite and positive')
        self._dt = dt
        self.target = target
        self.latest = None
        self.settled = False
        self._last_tick = None
        self._settled_since = None
        self._last_feedback_at = now
        self._last_progress_at = now
        self._progress_error = None

    def observe(self, report, now: float) -> bool:
        """Accept a newer valid report and update arrival state."""
        if not isfinite(now):
            raise ValueError('time must be finite')
        if self.settled:
            return False
        tick = report.control_tick
        if not isinstance(tick, int) or tick < 0:
            return False
        if self._last_tick is not None and tick <= self._last_tick:
            return False
        if not (isfinite(report.position) and isfinite(report.velocity)):
            return False

        consecutive = self._last_tick is not None and tick == self._last_tick + 1
        self._last_tick = tick
        self._last_feedback_at = now
        self.latest = report
        if self.target is None:
            self.settled = True
            return True

        error = abs(report.position - self.target)
        if self._progress_error is None or error <= self._progress_error - self.PROGRESS_DISTANCE:
            self._last_progress_at = now
            self._progress_error = error

        if error > self.POSITION_TOLERANCE or abs(report.velocity) > self.VELOCITY_TOLERANCE:
            self._settled_since = None
        else:
            if not consecutive or self._settled_since is None:
                self._settled_since = tick
            elapsed_seconds = (tick - self._settled_since) * self._dt
            self.settled = elapsed_seconds >= self.SETTLED_SECONDS
        return True

    def fault(self, now: float) -> str:
        """Return a fault reason when fresh feedback or progress is overdue."""
        if not isfinite(now):
            raise ValueError('time must be finite')
        if self.settled:
            return ''
        if now - self._last_feedback_at >= self.FEEDBACK_TIMEOUT:
            return '反馈超时'
        if self.target is not None and now - self._last_progress_at >= self.PROGRESS_TIMEOUT:
            return '无进展'
        return ''

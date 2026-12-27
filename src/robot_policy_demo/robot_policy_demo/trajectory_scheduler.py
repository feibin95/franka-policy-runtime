"""Plan one replacement trajectory from System 0 feedback. System 0 owns playback."""

from collections import deque
from itertools import accumulate
from math import isclose, isfinite


class TrajectoryScheduler:
    """Request a prediction at low water and keep it only until activation."""

    def __init__(self, horizon=10, frequency=20.0, *, prefetch=True, relative_osc=False):
        if horizon < 1 or not isfinite(frequency) or frequency <= 0:
            raise ValueError('invalid execution horizon or frequency')
        self.period = 1.0 / frequency
        ticks = round(self.period / 0.01)
        if ticks < 1 or not isclose(ticks * 0.01, self.period):
            raise ValueError('action period must be a whole number of physics ticks')
        self.horizon = horizon
        self.max_prefetch_steps = horizon
        self.prefetch = prefetch
        self.relative_osc = relative_osc
        self.reset()

    def reset(self):
        """Start each goal with a fresh observation and latency estimate."""
        self.latest = None
        self.lead_s = None
        self.warm_latencies = deque(maxlen=100)
        self.clear_pending()

    def clear_pending(self):
        """Release the source frame and candidate, leaving playback untouched."""
        self.pending = self.candidate = self.sent_count = None

    def observe(self, report):
        """Request once when the active trajectory has little time left."""
        if self.latest is not None and report.control_tick <= self.latest.control_tick:
            return False
        self.latest = report
        if self.pending is not None:
            if self.sent_count is None or report.request_id != self.pending.control_tick:
                return False
            self.clear_pending()  # System 0 confirmed the replacement.
        threshold = self.lead_s if self.prefetch else 0.0
        if threshold is not None and report.remaining_time_s > threshold + 1e-9:
            return False
        self.pending = report
        return True

    def submit(self, request_id, deltas, elapsed_s):
        """Anchor scalar waypoints, or retain a raw OSC chunk, before time alignment."""
        if self.pending is None or self.pending.control_tick != request_id:
            return
        if self.latest.request_id != self.pending.request_id:
            self.reset()  # The trajectory we planned against has changed.
            return
        # OSC deltas are local commands for each control step, never joint positions.
        if self.relative_osc:
            self.candidate = deltas
        else:
            self.candidate = list(accumulate(deltas, initial=self.pending.position))[1:]
        # Use the cold start only until we have a warm measurement.
        if self.lead_s is not None:
            self.warm_latencies.append(elapsed_s)
        estimate = max(self.warm_latencies, default=elapsed_s)
        self.lead_s = min(self.max_prefetch_steps * self.period, estimate + self.period)

    def next_window(self, *, cursor=None):
        """Re-slice the same prediction only if delivery crossed a waypoint."""
        if self.candidate is None:
            return None
        count = self.latest.total_executed_count if cursor is None else cursor
        if count == self.sent_count:
            return None
        skip = count - self.pending.total_executed_count
        if not 0 <= skip < len(self.candidate):
            self.clear_pending()
            return None
        positions = self.candidate[skip:skip + self.horizon]
        times = [i * self.period for i in range(1, len(positions) + 1)]
        self.sent_count = count
        return times, positions, skip

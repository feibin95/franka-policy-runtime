"""Track one node's execution permission using DDS send time and a steady deadline."""
from time import monotonic, time_ns

from robot_policy_demo.protocol import NANOSECONDS_PER_SECOND, PERMIT_TIMEOUT_S


class ExecutionPermit:
    def __init__(self):
        self.cutoff = 0
        self.revoked_cutoff = 0
        self.last_sent_ns = 0
        self.deadline = 0.0

    def expire(self):
        if self.cutoff and monotonic() >= self.deadline:
            self._revoke()
            return True
        return False

    def _revoke(self):
        if self.cutoff:
            self.revoked_cutoff = max(self.revoked_cutoff, self.cutoff)
            self.cutoff = 0

    def receive(self, cutoff, sent_ns):
        """Return ignored, stopped, changed, or renewed for a received heartbeat."""
        age = (time_ns() - sent_ns) / NANOSECONDS_PER_SECOND
        if sent_ns <= self.last_sent_ns or not 0 <= age < PERMIT_TIMEOUT_S:
            return 'ignored'
        self.last_sent_ns = sent_ns
        if cutoff == 0:
            self._revoke()
            return 'stopped'
        if cutoff <= self.revoked_cutoff or cutoff < self.cutoff:
            return 'ignored'
        changed = cutoff != self.cutoff
        self.cutoff = cutoff
        self.deadline = monotonic() + PERMIT_TIMEOUT_S - age
        return 'changed' if changed else 'renewed'

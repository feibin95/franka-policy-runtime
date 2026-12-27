from dataclasses import dataclass

from robot_policy_interfaces.msg import ActionChunk


NANOSECONDS_PER_SECOND = 1_000_000_000
PLAN_TIMEOUT_NS = 3 * NANOSECONDS_PER_SECOND
PERMIT_TOPIC = '/execution/permit'
PERMIT_PERIOD_S = 0.2
PERMIT_TIMEOUT_S = 0.8


def observation_key(header):
    stamp = header.stamp
    return stamp.sec, stamp.nanosec, header.frame_id


def stamp_ns(key):
    sec, nanosec, _ = key
    return sec * NANOSECONDS_PER_SECOND + nanosec


@dataclass
class PlanningRound:
    """Track one observation from the first accepted step through the last."""

    key: tuple
    chunk_id: int = 0
    action_count: int = 0
    next_index: int = 0

    @property
    def observed_ns(self):
        return stamp_ns(self.key)

    @property
    def complete(self):
        return self.action_count > 0 and self.next_index == self.action_count

    def expired(self, now_ns):
        return now_ns - self.observed_ns >= PLAN_TIMEOUT_NS

    def accept(self, action):
        """Advance only on the next step from this observation and chunk."""
        if observation_key(action.header) != self.key or action.observation_id != self.observed_ns:
            return False
        if self.complete or action.action_index != self.next_index:
            return False
        if self.next_index == 0:
            if not action.chunk_id or not 1 <= action.action_count <= ActionChunk.MAX_ACTIONS:
                return False
            self.chunk_id = action.chunk_id
            self.action_count = action.action_count
        elif (action.chunk_id, action.action_count) != (self.chunk_id, self.action_count):
            return False
        self.next_index += 1
        return True

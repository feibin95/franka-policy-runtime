"""One arm execution session per policy epoch, on the simulator's own clock."""

from collections import OrderedDict
import logging
from threading import Lock, current_thread
from time import monotonic
from uuid import uuid4

import numpy as np


_LOG = logging.getLogger(__name__)


class LiberoOscBackend:
    """Borrow the prepared scene. OSC performs all scaling inside the existing step."""

    def __init__(self, env):
        self.env = env

    def step(self, action):
        return self.env.step(action)

    def stop(self):
        # No background motion, zero command, scene reset or close in this backend.
        pass


class ArmExecution:
    """Consume one postprocessed float32 action, never a chunk or seven joint angles.

    World XYZ and axis-angle increments in OSC input units, then gripper (-1 open,
    +1 close). The selected backend owns clipping and conversion to m/rad exactly
    once. On our Panda the first six components scale by 0.05 m and 0.5 rad.
    Success returns the native post-step observation, reward, termination, truncation
    and info. A raised backend error leaves physical progress unknown: never replay.

    Supplying an execution ID binds backend writes to the constructing thread and
    requires the ID on every command. Legacy epoch-only callers keep thread
    ownership of their existing backends.
    """

    _RECEIPT_LIMIT = 8

    def __init__(self, backend, *, epoch, execution_id=None, on_event=None):
        self.backend = backend
        self.epoch = epoch
        self.execution_id = execution_id if execution_id is not None else uuid4().hex
        self._require_execution_id = execution_id is not None
        self.completed = 0
        self.stopped = False
        self.attempts = 0
        self._owner = current_thread()
        self._lock = Lock()
        self._pending = None
        self._in_step = False
        self._reason = None
        self._backend_stopped = False
        self._stop_started = False
        self._receipts = OrderedDict()
        self._on_event = on_event

    def snapshot(self):
        with self._lock:
            return {
                'execution_id': self.execution_id,
                'accepted': self.attempts,
                'completed': self.completed,
                'pending': self._pending[0] if self._pending is not None else None,
                'stopped': self.stopped,
                'backend_stopped': self._backend_stopped,
                'confirmed': self._backend_stopped and self._pending is None,
                'reason': self._reason,
                'last_step': self.completed - 1 if self.completed else None,
            }

    def query(self, step, *, execution_id):
        """Read the receipt without calling the backend or granting permission."""
        with self._lock:
            if execution_id != self.execution_id:
                return {'status': 'unknown'}
            if step in self._receipts:
                return {'status': 'completed', 'feedback': self._receipts[step][1]}
            if self._pending is not None and step == self._pending[0]:
                return {'status': 'pending' if self._in_step else 'unknown'}
            if self.stopped and step >= self.attempts:
                return {'status': 'not_accepted'}
            return {'status': 'unknown'}

    def _emit(self, name, step, timestamp):
        if self._on_event is not None:
            try:
                self._on_event(name, step=step, monotonic_s=timestamp)
            except Exception:
                _LOG.exception('Arm execution event callback failed')

    def execute_step(self, command, *, epoch, step, execution_id=None):
        action = np.array(command, dtype=np.float32, copy=True)
        if action.shape != (7,) or not np.isfinite(action).all():
            raise ValueError('expected seven finite OSC delta + gripper components')
        if isinstance(step, (bool, np.bool_)) or not isinstance(step, (int, np.integer)):
            raise RuntimeError('invalid arm step number')
        step = int(step)
        # Compare normalized values without retaining caller-owned arrays.
        content = tuple(action.tolist())
        with self._lock:
            if epoch != self.epoch or (
                (self._require_execution_id or execution_id is not None)
                and execution_id != self.execution_id
            ):
                raise RuntimeError('stopped, stale or out-of-order arm command')
            receipt = self._receipts.get(step)
            known = receipt if receipt is not None else (
                (self._pending[1], None)
                if self._pending is not None and self._pending[0] == step
                else None
            )
            if known is None:
                if self.stopped or step != self.completed:
                    raise RuntimeError('stopped, stale or out-of-order arm command')
                if self._require_execution_id and current_thread() is not self._owner:
                    raise RuntimeError('arm command must run on the simulator thread')
                self.attempts += 1
                self._pending = (step, content)
                self._in_step = True
                accepted_at = monotonic()
            elif known[0] == content:
                if receipt is not None:
                    return receipt[1]
                raise RuntimeError('arm command is pending or its result is unknown')
            else:
                # The conflict and sealing the gate share the acceptance lock.
                inhibited = self._inhibit_locked('command_conflict')
        if known is not None:
            if inhibited is not None:
                self._emit('inhibited', *inhibited)
            self._finish_stop()
            raise RuntimeError('conflicting content for arm command')

        try:
            self._emit('accepted', step, accepted_at)
            feedback = self.backend.step(action)
            observation, reward, terminated, truncated, _ = feedback
            if reward is not None and not np.isfinite(reward).all():
                raise ValueError('non-finite backend reward')
            state = observation.get('robot_state') if isinstance(observation, dict) else observation
            if isinstance(state, dict):
                state = [*state['eef']['pos'], *state['eef']['quat'], *state['gripper']['qpos']]
            if isinstance(state, (np.ndarray, tuple, list)) and not np.isfinite(state).all():
                raise ValueError('non-finite backend observation')
            if not all(isinstance(flag, (bool, np.bool_)) for flag in (terminated, truncated)):
                raise ValueError('invalid backend termination feedback')
        except BaseException:
            with self._lock:
                self._in_step = False
                inhibited = self._inhibit_locked('feedback_unknown')
            if inhibited is not None:
                self._emit('inhibited', *inhibited)
            self._finish_stop()
            raise

        with self._lock:
            self._receipts[step] = (content, feedback)
            if len(self._receipts) > self._RECEIPT_LIMIT:
                self._receipts.popitem(last=False)
            self.completed += 1
            self._pending = None
            self._in_step = False
            completed_at = monotonic()
            inhibited = (
                self._inhibit_locked('terminated' if terminated else 'truncated')
                if terminated or truncated else None
            )
        self._emit('completed', step, completed_at)
        if inhibited is not None:
            self._emit('inhibited', *inhibited)
        self._finish_stop()
        return feedback

    def _inhibit_locked(self, reason):
        if not self.stopped:
            self.stopped = True
            self._reason = reason
            step = self._pending[0] if self._pending is not None else None
            return step, monotonic()
        return None

    def inhibit(self, reason):
        """Close the acceptance gate from any thread."""
        with self._lock:
            inhibited = self._inhibit_locked(reason)
        if inhibited is not None:
            self._emit('inhibited', *inhibited)

    def _finish_stop(self):
        if self._require_execution_id and current_thread() is not self._owner:
            return
        with self._lock:
            if not self.stopped or self._in_step or self._stop_started:
                return
            self._stop_started = True
        self.backend.stop()
        with self._lock:
            self._backend_stopped = True
            step = self.completed - 1 if self.completed else None
            stopped_at = monotonic()
        self._emit('backend_stopped', step, stopped_at)

    def stop(self, reason='stopped'):
        """Close the gate and let the simulator thread acknowledge backend stop."""
        self.inhibit(reason)
        self._finish_stop()

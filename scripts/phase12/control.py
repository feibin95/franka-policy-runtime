"""Per-tool-call LIBERO cancellation and receipts. No controller or physics thread."""
from hashlib import sha256
import json
from threading import Event, Lock, Thread
from time import monotonic
from pathlib import Path


# Wall-clock seconds. A cold MPS prediction is much slower than a hot block.
COLD, WARM, STEP, HEARTBEAT, CLEANUP = 30., 4., 1., 4., 3.


def publish(path, row):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(row, ensure_ascii=False, allow_nan=False))
    tmp.replace(path)


class Halt(RuntimeError):
    pass


class Progress:
    """Parent-side freshness. An idle arm is not a stalled step."""
    def __init__(self, execution_id, now):
        self.execution_id, self.last, self.seq = execution_id, now, -1

    def receive(self, item, now):
        if item['execution_id'] != self.execution_id or item['seq'] <= self.seq:
            return False
        self.seq, self.last = item['seq'], now
        return True

    def lost(self, now):
        return now >= self.last + (HEARTBEAT if self.seq >= 0 else 60.)


class Control:
    """The monitor only seals admission. All MuJoCo operations stay on the owner."""
    def __init__(self, root, cmd):
        self.root = Path(root)
        self.identity = {k: cmd[k] for k in ('episode_id', 'task_id', 'execution_id', 'call')}
        self.execution_id = cmd['execution_id']
        self.cancel_file = self.root / f'cancel-{self.execution_id}.json'
        self.deadline = cmd['deadline']
        self.deadline_reason = cmd.get('deadline_reason', 'task_timeout')
        self.fault = cmd.get('fault')
        self.events = []
        self.reason = self.arm = self.t0 = self.unacked = None
        self.prediction = self.active_request = None
        self.last_sim = None
        self.fired = False
        self.ended, self.halted = Event(), Event()
        self.lock = Lock()
        self.monitor = Thread(target=self._watch, name='scene-progress', daemon=True)

    @property
    def inference_timeout_s(self):
        return WARM if self.arm and self.arm.completed else COLD

    def event(self, name, **fields):
        if name == 'inference_accepted':
            self.active_request = fields['request_id']
        if name == 'inference_requested':
            self.prediction = (fields['request_id'], fields['deadline'])
        elif name in ('inference_accepted', 'inference_discarded') and self.prediction:
            if fields['request_id'] == self.prediction[0]:
                self.prediction = None
        fields.setdefault('monotonic_s', monotonic())
        fields.setdefault('request_id', self.active_request)
        pending = self.prediction
        if pending:
            fields['inflight_request_id'] = pending[0]
        if self.arm:
            fields.setdefault('epoch', self.arm.epoch)
        self.events.append(dict(event=name, sim_s=self.last_sim, **fields))
        if (name == 'inference_started' and self.fault == 'during_prediction'
                and fields['step'] > 0 and not self.fired):
            self._signal(fields['step'])

    def start(self, arm, sim_time):
        self.arm, self.last_sim = arm, sim_time
        self.event('active', epoch=arm.epoch)
        self.monitor.start()

    def abort(self, reason, when=None):
        with self.lock:
            if self.reason:
                if reason != self.reason:
                    self.event('secondary', reason=reason)
                return
            self.reason = reason
            self.t0 = monotonic() if when is None else when
            self.event('T0', reason=reason, monotonic_s=self.t0)
            self.halted.set()
            if self.arm:
                self.arm.inhibit(reason)

    def poll(self, now):
        if self.halted.is_set():
            return
        if self.cancel_file.exists():
            msg = json.loads(self.cancel_file.read_text())
            if all(msg.get(k) == v for k, v in self.identity.items()):
                self.abort(msg['reason'], msg['monotonic_s'])
                return
        due = [(self.deadline, self.deadline_reason)]
        outstanding, inference = self.unacked, self.prediction
        if outstanding:
            due.append((outstanding[1], 'step_timeout'))
        if inference:
            due.append((inference[1], 'inference_timeout'))
        deadline, reason = min(due, key=lambda pair: pair[0])
        if now >= deadline:
            self.abort(reason)

    def check(self):
        self.poll(monotonic())
        if self.halted.is_set():
            raise Halt(self.reason)

    def _watch(self):
        pulse = self.root / f'pulse-{self.execution_id}.json'
        seq, due = 0, 0.
        try:
            while not self.ended.is_set():
                now = monotonic()
                self.poll(now)
                if now >= due:
                    seq += 1
                    phase = ('stopping' if self.reason else 'step' if self.unacked
                             else 'prediction' if self.prediction else 'ready')
                    publish(pulse, dict(**self.identity, seq=seq, monotonic_s=now, phase=phase,
                                        reason=self.reason, arm=self.arm.snapshot()))
                    due = now + .25
                self.ended.wait(.01)
        except Exception as exc:
            self.event('monitor_error', error=repr(exc))
            self.abort('monitor_error')

    def _signal(self, step):
        self.fired = True
        hit = dict(**self.identity, step=step, sim_s=self.last_sim, monotonic_s=monotonic(),
                   fault=self.fault, arm=self.arm.snapshot())
        self.event('barrier', step=step, fault=self.fault)
        publish(self.root / 'injection.json', hit)

    def _barrier(self, step):
        self._signal(step)
        if not self.halted.wait(2.5):
            self.abort('test_barrier_timeout')
        self.event('barrier_released', step=step)

    def after_prediction(self, step):
        if self.fault == 'hold_prediction' and step > 0 and not self.fired:
            self._barrier(step)

    def submit(self, action, epoch, step, sim):
        """A missing reply ends dispatch. Only the read-only query may resolve it."""
        if self.fault == 'hold_second' and self.identity['call'] == 2 and step == 5:
            self._barrier(step)
        self.check()
        self.event('submit', step=step, digest=sha256(action.tobytes()).hexdigest(),
                   gripper=float(action[-1]))
        self.unacked = (step, monotonic()+STEP)
        try:
            response = self.arm.execute_step(action, epoch=epoch, step=step, execution_id=self.execution_id)
        except RuntimeError:
            if self.halted.is_set():
                raise Halt(self.reason)
            raise
        self.last_sim = float(sim.data.time)
        if response is not None:
            self.event('environment_return', step=step, outer_completed=self.arm.completed)
        if self.fault == 'drop_ack' and not self.fired and step == 4 and any(action[:6]):
            self.fired = True
            self.event('receipt_withheld', step=step)
            response = None
            self.halted.wait(STEP + .1)
        # Both a genuinely slow return and the injected lost receipt use this boundary.
        self.poll(monotonic())
        if response is None or self.reason == 'step_timeout':
            self.abort('step_timeout')
            self.event('receipt_unknown', step=step)
            try:
                receipt = self.arm.query(step, execution_id=self.execution_id)
            except (OSError, RuntimeError):
                receipt = {'status': 'unknown'}
            self.event('reconcile', step=step, status=receipt['status'])
            if receipt['status'] == 'not_accepted':
                self.unacked = None
            if receipt['status'] != 'completed':
                raise Halt(self.reason)
            response = receipt['feedback']
        self.unacked = None
        self.event('receipt', step=step)
        return response

    def finish(self, status, runtime):
        """Only owner calls this, after backend.stop and retiring unissued actions."""
        self.ended.set()
        if self.monitor.ident is not None:
            self.monitor.join(.5)
        snap = self.arm.snapshot()
        if not self.reason and (not snap['confirmed'] or self.unacked):
            self.abort('execution_unknown')
        unknown = not snap['confirmed'] or self.unacked is not None
        if not unknown:
            self.event('T3', completed=snap['completed'])
        if self.unacked:
            snap['pending'] = self.unacked[0]
            # The owner's counter is diagnostic. It cannot substitute for a missing receipt.
            snap['last_step'] = self.unacked[0] - 1 if self.unacked[0] else None
        snap.update(reason=self.reason or status, confirmed=not unknown, execution_uncertain=unknown,
                    fired=self.fired, inference_draining=runtime.inference_draining, t0=self.t0)
        self.event('dispatch_closed', **snap)
        return snap

    def save(self):
        events = sorted(self.events, key=lambda e: e['monotonic_s'])
        with (self.root / f"events-{self.identity['call']}.jsonl").open('w') as f:
            for e in events:
                print(json.dumps({**self.identity, **e}, allow_nan=False), file=f)

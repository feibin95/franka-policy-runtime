"""System 1 stop and time limits, with a deterministic policy and no simulator."""

from concurrent.futures import ThreadPoolExecutor
from threading import Event
from time import monotonic
from types import SimpleNamespace

import pytest

from robot_policy_demo.libero_runtime import LiberoRuntime, Progress


torch = pytest.importorskip('torch')
WAIT = 2.0


class Stopped(RuntimeError):
    def __init__(self, reason):
        self.reason = reason
        super().__init__(reason)


class Control:
    def __init__(self, *, inference_timeout_s=1.0, deadline=None, clock=monotonic):
        self.inference_timeout_s = inference_timeout_s
        self.deadline = deadline
        self.clock = clock
        self.reason = None
        self.events = []
        self.waiting = Event()
        self.returning = Event()
        self.release = Event()
        self.release.set()

    def abort(self, reason):
        self.reason = self.reason or reason

    def check(self):
        if self.deadline is not None and self.clock() >= self.deadline:
            self.abort('task_timeout')
        if self.reason:
            raise Stopped(self.reason)

    def event(self, name, **fields):
        self.events.append((name, fields))
        if name == 'inference_waiting':
            self.waiting.set()

    def after_prediction(self, step):
        self.returning.set()
        assert self.release.wait(WAIT)


class Policy:
    config = SimpleNamespace(n_action_steps=2, chunk_size=2, max_action_dim=None)

    def __init__(self):
        self.entered = Event()
        self.release = Event()
        self.release.set()
        self.calls = []
        self.cache = None

    def reset(self):
        self.cache = None

    def predict_action_chunk(self, batch, **kwargs):
        self.calls.append((batch, self.cache))
        self.entered.set()
        assert self.release.wait(WAIT)
        self.cache = batch
        return torch.full((1, 2, 7), batch, dtype=torch.float32)


def metrics():
    return {'events': [], 'waits_s': []}


@pytest.fixture
def runtime():
    policy = Policy()
    driver = LiberoRuntime(policy, lambda obs, task: obs)
    driver.control = Control()
    driver.reset(metrics(), 42)
    try:
        yield driver
    finally:
        policy.release.set()
        driver.control.release.set()
        driver.close()
        assert driver.await_inference_idle(WAIT)


def test_b01_cancel_while_prediction_is_returning(runtime):
    control = runtime.control
    control.release.clear()
    runtime.observe(0.25, 'pick', 0)
    assert control.returning.wait(WAIT)
    with ThreadPoolExecutor(max_workers=1) as executor:
        next_action = executor.submit(runtime.take_action, 0)
        try:
            assert control.waiting.wait(WAIT)
            control.abort('user_cancelled')
            with pytest.raises(Stopped, match='user_cancelled'):
                next_action.result(timeout=0.5)
            assert runtime.inference_draining
            assert runtime.peek_action() is None
            assert runtime.committed == 0
        finally:
            control.release.set()
    assert runtime.await_inference_idle(WAIT)
    names = [name for name, _ in control.events]
    assert names.index('inference_started') < names.index('inference_discarded') < names.index('inference_finished')
    assert 'inference_accepted' not in names
    assert not runtime.metrics['events']


def test_b05_old_work_cannot_reach_the_new_generation(runtime):
    old_control = runtime.control
    old_epoch = runtime.epoch
    policy = runtime.worker.policy
    policy.release.clear()
    runtime.observe(0.25, 'pick', 0)
    assert policy.entered.wait(WAIT)
    _, (_, source, start) = runtime.pending_inferences[0]
    old_control.abort('user_cancelled')
    with pytest.raises(Stopped, match='user_cancelled'):
        runtime.take_action(0)

    runtime.control = Control()
    with pytest.raises(RuntimeError, match='Previous policy inference'):
        runtime.reset(metrics(), 42)
    policy.release.set()
    assert runtime.await_inference_idle(WAIT)
    runtime.reset(metrics(), 42)

    # Even a duplicate publication and cancellation after the new task starts
    # leave its request, reset cache and command stream untouched.
    runtime.observe(-0.25, 'place', 0)
    runtime.publish_action(old_epoch, source, start, (torch.ones(1, 2, 7), monotonic(), 0))
    old_control.abort('user_cancelled')
    assert runtime.take_action(0)[0] == pytest.approx(-0.25)
    assert policy.calls == [(0.25, None), (-0.25, None)]
    assert [item['epoch'] for item in runtime.metrics['events']] == [runtime.epoch]
    assert runtime.control.reason is None


def test_c01_legal_empty_window_waits_without_replaying(runtime):
    policy = runtime.worker.policy
    runtime.observe(0.25, 'pick', 0)
    first = [runtime.take_action(0)[0], runtime.take_action(1)[0]]
    runtime.completed = 2
    runtime.control.waiting.clear()
    policy.release.clear()
    runtime.observe(0.5, 'pick', 2)
    with ThreadPoolExecutor(max_workers=1) as executor:
        next_action = executor.submit(runtime.take_action, 2)
        try:
            assert runtime.control.waiting.wait(WAIT)
            assert not next_action.done()
            assert runtime.completed == runtime.committed == 2
            assert runtime.peek_action() is None
        finally:
            policy.release.set()
        assert [*first, next_action.result(timeout=WAIT)[0]] == [0.25, 0.25, 0.5]
    assert runtime.control.reason is None
    assert len(policy.calls) == 2


def test_c02_real_deadline_fires_while_the_model_is_blocked(runtime):
    control = runtime.control
    control.inference_timeout_s = 0.15
    policy = runtime.worker.policy
    policy.release.clear()
    runtime.observe(0.25, 'pick', 0)
    assert policy.entered.wait(WAIT)
    deadline = runtime.pending_inferences[0][1][1].deadline
    try:
        with pytest.raises(Stopped, match='inference_timeout'):
            runtime.take_action(0)
        assert deadline <= monotonic() < deadline + 0.5
        assert runtime.inference_draining
        assert runtime.committed == 0
    finally:
        policy.release.set()
    assert runtime.await_inference_idle(WAIT)
    assert not runtime.metrics['events']
    assert not control.returning.is_set()
    assert any(name == 'inference_discarded' and fields['reason'] == 'inference_timeout'
               for name, fields in control.events)


@pytest.mark.parametrize(('now', 'task_deadline', 'reason'), [
    (19.99, 20, None),
    (20, 20, 'task_timeout'),
    (20.01, 20, 'task_timeout'),
    (20, 21, 'inference_timeout'),
    (21.01, 21, 'inference_timeout'),
    (20, 19.99, 'task_timeout'),
])
def test_c06_deadline_boundary_and_earliest_reason(runtime, monkeypatch, now, task_deadline, reason):
    monkeypatch.setattr('robot_policy_demo.libero_runtime.monotonic', lambda: now)
    control = Control(deadline=task_deadline, clock=lambda: now)
    runtime.control = control
    source = Progress(1, 0, runtime.active, 0.0, deadline=20, control=control)
    assert runtime.scheduler.observe(source)
    result = (torch.ones(1, 2, 7), 19.99, 0)
    if reason is None:
        runtime.publish_action(runtime.epoch, source, 19, result)
        assert runtime.peek_action()[0] == 1
    else:
        with pytest.raises(Stopped, match=reason):
            runtime.publish_action(runtime.epoch, source, 19, result)
        assert runtime.peek_action() is None
        assert not runtime.metrics['events']


def test_wam_close_during_inference_defers_model_cleanup(runtime):
    from functools import lru_cache
    from unittest.mock import Mock

    from scripts.wam.driver import WamDriver

    restored = Event()
    runner = WamDriver.__new__(WamDriver)
    runner.runtime = runtime
    original = Mock(return_value='encoded')
    runner._text = lru_cache(maxsize=1)(original)
    runner._text('pick')
    runner.model = SimpleNamespace(encode_instruction=runner._text)
    runner._hook = Mock()

    def mark_restored():
        WamDriver._restore_model(runner)
        restored.set()

    runner._restore_model = mark_restored
    policy = runtime.worker.policy
    policy.release.clear()
    runtime.observe(0.25, 'pick', 0)
    try:
        assert policy.entered.wait(WAIT)
        runtime.control.abort('user_cancelled')
        runner.close()
        assert runtime.inference_draining
        assert runtime.peek_action() is None
        assert runner.model.encode_instruction is runner._text
        runner._hook.remove.assert_not_called()
    finally:
        policy.release.set()
    assert restored.wait(WAIT)
    runner._hook.remove.assert_called_once()
    assert runner.model.encode_instruction is original
    assert runner._text.cache_info().currsize == 0

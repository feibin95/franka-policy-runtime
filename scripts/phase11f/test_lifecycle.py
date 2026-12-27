"""Validate the real LIBERO dispatch lifecycle using synthetic policies and steps."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from threading import Event
from types import SimpleNamespace

import pytest
import torch

from robot_policy_demo.arm_execution import ArmExecution
from robot_policy_demo.inference_worker import InferenceWorker
from robot_policy_demo.libero_runtime import LiberoRuntime


TIMEOUT_S = 5


@dataclass
class SyntheticPrediction:
    instruction: str
    command: float
    entered: Event = field(default_factory=Event)
    release: Event = field(default_factory=Event)


class SyntheticSlowPolicy:
    """Block on a test-controlled event and tag each result with its own OSC value."""

    config = SimpleNamespace(n_action_steps=2, chunk_size=4, max_action_dim=None)

    def __init__(self):
        self.calls = []
        self.resets = 0

    def reset(self):
        self.resets += 1

    def predict_action_chunk(self, batch, *, noise):
        prediction, instruction = batch
        assert noise is None
        assert instruction == prediction.instruction
        self.calls.append(prediction)
        prediction.entered.set()
        assert prediction.release.wait(TIMEOUT_S), 'synthetic prediction was not released'
        chunk = torch.zeros((1, self.config.chunk_size, 7))
        chunk[0, :, 0] = prediction.command
        return chunk


class RecordingBackend:
    """Record commands passed to the backend without touching a simulator."""

    def __init__(self):
        self.steps = []
        self.stops = 0

    def step(self, action):
        self.steps.append(action.copy())
        return {}, 0.0, False, False, {}

    def stop(self):
        self.stops += 1


def metrics():
    return {'events': [], 'waits_s': []}


@pytest.fixture
def session():
    policy = SyntheticSlowPolicy()
    runtime = LiberoRuntime(policy, lambda observation, task: (observation, task), prefetch=True)
    assert isinstance(runtime.worker, InferenceWorker)
    runtime.check_prefix = True
    runtime.reset(metrics(), 42)
    backend = RecordingBackend()
    predictions = []

    def make_prediction(instruction, command):
        prediction = SyntheticPrediction(instruction, command)
        predictions.append(prediction)
        return prediction

    try:
        yield runtime, policy, backend, make_prediction
    finally:
        for prediction in predictions:
            prediction.release.set()
        runtime.close()


def observe(runtime, prediction):
    runtime.observe(prediction, prediction.instruction, runtime.completed)


def dispatch(runtime, arm):
    step = runtime.completed
    action = runtime.take_action(step)
    arm.execute_step(action, epoch=runtime.epoch, step=step)
    runtime.completed = arm.completed


@pytest.mark.parametrize('transition', ['stop', 'reset', 'switch_subtask', 'retry_same_instruction'])
def test_inflight_result_cannot_dispatch_after_transition(session, transition, monkeypatch):
    runtime, policy, backend, make_prediction = session
    old = make_prediction('pick', 0.25)
    old.release.set()
    arm = ArmExecution(backend, epoch=runtime.epoch)
    observe(runtime, old)
    dispatch(runtime, arm)
    assert runtime.peek_action()[0] == old.command

    inflight = make_prediction('pick', 0.5)
    observe(runtime, inflight)
    assert inflight.entered.wait(TIMEOUT_S)
    future, job = runtime.pending_inferences[0]
    old_metrics = runtime.metrics
    old_epoch = runtime.epoch

    draining = Event()
    original_exception = future.exception

    def report_drain(*args, **kwargs):
        draining.set()
        return original_exception(*args, **kwargs)

    monkeypatch.setattr(future, 'exception', report_drain)

    def change_session():
        arm.stop()
        if transition == 'stop':
            runtime.retire('stopped')
        elif transition == 'switch_subtask':
            replacement = make_prediction('place', -0.25)
            with pytest.raises(ValueError, match='Reset the rollout'):
                observe(runtime, replacement)
            runtime.reset(metrics(), 43)
        else:
            seed = 42 if transition == 'retry_same_instruction' else 43
            runtime.reset(metrics(), seed)

    with ThreadPoolExecutor(max_workers=1) as executor:
        change = executor.submit(change_session)
        try:
            assert draining.wait(TIMEOUT_S), 'transition never reached the in-flight future'
            assert not future.done()
            assert not runtime.pending_inferences
            assert runtime.peek_action() is None
            assert arm.stopped
            assert backend.stops == 1
            assert len(backend.steps) == 1
        finally:
            inflight.release.set()
        change.result(timeout=TIMEOUT_S)

    reasons = {'stop': 'stopped', 'switch_subtask': 'instruction_changed'}
    assert old_metrics['discarded'][-1]['reason'] == reasons.get(transition, 'reset')
    assert old_metrics['discarded'][-1]['running']
    result = future.result(timeout=TIMEOUT_S)

    # Deliver the actual worker result late, after the original request was retired.
    runtime.publish_action(*job, result)
    assert runtime.peek_action() is None
    with pytest.raises(RuntimeError, match='No active prediction or action'):
        runtime.take_action(runtime.completed)
    with pytest.raises(RuntimeError, match='stopped, stale or out-of-order'):
        arm.execute_step(result[0][0][0].numpy(), epoch=old_epoch, step=1)
    assert [step[0] for step in backend.steps] == [old.command]

    if transition != 'stop':
        task = 'place' if transition == 'switch_subtask' else 'pick'
        new = make_prediction(task, -0.25)
        assert runtime.epoch == old_epoch + 1
        new_arm = ArmExecution(backend, epoch=runtime.epoch)
        observe(runtime, new)
        assert new.entered.wait(TIMEOUT_S)
        # Even with a new request pending, an old delivery cannot take its place.
        runtime.publish_action(*job, result)
        assert runtime.peek_action() is None
        with pytest.raises(RuntimeError, match='stopped, stale or out-of-order'):
            new_arm.execute_step(result[0][0][0].numpy(), epoch=old_epoch, step=0)
        assert len(backend.steps) == 1
        new.release.set()
        dispatch(runtime, new_arm)
        assert policy.resets == 2
        assert [step[0] for step in backend.steps] == [old.command, new.command]


def test_duplicate_result_does_not_reinstate_consumed_actions(session):
    runtime, _, backend, make_prediction = session
    arm = ArmExecution(backend, epoch=runtime.epoch)
    prediction = make_prediction('pick', 0.25)
    observe(runtime, prediction)
    future, job = runtime.pending_inferences[0]
    prediction.release.set()
    result = future.result(timeout=TIMEOUT_S)
    dispatch(runtime, arm)

    runtime.publish_action(*job, result)
    assert len(runtime.actions) == 1
    dispatch(runtime, arm)
    runtime.publish_action(*job, result)
    assert runtime.peek_action() is None
    assert len(runtime.metrics['events']) == 1
    assert len(backend.steps) == 2


def test_empty_queue_waits_for_the_same_request_without_stepping(session, monkeypatch):
    runtime, policy, backend, make_prediction = session
    arm = ArmExecution(backend, epoch=runtime.epoch)
    first = make_prediction('pick', 0.25)
    first.release.set()
    observe(runtime, first)
    dispatch(runtime, arm)

    pending = make_prediction('pick', 0.5)
    observe(runtime, pending)
    assert pending.entered.wait(TIMEOUT_S)
    future, _ = runtime.pending_inferences[0]
    dispatch(runtime, arm)
    observe(runtime, pending)
    observe(runtime, pending)
    assert runtime.peek_action() is None

    waiting = Event()
    original_result = future.result

    def report_wait(*args, **kwargs):
        waiting.set()
        return original_result(*args, **kwargs)

    monkeypatch.setattr(future, 'result', report_wait)
    with ThreadPoolExecutor(max_workers=1) as executor:
        next_step = executor.submit(dispatch, runtime, arm)
        try:
            assert waiting.wait(TIMEOUT_S), 'empty queue never waited for the worker'
            assert not next_step.done()
            assert len(runtime.pending_inferences) == 1
            assert runtime.pending_inferences[0][0] is future
            assert policy.calls == [first, pending]
            assert arm.attempts == arm.completed == runtime.completed == 2
            assert len(backend.steps) == 2
        finally:
            pending.release.set()
        next_step.result(timeout=TIMEOUT_S)

    assert runtime.completed == arm.completed == 3
    assert [step[0] for step in backend.steps] == [first.command, first.command, pending.command]
    assert policy.calls == [first, pending]
    assert len(runtime.metrics['waits_s']) == 1

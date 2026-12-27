"""Original worker and scheduler, no simulator, device or model checkpoint."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from robot_policy_demo.arm_execution import ArmExecution, LiberoOscBackend
from robot_policy_demo.libero_runtime import LiberoRuntime


class Recorder:
    def __init__(self):
        self.calls = []
        self.stops = 0

    def step(self, action):
        self.calls.append(action)
        return {'step': len(self.calls)}, 0, False, False, {}

    def stop(self):
        self.stops += 1


@pytest.mark.parametrize('prefetch', [False, True])
def test_scheduler_to_recording_backend(prefetch):
    torch = pytest.importorskip('torch')
    policy = Mock()
    policy.config = SimpleNamespace(n_action_steps=16, chunk_size=16, max_action_dim=None)
    block = torch.linspace(-1, 1, 112).reshape(1, 16, 7)
    policy.predict_action_chunk.return_value = block
    runtime = LiberoRuntime(policy, lambda obs, task: obs, prefetch=prefetch)
    backend = Recorder()
    try:
        runtime.reset({'events': [], 'waits_s': []}, 42)
        arm = ArmExecution(backend, epoch=runtime.epoch)
        obs = {}
        for i in range(2):
            runtime.observe(obs, 'move', i)
            action = runtime.take_action(i)
            assert arm.completed == i
            obs, *_ = arm.execute_step(action, epoch=runtime.epoch, step=i)
            runtime.completed = arm.completed
            assert obs == {'step': i + 1}
        assert len(runtime.actions) == 14
        arm.stop()
        arm.stop()
        runtime.retire('stop')
        assert not runtime.actions and backend.stops == 1
        with pytest.raises(RuntimeError):
            arm.execute_step(action, epoch=arm.epoch, step=2)
        runtime.reset({'events': [], 'waits_s': []}, 42)
        new = ArmExecution(backend, epoch=runtime.epoch)
        with pytest.raises(RuntimeError):
            new.execute_step(action, epoch=arm.epoch, step=0)
        np.testing.assert_array_equal(backend.calls, block[0, :2].numpy())
        assert new.execute_step(action, epoch=runtime.epoch, step=0)[0]['step'] == 3
        new.stop()
    finally:
        runtime.close()


@pytest.mark.parametrize('command', [np.zeros(6), np.zeros((1, 7)), [np.nan]*7, [np.inf]*7])
def test_invalid_never_dispatched(command):
    backend = Recorder()
    arm = ArmExecution(backend, epoch=5)
    with pytest.raises(ValueError):
        arm.execute_step(command, epoch=5, step=0)
    assert not backend.calls and arm.attempts == 0


@pytest.mark.parametrize('terminal,cut', [(True, False), (False, True)])
def test_native_feedback_and_finality(terminal, cut):
    env = Mock()
    result = ({'x': 2}, 1., terminal, cut, {'is_success': False})
    env.step.return_value = result
    arm = ArmExecution(LiberoOscBackend(env), epoch=2)
    assert arm.execute_step(np.zeros(7), epoch=2, step=0) is result
    with pytest.raises(RuntimeError):
        arm.execute_step(np.zeros(7), epoch=2, step=1)
    env.step.assert_called_once()


def test_unknown_progress_is_not_retried():
    env = Mock()
    env.step.side_effect = OSError('after motor write')
    arm = ArmExecution(LiberoOscBackend(env), epoch=3)
    with pytest.raises(RuntimeError):
        arm.execute_step(np.zeros(7), epoch=3, step=1)
    with pytest.raises(OSError):
        arm.execute_step(np.zeros(7), epoch=3, step=0)
    with pytest.raises(RuntimeError):
        arm.execute_step(np.zeros(7), epoch=3, step=0)
    assert arm.stopped and arm.attempts == 1 and arm.completed == 0
    env.step.assert_called_once()


def test_missing_step_feedback_is_unknown_and_stops():
    backend = Mock()
    backend.step.return_value = None
    arm = ArmExecution(backend, epoch=1)
    with pytest.raises(TypeError):
        arm.execute_step(np.zeros(7), epoch=1, step=0)
    assert arm.stopped and arm.attempts == 1 and arm.completed == 0
    backend.stop.assert_called_once()

"""Check OSC dispatch and episode boundaries without a simulator or checkpoint."""

from time import monotonic
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from robot_policy_demo.libero_runtime import LiberoRuntime, Progress, wait_until

torch = pytest.importorskip('torch')


@pytest.fixture
def runtime():
    """Create a deterministic 50 × 7 prediction with a distinct value at every index."""
    policy = Mock()
    policy.config = SimpleNamespace(n_action_steps=10, chunk_size=50, max_action_dim=32)
    policy.predict_action_chunk.return_value = torch.arange(350).reshape(1, 50, 7)
    driver = LiberoRuntime(policy, lambda obs, task: obs)
    driver.reset({'events': [], 'waits_s': []}, 42)
    try:
        yield driver
    finally:
        driver.close()


def test_sync_does_not_accumulate_or_prefetch(runtime):
    for step in range(11):
        runtime.observe({}, 'text', step)
        action = runtime.take_action(step)
        assert action.tolist() == [7 * (step % 10) + i for i in range(7)]
        assert runtime.worker.policy.predict_action_chunk.call_count == 1 + step // 10
    assert [e['request_step'] for e in runtime.metrics['events']] == [0, 10]


def test_align_at_activation_and_ignore_late_result(runtime):
    scheduler = runtime.scheduler
    scheduler.prefetch = True
    source = Progress(12, 11, 2, 0.45)
    assert scheduler.observe(source)
    assert not scheduler.observe(Progress(18, 17, 2, 0.15))
    start = monotonic()
    prediction = runtime.worker.policy.predict_action_chunk.return_value
    result = (prediction, start + 0.22, 16)
    runtime.publish_action(runtime.epoch, source, start, result)
    assert len(runtime.actions) == 10
    assert runtime.actions[0].tolist() == list(range(42, 49))
    assert runtime.actions[-1].tolist() == list(range(105, 112))
    old = runtime.epoch
    runtime.reset({'events': [], 'waits_s': []}, 43)
    runtime.publish_action(old, source, start, result)
    assert not runtime.actions and not runtime.metrics['events']
    assert not runtime.pending_inferences and scheduler.latest is None


def test_failed_prediction_can_be_retired(runtime):
    runtime.worker.policy.predict_action_chunk.side_effect = ValueError('bad input')
    source = Progress(1, 0, 0, 0.0)
    runtime.submit_inference({}, (runtime.epoch, source, monotonic()), generation=runtime.epoch)
    future, _ = runtime.pending_inferences[0]
    with pytest.raises(ValueError, match='bad input'):
        future.result(timeout=2)
    runtime.retire('error')
    assert not runtime.pending_inferences and not runtime.actions
    assert 'bad input' in runtime.metrics['discarded'][0]['error']


def test_pace_waits_only_until_deadline(monkeypatch):
    clock = Mock(side_effect=[1.02, 1.051, 1.11])
    pause = Mock()
    monkeypatch.setattr('robot_policy_demo.libero_runtime.monotonic', clock)
    monkeypatch.setattr('robot_policy_demo.libero_runtime.sleep', pause)
    assert wait_until(1.05) == pytest.approx(0.031)
    assert wait_until(1.10) == 0.0
    pause.assert_called_once_with(pytest.approx(0.03))


def test_fixed_noise_policy_uses_its_whole_chunk():
    policy = Mock()
    policy.config = SimpleNamespace(n_action_steps=16, chunk_size=16, max_action_dim=None)
    policy.predict_action_chunk.return_value = torch.arange(112).reshape(1, 16, 7)
    driver = LiberoRuntime(policy, lambda obs, task: (obs, task))
    try:
        driver.reset({'events': [], 'waits_s': []}, 42)
        for step in range(17):
            driver.observe({}, 'a', step)
            assert driver.take_action(step)[0] == 7 * (step % 16)
            driver.completed += 1
        assert [e['request_step'] for e in driver.metrics['events']] == [0, 16]
        policy.predict_action_chunk.assert_called_with(({}, 'a'), noise=None)
        driver.reset({'events': [], 'waits_s': []}, 42)
        driver.observe({}, 'b', 0)
        assert driver.take_action(0)[0] == 0
        policy.predict_action_chunk.assert_called_with(({}, 'b'), noise=None)
    finally:
        driver.close()

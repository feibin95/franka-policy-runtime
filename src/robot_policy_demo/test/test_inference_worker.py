"""Exercise the live worker independently of ROS and model weights."""

from threading import Event
from unittest.mock import Mock

import pytest
from robot_policy_demo.inference_worker import InferenceWorker
from robot_policy_demo.policy_adapter import axis_deltas, load_axis_policy


def test_worker_resets_between_goals_without_mutating_active_inference():
    entered, release = Event(), Event()

    def predict(batch):
        entered.set()
        assert release.wait(2.0)
        return batch

    policy = Mock()
    policy.predict_action_chunk.side_effect = predict
    worker = InferenceWorker(policy)
    try:
        old = worker.submit('old', generation=1)
        assert entered.wait(2.0) and not old.done()
        worker.invalidate()
        current = worker.submit('current', generation=2)
        assert policy.reset.call_count == 1 and not current.done()
        release.set()
        assert old.result(timeout=2.0) == 'old'
        assert current.result(timeout=2.0) == 'current'
        assert worker.submit('next', generation=2).result(timeout=2.0) == 'next'
        assert policy.reset.call_count == 2
    finally:
        release.set()
        worker.shutdown()


def test_invalidate_interrupts_artificial_delay():
    policy = Mock()
    policy.predict_action_chunk.return_value = [[[-0.01]] * 50]
    worker = InferenceWorker(policy)
    batch = {'observation.state': [3.0], 'observation.environment_state': [1.0]}
    try:
        old = worker.submit(batch, generation=1, delay_s=20)
        worker.invalidate()
        assert old.result(timeout=2.0) is None
        current = worker.submit(batch, generation=2)
        assert axis_deltas(current.result(timeout=2.0), 50) == pytest.approx([-0.01] * 50)
    finally:
        worker.shutdown()


@pytest.mark.parametrize('actions', [[[[0.] * 7] * 50], [[[0.]]], [[[float('nan')]] * 50]])
def test_single_axis_contract_rejects_incompatible_results(actions):
    with pytest.raises(ValueError):
        axis_deltas(actions, 50)


def test_wrong_checkpoint_is_rejected_before_loading_weights(tmp_path):
    (tmp_path / 'config.json').write_text(
        '{"input_features":{"observation.state":{"shape":[8]}},'
        '"output_features":{"action":{"shape":[7]}}}')
    with pytest.raises(ValueError, match='单轴策略'):
        load_axis_policy(tmp_path, 50, 'cpu')

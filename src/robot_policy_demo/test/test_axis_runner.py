"""Verify checkpoint compatibility before model weights are loaded."""

import json

import pytest

from robot_policy_demo.policy_adapter import load_axis_policy


@pytest.mark.parametrize('execution_steps', [1, 49, 51])
def test_axis_runner_rejects_any_other_execution_horizon(tmp_path, execution_steps):
    config = {
        'type': 'act',
        'input_features': {
            'observation.state': {'shape': [1]},
            'observation.environment_state': {'shape': [1]},
        },
        'output_features': {'action': {'shape': [1]}},
        'chunk_size': 50,
        'n_action_steps': execution_steps,
    }
    (tmp_path / 'config.json').write_text(json.dumps(config))

    with pytest.raises(ValueError, match='n_action_steps'):
        load_axis_policy(tmp_path, 50, 'cpu')

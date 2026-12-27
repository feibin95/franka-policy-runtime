"""Load a LeRobot checkpoint and enforce the single-axis action contract."""

import json
from math import isfinite
from pathlib import Path

from robot_policy_demo.lerobot_policy import load_policy_components


def axis_deltas(actions, expected_length):
    """Require exactly one axis in metres. Never slice a multi-axis policy output."""
    if hasattr(actions, 'tolist'):
        actions = actions.tolist()
    if (len(actions) != 1 or len(actions[0]) != expected_length
            or any(len(row) != 1 for row in actions[0])):
        raise ValueError(f'expected [1, {expected_length}, 1] relative actions')
    deltas = [float(row[0]) for row in actions[0]]
    if not all(map(isfinite, deltas)):
        raise ValueError('non-finite single-axis action')
    return deltas


def axis_observation(frame, target):
    """Build the single-axis input for PolicyRunner without a playback queue."""
    from lerobot.inference import ObservationSnapshot
    import numpy as np

    return ObservationSnapshot(
        features={'observation.state': np.array([frame.position], dtype=np.float32),
                  'observation.environment_state': np.array([target], dtype=np.float32)},
        capture_time=frame.captured_monotonic_ns / 1e9, task='',
        observation_id=str(frame.request_id))


def load_axis_policy(path, chunk_size=50, device='cpu', action_interval=0.05):
    """Load a native runner for single-axis relative displacements in metres."""
    if not path:
        from ament_index_python.packages import get_package_share_directory

        path = Path(get_package_share_directory('robot_policy_demo')) / 'models' / 'axis-act'
    path = Path(path).expanduser()
    if not (path / 'config.json').is_file():
        raise FileNotFoundError(
            f'Missing LeRobot checkpoint at {path}. Rebuild or set --policy-path.')
    config = json.loads((path / 'config.json').read_text())
    inputs = config['input_features']
    outputs = config['output_features']
    if (set(inputs) != {'observation.state', 'observation.environment_state'}
            or any(feature['shape'] != [1] for feature in inputs.values())
            or set(outputs) != {'action'} or outputs['action']['shape'] != [1]
            or config.get('chunk_size', chunk_size) != chunk_size):
        raise ValueError(
            '单轴策略要求 state=[当前位置]、environment_state=[目标位置]、'
            f'action=[相对位移]，且预测长度为 {chunk_size}')
    if config.get('n_action_steps', chunk_size) != chunk_size:
        raise ValueError(f'单轴策略要求 n_action_steps 为 {chunk_size}')

    from lerobot.inference import FeatureSpec, PolicyRunner

    policy, pre, post = load_policy_components(path, device, preprocess_on_device=True)
    runner = PolicyRunner(
        policy,
        pre,
        post,
        action_interval=action_interval,
        features=(
            FeatureSpec('observation.state', (1,), 'float32', semantics='axis position in metres'),
            FeatureSpec(
                'observation.environment_state', (1,), 'float32', semantics='axis target in metres'
            ),
        ),
        action_feature=FeatureSpec(
            'action', (1,), 'float32', semantics='relative axis displacement in metres per step'
        ),
    )
    if (runner.capabilities.prediction_steps != chunk_size
            or runner.capabilities.execution_steps != chunk_size):
        raise ValueError(f'单轴策略要求预测长度和执行长度均为 {chunk_size}')
    return runner

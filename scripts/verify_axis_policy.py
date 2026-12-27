#!/usr/bin/env python3
"""Verify native single-axis ACT inference and parity with manual inference."""

import argparse
from pathlib import Path

import numpy as np
import torch
from lerobot.inference import ObservationSnapshot

from robot_policy_demo.lerobot_policy import LeRobotPolicy
from robot_policy_demo.policy_adapter import axis_deltas, load_axis_policy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path)
    parser.add_argument('--device', choices=('cpu', 'mps'), default='cpu')
    args = parser.parse_args()
    runner = load_axis_policy(args.model, 50, args.device)
    manual = LeRobotPolicy(runner.policy, runner.preprocessor, runner.postprocessor, args.device)
    for case, (position, target) in enumerate([(2.5, 8.25), (8.25, 2.5), (5., 5.)], 1):
        features = {
            'observation.state': np.array([position], dtype=np.float32),
            'observation.environment_state': np.array([target], dtype=np.float32),
        }
        snapshot = ObservationSnapshot(
            features=features, capture_time=0., task='', observation_id=str(case)
        )
        runner.reset()
        chunk = runner.predict(snapshot)
        if chunk.execution_steps != 50 or chunk.provenance.observation_id != snapshot.observation_id:
            raise ValueError('Unexpected execution length or observation ID')

        manual.reset()
        expected = manual.predict_action_chunk({
            key: torch.from_numpy(values) for key, values in features.items()
        })[0]
        torch.testing.assert_close(chunk.canonical_actions, expected, atol=1e-7, rtol=0)
        error = (chunk.canonical_actions - expected).abs().max().item()
        deltas = axis_deltas(chunk.canonical_actions.unsqueeze(0), 50)
        displacement = sum(deltas[:10])
        if position == target:
            if abs(displacement) > .005:
                raise ValueError(f'Excessive drift at the goal: {displacement} m')
        elif not .07 < abs(displacement) < .11 or displacement * (target - position) <= 0:
            raise ValueError(f'Unexpected motion: {displacement} m')
        print(
            f'{position:g} m → {target:g} m, first 10 actions sum to {displacement:.6f} m, '
            f'max absolute parity error {error:.3g} m'
        )


if __name__ == '__main__':
    main()

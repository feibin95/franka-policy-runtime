"""Reconstruct positions from issued actions. Never count these as fresh policy trials."""

import argparse
import json
from pathlib import Path

import numpy as np

from robot_policy_demo.arm_execution import ArmExecution
from scripts.phase11c.replay_managed import SCENE, advance, ended, prepared
from scripts.phase11e.live import read, save


def measure(trial):
    summary = read(trial / 'summary.json')
    source = trial / summary['report']
    report = read(source)
    actions = np.load(source.with_name('executed.npy'), allow_pickle=False)
    observed = [json.loads(line) for line in (trial / 'steps.jsonl').read_text().splitlines()]
    np.testing.assert_array_equal(actions, [x['action'] for x in observed])
    mode = summary['arm_backend']
    rows = []
    with prepared(report, crisp=mode == 'crisp') as (_, probe, owner, meta, issued, physics):
        assert all(meta[k] == report[k] for k in SCENE)
        assert probe.sample() == read(trial / 'initial-evidence.json')['motion']
        arm = ArmExecution(owner.start(mode), epoch=1)
        try:
            for action, actual in zip(actions, observed, strict=True):
                row = advance(arm, action, probe, issued, physics)
                feedback = probe.sample(action)
                assert all(actual[k] == v for k, v in feedback.items()), (trial, row['step'])
                assert row['is_success'] == actual['success']
                assert all(row[k] == actual[k] for k in ('step','terminated','truncated','physics_steps'))
                pose = row['after']
                diff = np.subtract(pose['eef_world_m'], pose['bowl_world_m'])
                rows.append(dict(step=row['step'], gripper_minus_bowl_mm=(1000*diff).tolist(),
                                 bowl_minus_plate_mm=(1000*np.array(feedback['bowl_minus_plate_m'])).tolist(),
                                 finger_gap_mm=1000*feedback['gripper']['finger_gap_m'],
                                 gripper_contact=feedback['contact']['gripper_bowl'],
                                 two_finger=feedback['contact']['two_finger_bowl']))
                if ended(row):
                    break
        finally:
            arm.stop()
        assert len(rows) == len(actions) == summary['steps'] == len(issued) == owner.bridge.accepted_targets
        assert physics.call_count == 25 * len(rows)
        save(trial / 'positions-replayed.json', dict(source='issued_actions_replay', matched_steps=len(rows),
                                                    site=probe.eef_site, steps=rows))
        print('MATCH', trial.name, len(rows), flush=True)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('live', type=Path)
    for trial in sorted(ap.parse_args().live.glob('?-??')):
        measure(trial)

"""Replay a recorded synchronous SmolWAM run with exactly its original lookahead."""
import argparse
from pathlib import Path

import numpy as np

from robot_policy_demo.arm_execution import ArmExecution
from scripts.phase06 import run
from scripts.phase11.replay import snapshot
from scripts.phase11c.replay_managed import (
    SCENE, SOURCE, advance, bridge_counts, compare, ended, load_recording, prepared,
)


def previews(report, actions):
    trace = report['block_trace']
    assert report['mode'] == 'S'
    hints = []
    for request in trace['requests']:
        assert not request['rejection'] and not request['skipped']
        block = np.float32(trace['predictions'][request['prediction_id']]['osc'])
        k = request['activation_step']
        assert k == len(hints) and len(block) == request['retained']
        n = min(len(block), len(actions) - k)
        np.testing.assert_array_equal(actions[k:k+n], block[:n])
        # An incomplete final block may have a successor even at the terminal step.
        hints.extend(block[i+1] if i+1 < len(block) else None for i in range(n))
    assert len(hints) == len(actions)
    return hints


def replay(out, profile, report, actions, hints):
    out.mkdir()
    with prepared(report) as (_, probe, owner, meta, inputs, physics):
        scene = {key: meta[key] for key in SCENE}
        assert scene == {key: report[key] for key in SCENE}
        initial = snapshot(probe)
        arm = ArmExecution(owner.start('osc', osc_profile=profile), epoch=1)
        rows = []
        try:
            for action, hint in zip(actions, hints, strict=True):
                if profile == 'hermite':
                    arm.backend.osc_trial.preview = hint
                row = advance(arm, action, probe, inputs, physics)
                rows.append(row)
                assert row['physics_steps'] == 25
                if ended(row):
                    break
        finally:
            arm.stop()
            arm.backend.save(out)
        np.testing.assert_array_equal(inputs, actions[:len(rows)])
        result = dict(scene=scene, initial=initial, steps=rows, profile=profile,
                      attempts=arm.attempts, completed=arm.completed, env_calls=len(inputs),
                      physics_steps=physics.call_count, bridge=bridge_counts(owner))
        run.save_json(out / 'replay.json', result)
        print(profile, len(rows), 'steps, environment success:', rows[-1]['is_success'])
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--source', type=Path, default=SOURCE / 'osc/S-00-0-00/S/00')
    args = parser.parse_args()
    args.root.mkdir(exist_ok=True, parents=True)
    report, actions, recorded = load_recording('osc', args.source)
    hints = previews(report, actions)
    base = replay(args.root / 'replay-a', 'direct', report, actions, hints)
    check = compare(recorded, base)
    run.save_json(args.root / 'baseline-check.json', dict(source=str(args.source), **check))
    assert check['identical'], check
    other = replay(args.root / 'replay-c', 'hermite', report, actions, hints)
    zero = replay(args.root / 'replay-zero', 'hermite-zero', report, actions, hints)
    assert base['initial'] == other['initial'] == zero['initial']
    print('Verified identical starting states, native replay and shared commands.')


if __name__ == '__main__':
    main()

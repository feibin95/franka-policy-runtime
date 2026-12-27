"""Check lease and reset isolation with recorded 11B actions in real LIBERO."""

import argparse
import hashlib
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np

from robot_policy_demo.arm_execution import ArmExecution
from scripts.phase06 import run
from scripts.phase11.replay import SOURCE
from scripts.phase11c.replay_managed import advance, bridge_counts, ended, prepared

ROUTES = dict(A='osc', B='kdl-jtc', C='crisp')


def rejected(call, message):
    try:
        call()
    except RuntimeError as error:
        assert message in str(error), str(error)
        return str(error)
    raise AssertionError(f'Expected rejection containing {message!r}')


def check_scene(mode, report, actions, epochs, old=None):
    with prepared(report, crisp=mode == 'crisp') as (env, probe, owner, meta, inputs, physics):
        def state():
            return dict(
                sim_state_sha256=run.digest(probe.sim.get_state().flatten()),
                sim_time_s=float(probe.sim.data.time),
                env_calls=len(inputs),
                physics_steps=physics.call_count,
                **bridge_counts(owner),
            )

        initial = state()
        assert initial['sim_state_sha256'] == meta['settled_sha256'] == report['settled_sha256']
        assert initial['sim_time_s'] == report['initial_sim_s']
        assert all(initial[key] == 0 for key in ('env_calls', 'physics_steps', 'ticks', 'accepted_targets'))
        rows = []
        with patch.object(env, 'reset', side_effect=AssertionError('reset during a lease')):
            for epoch, action in zip(epochs, actions, strict=True):
                boundary = state()
                assert env._env.sim is probe.sim
                session = ArmExecution(owner.start(mode), epoch=epoch)
                try:
                    activated = state()
                    # CRISP starts a new controller process and resets its transport counters.
                    expected = dict(boundary, ticks=0, accepted_targets=0) if mode == 'crisp' else boundary
                    assert activated == expected
                    checks = {
                        'second_lease': rejected(lambda: owner.start(mode), 'busy'),
                        'different_backend': rejected(
                            lambda: owner.start('kdl-jtc' if mode == 'osc' else 'osc'), 'busy',
                        ),
                    }
                    if old is not None:
                        checks.update(
                            old_session=rejected(
                                lambda: old.execute_step(action, epoch=old.epoch, step=old.completed),
                                'stopped, stale or out-of-order',
                            ),
                            old_backend=rejected(lambda: old.backend.step(action), 'stopped'),
                            old_epoch_on_new_session=rejected(
                                lambda: session.execute_step(action, epoch=old.epoch, step=0),
                                'stopped, stale or out-of-order',
                            ),
                        )
                    assert owner.active is session.backend and state() == activated
                    assert session.attempts == session.completed == 0
                    row = advance(session, action, probe, inputs, physics)
                    assert not ended(row) and row['physics_steps'] == 25
                    assert row['env_input'] == action.tolist()
                    assert session.attempts == session.completed == 1
                    after = state()
                    for key, delta in dict(env_calls=1, physics_steps=25, ticks=25, accepted_targets=1).items():
                        assert after[key] - activated[key] == delta
                    assert abs(after['sim_time_s'] - boundary['sim_time_s'] - .05) < 1e-8
                finally:
                    session.stop()
                assert owner.active is None and owner.bridge.mode == 'off'
                assert owner.robot.controller is owner.osc and env._env.sim is probe.sim
                assert state() == after
                checks['stopped_session'] = rejected(
                    lambda: session.execute_step(action, epoch=epoch, step=1),
                    'stopped, stale or out-of-order',
                )
                checks['stopped_backend'] = rejected(lambda: session.backend.step(action), 'stopped')
                assert state() == after and session.attempts == session.completed == 1
                rows.append(dict(epoch=epoch, checks=checks, before_start=boundary, after_start=activated,
                                 after_stop=after, manager=session.backend.diagnostics(), action=row))
                old = session
        return dict(initial=initial, manager_pid=owner.bridge.pid, stages=rows), old


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    report = json.loads((SOURCE / 'report.json').read_text())
    action_file = SOURCE / 'executed.npy'
    actions = np.load(action_file, allow_pickle=False)
    assert actions.shape == (report['steps'], 7) and actions.dtype == np.float32
    assert np.isfinite(actions).all()
    assert np.array_equal(actions[:3], [row['env_input'] for row in report['original_path']['steps'][:3]])
    results = dict(action_source=str(action_file.relative_to(run.ROOT)),
                   action_source_sha256=hashlib.sha256(action_file.read_bytes()).hexdigest(),
                   routes={})
    for route, mode in ROUTES.items():
        scene, old = check_scene(mode, report, actions[:2], (1, 2))
        reset, fresh = check_scene(mode, report, actions[2:3], (3,), old)
        assert old.backend.sim is not fresh.backend.sim
        assert scene['initial'] == reset['initial']
        results['routes'][route] = dict(mode=mode, initial_scene=scene, reset_scene=reset)
        run.save_json(args.output / 'result.json', results)
        print(f'PASS {route} {mode}: 2 same-scene leases, 1 fresh-scene lease', flush=True)


if __name__ == '__main__':
    main()

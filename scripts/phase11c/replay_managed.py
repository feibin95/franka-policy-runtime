"""Replay the 11C pair through the shared controller manager without policy inference."""

from contextlib import ExitStack, contextmanager
import json
from pathlib import Path
import random
from tempfile import mkdtemp
from unittest.mock import patch

import numpy as np
import torch

from robot_policy_demo.arm_execution import ArmExecution
from scripts.phase06 import run
from scripts.phase11.motion import MotionProbe
from scripts.phase11.record_original import record_setup
from scripts.phase11.replay import OUTCOME, rotation_error, snapshot
from scripts.phase11c.backend import ManagedArm
from scripts.wam.driver import environment

BASE = run.ROOT / 'artifacts/phase11c'
SOURCE = BASE / 'pair-sdbL12Pw'
MODES = ('osc', 'kdl-jtc')
SCENE = ('initial_sha256', 'settled_sha256', 'initial_sim_s')
METRICS = {
    'eef_world_m': lambda old, new: np.linalg.norm(np.subtract(old, new)),
    'eef_world_rotation': rotation_error,
    'gripper_qpos_m': lambda old, new: np.max(np.abs(np.subtract(old, new))),
    'bowl_world_m': lambda old, new: np.linalg.norm(np.subtract(old, new)),
}


def load_recording(mode, source=None):
    if source is None:
        source = SOURCE / mode / 'S-00-0-00/S/00'
    report = json.loads((source / 'report.json').read_text())
    actions = np.load(source / 'executed.npy', allow_pickle=False)
    assert actions.shape == (report['steps'], 7) and actions.dtype == np.float32
    assert np.isfinite(actions).all()
    if mode == 'osc':
        original = report['original_path']
        rows = original['steps']
        bridge = dict(ticks=0, accepted_targets=0)
    else:
        original = json.loads((source / 'joint_steps.json').read_text())
        # The old KDL file has inner-loop update counts. The old runner stopped
        # on the first success/termination/truncation and logged the final flags.
        rows = [
            dict(
                step=joint['step'],
                env_input=joint['action'],
                physics_steps=joint['updates'],
                after=dict(
                    sim_time_s=joint['end_s'],
                    eef_world_m=joint['eef_m'],
                    eef_world_rotation=joint['eef_rotation'],
                    gripper_qpos_m=joint['gripper_m'],
                    bowl_world_m=motion['bowl_m'],
                ),
                is_success=report['success'] if i == len(actions) else False,
                terminated=report['terminated'] if i == len(actions) else False,
                truncated=report['truncated'] if i == len(actions) else False,
            )
            for i, (joint, motion) in enumerate(
                zip(original['steps'], report['motion'][1:], strict=True), 1
            )
        ]
        bridge = dict(ticks=original['ticks'], accepted_targets=original['accepted'])

    assert np.array_equal(actions, [row['env_input'] for row in rows])
    assert [row['step'] for row in rows] == list(range(1, len(actions) + 1))
    # 11B.1 predates ArmExecution. Count the observed submissions and returns.
    execution = report.get('execution')
    return report, actions, dict(
        source=str(source),
        scene={key: report[key] for key in SCENE},
        initial=original.get('initial'),
        attempts=execution['calls'] if execution else sum('submitted' in row for row in rows),
        completed=execution['completed'] if execution else sum('after' in row for row in rows),
        env_calls=len(rows),
        physics_steps=sum(row['physics_steps'] for row in rows),
        bridge=bridge,
        steps=rows,
    )


@contextmanager
def prepared(report, *, crisp=False):
    seed = report['seed']
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    with ExitStack() as stack:
        env, canonical = environment(report['suite'], None)
        stack.callback(env.close)
        with record_setup() as initialization:
            _, meta = run.prepare_scene(env, canonical, report['initial_state_id'], seed)
        if 'original_path' in report:
            assert initialization == report['original_path']['initialization']
        assert env.task_id == report['task_id']
        assert env.task_description == report['environment_task']
        probe = MotionProbe(env)
        steps = []
        env_step = env.step

        def record_step(action):
            steps.append(action.copy())
            return env_step(action)

        stack.enter_context(patch.object(env, 'step', side_effect=record_step))
        physics = stack.enter_context(patch.object(probe.sim, 'step', wraps=probe.sim.step))
        owner = ManagedArm(env, crisp=crisp)
        stack.callback(owner.close)
        yield env, probe, owner, meta, steps, physics


def bridge_counts(owner):
    return dict(ticks=owner.bridge.ticks, accepted_targets=owner.bridge.accepted_targets)


def advance(session, action, probe, env_inputs, physics):
    before = physics.call_count
    n = len(env_inputs)
    _, reward, done, cut, info = session.execute_step(
        action, epoch=session.epoch, step=session.completed,
    )
    assert len(env_inputs) == n + 1
    assert env_inputs[-1].dtype == np.float32
    return dict(
        step=session.completed,
        env_input=env_inputs[-1].tolist(),
        physics_steps=physics.call_count - before,
        after=snapshot(probe),
        reward=float(reward),
        is_success=bool(info['is_success']),
        terminated=bool(done),
        truncated=bool(cut),
    )


def ended(row):
    return row['is_success'] or row['terminated'] or row['truncated']


def replay(mode, report, actions):
    with prepared(report) as (_, probe, owner, meta, env_inputs, physics), ExitStack() as stack:
        initial = snapshot(probe)
        session = ArmExecution(owner.start(mode, profile='stop'), epoch=1)
        stack.callback(session.stop)
        rows = []
        for action in actions:
            row = advance(session, action, probe, env_inputs, physics)
            rows.append(row)
            if ended(row):
                break
        session.stop()
        bridge = bridge_counts(owner)
        assert bridge == dict(ticks=25 * len(rows), accepted_targets=len(rows))
        return dict(
            scene={key: meta[key] for key in SCENE},
            initial=initial,
            attempts=session.attempts,
            completed=session.completed,
            env_calls=len(env_inputs),
            physics_steps=physics.call_count,
            bridge=bridge,
            steps=rows,
        )


def compare(recorded, replayed):
    summary_fields = ('scene', 'attempts', 'completed', 'env_calls', 'physics_steps')
    if recorded['bridge']['ticks']:
        summary_fields += ('bridge',)
    summary = {
        key: dict(recorded=recorded[key], replayed=replayed[key])
        for key in summary_fields if recorded[key] != replayed[key]
    }
    if recorded['initial'] is not None:
        changes = {
            key: dict(recorded=value, replayed=replayed['initial'][key])
            for key, value in recorded['initial'].items()
            if key in replayed['initial'] and replayed['initial'][key] != value
        }
        if changes:
            summary['initial'] = changes

    first = None
    worst = {}
    for old, new in zip(recorded['steps'], replayed['steps']):
        fields = ('step', 'env_input', 'physics_steps', *OUTCOME)
        mismatches = [
            key for key in fields if key in old and old[key] != new[key]
        ]
        if old['after']['sim_time_s'] != new['after']['sim_time_s']:
            mismatches.append('sim_time_s')
        for key, measure in METRICS.items():
            a, b = old['after'][key], new['after'][key]
            value = float(measure(a, b))
            if a != b:
                mismatches.append(key)
            if key not in worst or value > worst[key]['max_error']:
                worst[key] = dict(max_error=value, step=new['step'])
        if first is None and mismatches:
            first = dict(step=new['step'], fields=mismatches)

    count = min(len(recorded['steps']), len(replayed['steps']))
    if first is None and len(recorded['steps']) != len(replayed['steps']):
        first = dict(step=count + 1, fields=['missing_step'])
    return dict(
        identical=not summary and first is None,
        summary_differences=summary,
        compared_steps=count,
        first_step_difference=first,
        max_errors=worst,
    )


def check_switching(report):
    with prepared(report) as (env, probe, owner, _, env_inputs, physics):
        action = np.array([0, 0, 0, 0, 0, 0, -1], dtype=np.float32)
        rows = []
        old = None

        def state():
            return dict(
                state_sha256=run.digest(probe.sim.get_state().flatten()),
                sim_time_s=float(probe.sim.data.time),
                env_calls=len(env_inputs),
                physics_steps=physics.call_count,
                **bridge_counts(owner),
            )

        with patch.object(env, 'reset', side_effect=AssertionError('reset during switch')):
            for epoch, mode in enumerate((*MODES, 'osc'), 1):
                boundary = state()
                assert env._env.sim is probe.sim
                session = ArmExecution(owner.start(mode, profile='stop'), epoch=epoch)
                try:
                    assert env._env.sim is probe.sim and state() == boundary
                    try:
                        owner.start('osc' if mode == 'kdl-jtc' else 'kdl-jtc')
                    except RuntimeError as exc:
                        assert 'busy' in str(exc)
                    else:
                        raise AssertionError('A second session obtained control')
                    if old is not None:
                        try:
                            old.backend.step(action)
                        except RuntimeError as exc:
                            assert 'stopped' in str(exc)
                        else:
                            raise AssertionError('Old backend executed after release')
                        try:
                            old.execute_step(action, epoch=old.epoch, step=old.completed)
                        except RuntimeError:
                            pass
                        else:
                            raise AssertionError('Stopped session accepted an action')
                        assert state() == boundary

                    row = advance(session, action, probe, env_inputs, physics)
                    assert not ended(row) and row['physics_steps'] == 25
                    assert row['env_input'] == action.tolist()
                    after_step = state()
                    ticks = after_step['ticks'] - boundary['ticks']
                    targets = after_step['accepted_targets'] - boundary['accepted_targets']
                    assert (ticks, targets) == (25, 1)
                finally:
                    session.stop()
                assert env._env.sim is probe.sim and state() == after_step
                rows.append(dict(
                    mode=mode, epoch=epoch, before_start=boundary, after_stop=after_step,
                    busy_rejected=True, stale_session_rejected=old is not None, action=row,
                ))
                old = session
        return dict(pid=owner.bridge.pid, switches=list(owner.bridge.switches), stages=rows)


def main():
    output = Path(mkdtemp(prefix='managed-replay-', dir=BASE))
    print('OUTPUT', output, flush=True)
    comparisons = {}
    for mode in MODES:
        report, actions, recorded = load_recording(mode)
        run.save_json(output / f'{mode}-recorded.json', recorded)
        replayed = replay(mode, report, actions)
        run.save_json(output / f'{mode}-replayed.json', replayed)
        comparisons[mode] = compare(recorded, replayed)
        run.save_json(output / 'comparison.json', comparisons)
        print(mode, json.dumps(comparisons[mode]), flush=True)

    osc_report = json.loads((SOURCE / 'osc/S-00-0-00/S/00/report.json').read_text())
    run.save_json(output / 'switching.json', check_switching(osc_report))
    if not all(comparison['identical'] for comparison in comparisons.values()):
        raise SystemExit('Managed replay differs from the recording. See comparison.json.')
    print('PASS', flush=True)


if __name__ == '__main__':
    main()

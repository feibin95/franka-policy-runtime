"""Compare the recorded OSC action sequence through the original and new LIBERO paths."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import random
from tempfile import mkdtemp
from unittest.mock import patch

import numpy as np
import torch

from scripts.phase06 import run
from scripts.phase11.motion import MotionProbe
from scripts.phase11.record_original import record_setup
from scripts.wam.driver import environment

BASE = run.ROOT / 'artifacts/phase11b'
SOURCE = BASE / 'original-M62SZei6/trial/S-00-0-00/S/00'
OUTCOME = ('reward', 'is_success', 'terminated', 'truncated')


def snapshot(probe):
    sim = probe.sim
    data = sim.data
    site = sim.model.site_name2id(probe.eef_site)
    return dict(
        sim_time_s=float(data.time),
        eef_world_m=data.site_xpos[site].tolist(),
        eef_world_rotation=data.site_xmat[site].reshape(3, 3).tolist(),
        gripper_qpos_m=data.qpos[probe.robot._ref_gripper_joint_pos_indexes].tolist(),
        bowl_world_m=data.body_xpos[probe.bowl_id].tolist(),
        plate_world_m=data.body_xpos[probe.plate_id].tolist(),
    )


def replay(baseline, actions, use_backend):
    seed = baseline['seed']
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    with ExitStack() as stack:
        env, canonical = environment(baseline['suite'], None)
        stack.callback(env.close)
        with record_setup() as initialization:
            _, meta = run.prepare_scene(env, canonical, baseline['initial_state_id'], seed)

        probe = MotionProbe(env)
        sim = probe.sim
        original = baseline['original_path']
        assert initialization == original['initialization']
        for key in ('initial_sha256', 'settled_sha256', 'initial_sim_s', 'observations', 'controller'):
            assert meta[key] == baseline[key], key
        assert env.task_id == baseline['task_id']
        assert env.task_description == baseline['environment_task']
        assert type(probe.robot).__name__ == original['robot']
        assert type(probe.gripper).__name__ == original['gripper']
        assert list(probe.goal) == original['goal']
        initial = snapshot(probe)
        assert initial == original['initial'], 'Settled arm, gripper or object pose changed'
        rows = []
        env_actions = []
        physics_calls = 0
        raw_feedback = None

        def env_step(action):
            nonlocal raw_feedback
            env_actions.append(action.copy())
            raw_feedback = original_step(action)
            return raw_feedback

        def sim_step(*args, **kwargs):
            nonlocal physics_calls
            result = original_sim_step(*args, **kwargs)
            physics_calls += 1
            return result

        original_step = env.step
        original_sim_step = sim.step
        stack.enter_context(patch.object(env, 'step', env_step))
        stack.enter_context(patch.object(sim, 'step', sim_step))
        session = None
        if use_backend:
            from robot_policy_demo.arm_execution import ArmExecution, LiberoOscBackend

            session = ArmExecution(LiberoOscBackend(env), epoch=1)
            stack.callback(session.stop)

        for index, action in enumerate(actions):
            before = physics_calls
            if session is None:
                feedback = env.step(action.copy())
            else:
                feedback = session.execute_step(action.copy(), epoch=1, step=index)
            assert len(env_actions) == index + 1
            assert env_actions[-1].dtype == np.float32 and np.array_equal(env_actions[-1], action)
            assert all(actual is expected for actual, expected in zip(feedback, raw_feedback, strict=True))
            _, reward, terminated, truncated, info = feedback
            row = dict(
                step=index + 1,
                env_input=env_actions[-1].tolist(),
                physics_steps=physics_calls - before,
                after=snapshot(probe),
                reward=float(reward),
                is_success=bool(info['is_success']),
                terminated=bool(terminated),
                truncated=bool(truncated),
            )
            rows.append(row)
            if row['is_success'] or terminated or truncated:
                break

        completed = session.completed if session is not None else None
        if session is not None:
            session.stop()
            session.stop()
            assert session.completed == completed == len(rows)
        assert len(env_actions) == len(rows) == len(actions)
        return dict(
            initialization=initialization, initial=initial, steps=rows,
            initial_sha256=meta['initial_sha256'], settled_sha256=meta['settled_sha256'],
            env_calls=len(env_actions), physics_calls=physics_calls, completed=completed,
        )


def rotation_error(a, b):
    if a == b:
        return 0.0
    relative = np.asarray(a) @ np.asarray(b).T
    skew = relative[[2, 0, 1], [1, 2, 0]] - relative[[1, 2, 0], [2, 0, 1]]
    return float(np.arctan2(np.linalg.norm(skew), np.trace(relative) - 1))


def compare(reference, candidate):
    fields = {
        'eef_m': ('eef_world_m', lambda a, b: np.linalg.norm(np.subtract(a, b))),
        'rotation_rad': ('eef_world_rotation', rotation_error),
        'gripper_m': ('gripper_qpos_m', lambda a, b: np.max(np.abs(np.subtract(a, b)))),
        'bowl_m': ('bowl_world_m', lambda a, b: np.linalg.norm(np.subtract(a, b))),
    }
    worst = {name: dict(value=0.0, step=None) for name in fields}
    for a, b in zip(reference['steps'], candidate['steps'], strict=True):
        for key in ('step', 'env_input', 'physics_steps', *OUTCOME):
            assert a[key] == b[key], (b['step'], key, a[key], b[key])
        assert a['after']['sim_time_s'] == b['after']['sim_time_s']
        for name, (key, metric) in fields.items():
            value = float(metric(a['after'][key], b['after'][key]))
            if worst[name]['step'] is None or value > worst[name]['value']:
                worst[name] = dict(value=value, step=b['step'])
    return worst


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--original-only', action='store_true')
    args = parser.parse_args()
    output = Path(mkdtemp(prefix='replay-', dir=BASE))
    print('OUTPUT', output, flush=True)

    baseline = json.loads((SOURCE / 'report.json').read_text())
    stored = baseline['original_path']
    actions = np.load(SOURCE / 'executed.npy', allow_pickle=False)
    assert actions.shape == (baseline['steps'], 7) and actions.dtype == np.float32
    assert np.isfinite(actions).all()
    assert np.array_equal(actions, [row['env_input'] for row in stored['steps']])
    np.save(output / 'executed.npy', actions)

    results = {}
    comparisons = {}
    names = ['original-1', 'original-2']
    if not args.original_only:
        names.append('new-backend')
    for name in names:
        report = replay(baseline, actions, use_backend=name == 'new-backend')
        results[name] = report
        run.save_json(output / f'{name}.json', report)
        comparisons[f'recorded_vs_{name}'] = compare(stored, report)
        print(name, report['env_calls'], report['physics_calls'], report['steps'][-1]['is_success'], flush=True)

    repeatability = compare(results['original-1'], results['original-2'])
    comparisons['original-1_vs_original-2'] = repeatability
    within_original_variation = None
    if 'new-backend' in results:
        new = compare(results['original-1'], results['new-backend'])
        comparisons['original-1_vs_new-backend'] = new
        within_original_variation = all(
            new[name]['value'] <= repeatability[name]['value'] for name in new
        )
    run.save_json(output / 'comparison.json', dict(
        source=str(SOURCE), comparisons=comparisons, within_original_variation=within_original_variation,
    ))
    print(json.dumps(comparisons, indent=2), flush=True)
    if within_original_variation is False:
        raise SystemExit('New backend trajectory exceeds original replay variation')


if __name__ == '__main__':
    main()

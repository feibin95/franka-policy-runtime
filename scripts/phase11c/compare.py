"""Compare two independent, synchronous, fixed-start SmolWAM rollouts."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.phase11c.audit import check_manager


def read(path):
    return json.loads(path.read_text())


def milestones(motion):
    def first(predicate, after=0):
        for row in motion[after + 1:]:
            if predicate(row):
                return {k: row[k] for k in ('step', 'bowl_m', 'gripper', 'contact')}

    close = first(lambda r: r['gripper']['command'] > 0)
    lift = first(lambda r: r['grasped'])
    opening = lambda r: r['gripper']['command'] < 0
    return dict(close=close, contact=first(lambda r: r['contact']['gripper_bowl']),
                lift=lift, first_open=close and first(opening, close['step']),
                open_after_lift=lift and first(opening, lift['step']),
                detached_after_lift=lift and first(lambda r: not r['contact']['gripper_bowl'], lift['step']),
                released_on_plate=first(lambda r: r['released_on_plate']),
                settled_on_plate=first(lambda r: r['settled_on_plate']))


def metrics(path, report, actions, geometry, jtc):
    n = report['steps']
    ex = report['execution']
    assert n == ex['calls'] == ex['completed'] == len(actions) == len(report['motion']) - 1
    assert not ex['unknown'] and not report['queue_after_stop'] and not report['pending_after_stop']
    if ex['backend'] == 'ManagedSession':
        check_manager(report, 'kdl-jtc' if jtc else 'osc')
    else:  # Historical 11C.5 reports
        assert ex['backend'] == ('KdlJtcBackend' if jtc else 'LiberoOscBackend')
    result = {k: report[k] for k in ('status', 'success', 'terminated', 'truncated', 'steps',
                                      'wall_s', 'simulation_s', 'execution', 'controller')}
    result.update(inferences=len(report['events']), milestones=milestones(report['motion']),
                  final=report['motion'][-1])
    if jtc:
        data = geometry
        rows = data['steps']
        assert len(set(data['joints'])) == 7
        assert data['accepted'] == n and data['ticks'] == 25 * n
        ticks = np.load(path / 'ticks.npz')
        assert len(ticks['q_rad']) == data['ticks']
        np.testing.assert_allclose(np.diff(ticks['time_s']), .002, atol=1e-10)
        error = np.abs(ticks['reference_rad'][24::25] - np.array([r['q_goal'] for r in rows]))
        result.update(max_ik_mm=1000*max(r['ik_error_m'] for r in rows),
                      max_ik_deg=float(np.rad2deg(max(r['ik_error_rad'] for r in rows))),
                      accepted_segments=n, next_segments=n - 1, ik_failures=0,
                      early_replacements=sum(r['updates'] < 25 for r in rows[:-1]),
                      max_final_reference_error_rad=float(error.max()),
                      max_joint_tracking_rad=max(r['joint_error_rad'] for r in rows))
        assert error.max() < 1e-9
    else:
        rows = report['original_path']['steps']
    assert n == len(rows)
    assert abs(report['simulation_s'] - .05*n) < 1e-7
    goals, tracking, qpos = [], [], []
    for i, (row, action) in enumerate(zip(rows, actions, strict=True)):
        assert row['step'] == i + 1 and row['updates' if jtc else 'physics_steps'] == 25
        if jtc:
            p, rot, target = row['before_m'], row['before_rotation'], row['goal_m']
            end, end_rot, joints = row['eef_m'], row['eef_rotation'], row['actual']
            assert row['action'] == action.tolist()
        else:
            p, rot, target = row['reference_world_m'], row['reference_rotation'], row['goal_world_m']
            after = row['after']
            end, end_rot, joints = after['eef_world_m'], after['eef_world_rotation'], after['arm_qpos_rad']
            assert row['submitted'] == row['env_input'] == action.tolist()
        if i == 0:
            result['first_delta_mm'] = (1000 * (np.asarray(end) - p)).tolist()
        # Independent reconstruction in world coordinates, using the measured OSC scales.
        delta = np.clip(action[:6].astype(float), -1, 1) * [.05, .05, .05, .5, .5, .5]
        if np.any(delta[3:]):
            expected_rot = Rotation.from_rotvec(delta[3:]).as_matrix() @ rot
        elif i:
            expected_rot = rows[i-1]['goal_rotation']
        else:
            expected_rot = rot
        R = np.asarray(row['goal_rotation'])
        def error(x, orientation):
            return [1000 * np.linalg.norm(np.asarray(x) - target),
                    np.rad2deg(Rotation.from_matrix(orientation @ R.T).magnitude())]
        goals.append(error(p + delta[:3], expected_rot))
        tracking.append(error(end, end_rot))
        qpos.append(joints)
    qpos = np.asarray(qpos)
    lower, upper = np.array(geometry['lower_rad']), np.array(geometry['upper_rad'])
    result.update(control_ticks=25*n, saturated_ticks=sum(r['saturated_ticks'] for r in rows),
                  steps_at_joint_limit=int(np.any((qpos <= lower) | (qpos >= upper), axis=1).sum()),
                  conversion_max_mm_deg=np.max(goals, axis=0).tolist(),
                  tracking_mean_mm_deg=np.mean(tracking, axis=0).tolist(),
                  tracking_max_mm_deg=np.max(tracking, axis=0).tolist())
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    root = parser.parse_args().root
    paths = [root / name / 'S-00-0-00/S/00' for name in ('osc', 'kdl-jtc')]
    a, b = [read(path / 'report.json') for path in paths]
    shared = ('backend', 'revision', 'code', 'model_sha256', 'config_sha256', 'device', 'dtype',
              'chunk_size', 'horizon', 'task', 'suite', 'task_id', 'environment_task', 'initial_state_id',
              'seed', 'mode', 'frequency', 'wall_frequency', 'budget', 'warmup', 'initial_sha256',
              'settled_sha256', 'observations', 'delay_ms', 'action_forward', 'prefetch_cap')
    for k in shared:
        assert a[k] == b[k], k
    inputs = [np.load(path / 'first.npz') for path in paths]
    for k in ('primary_image', 'wrist_image', 'proprio', 'text_features'):
        np.testing.assert_array_equal(inputs[0][k], inputs[1][k])
    x, y = [np.load(path / 'executed.npy') for path in paths]
    length = min(len(x), len(y))
    different = np.flatnonzero(np.any(x[:length] != y[:length], axis=1))
    geometry = read(paths[1] / 'joint_steps.json')
    result = dict(shared={k: a[k] for k in shared}, first_inputs_equal=True,
                  first_action_difference=int(different[0]+1) if len(different) else None,
                  osc=metrics(paths[0], a, x, geometry, False),
                  kdl_jtc=metrics(paths[1], b, y, geometry, True))
    (root / 'comparison.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    print(root / 'comparison.json', 'first unequal action', result['first_action_difference'])
    for key in ('osc', 'kdl_jtc'):
        row = result[key]
        print(key, row['status'], row['steps'], row['wall_s'], 'seconds', row['saturated_ticks'],
              'saturated ticks', row['tracking_mean_mm_deg'], 'mean tracking error (mm, deg)')


if __name__ == '__main__':
    main()

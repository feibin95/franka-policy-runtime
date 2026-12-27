"""Check a single JTC rollout directory or compare it with measured-start Stop."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from scripts.phase11c.audit import check_manager


def read(path):
    return json.loads(path.read_text())


def motion_metrics(report):
    motion = report['motion'][1:]

    def first(predicate, after=0):
        for row in motion:
            if row['step'] > after and predicate(row):
                return dict(step=row['step'], bowl_lift_m=row['bowl_lift_m'],
                            finger_gap_m=row['gripper']['finger_gap_m'])

    grasp = first(lambda row: row['grasped'])
    close = first(lambda row: row['gripper']['command'] > 0)
    opening = lambda row: row['gripper']['command'] < 0
    final = motion[-1]
    return dict(
        close=close,
        first_finger_contact=first(lambda row: row['contact']['gripper_bowl']),
        first_two_finger_contact=first(lambda row: row['contact']['two_finger_bowl']),
        grasp_lift=grasp,
        max_bowl_lift_m=max(row['bowl_lift_m'] for row in motion),
        open_after_close=close and first(opening, close['step']),
        open_after_grasp=grasp and first(opening, grasp['step']),
        detached_after_grasp=grasp and first(
            lambda row: not row['contact']['gripper_bowl'], grasp['step']),
        released_on_plate=first(lambda row: row['released_on_plate']),
        final_gripper_contact=final['contact']['gripper_bowl'],
        final_finger_gap_m=final['gripper']['finger_gap_m'],
        final_on_plate=final['on_plate'],
        final_settled_on_plate=final['settled_on_plate'],
    )


def episode(path, profile, report):
    manager = check_manager(report, 'kdl-jtc')
    data = read(path / 'joint_steps.json')
    rows = data['steps']
    n = report['steps']
    assert manager['jtc_profile'] == data['profile'] == profile
    assert report['frequency'] == 20 and data['duration_s'] == .05
    assert len(rows) == n == data['accepted'] == len(report['motion']) - 1
    assert data['ticks'] == manager['ticks'] == n * 25
    assert all(row['updates'] == 25 for row in rows)
    starts = np.array([row['start_s'] for row in rows])
    ends = np.array([row['end_s'] for row in rows])
    np.testing.assert_allclose(ends - starts, .05, rtol=0, atol=1e-8)
    np.testing.assert_allclose(starts[1:], ends[:-1], rtol=0, atol=1e-8)
    np.testing.assert_allclose(report['simulation_s'], n * .05, rtol=0, atol=1e-8)
    with np.load(path / 'ticks.npz') as ticks:
        time = ticks['time_s'].reshape(n, 25)
        np.testing.assert_allclose(time, starts[:, None] + np.arange(25) * .002,
                                   rtol=0, atol=1e-8)
        refs = ticks['reference_rad'].reshape(n, 25, 7)
        velocities = ticks['reference_velocity_rad_s'].reshape(n, 25, 7)
        q_error = np.abs(refs - ticks['q_rad'].reshape(n, 25, 7))
        dq_error = np.abs(velocities - ticks['dq_rad_s'].reshape(n, 25, 7))
        np.testing.assert_allclose(refs[:, -1], [row['q_goal'] for row in rows],
                                   rtol=0, atol=1e-12)
        nonzero = np.any(np.abs(velocities[:, -1]) > 1e-12, axis=1)
        seam = None
        if profile in ('hermite-zero', 'hermite'):
            q_start = np.array([row['start_q'] for row in rows])
            dq_start = np.array([row['start_velocity'] for row in rows])
            q_seam = q_start[1:] - refs[:-1, -1]
            dq_seam = dq_start[1:] - velocities[:-1, -1]
            np.testing.assert_allclose(q_seam, 0, rtol=0, atol=1e-12)
            np.testing.assert_allclose(dq_seam, 0, rtol=0, atol=1e-12)
            np.testing.assert_allclose(velocities[:, -1], [row['end_velocity'] for row in rows],
                                       rtol=0, atol=1e-12)
            if profile == 'hermite-zero':
                np.testing.assert_allclose(q_start[0], ticks['q_rad'][0], rtol=0, atol=1e-12)
                np.testing.assert_allclose(dq_start[0], ticks['dq_rad_s'][0], rtol=0, atol=1e-12)
                assert not nonzero.any()
                assert all(row['slope_source'] == 'zero_end_velocity' for row in rows)
            else:
                assert np.any(nonzero[:-1])  # Historical lookahead runs.
            # Measurements precede each physics tick. The next segment's first
            # measurement is the state after all 25 ticks of the preceding one.
            moving = np.any(np.abs(ticks['dq_rad_s'][25::25]) > 1e-6, axis=1)
            seam = dict(count=n - 1, nonzero_velocity_count=int(nonzero[:-1].sum()),
                        measured_moving_count=int(moving.sum()),
                        max_q_gap_rad=float(np.max(np.abs(q_seam), initial=0)),
                        max_dq_gap_rad_s=float(np.max(np.abs(dq_seam), initial=0)))
        else:
            np.testing.assert_allclose(velocities[:, -1], 0, rtol=0, atol=1e-12)
    saturated = sum(row['saturated_ticks'] for row in rows)
    return dict(
        libero={key: report[key] for key in ('status', 'success', 'terminated', 'truncated', 'steps')},
        duration_s=report['simulation_s'], ticks=manager['ticks'], targets=manager['targets'],
        nonzero_reference_endpoints=int(nonzero.sum()), continuous_reference_seams=seam,
        slope_sources=dict(Counter(row['slope_source'] for row in rows)),
        joint_tracking=dict(q_rms_rad=float(np.sqrt(np.mean(q_error**2))),
                            q_max_rad=float(q_error.max()),
                            dq_rms_rad_s=float(np.sqrt(np.mean(dq_error**2))),
                            dq_max_rad_s=float(dq_error.max()),
                            segment_end_q_max_rad=max(row['joint_error_rad'] for row in rows)),
        saturated_ticks=saturated, saturated_fraction=saturated / manager['ticks'],
        motion=motion_metrics(report),
    )


def compare(root, mode):
    trial = Path(f'{mode}-00-0-00') / mode / '00'
    if (root / trial).is_dir():
        report = read(root / trial / 'report.json')
        return {'hermite-zero': episode(root / trial, 'hermite-zero', report)}
    profiles = ('stop', 'hermite-zero' if (root / 'hermite-zero').is_dir() else 'hermite')
    paths = [root / profile / trial for profile in profiles]
    reports = [read(path / 'report.json') for path in paths]
    for key in ('initial_state_id', 'initial_sha256', 'settled_sha256', 'initial_sim_s',
                'model_sha256', 'seed'):
        assert reports[0][key] == reports[1][key], (mode, key)
    with np.load(paths[0] / 'first.npz') as stop, np.load(paths[1] / 'first.npz') as hermite:
        assert set(stop.files) == set(hermite.files)
        for key in stop.files:
            np.testing.assert_array_equal(stop[key], hermite[key], err_msg=key)
    return dict(
        same_initial_state_and_first_policy_chunk=True,
        **{profile: episode(path, profile, report)
           for profile, path, report in zip(profiles, paths, reports, strict=True)},
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    root = parser.parse_args().root
    result = dict(policy_hz=20, segment_s=.05, control_tick_s=.002, ticks_per_segment=25,
                  modes={mode: compare(root, mode) for mode in ('S', 'A')})
    payload = json.dumps(result, indent=2)
    (root / 'summary-hermite.json').write_text(payload + '\n')
    print(payload)


if __name__ == '__main__':
    main()

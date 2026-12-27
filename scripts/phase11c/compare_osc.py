"""Check same-input OSC replays against fresh synchronous closed-loop trials."""
import argparse
import json
from pathlib import Path

import numpy as np

from scripts.phase11c.audit import check_manager
from scripts.phase11c.check_hermite import motion_metrics, read
from scripts.phase11c.osc_hermite import DT, TICKS


def average_norm(x):
    return float(np.linalg.norm(x, axis=1).mean())


def metrics(trace, steps):
    # Tick k samples the actual state before applying the new reference.
    # Adjacent velocity differences straddle each switch at k = 25, 50, ...
    k = np.arange(TICKS, TICKS * steps, TICKS)
    reference, raw, state = trace['ref_m'], trace['target_m'], trace['actual_m']
    acceleration = np.diff(trace['velocity_m_s'][:steps*TICKS], axis=0) / DT
    return dict(
        steps=steps, seams=len(k),
        mean_reference_change_mm=1000 * average_norm(reference[k] - reference[k-1]),
        mean_acceleration_change_at_seam_m_s2=average_norm(acceleration[k] - acceleration[k-1]),
        mean_acceleration_change_all_ticks_m_s2=average_norm(np.diff(acceleration, axis=0)),
        mean_error_to_previous_target_mm=1000 * average_norm(state[k] - raw[k-1]),
        mean_torque_change_at_seam_nm=average_norm(trace['torque_nm'][k] - trace['torque_nm'][k-1]),
    )


def check_trace(path, steps, profile, chunk):
    with np.load(path / 'osc_ticks.npz') as data:
        rows = dict(data)
    assert len(rows['time_s']) == steps * TICKS
    np.testing.assert_allclose(np.diff(rows['time_s']), DT, atol=1e-10, rtol=0)
    assert all(np.isfinite(v).all() for v in rows.values())
    expected = (np.arange(1, steps + 1) % chunk != 0) & (profile == 'hermite')
    np.testing.assert_array_equal(rows['lookahead'], np.repeat(expected, TICKS))
    np.testing.assert_array_equal(rows['ref_m'][TICKS-1::TICKS], rows['target_m'][TICKS-1::TICKS])
    if profile == 'direct':
        np.testing.assert_array_equal(rows['ref_m'], rows['target_m'])
    return rows


def compare(root):
    baseline = read(root / 'baseline-check.json')
    assert baseline['identical']
    source = Path(baseline['source'])
    original = read(source / 'report.json')
    actions = np.load(source / 'executed.npy')
    chunk = original['chunk_size']
    summary = {}
    for profile, sub in [('direct', 'replay-a'), ('hermite-zero', 'replay-zero'), ('hermite', 'replay-c')]:
        path = root / profile / 'S-00-0-00/S/00'
        report = read(path / 'report.json')
        manager = check_manager(report, 'osc')
        assert manager['osc_profile'] == profile
        for key in ('initial_sha256', 'settled_sha256', 'model_sha256', 'seed', 'task',
                    'task_id', 'initial_state_id', 'mode', 'frequency', 'budget', 'dtype'):
            assert report[key] == original[key], key
        with np.load(source / 'first.npz') as ref, np.load(path / 'first.npz') as first:
            assert set(ref.files) == set(first.files)
            for key in ref.files:
                np.testing.assert_array_equal(ref[key], first[key])
        live = check_trace(path, report['steps'], profile, chunk)
        replay = read(root / sub / 'replay.json')
        steps = replay['steps']
        np.testing.assert_array_equal([s['env_input'] for s in steps], actions[:len(steps)])
        trace = check_trace(root / sub, len(steps), profile, chunk)
        assert min(report['steps'], len(steps)) >= chunk
        assert all(row['free'] for row in report['motion'][1:chunk+1])
        for key in trace:
            np.testing.assert_array_equal(trace[key][:chunk*TICKS], live[key][:chunk*TICKS])
        summary[profile] = dict(
            first_free_chunk=metrics(trace, chunk),
            replay=dict(success=steps[-1]['is_success'], **metrics(trace, len(steps))),
            closed_loop=dict(success=report['success'], status=report['status'], wall_s=report['wall_s'],
                             inferences=len(report['events']), ticks=manager['ticks'],
                             previews=int(live['lookahead'][::TICKS].sum()),
                             **metrics(live, report['steps']), **motion_metrics(report)),
        )
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    root = parser.parse_args().root
    summary = compare(root)
    (root / 'osc-summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
    for name, result in summary.items():
        live = result['closed_loop']
        print(name, result['first_free_chunk'], live['steps'], live['status'])

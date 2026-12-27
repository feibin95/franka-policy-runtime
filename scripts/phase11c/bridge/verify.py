"""Exercise the Jazzy bridge without advancing a plant.

Run from the repository root with a Python interpreter with NumPy and
`PYTHONPATH=. python scripts/phase11c/bridge/verify.py`.
"""
import csv
import json
from pathlib import Path
from tempfile import mkdtemp
import time

import numpy as np

from scripts.phase11c.jtc import ControlBridge


def verify_hermite(joints, q_initial, delta, urdf):
    duration = 0.05
    q_waypoints = (q_initial, q_initial + delta, q_initial - delta)
    dq_waypoints = (5 * delta, -10 * delta, 15 * delta)
    measured_q, measured_dq = q_initial + 0.5 * delta, -2 * delta
    max_q_error = max_dq_error = 0.0
    bridge = ControlBridge(joints, q_initial, urdf)
    try:
        bridge.switch('kdl-jtc', .5, measured_q, measured_dq)
        for segment in range(2):
            q0, q1 = q_waypoints[segment:segment + 2]
            dq0, dq1 = dq_waypoints[segment:segment + 2]
            for step in range(1, 26):
                stamp = .5 + (segment * 25 + step - 1) * .002
                if step == 1:
                    q_ref = bridge.update(
                        stamp, measured_q, measured_dq, q1, duration,
                        start_q=q0, start_velocity=dq0, end_velocity=dq1,
                    )
                else:
                    q_ref = bridge.update(stamp, measured_q, measured_dq)
                dq_ref = bridge.reference_velocity
                s = step / 25
                expected_q = q0 + (3 * s**2 - 2 * s**3) * (q1 - q0)
                expected_q += duration * ((s**3 - 2 * s**2 + s) * dq0 + (s**3 - s**2) * dq1)
                expected_dq = (6 * s - 6 * s**2) * (q1 - q0) / duration
                expected_dq += (3 * s**2 - 4 * s + 1) * dq0 + (3 * s**2 - 2 * s) * dq1
                np.testing.assert_allclose(q_ref, expected_q, rtol=0, atol=1e-12)
                np.testing.assert_allclose(dq_ref, expected_dq, rtol=0, atol=1e-12)
                max_q_error = max(max_q_error, float(np.max(np.abs(q_ref - expected_q))))
                max_dq_error = max(max_dq_error, float(np.max(np.abs(dq_ref - expected_dq))))
                assert bridge.ticks == segment * 25 + step
                assert bridge.accepted_targets == segment + 1
                if step == 13:
                    assert np.all(np.abs(dq_ref) > 0)
            np.testing.assert_array_equal(q_ref, q1)
            np.testing.assert_array_equal(dq_ref, dq1)
        bridge.switch('off', .6, measured_q, measured_dq)
    finally:
        bridge.close()
    return {
        "samples": 50,
        "max_position_error_rad": max_q_error,
        "max_velocity_error_rad_per_s": max_dq_error,
        "nonzero_midpoint_and_endpoint_velocities_verified": True,
    }


def main():
    output = Path("artifacts/phase11c")
    output.mkdir(parents=True, exist_ok=True)
    urdf = (output / "kin-arm.urdf").read_text()
    output = Path(mkdtemp(prefix='managed-bridge-', dir=output))
    print('OUTPUT', output, flush=True)
    joints = [f"robot0_joint{i}" for i in range(1, 8)]
    q_initial = np.array([0.05, -0.25, 0.1, -2.3, 0.13, 1.7, 0.55])
    delta = np.linspace(0.01, 0.07, 7)
    q = q_initial.copy()
    dq = np.zeros(7)
    bridge = ControlBridge(joints, q_initial, urdf)
    rows = []
    max_error = 0.0
    try:
        # Real STRICT request through controller_manager, not a Python pre-check.
        try:
            bridge.switch('both', 0.5, q, dq)
        except RuntimeError as exc:
            assert 'Controller switch rejected' in str(exc)
            assert not bridge.switches[-1]['accepted'] and bridge.mode == 'off'
            assert bridge.switches[-1]['active_count'] == 0
            assert bridge.switches[-1]['claimed_interfaces'] == 0
        else:
            raise AssertionError('Dual arm command was accepted')
        jtc_claim = bridge.switch('kdl-jtc', 0.5, q, dq)
        assert jtc_claim['active_count'] == 1 and jtc_claim['claimed_interfaces'] == 14
        for tick in range(76):
            stamp = 0.5 + tick * 0.002
            target = None
            if tick == 1:
                anchor, velocity, goal = q.copy(), dq.copy(), q_initial + delta
                target, start = goal, tick
            if tick == 26:
                # A changed measured state and velocity make a fallback to the
                # last desired vector independently detectable.
                q = q_initial + delta * 0.4
                dq = np.linspace(-0.01, -0.07, 7)
                anchor, velocity, goal = q.copy(), dq.copy(), q_initial - delta
                target, start = goal, tick
            begin = time.perf_counter_ns()
            reference = bridge.update(stamp, q, dq, target)
            elapsed_us = (time.perf_counter_ns() - begin) / 1000
            expected_count = (tick >= 1) + (tick >= 26)
            assert bridge.accepted_targets == expected_count
            assert bridge.ticks == tick + 1
            if expected_count == 0:
                expected = q
                expected_velocity = np.zeros(7)
            else:
                s = min((tick - start + 1) / 25, 1.0)
                expected = anchor + (3*s**2 - 2*s**3)*(goal - anchor)
                expected += (s**3 - 2*s**2 + s)*0.05*velocity
                expected_velocity = (6 * s - 6 * s**2) * (goal - anchor) / 0.05
                expected_velocity += (3 * s**2 - 4 * s + 1) * velocity
            np.testing.assert_allclose(reference, expected, rtol=0, atol=1e-12)
            np.testing.assert_allclose(bridge.reference_velocity, expected_velocity, rtol=0, atol=1e-12)
            max_error = max(max_error, float(np.max(np.abs(reference - expected))))
            rows.append([
                tick, f"{stamp:.3f}", bridge.accepted_targets, elapsed_us,
                *q, *dq, *([None] * 7 if target is None else target), *reference,
            ])
        pose = np.r_[0.1, 0.2, 1., np.eye(3).ravel()]
        osc_claim = bridge.switch('osc', .652, q, dq)
        assert osc_claim['active_count'] == 1 and osc_claim['claimed_interfaces'] == 12
        np.testing.assert_array_equal(bridge.update(.652, q, dq, pose), pose)
        np.testing.assert_array_equal(bridge.update(.654, q, dq), pose)
        # No old JTC command may leak into reactivation.
        q = q_initial + delta * .25
        dq.fill(0)
        bridge.switch('kdl-jtc', .656, q, dq)
        np.testing.assert_array_equal(bridge.update(.656, q, dq), q)
        np.testing.assert_array_equal(bridge.reference_velocity, np.zeros(7))
        bridge.switch('osc', .658, q, dq)
        pose[0] += .03
        np.testing.assert_array_equal(bridge.update(.658, q, dq, pose), pose)
        bridge.switch('off', .660, q, dq)
        try:
            bridge.update(.660, q, dq)
        except RuntimeError as exc:
            assert 'No active' in str(exc)
        else:
            raise AssertionError('Tick accepted with no active controller')
        assert bridge.ticks == 80 and bridge.accepted_targets == 4
        audit = dict(manager_pid=bridge.pid, switches=bridge.switches,
                     ticks=bridge.ticks, targets=bridge.accepted_targets)
    finally:
        bridge.close()

    # A new rollout starts holding its own initial state; the old JTC is gone.
    bridge = ControlBridge(joints, q_initial - 0.25 * delta, urdf)
    try:
        q = q_initial - 0.25 * delta
        bridge.switch('kdl-jtc', .5, q, np.zeros(7))
        np.testing.assert_array_equal(bridge.update(0.5, q, np.zeros(7)), q)
        np.testing.assert_array_equal(bridge.reference_velocity, np.zeros(7))
        bridge.switch('off', .502, q, np.zeros(7))
        assert bridge.accepted_targets == 0
    finally:
        bridge.close()

    with (output / "bridge-ticks.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow([
            "tick", "sim_time_s", "accepted_targets", "round_trip_us",
            *[f"{key}_{i}" for key in ("q", "dq", "goal", "reference") for i in range(1, 8)],
        ])
        writer.writerows(rows)
    elapsed = [row[3] for row in rows[1:]]
    summary = {
        "ticks": len(rows),
        "accepted_targets": 2,
        "max_spline_reference_error_rad": max_error,
        "state_at_replacement": "live measured q and dq",
        "reset_hold_verified": True,
        "round_trip_after_startup_us": {
            "median": float(np.median(elapsed)),
            "p95": float(np.percentile(elapsed, 95)),
            "max": max(elapsed),
        },
        "first_active_tick_us": rows[0][3],
        "management": audit,
        "explicit_hermite": verify_hermite(joints, q_initial, delta, urdf),
    }
    result = json.dumps(summary, indent=2)
    (output / "bridge-summary.json").write_text(result + "\n")
    print(result)


if __name__ == "__main__":
    main()

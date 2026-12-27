"""Measure the existing single-axis controller on the Robot's fixed simulation clock."""

import csv
import json
from math import sqrt
from pathlib import Path
from statistics import fmean

from robot_policy_demo.pd_controller import PDController
from robot_policy_demo.robot_interface import SimRobot
from robot_policy_demo.single_axis_dynamics import SingleAxisDynamics
from robot_policy_demo.system0 import System0


DT = SingleAxisDynamics.DT_SECONDS
PULSE_START = 6.0
PULSE_END = 6.2
PULSE_N = 2.0
POSITION_TOL = 0.01
SPEED_TOL = 0.01
MIN_HOLD = 0.50
WAYPOINTS = 10
SPACING_M = 0.01
ACTION_PERIOD = 0.05
TRAJECTORY_END = WAYPOINTS * ACTION_PERIOD
OUTPUT = Path(__file__).resolve().parents[1] / 'artifacts'


class PulseTestPlant(SingleAxisDynamics):
    """Inject an independent test force after the controller writes its command."""

    external_force = 0.0

    def set_force(self, newtons):
        super().set_force(newtons + self.external_force)


def run_trial(name):
    plant = PulseTestPlant() if name == 'disturbance' else SingleAxisDynamics()
    robot = SimRobot(dynamics=plant)
    system0 = System0(robot, PDController())
    if name == 'trajectory':
        # Fixed input, independent of the scheduler and ROS 2.
        period = round(ACTION_PERIOD / DT)
        times = [i * period * DT for i in range(WAYPOINTS + 1)]
        positions = [0.0]
        for _ in range(WAYPOINTS):
            positions.append(positions[-1] + SPACING_M)
        system0.set_trajectory(times, positions)
    else:
        system0.hold(1.0)
    samples = []
    steps = round((12.0 if name == 'disturbance' else 8.0) / DT)
    for tick in range(steps + 1):
        t = round(tick * DT, 10)
        position, velocity = robot.read()
        ref_position, ref_velocity = system0.sample(t)
        control_force = external_force = None  # Final observation has no following interval.
        if tick < steps:
            external_force = 0.0
            if name == 'disturbance':
                external_force = PULSE_N if PULSE_START <= t < PULSE_END else 0.0
                plant.external_force = external_force
            control_force = system0.step(t)
        samples.append(dict(time_s=t, reference_position_m=ref_position,
                            actual_position_m=position, reference_velocity_m_s=ref_velocity,
                            actual_velocity_m_s=velocity, position_error_m=ref_position - position,
                            control_force_N=control_force, external_force_N=external_force))
    return samples


def error_metrics(rows):
    errors = [r['position_error_m'] for r in rows]
    return dict(peak_abs_error_m=max(map(abs, errors)),
                rmse_m=sqrt(fmean(e * e for e in errors)))


def settle_delay(rows, target):
    """Return entry time relative to window start, requiring residence to its end."""
    entry = None
    for row in rows:
        if (abs(target - row['actual_position_m']) <= POSITION_TOL
                and abs(row['actual_velocity_m_s']) <= SPEED_TOL):
            if entry is None:
                entry = row['time_s']
        else:
            entry = None
    if entry is not None and round(rows[-1]['time_s'] - entry, 10) >= MIN_HOLD:
        return round(entry - rows[0]['time_s'], 10)
    return None


def metrics(name, rows):
    target = rows[-1]['reference_position_m']
    settle_from = TRAJECTORY_END if name == 'trajectory' else 0.0
    settle_to = PULSE_START if name == 'disturbance' else rows[-1]['time_s']
    result = dict(
        **error_metrics(rows), sample_count=len(rows), duration_s=rows[-1]['time_s'],
        max_overshoot_m=max(0.0, max(r['actual_position_m'] - target for r in rows)),
        settling_window_s=[settle_from, settle_to],
        settling_time_s=settle_delay([r for r in rows if settle_from <= r['time_s'] <= settle_to],
                                     target),
        recovery_time_s=None, final_position_m=rows[-1]['actual_position_m'],
        final_velocity_m_s=rows[-1]['actual_velocity_m_s'])
    if name == 'trajectory':
        moving = [r for r in rows if r['time_s'] <= TRAJECTORY_END]
        ticks_per_waypoint = round(ACTION_PERIOD / DT)
        result['motion_phase'] = dict(**error_metrics(moving), end_s=TRAJECTORY_END,
                                      end_actual_position_m=moving[-1]['actual_position_m'],
                                      end_actual_velocity_m_s=moving[-1]['actual_velocity_m_s'])
        result['waypoints'] = [{k: r[k] for k in ('time_s', 'reference_position_m',
                                                  'actual_position_m', 'position_error_m')}
                               for r in moving[ticks_per_waypoint::ticks_per_waypoint]]
    if name == 'disturbance':
        affected = [r for r in rows if r['time_s'] >= PULSE_START]
        peak = max(affected, key=lambda r: abs(r['position_error_m']))
        result['disturbance_phase'] = dict(**error_metrics(affected), peak_time_s=peak['time_s'],
                                           peak_position_m=peak['actual_position_m'])
        result['recovery_time_s'] = settle_delay([r for r in affected if r['time_s'] >= PULSE_END],
                                                 target)
    return result


def main():
    traces = {name: run_trial(name) for name in ('static', 'trajectory', 'disturbance')}
    OUTPUT.mkdir(exist_ok=True)
    with (OUTPUT / 'system0-performance.csv').open('w', newline='') as out:
        writer = csv.DictWriter(out, fieldnames=['experiment', *traces['static'][0]])
        writer.writeheader()
        for name, rows in traces.items():
            writer.writerows(dict(experiment=name, **r) for r in rows)
    default_pd = PDController()
    report = dict(
        dt_s=DT, mass_kg=SingleAxisDynamics().mass, kp=default_pd.kp, kd=default_pd.kd,
        waypoint_count=WAYPOINTS, waypoint_spacing_m=SPACING_M, waypoint_period_s=ACTION_PERIOD,
        pulse=dict(start_s=PULSE_START, end_exclusive_s=PULSE_END, force_N=PULSE_N),
        position_tolerance_m=POSITION_TOL, speed_tolerance_m_s=SPEED_TOL, min_hold_s=MIN_HOLD,
        definitions=dict(
            sample='Position and velocity at t. Forces apply over the next 10 ms; the last sample is state only.',
            error='Reference minus actual position. Peak and RMS use all samples in the stated window.',
            overshoot='Largest positive excursion above the final target over the full run, clipped at zero.',
            settling='Seconds from the start of the settling window to entry into both bands, staying to the end for at least min_hold_s.',
            recovery='Same criterion measured from pulse removal. Null for trials without a pulse or if not recovered.'),
        experiments={name: metrics(name, rows) for name, rows in traces.items()})
    with (OUTPUT / 'system0-performance.json').open('w') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')


if __name__ == '__main__':
    main()

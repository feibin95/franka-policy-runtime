# /// script
# requires-python = ">=3.12"
# dependencies = ["matplotlib==3.10.8"]
# ///
"""Reproduce a same-clock comparison of discrete and interpolated targets.

Run with: PYTHONPATH=src/robot_policy_demo uv run scripts/compare_trajectory_tracking.py
Each row is the state at time t before the force for [t, t + 0.01) is applied.
"""

import csv
import json
import math
from bisect import bisect_right
from pathlib import Path

from robot_policy_demo.pd_controller import PDController
from robot_policy_demo.single_axis_dynamics import SingleAxisDynamics
from robot_policy_demo.system0 import track_step
from robot_policy_demo.trajectory_interpolator import TrajectoryInterpolator

DT = SingleAxisDynamics.DT_SECONDS
TIMES = tuple(i * 0.05 for i in range(11))
POSITIONS = (0.0, 0.003, 0.011, 0.016, 0.030, 0.039,
             0.054, 0.061, 0.076, 0.086, 0.100)
END_TIME = 8.0
OUTPUT = Path(__file__).resolve().parents[1] / 'artifacts'


def discrete_reference(t):
    """Hold the most recently arrived absolute target; no velocity feedforward."""
    index = max(0, min(bisect_right(TIMES, t + 1e-10) - 1, len(TIMES) - 1))
    return POSITIONS[index], 0.0


def run():
    interpolator = TrajectoryInterpolator(TIMES, POSITIONS)
    def interpolated_reference(t):
        if t >= TIMES[-1]:
            return POSITIONS[-1], 0.0
        return interpolator.sample(t)

    references = {'discrete': discrete_reference, 'interpolated': interpolated_reference}
    plants = {name: SingleAxisDynamics(mass=1.0) for name in references}
    controllers = {name: PDController(kp=4.0, kd=4.0) for name in references}
    traces = {name: [] for name in references}
    steps = round(END_TIME / DT)
    for tick in range(steps + 1):
        t = round(tick * DT, 10)
        for name, reference in references.items():
            plant = plants[name]
            position, velocity = plant.get_state()
            ref_position, ref_velocity = reference(t)
            force = (track_step(plant, controllers[name], reference, t)
                     if tick < steps else None)
            traces[name].append(dict(time_s=t, reference_position_m=ref_position,
                                     reference_velocity_m_s=ref_velocity,
                                     actual_position_m=position, actual_velocity_m_s=velocity,
                                     applied_force_N=force))
    return traces


def metrics(traces):
    result = {}
    for name, samples in traces.items():
        # RMSE and peak use each controller's own reference, sampled over the
        # complete run, including the final hold. Waypoints are common targets.
        errors = [row['actual_position_m'] - row['reference_position_m'] for row in samples]
        points = []
        for t, target in zip(TIMES[1:], POSITIONS[1:]):
            row = samples[round(t / DT)]
            points.append(dict(time_s=t, target_position_m=target,
                               actual_position_m=row['actual_position_m'],
                               actual_velocity_m_s=row['actual_velocity_m_s'],
                               error_m=row['actual_position_m'] - target))
        result[name] = dict(reference_rmse_m=math.sqrt(sum(x*x for x in errors) / len(errors)),
                            reference_peak_abs_error_m=max(map(abs, errors)),
                            waypoint_rmse_m=math.sqrt(sum(p['error_m']**2 for p in points) / len(points)),
                            waypoint_peak_abs_error_m=max(abs(p['error_m']) for p in points),
                            waypoint_errors=points,
                            final_position_m=samples[-1]['actual_position_m'],
                            final_velocity_m_s=samples[-1]['actual_velocity_m_s'])
    return result


def plot(traces, stats):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    colors = {'discrete': '#ba6329', 'interpolated': '#007b87'}
    fig, axes = plt.subplots(3, 2, figsize=(13, 8), sharex='col',
                             gridspec_kw={'width_ratios': [2, 1]})
    for col, limit in enumerate(((0, 1.2), (0, END_TIME))):
        for name, rows in traces.items():
            t = [r['time_s'] for r in rows]
            axes[0, col].plot(t, [r['actual_position_m'] for r in rows], color=colors[name],
                              lw=2, label=f'{name} actual')
            axes[0, col].plot(t, [r['reference_position_m'] for r in rows], color=colors[name],
                              lw=1.2, ls='--', alpha=.85, label=f'{name} reference',
                              drawstyle='steps-post' if name == 'discrete' else 'default')
            axes[1, col].plot(t, [r['actual_velocity_m_s'] for r in rows], color=colors[name], lw=2)
            axes[1, col].plot(t, [r['reference_velocity_m_s'] for r in rows], color=colors[name],
                              lw=1.2, ls='--', alpha=.85)
            axes[2, col].stairs([r['applied_force_N'] for r in rows[:-1]], t,
                                color=colors[name], lw=1.5, baseline=None)
        axes[0, col].scatter(TIMES, POSITIONS, marker='o', s=17, color='#27313a',
                             zorder=4, label='common waypoints')
        for ax in axes[:, col]:
            ax.set_xlim(*limit)
            ax.grid(alpha=.23)
            ax.spines[['top', 'right']].set_visible(False)
        axes[2, col].set_xlabel('Time (s)')
    for ax, label in zip(axes[:, 0], ('Position (m)', 'Velocity (m/s)', 'Applied force (N)')):
        ax.set_ylabel(label)
    axes[0, 0].set_title('Target arrival and response', loc='left')
    axes[0, 1].set_title('Full run and final hold', loc='left')
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc='upper center', ncol=5,
               bbox_to_anchor=(.5, .93), frameon=False, fontsize=9)
    fig.suptitle('Same waypoints, two reference strategies', x=.07, ha='left', fontsize=17, weight='bold')
    caption = 'Own-reference RMSE / peak (mm): ' + '   |   '.join(
        f'{name}: {s["reference_rmse_m"]*1000:.2f} / {s["reference_peak_abs_error_m"]*1000:.2f}'
        for name, s in stats.items())
    caption += '\nCommon-waypoint RMSE / peak (mm): ' + '   |   '.join(
        f'{name}: {s["waypoint_rmse_m"]*1000:.2f} / {s["waypoint_peak_abs_error_m"]*1000:.2f}'
        for name, s in stats.items())
    fig.text(.07, .02, caption, fontsize=9)
    fig.tight_layout(rect=(.04, .09, .99, .89))
    fig.savefig(OUTPUT / 'trajectory-tracking.png', dpi=160)
    plt.close(fig)


def main():
    traces = run()
    stats = metrics(traces)
    OUTPUT.mkdir(exist_ok=True)
    with (OUTPUT / 'trajectory-tracking.csv').open('w', newline='', encoding='utf-8') as out:
        writer = csv.DictWriter(out, fieldnames=['strategy', *next(iter(traces.values()))[0]])
        writer.writeheader()
        for name, rows in traces.items():
            writer.writerows({'strategy': name, **row} for row in rows)
    with (OUTPUT / 'trajectory-tracking.json').open('w', encoding='utf-8') as out:
        json.dump(dict(dt_s=DT, duration_s=END_TIME, mass_kg=1.0, kp=4.0, kd=4.0,
                       waypoint_times_s=TIMES, waypoint_positions_m=POSITIONS,
                       metric_definition='Own-reference errors cover all samples including hold; waypoint errors compare actual positions to the same original targets at their timestamps.',
                       strategies=stats), out, indent=2)
    plot(traces, stats)
    for suffix in ('png', 'csv', 'json'):
        print(OUTPUT / f'trajectory-tracking.{suffix}')


if __name__ == '__main__':
    main()

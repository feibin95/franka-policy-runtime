# /// script
# requires-python = ">=3.12"
# dependencies = ["matplotlib==3.10.8"]
# ///
"""Compare P and PD tracking of a one-metre step on the same 100 Hz clock."""

import csv
from pathlib import Path
from time import monotonic, sleep

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from robot_policy_demo.pd_controller import PDController
from robot_policy_demo.single_axis_dynamics import SingleAxisDynamics
from robot_policy_demo.system0 import control_step


TARGET_M = 1.0
STEPS = 800
OUTPUT = Path(__file__).resolve().parents[1] / 'artifacts'


def run():
    controllers = {'P': PDController(kd=0.0), 'PD': PDController()}
    plants = {name: SingleAxisDynamics() for name in controllers}
    # Positions and velocities are end-of-step samples; force covers the preceding interval.
    traces = {name: [(0.0, *plant.get_state(), None)] for name, plant in plants.items()}
    start = monotonic()
    for tick in range(1, STEPS + 1):
        t = tick * SingleAxisDynamics.DT_SECONDS
        sleep(max(0.0, start + t - monotonic()))
        for name, plant in plants.items():
            force = control_step(plant, controllers[name], TARGET_M)
            traces[name].append((t, *plant.get_state(), force))
    elapsed = monotonic() - start
    print(f'{STEPS} ticks per controller in {elapsed:.3f} s ({STEPS / elapsed:.2f} Hz)')
    return traces


def plot(traces):
    fig, axes = plt.subplots(3, sharex=True, figsize=(9.0, 7.2))
    fig.subplots_adjust(left=0.12, right=0.97, top=0.84, bottom=0.10, hspace=0.23)
    colors = {'P': '#ad530c', 'PD': '#086e88'}
    for name, samples in traces.items():
        time_s, position, velocity, force = zip(*samples)
        style = dict(color=colors[name], linewidth=2.2)
        axes[0].plot(time_s, position, label=name + ('   Kd = 0' if name == 'P' else '   Kd = 4'),
                     **style)
        axes[1].plot(time_s, velocity, **style)
        axes[2].stairs(force[1:], time_s, baseline=None, **style)
    axes[0].axhline(TARGET_M, color='#505764', linestyle='--', linewidth=1.2, label='Target   1 m')
    for axis, ylabel in zip(axes, ('Position (m)', 'Velocity (m/s)', 'Force (N)')):
        axis.set_ylabel(ylabel)
        axis.grid(axis='y', color='#dae0e3', linewidth=0.8)
        axis.spines[['top', 'right']].set_visible(False)
        axis.margins(x=0, y=0.12)
    axes[-1].set_xlabel('Simulation time (s)')
    fig.suptitle('P and PD response to a 1 m position step', x=0.12, y=0.965,
                 ha='left', fontsize=17, weight='semibold')
    fig.legend(*axes[0].get_legend_handles_labels(), loc='upper left', ncols=3,
               bbox_to_anchor=(0.11, 0.918), frameon=False)
    fig.savefig(OUTPUT / 'system0-response.png', dpi=160)
    plt.close(fig)


def main():
    traces = run()
    OUTPUT.mkdir(exist_ok=True)
    with (OUTPUT / 'system0-response.csv').open('w', newline='', encoding='utf-8') as out:
        writer = csv.writer(out)
        writer.writerow(['controller', 'time_s', 'position_m', 'velocity_m_s', 'applied_force_N'])
        for name, samples in traces.items():
            for t, position, velocity, force in samples:
                writer.writerow([name, f'{t:.2f}', position, velocity, force])
    plot(traces)
    print(OUTPUT / 'system0-response.csv')
    print(OUTPUT / 'system0-response.png')


if __name__ == '__main__':
    main()

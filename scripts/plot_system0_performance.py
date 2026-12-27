# /// script
# requires-python = ">=3.12"
# dependencies = ["matplotlib==3.10.8"]
# ///
"""Render the three System 0 experiments from a CSV as a performance report."""

import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


EXPERIMENTS = ('static', 'trajectory', 'disturbance')
FIELDS = ('time_s', 'reference_position_m', 'actual_position_m',
          'reference_velocity_m_s', 'actual_velocity_m_s', 'position_error_m',
          'control_force_N', 'external_force_N')
WINDOWS = {'static': (0, 8), 'trajectory': (0, 2.5), 'disturbance': (5.8, 10.5)}


def read_csv(path):
    traces = {name: {field: [] for field in FIELDS} for name in EXPERIMENTS}
    with path.open(newline='', encoding='utf-8-sig') as source:
        reader = csv.DictReader(source)
        missing = set(('experiment', *FIELDS)) - set(reader.fieldnames or ())
        if missing:
            raise ValueError('Missing CSV columns: ' + ', '.join(sorted(missing)))
        for line, row in enumerate(reader, start=2):
            name = row['experiment'].strip()
            if name not in traces:
                raise ValueError(f'Unknown experiment {name!r} on line {line}')
            try:
                values = {
                    field: (math.nan if field in ('control_force_N', 'external_force_N')
                            and not row[field].strip() else float(row[field]))
                    for field in FIELDS
                }
            except (TypeError, ValueError) as exc:
                raise ValueError(f'Invalid numeric value on line {line}') from exc
            for field, value in values.items():
                traces[name][field].append(value)
    for name, trace in traces.items():
        if not trace['time_s']:
            raise ValueError(f'No samples for experiment {name!r}')
    return traces


def plot(traces, output):
    fig, axes = plt.subplots(4, 3, figsize=(16, 12), sharex='col',
                             constrained_layout=True)
    labels = ('Position (m)', 'Velocity (m/s)', 'Position error (m)', 'Force (N)')
    for col, name in enumerate(EXPERIMENTS):
        full_trace = traces[name]
        start, end = WINDOWS[name]
        # Autoscaling must see only the displayed window, especially after the
        # disturbance: the initial step is much larger than the recovery error.
        indices = [i for i, t in enumerate(full_trace['time_s']) if start <= t <= end]
        trace = {field: [values[i] for i in indices] for field, values in full_trace.items()}
        t = trace['time_s']
        ax = axes[:, col]
        ax[0].plot(t, trace['reference_position_m'], '--', color='#4c5663',
                   label='Reference', linewidth=1.5)
        ax[0].plot(t, trace['actual_position_m'], color='#087c9b', label='Actual', linewidth=1.7)
        if name == 'trajectory':
            ax[0].scatter([i * 0.05 for i in range(1, 11)],
                          [i * 0.01 for i in range(1, 11)], s=20,
                          facecolors='white', edgecolors='#4c5663',
                          label='Waypoints', zorder=3)
        ax[1].step(t, trace['reference_velocity_m_s'], '--', where='post', color='#4c5663',
                   label='Reference', linewidth=1.5)
        ax[1].plot(t, trace['actual_velocity_m_s'], color='#087c9b', label='Actual', linewidth=1.7)
        ax[2].plot(t, trace['position_error_m'], color='#a94e16', linewidth=1.6)
        ax[2].axhline(0, color='#717983', linewidth=0.8)
        ax[3].plot(t, trace['control_force_N'], color='#4262a5', label='PD control',
                   linewidth=1.5, drawstyle='steps-post')
        if name == 'disturbance':
            ax[3].plot(t, trace['external_force_N'], color='#c64d36', linestyle='--',
                       label='External force', linewidth=1.5, drawstyle='steps-post')
            for panel in ax:
                panel.axvspan(6, 6.2, color='#e59958', alpha=0.22)
            ax[0].text(0.42, 0.58, '+2 N pulse, 6.00–6.20 s', transform=ax[0].transAxes,
                       fontsize=9, color='#9b471d', va='bottom')
        ax[0].set_title(f'{name.capitalize()}  |  shown {start:g}–{end:g} s',
                        fontsize=12, weight='semibold')
        for row, panel in enumerate(ax):
            panel.set_xlim(start, end)
            panel.grid(color='#dce2e6', linewidth=0.7)
            panel.spines[['top', 'right']].set_visible(False)
            if col == 0:
                panel.set_ylabel(labels[row])
        ax[-1].set_xlabel('Time (s)')
        ax[0].legend(loc='upper right' if name == 'disturbance' else 'lower right',
                     fontsize=8, frameon=False)
        ax[1].legend(loc='upper right', fontsize=8, frameon=False)
        ax[3].legend(loc='upper right', fontsize=8, frameon=False)
    fig.suptitle('System 0 control performance', fontsize=17, weight='semibold')
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path, help='Input experiment CSV')
    parser.add_argument('png', type=Path, help='Output report PNG')
    args = parser.parse_args()
    plot(read_csv(args.csv), args.png)
    print(args.png)


if __name__ == '__main__':
    main()

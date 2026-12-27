# /// script
# requires-python = ">=3.12"
# dependencies = ["matplotlib==3.10.8"]
# ///
"""Plot the feedback captured by verify-controllers, without replaying the simulation."""

import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.lines import Line2D


ROOT = Path(__file__).resolve().parents[1] / 'artifacts' / 'controllers'
STYLES = {
    'forward_position': ('Forward Position', '#bd5608', (0, (4, 2))),
    'jtc_position': ('JTC Position', '#2566bd', '-'),
    'jtc_effort': ('JTC Effort', '#027b69', '-'),
}


def plot(data):
    font = FontProperties(fname='/System/Library/Fonts/STHeiti Light.ttc').get_name()
    ink, grey = '#10273c', '#455c70'
    plt.rcParams.update({'font.family': [font, 'DejaVu Sans'], 'axes.unicode_minus': False,
                         'text.color': ink, 'axes.labelcolor': grey, 'axes.titlecolor': ink,
                         'xtick.color': grey, 'ytick.color': grey, 'font.size': 11})
    fig, axes = plt.subplots(2, 2, figsize=(12.4, 7.9))
    fig.subplots_adjust(left=.079, right=.972, bottom=.114, top=.775, wspace=.235, hspace=.54)
    fig.text(.055, .935, '三种控制器如何跟踪同一条轨迹', fontsize=22, weight='bold')
    fig.text(.055, .884, '单轴仿真    /    1 kg    /    每 50 ms 前进 10 mm，共 10 步    /    控制周期 10 ms',
             color=grey, fontsize=12)
    fig.legend(handles=[Line2D([], [], color=c, ls=ls, lw=2.8, label=label)
                        for label, c, ls in STYLES.values()], ncol=3, frameon=False,
               loc='upper right', bbox_to_anchor=(.985, .973), fontsize=11)
    ref, force, actual, velocity = axes.flat
    for ax, title, label, end, ticks in [
        (ref, '参考位置  ·  两种 JTC 的曲线重合', 'mm', .20, [0, .05, .1, .15, .2]),
        (force, '实际施加的力', 'N', .8, [0, .2, .4, .6, .8]),
        (actual, '实际位置  ·  末点为 100 mm', 'mm', 3, [0, .5, 1, 1.5, 2, 2.5, 3]),
        (velocity, '实际速度', 'm/s', 3, [0, .5, 1, 1.5, 2, 2.5, 3]),
    ]:
        ax.set_title(title, fontsize=14, pad=13, loc='left')
        ax.set(xlabel='仿真时间 (s)', ylabel=label, xlim=(0, end), xticks=ticks)
        ax.grid(axis='y', color='#dfe7ec', linewidth=.8)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=7)
        ax.set_axisbelow(True)
        if end > .5:
            ax.axvspan(0, .5, color='#eff4f9', zorder=-1)
            ax.axvline(.5, lw=1, ls=':', color='#8498aa')
    actual.axhline(100, color='#899dac', ls=':', lw=1.2)
    for key in ('jtc_effort', 'jtc_position', 'forward_position'):
        rows = data['traces'][key]
        times = [r['time_s'] for r in rows]
        _, color, style = STYLES[key]
        line = dict(color=color, ls=style, lw=2.15)
        if key != 'jtc_effort':
            ref.plot(times, [r['reference_position_m'] * 1000 for r in rows], **line,
                     drawstyle='steps-post' if key == 'forward_position' else 'default')
        # force[k] applied over [t[k-1], t[k]]; show each applied interval.
        force.stairs([r['control_force_N'] for r in rows[1:]], times, baseline=None, **line)
        actual.plot(times, [r['actual_position_m'] * 1000 for r in rows], **line)
        velocity.plot(times, [r['actual_velocity_m_s'] for r in rows], **line)
    ref.set(ylim=(-2, 44), yticks=[0, 10, 20, 30, 40])
    ref.scatter(data['waypoint_times_s'][:4], [1000*p for p in data['waypoint_positions_m'][:4]],
                s=26, zorder=4, color=ink, clip_on=False)
    fig.text(.055, .021, '黑点表示原始目标。浅蓝色区域为轨迹执行期，0.50 s 之后保持最后一个目标。两种位置模式均由模拟驱动器计算力。',
             fontsize=10.5, color=grey)
    fig.savefig(ROOT / 'tracking.png', dpi=145, facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    plot(json.loads((ROOT / 'tracking.json').read_text()))

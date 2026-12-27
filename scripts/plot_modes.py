# /// script
# requires-python = ">=3.12"
# dependencies = ["matplotlib==3.10.8"]
# ///
"""Plot recorded JointState samples between allocation and release of the slider."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties


def plot(path):
    report = json.loads(path.read_text())
    trace = report['trace']
    switches = {event['name']: event for event in report['switches']}
    start = switches['两轴独立分配']['end']
    end = switches['释放滑轨但保留转轴力矩']['begin']
    t = [row['time_s'] - trace[start]['time_s'] for row in trace[start:end + 1]]

    def at(event):
        return t[switches[event]['end'] - start]

    edges = [0, at('转轴位置移交速度'), at('转轴速度移交力矩'), t[-1]]
    phases = [('位置    0.9 rad', '#dceafb'), ('速度    −0.75 rad/s', '#ffecd2'),
              ('力矩    0 → 2 N·m', '#d8f3eb')]
    font = FontProperties(fname='/System/Library/Fonts/STHeiti Light.ttc').get_name()
    ink, muted = '#162f47', '#486076'
    plt.rcParams.update({'font.family': [font, 'DejaVu Sans'], 'axes.unicode_minus': False,
                         'text.color': ink, 'ytick.color': muted, 'xtick.color': muted,
                         'axes.labelcolor': muted, 'font.size': 11})
    fig, axes = plt.subplots(3, 1, figsize=(11.2, 7.0), sharex=True)
    fig.subplots_adjust(left=.148, right=.956, top=.77, bottom=.14, hspace=.14)
    title = 'MuJoCo' if report['plant'] == 'mujoco' else '简化动力学'
    fig.text(.053, .93, '转轴换了两次控制模式，滑轨继续前进', fontsize=20, weight='bold')
    fig.text(.054, .875, f'{title}    /    双关节实测    /    滑轨速度目标保持 0.45 m/s', color=muted, fontsize=12)
    for x, y, (label, color) in zip(edges, edges[1:], phases):
        axes[0].text((x + y) / 2, 1.11, label, transform=axes[0].get_xaxis_transform(),
                     horizontalalignment='center', fontsize=12, weight='bold')
        for ax in axes:
            ax.axvspan(x, y, color=color, alpha=.68, linewidth=0)
    for ax, joint, key, label, color in [
        (axes[0], 'wrist', 'velocity', '转轴角速度\nrad/s', '#194f91'),
        (axes[1], 'wrist', 'effort', '转轴力矩\nN·m', '#b54f10'),
        (axes[2], 'axis', 'velocity', '滑轨速度\nm/s', '#007969'),
    ]:
        ax.plot(t, [row[joint][key] for row in trace[start:end + 1]],
                color=color, lw=2.5, drawstyle='steps-post' if key == 'effort' else 'default')
        ax.text(-.075, .5, label, transform=ax.transAxes, ha='right', va='center', linespacing=1.5)
        ax.set_xlim(0, t[-1])
        ax.margins(y=.14)
        ax.grid(axis='y', color='white', lw=1)
        ax.axhline(0, color='#8da1b1', lw=.7)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=6)
    axes[2].axhline(.45, color='#007969', lw=1, ls='--')
    axes[2].set_xlabel('从双轴分配完成起的时间（s）', labelpad=8)
    fig.text(.054, .018, '数据来自 /joint_states。色块按切换服务返回后首帧划分，包含交接后等待新指令的短暂时间。', fontsize=10, color=muted)
    fig.savefig(path.with_suffix('.png'), dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    for plant in ('simple', 'mujoco'):
        plot(Path(__file__).resolve().parents[1] / 'artifacts' / 'modes' / f'{plant}.json')

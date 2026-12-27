"""Show the first eight 50 ms segments under the three OSC reference profiles."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    run = parser.parse_args().run

    font = Path("/System/Library/Fonts/STHeiti Medium.ttc")
    if font.is_file():
        font_manager.fontManager.addfont(font)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams["axes.unicode_minus"] = False

    figure, axes = plt.subplots(
        2, 3, figsize=(13, 5.8), sharex=True, sharey="row", layout="constrained"
    )
    figure.suptitle("同动作回放 · 前 8 段（400 ms）", fontsize=17)
    for column, (directory, title) in enumerate(
        [("replay-a", "A  原生 OSC"), ("replay-zero", "Hermite · 不前瞻"),
         ("replay-c", "C  Hermite · 前瞻一步")]
    ):
        position, speed = axes[:, column]
        with np.load(run / directory / "osc_ticks.npz") as ticks:
            stamps = ticks["time_s"]
            time = (stamps - stamps[0]) * 1000
            window = time < 400 - 1e-6
            time = time[window]
            actual = ticks["actual_m"][window, 0]
            reference = ticks["ref_m"][window, 0]
            velocity = ticks["velocity_m_s"][window, 0]

        origin = actual[0]
        position.set_title(title, fontsize=13)
        position.plot(time, (reference - origin) * 1000, "--", color="#d55e00", label="参考位置")
        position.plot(time, (actual - origin) * 1000, color="#0072b2", label="实测位置")
        position.legend(loc="best", frameon=False)
        speed.plot(time, velocity * 1000, color="#0072b2")
        speed.set_xlabel("相对仿真时间（ms）")

    axes[0, 0].set_ylabel("X 位置（相对初始实测位置，mm）")
    axes[1, 0].set_ylabel("实测 X 速度（mm/s）")
    for axis in axes.flat:
        axis.set(xlim=(0, 400), xticks=np.arange(0, 401, 50))
        axis.set_axisbelow(True)
        axis.grid(axis="x", color="#cbd5e1", linewidth=0.8)
        axis.spines[["top", "right"]].set_visible(False)

    figure.savefig(run / "osc-comparison.png", dpi=180, facecolor="white")


if __name__ == "__main__":
    main()

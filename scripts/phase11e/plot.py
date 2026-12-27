"""Plot measured X displacement for the Phase 11e step experiment."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


ROUTES = (
    ("A1", "A1  原生 robosuite OSC", "#0072B2", "-"),
    ("A2", "A2  原生 robosuite OSC", "#D55E00", ":"),
    ("B", "B  KDL + JTC", "#008557", "--"),
    ("C", "C  CRISP OSC", "#8758A5", "-."),
)
STEP_START = 0.5
STEP_END = 1.5


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    directory = parser.parse_args().directory

    traces = {}
    for route, *_ in ROUTES:
        path = directory / route / "trace.npz"
        if path.is_file():
            with np.load(path) as trace:
                traces[route] = (
                    trace["time_s"], trace["xyz_mm"][:, 0], trace["target_mm"][:, 0]
                )
    if not traces:
        parser.error(f"在 {directory} 中未找到任何路线的 trace.npz")

    font = Path("/System/Library/Fonts/STHeiti Medium.ttc")
    if font.is_file():
        font_manager.fontManager.addfont(font)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams["axes.unicode_minus"] = False

    figure, (overview, zoom) = plt.subplots(
        1, 2, figsize=(13, 5), gridspec_kw={"width_ratios": (2.1, 1)}
    )
    figure.subplots_adjust(left=0.075, right=0.98, bottom=0.16, top=0.73, wspace=0.29)
    figure.suptitle("末端 X 位移阶跃响应", fontsize=18, y=0.97)
    overview.set_title("完整过程", loc="left", pad=12)
    zoom.set_title("上升沿后 200 ms", loc="left", pad=12)
    overview.set_xlim(0, max(STEP_END + 0.1, max(t[-1] for t, _, _ in traces.values())))
    zoom.set(xlim=(0.49, 0.70), xticks=[0.50, 0.55, 0.60, 0.65, 0.70])

    time, _, target = next(iter(traces.values()))
    for axis in (overview, zoom):
        axis.step(time, target, where="post", color="#222222", alpha=0.65,
                  linewidth=1.5, label="目标 X 位移")
        axis.axvline(STEP_START, color="#64748b", linewidth=0.9, alpha=0.65)
        axis.set_xlabel("仿真时间（s）")
        axis.set_ylabel("X 位移（mm）")
        axis.set_axisbelow(True)
        axis.grid(color="#E0E6ED", linewidth=0.8)
        axis.spines[["top", "right"]].set_visible(False)

        for route, label, color, style in ROUTES:
            if route not in traces:
                continue
            time, actual, _ = traces[route]
            if route == "A2":
                left, right = axis.get_xlim()
                cadence = 0.025 if axis is zoom else 0.12
                markers = np.unique(np.searchsorted(time, np.arange(left, right, cadence)))
                axis.plot(time, actual, linestyle=style, color=color, linewidth=1.2,
                          label=label, marker="o", markerfacecolor="none", markersize=5,
                          markevery=markers[markers < len(time)].tolist(), zorder=5)
            else:
                axis.plot(time, actual, linestyle=style, color=color, linewidth=1.9,
                          label=label)

    overview.axvline(STEP_END, color="#64748b", linewidth=0.9, alpha=0.65)
    zoom.axvline(0.55, color="#64748b", linewidth=0.9, linestyle=":")
    bottom, top = overview.get_ylim()
    overview.set_ylim(bottom, top + 0.12 * (top - bottom))
    for axis, position, label in (
        (overview, STEP_START, "0.50 s  +5 mm"),
        (overview, STEP_END, "1.50 s  返回"),
        (zoom, 0.55, "+50 ms"),
    ):
        axis.annotate(label, (position, 1), xycoords=axis.get_xaxis_transform(),
                      xytext=(4, -10), textcoords="offset points", va="top",
                      fontsize=9, color="#475569")

    # Derive the zoom scale from the visible samples only.
    visible = [
        actual[(time >= 0.49) & (time <= 0.70)]
        for time, actual, _ in traces.values()
    ]
    values = np.concatenate([np.array([0.0, 5.0]), *visible])
    low, high = np.nanmin(values), np.nanmax(values)
    pad = 0.13 * (high - low)
    zoom.set_ylim(low - pad, high + 1.8 * pad)

    handles, labels = overview.get_legend_handles_labels()
    figure.legend(handles, labels, loc="upper center", bbox_to_anchor=(0.5, 0.88),
                  ncol=len(labels), frameon=False)
    figure.savefig(directory / "displacement.png", dpi=180, facecolor="white")
    plt.close(figure)


if __name__ == "__main__":
    main()

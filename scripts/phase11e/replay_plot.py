"""Plot end-effector position differences at exact replay step boundaries."""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


ROUTES = (
    ("B1", "B 相对 A", "#0072B2", "-"),
    ("C1", "C 相对 A", "#AA4675", "--"),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    directory = parser.parse_args().directory
    replays = {
        route: json.loads((directory / route / "replay.json").read_text())
        for route in ("A1", "B1", "C1")
    }
    reference = replays["A1"]["steps"]
    action_steps = np.array([row["step"] for row in reference])
    completed = action_steps - 1
    if any([row["step"] for row in replay["steps"]] != action_steps.tolist()
           for replay in replays.values()):
        parser.error("三条路线的回放步号不一致")

    # The next row's pre-action snapshot contains the refreshed position.
    positions = {
        route: np.array([row["before"]["eef_world_m"] for row in replay["steps"]])
        for route, replay in replays.items()
    }
    close_step = next(row["step"] for row in reference if row["env_input"][-1] > 0)
    contact_route, first_contact = min(
        ((route, replay["contact"]) for route, replay in replays.items()
         if replay["contact"] is not None),
        key=lambda entry: entry[1]["tick"],
    )
    close_boundary = close_step - 1
    contact_step = first_contact["step"]
    last_step = action_steps[-1]

    font = Path("/System/Library/Fonts/STHeiti Medium.ttc")
    if font.is_file():
        font_manager.fontManager.addfont(font)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams["axes.unicode_minus"] = False

    figure, axis = plt.subplots(figsize=(12, 5.2))
    figure.subplots_adjust(left=0.085, right=0.97, bottom=0.21, top=0.77)
    figure.suptitle("同一串动作回放，B 和 C 的末端偏离 A 多远？", fontsize=19, y=0.96)
    axis.set(xlim=(0, last_step),
             xticks=[*range(0, last_step, 10), last_step],
             xlabel="已完成的策略步数", ylabel="末端三维位置差（mm）")
    axis.xaxis.labelpad = 10
    axis.yaxis.labelpad = 10
    axis.set_axisbelow(True)
    axis.grid(axis="y", color="#DCE4EA")
    axis.spines[["top", "right"]].set_visible(False)
    axis.spines[["bottom", "left"]].set_color("#A6B1BB")
    axis.axvspan(0, contact_step - 1, color="#F1F6FA", zorder=0)
    axis.axvspan(contact_step - 1, contact_step, color="#F6DDAD", zorder=0)
    axis.axvspan(contact_step, last_step, color="#FDF7ED", zorder=0)
    axis.axvline(close_boundary, color="#637486", linewidth=1, linestyle=":")

    for route, label, color, linestyle in ROUTES:
        difference = np.linalg.norm(positions[route] - positions["A1"], axis=1) * 1000
        axis.plot(completed, difference, label=label, color=color,
                  linestyle=linestyle, linewidth=2.1)
        point = difference[completed == close_boundary].item()
        axis.scatter(close_boundary, point, color=color, zorder=5, s=35,
                     edgecolors="white", linewidths=0.6)
        axis.annotate(
            f"{route[0]}  {point:.1f} mm", (close_boundary, point),
            xytext=(-10, -18), textcoords="offset points",
            ha="right", va="top", fontsize=11, color=color,
            bbox=dict(facecolor="white", edgecolor="none", alpha=0.92, pad=2),
        )

    axis.set_ylim(bottom=0, top=axis.get_ylim()[1] * 1.13)
    axis.legend(loc="upper right", frameon=True, edgecolor="#DCE4EA")
    transform = axis.get_xaxis_transform()
    axis.text((contact_step - 1) / 2, 1.04, "三条路线都未接触碗",
              transform=transform, ha="center", color="#475569")
    axis.text((contact_step + last_step) / 2, 1.04, "A 首次接触碗之后",
              transform=transform, ha="center", color="#725C3C")
    axis.text(0, 1.19, f"第 {action_steps[0]} 步开始",
              transform=transform, color="#475569")
    axis.annotate(f"完成 {close_boundary} 步后，第 {close_step} 步发出首个闭爪指令",
                  (close_boundary, 1), xycoords=transform,
                  xytext=(-8, 29), textcoords="offset points", ha="right",
                  color="#475569", arrowprops=dict(arrowstyle="-", color="#637486"))
    axis.annotate(f"{contact_route[0]} 在第 {contact_step} 步中首次碰到碗",
                  (contact_step - 0.5, 1), xycoords=transform,
                  xytext=(12, 29), textcoords="offset points",
                  color="#725C3C", arrowprops=dict(arrowstyle="-", color="#A8762B"))
    figure.text(
        0.085, 0.045,
        f"取下一步开始前的末端位置。曲线到第 {completed[-1]} 步，"
        f"第 {last_step} 步完成后没有同口径读数。",
        color="#475569", fontsize=10,
    )
    figure.savefig(directory / "deviation.png", dpi=180, facecolor="white")
    plt.close(figure)


if __name__ == "__main__":
    main()

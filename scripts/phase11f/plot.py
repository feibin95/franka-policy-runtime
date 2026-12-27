"""Plot an overlapping action-window replacement from a recorded rollout."""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

from matplotlib import font_manager, pyplot as plt
from matplotlib.lines import Line2D
import numpy as np


OLD = "#0072B2"
NEW = "#9A4575"
CLOSE = "#956322"
INK = "#263B4B"
MUTED = "#586A7B"
GRID = "#DFE7ED"


def configure():
    for font in (
        Path("/System/Library/Fonts/STHeiti Medium.ttc"),
        Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
    ):
        if font.is_file():
            font_manager.fontManager.addfont(font)
            plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
            break
    plt.rcParams.update({"axes.unicode_minus": False, "text.color": INK,
                         "axes.labelcolor": INK, "xtick.color": MUTED, "ytick.color": MUTED})


def style(axis, *, grid="y"):
    axis.set_axisbelow(True)
    axis.grid(axis=grid, color=GRID)
    axis.spines[["top", "right"]].set_visible(False)
    axis.spines[["left", "bottom"]].set_color("#A6B1BB")


def commands_for(report, active, actions):
    trace = report["block_trace"]
    if "commands" in trace:
        return trace["commands"]
    # Historical reports recorded equivalent start/end and post-step state separately.
    result = []
    starts = {q["activation_step"]: q for q in active}
    for step, wall in enumerate(report["dispatch_s"]):
        if step in starts:
            request = starts[step]
        result.append(dict(
            step=step, request_id=request["request_id"],
            index=request["skipped"] + step - request["activation_step"],
            submitted_s=trace["dispatch_origin_s"] + wall,
            completed_s=trace["observation_s"][step + 1],
            gap_m=report["motion"][step + 1]["gripper"]["finger_gap_m"],
            gripper=float(actions[step, -1]),
        ))
    return result


def timeline(report, commands, old, new, close, output):
    trace = report["block_trace"]
    k = new["activation_step"]
    origin = new["enqueued_s"]
    def elapsed(t):
        return (t - origin) * 1000
    s = new["observation_step"]
    capture = min(trace["captures"][s].values())
    prediction = trace["predictions"][new["prediction_id"]]
    available = new.get("compute_done_s", prediction["cpu_ready_s"])
    delivered = new.get("delivered_s")
    left = min(capture, commands[max(0, min(close, k) - 3)]["submitted_s"])
    right = commands[min(len(commands) - 1, max(k, close) + 4)]["completed_s"]

    figure, (upper, lower, gap) = plt.subplots(
        3, 1, figsize=(14, 8.0), sharex=True,
        gridspec_kw={"height_ratios": [3, 1.5, 1.6]}, layout="constrained",
    )
    figure.suptitle("旧块执行期间，新动作块何时算完并接上？", fontsize=20)
    wait = f"  ·  等待 {new['wait_s'] * 1000:.1f} ms" if new.get("wait_s") else ""
    upper.set_title(
        f"请求 #{new['seq']} 从 s={s} 开始预测  ·  在 c={k} 接替请求 #{old['seq']}  ·  "
        f"跳过新块前 {new['skipped']} 项，旧块剩余 {new['remaining']} 项{wait}",
        loc="left", fontsize=12, pad=12,
    )
    forward_end = new.get("forward_return_s")
    rows = [
        ("相机观测", capture, trace["observation_s"][s], OLD),
        ("推理开始至前向返回", prediction["start_s"], forward_end or prediction["cpu_ready_s"], NEW),
        ("前向返回至 CPU 拷贝完成", forward_end, new.get("cpu_copy_done_s"), "#8460A2"),
        ("动作实际可用", available, None, NEW),
        ("交付（线程返回）", delivered, None, "#16816A"),
        ("主循环取到结果", new.get("pickup_s"), None, "#16816A"),
        ("新块入队", origin, None, NEW),
    ]
    for y, (label, start, end, color) in enumerate(rows[::-1]):
        if start is None:
            upper.text(0.01, y, "历史报告未记录", transform=upper.get_yaxis_transform(),
                       color=MUTED, fontsize=9, va="center")
            continue
        if end is not None:
            upper.barh(y, elapsed(max(start, end)) - elapsed(start), left=elapsed(start),
                       height=0.22, color=color, alpha=0.75)
        upper.scatter(elapsed(start if end is None else end), y, s=43, color=color, zorder=3)
    upper.set(yticks=range(len(rows)), yticklabels=[r[0] for r in rows[::-1]])

    lower.set(ylim=(-0.7, 2.28), yticks=[0, 1, 2],
              yticklabels=["等待结果", "旧块动作", "新块动作"])
    for command in commands:
        start = command["submitted_s"]
        end = command["completed_s"]
        if end < left or start > right:
            continue
        step = command["step"]
        request_id = command["request_id"]
        lane, shade = (1, OLD) if request_id == old["request_id"] else (2, NEW)
        if request_id not in (old["request_id"], new["request_id"]):
            continue
        lower.barh(lane, elapsed(end) - elapsed(start), left=elapsed(start), height=0.24,
                   color=shade)
        lower.text(elapsed((start + end) / 2), lane - 0.21, f"{step}/{command['index']}",
                   ha="center", va="top", color=shade, fontsize=8, rotation=45)
    for request in trace["requests"]:
        if "wait_start_s" in request:
            start = request["wait_start_s"]
            end = start + request["wait_s"]
            lower.barh(0, elapsed(end) - elapsed(start), left=elapsed(start), height=0.24,
                       color=CLOSE)

    visible = [c for c in commands if left <= c["completed_s"] <= right]
    gap.plot([elapsed(c["completed_s"]) for c in visible],
             [c["gap_m"] * 1000 for c in visible], color=OLD, marker="o", markersize=3)
    close_x = elapsed(commands[close]["submitted_s"])
    for axis in (upper, lower, gap):
        style(axis, grid="x")
        axis.axvline(0, color=NEW, ls="--", lw=1.1)
        axis.axvline(close_x, color=CLOSE, ls=":", lw=1.2)
    gap.legend(handles=[
        Line2D([], [], color=CLOSE, ls=":", label=f"步号 {close} 首次闭爪指令"),
        Line2D([], [], color=NEW, ls="--", label=f"步号 {k} 接上新块"),
    ], loc="best", edgecolor=GRID, fontsize=9)
    gap.set(ylabel="实测爪宽（mm）", xlim=(elapsed(left) - 20, elapsed(right) + 30),
            xlabel="墙钟时间（ms，以新块入队为 0）")
    lower.set_title("条带为提交至完成，标签为策略步号 / 块内原始索引（均从 0 起）", loc="left",
                    fontsize=10, color=MUTED)
    figure.savefig(output / "timeline.png", dpi=180, facecolor="white")
    plt.close(figure)


def seam(report, commands, actions, new, close, output):
    k = new["activation_step"]
    s = np.arange(1, len(actions))
    selected = (s >= min(k, close) - 5) & (s <= max(k, close) + 5)
    request_ids = np.array([row["request_id"] for row in commands])
    same_chunk = request_ids[1:] == request_ids[:-1]
    # ArmExecution passes OSC units; the Panda controller clips then scales to m.
    translation_mm = np.clip(actions[:, :3], -1, 1) * 50
    delta_cmd = np.linalg.norm(np.diff(translation_mm, axis=0), axis=1)
    delta_vel = np.linalg.norm([f["eef_velocity_delta"] for f in report["motion"][2:]], axis=1) * 1000
    free = np.array([frame["free"] for frame in report["motion"][1:-1]])
    closing = actions[1:, -1] > 0

    figure, (top, bottom) = plt.subplots(2, 1, figsize=(12.5, 7.1), sharex=True,
                                         layout="constrained")
    figure.suptitle("换块边界的平移指令与末端速度变化", fontsize=20)
    lo, hi = s[selected][[0, -1]]
    for axis, vals, label in (
        (top, delta_cmd, "相邻平移指令差（mm）"),
        (bottom, delta_vel, "步内末端速度变化（mm/s）"),
    ):
        style(axis)
        for step in s[selected & free]:
            axis.axvspan(step - 0.5, step + 0.5, color="#E8F2F8", zorder=0)
        x, y = s[selected], vals[selected]
        axis.plot(x, y, color="#ACB9C4", linewidth=1.15, zorder=1)
        for mask, color, desc in ((same_chunk, OLD, "块内"), (~same_chunk, NEW, "换块")):
            take = mask & selected
            axis.scatter(s[take], vals[take], s=42, color=color, label=desc,
                         edgecolor="white", linewidth=0.65, zorder=3)
        for step in s[selected & closing]:
            axis.scatter(step, vals[step - 1], marker="s", s=89, facecolors="none",
                         edgecolors=CLOSE, linewidth=1, zorder=4)
        axis.axvline(k, color=NEW, ls="--", lw=1)
        axis.axvline(close, color=CLOSE, ls=":", lw=1.2)
        axis.annotate(f"{vals[k - 1]:.2f}", (k, vals[k - 1]), xytext=(8, 8),
                      textcoords="offset points", color=NEW, va="bottom", fontsize=10)
        axis.margins(y=0.22)
        axis.set(ylabel=label, xlim=(lo - 0.5, hi + 0.5))
    top.set_title(f"同一段动作  ·  步号 {k} 接上新块  ·  步号 {close} 首次闭爪",
                  loc="left", fontsize=12, pad=10)
    handles, labels = top.get_legend_handles_labels()
    handles.extend([
        Line2D([], [], marker="s", color=CLOSE, markerfacecolor="none", ls="none"),
        Line2D([], [], color="#D7EAF5", lw=7),
    ])
    top.legend(handles, labels + ["闭爪指令", "步前为自由运动"], ncol=4, loc="best",
               edgecolor=GRID, fontsize=9)
    bottom.set(xticks=s[selected] if hi - lo <= 23 else s[selected][::3],
               xlabel="仿真策略步号（从 0 起）")
    figure.supxlabel("平移取相邻两条指令的三维向量差。速度取当前步结束与开始的三维向量差",
                     color=MUTED, fontsize=10)
    figure.savefig(output / "seam.png", dpi=180, facecolor="white")
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    report = json.loads(args.report.read_text())
    actions = np.load(args.report.with_name("executed.npy"))
    requests = report["block_trace"]["requests"]
    active = sorted((dict(q, seq=q.get("seq", i)) for i, q in enumerate(requests, 1)
                     if "activation_step" in q), key=lambda q: q["activation_step"])
    commands = commands_for(report, active, actions)
    close = next((c["step"] for c in commands if c["gripper"] > 0), None)
    candidates = []
    for old, new in zip(active, active[1:]):
        start = new["worker_start_s"]
        end = new.get("delivered_s", new["worker_ready_s"])
        previous = commands[old["activation_step"]:new["activation_step"]]
        if any(c["submitted_s"] < end and c["completed_s"] > start for c in previous):
            candidates.append((old, new))
    if close is None or not candidates or not report["success"]:
        parser.error("需要已成功、出现闭爪且旧块执行与新块计算有时间重叠的回合")
    old, new = min(candidates, key=lambda pair: abs(pair[1]["activation_step"] - close))
    args.output.mkdir(parents=True, exist_ok=True)
    configure()
    timeline(report, commands, old, new, close, args.output)
    seam(report, commands, actions, new, close, args.output)
    print(f"替换 c={new['activation_step']}，首次闭爪步号 {close}，"
          f"请求 #{old['seq']} → #{new['seq']}，旧块剩余 {new['remaining']} 项")


if __name__ == "__main__":
    main()

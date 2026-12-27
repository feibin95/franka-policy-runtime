"""Render a Phase 11 batch as a self-contained HTML report."""

import argparse
from html import escape
import json
from pathlib import Path
from urllib.parse import quote


def e(value):
    return escape(str(value))


def number(value, digits=3):
    return "—" if value is None else f"{value:.{digits}f}"


def yn(value):
    return "—" if value is None else "是" if value else "否"


def link(path, label):
    return f'<a href="{quote("./" + path)}">{label}</a>' if path else "—"


def table(headers, rows):
    if not rows:
        return '<p class="muted">无记录</p>'
    head = "".join(f'<th scope="col">{e(item)}</th>' for item in headers)
    body = "".join("<tr>" + "".join(f"<td>{item}</td>" for item in row) + "</tr>" for row in rows)
    return f'<div class="scroll"><table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>'


def timeline(rows):
    samples = [row for row in rows if row["state"] == row["delay_ms"] == 0 and row["mode"] in ("S", "A")]
    if not samples:
        return '<p class="muted">缺少初态 0 的基准时间记录。</p>'
    samples.sort(key=lambda row: row["mode"] != "S")
    span = (
        max(
            [0]
            + [row["wall_s"] for row in samples]
            + [event["end_s"] for row in samples for event in row["timeline"]]
        )
        or 1
    )
    axis = "".join(f"<span>{span * tick / 4:.2f}</span>" for tick in range(5))
    blocks = []
    for row in samples:
        tracks = []
        for kind, label in [("infer", "推理"), ("motion", "执行"), ("wait", "等待")]:
            bars = []
            for event in row["timeline"]:
                if event["kind"] == kind:
                    start, end = event["start_s"], event["end_s"]
                    tooltip = f"{label} {start:.3f}–{end:.3f} 秒"
                    bars.append(
                        f'<span class="bar {kind}" title="{tooltip}" '
                        f'style="left:{start / span:.4%};width:{(end - start) / span:.4%}"></span>'
                    )
            tracks.append(
                f'<div class="track"><span>{label}</span><div class="rail">{"".join(bars)}</div></div>'
            )
        blocks.append(
            f'<div class="timebox"><strong>{e(row["mode"])}</strong>'
            f'<span class="muted">　墙钟 {number(row["wall_s"])} 秒</span>{"".join(tracks)}'
            f'<div class="axis">{axis}</div></div>'
        )
    return "".join(blocks)


STYLE = """
:root{color-scheme:light;--ink:#172c32;--muted:#485f67;--line:#dce6e6;--accent:#08706b}
*{box-sizing:border-box}body{margin:0;background:#f2f6f5;color:var(--ink);font:15px/1.65 system-ui,sans-serif}
main{max-width:1160px;margin:auto;padding:32px 24px 56px}header,section{padding:20px 24px;border-radius:14px;margin-bottom:16px}
header{background:#133638;color:#fff;padding:30px 28px}header a{color:#c7f4e5}header p{max-width:64ch;color:#deefed}
h1,h2,h3,p{margin:0 0 10px}h1{font-size:clamp(26px,4vw,40px);line-height:1.2}h2{font-size:22px}h3{font-size:16px}
section{background:white;border:1px solid var(--line)}ul{margin:0;padding-left:1.35em}li+li{margin-top:4px}
a{color:var(--accent);text-underline-offset:3px}.muted{color:var(--muted)}.scroll{overflow-x:auto}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}th,td{padding:9px 11px;text-align:left;white-space:nowrap}
th{background:#eaf3f0;color:#25494a}td{border-bottom:1px solid var(--line)}tr:last-child td{border-bottom:0}
.timebox{padding:12px 0}.timebox+.timebox{border-top:1px solid var(--line)}
.track{display:grid;grid-template-columns:45px minmax(0,1fr);align-items:center;margin:6px 0}
.rail{position:relative;height:13px;border-radius:3px;background:repeating-linear-gradient(to right,#e7efee 0 1px,#f3f7f7 1px 25%);overflow:hidden}
.bar{position:absolute;height:100%;border-radius:3px}.infer{background:#4e65b7}.motion{background:#08776b}.wait{background:#b45621}
.axis{margin-left:45px;display:flex;justify-content:space-between;color:var(--muted);font-size:12px;font-variant-numeric:tabular-nums}
.success{color:#08705d}.failure{color:#a13b21}
@media(max-width:620px){main{padding:14px 10px}header,section{padding:16px 13px}}
"""


def render(summary):
    rows = summary["rows"]
    findings = "".join(f"<li>{e(item)}</li>" for item in summary["findings"])
    notes = "".join(f"<li>{e(item)}</li>" for item in summary["notes"])
    comparison, seams, failures = [], [], []
    for row in rows:
        label = f'{e(row["mode"])} · 初态 {e(row["state"])} · {e(row["delay_ms"])} ms'
        outcome = (
            '<span class="success">成功</span>' if row["success"] else '<span class="failure">失败</span>'
        )
        evidence = f'{link(row["video"], "视频")}　{link(row["report"], "原始记录")}'
        comparison.append(
            [
                label,
                outcome,
                row["steps"],
                number(row["wall_s"]),
                number(row["first_s"]),
                number(row["wait_s"]),
                row["wait_count"],
                number(row["env_s"]),
                evidence,
            ]
        )
        seams.append(
            [
                label,
                row["cuts"],
                row["replacements"],
                row["fused"],
                number(row["jump"]),
                number(row["dv"]),
                yn(row["grasp"]),
                "—" if row["open_step"] is None else row["open_step"],
            ]
        )
        if not row["success"]:
            failures.append(
                f"<li>{label}，执行 {e(row['steps'])} 步，抓取 {yn(row['grasp'])}。{evidence}</li>"
            )

    results = table(
        [
            "模式 · 同初态 · 注入延迟",
            "任务结果",
            "动作步数",
            "墙钟 / 秒",
            "首动作 / 秒",
            "等待 / 秒",
            "等待次数",
            "环境 step / 秒",
            "证据",
        ],
        comparison,
    )
    steady = table(
        ["模式", "样本数", "P50 / ms", "P95 / ms", "组内累计等待 / 秒"],
        [
            [
                e(mode),
                stats["n"],
                number(stats["p50_ms"], 2),
                number(stats["p95_ms"], 2),
                number(stats["wait_s"]),
            ]
            for mode, stats in summary["steady"].items()
        ],
    )
    diagnostics = table(
        [
            "模式 · 同初态 · 注入延迟",
            "裁掉步数",
            "替换次数",
            "融合步数",
            "最大指令差（归一化）",
            "最大速度差 / m/s",
            "抓取",
            "张开步",
        ],
        seams,
    )
    detail = table(
        [
            "序号",
            "观测步",
            "旧队列",
            "返回步",
            "切换步",
            "跳过",
            "入队",
            "首个执行步",
            "派发等待 / ms",
            "处理",
        ],
        [
            [
                q["seq"],
                q["observation_step"],
                q["queue"],
                q.get("worker_ready_step", "—"),
                q.get("activation_step", "—"),
                q.get("skipped", "—") if not q["rejection"] else "—",
                q["retained"],
                q.get("first_action_step", "—"),
                number(q.get("wait_s", 0) * 1000, 1),
                e(
                    {
                        "prefix_diverged": "轨迹分歧，重取",
                        "queue_exhausted": "旧版耗尽重取",
                        "success": "回合已结束",
                    }.get(q["rejection"], q["rejection"] or "采用")
                ),
            ]
            for q in summary.get("example", [])
        ],
    )
    title = e(summary["title"])
    failure_html = (
        f'<ul>{"".join(failures)}</ul>' if failures else '<p class="muted">对照表无失败记录。</p>'
    )
    return f"""<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>{title}</title><style>{STYLE}</style>
<main>
<header><h1>{title}</h1><p>黑碗任务 · 同步 S 与异步对齐 A · 固定初态配对</p><a href="summary.json">批次汇总</a>　<a href="requests.jsonl">逐请求计时</a>　<a href="seams.jsonl">逐个接缝</a></header>
<section><h2>结论</h2><ul>{findings or "<li>无结论记录。</li>"}</ul></section>
<section><h2>同初态与注入延迟对照</h2>{results}</section>
<section><h2>初态 0 · 墙钟时间条</h2><p class="muted">S 与 A 共用秒刻度，分别从各自回合开始计时。
推理与执行可以重叠，等待已占用墙钟时间，三行时长不能直接相加。悬停区段可查看起止时间。</p>{timeline(rows)}</section>
<section><h2>初态 0 · 首批异步请求</h2><p class="muted">步号按已执行数量计。首个执行步从 1 开始。派发等待是该请求实际阻塞执行的时间，包含首动作等待。空队列仍可采用原请求的有效后缀。</p>{detail}</section>
<section><h2>稳态样本</h2>{steady}</section>
<section><h2>动作块接缝</h2><p class="muted">替换次数统计旧块仍有剩余动作时发生的切换。差值取块切换处最大值。</p>{diagnostics}</section>
<section><h2>失败与记录说明</h2>{failure_html}{f"<ul>{notes}</ul>" if notes else ""}</section>
</main></html>
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path)
    args = parser.parse_args()
    summary = json.loads((args.batch / "summary.json").read_text(encoding="utf-8"))
    output = args.batch / "index.html"
    output.write_text(render(summary), encoding="utf-8")
    print(output)


if __name__ == "__main__":
    main()

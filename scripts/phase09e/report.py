"""Build a read-only Chinese acceptance page from recorded 09E runs."""
import argparse
import json
import os
from html import escape
from pathlib import Path
from urllib.parse import quote


def load(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def label(value):
    if value is None:
        return '无记录'
    if isinstance(value, bool):
        return '是' if value else '否'
    if isinstance(value, (dict, list)):
        value = json.dumps(value, ensure_ascii=False)
    return escape(str(value))


class Page:
    def __init__(self, output):
        self.output = output

    def href(self, path):
        return quote(os.path.relpath(path.resolve(), self.output.resolve()), safe='/')

    def link(self, path, title):
        return f'<a href="{self.href(path)}">{escape(title)}</a>' if path.is_file() else ''

    def image(self, path, title):
        if not path.is_file():
            return ''
        return (f'<figure><a href="{self.href(path)}"><img loading="lazy" src="{self.href(path)}" '
                f'alt="{escape(title)}"></a><figcaption>{escape(title)}</figcaption></figure>')

    def video(self, path):
        if not path.is_file():
            return ''
        return (f'<video controls preload="metadata" src="{self.href(path)}"></video>'
                f'<p>{self.link(path, "原始仿真视频")}</p>')

    def execution(self, root, result, report_path):
        report = load(report_path)
        count = len(report['latencies_s']) if isinstance(report.get('latencies_s'), list) else None
        rows = [('策略推理次数', count), ('动作步数', result.get('steps', report.get('steps'))),
                ('停止原因', result.get('stop', report.get('status'))),
                ('LIBERO 原生成功', result.get('native_success', report.get('success')))]
        if 'object_metrics' in report and report['object_metrics']:
            rows.append(('首次明确抓起', report['object_metrics'].get('first_grasp') or '未确认'))
        if 'stable_steps' in result:
            rows.extend([('两件均入篮', result.get('both_in_basket')),
                         ('连续稳定步数', result['stable_steps']),
                         ('单件目标成功', result.get('target_success'))])
        return (''.join(f'<p><strong>{key}</strong> {label(value)}</p>' for key, value in rows)
                + f'<p>{self.link(report_path, "策略实测 report.json")} '
                + self.link(root / f'result-{result.get("call")}.json', '执行结果 JSON') + '</p>')

    def overview(self, root):
        d = load(root / 'dialog.json')
        rows, photos = [], ''
        for number, turn in enumerate(d['turns'], 1):
            tools = [c for c in turn['calls'] if c['admitted']]
            counts = [sum(c['operation'] == name for c in tools)
                      for name in ('observe', 'preview', 'execute')]
            forwards = counts[1]
            for c in tools:
                if c['operation'] == 'preview':
                    folder = root / f"view-{c['read_id']}"
                    photos = self.image(folder/'primary-now.png', '第 0 步 · SmolWAM 当前输入')
                    photos += self.image(folder/'primary-forecast.png', '模型预测 · 未来 0.8 秒')
                    photos += self.image(folder/'matched-16.png', '实际第 16 步 · 已匹配起点和动作')
                if c['operation'] == 'execute':
                    report = load(root / f"call-{c['after']['executions']}/B/00/report.json")
                    forwards += len(report['latencies_s'])
            a, b = turn['before']['step'], turn['after']['step']
            cells = [number, *counts, forwards, f'{a} → {b}', b-a]
            rows.append('<tr>'+''.join(f'<td>{label(c)}</td>' for c in cells)+'</tr>')
        native = d['executions'][-1]['native_success'] if d['executions'] else None
        links = [self.link(root / 'episode.mp4', '完整仿真视频'),
                 self.link(self.output/'verify.json', '逐回合核验'),
                 self.link(self.output/'comparison.json', '配对核验'),
                 self.link(self.output/'history.json', '09A 至 09D 历史复核'),
                 self.link(self.output/'tests.log', '工具与恢复测试'),
                 self.link(self.output/'runtime.log', '调度与执行测试')]
        return (f'<section><h2>同一现场 · {label(d["episode_id"])}</h2>'
                f'<p>RPent · {label(d["model"])}　/　SmolWAM · MPS　/　LIBERO 成功　{label(native)}</p>'
                f'<div class="images">{photos}</div>'
                '<p>三张图采用策略视角。预测只覆盖一块动作。展开下方工具记录，可看规划器收到的高分辨率画面，左右方向与策略视角相反。</p>'
                '<div style="overflow:auto"><table><thead><tr><th>轮</th><th>观察</th><th>预测</th>'
                '<th>执行</th><th>SmolWAM 推理</th><th>策略步号</th><th>动作步数</th></tr></thead>'
                f'<tbody>{"".join(rows)}</tbody></table></div>'
                f'<p>初始化稳定 {label(d["warmup"])} 步另计。观察、预测和执行按实际放行的工具次数统计。</p>'
                f'<p>{"　".join(links)}</p></section>')

    def run(self, root, title):
        record = load(root / 'dialog.json')
        if not record:
            report_path = root / 'B/00/report.json'
            report = load(report_path)
            return (f'<section><h2>{escape(title)}</h2>'
                    f'<p>{label(report.get("task"))}</p>{self.execution(root, {}, report_path)}'
                    f'{self.video(report_path.parent / "episode.mp4")}</section>')
        parts = [f'<section><h2>{escape(title)}</h2><p>回合 {label(record.get("episode_id"))} · '
                 f'{self.link(root / "dialog.json", "完整模型对话与工具记录")}</p>']
        results = {r['call']: r for r in record.get('executions', [])}
        for i, turn in enumerate(record.get('turns', []), 1):
            before, after = turn.get('before', {}), turn.get('after', {})
            auth = turn.get('authorization', {})
            start, end = before.get('step'), after.get('step')
            delta = end - start if isinstance(start, int) and isinstance(end, int) else None
            count = 0
            calls_html = []
            for call in turn.get('calls', []):
                op = call.get('operation')
                admitted = call.get('admitted')
                details = call.get('result', {})
                item = [f'<h4>{label(op)} · {"已准入" if admitted else "未准入"}</h4>']
                for key, name in [('instruction', '指令'), ('evidence', '现场依据'), ('error', '记录错误')]:
                    if call.get(key):
                        item.append(f'<p>{name}　{label(call[key])}</p>')
                if details:
                    item.append(f'<details><summary>工具原始回执</summary><p>{label(details)}</p></details>')
                    if 'verified_all' in details:
                        item.append(f'<p><strong>LIBERO 原生成功</strong> {label(details.get("environment_success"))} · '
                                    f'<strong>全部稳定验证通过</strong> {label(details["verified_all"])}</p>')
                if call.get('read_id') is not None:
                    view_path = root / f'view-{call["read_id"]}.json'
                    view = load(view_path)
                    item.append(f'<p>{self.link(view_path, "原始读图记录")}</p>')
                    if op == 'observe':
                        item.append(self.image(root / view.get('image', ''), f'主相机当前实拍 · 第 {label(view.get("step"))} 步'))
                    elif op == 'preview':
                        forecast = view.get('forecast', {})
                        folder = root / view.get('folder', '')
                        if count is not None:
                            count = count + 1 if 'inference_s' in forecast else None
                        item.append(f'<p>预测 {label(forecast.get("prediction_steps"))} 步 · '
                                    f'{label(forecast.get("prediction_s"))} 秒仿真时间</p>')
                        images = self.image(folder / 'primary-now.png', '主相机当前输入')
                        images += self.image(folder / 'primary-forecast.png', '模型预测画面')
                        if (folder / 'matched-16.png').exists():
                            images += self.image(folder / 'matched-16.png', '实际第 16 步 · 已匹配起点和动作')
                        item.append(f'<div class="images">{images}</div>')
                        item.append(self.link(folder / 'forecast.json', '模型预测原始记录'))
                if op == 'execute' and admitted:
                    call_number = call.get('after', {}).get('executions')
                    result = results.get(call_number, load(root / f'result-{call_number}.json'))
                    report_path = root / f'call-{call_number}/B/00/report.json'
                    report = load(report_path)
                    if count is not None:
                        count = count + len(report['latencies_s']) if 'latencies_s' in report else None
                    item.append(self.execution(root, result, report_path))
                    item.append('<div class="images">' +
                                self.image(root / f'before-{call_number}.png', '执行前实拍') +
                                self.image(root / f'after-{call_number}.png', '执行后实拍') + '</div>')
                calls_html.append('<div class="call">' + ''.join(item) + '</div>')
            tools = ', '.join(event.get('tool', '') for event in turn.get('sdk', {}).get('events', []))
            parts.append(f'<article><h3>第 {i} 轮</h3>'
                         f'<div class="user"><strong>用户</strong><p>{label(turn.get("request"))}</p></div>'
                         f'<div class="reply"><strong>模型实际回复</strong><p>{label(turn.get("reply"))}</p></div>'
                         f'<div class="facts"><span>授权 {label(auth.get("scope"))}</span>'
                         f'<span>步号 {label(start)} → {label(end)}</span><span>策略推理 {label(count)} 次</span>'
                         f'<span>实际动作 {label(delta)} 步</span></div>'
                         f'<p>{label(auth.get("reason"))}</p><p>SDK 工具　{label(tools or "无")}</p>'
                         + ('<details><summary>展开工具调用与图像</summary>' + ''.join(calls_html)
                            + '</details>' if calls_html else '') + '</article>')
        parts.append(self.video(root / 'episode.mp4'))
        parts.append('</section>')
        return ''.join(parts)


STYLE = """
*{box-sizing:border-box}body{margin:0;background:#f3f5f7;color:#183044;font:16px/1.6 system-ui,sans-serif}
main{max-width:1080px;margin:auto;padding:28px}header{margin-bottom:28px}
h1,h2,h3,h4{line-height:1.25;margin:.6em 0}h1{font-size:32px}h2{font-size:24px}
section,article{background:white;border:1px solid #d7e1e8;border-radius:12px;padding:22px;margin:18px 0}
p{margin:.6em 0;white-space:pre-wrap;overflow-wrap:anywhere}a{color:#076cab}
.user,.reply{padding:12px 16px;margin:10px 0;border-radius:7px;background:#eaf0f8}
.reply{background:#e4f4ed}.facts{display:flex;flex-wrap:wrap;gap:10px}
.facts span{border:1px solid #bacbd7;border-radius:5px;padding:5px 10px}
.call{padding:10px 15px;border-left:3px solid #b6c7d4;margin:12px 0}
.images{display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:12px}
summary{cursor:pointer;color:#076cab;font-weight:600}details{margin:.65em 0}
table{border-collapse:collapse;width:100%;white-space:nowrap}th,td{padding:9px;text-align:left;border-bottom:1px solid #d7e1e8}
th{color:#38536a;background:#f3f5f7}figure{margin:8px 0;max-width:460px}img,video{display:block;width:100%;border-radius:6px}
figcaption{font-size:14px;color:#38536a}video{max-width:720px}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--demo', type=Path, required=True)
    parser.add_argument('--negative', type=Path, action='append', default=[])
    for name in ('baseline', 'direct', 'butter', 'cheese', 'normal', 'off', 'recovery'):
        parser.add_argument(f'--{name}', type=Path)
    args = parser.parse_args()
    page = Page(args.output)
    content = page.overview(args.demo) + page.run(args.demo, '三轮任务 · 观察、预测、执行')
    for root, title in [(args.baseline, '独立策略基线 · 无 RPent'),
                        (args.direct, '直接执行 · 无预览'),
                        *((root, '限制与拒绝验证') for root in args.negative),
                        (args.butter, '09B 单目标 · 黄油'),
                        (args.cheese, '09B 单目标 · 奶油奶酪盒'),
                        (args.normal, '09C 连续执行'),
                        (args.off, '09D 中断 · 恢复关闭'),
                        (args.recovery, '09D 恢复流程')]:
        if root:
            content += f'<details><summary>{escape(title)}</summary>{page.run(root, title)}</details>'
    args.output.mkdir(parents=True, exist_ok=True)
    target = args.output / 'index.html'
    target.write_text(f'<!doctype html><html lang="zh-CN"><meta charset="utf-8">'
                      f'<meta name="viewport" content="width=device-width,initial-scale=1">'
                      f'<title>09E 验收记录</title><style>{STYLE}</style><body><main>'
                      f'<header><h1>09E 验收记录</h1><p>实际模型对话、授权与仿真证据</p></header>'
                      f'{content}</main></body></html>', encoding='utf-8')
    print(target)


if __name__ == '__main__':
    main()

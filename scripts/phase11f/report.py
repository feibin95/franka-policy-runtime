"""Offline, cross-batch checks for the recorded Phase 11 OSC runs. Never starts a model."""
from argparse import ArgumentParser
from collections import defaultdict
import json
from pathlib import Path

import numpy as np

from scripts.phase11.analyze import describe, records
from scripts.phase11f.seams import diagnose
from scripts.phase11f.watermark import compare


def save(file, obj):
    file.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def audit(folder, item, report):
    row, requests, _ = describe(item, report, folder)
    path = folder / row['report']
    assert row['checked_actions'] == row['steps'] == report['execution']['calls']
    assert report['controller'] == 'OSC_POSE'
    trace = report['block_trace']
    commands = trace['commands']
    actions = np.load(path.with_name('executed.npy'))
    assert len(commands) == len(actions)
    seen = set()
    for i, command in enumerate(commands):
        seq, offset = command['seq'], command['index']
        q = requests[seq - 1]
        assert q['seq'] == seq and q['rejection'] is None
        assert q['epoch'] == command['epoch'] == report['execution']['epoch']
        assert i == command['step'] == q['observation_step'] + offset
        assert q['skipped'] <= offset < q['skipped'] + q['retained']
        assert (seq, offset) not in seen
        seen.add((seq, offset))
        predicted = trace['predictions'][q['prediction_id']]['osc'][offset]
        np.testing.assert_array_equal(actions[i], np.float32(predicted))
        assert actions[i, 6] == command['gripper']
        assert q['enqueued_s'] <= command['submitted_s'] <= command['completed_s']
        if i:
            assert commands[i-1]['completed_s'] <= command['submitted_s']
            assert commands[i-1]['sim_end_s'] == command['sim_start_s']
    for q in requests:
        if 'planned_release_s' in q:
            assert q['delivered_s'] >= q['planned_release_s']
            if folder.name == 'final':
                assert q['delay_s'] == report['delay_ms'] / 1000
        if 'wait_step' in q:
            i = q['wait_step']
            assert q['wait_end_s'] <= commands[i]['submitted_s']
            if i:
                assert commands[i-1]['completed_s'] <= q['wait_start_s']
            q['paused_sim_s'] = commands[i]['sim_start_s']
        q['kind'] = ('startup' if q['seq'] == 1 else 'retired' if 'skipped' not in q
                     else 'rejected' if q['rejection'] else 'prefetch' if q['queue']
                     else 'sync' if row['mode'] == 'S' else 'replan')
        q['slot_from'] = q['observation_step']
        q['old_end_exclusive'] = q['slot_from'] + q['queue']
    result = diagnose(path)
    save(path.with_name('seams.json'), result)
    save(path.with_name('watermark.json'), compare(report))
    save(path.with_name('handoffs.json'), requests)
    row.pop('timeline')
    row.update(batch=folder.name, pauses=len({q['wait_step'] for q in requests if q.get('wait_step')}),
               shared=sum(s['overlap_steps'] for s in result['seams']), switches=len(result['seams']),
               peak_mm_s=max((s['velocity_jump_mm_s'] for s in result['seams']), default=0),
               load_s=report['load_s'], cold_s=report['unscored_cold_s'],
               step_latency_ms=[round(1000*q['capture_to_delivery_s'], 2) for q in requests
                                if q['kind'] in ('sync', 'prefetch')],
               startup_ms=round(1000*requests[0]['capture_to_delivery_s'], 2),
               first_close_slot=next((c['step'] for c in commands if c['gripper'] > 0), None))
    return row


def collect(root, batches):
    signatures, rows = {}, []
    for folder in batches:
        for item, report in records(folder):
            signature = {k: report[k] for k in (
                'seed', 'initial_sha256', 'settled_sha256', 'observations', 'model_sha256', 'revision',
                'code', 'config_sha256', 'task', 'suite', 'task_id', 'controller', 'control_mode', 'frequency',
                'wall_frequency', 'budget', 'horizon', 'device', 'dtype', 'warmup', 'action_forward')}
            current = (folder / item['report']).with_name('first.npz')
            saved, ref = signatures.setdefault(report['initial_state_id'], (signature, current))
            assert signature == saved, current
            with np.load(current) as inputs, np.load(ref) as reference:
                for k in ('osc_chunk', 'proprio', 'primary_image', 'wrist_image', 'text_features'):
                    np.testing.assert_array_equal(inputs[k], reference[k], err_msg=str(current))
            rows.append(audit(folder, item, report))
    save(root / 'verified.json', rows)
    return rows


def page(root, rows):
    # This index is for this experiment. Keep exploratory runs out of the paired rows.
    from markdown_it import MarkdownIt

    groups = defaultdict(list)
    for r in rows:
        batch = r['batch']
        category = ('配对闭环' if batch == 'final' or r['mode'] == 'S' else
                    '改动前与预取上限对照' if batch in ('original', 'aligned', 'cap8') else '开发中间记录')
        groups[category].append(r)
    lines = ['# 11F　SmolWAM 抓碗时的动作交接',
             '同一初态的复位、稳定后状态、相机、模型输入和第一块预测均已逐项核对。'
             '固定原生 OSC，每步 50 ms。S 同步，A 异步。每个回合仅一次尝试，成败取 LIBERO。'
             '未验证松爪后稳定。数字为各自回合实测，不能外推成功率。',
             '启动为墙钟起点至首条指令，等待为启动后阻塞取结果的次数和总秒数。'
             '同一步重新取图可能等待两次。Δv 为交界两侧末端速度向量差的最大范数。'
             '逐请求记录中时间单位为秒，步号从 0 起。', '[完整汇总 JSON](verified.json)']
    for title in ('配对闭环', '改动前与预取上限对照', '开发中间记录'):
        if not groups[title]:
            continue
        table = ['| 初态 | 批次 | 调度 / 加延迟 | 首次及最终 | 步数 | 启动 s | 等待 次 / s | 暂停点 | 分歧重算 | 整块过期 / 融合步 | Δv mm/s | 仿真 / 墙钟 s | 证据 |',
                 '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
        for r in sorted(groups[title], key=lambda z: (z['state'], z['delay_ms'], z['mode'] == 'A')):
            base = Path(r['batch']) / Path(r['report']).parent
            links = ' · '.join(f'[{label}]({base}/{file})' for label, file in (
                ('视频','episode.mp4'), ('回合','report.json'), ('请求','handoffs.json'), ('切换','seams.json')))
            table.append(f"| {r['state']:02} | {r['batch']} | {r['mode']} +{r['delay_ms']} ms | "
                         f"{'成功' if r['success'] else r['status']} | {r['steps']} | {r['first_s']:.3f} | "
                         f"{r['wait_count']} / {r['wait_s']:.3f} | {r['pauses']} | "
                         f"{r['rejected'].get('prefix_diverged',0)} | {r['rejected'].get('expired_or_stale',0)} / "
                         f"{r['fused']} | {r['peak_mm_s']:.1f} | {r['sim_s']:.2f} / {r['wall_s']:.2f} | {links} |")
        lines.extend(['## ' + title, '\n'.join(table)])
        if title == '配对闭环':
            lines.extend(f'![原版 00 交接]({name}.png)' for name in ('timeline','seam') if (root/f'{name}.png').exists())
    html = MarkdownIt().enable('table').render('\n\n'.join(lines))
    (root/'index.html').write_text("""<!doctype html><html lang="zh"><meta charset="utf-8">
<title>11F · 动作交接证据</title><style>body{max-width:1360px;margin:3em auto;padding:0 2%;
font:16px/1.7 system-ui;color:#20374a}h2{margin-top:2em}a{color:#0068a4}img{width:100%;max-width:1130px}
table{border-collapse:collapse;width:100%;font-size:14px}td,th{padding:8px;text-align:left;white-space:nowrap}
th{background:#e0eef5}tr:nth-child(even){background:#f4f8fa}</style><body>""" + html + '</body></html>')


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, help='Parent of Phase 11 batch directories')
    args = parser.parse_args()
    batches = sorted(f.parent for f in args.root.glob('*/episodes.jsonl'))
    if not batches:
        parser.error('No Phase 11 batches found')
    rows = collect(args.root, batches)
    page(args.root, rows)
    print(len(rows), 'episodes,', sum(r['checked_actions'] for r in rows), 'commands verified')

"""Verify recorded dispatches against raw model output and index one Phase 11 batch."""

import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from scripts.phase11c.audit import check_manager
from scripts.phase11.page import render


def records(root):
    for line in (root / 'episodes.jsonl').read_text().splitlines():
        item = json.loads(line)
        yield item, json.loads((root / item['report']).read_text())


def describe(item, r, root):
    t = r['block_trace']
    origin = t['dispatch_origin_s']
    times = np.array(r['dispatch_s'])
    observed = np.array(t['observation_s']) - origin
    frames = r['motion']
    path = Path(item['report']).parent
    actions = np.load(root / path / 'executed.npy')
    steps = r['steps']
    assert r['backend'] == 'smolwam'
    execution = r.get('execution', {})
    if execution.get('backend') == 'ManagedSession':
        mode = execution['manager']['mode']
        check_manager(r, mode)
    else:  # Keep historical 11A and 11C.5 reports readable.
        mode = {'LiberoOscBackend': 'osc', 'KdlJtcBackend': 'kdl-jtc'}[
            execution.get('backend', 'LiberoOscBackend')]
    assert r['controller'] == {'osc': 'OSC_POSE', 'crisp': 'CRISP OSC',
                               'kdl-jtc': 'KDL + ros2_control JTC + JointPositionController'}[mode]
    assert len(actions) == len(times) == steps == len(frames) - 1
    assert not r['queue_after_stop'] and not r['pending_after_stop']
    np.testing.assert_allclose(np.diff([f['sim_time_s'] for f in frames]), 1 / r['frequency'], atol=1e-7)
    timeline = []

    def bar(kind, start, end):
        start, end = max(0.0, start), min(r['wall_s'], end)
        if end > start:
            timeline.append(dict(kind=kind, start_s=start, end_s=end))

    for dispatch, done in zip(times, observed[1:]):
        bar('motion', dispatch, done)
    requests, active = [], []
    for i, q in enumerate(t['requests']):
        s = q['observation_step']
        capture = min(t['captures'][s].values())
        d = dict(q, episode=item['name'], seq=i + 1, capture_s=capture)
        requests.append(d)
        if 'worker_ready_s' not in q:  # Cancelled before prediction.
            assert q['rejection']
            continue
        p = t['predictions'][q.get('prediction_id', i)]
        bar('infer', p['start_s'] - origin, p['cpu_ready_s'] - origin)
        if 'wait_s' in q:
            start = q['wait_start_s'] - origin
            bar('wait', start, start + q['wait_s'])
        d.update(
            raw=p['raw_steps'],
            model_start_s=p['start_s'],
            cpu_ready_s=p['cpu_ready_s'],
            model_timing_s=p['model_timing_s'],
            decode_future_s=p['decode_future_s'],
            after_forward_s=p['cpu_ready_s'] - p['start_s'] - p['model_timing_s']['total'],
            prepare_s=q['submitted_s'] - q['prepare_start_s'],
            queue_s=q['worker_start_s'] - q['submitted_s'],
            capture_to_cpu_s=p['cpu_ready_s'] - capture,
            capture_to_delivery_s=q['worker_ready_s'] - capture,
            overlap_at_return=q['worker_ready_step'] - s,
        )
        if not q['rejection']:
            k = q['activation_step']
            assert k - s == q['skipped'] and q['retained'] == p['raw_steps'] - (k - s)
            assert q['enqueued_s'] <= origin + times[k]
            d.update(first_action_step=k + 1, dispatch_time_s=origin + times[k])
            active.append((k, d, p))
    assert len(active) == len(r['events']) and active[0][0] == 0
    seams, checked = [], 0
    for j, (k, d, p) in enumerate(active):
        end = active[j + 1][0] if j + 1 < len(active) else steps
        assert 0 < end - k <= d['retained']
        d['consumed'] = end - k
        offset = d['skipped']
        if 'osc' in p:
            np.testing.assert_array_equal(actions[k:end], np.float32(p['osc'][offset : offset + end - k]))
            checked += end - k
        if not k:
            continue
        prev_k, prev, old = active[j - 1]
        spare = d['remaining']
        # A conflicting prefix can clear the unsent tail before the fresh request.
        expected = prev['retained'] - (k - prev_k)
        if spare != expected:
            assert spare == 0 and any(
                q.get('retired_at_step') == k and q.get('remaining') == expected
                and q.get('rejection') in ('prefix_diverged', 'gripper_conflict')
                for q in requests)
        before, after = actions[k - 1], actions[k]
        diff = after[:3] - before[:3]
        record = dict(
            episode=item['name'],
            after_step=k,
            spare=spare,
            free=frames[k]['free'],
            old_last=before.tolist(),
            new_first=after.tolist(),
            jump=float(np.linalg.norm(diff)),
            dv=float(np.linalg.norm(frames[k + 1]['eef_velocity_delta'])),
            velocity_before=frames[k]['eef_velocity'],
            velocity_after=frames[k + 1]['eef_velocity'],
            reversal=bool(before[:3] @ after[:3] < 0),
        )
        if spare and 'osc' in old:
            n = min(2, spare, d['retained'])
            start = prev['skipped'] + k - prev_k
            x, y = np.array(old['osc'][start : start + n]), np.array(p['osc'][offset : offset + n])
            record.update(
                old_overlap=x.tolist(),
                new_overlap=y.tolist(),
                same_direction=bool(np.all((x[:, :3] * y[:, :3]).sum(axis=1) > 0)),
                fixed_grip=bool(np.all(np.r_[x[:, 6], y[:, 6]] * before[6] > 0)),
            )
        seams.append(record)

    ms = r['motion_summary']
    opened = ms['first_open_after_close']
    ordinary = np.delete(
        np.linalg.norm(np.diff(actions[:, :3], axis=0), axis=1), [s['after_step'] - 1 for s in seams]
    )
    reasons = Counter(q['rejection'] for q in requests if q['rejection'])
    row = dict(
        **item,
        video=str(path / 'episode.mp4'),
        mode=r['mode'],
        state=r['initial_state_id'],
        delay_ms=r['delay_ms'],
        success=r['success'],
        status=r['status'],
        steps=steps,
        wall_s=r['wall_s'],
        including_drain_and_write_s=r['trace_finished_s'] - origin,
        first_s=times[0],
        wait_s=sum(r['waits_s']),
        wait_count=len(r['waits_s']),
        env_s=float(sum(observed[1:] - times)),
        sim_s=r['simulation_s'],
        requests=len(requests),
        prefetch_cap=r.get('prefetch_cap'),
        single_frame_convs=r.get('single_frame_convs', 0),
        waited_for_inflight=sum(
            bool(q['queue'] and q.get('wait_s') and q.get('retained')) for q in requests
        ),
        rejected=reasons,
        checked_actions=checked,
        cuts=sum(d['skipped'] for _, d, _ in active),
        replacements=sum(s['spare'] > 0 for s in seams),
        fused=0,
        grasp=ms['first_grasp_step'] is not None,
        grasp_step=ms['first_grasp_step'],
        open_step=opened['step'] if opened else None,
        bowl_minus_plate_at_open_m=opened['bowl_minus_plate_m'] if opened else None,
        released_at_end=ms['final']['released_on_plate'],
        settled_at_end=ms['final']['settled_on_plate'],
        jump=max((s['jump'] for s in seams), default=None),
        dv=max((s['dv'] for s in seams), default=None),
        internal_p95=float(np.percentile(ordinary, 95)) if len(ordinary) else None,
        timeline=timeline,
    )
    return row, requests, seams


def summarize(root):
    rows, requests, seams, inputs, steady = [], [], [], {}, {}
    for item, report in records(root):
        row, req, changes = describe(item, report, root)
        key = row['state']
        signature = {
            k: report[k]
            for k in (
                'seed',
                'initial_sha256',
                'settled_sha256',
                'observations',
                'model_sha256',
                'code',
                'task',
                'suite',
                'task_id',
                'controller',
                'control_mode',
                'frequency',
                'wall_frequency',
                'budget',
                'horizon',
                'device',
                'dtype',
            )
        }
        assert inputs.setdefault(key, signature) == signature, f'Unmatched initial state or settings: {key}'
        rows.append(row)
        requests.extend(req)
        seams.extend(changes)
    by_name = {x['name']: x for x in rows}
    reference = {(x['state'], x['delay_ms']): x['internal_p95'] for x in rows if x['mode'] == 'S'}
    for seam in seams:
        x = by_name[seam['episode']]
        limit = reference.get((x['state'], x['delay_ms']))
        seam['sync_p95'] = limit
        seam['candidate'] = bool(
            limit is not None
            and seam['spare']
            and seam['free']
            and seam.get('same_direction')
            and seam.get('fixed_grip')
            and not seam['reversal']
            and seam['jump'] > limit
        )
    for mode in sorted({x['mode'] for x in rows}):
        group = [x for x in rows if x['mode'] == mode and x['delay_ms'] == 0]
        names = {x['name'] for x in group}
        qs = [
            q
            for q in requests
            if q['episode'] in names
            and q['seq'] > 1
            and q['rejection'] in (None, 'queue_exhausted', 'prefix_diverged', 'expired_or_stale', 'gripper_conflict')
            and 'worker_ready_s' in q
        ]
        if qs:
            vals = np.array([q['capture_to_delivery_s'] for q in qs]) * 1000
            steady[mode] = dict(
                n=len(vals),
                p50_ms=float(np.median(vals)),
                p95_ms=float(np.percentile(vals, 95)),
                wait_s=sum(x['wait_s'] for x in group),
            )
    findings = []
    for x in rows:
        if not x['delay_ms'] and not x['state'] and len(findings) < 2:
            findings.append(
                f"{x['mode']} 在初态 0 执行 {x['steps']} 步，墙钟 {x['wall_s']:.2f} 秒，"
                f"首动作后等待 {x['wait_count']} 次，共 {x['wait_s']:.2f} 秒。"
            )
    async_rows = [x for x in rows if x['mode'] == 'A']
    if async_rows and all(x['prefetch_cap'] is not None for x in async_rows):
        findings.append(
            f"本批异步回合有 {sum(x['waited_for_inflight'] for x in async_rows)} 次在队列耗尽后等到在途结果并采用有效后缀。"
            f"因轨迹分歧重新观测 {sum(x['rejected'].get('prefix_diverged', 0) for x in async_rows)} 次。"
        )
    checked = sum(x['checked_actions'] for x in rows)
    audit = (
        f"逐项核对 {checked} 条实际动作与原始 7 维预测。"
        if checked
        else "计时批次未保存各块的原始向量，只核对步号。"
    )
    findings.append(
        audit + f"切换时仍有旧动作 {sum(x['replacements'] for x in rows)} 次，"
        f"满足初筛的融合候选 {sum(s['candidate'] for s in seams)} 次。本批次未执行融合。"
    )
    notes = [
        '成功取 LIBERO 的 is_success。首次双指接触且抬高至少 3 厘米记为抓取。张开指首次闭合后发出开爪指令。'
        f"结束时同时满足松爪、接触盘子和低速的回合有 {sum(x['settled_at_end'] for x in rows)} 个。",
        '稳态取无注入组，排除每回合首请求和终止时作废的请求。计时从相机开始渲染到线程可交付，包含排队与因轨迹分歧作废的计算。等待总和不含首动作。',
        '融合初筛要求有未提交重叠、处于自由运动、方向相容、夹爪不切换且平移跳变量超过同初态同步组块内 P95。仅作本批诊断。',
    ]
    for filename, data in [('requests', requests), ('seams', seams)]:
        (root / f'{filename}.jsonl').write_text(
            ''.join(json.dumps(d, ensure_ascii=False) + '\n' for d in data)
        )
    example = next(
        (x['name'] for x in rows if x['mode'] == 'A' and not x['state'] and not x['delay_ms']), None
    )
    example_requests = [q for q in requests if q['episode'] == example][:5]
    summary = dict(
        example=example_requests,
        title='SmolWAM 的下一段动作接得上吗？',
        findings=findings,
        rows=rows,
        steady=steady,
        notes=notes,
    )
    (root / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False))
    (root / 'index.html').write_text(render(summary))
    print(root / 'index.html', findings, steady)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    summarize(parser.parse_args().batch)

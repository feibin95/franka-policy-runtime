"""Verify paired runs and build a local evidence index without loading the policy."""

import argparse
import csv
import json
from pathlib import Path
import subprocess

from markdown_it import MarkdownIt
import numpy as np

from scripts.phase11e.live import ROUTES, read, save

CONSTANTS = ('backend', 'model_sha256', 'revision', 'code', 'config_sha256', 'device', 'dtype',
             'suite', 'task_id', 'task', 'group', 'frequency', 'wall_frequency', 'budget',
             'control_mode', 'chunk_size', 'horizon', 'action_forward', 'single_frame_convs')


def check_group(root, index):
    trials = {}
    for label, mode in ROUTES.items():
        p = root / 'live' / f'{label}-{index:02d}'
        s = read(p/'summary.json')
        r = read(p/s['report'])
        policy = read(p/'first-policy.json')
        evidence = read(p/'initial-evidence.json')
        keys = {k: r[k] for k in CONSTANTS}
        start = (r['initial_sha256'], r['settled_sha256'], policy, keys)
        if not trials:
            first = start
        assert start == first, p
        assert s['initial_state_id'] == index == r['initial_state_id']
        assert evidence['warmup'] == 10 and evidence['reset_calls'] == 1
        assert r['before_policy']['state_sha256'] == r['settled_sha256']
        assert not s['preview'] and not policy['prefetch'] and all(s['checks'].values())
        assert r['frequency'] == r['wall_frequency'] == 20 and r['group'] == 'B'
        assert r['chunk_size'] == r['horizon'] == 16 and r['backend'] == 'smolwam'
        assert r['device'] == 'mps' and r['dtype'] == 'torch.float32'
        assert r['queue_after_stop'] == r['pending_after_stop'] == 0
        assert len(r['events']) == len(r['language_blocks']) == s['inferences']
        for j, (e, block) in enumerate(zip(r['events'], r['language_blocks'], strict=True)):
            assert e['request_step'] == e['return_step'] == e['activation_step'] == 16*j
            assert e['first_index'] == 0 and e['length'] == 16 and block['text'] == r['task']
        m = s['execution']['manager']
        assert m['mode'] == mode and m['targets'] == s['steps'] and m['ticks'] == 25*s['steps']
        assert m['activation']['active_count'] == 1 and m['release']['active_count'] == 0
        if label == 'C':
            assert 'use_operational_space=true' in (p/'run.log').read_text()
            assert m['release']['osc_updates'] == m['ticks']
        if label == 'B':
            assert m['jtc_profile'] == 'hermite-zero'
        trials[p.name] = s
    return keys, trials


def table(header, rows):
    return '\n'.join(['|'+header+'|', '|'+ '---|'*(1+header.count('|'))] +
                     ['|'+'|'.join('—' if v is None else str(v) for v in row)+'|' for row in rows])


def mm(vec):
    return ' / '.join(f'{x:.2f}' for x in vec)


def replay(root):
    folder = root/'replay-final'
    summary = read(folder/'summary.json')
    samples = {k: read(folder/(k+'1')/'replay.json')['steps'] for k in ROUTES}
    assert all(read(folder/k/'original-check.json')['identical'] for k in ('A1', 'A2'))
    assert summary['repeat_mm'] == 0 and len(summary['fixed_target_steps']) == 7
    assert all(read(folder/f'A-{k}.json')['repeat']['identical'] for k in ('B','C'))
    def gap(a,b):
        return float(1000*np.linalg.norm(np.subtract(a,b)))
    boundaries = {}
    with (root/'replay.csv').open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['route','step','accepted_s','action_7','start_xyz_m','target_xyz_m',
                    'end_xyz_m_next_boundary','gripper_qpos_end_m','first_torque_Nm','gap_to_A_mm'])
        for k, rows in samples.items():
            for i,row in enumerate(rows):
                next_row = rows[i+1]['before'] if i+1<len(rows) else None
                end = next_row['eef_world_m'] if next_row else None
                dist = gap(end, samples['A'][i+1]['before']['eef_world_m']) if end else None
                w.writerow([k,i+1,row['accepted_s'],row['env_input'],row['before']['eef_world_m'],
                          row['goal_m'],end,next_row and next_row['gripper_qpos_m'],row['first_torque_Nm'],dist])
                if i+1 in (1,2,3,32,33,34,35,36,37):
                    boundaries.setdefault(i+1,{})[k] = dict(gap=dist, target=gap(row['goal_m'], samples['A'][i]['goal_m']))
    for k in ('B','C'):
        assert boundaries[1][k]['target'] < 1e-6 and boundaries[1][k]['gap']>max(1e-6,summary['repeat_mm'])
    return boundaries, summary


def build(root):
    pairs = {}
    config = None
    for index in (0,1,5):
        cfg, trips = check_group(root, index)
        if pairs:
            assert cfg == config
        config = cfg
        pairs.update(trips)
    bounds, baseline = replay(root)
    timing = {k:[] for k in ROUTES}
    results, events, detail, controls = [], [], [], []
    verified = {}
    for key,s in pairs.items():
        p = root/'live'/key
        rows = [json.loads(x) for x in (p/'steps.jsonl').read_text().splitlines()]
        if s['initial_state_id'] == 0:
            issued = np.array([r['action'] for r in rows])
            original = np.load(Path(baseline['source'])/'executed.npy')
            overlap = min(len(original),len(issued))
            delta = np.flatnonzero(np.any(original[:overlap] != issued[:overlap],axis=1))
            s['first_action_difference_from_11b'] = int(delta[0])+1 if len(delta) else None
        assert len(rows)==s['steps'] and all(x['free'] for x in rows[:10])
        timing[key[0]].extend(1000*x['execution_s'] for x in rows[:10])
        assert rows[-1]['success'] == s['success'] == s['tool']['success']
        assert all(r['step']==i and r['physics_steps']==25 for i,r in enumerate(rows,1))
        assert not any(r['success'] or r['terminated'] or r['truncated'] for r in rows[:-1])
        frames = subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0','-count_frames',
                 '-show_entries','stream=nb_read_frames','-of','csv=p=0',p/'episode.mp4'],text=True)
        assert int(frames) == len(rows)+1, (key, frames)
        loc = f'live/{key}'
        m = read(p/'motion.json')
        pos = read(p/'positions-replayed.json')
        assert pos['matched_steps'] == len(rows)
        marks = dict(闭爪=m['first_close_step'],碰碗=next((x['step'] for x in rows if x['contact']['gripper_bowl']),None),
                     抬起=m['first_grasp_step'],开爪=(m['first_open_after_close'] or {}).get('step'),
                     脱离=m['first_release_step'],终态=len(rows))
        peak = max(x['bowl_lift_m'] for x in rows)*1000
        verified[key] = {**s, 'markers':marks, 'max_lift_mm':peak, 'frames':int(frames),
                         'released_on_plate':m['final']['released_on_plate'],'settled':m['final']['settled_on_plate']}
        result = '成功' if s['success'] else '预算耗尽' if s['status']=='exhausted' else s['status']
        results.append([key, result, len(rows), s['inferences'], f"{s['simulation_s']:.2f}",f"{s['episode_wall_s']:.2f}",
                        f"{s['waits_count']} / {s['waits_s']:.2f}", f"{s['model_load_s']:.2f} / {s['initial_wait_s']:.2f}",
                        f"[视频]({loc}/episode.mp4) · [报告]({loc}/{s['report']}) · [日志]({loc}/run.log)"])
        events.append([f'[{key}]({loc}/steps.jsonl)',*list(marks.values())[:-1], f'{peak:.1f}',
                       f"{m['final']['bowl_plate_xy_m']*1000:.1f}", '有' if m['final']['contact']['gripper_bowl'] else '无'])
        for name,n in marks.items():
            if n is not None:
                sample=pos['steps'][n-1]
                detail.append([f'[{key}]({loc}/positions-replayed.json)',name,n,mm(sample['gripper_minus_bowl_mm']),
                               mm(sample['bowl_minus_plate_mm']),f"{sample['finger_gap_mm']:.2f}"])
    stats = {}
    for k,v in timing.items():
        steady=np.asarray(v).reshape(3,10)[:,1:].ravel()
        stats[k] = [*np.percentile(v,[50,95]).tolist(),*np.percentile(steady,[50,95]).tolist()]
        controls.append([k,*[f'{x:.2f}' for x in stats[k]]])
    fall = root/'fallback/A-00'
    back = read(fall/'summary.json')
    assert back['preview'] and all(back['checks'].values())
    path = Path(back['report']).with_name('executed.npy')
    same = np.array_equal(np.load(fall/path), np.load(root/'live/A-00'/path))
    assert read(fall/'initial-evidence.json') == read(root/'live/A-00/initial-evidence.json')
    assert read(fall/'first-policy.json') == read(root/'live/A-00/first-policy.json')
    for i,op in enumerate(('observe','preview','observe'),1):
        view = read(fall/f'view-{i}.json')
        assert view['operation']==op and view['before']==view['after']
        assert view['before']['physics_steps']==view['before']['arm_calls']==0
    for k,v in read(root/'isolation/result.json')['routes'].items():
        assert k in ROUTES and v['initial_scene']['initial']==v['reset_scene']['initial']
        assert 'old_epoch_on_new_session' in v['reset_scene']['stages'][0]['checks']
    assert set(read(root/'isolation/result.json')['routes']) == set(ROUTES)
    save(root/'verified.json',dict(config=config, trials=verified, boundary_mm=bounds,
         backend_ms=stats, rollback=back, same_actions_after_preview=same))
    lines = ['# Franka 黑碗放盘 · 三条执行路线',
             'A 原生 OSC　 /　B KDL + JTC　 /　C CRISP OSC。固定工具请求，每回合只调用一次 execute_wam。独立进程运行真实 SmolWAM 和 LIBERO，没有远程规划或恢复重试。',
             '## 01　同起点闭环',
             '实耗包含首次推理、等待、节拍和执行。模型加载独立记录。首轮即最终判定，以 LIBERO 为准。时间单位为秒。',
             table('回合|结果|步数|推理块|仿真|实耗|后续等待次数 / 秒|加载 / 首次等待|证据',results),
             '各初态内部核对物理状态、主相机、腕部相机、9 维状态和首个动作块。固定 MPS FP32、20 Hz、16 步同步、280 步预算。报告里的 group=B 表示同步调度，控制器在 execution.manager.mode 中。',
             '## 02　同动作回放',
             '只用 11B 的 74 条动作。每路回放两次，核对相同状态下的 7 个目标。下表为相对 A 的三维距离，单位 mm。目标在步首采纳，实测取下一步开始前的边界。',
             '![同动作回放偏离](replay-final/deviation.png)',
             table('完成步数|仿真秒|B 目标差|B 末端差|C 目标差|C 末端差',
                    [[n,f'{n*.05:.2f}', *[f"{b[k][field]:.3f}" for k in 'BC' for field in ('target','gap')]]
                    for n,b in bounds.items()]),
             '第 1 步前只有初始化。第 35 步开始闭爪，读第 34 步末的距离。原始 after 是环境返回的位姿缓存，和下一拍刷新后的 50 ms 边界分开保存。最后一步缺少下一拍，CSV 该格留空。',
             table('回放|步数|首次接触秒|LIBERO 成功|终止原因',
                   [[k,r['steps'],(r['contact'] or {}).get('time_s'), '是' if r['success'] else '否',
                     '环境结束' if r['reason']=='environment' else '动作记录用完'] for k,r in baseline['runs'].items()]),
             '[各步输入、起点、目标、力矩和夹爪 CSV](replay.csv) · [两次回放及首次物理接触](replay-final/summary.json) · '+
             ' · '.join(f'[{k} 原始记录](replay-final/{k}1/replay.json)' for k in ROUTES),
             '## 03　闭环抓取过程',
             '各时刻取实际回合每步后的观测。碰碗为夹爪首次接触。抬起要求双指接触且升高至少 30 mm。开爪为闭爪后首次负指令，脱离为抬起后首次不接触。空白表示未观察到。',
             table('回合|闭爪|碰碗|抬起|开爪|脱离|最高 mm|终点碗盘水平距 mm|终点夹爪触碗',events),
             '## 04　控制耗时和回退',
             '每个回合的前 10 步均无接触且有净空。每路 30 次。另列各回合去掉首步后的 27 次。执行接口包含控制桥、25 次物理步、相机与反馈，单位 ms。',
             table('路线|P50|P95|去首步 P50|去首步 P95',controls),
             f"独立回退到 A，先观察、预览、再观察，新增动作和物理步均为 0。随后执行 {back['steps']} 步，环境成功标志 {back['success']}，与首次 A-00 的动作逐项相同为 {same}。",
             '[只读观测](fallback/A-00/view-1.json) · [实际预览](fallback/A-00/view-2.json) · [回退](fallback/A-00/summary.json) · [停止与隔离](isolation/result.json) · [汇总 JSON](verified.json)',
             '## 05　关键时刻三维位置',
             '用每回合实际下发的动作独立回放。逐步核对原回合的速度、手指间距、接触、碗盘位移和环境判定，匹配后补读夹爪控制点。单位 mm，世界坐标 XYZ。此表不增加闭环样本。',
             table('回合|事件|步号|夹爪减碗 XYZ|碗减盘 XYZ|爪宽',detail)]
    if (root.parent/'step-AQRAoidN/displacement.png').is_file():
        lines += ['## 06　固定 5 mm 目标 · 11E.1 原记录','![5 mm 阶跃位移](../step-AQRAoidN/displacement.png)']
    body=MarkdownIt().enable('table').render('\n\n'.join(lines))
    css="""body{max-width:1100px;margin:40px auto 80px;padding:0 24px;font:16px/1.7 system-ui;color:#17344a}
    h2{margin-top:2em;color:#126a72}a{color:#08699e}img{max-width:100%}
    table{border-spacing:0;font-size:14px;width:100%;font-variant-numeric:tabular-nums}
    th,td{text-align:right;border-bottom:1px solid #dce6ed;padding:7px} th{background:#eaf3f5}
    tr:nth-child(even){background:#f6f9fa}td:first-child,th:first-child{text-align:left}tr:hover{background:#fef2d9}"""
    (root/'index.html').write_text('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>11E · Franka</title>'
                                   f'<style>{css}</style><body>{body}</body></html>')
    print('Verified', len(pairs), 'live episodes, A rollback:', back['status'], 'same actions:',same)
    print('Step latency (ms)', stats)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('--check-start', action='store_true')
    args = ap.parse_args()
    if args.check_start:
        check_group(args.root, 0)
        print('00 matched across all three routes')
    else:
        build(args.root)

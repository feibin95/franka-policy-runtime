"""Audit real 09E dialogs, including actual SDK image receipts and dispatched arm commands."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from PIL import Image

from scripts.phase11c.audit import check_manager
from scripts.wam.prepare import CODE, ROOT, REVISION


def load(path):
    return json.loads(path.read_text())


def check(ok, message):
    if not ok:
        raise ValueError(message)


def digest(array):
    return sha256(array.tobytes()).hexdigest()


def match(root, preview, report, pack, actions):
    # Derive an actual frame only when this exact input and command prefix were used.
    same = (preview['instruction'] == report['task'] and report['events'][0]['length'] == 16
            and all(digest(pack[k]) == v for k, v in preview['input_hashes'].items())
            and digest(actions[:16]) == preview['action_sha256']
            and len(actions) >= 16 and 'next_primary' in pack)
    if same:
        sys.path.insert(0, str(ROOT / 'upstream'))
        from smolwam.preprocessing import preprocess_env_frame
        Image.fromarray(preprocess_env_frame(pack['next_primary'])).save(root / 'matched-16.png')
    return same


def audit(root):
    d = load(root / 'dialog.json')
    scene = load(root / 'scene.json')
    check(not d.get('error') and d['model'] == 'gpt-6.2-sol' and d['backend'] == 'smolwam', 'planner')
    check(scene['episode_id'] == root.name == d['episode_id'] and d['turns'], 'scene')
    initial = physical = scene['initial']
    summary, motion, forecast, comparable = [], 0, None, None
    step = 0
    for turn in d['turns']:
        scope = turn['authorization']['scope']
        check(turn['authorization']['model'] == d['model'] and
              turn['authorization']['thread_id'] != d['thread_id'], 'independent scope')
        events = turn['sdk']['events']
        check(turn['status'] == 'completed' and not turn['authorization']['error'], 'turn')
        check(not events or turn['sdk']['thread_id'] == d['thread_id'], 'wrong conversation')
        check(len(events) == len(turn['calls']), 'unaccounted SDK tool call')
        counts = dict(observe=0, preview=0, execute=0, inference=0, denied=0)
        cursor = turn['before']
        check(cursor['step'] == step and cursor['physical'] == physical['state_sha256'], 'turn boundary')
        seen = False
        for call, event in zip(turn['calls'], events):
            op = call['operation']
            check(cursor == call['before'] and cursor['episode_id'] == root.name, 'call boundary')
            cursor = call['after']
            check(event['tool'] == {'observe':'observe_scene', 'execute':'execute_wam',
                                    'preview':'preview_wam'}[op], 'wrong dispatch')
            if not call['admitted']:
                counts['denied'] += 1
                check(cursor == call['before'], 'rejection moved scene')
                continue
            check(event['status'] == 'completed' and call['images'] == event['image_sha256'], 'image receipt')
            check(op == 'observe' or seen and op == scope, 'authorization')
            check(call['instruction'] == event['arguments'].get('instruction',''), 'tool argument')
            counts[op] += 1
            if op in ('observe', 'preview'):
                read = load(root / f"view-{call['read_id']}.json")
                check(call['before'] == cursor and read['before'] == read['after']
                      and read['before']['state_sha256'] == physical['state_sha256']
                      and read['before']['pid'] == initial['pid'] and read['step'] == step
                      and read['queue_before'] == read['queue_after'] == 0, 'read modified state')
                check(not read['worker_created'] or motion > 0, 'premature worker')
                if op == 'observe':
                    check(call['images'] == [read['image_sha256']], 'different scene photo')
                    seen = True
                else:
                    forecast = read['forecast']
                    folder = root / read['folder']
                    check((folder / 'forecast.json').is_file() and load(folder / 'forecast.json') == forecast,
                          'missing or altered preview')
                    check(forecast['revision'] == REVISION and forecast['action_shape'] == [16,7]
                          and forecast['instruction'] == call['instruction'], 'preview model input')
                    counts['inference'] += 1
                continue
            motion += 1
            result = d['executions'][motion-1]
            path = root / f'call-{motion}/B/00'
            r = load(path / 'report.json')
            check(result == load(root / f'result-{motion}.json') and result['before'] == physical,
                  'handoff changed physical state')
            if r.get('execution', {}).get('backend') == 'ManagedSession':
                check_manager(r, d.get('arm_backend', 'osc'))
            controller = {'osc': 'OSC_POSE', 'crisp': 'CRISP OSC', 'kdl-jtc': 'KDL + ros2_control JTC + JointPositionController'}[
                d.get('arm_backend', 'osc')]
            check(r['backend'] == 'smolwam' and r['revision'] == REVISION and r['code'] == CODE
                  and r['device'] == 'mps' and r['group'] == 'B' and r['frequency'] == 20
                  and r['controller'] == controller and r['control_mode'] == 'relative', 'execution config')
            check(r['task'] == call['instruction'] == result['instruction'] and
                  all(b['text'] == r['task'] for b in r['language_blocks']), 'language mismatch')
            blocks = len(r['latencies_s'])
            check(blocks == len(r['language_blocks']) == len(r['events']) > 0, 'inference accounting')
            counts['inference'] += blocks
            actions = np.load(path / 'executed.npy')
            check(actions.shape == (r['steps'],7) and np.isfinite(actions).all()
                  and len(r['dispatch_s']) == len(actions) and np.isin(actions[:,6], [-1,1]).all(), 'arm command')
            with np.load(path / 'first.npz') as pack:
                check(np.array_equal(actions[:16],pack['osc_chunk'][0][:len(actions)]), 'first block')
                if forecast and motion == 1:
                    comparable = match(folder, forecast, r, pack, actions)
            step += len(actions)
            physical = result['after']
            check(step == result['global_step'] == cursor['step'] and r['success'] == result['native_success']
                  and not cursor['pending'] and not cursor['queue'] and physical['pid'] == initial['pid']
                  and abs(physical['sim_time_s']-initial['sim_time_s']-step/20)<1e-6, 'execution accounting')
            if motion == 3:
                check(d['recovery_enabled'] and result['recovery_left'] == 0 and
                      d['executions'][1]['can_continue'] and event['arguments']['target_visible']
                      and event['arguments']['basket_visible'], 'recovery admission')
        check(turn['after'] == cursor, 'turn changed after last tool')
        summary.append(dict(scope=scope, start=turn['before']['step'], end=step, **counts))
    check(motion == len(d['executions']) == len(list(root.glob('command-*.json')))
          and motion <= (2 + int(d['recovery_enabled']) if d['pair'] else 1), 'unexpected motion')
    if motion:
        frames = int(subprocess.check_output(['ffprobe','-v','error','-count_frames','-select_streams','v:0',
                    '-show_entries','stream=nb_read_frames','-of','csv=p=0', str(root / 'episode.mp4')]))
        check(frames == step+1, 'video frame count')
    else:
        check(not (root / 'episode.mp4').exists(), 'unexpected execution video')
    return dict(episode=root.name, warmup=scene['warmup'], turns=summary, matched_16=comparable,
                native_success=d['executions'][-1]['native_success'] if motion else None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episodes', nargs='+', type=Path)
    args = parser.parse_args()
    print(json.dumps([audit(path) for path in args.episodes], ensure_ascii=False, indent=2))

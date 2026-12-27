"""Verify a recorded pair offline. A valid experiment may contain unsuccessful grasps."""

from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

from scripts.phase09a.review import no_motion, read


def folder(batch, label):
    lines = (batch / f'{label}.log').read_text().splitlines()
    path, = [Path(line[7:]) for line in lines if line.startswith('OUTPUT ')]
    return path


def executed(path, scene, live):
    plan = read(path / 'planner.json')
    episode = path / 'B' / f"{scene['initial_state_id']:02d}"
    report = read(episode / 'report.json')
    checked = read(path / 'checked.json')
    assert checked['unchanged'] and scene['captured'] == checked['after_decision'] == report['before_policy']
    assert report['settled_sha256'] == scene['captured']['state_sha256']
    assert scene['observations'] == report['observations']
    assert scene['task'] == report['environment_task'] != report['task']
    call, = [c for c in plan['planner_calls'] if c['tool'] == 'execute_vla']
    assert live['vla_calls'] == 1 and plan['user_request'] == live['request']
    assert plan['execution']['episode_id'] == report['episode_id'] == path.name
    assert call['args']['instruction'] == plan['execution']['instruction'] == report['task']
    blocks = report['language_blocks']
    assert [b['step'] for b in blocks] == list(range(0, report['steps'], report['horizon']))
    assert [e['request_step'] for e in report['events']] == [b['step'] for b in blocks]
    with np.load(episode / 'first.npz') as inputs:
        mask = inputs['observation.language.attention_mask'][0].astype(bool)
        ids = inputs['observation.language.tokens'][0][mask].tolist()
    assert ids and all(b['ids'] == ids and b['text'] == report['task'] + '\n' for b in blocks)
    assert report['queue_after_stop'] == report['pending_after_stop'] == 0
    assert report['group'] == 'B' and report['controller'] == 'OSC_POSE'
    frames = subprocess.check_output(['ffprobe', '-v', 'error', '-select_streams', 'v:0',
              '-count_frames', '-show_entries', 'stream=nb_read_frames', '-of', 'csv=p=0',
              episode / 'episode.mp4'], text=True)
    assert int(frames) == report['steps'] + 1
    m = report['object_metrics']
    assert m['initial_valid'] and m['initial'] == scene['initial_objects']
    assert m['final']['step'] == report['steps'] == len(m['steps']) - 1
    assert m['success'] == report['target_success'] == plan['execution']['success']
    assert report['success'] == plan['execution']['environment_success']
    if m['success']:
        assert m['success_step'] == report['steps'] and report['status'] == 'target_reached'
    if (path / 'vision.json').exists():
        assert read(path / 'vision.json')['status'] == 'not_adapted'
    objects = {}
    for name, final in m['final']['objects'].items():
        contacts = [s['step'] for s in m['steps'] if s['objects'][name]['gripper_contact']]
        objects[name] = dict(in_basket=final['in_basket'], contact_steps=contacts,
                             peak_lift_m=max(s['objects'][name]['lift_from_initial_m'] for s in m['steps'][1:]),
                             **m['objects'][name])
    return report, dict(tool=call['tool'], args=call['args'], text=blocks[0]['text'], ids=ids,
                        blocks=len(blocks), steps=report['steps'], frames=int(frames),
                        first_grasp=m['first_grasp'], objects=objects, target=m['target'],
                        stable_from=m['success_start_step'], confirmed=m['success_step'],
                        stop=report['status'], target_success=m['success'], native_success=report['success'])


def review(batch):
    rows, scenes, runs, threads = {}, {}, {}, set()
    for label in ('T0', 'T1', 'T2'):
        path = folder(batch, label)
        scene, decision, live = [read(path / f'{name}.json') for name in ('scene', 'decision', 'live')]
        assert path.name == scene['episode_id'] == live['episode_id']
        assert decision['request'] == live['request']
        assert (path / 'prompt.txt').read_bytes() == (folder(batch, 'T0') / 'prompt.txt').read_bytes()
        sdk = decision['sdk']
        assert sdk['thread_id'] and sdk['thread_id'] not in threads
        threads.add(sdk['thread_id'])
        if not decision['error']:
            receipt = sdk['events'][0]
            assert receipt['tool'] == 'inspect_scene' and receipt['status'] == 'completed'
            assert receipt['completed_at_ms'] <= sdk['finish_started_ms']
            assert receipt['image_sha256'] == [scene['image_sha256']] == [sha256((path / 'initial.png').read_bytes()).hexdigest()]
        scenes[label] = scene
        row = dict(**live, decision=decision['decision'], evidence=decision['model_decision'],
                   error=decision['error'], steps=0, image_sha256=scene['image_sha256'])
        if live['vla_calls']:
            assert label != 'T0' and decision['decision'] == 'execute'
            runs[label], detail = executed(path, scene, live)
            row.update(detail)
        else:
            no_motion(path)
        rows[label] = row
        print(label, path.name, row['decision'], row['steps'], row.get('first_grasp'), row.get('stop'))
    assert rows['T0']['request'] == rows['T1']['request'] != rows['T2']['request']
    assert scenes['T0']['inspection_size'] == scenes['T1']['inspection_size']
    for key in ('suite', 'task_id', 'initial_state_id', 'seed', 'initial_sha256', 'initial_objects',
                'observations', 'robot_state', 'image_sha256', 'warmup_steps', 'inspection_size'):
        assert scenes['T1'][key] == scenes['T2'][key], key
    state = scenes['T1']['captured']['state_sha256']
    assert state == scenes['T2']['captured']['state_sha256']
    result = dict(cases=rows, state_sha256=state, paired=len(runs) == 2)
    if result['paired']:
        a, b = runs['T1'], runs['T2']
        assert (folder(batch, 'T1') / 'execution_prompt.txt').read_bytes() == (folder(batch, 'T2') / 'execution_prompt.txt').read_bytes()
        for key in ('model_sha256', 'config_sha256', 'revision', 'control_mode', 'frequency', 'wall_frequency',
                    'chunk_size', 'horizon', 'budget', 'delay_ms', 'versions', 'device'):
            assert a[key] == b[key], key
        for x, y in zip(a['language_blocks'], b['language_blocks']):
            assert x['noise_sha256'] == y['noise_sha256']
        first_a, first_b = [folder(batch, label) / 'B' / f"{scenes[label]['initial_state_id']:02d}" / 'first.npz'
                            for label in ('T1', 'T2')]
        with np.load(first_a) as x, np.load(first_b) as y:
            for key in ('observation.state', 'observation.images.camera1', 'observation.images.camera2'):
                assert np.array_equal(x[key], y[key]), key
        result['matched_noise_blocks'] = min(len(a['language_blocks']), len(b['language_blocks']))
        result['different_tokens'] = rows['T1']['ids'] != rows['T2']['ids']
        actions = [np.load(path.with_name('executed.npy')) for path in (first_a, first_b)]
        result['first_action_max_abs_delta'] = float(np.max(np.abs(actions[0][0] - actions[1][0])))
        print('Matched state, images, robot, model, schedule and noise. Different tokens:', result['different_tokens'])
    (batch / 'review.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    review(Path(sys.argv[1]).resolve())

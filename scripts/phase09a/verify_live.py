"""Verify one saved 09A.3 success from its image receipt through the B episode."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess


def check(out):
    def read(name):
        return json.loads((out / name).read_text())

    scene, decision = read('scene.json'), read('decision.json')
    checked, plan, live = read('checked.json'), read('planner.json'), read('live.json')
    report = read('B/00/report.json')
    assert scene['episode_id'] == live['episode_id'] == report['episode_id'] == out.name
    assert (scene['suite'], scene['task_id'], scene['initial_state_id'], scene['seed']) == (
        'libero_spatial', 0, 0, 42)
    assert decision['request'] == plan['user_request'] == live['request']
    assert decision['decision'] == 'execute' and not decision['error']
    assert decision['calls'] == ['inspect_scene', 'finish']
    receipt, finish = decision['sdk']['events']
    assert receipt['status'] == 'completed' and finish['arguments']['decision'] == 'execute'
    assert receipt['completed_at_ms'] <= decision['sdk']['finish_started_ms']
    png = (out / 'initial.png').read_bytes()
    assert receipt['image_sha256'] == [sha256(png).hexdigest()] == [scene['image_sha256']]
    if scene.get('inspection_size', 360) == 360:
        assert png == (out / 'B/00/main.png').read_bytes()
    assert checked['unchanged'] and scene['captured'] == checked['after_decision'] == report['before_policy']
    assert report['before_policy']['state_sha256'] == report['settled_sha256']
    assert report['before_policy']['rgb_sha256'] == report['observations'][scene['camera']][-1]
    # RPent can stop on the Toolkit finish result before the SDK emits the final transcript event.
    calls = [call['tool'] for call in plan['planner_calls']]
    assert calls in (['execute_vla'], ['execute_vla', 'finish'])
    assert plan['stop_reason'] == 'finish' and not plan['error']
    assert plan['model_finish']['_finish'] is True and plan['model_finish']['status'] == 'success'
    if calls[-1] == 'finish':
        assert dict(_finish=True, **plan['planner_calls'][-1]['args']) == plan['model_finish']
    assert scene['task'] == report.get('environment_task', report['task'])
    assert plan['planner_calls'][0]['args']['instruction'] == plan['execution']['instruction'] == report['task']
    if 'language_blocks' in report:
        blocks = report['language_blocks']
        assert len(blocks) == len(report['events']) > 0
        assert all(b['text'].strip() == report['task'] and b['ids'] == blocks[0]['ids'] for b in blocks)
    assert live['vla_calls'] == 1 and report['group'] == 'B' and report['events'][0]['request_step'] == 0
    assert live['status'] == report['status'] == 'success' and report['success'] is True
    assert plan['verified_success'] and plan['model_finish']['summary'] == live['reply']
    steps = report['steps']
    assert steps == len(report['dispatch_s']) == plan['execution']['steps'] > 0
    log = (out / 'run.log').read_text().splitlines()
    tags = ('SCENE_READY', 'TOOL_CALL', 'SCENE_VERIFIED', 'System1 BEGIN', 'RESUME B',
            'FIRST', 'END', 'SCENE_CLOSED', 'TOOL_RESULT')
    assert not any(line.startswith('RESET B') for line in log)
    assert [tag for line in log for tag in tags if line.startswith(tag + ' ')] == list(tags)
    frames = subprocess.check_output(['ffprobe', '-v', 'error', '-select_streams', 'v:0',
                                      '-count_frames', '-show_entries', 'stream=nb_read_frames',
                                      '-of', 'csv=p=0', out / 'B/00/episode.mp4'], text=True)
    assert int(frames) == steps + 1
    print('PASS', out.name, 'same scene', scene['captured']['pid'], 'warmup', scene['warmup_steps'],
          'VLA calls', live['vla_calls'], 'steps', steps, 'success', report['success'], 'frames', int(frames))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report', type=Path, required=True)
    check(parser.parse_args().report.resolve())

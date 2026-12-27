"""Check four saved RPent requests, or run the four live Sol cases with --online."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from scripts.phase07.plan_vla import SCENE


GOAL = '把盘子和小烤盅之间的黑碗放到盘子上。'
CASES = [
    ('normal', GOAL, 280, 'success'),
    ('limited', GOAL, 1, 'exhausted'),
    ('reject', '把红色积木放进抽屉', 280, 'unsupported'),
    ('repeat', GOAL, 280, 'success'),
]


def run(request, budget, expected):
    command = [sys.executable, '-B', '-m', 'scripts.phase07.plan_vla',
               '--instruction', request, '--steps', str(budget)]
    env = dict(os.environ, RPENT_MODEL='codex', CODEX_MODEL='gpt-6.2-sol')
    proc = subprocess.run(command, env=env, stdout=subprocess.PIPE, text=True)
    paths = [Path(line.removeprefix('RPENT_REPORT ')) for line in proc.stdout.splitlines()
             if line.startswith('RPENT_REPORT ')]
    assert len(paths) == 1 and proc.returncode == (0 if expected == 'success' else 1), paths
    return paths[0].parent


def check(folder, request, budget, expected):
    plan = json.loads((folder / 'planner.json').read_text())
    assert plan['user_request'] == request and plan['requested_model'] == 'gpt-6.2-sol'
    assert plan['backend'] == 'codex' and plan['stop_reason'] == 'finish' and not plan['error']
    finish = plan['model_finish']
    success = expected == 'success'
    assert finish['status'] == ('success' if success else 'failure') and finish['summary']
    assert plan['verified_success'] is success
    motions = [c for c in plan['planner_calls'] if c['tool'] != 'finish']
    if expected == 'unsupported':
        assert not motions and not plan['execution']
        assert not any((folder / name).exists() for name in ('run.log', 'B', 'result.json'))
        return None

    assert len(motions) == 1 and motions[0]['tool'] == 'execute_vla'
    result = json.loads((folder / 'result.json').read_text())
    assert result == plan['execution']
    episode = folder / 'B/00'
    report = json.loads((episode / 'report.json').read_text())
    assert report['group'] == 'B' and report['suite'] == 'libero_spatial' and report['task_id'] == 0
    assert report['initial_state_id'] == 0 and report['budget'] == budget
    assert folder.name == result['episode_id'] == report['episode_id']
    assert folder.name in finish['summary'], 'reply must identify the current episode'
    assert motions[0]['args']['instruction'] == result['instruction'] == report['task'] == SCENE
    assert result['status'] == report['status'] == expected
    assert result['success'] is report['success'] is success
    assert result['steps'] == report['steps'] == len(report['dispatch_s'])
    assert 0 < report['steps'] <= budget and report['events'][0]['request_step'] == 0
    log = (folder / 'run.log').read_text().splitlines()
    for tag in ('TOOL_CALL ', 'System1 BEGIN ', 'RESET B ', 'END ', 'TOOL_RESULT '):
        assert sum(line.startswith(tag) for line in log) == 1, tag
    assert f"TOOL_RESULT {folder.name} {expected} {success}" in log
    assert any(line.startswith(f'System1 BEGIN {folder.name} B 0 ') for line in log)
    assert Path(result['video']).resolve() == episode / 'episode.mp4'
    frames = subprocess.check_output(['ffprobe', '-v', 'error', '-select_streams', 'v:0',
                                      '-count_frames', '-show_entries', 'stream=nb_read_frames',
                                      '-of', 'csv=p=0', result['video']], text=True)
    assert int(frames) == report['steps'] + 1  # includes the reset frame
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--online', action='store_true', help='consume four real planner sessions')
    mode.add_argument('--reports', type=Path, nargs=4, metavar='DIR')
    args = parser.parse_args()
    seen = set()
    for i, (name, request, budget, expected) in enumerate(CASES):
        folder = run(request, budget, expected) if args.online else args.reports[i].resolve()
        print(name, folder, flush=True)
        assert folder.name not in seen
        seen.add(folder.name)
        report = check(folder, request, budget, expected)
        if name == 'normal':
            first = report
        elif report:
            for key in ('seed', 'initial_sha256', 'settled_sha256', 'model_sha256', 'frequency'):
                assert report[key] == first[key], key
        print('PASS', expected, 'steps', report['steps'] if report else 0, flush=True)


if __name__ == '__main__':
    main()

"""Check a recorded 8.4 run, or exercise one online regression with a visual call spy."""

import argparse
from contextlib import redirect_stdout
from hashlib import sha256
from io import StringIO
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

from scripts.phase07 import plan_vla
from scripts.phase07.verify_vla import GOAL, check


def verify_episode(folder, timeout=False):
    report = check(folder, GOAL, 280, 'success')
    vision = json.loads((folder / 'vision.json').read_text())
    assert vision['episode_id'] == folder.name and vision['steps'] == report['steps']
    assert vision['task'] == GOAL
    pair = [(folder / 'B/00' / name).read_bytes() for name in ('main.png', 'last.png')]
    assert vision['sha256'] == [sha256(png).hexdigest() for png in pair]
    if timeout:
        assert vision['error']['type'] == 'TimeoutError' and vision['parsed'] is None
    else:
        assert vision['model'] == 'gpt-6.2-sol' and not vision['error']
        assert vision['ephemeral'] and not vision['parent']
        assert vision['parsed'] == json.loads(vision['raw'])
        # A visual disagreement is a valid result, not an integration failure.
        print('LIBERO', report['success'], 'vision', vision['parsed']['verdict'])
    return pair


def regression(case):
    reject = case.startswith('reject')
    task = '把红色积木放进抽屉' if reject else GOAL
    argv = ['plan_vla', '--instruction', task]
    if case in ('timeout', 'reject-on'):
        argv.append('--vision-check')
    with (patch.object(sys, 'argv', argv),
          patch.dict(os.environ, RPENT_MODEL='codex', CODEX_MODEL='gpt-6.2-sol'),
          patch('scripts.phase08.judge.judge_placement', side_effect=TimeoutError('simulated vision timeout')) as spy,
          redirect_stdout(StringIO()) as output):
        code = plan_vla.main()
    print(output.getvalue(), end='')
    folder, = [Path(line.split(' ', 1)[1]).parent for line in output.getvalue().splitlines()
               if line.startswith('RPENT_REPORT ')]
    assert code == (1 if reject else 0)
    original = json.loads((folder / 'planner.json').read_text())['model_finish']['summary']
    assert original in output.getvalue()
    if case == 'timeout':
        pair = verify_episode(folder, timeout=True)
        spy.assert_awaited_once_with(task, *pair)
    else:
        check(folder, task, 280, 'unsupported' if reject else 'success')
        spy.assert_not_called()
        assert not (folder / 'vision.json').exists()
    print('PASS', case, folder.name, 'exit', code, 'visual calls', spy.await_count)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--report', type=Path, help='check a saved normal run without using a model')
    mode.add_argument('--online', choices=('timeout', 'off', 'reject', 'reject-on'),
                      help='use the real planner and simulator, intercept only the image call')
    args = parser.parse_args()
    if args.report:
        verify_episode(args.report.resolve())
        print('PASS', args.report.name)
    else:
        regression(args.online)

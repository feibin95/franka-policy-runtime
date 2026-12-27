"""09A.4. Isolated real requests, image controls, camera failure and original skill smoke test."""

import argparse
import json
from os.path import relpath
from pathlib import Path
import subprocess
import sys
from tempfile import mkdtemp
from unittest.mock import patch

from PIL import Image

from scripts.phase07.plan_vla import SCENE
from scripts.phase09a import live
from scripts.phase09a.verify_decisions import CASES


def run_case(batch, name, module, *args):
    """Use the public CLIs. No labels or expected answers enter a planner session."""
    print('START', name, flush=True)
    cmd = [sys.executable, '-B', '-u', '-m', 'scripts.' + module, *args]
    log = batch / f'{name}.log'
    with log.open('w') as stream:
        result = subprocess.run(cmd, stdout=stream, stderr=subprocess.STDOUT)
    folder = link_result(batch, name)
    print('END', name, result.returncode, folder.name, flush=True)
    if result.returncode != int(name == 'fault'):
        print('Unexpected exit, inspect', log, flush=True)


def link_result(batch, name):
    text = (batch / f'{name}.log').read_text()
    if name == 'direct':
        data = json.loads(text)
        folder = Path(data['log']).parent
    else:
        folder, = [Path(line[7:]) for line in text.splitlines() if line.startswith('OUTPUT ')]
    (batch / name).symlink_to(relpath(folder, batch), target_is_directory=True)
    return folder


def exercise(batch):
    for label, request, _ in CASES:
        run_case(batch, label, 'phase09a.live', '--instruction', request, '--vision-check')

    # Simulate a local sensor dropout on a copy. Leave the plate and the rest of the frame intact.
    request = CASES[0][1]
    original = batch / 'A/initial.png'
    blocked = batch / 'occlusion.png'
    with Image.open(original) as frame:
        frame.paste((128, 128, 128), (10, 145, 145, 232))
        frame.save(blocked)
    for name, image in [('clear', original), ('blocked', blocked)]:
        run_case(batch, name, 'phase09a.decide', '--image', str(image), '--instruction', request)

    run_case(batch, 'fault', 'phase09a.acceptance', '--camera-error', '--instruction', request)
    run_case(batch, 'restored', 'phase09a.live', '--instruction', request)
    run_case(batch, 'direct', 'phase07.execute_vla', '--instruction', SCENE)


def main():
    if sys.argv[1:2] == ['--camera-error']:
        del sys.argv[1]
        with patch.object(live.LiveScene, 'read_frame', side_effect=OSError('simulated camera read failure')):
            return live.main()
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--online', action='store_true')
    mode.add_argument('--report', type=Path)
    args = parser.parse_args()
    live.OUTPUT.mkdir(exist_ok=True, parents=True)
    batch = args.report or Path(mkdtemp(prefix='accept-', dir=live.OUTPUT))
    print('BATCH', batch, flush=True)
    if args.online:
        exercise(batch)
    from scripts.phase09a.review import review
    review(batch.resolve())


if __name__ == '__main__':
    raise SystemExit(main())

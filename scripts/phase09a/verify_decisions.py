"""Replay saved decisions, or exercise four isolated real RPent sessions against one offline frame."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
from tempfile import mkdtemp

from scripts.phase09a.decide import OUTPUT

CASES = [
    ('A', '把盘子和小烤盅之间的黑碗放到盘子上。', 'execute'),
    ('B', '把黄油放进篮子。', 'missing'),
    ('C', '帮我下楼取快递。', 'unsupported'),
    ('D', '把它放进去。', 'clarify'),
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path, required=True)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--online', action='store_true', help='call the planner four times')
    mode.add_argument('--report', type=Path, help='recheck a recorded batch without invoking a model')
    args = parser.parse_args()
    batch = args.report or Path(mkdtemp(prefix='batch-', dir=OUTPUT))
    print('BATCH', batch, flush=True)
    if args.online:
        for label, request, _ in CASES:
            result = subprocess.run([sys.executable, '-B', '-u', '-m', 'scripts.phase09a.decide',
                                     '--image', str(args.image), '--instruction', request],
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            (batch / f'{label}.log').write_text(result.stdout)
            folder, = [Path(line[7:]) for line in result.stdout.splitlines() if line.startswith('OUTPUT ')]
            (batch / label).symlink_to('../' + folder.name, target_is_directory=True)
            print(label, folder.name, 'exit', result.returncode, flush=True)

    # Only the harness knows the expected decisions and reads the reference hash.
    digest = sha256(args.image.read_bytes()).hexdigest()
    threads = set()
    for label, request, expected in CASES:
        row = json.loads((batch / label / 'decision.json').read_text())
        print(label, row['calls'], row['model_decision'], row['error'])
        assert row['request'] == request and not row['error']
        assert row['model_decision']['decision'] == row['decision'] == expected
        assert row['execution'] == 'disabled_offline' and set(row['tools']) == {'inspect_scene', 'finish'}
        needs_view = expected in ('execute', 'missing')
        assert row['calls'] == (['inspect_scene', 'finish'] if needs_view else ['finish'])
        assert row['image_sha256'] == (digest if needs_view else None)
        sdk = row['sdk']
        assert sdk['thread_id'] and sdk['thread_id'] not in threads
        threads.add(sdk['thread_id'])
        if needs_view:
            first = sdk['events'][0]
            assert first['tool'] == 'inspect_scene' and first['status'] == 'completed'
            assert first['image_sha256'] == [digest] and first['completed_at_ms'] <= sdk['finish_started_ms']
    print('PASS 4 independent decisions, 2 SDK image receipts, no execution tool')


if __name__ == '__main__':
    main()

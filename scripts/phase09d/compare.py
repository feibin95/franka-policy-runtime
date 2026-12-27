"""Verify a real recovery pair without importing the model or simulator."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

from scripts.phase09c.verify import load, require, verify


def compare(off, on):
    records = []
    for path, enabled in ((off, False), (on, True)):
        verify(path)
        rec = load(path / 'episode.json')
        require(rec['mode'] == 'rpent' and rec['recovery_enabled'] == enabled
                and rec['interrupt_second'] and len(rec['calls']) >= 2
                and rec['calls'][1]['interrupted'], 'did not reproduce the interruption')
        records.append(rec)
    left, right = records
    require(left['backend'] == right['backend'], 'cannot pair different policy backends')
    require(left['request'] == right['request'] and left['model'] == right['model']
            and left['sdk']['thread_id'] != right['sdk']['thread_id'], 'planner request/session')
    hashes = []
    for n in (1, 2):
        a, b = left['calls'][n-1], right['calls'][n-1]
        require(a['instruction'] == b['instruction'], 'unpaired tool arguments')
        for boundary in ('before', 'after'):
            def physical(call):
                return {k: value for k, value in call[boundary].items() if k != 'pid'}
            require(physical(a) == physical(b), f'call {n} {boundary} differs')
        folders = [path / f'call-{n}/B/00' for path in (off, on)]
        x, y = (load(p / 'report.json') for p in folders)
        for key in ('seed', 'initial_state_id', 'suite', 'task_id', 'group', 'frequency',
                    'controller', 'model_sha256', 'config_sha256', 'revision', 'horizon',
                    'chunk_size', 'budget', 'language_blocks', 'queued_before_stop'):
            require(x[key] == y[key], f'call {n} changed {key}')
        digests = [sha256((p / 'executed.npy').read_bytes()).hexdigest() for p in folders]
        require(digests[0] == digests[1], f'call {n} executed action arrays differ')
        hashes.append(digests[0])
    interrupted = right['calls'][1]
    third = right['calls'][2] if len(right['calls']) == 3 else None
    return dict(off=off.name, on=on.name, backend=right['backend'], matched_interruption=True,
                step=interrupted['global_step'], physical_state=interrupted['after']['state_sha256'],
                executed_sha256=hashes, remaining_steps=interrupted['remaining_steps'],
                recovery_target=third['target'] if third else None,
                continued=bool(third and third['before'] == interrupted['after']),
                verified_all=right['verified_all'], native_success=right['calls'][-1]['native_success'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('off', type=Path)
    parser.add_argument('on', type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(args.off, args.on), ensure_ascii=False, indent=2))

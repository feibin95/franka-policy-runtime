"""Recheck published simulation receipts without a model, credentials or ROS."""
from pathlib import Path

from scripts.phase12.audit import audit, read


EVIDENCE = Path(__file__).resolve().parents[2] / 'docs' / 'evidence' / 'runtime'
CASES = ('sync', 'normal', 'cancel', 'cancel-running', 'lost',
         'pair', 'pair-off', 'pair-on', 'pair-cancel')


def check_scheduling():
    data = read(EVIDENCE.parent / 'scheduling.json')
    assert len(data) == 6
    for state in (0, 1, 5):
        sync, prefetch = [r for r in data if r['initial_state_id'] == state]
        assert (sync['mode'], prefetch['mode']) == ('S', 'A')
        for field in ('task', 'revision', 'device', 'seed', 'frequency', 'settled_sha256'):
            assert sync[field] == prefetch[field], (state, field)
        waits = [sum(r['waits_s']) for r in (sync, prefetch)]
        print(f"Scene {state:02}   queue wait (s)   sync {waits[0]:.3f}   prefetch {waits[1]:.3f}")


def main():
    if not __debug__:
        raise SystemExit('Run without -O: the runtime auditor uses assertions.')
    check_scheduling()
    handoffs = []
    n_steps = n_calls = n_ticks = 0
    for case in CASES:
        folder = EVIDENCE / case
        rows = audit(case, folder)
        dialog = read(folder / 'dialog.json')
        calls = dialog['executions']
        admitted = [tool['instruction'] for turn in dialog['turns']
                    for tool in turn['calls'] if tool['admitted'] and tool['operation'] == 'execute']
        assert admitted == [call['instruction'] for call in calls], case
        for i, call in enumerate(calls, 1):
            report = read(folder / f'call-{i}/B/00/report.json')
            assert report['execution_id'] == call['execution_id'], case
            assert report['backend'] == 'smolwam' and report['frequency'] == 20, case
        if case in ('pair-off', 'pair-on', 'pair-cancel'):
            state = calls[1]['after']
            handoffs.append(tuple(state[key] for key in
                                  ('global_step', 'sim_time_s', 'state_sha256', 'image_sha256')))
        steps = sum(r['completed'] for r in rows)
        ticks = sum(r['ticks'] for r in rows)
        n_calls += len(rows)
        n_steps += steps
        n_ticks += ticks
        print(f"{case:15} {len(rows)} call(s)  {steps:3} steps  {ticks:4} ticks  {rows[-1]['reason']}")
    assert len(set(handoffs)) == 1, 'The three interrupted scenes differ'
    print(f'Matched interruption at step {handoffs[0][0]} (time, physics, camera).')
    print(f'Verified {len(CASES)} archived runs, {n_calls} calls, {n_steps} steps, {n_ticks} ticks.')


if __name__ == '__main__':
    main()

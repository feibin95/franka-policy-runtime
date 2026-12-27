"""Recheck published simulation receipts without a model, credentials or ROS."""
from hashlib import sha256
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


def check_tabletop():
    """Verify tool receipts, scene continuity and the original two-camera videos."""
    folder = EVIDENCE.parent / 'tabletop'
    for name, video, frames in (
        ('tidy-03', 'tabletop-raw.mp4', ['after-1', 'after-2']),
        ('tidy-interrupt', 'tabletop-interrupt-raw.mp4', ['after-1', 'interrupted', 'recovered']),
    ):
        data = read(folder / f'{name}.json')
        first, task = data['turns']
        assert not first['tools'] and first['actions_before'] == first['actions_after'] == 0
        observe, *tools = task['tools']
        runs = data['executions']
        assert len(tools) == len(runs) == len(frames)
        assert observe['tool'] == 'observe_scene' and observe['global_step'] == 0
        assert observe['image_sha256'] == [sha256((folder / 'initial.png').read_bytes()).hexdigest()]
        previous = observe
        for i, (tool, run, frame) in enumerate(zip(tools, runs, frames)):
            assert tool['tool'] == 'execute_wam' and tool['admitted'] and tool['status'] == 'completed'
            assert [run['before']['image_sha256']] == previous['image_sha256']
            assert run['before']['global_step'] == previous['global_step']
            if i:
                assert runs[i-1]['after'] == run['before']
            assert run['model_inputs'] and all(block['text'] == tool['instruction'] == run['instruction']
                                               for block in run['model_inputs'])
            assert run['ticks'] == 25 * run['steps'] and run['pending'] == run['queue_after'] == 0
            assert tool['global_step'] == run['after']['global_step'] == previous['global_step'] + run['steps']
            assert tool['image_sha256'] == [run['after']['image_sha256']] == [
                sha256((folder / f'{frame}.png').read_bytes()).hexdigest()]
            previous = tool
        if data['interrupt_second']:
            assert runs[1]['interrupted'] and runs[1]['gripper_empty']
            assert runs[0]['target'] != runs[1]['target'] == runs[2]['target']
            assert [run['recovery_left'] for run in runs] == [1, 1, 0]
        assert runs[-1]['native_success'] and runs[-1]['both_in_basket'] and not previous['verified_all']
        assert sha256((folder.parents[1] / 'media' / video).read_bytes()).hexdigest() == data['original_video_sha256']
        print(f"{name:15} {len(runs)} calls   {previous['global_step']} steps   images and video verified")


def main():
    if not __debug__:
        raise SystemExit('Run without -O: the runtime auditor uses assertions.')
    check_tabletop()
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

"""Audit a real demo from retained receipts. Never send a command."""
import json
from pathlib import Path
from sys import argv

from scripts.phase11c.audit import check_manager


def read(path):
    return json.loads(path.read_text())


def audit(case, folder):
    dialog = read(folder/'dialog.json')
    calls = dialog['executions']
    assert len(calls) == {'pair': 2, 'pair-cancel': 2, 'pair-on': 3, 'pair-off': 2}.get(case, 1)
    assert len({r['task_id'] for r in calls}) == 1
    assert len({r['execution_id'] for r in calls}) == len(calls)
    rows = []
    for i, result in enumerate(calls, 1):
        events = [json.loads(s) for s in (folder/f'events-{i}.jsonl').read_text().splitlines()]
        def select(name):
            return [e for e in events if e['event'] == name]

        def one(name):
            entry, = select(name)
            return entry

        report = read(folder/f'call-{i}/B/00/report.json')
        manager = check_manager(report, 'osc')
        assert all(e['execution_id'] == result['execution_id'] for e in events)
        assert result['call'] == result['epoch'] == i
        assert result['steps'] == report['steps'] == manager['targets']
        assert result['queue_after'] == result['pending'] == 0
        assert result['instruction'] == report['task']
        assert result['before']['global_step'] + result['steps'] == result['global_step']
        if i > 1:
            assert calls[i-2]['after'] == result['before']
        for name in ('submit', 'accepted', 'completed', 'environment_return', 'receipt'):
            assert [e['step'] for e in select(name)] == list(range(result['steps'])), name
        snap = one('dispatch_closed')
        assert snap['confirmed'] and snap['pending'] is None and not snap['inference_draining']
        t2 = one('inhibited')['monotonic_s']
        assert not any(e['monotonic_s'] >= t2 for e in select('accepted'))
        assert not any(e['monotonic_s'] > one('T3')['monotonic_s'] for e in select('completed'))
        row = dict(call=i, execution_id=result['execution_id'], reason=result['stop'],
                   completed=snap['completed'], global_step=result['global_step'], targets=manager['targets'],
                   ticks=manager['ticks'], requests=len(select('inference_started')), wall_s=report['wall_s'],
                   native_success=result['native_success'], pending=snap['pending'], after_T2=0,
                   recovery_left=result.get('recovery_left'), stable_steps=result.get('stable_steps'))
        if select('T0'):
            reply = read(folder/f'stop-{i}.json')
            t0 = one('T0')['monotonic_s']
            times = [t0, one('T1')['monotonic_s'], t2, one('T3')['monotonic_s'], reply['t4']]
            assert times[4] >= times[3] >= max(times[1:3]) and reply['evidence']['confirmed']
            assert snap['fired'] and result['stop'] == reply['reason']
            row.update(ms_from_T0=[round((t - t0)*1000, 3) for t in times],
                       T0_to_T2=sum(t0 <= e['monotonic_s'] < t2 for e in select('accepted')),
                       after_T4=sum(e['monotonic_s'] > times[4] for e in select('completed')))
            assert row['after_T4'] == 0
        rows.append(row)
    if case in ('cancel', 'cancel-running', 'pair-cancel'):
        assert result['stop'] == 'user_cancelled' and len(select('barrier')) == 1
        if case != 'pair-cancel':
            old = one('inference_discarded')['request_id']
            if case == 'cancel':
                assert one('barrier_released')['monotonic_s'] >= t0
            else:
                assert select('inference_started')[-1]['monotonic_s'] < t0
                assert select('inference_finished')[-1]['monotonic_s'] > t2
            assert not any(e['request_id'] == old for e in select('inference_accepted'))
    elif case == 'lost':
        assert result['stop'] == 'step_timeout' and result['steps'] == 5
        assert one('receipt_withheld')['step'] == one('receipt_unknown')['step'] == one('reconcile')['step'] == 4
        assert one('reconcile')['status'] == 'completed'
    elif case == 'pair-off':
        assert result['stop'] == 'call_budget' and result['interrupted']
    if case.startswith('pair'):
        assert calls[0]['target_success'] and calls[0]['target'] != calls[1]['target']
        if case in ('pair-on', 'pair-off', 'pair-cancel'):
            assert calls[1]['steps'] == 5 and calls[1]['gripper_empty']
        if case == 'pair-on':
            assert calls[1]['interrupted'] and calls[1]['target'] == calls[2]['target']
            assert [r['recovery_left'] for r in calls] == [1, 1, 0]
    if case in ('normal', 'sync', 'pair', 'pair-on'):
        assert result['native_success'], 'execution evidence retained, native goal not reached'
    return rows


if __name__ == '__main__':
    print(json.dumps(audit(argv[1], Path(argv[2])), indent=2))

"""One-variable counterfactual on actual command timestamps. No robot or model."""
from argparse import ArgumentParser
from pathlib import Path
import json

from robot_policy_demo.trajectory_scheduler import TrajectoryScheduler
from robot_policy_demo.libero_runtime import Progress


def compare(report):
    t = report['block_trace']
    commands = t['commands']
    rows = []
    previous = None
    for q in t['requests']:
        s, remaining = q['observation_step'], q['queue']
        if 'activation_step' in q:
            c = q['activation_step']
            checker = TrajectoryScheduler(report['horizon'], report['frequency'], relative_osc=True)
            checker.observe(Progress(s + 1, s, -1, remaining / report['frequency']))
            checker.submit(s + 1, list(range(report['chunk_size'])), q['delivered_s'] - q['submitted_s'])
            _, indices, offset = checker.next_window(cursor=c)
            assert indices == list(range(q['skipped'], q['skipped']+q['retained'])) and offset == c-s
        # Test starting this particular request one slot earlier, on the same
        # recorded trajectory. Preserve the one-in-flight scheduling constraint.
        if previous and remaining and 'skipped' in q and s+remaining <= len(commands):
            expiry = commands[s+remaining-1]['submitted_s'] + 1/report['frequency']
            latency = q['delivered_s'] - min(t['captures'][s].values())
            earlier = max(s-1, previous['activation_step']+1)
            forecast = min(t['captures'][earlier].values()) + latency
            rows.append(dict(seq=q['seq'], s=s, R=remaining, d=q['skipped'], old_slots_left=q['remaining'],
                        actual_late_ms=round(1000*max(0,q['delivered_s']-expiry),3),
                        earlier_s=earlier, possible_R=remaining+s-earlier,
                        estimated_late_ms=round(1000*max(0,forecast-expiry),3),
                        accepted=q['rejection'] is None))
        if 'activation_step' in q:
            previous=q
    return rows


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('report',type=Path)
    path=parser.parse_args().report
    results=compare(json.loads(path.read_text()))
    path.with_name('watermark.json').write_text(json.dumps(results,indent=2)+'\n')
    for row in results:
        print(row)

"""Run model fixtures through RPent and check the actual System 2 arrival records."""

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

from robot_policy_demo.goal_monitor import GoalMonitor


OUT = Path('artifacts/rpent')
STANDARD = '先去 3 米，再回到 1 米，最后走到 10 米'
ALTERNATE = '先到 2 米，再退回 0 米'


def check_route(report, expected):
    """Only the test knows the complete route. Never infer success from finish alone."""
    moves = report['moves']
    assert [m['target_m'] for m in moves] == expected, 'missing, duplicate or reordered goal'
    ids = [m['goal_id'] for m in moves]
    assert all(ids) and len(ids) == len(set(ids))
    for move in moves:
        assert move['status'] == 'succeeded' and move['stop_confirmed'] is True
        assert abs(move['actual_m'] - move['target_m']) <= GoalMonitor.POSITION_TOLERANCE
    assert report['model_finish']['status'] == 'success'
    assert report['holding'] and not report['reason']


def read_report(log):
    lines = log.read_text().splitlines()
    reports = [json.loads(line.removeprefix('RPENT_REPORT ')) for line in lines
               if line.startswith('RPENT_REPORT ')]
    assert len(reports) == 1, f'no unique report, inspect {log}'
    report = reports[0]
    # Include the accepted ROS goals in the check, even if a tool never returned.
    accepted = [(match[1], float(match[2])) for line in lines
                if (match := re.search(r'MoveTo accepted goal_id=([0-9a-f]{32}) target_m=(\S+)', line))]
    assert accepted == [(m['goal_id'], m['target_m']) for m in report['moves']
                        if m['goal_id'] is not None], f'Action UUID or target mismatch in {log}'
    return report


def run(name, instruction, replies, timeout=240):
    command = [sys.executable, '-u', 'scripts/run_demo.py', '--system0', 'ros2_control',
               '--controller', 'jtc_effort', '--instruction', instruction,
               '--task-timeout', str(timeout)]
    if replies is not None:
        fixture = OUT / f'{name}.json'
        calls = [dict(name='move_to', args=dict(position_m=x)) for x in replies]
        calls.append(dict(name='finish', args=dict(status='success', summary='offline')))
        fixture.write_text(json.dumps(calls))
        command.extend(['--rpent-fixture', str(fixture)])
    log = OUT / f'{name}.log'
    with log.open('w') as output:
        proc = subprocess.run(command, stdout=output, stderr=subprocess.STDOUT,
                              timeout=timeout + 120)
    report = read_report(log)
    assert proc.returncode == (1 if report['reason'] else 0), log
    print(name, [(m['target_m'], m['status']) for m in report['moves']], flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--online', action='store_true', help='Use the configured model')
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    prefix = 'real' if args.online else 'offline'
    reports = {}
    if not args.online:
        # This test only exercises strict tool validation, without starting ROS.
        subprocess.run(['.rpent-venv/bin/python', '-E', 'scripts/check_rpent_tool.py'], check=True)
    for name, instruction, expected in [('standard', STANDARD, [3, 1, 10]),
                                        ('alternate', ALTERNATE, [2, 0])]:
        report = run(f'{prefix}-{name}', instruction, None if args.online else expected)
        check_route(report, expected)
        reports[name] = report
    if not args.online:
        failed = run('second-timeout', STANDARD, [3, 1, 10], timeout=26)
        assert [(m['target_m'], m['status']) for m in failed['moves']] == [
            (3, 'succeeded'), (1, 'timeout')]
        assert failed['holding'] and failed['reason'] and not failed['model_finish']
        reports['second-timeout'] = failed
        early = run('early-finish', STANDARD, [3, 10])
        check_route(early, [3, 10])
        try:
            check_route(early, [3, 1, 10])
        except AssertionError:
            print('PASS omitted middle stop detected')
        else:
            raise AssertionError('incomplete route passed')
        reports['early-finish'] = early
        invalid = run('out-of-range', '到 11 米', [11])
        assert invalid['moves'][0]['status'] == 'rejected'
        assert invalid['holding'] and all(m['goal_id'] is None for m in invalid['moves'])
        reports['out-of-range'] = invalid
    path = OUT / f'{prefix}-acceptance.json'
    path.write_text(json.dumps(reports, ensure_ascii=False, indent=2) + '\n')
    print('PASS', path)


if __name__ == '__main__':
    main()

"""Launch the Python policy, Guard and LIBERO episode in a local ROS domain."""
import argparse
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
REVISION = '1611e7bf8e0769ca05e39c7604fdee32a96dd82d'
ROOT = HERE.parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--test-timeout', action='store_true')
    modes.add_argument('--mid-chunk-loss', choices=('policy', 'guard'))
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    device = os.environ.get('VLA_DEVICE', 'mps').lower()
    if device not in ('cpu', 'mps'):
        parser.error('VLA_DEVICE must be cpu or mps')
    scenario = 'episode'
    test_args = []
    if args.test_timeout:
        scenario, test_args = 'timeout', ['--test-timeout']
    elif args.mid_chunk_loss:
        scenario, test_args = f'{args.mid_chunk_loss}-loss', ['--mid-chunk-loss', args.mid_chunk_loss]
    report = (args.report or ROOT / 'artifacts/python-run' / f'{device}-{scenario}.json').resolve()
    report.parent.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env['VLA_DEVICE'] = device
    env['ROS_DOMAIN_ID'] = env.get('VLA_ROS_DOMAIN_ID', str(20 + secrets.randbelow(70)))
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env.pop('ROS_STATIC_PEERS', None)
    interpreter = [sys.executable, '-u']
    delay = ['--delay-first', '3.0'] if args.test_timeout else []
    commands = {'guard': [*interpreter, 'guard_node.py'],
                'policy': [*interpreter, 'policy_node.py', *delay],
                'episode': [*interpreter, 'episode.py', '--report', str(report), *test_args]}
    driver = 'episode'

    children, logs = {}, {}
    restarts = []

    def start(role, mode):
        log = report.with_suffix('.' + role + '.log')
        logs[role] = log
        with log.open(mode) as handle:
            return subprocess.Popen(
                commands[role], cwd=HERE, env=env, stdout=handle,
                stderr=subprocess.STDOUT, start_new_session=True,
            )

    try:
        for role in commands:
            if role == 'episode' and args.mid_chunk_loss:
                for target in ('policy', 'guard'):
                    env['VLA_TEST_' + target.upper() + '_PID'] = str(children[target].pid)
            children[role] = start(role, 'w')

        deadline = time.monotonic() + 180
        restart_at = None
        while children[driver].poll() is None:
            for role in commands:
                if role == driver:
                    continue
                child = children[role]
                code = child.poll()
                if code is None:
                    continue
                if role != args.mid_chunk_loss or code != -signal.SIGKILL or restarts:
                    raise RuntimeError(f'{role} exited before {driver} finished (status {code})')
                # This test deliberately keeps the peer absent past the 0.8 s lease.
                # The replacement still needs a fresh heartbeat and an explicit reset.
                if restart_at is None:
                    restart_at = time.monotonic() + 2.0
                if time.monotonic() >= restart_at:
                    children[role] = start(role, 'a')
                    restarts.append({'role': role, 'exit_code': code, 'old_pid': child.pid,
                                     'new_pid': children[role].pid})
            if time.monotonic() >= deadline:
                raise RuntimeError(f'{scenario} exceeded 180 seconds')
            time.sleep(0.1)
        if children[driver].returncode:
            raise RuntimeError(f'{driver} failed')
        result = json.loads(report.read_text())
        if not result.get('success'):
            raise RuntimeError(f'{scenario} did not pass')
        result.update(guard='python', scenario=scenario)
        if args.mid_chunk_loss:
            if len(restarts) != 1:
                raise RuntimeError('fault episode did not replace the killed process')
            result['restarts'] = restarts
        default_model = Path.home() / '.cache/robot-vla-m1' / f'smolvla-libero-{REVISION}'
        result.update(device=device, model_directory=str(Path(env.get('VLA_MODEL_DIR', default_model)).resolve()))
        report.write_text(json.dumps(result, indent=2) + '\n')
        print(f'Passed python {scenario}. Report {report}')
    except (OSError, RuntimeError, ValueError) as exc:
        for role, log in logs.items():
            if log.exists():
                print(f'[{role}] {log}', file=sys.stderr)
                print('\n'.join(log.read_text().splitlines()[-8:]), file=sys.stderr)
        raise SystemExit(str(exc)) from exc
    finally:
        for child in children.values():
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
        for child in children.values():
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                child.wait()


if __name__ == '__main__':
    main()

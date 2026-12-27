"""Run the same ROS contract probe against either standalone Guard."""
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent.parent


def run_contract(kind, report, environment):
    env = environment.copy()
    env['ROS_DOMAIN_ID'] = env.get('VLA_ROS_DOMAIN_ID', str(20 + secrets.randbelow(70)))
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env.pop('ROS_STATIC_PEERS', None)
    guard = {
        'python': [sys.executable, '-u', str(ROOT / 'python/guard_node.py')],
        'cpp': [str(ROOT / 'install/robot_vla_guard/lib/robot_vla_guard/execution_guard')],
    }[kind]
    log = report.with_suffix('.guard.log')
    with log.open('w') as handle, report.with_suffix('.contract.log').open('w') as probe_log:
        child = subprocess.Popen(guard, cwd=ROOT, env=env, stdout=handle, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        try:
            probe = subprocess.Popen([sys.executable, '-u', str(ROOT / 'tests/guard_contract.py'),
                                      '--report', str(report)], cwd=ROOT, env=env,
                                     stdout=probe_log, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 180
                while probe.poll() is None:
                    if child.poll() is not None:
                        raise RuntimeError(f'Guard exited with status {child.returncode}; log: {log}')
                    if time.monotonic() >= deadline:
                        raise RuntimeError('Guard contract timed out')
                    time.sleep(0.1)
                if probe.returncode:
                    raise RuntimeError(f'Guard contract probe exited with status {probe.returncode}; log: {probe_log.name}')
            finally:
                if probe.poll() is None:
                    probe.kill()
                    probe.wait()
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
    data = json.loads(report.read_text())
    data.update(guard=kind, scenario='contract')
    report.write_text(json.dumps(data, indent=2) + '\n')

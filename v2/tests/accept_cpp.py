"""Offline test driver. All three application roles execute as native binaries."""
import csv
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys

from contract_launcher import run_contract
from rollout_checks import summarize

ROOT = Path(__file__).resolve().parent.parent


def check_processes(report, scenario):
    with report.with_suffix('.processes.tsv').open() as handle:
        records = {row['role']: row for row in csv.DictReader(handle, delimiter='\t')}
    expected = {'guard': 'execution_guard', 'policy': 'vla_native_policy', 'episode': 'vla_native_episode'}
    restarts = []
    if scenario in ('policy-loss', 'guard-loss'):
        role = scenario.split('-')[0]
        expected[role + '-restart'] = expected[role]
        restarts.append({'role': role, 'exit_code': -9, 'old_pid': int(records[role]['pid']),
                         'new_pid': int(records[role + '-restart']['pid'])})
    if records.keys() != expected.keys():
        raise ValueError('unexpected native processes')
    for role, binary in expected.items():
        if Path(records[role]['executable']).name != binary:
            raise ValueError(f'{role} did not run {binary}')
    return restarts


def inspect_loaded_libraries(report):
    evidence = {}
    for role in ('guard', 'policy', 'episode'):
        lines = report.with_suffix('.' + role + '.log').read_text().splitlines()
        loaded = [line.split('> ', 1)[1] for line in lines if line.startswith('dyld[') and '> ' in line]
        if not loaded or not any('/librclcpp.' in path for path in loaded):
            raise ValueError(f'{role} missing dynamic loader evidence for rclcpp')
        if any(re.search(r'/(?:libpython[^/]*|Python|libtorch_python[^/]*)$', path) for path in loaded):
            raise ValueError(f'{role} loaded a Python runtime')
        names = [Path(path).name for path in loaded]
        if role == 'policy' and 'libtorch_cpu.dylib' not in names:
            raise ValueError('policy missing LibTorch')
        if role == 'episode' and not any(name.startswith('libmujoco.') for name in names):
            raise ValueError('episode missing MuJoCo')
        evidence[role] = sorted(name for name in names if name.startswith(('libtorch', 'libmujoco.', 'librclcpp.')))
    return evidence


def main():
    target = ROOT / 'artifacts/cpp-acceptance'
    target.mkdir(parents=True, exist_ok=True)
    summary_path = target / 'summary.json'
    revision = '1611e7bf8e0769ca05e39c7604fdee32a96dd82d'
    summary = {'model': 'lerobot/smolvla_libero', 'revision': revision, 'device': 'cpu', 'seed': 42,
               'task': 'libero_spatial: black bowl on wooden cabinet to plate', 'initial_state_index': 0,
               'passed': False, 'checks': []}
    assets = Path(os.environ.get('VLA_NATIVE_ASSETS', ROOT / 'artifacts/native-assets')).resolve()
    env = {**os.environ, 'VLA_NATIVE_ASSETS': str(assets)}
    for scenario in ('policy-parity', 'sim-parity', 'episode', 'timeout', 'policy-loss', 'guard-loss', 'contract'):
        report = target / f'{scenario}.json'
        check = {'scenario': scenario, 'file': report.name, 'passed': False}
        summary['checks'].append(check)
        print(f'Checking {scenario}', flush=True)
        try:
            if scenario == 'policy-parity':
                manifest = json.loads((assets / 'manifest.json').read_text())
                with (assets / 'policy.pt').open('rb') as graph:
                    digest = hashlib.file_digest(graph, 'sha256').hexdigest()
                if manifest['model_revision'] != revision or digest != manifest['graph_sha256']:
                    raise ValueError('exported graph does not match checkpoint manifest')
                proc = subprocess.run([ROOT / 'build/cpp/bin/vla_policy_verify'], env=env,
                                      cwd=ROOT, capture_output=True, text=True, check=True)
                data = json.loads(proc.stdout)
                report.write_text(json.dumps(data, indent=2) + '\n')
                if not data['passed'] or sum(row['values_compared'] for row in data['cases']) != 140:
                    raise ValueError('native model differs from Python reference')
                check.update(passed=True, max_abs_error=data['max_abs_error'], graph_sha256=digest)
                continue
            if scenario == 'sim-parity':
                reference = ROOT / 'artifacts/native-parity'
                subprocess.run([ROOT / 'build/cpp/bin/vla_native_replay', reference], env=env,
                               cwd=ROOT, check=True)
                data = json.loads((reference / 'replay-report.json').read_text())
                baseline = json.loads((reference / 'summary.json').read_text())
                report.write_text(json.dumps(data, indent=2) + '\n')
                if not data['pass'] or not baseline['success'] or baseline['steps'] != data['native_first_success']:
                    raise ValueError('native simulator does not reproduce the Python trajectory')
                check.update(passed=True, **data)
                continue
            if scenario == 'contract':
                run_contract('cpp', report, env)
            else:
                run_env = {**env, 'VLA_NATIVE_AUDIT': '1' if scenario == 'episode' else '0'}
                subprocess.run(['bash', str(ROOT / 'cpp/run.sh'), scenario, str(report)], env=run_env, check=True)
            data = json.loads(report.read_text())
            data['scenario'] = scenario
            if scenario != 'contract':
                data['restarts'] = check_processes(report, scenario)
            if scenario == 'episode':
                check['runtime_libraries'] = inspect_loaded_libraries(report)
            check.update(summarize(data, report), passed=True)
        except (OSError, ValueError, KeyError, RuntimeError, StopIteration, subprocess.CalledProcessError) as error:
            check['error'] = str(error)
            print(f'{scenario}: {error}', file=sys.stderr)
        finally:
            summary_path.write_text(json.dumps(summary, indent=2) + '\n')
    summary['passed'] = all(check['passed'] for check in summary['checks'])
    summary['finished'] = datetime.datetime.now().astimezone().isoformat()
    summary_path.write_text(json.dumps(summary, indent=2) + '\n')
    print(summary_path, flush=True)
    return 0 if summary['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())

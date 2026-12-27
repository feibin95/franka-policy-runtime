"""Run the end-to-end Python and standalone Guard acceptance checks."""
import argparse
import datetime
import json
import os
from pathlib import Path
import subprocess
import sys

from contract_launcher import run_contract
from rollout_checks import summarize

ROOT = Path(__file__).resolve().parent.parent
SCENARIOS = {
    'episode': [],
    'timeout': ['--test-timeout'],
    'policy-loss': ['--mid-chunk-loss', 'policy'],
    'guard-loss': ['--mid-chunk-loss', 'guard'],
    'contract': [],
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path)
    args = parser.parse_args()
    default_target = ROOT / 'artifacts/python-acceptance'
    target = (args.output_dir or default_target).resolve()
    target.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env.setdefault('VLA_DEVICE', 'mps')
    env.setdefault('PYTORCH_ENABLE_MPS_FALLBACK', '0')
    summary = {'device': env['VLA_DEVICE'], 'started': datetime.datetime.now().astimezone().isoformat(),
               'task': 'libero_spatial: black bowl on wooden cabinet to plate',
               'seed': 42, 'initial_state_index': 0, 'passed': False, 'checks': []}
    summary_path = target / 'summary.json'

    def save():
        summary_path.write_text(json.dumps(summary, indent=2) + '\n')

    save()
    for scenario, flags in SCENARIOS.items():
        path = target / f'python-{scenario}.json'
        check = {'guard': 'python', 'scenario': scenario, 'file': path.name, 'passed': False}
        summary['checks'].append(check)
        print(f'Running Python {scenario}', flush=True)
        try:
            if scenario == 'contract':
                run_contract('python', path, env)
            else:
                subprocess.run([sys.executable, str(ROOT / 'python/run.py'),
                                '--report', str(path), *flags], env=env, check=True)
            data = json.loads(path.read_text())
            data['scenario'] = scenario
            check.update(summarize(data, path), passed=True)
        except (subprocess.CalledProcessError, OSError, ValueError, KeyError, StopIteration, RuntimeError) as exc:
            check['error'] = str(exc)
        save()
    summary['passed'] = all(c['passed'] for c in summary['checks'])
    summary['finished'] = datetime.datetime.now().astimezone().isoformat()
    save()
    print(f"Python acceptance {'passed' if summary['passed'] else 'failed'}. Report {summary_path}")
    return 0 if summary['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())

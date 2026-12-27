"""Drive the actual 09E stdin, using a new scene for each case. No policy mocks."""
from argparse import ArgumentParser
from pathlib import Path
from tempfile import mkdtemp
import json
import subprocess
import sys
import time

from scripts.phase11.regression import REQUEST
from scripts.phase12.audit import audit

SINGLE = '把盘子和小烤盅之间的黑碗放到盘子上。'


def run(case, out):
    pair = case.startswith('pair')
    args = [sys.executable, '-B', '-u', '-m', 'scripts.phase09e.run', '--output', str(out),
            '--request', REQUEST if pair else SINGLE]
    if pair:
        args += ['--pair']
        if case != 'pair-off':
            args += ['--recover-once']
        if case in ('pair-off', 'pair-on'):
            args += ['--interrupt-second']
    elif case != 'sync':
        args.append('--prefetch')
    fault = {'cancel': 'hold_prediction', 'cancel-running': 'during_prediction',
             'lost': 'drop_ack', 'pair-cancel': 'hold_second'}.get(case)
    if fault:
        args += ['--test-fault', fault]
    print('RUN', case, out, flush=True)
    with subprocess.Popen(args, stdin=subprocess.PIPE, text=True) as proc:
        try:
            end = time.monotonic() + 390
            if case in ('cancel', 'cancel-running', 'pair-cancel'):
                while not (out/'injection.json').exists() and proc.poll() is None:
                    if time.monotonic() >= end:
                        raise TimeoutError('Test did not reach the injection barrier')
                    time.sleep(.01)
                if proc.poll() is None:
                    print('STDIN 停', flush=True)
                    proc.stdin.write('停\n')
                    proc.stdin.flush()
            if proc.wait(timeout=max(1, end-time.monotonic())):
                raise RuntimeError(f'Check {out}/dialog.json and run.log')
        except BaseException:
            if proc.poll() is None:
                proc.terminate()
            raise
    dialog = json.loads((out/'dialog.json').read_text())
    rows = dialog['executions']
    if not rows or (fault and not rows[-1].get('stop_evidence', {}).get('fired')):
        raise RuntimeError('Requested simulation or fault not reached')
    print('RESULT', case, [(r['stop'], r['steps'], r.get('native_success')) for r in rows], flush=True)
    evidence = audit(case, out)
    (out/'audit.json').write_text(json.dumps(evidence, indent=2))
    return rows


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('case', choices=['normal', 'sync', 'cancel', 'cancel-running', 'lost', 'pair', 'pair-on', 'pair-off',
                                         'pair-cancel'])
    parser.add_argument('--output', type=Path)
    opts = parser.parse_args()
    base = Path('artifacts/phase12')
    base.mkdir(exist_ok=True, parents=True)
    run(opts.case, opts.output or Path(mkdtemp(dir=base))/opts.case)

"""Inspect a live, paused scene with RPent before granting the Phase 07 tool one use."""

import argparse
from contextlib import closing
import json
from pathlib import Path
import subprocess
from tempfile import mkdtemp
from time import monotonic, sleep

from scripts.phase07.execute_vla import ROOT
from scripts.phase07.plan_vla import plan, save_vision
from scripts.phase09a.decide import OUTPUT, PROMPT, decide


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')


class LiveScene:
    """Start CGL on demand in its own Python environment. EOF releases an unused scene."""

    def __init__(self, out, args):
        self.out, self.args = out, args
        self.proc = None
        self.checked = False
        self.sent = False
        self.instruction = None

    def wait_record(self, name, timeout=60):
        path = self.out / name
        deadline = monotonic() + timeout
        while not path.exists():
            if self.proc.poll() is not None or monotonic() >= deadline:
                raise RuntimeError(f'No {name} from LIBERO, see run.log')
            sleep(0.05)
        return json.loads(path.read_text())

    def read_frame(self):
        if self.proc is None:
            cmd = [str(ROOT / 'scripts/phase06/mac.sh'), '--prepare-scene', '--group', 'B',
                   '--ids', str(self.args.initial_state), '--steps', str(self.args.steps),
                   '--episode-id', self.out.name, '--output', str(self.out)]
            cmd.extend(['--suite', self.args.suite, '--inspection-size', str(self.args.inspection_size)])
            if self.args.task_name:
                cmd.extend(['--task-name', self.args.task_name])
            if self.args.score_target:
                cmd.extend(['--score-target', self.args.score_target])
            with (self.out / 'run.log').open('a') as log:
                self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, text=True,
                                             stdout=log, stderr=subprocess.STDOUT)
            self.wait_record('scene.json')
        return (self.out / 'initial.png').read_bytes()

    def check(self, image_hash):
        self.proc.stdin.write(image_hash + '\n')
        self.proc.stdin.flush()
        self.checked = self.wait_record('checked.json')['unchanged']
        return self.checked

    def execute(self, instruction):
        if not self.checked or self.sent or not (instruction or '').strip():
            raise ValueError('No matching unused scene')
        self.sent = True
        self.instruction = instruction
        self.proc.stdin.write(json.dumps(dict(episode_id=self.out.name, instruction=instruction)) + '\n')
        self.proc.stdin.close()
        try:
            if self.proc.wait(timeout=180):
                raise subprocess.CalledProcessError(self.proc.returncode, self.proc.args)
        except (subprocess.TimeoutExpired, KeyboardInterrupt):
            self.proc.kill()
            self.proc.wait()
            raise

    def close(self):
        if self.proc is None:
            return
        try:
            self.proc.stdin.close()
            self.proc.wait(timeout=10)
        except (BrokenPipeError, subprocess.TimeoutExpired):
            self.proc.kill()
            self.proc.wait()


def run(args, out, scene):
    (out / 'prompt.txt').write_text(PROMPT + '\n')
    record = decide(args.instruction, scene.read_frame)
    save(out / 'decision.json', record)
    choice = record['decision']
    print('INSPECTION', choice, record['model_decision'], flush=True)
    if choice != 'execute':
        reply = '未能确认现场，已暂停。' if record['error'] else record['model_decision']['evidence']
        return choice, reply
    if not scene.check(record['image_sha256']):
        return 'unknown', '现场或图片已变化，已暂停。'
    ok, reply, report = plan(args, out, prepared=scene)
    if not scene.sent:
        return 'unknown', '执行入口未确认本次调用，已暂停。'
    if report['execution'].get('status') == 'unknown':
        return 'unknown', reply
    return 'success' if ok else 'failed', reply


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    select = parser.add_mutually_exclusive_group(required=True)
    select.add_argument('--instruction')
    select.add_argument('--preview', action='store_true', help='Capture initial pixels only')
    parser.add_argument('--inspection-size', type=int, choices=(360, 900), default=360)
    parser.add_argument('--suite', default='libero_spatial')
    parser.add_argument('--task-name')
    parser.add_argument('--score-target', help='Evaluation only, never sent to the planner or policy')
    parser.add_argument('--initial-state', type=int, default=0)
    parser.add_argument('--steps', type=int, default=280)
    parser.add_argument('--vision-check', action='store_true')
    args = parser.parse_args()
    output = OUTPUT.with_name('phase09b')
    output.mkdir(exist_ok=True, parents=True)
    out = Path(mkdtemp(prefix='preview-' if args.preview else 'live-', dir=output))
    print('OUTPUT', out, flush=True)
    with closing(LiveScene(out, args)) as scene:
        if args.preview:
            scene.read_frame()
            print('PREVIEW', out / 'initial.png')
            return 0
        status, reply = run(args, out, scene)
    save(out / 'live.json', dict(episode_id=out.name, request=args.instruction, status=status,
                                vla_calls=int(scene.sent), reply=reply))
    print('REPLY', reply, flush=True)
    if args.vision_check and (out / 'result.json').exists():
        if args.suite == 'libero_spatial' and not args.task_name:
            save_vision(out, args.instruction, json.loads((out / 'result.json').read_text()))
        else:
            save(out / 'vision.json', dict(episode_id=out.name, status='not_adapted',
                                           reason='第八阶段视觉检查仅适配原始黑碗场景'))
    return int(status in ('unknown', 'failed'))


if __name__ == '__main__':
    raise SystemExit(main())

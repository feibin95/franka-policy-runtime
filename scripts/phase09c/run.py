"""Run a paired LIBERO episode. Only --fixed supplies a scripted order."""

import argparse
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import re
import subprocess
from threading import RLock
from tempfile import mkdtemp

from scripts.phase07.execute_vla import ROOT
from scripts.phase09a.live import LiveScene, save
from scripts.phase09b.metrics import OBJECTS, TASK
from scripts.phase09d.recovery import INTERRUPT_STEPS, authorize, requested_goals


def scoring_key(instruction):
    """Bind one unmodified tool argument to a measurable object, never select the order."""
    match = re.fullmatch(r'pick up the ([a-z -]+?) and (?:place|put) it (?:in|into) the basket[.]?',
                         instruction.strip().lower())
    if match:
        key = match[1].removesuffix(' box').replace('-', ' ').replace(' ', '_')
        if key in OBJECTS:
            return key
    raise ValueError('无法将指令对应到一个可核实的单物体入篮目标，已停止。')


class ContinuousScene(LiveScene):
    scoring_key = staticmethod(scoring_key)

    def __init__(self, out, args):
        super().__init__(out, args)
        self.results = []
        self.gate = RLock()
        self.stopped = False
        self.interrupt = getattr(args, 'interrupt_second', False)
        self.recovery = getattr(args, 'recover_once', False)
        self.credit = int(self.recovery)
        self.goals = requested_goals(args.instruction) if self.recovery else set()
        self.decisions = []

    def read_frame(self):
        if self.proc is None:
            with (self.out / 'run.log').open('a') as log:
                self.proc = subprocess.Popen([
                    str(ROOT / 'scripts/phase06/mac.sh'), '--continuous', '--group', 'B',
                    '--suite', 'libero_10', '--task-name', TASK, '--ids', '0', '--steps', '280',
                    '--episode-id', self.out.name, '--output', str(self.out),
                    '--backend', self.args.backend],
                    stdin=subprocess.PIPE, text=True, stdout=log, stderr=subprocess.STDOUT)
            self.wait_record('scene.json')
        name = f'after-{len(self.results)}.png' if self.results else 'initial.png'
        return (self.out / name).read_bytes()

    def execute(self, instruction, *, visible=False):
        with self.gate:
            cmd = self._admit(instruction, visible)
        result = self.exchange(cmd)
        with self.gate:
            self.results.append(result)
            self.stopped = not result['can_continue'] or bool(getattr(self, 'cancel_reason', None))
        print('STEP', cmd['call'], instruction, result['stop'], result['global_step'], flush=True)
        return result

    def _admit(self, instruction, visible):
        if (not self.proc or self.stopped or self.proc.poll() is not None
                or len(self.results) >= 2 + int(self.recovery)):
            raise ValueError('无可继续的现场，不能执行或重试。')
        self.stopped = True
        key = self.scoring_key(instruction)
        number = len(self.results) + 1
        if number == 2 and key == self.results[0]['target']:
            raise ValueError('该物品已经处理，禁止重复执行。')
        cmd = dict(episode_id=self.out.name, call=number, instruction=instruction, target=key,
                   budget=self.args.first_steps if number == 1 else 280,
                   image_sha256=sha256(self.read_frame()).hexdigest())
        if self.interrupt or self.recovery:
            cmd.update(interrupt_second=self.interrupt, recovery_enabled=self.recovery)
            if self.interrupt and number == 2:
                cmd['budget'] = INTERRUPT_STEPS
        if number == 3:
            # The extra attempt must belong to the original request and an admitted goal.
            admitted = {r['target'] for r in self.results}
            self.credit = authorize(self.results[-1], key, inject=self.interrupt,
                                    visible=visible, goals=admitted & self.goals,
                                    credit=self.credit)
            cmd.update(visibility_confirmed=True, recovery_left=self.credit)
        return cmd

    def send(self, cmd):
        save(self.out / f"command-{cmd['call']}.json", cmd)
        self.proc.stdin.write(json.dumps(cmd) + '\n')
        self.proc.stdin.flush()

    def exchange(self, cmd):
        self.send(cmd)
        return self.wait_record(f"result-{cmd['call']}.json", timeout=180)


def fixed(scene):
    scene.read_frame()
    for text in ('pick up the cream cheese box and place it in the basket',
                 'pick up the butter and place it in the basket'):
        result = scene.execute(text)
        if not result['can_continue']:
            break
    return dict(mode='fixed_script', request=None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--fixed', action='store_true')
    group.add_argument('--instruction')
    parser.add_argument('--backend', choices=['smolwam', 'smolvla'], default='smolwam',
                        help='Policy backend (default: smolwam).')
    parser.add_argument('--first-steps', type=int, default=280)
    parser.add_argument('--interrupt-second', action='store_true',
                        help='Simulation test only: limit the second call to five actions once.')
    parser.add_argument('--recover-once', action='store_true',
                        help='Allow RPent one gated recovery attempt after the second call.')
    args = parser.parse_args()
    if not 1 <= args.first_steps <= 280:
        parser.error('first-steps must be within 1..280')
    root = ROOT / 'artifacts/phase09c'
    if args.backend == 'smolwam':
        root = ROOT / 'artifacts/wam'
    if args.interrupt_second or args.recover_once:
        if args.fixed and args.recover_once:
            parser.error('Recovery decisions require a planner request')
        root = ROOT / 'artifacts/phase09d'
    root.mkdir(exist_ok=True, parents=True)
    out = Path(mkdtemp(prefix='fixed-' if args.fixed else 'live-', dir=root))
    print('OUTPUT', out, flush=True)
    with closing(ContinuousScene(out, args)) as scene:
        if args.fixed:
            record = fixed(scene)
        else:
            from scripts.phase09c.planner import plan
            record = plan(scene, args.instruction)
    record.update(episode_id=out.name, backend=args.backend, calls=scene.results, vision='not_adapted')
    if args.interrupt_second or args.recover_once:
        record.update(interrupt_second=args.interrupt_second, recovery_enabled=args.recover_once,
                      recovery_left=scene.credit, decisions=scene.decisions,
                      requested_goals=sorted(scene.goals))
    save(out / 'episode.json', record)
    print('END', out.name, len(scene.results), record.get('reply', ''))


if __name__ == '__main__':
    main()

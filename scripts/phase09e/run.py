"""One paused scene shared by a sequence of user requests."""
import argparse
import asyncio
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import subprocess
from tempfile import mkdtemp
from time import monotonic, sleep
from uuid import uuid4

from scripts.phase07.execute_vla import ROOT
from scripts.phase09a.live import save
from scripts.phase09c.run import ContinuousScene
from scripts.phase09e.planner import plan
from scripts.phase12.control import CLEANUP, Progress, publish


class Scene(ContinuousScene):
    def __init__(self, out, args):
        super().__init__(out, args)
        self.read_id = 0
        self.active = self.cancel_reason = self.cancelled_at = None
        self.last_dispatch = None
        self.stop_evidence = {}
        self.begin_task(uuid4().hex, monotonic() + 300)
        self.pair = args.pair
        if not self.pair:
            self.scoring_key = lambda text: 'environment'

    def start(self):
        self.managed_calls = True
        command = [str(ROOT/'scripts/phase06/mac.sh'), '--phase09e', 'live', '--output', str(self.out)]
        command.extend(['--arm-backend', getattr(self.args, 'arm_backend', 'osc')])
        if self.pair:
            command.append('--pair')
        if getattr(self.args, 'prefetch', False):
            command.append('--prefetch')
        with (self.out / 'run.log').open('a') as log:
            self.proc = subprocess.Popen(command, stdin=subprocess.PIPE, text=True,
                                         stdout=log, stderr=subprocess.STDOUT)
        self.initial = self.wait_record('scene.json')

    def begin_task(self, task_id, deadline):
        with self.gate:
            if self.cancel_reason or self.active:
                raise RuntimeError('上一个任务已取消或尚未结清')
            self.task_id, self.deadline = task_id, deadline

    def cancel(self, reason, *, task_id):
        """A one-shot signal belongs to one execution, even after interpreter restart."""
        with self.gate:
            if task_id != self.task_id or self.cancel_reason:
                return False
            self.stopped = True
            self.cancel_reason, self.cancelled_at = reason, monotonic()
            if self.active:
                sig = dict(**self.active, monotonic_s=self.cancelled_at, reason=reason)
                publish(self.out / f"cancel-{sig['execution_id']}.json", sig)
            elif not self.stop_evidence:
                self.stop_evidence = self.last_dispatch or dict(
                    confirmed=True, last_step=None, pending=None, completed=0, reason=reason)
            return True

    def exchange(self, cmd):
        if not getattr(self, 'managed_calls', False):  # Historical 11E measurement worker.
            return super().exchange(cmd)
        with self.gate:
            if self.cancel_reason or monotonic() >= self.deadline:
                raise RuntimeError('当前任务已结束')
            ident = dict(task_id=self.task_id, episode_id=self.out.name, call=cmd['call'],
                         execution_id=uuid4().hex)
            self.active = ident
        fault = getattr(self.args, 'test_fault', None)
        tool_limit = monotonic() + 180
        command_timeout = 'task_timeout' if self.deadline <= tool_limit else 'tool_timeout'
        cmd.update(ident, deadline=min(self.deadline, tool_limit), deadline_reason=command_timeout,
                   fault=fault if cmd['call'] == (2 if fault == 'hold_second' else 1) else None)
        self.send(cmd)
        path = self.out / f"result-{cmd['call']}.json"
        pulse = self.out / f"pulse-{ident['execution_id']}.json"
        progress = Progress(ident['execution_id'], monotonic())
        last_arm = {}
        while not path.exists():
            now = monotonic()
            if pulse.exists():
                beat = json.loads(pulse.read_text())
                if progress.receive(beat, now):
                    last_arm = beat['arm']
                    if beat.get('reason'):
                        self.cancel(beat['reason'], task_id=ident['task_id'])
            if self.proc.poll() is not None:
                if path.exists():
                    break
                self.cancel('scene_lost', task_id=self.task_id)
                break
            if now >= cmd['deadline'] or progress.lost(now):
                self.cancel(command_timeout if now >= cmd['deadline'] else 'heartbeat_lost',
                            task_id=ident['task_id'])
            if self.cancelled_at and now >= self.cancelled_at + CLEANUP:
                break
            sleep(.01)
        with self.gate:
            if path.exists():
                result = json.loads(path.read_text())
                if any(result.get(k) != v for k, v in ident.items()):
                    raise RuntimeError('回执与当前执行不匹配')
                self.last_dispatch = result['dispatch_end']
                self.active = None
                if self.cancel_reason:
                    result.update(can_continue=False, stop=self.cancel_reason)
                    if not result.get('stop_evidence'):
                        result['stop_evidence'] = result['dispatch_end']
                self.stop_evidence = result.get('stop_evidence', {})
            else:
                self.stop_evidence = dict(confirmed=False, execution_uncertain=True,
                                          last_step=last_arm.get('last_step'), pending=last_arm.get('pending'),
                                          reason=self.cancel_reason, execution_id=ident['execution_id'])
                result = dict(**ident, execution_uncertain=True, stop_evidence=self.stop_evidence,
                              stop=self.cancel_reason, can_continue=False, steps=None,
                              global_step=None, after=None)
            if self.stop_evidence:
                publish(self.out / f"stop-{cmd['call']}.json",
                        dict(**ident, t4=monotonic(), evidence=self.stop_evidence,
                             reason=result['stop'], recovery_left=self.credit))
            return result

    def image_hash(self):
        return sha256(self.read_frame()).hexdigest()

    def read(self, op, instruction):
        self.read_id += 1
        cmd = dict(episode_id=self.out.name, read=op, id=self.read_id, instruction=instruction,
                   step=self.state()['step'], image_sha256=self.image_hash())
        self.proc.stdin.write(json.dumps(cmd) + '\n')
        self.proc.stdin.flush()
        record = self.wait_record(f'view-{self.read_id}.json', timeout=120)
        if record['episode_id'] != self.out.name or record['step'] != cmd['step']:
            raise RuntimeError('Wrong episode or observation')
        return record

    def state(self):
        last = self.results[-1] if self.results else None
        if last and last.get('after') is None:
            return dict(episode_id=self.out.name, step=None, time_s=None, physical=None,
                        queue=None, pending=None, executions=len(self.results), recovery_left=self.credit)
        snap = last['after'] if last else self.initial['initial']
        return dict(episode_id=self.out.name, step=snap['global_step'], time_s=snap['sim_time_s'],
                    physical=snap['state_sha256'], queue=last['queue_after'] if last else 0,
                    pending=last['pending'] if last else 0, executions=len(self.results),
                    recovery_left=self.credit)

    def save(self, record):
        record['executions'] = self.results
        save(self.out/'dialog.json', record)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--request', action='append', help='Repeat for another turn, omit for interactive mode')
    parser.add_argument('--output', type=Path, help='New directory for a single recorded simulation')
    parser.add_argument('--arm-backend', choices=['osc', 'kdl-jtc', 'crisp'], default='osc')
    parser.add_argument('--pair', action='store_true', help='Use the existing two-object fixture')
    parser.add_argument('--recover-once', action='store_true')
    parser.add_argument('--interrupt-second', action='store_true')
    parser.add_argument('--prefetch', action='store_true', help='Use the 11F asynchronous scheduler')
    parser.add_argument('--test-fault', choices=['during_prediction', 'hold_prediction', 'hold_second', 'drop_ack'],
                        help='One-shot LIBERO test only, disabled by default')
    args = parser.parse_args()
    if args.test_fault in ('hold_prediction', 'during_prediction') and not args.prefetch:
        parser.error('The prediction barrier requires --prefetch.')
    if args.test_fault == 'hold_second' and (not args.pair or args.interrupt_second):
        parser.error('Use --pair without --interrupt-second to test cancellation.')
    if (args.interrupt_second or args.recover_once) and not args.pair:
        parser.error('Interruption and recovery only apply to the paired experiment.')
    args.first_steps, args.instruction = 280, ''
    root = ROOT / 'artifacts/phase09e'
    root.mkdir(exist_ok=True, parents=True)
    if args.output:
        out = args.output.resolve()
        out.mkdir(parents=True, exist_ok=False)
    else:
        out = Path(mkdtemp(prefix='pair-' if args.pair else 'live-', dir=root))
    print('OUTPUT', out, flush=True)
    record = dict(episode_id=out.name, backend='smolwam', arm_backend=args.arm_backend, pair=args.pair, turns=[],
                  prefetch=args.prefetch, fault=args.test_fault,
                  interrupt_second=args.interrupt_second, recovery_enabled=args.recover_once)
    with closing(Scene(out, args)) as scene:
        try:
            scene.start()
            record['warmup'] = scene.initial['warmup']
            asyncio.run(plan(scene, args.request, record))
        except BaseException as exc:
            record['error'] = repr(exc)
            raise
        finally:
            scene.save(record)


if __name__ == '__main__':
    main()

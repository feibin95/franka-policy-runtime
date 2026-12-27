"""SmolWAM only. The simulator stays on the Mac CGL process's main thread."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import random
import sys
from tempfile import mkdtemp
from time import monotonic

import numpy as np
import torch

from scripts.phase06 import run
from scripts.phase09a.scene import publish, snapshot
from scripts.phase09b.metrics import TASK
from scripts.phase09c.scene import capture, current_observation, serve
from scripts.phase09e.preview import preview
from scripts.wam import driver


def offline(root):
    saved = driver.ROOT / 'whole-smolwam-602u8lg2/B/00'
    with np.load(saved / 'first.npz') as pack:
        inputs = {k: pack[k] for k in ('primary_image', 'wrist_image', 'proprio')}
        recorded = run.digest(pack['osc_chunk'][0])
    instruction = json.loads((saved / 'report.json').read_text())['task']
    model = driver.load_model('mps')
    metrics = preview(model, inputs, instruction, root / 'preview')
    metrics.update(source=str(saved), matches_recorded_block=recorded == metrics['action_sha256'],
                   policy_steps=0, model_calls=1)
    run.save_json(root / 'offline.json', metrics)
    print('OFFLINE', metrics)


def check_inputs(env, obs):
    from smolwam.envs.libero import policy_observation
    expected = policy_observation(env._env.env._get_observations())
    inputs, _ = driver.prepare(obs, '')
    for k, a in inputs.items():
        np.testing.assert_array_equal(a, expected[k])
        if k != 'proprio':
            assert a.shape == (256, 256, 3) and a.dtype == np.uint8
    assert inputs['proprio'].shape == (9,)
    return {k:run.digest(a) for k,a in inputs.items()}


def baseline(root):
    # The benchmark itself supplies the instruction only for this direct control run.
    with ExitStack() as stack:
        env, canonical = driver.environment(run.SUITE, None)
        stack.callback(env.close)
        obs, meta = run.prepare_scene(env, canonical, 0, 42)
        args = argparse.Namespace(group='B', device='mps', steps=int(env._max_episode_steps),
                  suite=run.SUITE, output=root, seed=42, no_video=False, reset_in_flight=False,
                  instruction=env.task_description, episode_id=root.name)
        runner, setup = driver.load_runner(args)
        stack.callback(runner.close)
        setup.update(author_inputs=check_inputs(env, obs), warmup=env.num_steps_wait)
        result = run.episode(args, runner, env, canonical, 0, setup, prepared=(obs, meta))
        print('BASELINE', result['task'], result['status'], result['success'], result['steps'])


class Inspector:
    """Serve read-only messages between motion commands on the existing CGL thread."""

    def __init__(self, root):
        self.root = root
        self.model = None

    def load_runner(self, args):
        # No worker exists until the first authorized motion.
        runner, setup = driver.load_runner(args, model=self.model)
        self.model = runner.model
        return runner, setup

    def before_motion(self, env, obs):
        check_inputs(env, obs)

    def wait(self, env, canonical, boundary, runner):
        for line in sys.stdin:
            cmd = json.loads(line)
            if cmd['episode_id'] != self.root.name:
                raise ValueError('Wrong episode')
            if 'read' not in cmd:
                return line
            op = cmd['read']
            step = boundary['global_step']
            name = f"view-{int(cmd['id'])}"
            obs = current_observation(env, canonical)
            before = snapshot(env, obs)
            if any(boundary[k] != v for k,v in before.items()):
                raise RuntimeError('Stale observation')
            details = dict(episode_id=self.root.name, step=step, operation=op, before=before,
                           queue_before=len(runner.runtime.actions) if runner else 0,
                           worker_created=runner is not None)
            if op == 'observe':
                image = self.root / (name + '.png')
                view = capture(env, obs, image, step)
                if view['image_sha256'] != boundary['image_sha256']:
                    raise RuntimeError('Planner view has changed')
                details.update(image=image.name, image_sha256=view['image_sha256'])
            elif op == 'preview':
                if cmd['image_sha256'] != boundary['image_sha256'] or cmd['step'] != step:
                    raise ValueError('Stale preview request')
                if self.model is None:
                    started = monotonic()
                    self.model = driver.load_model('mps')
                    details['load_s'] = monotonic() - started
                check_inputs(env, obs)
                inputs, text = driver.prepare(obs, cmd['instruction'])
                details['forecast'] = preview(self.model, inputs, text, self.root / name)
                details['folder'] = name
            else:
                raise ValueError('Unknown read request')
            details.update(after=snapshot(env, current_observation(env, canonical)),
                           queue_after=len(runner.runtime.actions) if runner else 0)
            if before != details['after'] or details['queue_before'] != details['queue_after']:
                raise RuntimeError('Read modified execution state')
            publish(self.root / (name + '.json'), details)
            print('READ', op, step, details['queue_after'])
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['offline', 'baseline', 'live'])
    parser.add_argument('--output', type=Path)
    parser.add_argument('--arm-backend', choices=['osc', 'kdl-jtc', 'crisp'], default='osc')
    parser.add_argument('--pair', action='store_true')
    parser.add_argument('--prefetch', action='store_true')
    args = parser.parse_args()
    if args.arm_backend != 'osc' and args.mode != 'live':
        parser.error('Controller selection requires the live scene.')
    base = run.ROOT / 'artifacts/phase09e'
    base.mkdir(parents=True, exist_ok=True)
    root = args.output if args.mode == 'live' else Path(mkdtemp(prefix=args.mode+'-', dir=base))
    print('OUTPUT', root)
    torch.set_num_threads(4)
    random.seed(42)
    np.random.seed(42)
    torch.manual_seed(42)
    if not torch.backends.mps.is_available():
        raise RuntimeError('SmolWAM 09E requires MPS')
    if args.mode == 'offline':
        offline(root)
    elif args.mode == 'baseline':
        baseline(root)
    else:
        args = argparse.Namespace(backend='smolwam', arm_backend=args.arm_backend, group='B', ids=[0], device='mps',
            steps=280, suite='libero_10' if args.pair else run.SUITE, output=root,
            task_name=TASK if args.pair else None, episode_id=root.name, seed=42,
            reset_in_flight=False, prefetch=args.prefetch, managed_calls=True)
        serve(args, Inspector(root))


if __name__ == '__main__':
    main()

"""Control experiment: one policy instruction on the fixed two-object scene, without RPent or subgoal boundaries."""
from contextlib import ExitStack
from pathlib import Path
import random
from tempfile import mkdtemp

import numpy as np
import torch
from PIL import Image

from scripts.phase06 import run
from scripts.phase09b.metrics import BasketMetrics, TASK, LIFT_M
from scripts.wam import driver


class TableMetrics(BasketMetrics):
    """Track every movable item for free-form simulation probes. No extra success predicate."""

    def __init__(self, env):
        super().__init__(env)
        self.items = {name: dict(start_m=self.position(name), first_contact=None, first_lift=None)
                      for name in self.domain.objects_dict}

    def position(self, name):
        return self.sim.data.body_xpos[self.domain.obj_body_id[name]].tolist()

    def update(self, step):
        reached = super().update(step)
        for name, item in self.items.items():
            obj = self.domain.objects_dict[name]
            if item['first_contact'] is None and self.domain.check_contact(self.gripper, obj):
                item['first_contact'] = step
            if (item['first_lift'] is None and self.position(name)[2] - item['start_m'][2] >= LIFT_M
                    and self.domain._check_grasp(self.gripper, obj)):
                item['first_lift'] = step
        return reached

    def report(self):
        return dict(super().report(), table={name: dict(item, end_m=self.position(name))
                                             for name, item in self.items.items()})


def main():
    args = run.parse_args(continuous=True)
    if args.group != 'B' or args.ids != [0]:
        raise ValueError('The control uses B/00.')
    custom = args.instruction is not None
    if custom and not args.instruction.strip():
        raise ValueError('An explicit policy instruction must not be empty.')
    args.suite, args.task_name = 'libero_10', TASK
    root = run.ROOT / 'artifacts/wam'
    root.mkdir(exist_ok=True, parents=True)
    mode = 'probe' if custom else 'whole'
    args.output = Path(mkdtemp(prefix=f'{mode}-{args.backend}-', dir=root))
    print('OUTPUT', args.output)
    backend = driver if args.backend == 'smolwam' else run
    with ExitStack() as stack:
        env, canonical = backend.environment(args.suite, TASK)
        stack.callback(env.close)
        random.seed(args.seed)
        np.random.seed(args.seed)
        torch.manual_seed(args.seed)
        prepared = run.prepare_scene(env, canonical, 0, args.seed)
        args.steps = min(args.steps, int(env._max_episode_steps))
        if not custom:
            args.instruction = env.task_description
        print('POLICY_TEXT', args.instruction)
        runner, setup = backend.load_runner(args)
        stack.callback(runner.close)
        if args.backend == 'smolwam':
            runner.capture_forecast = True
        result = run.episode(args, runner, env, canonical, 0, dict(setup, mode=mode,
                             success_scope='LIBERO original two-object goal only'),
                             prepared=prepared, evaluator=TableMetrics(env) if custom else BasketMetrics(env))
        if args.backend == 'smolwam' and 'next_primary' in runner.inputs:
            from smolwam.preprocessing import preprocess_env_frame
            future = runner.model.decode_future(torch.from_numpy(runner.inputs['future_latents']))
            for cam in ('primary', 'wrist'):
                images = {'now': preprocess_env_frame(runner.inputs[f'{cam}_image']),
                          'forecast': future[f'{cam}_image'],
                          'actual': preprocess_env_frame(runner.inputs[f'next_{cam}'])}
                for label, frame in images.items():
                    Image.fromarray(frame).save(args.output / f'{cam}-{label}.png')
        print('NATIVE', result['success'], result['steps'], result['object_metrics']['objects'])


if __name__ == '__main__':
    main()

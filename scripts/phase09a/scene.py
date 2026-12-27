"""Single-owner LIBERO process. It never advances simulation while waiting on stdin."""

from hashlib import sha256
import json
import os
import random
import sys

import numpy as np
from PIL import Image
import torch

from scripts.phase06 import run


def publish(path, record):
    tmp = path.with_suffix('.tmp')
    run.save_json(tmp, record)
    tmp.replace(path)


def snapshot(env, obs):
    sim = env._env.sim
    return dict(pid=os.getpid(), sim_time_s=float(sim.data.time),
                state_sha256=run.digest(sim.get_state().flatten()),
                rgb_sha256=run.digest(obs[run.MAIN]))


def main():
    args = run.parse_args()
    if args.group != 'B' or len(args.ids) != 1 or not args.episode_id:
        raise ValueError('A prepared scene belongs to one synchronous episode')
    out, index = args.output, args.ids[0]
    seed = args.seed + index
    env, canonical = run.environment(args.suite, args.task_name)
    try:
        random.seed(seed)
        np.random.seed(seed)
        torch.manual_seed(seed)
        obs, meta = run.prepare_scene(env, canonical, index, seed)
        captured = snapshot(env, obs)
        evaluator = None
        if args.score_target:
            from scripts.phase09b.metrics import BasketMetrics
            evaluator = BasketMetrics(env, args.score_target)
            if not evaluator.initial_valid:
                raise ValueError('Object scoring requires both objects outside and released at reset')
        path = out / 'initial.png'
        # Same camera and orientation, no physics step. Leave both policy inputs untouched.
        size = args.inspection_size
        rgb = obs[run.MAIN]
        if size != rgb.shape[0]:
            rgb = env._env.sim.render(width=size, height=size, camera_name='agentview')[::-1, ::-1]
            if snapshot(env, obs) != captured:
                raise ValueError('Rendering changed the scene')
        Image.fromarray(rgb).save(path)
        png_hash = sha256(path.read_bytes()).hexdigest()
        publish(out / 'scene.json', dict(episode_id=args.episode_id, suite=args.suite,
                task_id=env.task_id, task=env.task_description, initial_state_id=index,
                seed=seed, observations=meta['observations'], robot_state=obs[run.STATE].tolist(),
                initial_objects=evaluator.initial if evaluator else None,
                initial_sha256=meta['initial_sha256'], warmup_steps=env.num_steps_wait,
                camera=run.MAIN, inspection_size=size, image_sha256=png_hash, captured=captured))
        print('SCENE_READY', args.episode_id, captured)

        # EOF at either wait means the request ended without motion.
        line = sys.stdin.readline()
        if not line:
            return
        current = snapshot(env, obs)
        matches = current == captured and line.strip() == png_hash
        publish(out / 'checked.json', dict(unchanged=matches, after_decision=current))
        if not matches:
            return
        line = sys.stdin.readline()
        if not line:
            return
        command = json.loads(line)
        if (command['episode_id'] != args.episode_id or not (command.get('instruction') or '').strip()
                or snapshot(env, obs) != captured):
            raise ValueError('Scene or instruction changed before execution')
        args.instruction = command['instruction']
        runner, setup = run.load_runner(args)
        try:
            before = snapshot(env, obs)
            if before != captured:
                raise ValueError('Scene changed during model load')
            print('SCENE_VERIFIED', args.episode_id, before)
            setup['before_policy'] = before
            # Only the original single-goal benchmark scores by its native predicate.
            setup['score_source'] = ('object' if evaluator is not None else
                                     'environment' if args.suite == run.SUITE and not args.task_name
                                     else 'unscored')
            run.episode(args, runner, env, canonical, index, setup, prepared=(obs, meta), evaluator=evaluator)
        finally:
            runner.close()
    finally:
        env.close()
        print('SCENE_CLOSED', args.episode_id)


if __name__ == '__main__':
    main()

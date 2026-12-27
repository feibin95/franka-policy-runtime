"""One paused LIBERO environment and one video, with optional single recovery."""

from contextlib import ExitStack
from copy import copy
from hashlib import sha256
import json
import os
import random
import sys
from time import monotonic

import numpy as np
from PIL import Image
import torch

from scripts.phase06 import run
from scripts.phase09a.scene import publish, snapshot
from scripts.phase09b.metrics import BasketMetrics
from scripts.phase09d.recovery import ContactMetrics, authorize, can_recover, observe_stop, remaining


def capture(env, obs, path, step, physical=None):
    """Capture unlabelled planner pixels and a private, comparable state record."""
    state = snapshot(env, obs)
    rgb = env._env.sim.render(width=900, height=900, camera_name='agentview')[::-1, ::-1]
    Image.fromarray(rgb).save(path)
    if snapshot(env, obs) != state:
        raise RuntimeError('Rendering advanced the scene')
    sim = env._env.sim
    return dict(**state, global_step=step, image_sha256=sha256(path.read_bytes()).hexdigest(),
                wrist_sha256=run.digest(obs[run.WRIST]), robot_state=obs[run.STATE].tolist(),
                qpos=sim.data.qpos.tolist(), qvel=sim.data.qvel.tolist(),
                basket_position_m=physical['basket_position_m'] if physical else None,
                objects=physical['objects'] if physical else {})


def current_observation(env, canonical):
    # Same getter as LeRobot.render, retaining the wrist camera and robot state too.
    return canonical(env._format_raw_obs(env._env.env._get_observations()))


def main():
    args = run.parse_args(continuous=True)
    serve(args)


def serve(args, inspector=None):
    # 09C/D only use the two-object task. 09E can also attach the native single goal.
    paired = args.suite == 'libero_10'
    if args.backend == 'smolwam':
        from scripts.wam import driver as backend
    else:
        backend = run
    root, key = args.output, args.episode_id
    if args.group != 'B' or args.ids != [0] or not key or args.reset_in_flight:
        raise ValueError('Continuous experiment uses B, initial state 0')
    with ExitStack() as stack:
        env, canonical = backend.environment(args.suite, args.task_name)
        stack.callback(env.close)
        random.seed(args.seed)
        np.random.seed(args.seed)
        torch.manual_seed(args.seed)
        obs, meta = run.prepare_scene(env, canonical, 0, args.seed)
        initial = BasketMetrics(env) if paired else None
        if initial and not initial.initial_valid:
            raise ValueError('Both objects must start outside the basket and released')
        boundary = capture(env, obs, root / 'initial.png', 0, initial.initial if paired else None)
        total = int(env._max_episode_steps)
        publish(root / 'scene.json', dict(episode_id=key, suite=args.suite, task_id=env.task_id,
                initial_state_id=0, seed=args.seed, task=args.task_name, warmup=env.num_steps_wait,
                total_budget=total, initial_sha256=meta['initial_sha256'], initial=boundary))
        print('SCENE_READY', key, boundary['pid'], boundary['state_sha256'], total)
        previous, global_step = None, 0
        ready = monotonic()
        runner = manager = None
        execution_ids = set()
        for number in (1, 2, 3):
            # Reads and previews never enter the motion counter or the recovery checks.
            line = (inspector.wait(env, canonical, boundary, runner)
                    if inspector else sys.stdin.readline())
            if not line:
                break
            cmd = json.loads(line)
            wait_s = monotonic() - ready
            if (cmd['episode_id'] != key or cmd['call'] != number
                    or cmd['image_sha256'] != boundary['image_sha256'] or not cmd['instruction'].strip()):
                raise ValueError('Stale or missing command')
            control = None
            if getattr(args, 'managed_calls', False):
                from scripts.phase12.control import Control
                if number == 1:
                    owner = cmd['task_id']
                if owner != cmd['task_id'] or cmd['execution_id'] in execution_ids:
                    raise ValueError('Stale execution or changed task')
                execution_ids.add(cmd['execution_id'])
                control = Control(root, cmd)
            if number == 1:
                inject = cmd.get('interrupt_second', False)
                recover = cmd.get('recovery_enabled', False)
                credit = int(recover)
                goals = set()
                if inspector:
                    runner, setup = inspector.load_runner(args)
                else:
                    runner, setup = backend.load_runner(args)
                stack.callback(runner.close)
                if args.backend == 'smolwam':
                    from scripts.phase11c.backend import ManagedArm
                    manager = ManagedArm(env, crisp=getattr(args, 'arm_backend', 'osc') == 'crisp')
                    stack.callback(manager.close)
                video = run.Video(root / 'episode.mp4', obs[run.MAIN].shape[0])
                stack.callback(video.close)
                video.write(obs)
            target = cmd['target']
            if number == 3:
                credit = authorize(result, target, inject=inject, visible=cmd.get('visibility_confirmed'),
                                   goals=goals, credit=credit)
                previous, = goals - {target}
            goals.add(target)
            metrics_type = ContactMetrics if inject or recover else BasketMetrics
            scorer = metrics_type(env, target, previous=previous) if paired else None
            if scorer and not scorer.initial_valid:
                raise ValueError('Invalid object state at handoff')
            obs = current_observation(env, canonical)
            observed_at = monotonic()
            before = capture(env, obs, root / f'before-{number}.png', global_step, scorer.initial if paired else None)
            if before != boundary:
                changed = [k for k in before if before[k] != boundary[k]]
                raise RuntimeError(f'Scene changed while paused: {changed}')
            if inspector:
                inspector.before_motion(env, obs)
            params = copy(args)
            params.steps = min(cmd['budget'], args.steps, total - global_step)
            if params.steps <= 0:
                raise ValueError('No steps available')
            params.output = root / f'call-{number}'
            params.no_video = True
            params.instruction = cmd['instruction']
            start = dict(meta, initial_sim_s=before['sim_time_s'], settled_sha256=before['state_sha256'],
                         observations={k: [list(v.shape), str(v.dtype), float(v.min()), float(v.max()),
                                           run.digest(v)] for k, v in obs.items()})
            if inspector and args.backend == 'smolwam' and os.getenv('WAM_TRACE_BLOCKS') == '1':
                # Index 0 is the prepared observation. Index n is the return of env.step n.
                start['block_trace'] = dict(observation_s=[observed_at], predictions=[])
            print('CALL', key, number, global_step, params.instruction, 'sim', before['sim_time_s'])
            report = run.episode(params, runner, env, canonical, 0,
                     dict(setup, call=number, global_start=global_step, before_policy=before,
                          score_source='object' if paired else 'environment'), prepared=(obs, start), evaluator=scorer,
                     frame_sink=video.write, manager=manager, control=control)
            global_step += report['steps']
            obs = current_observation(env, canonical)
            boundary = capture(env, obs, root / f'after-{number}.png', global_step,
                               BasketMetrics(env).initial if paired else None)
            native = report['success']
            both = paired and all(o['in_basket'] for o in boundary['objects'].values())
            confirmed = bool(report['target_success']) if paired else native
            can_continue = (number == 1 and confirmed and not native and not both
                            and not report['terminated'] and not report['truncated'] and global_step < total)
            if not paired:
                stop = report['status']
            elif both or native:
                stop = 'both_in_one_call' if number == 1 else 'both_in_basket'
                if not (native and both):
                    stop = 'conflicting_evidence'
            elif report['status'] == 'exhausted':
                stop = 'total_budget' if global_step == total else 'call_budget'
            else:
                stop = report['status']
            result = dict(episode_id=key, call=number, target=target, instruction=params.instruction,
                          steps=report['steps'], global_step=global_step, before=before, after=boundary,
                           paused_wall_s=wait_s, budget=params.steps, epoch=report['execution']['epoch'],
                          queue_after=report['queue_after_stop'], pending=report['pending_after_stop'],
                          target_success=confirmed, native_success=native, both_in_basket=both,
                          terminated=report['terminated'], truncated=report['truncated'],
                          stop=stop, can_continue=can_continue)
            if result['queue_after'] or result['pending']:
                raise RuntimeError('Old actions pending')
            if control:
                result.update(task_id=owner, execution_id=cmd['execution_id'], dispatch_end=report['stop_evidence'],
                              execution_uncertain=report['stop_evidence']['execution_uncertain'])
                if control.reason:
                    can_continue = False
                    result.update(can_continue=False, stop=control.reason, stop_evidence=report['stop_evidence'],
                                  cancelled=control.reason == 'user_cancelled', recovery_left=credit,
                                  remaining_steps=total - global_step)
            if (inject or recover) and report['steps']:
                result.update(observe_stop(result, report['object_metrics'], inject),
                              recovery_left=credit, order_allowed=True, remaining_steps=total - global_step)
                if number == 2:
                    # In a live ordered run do not silently reverse the agreed order.
                    result['order_allowed'] = not recover or remaining(result) == target
                    can_continue = result['can_continue'] = can_recover(result, inject)
            print('RESULT', key, number, global_step, result['stop'], 'native', native, 'continue', can_continue)
            previous = target
            ready = monotonic()
            publish(root / f'result-{number}.json', result)
            if not can_continue:
                break
    print('SCENE_CLOSED', key, global_step)


if __name__ == '__main__':
    main()

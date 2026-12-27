"""One real LIBERO spatial task, with native or System 1 scheduling."""

import argparse
from hashlib import file_digest, sha256
from importlib.metadata import version
import json
import os
from pathlib import Path
import platform
import random
import shutil
import subprocess
import sys
from time import monotonic

import numpy as np
from PIL import Image
import torch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/robot_policy_demo'))
from robot_policy_demo.arm_execution import ArmExecution, LiberoOscBackend
from robot_policy_demo.lerobot_policy import LeRobotPolicy, load_policy_components
from robot_policy_demo.libero_runtime import CONTROL_HZ, LiberoRuntime, wait_until

CACHE = Path.home() / '.cache/robot-vla-m1'
REVISION = '1611e7bf8e0769ca05e39c7604fdee32a96dd82d'
VLM_REV = '4cde9d208e19519c36917aa170fffc7e381aa0ad'
SUITE = 'libero_spatial'
MAIN = 'observation.images.image'
WRIST = 'observation.images.image2'
STATE = 'observation.state'


def environment(suite_name=SUITE, task_name=None, *, size=360):
    if sys.platform == 'darwin':
        # robosuite 1.4 defaults to GLFW on Darwin even when CGL is requested.
        from robosuite.utils import binding_utils
        from mujoco.cgl import GLContext

        class CGLContext(GLContext):
            def __init__(self, max_width, max_height, device_id=-1):
                super().__init__(max_width, max_height)

        binding_utils.GLContext = CGLContext
    from lerobot.sim.integrations.libero import LiberoEnv, benchmark, canonical_observation
    suite = benchmark.get_benchmark_dict()[suite_name]()
    index = suite.get_task_names().index(task_name) if task_name else 0
    env = LiberoEnv(suite, index, suite_name, obs_type='pixels_agent_pos', control_freq=CONTROL_HZ,
                    control_mode='relative', observation_height=size, observation_width=size)
    return env, canonical_observation


def digest(array):
    return sha256(np.ascontiguousarray(array).tobytes()).hexdigest()


def batch_for(obs, task):
    batch = {'task': task, STATE: torch.from_numpy(obs[STATE])}
    for key in (MAIN, WRIST):
        batch[key] = torch.from_numpy(obs[key]).permute(2, 0, 1).float() / 255
    return batch


def save_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


class Video:
    def __init__(self, path, size=360):
        ffmpeg = shutil.which('ffmpeg')
        if not ffmpeg:
            import imageio_ffmpeg
            ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
        self.proc = subprocess.Popen([
            ffmpeg, '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
            '-s', f'{2 * size}x{size}', '-r', str(CONTROL_HZ), '-i', '-', '-an', '-c:v', 'libx264',
            '-threads', '2', '-preset', 'veryfast', '-crf', '17', '-pix_fmt', 'yuv420p',
            '-movflags', '+faststart', str(path)], stdin=subprocess.PIPE)

    def write(self, obs):
        self.proc.stdin.write(np.hstack([obs[MAIN], obs[WRIST]]).tobytes())

    def close(self):
        self.proc.stdin.close()
        if self.proc.wait():
            raise RuntimeError('video encoding failed')


class Driver:
    """Observe the same native model in both API paths without resampling its first chunk."""

    def __init__(self, components, device, group, delay_ms):
        self.policy, self.pre, self.post = components
        self.device = device
        self.config = self.policy.config
        original = self.policy._get_action_chunk

        def trace(batch, **kwargs):
            start = monotonic()
            out = original(batch, **kwargs)
            snapshot = out.detach().cpu()
            self.metrics['latencies_s'].append(monotonic() - start)
            if 'language_blocks' in self.metrics:
                tokens = batch['observation.language.tokens'][0].cpu()
                mask = batch['observation.language.attention_mask'][0].bool().cpu()
                ids = tokens[mask].tolist()
                tokenizer = next(s.input_tokenizer for s in self.pre.steps if hasattr(s, 'input_tokenizer'))
                text = tokenizer.decode(ids, skip_special_tokens=False, clean_up_tokenization_spaces=False)
                self.metrics['language_blocks'].append(dict(
                    step=self.runtime.completed, ids=ids, text=text,
                    noise_sha256=digest(kwargs['noise'].cpu().numpy())))
            if self.first is None:
                self.first = snapshot.numpy().copy()
                self.inputs = {k: v.cpu().numpy().copy() for k, v in batch.items()
                               if torch.is_tensor(v)}
            return out

        self.first = None
        self.policy._get_action_chunk = trace
        self.runtime = None
        if group != 'A':
            self.runtime = LiberoRuntime(LeRobotPolicy(*components, device), batch_for,
                                         prefetch=group == 'C', delay_s=delay_ms / 1000)

    def reset(self, metrics, seed):
        self.metrics = metrics
        self.first = None
        if self.runtime:
            self.runtime.reset(metrics, seed)
            return
        self.rng = torch.Generator().manual_seed(seed)
        for obj in (self.policy, self.pre, self.post):
            obj.reset()

    def next_action(self, obs, task, step, deadline):
        # Begin policy work on the new observation. Only dispatch is rate-limited.
        if self.runtime:
            self.runtime.observe(obs, task, step)
        else:
            native = self.native_step(obs, task, deadline)
        self.metrics['pacing_sleep_s'] += wait_until(deadline)
        return self.runtime.take_action(step) if self.runtime else native

    @torch.inference_mode()
    def native_step(self, obs, task, deadline):
        """Only A uses select_action and LeRobot's internal action queue."""
        data = self.pre(batch_for(obs, task))
        data = {k: v.to(self.device) if torch.is_tensor(v) else v for k, v in data.items()}
        noise = None
        if self.policy._check_get_actions_condition():
            noise = torch.randn((1, self.config.chunk_size, self.config.max_action_dim),
                                generator=self.rng)
        started = monotonic()
        action = self.policy.select_action(data, noise=noise)
        if noise is not None:
            # Count only the part of a refill that delays this dispatch.
            late = monotonic() - max(started, deadline)
            if not self.metrics['dispatch_s']:
                self.metrics['initial_wait_s'] = late
            elif late > 0:
                self.metrics['waits_s'].append(late)
        return self.post(action)[0].cpu().numpy()

    def close(self):
        if self.runtime:
            self.runtime.close()


def prepare_scene(env, canonical, index, seed):
    """Reset once and retain the exact observation that the first policy call will see."""
    if not 0 <= index < len(env._init_states):
        raise ValueError('invalid initial state')
    env.init_state_id = index
    reset_at = monotonic()
    raw, _ = env.reset(seed=seed)
    obs = canonical(raw)
    controller = env._env.robots[0].controller
    if controller.name != 'OSC_POSE' or not controller.use_delta:
        raise RuntimeError('LIBERO must expose relative OSC_POSE')
    sim = env._env.sim
    meta = dict(controller=controller.name, reset_s=monotonic() - reset_at,
                initial_sha256=digest(env._init_states[index]),
                settled_sha256=digest(sim.get_state().flatten()), initial_sim_s=float(sim.data.time),
                observations={k: [list(v.shape), str(v.dtype), float(v.min()), float(v.max()),
                                  digest(v)] for k, v in obs.items()})
    if env._env.check_success() or obs[STATE].shape != (8,):
        raise RuntimeError('invalid reset or state')
    for key in (MAIN, WRIST):
        assert np.array_equal(obs[key], raw['pixels'][key.split('.')[-1]][::-1, ::-1])
    return obs, meta


def episode(args, runner, env, canonical, index, setup, *, prepared=None, evaluator=None, frame_sink=None,
            on_step=None, arm_backend=None, manager=None, control=None):
    out = args.output / args.group / f'{index:02d}'
    out.mkdir(parents=True, exist_ok=True)
    seed = args.seed + index
    if prepared is not None and not (args.instruction or '').strip():
        raise ValueError('Prepared episodes require an explicit policy instruction')
    task = args.instruction if args.instruction is not None else env.task_description
    report = {**setup, 'group': args.group, 'initial_state_id': index, 'seed': seed,
              'suite': args.suite, 'task_id': getattr(env, 'task_id', 0),
              'environment_task': env.task_description,
              'control_mode': 'relative', 'frequency': CONTROL_HZ, 'budget': args.steps,
              'wall_frequency': CONTROL_HZ, 'dispatch_s': [], 'pacing_sleep_s': 0.0,
              'status': 'error', 'success': False, 'latencies_s': [], 'waits_s': [],
              'events': [], 'task': task, 'steps': 0}
    if prepared is not None:
        report['language_blocks'] = []
    if args.episode_id:
        report['episode_id'] = args.episode_id
        print('System1 BEGIN', args.episode_id, args.group, index, task, flush=True)
    chunk_key = 'osc_chunk' if setup.get('backend') == 'smolwam' else 'normalized_chunk'
    actions = []
    video = None
    arm = owned_manager = None
    managed = False
    start = None
    try:
        random.seed(seed)
        np.random.seed(seed)
        torch.manual_seed(seed)
        if control:
            runner.runtime.control = control
        runner.reset(report, seed)
        obs, meta = prepared if prepared is not None else prepare_scene(env, canonical, index, seed)
        report.update(meta)
        sim = env._env.sim
        t0 = meta['initial_sim_s']
        epoch = runner.runtime.epoch if runner.runtime else 0
        controller = getattr(args, 'arm_backend', 'osc')
        if arm_backend is not None:
            backend = arm_backend
        elif setup.get('backend') == 'smolwam':
            from scripts.phase11c.backend import ManagedArm

            if manager is None:
                owned_manager = manager = ManagedArm(env, crisp=getattr(args, 'arm_backend', 'osc') == 'crisp')
            elif manager.env is not env:
                raise ValueError('Controller manager belongs to another scene')
            backend = manager.start(controller, profile=getattr(args, 'jtc_profile', 'hermite-zero'),
                                    osc_profile=getattr(args, 'osc_profile', None))
            managed = True
            report['bootstrap_controller'] = report['controller']
            report['controller'] = backend.controller_label
        elif controller == 'osc':
            backend = LiberoOscBackend(env)
        else:
            raise ValueError(f'Unknown arm backend {controller}')
        if control:
            arm = ArmExecution(backend, epoch=epoch, execution_id=control.execution_id,
                               on_event=control.event)
            control.start(arm, float(sim.data.time))
            report.update(user_task_id=control.identity['task_id'], execution_id=control.execution_id,
                          prefetch=runner.runtime.scheduler.prefetch)
        else:
            arm = ArmExecution(backend, epoch=epoch)
        report['execution'] = dict(backend=type(backend).__name__, epoch=epoch)
        for key, name in [(MAIN, 'main'), (WRIST, 'wrist')]:
            Image.fromarray(obs[key]).save(out / f'{name}.png')
        print('RESUME' if prepared is not None else 'RESET', args.group, index,
              env.task_description, report['initial_sha256'])
        if not args.no_video:
            video = Video(out / 'episode.mp4', obs[MAIN].shape[0])
            video.write(obs)
        trace = report.get('block_trace')
        start = monotonic()
        if trace is not None:
            trace['dispatch_origin_s'] = start
        deadline = start
        for step in range(args.steps):
            if control:
                control.check()
            command = runner.next_action(obs, task, step, deadline)
            action = np.asarray(command, dtype=np.float32)
            if not np.isclose(float(sim.data.time) - t0, step / CONTROL_HZ, rtol=0, atol=1e-7):
                raise RuntimeError('simulation elapsed outside an action step')
            if managed and getattr(args, 'osc_profile', None) == 'hermite' and step + 1 < args.steps:
                # Only the opt-in OSC comparison uses a hint. No arm command contains one.
                backend.osc_trial.preview = runner.runtime.peek_action()
            # Anchor to actual dispatch so a slow prediction cannot cause catch-up bursts.
            dispatched = monotonic()
            if control:
                raw, _, terminated, truncated, info = control.submit(action, epoch, step, sim)
            else:
                raw, _, terminated, truncated, info = arm.execute_step(
                    action, epoch=runner.runtime.epoch if runner.runtime else epoch, step=step)
            if step == 0:
                print('System0', args.episode_id, type(backend).__name__, 'step', step + 1,
                      'calls', arm.attempts, 'sim_s', float(sim.data.time), 'success', info['is_success'])
            if trace is not None:
                trace['observation_s'].append(monotonic())
            report['dispatch_s'].append(dispatched - start)
            deadline = dispatched + 1 / CONTROL_HZ
            if runner.runtime:
                runner.runtime.completed = arm.completed
            actions.append(action.copy())
            report.update(steps=step + 1, simulation_s=float(sim.data.time) - t0)
            obs = canonical(raw)
            if on_step is not None:
                on_step(action)
            report.update(terminated=bool(terminated), truncated=bool(truncated))
            if frame_sink is not None:
                frame_sink(obs)
            if video:
                video.write(obs)
            if step == 0:
                chunk = runner.first
                assert chunk.shape == (1, runner.config.chunk_size, 7)
                report['first_' + chunk_key] = [list(chunk.shape), float(chunk.min()),
                                                    float(chunk.max())]
                print('FIRST', report['first_' + chunk_key], 'command', action.tolist())
            if (step + 1) % 25 == 0:
                print('STEP', index, step + 1, 'sim', round(report['simulation_s'], 3),
                      'xyz', obs[STATE][:3], 'gripper', round(float(action[6]), 3))
            if args.reset_in_flight and index == args.ids[0]:
                pending = runner.runtime.pending_inferences
                if pending and pending[0][0].running():
                    report['status'] = 'reset'
                    break
            report['success'] = bool(info['is_success'])  # Native LIBERO task, never a subgoal.
            reached = evaluator is not None and evaluator.update(step + 1)
            if control:
                control.check()
            if reached or report['success'] or terminated or truncated:
                report['status'] = ('target_reached' if reached else
                                    'success' if report['success'] else 'terminated')
                break
        else:
            report['status'] = 'exhausted'
        report['wall_s'] = monotonic() - start
        Image.fromarray(obs[MAIN]).save(out / 'last.png')
    except KeyboardInterrupt:
        report['status'] = 'cancelled'
        raise
    except Exception as error:
        report['error'] = repr(error)
        if not control or arm is None:
            raise
        control.abort(control.reason or 'execution_error')
        report['status'] = control.reason
        report.setdefault('terminated', False)
        report.setdefault('truncated', False)
        report.setdefault('simulation_s', float(sim.data.time) - t0)
    finally:
        report.setdefault('wall_s', monotonic() - start if start is not None else None)
        try:
            if arm is not None:
                if control:
                    try:
                        arm.stop(control.reason or report['status'])
                    except Exception as error:
                        control.event('backend_stop_error', error=repr(error))
                        control.abort('execution_unknown')
                else:
                    arm.stop()
                report['execution'].update(calls=arm.attempts, completed=arm.completed,
                                           unknown=arm.attempts != arm.completed)
                if managed and (not control or arm.snapshot()['backend_stopped']):
                    report['execution']['manager'] = backend.diagnostics()
                    print('System0 manager', report['execution']['manager'], flush=True)
        finally:
            if owned_manager is not None:
                owned_manager.close()
        if evaluator is not None:
            report['object_metrics'] = evaluator.report()
            report['target_success'] = report['status'] == 'target_reached'
        if runner.runtime:
            if frame_sink is not None:
                report['queued_before_stop'] = len(runner.runtime.actions)
            runner.runtime.retire(report['status'])
            if control and arm is not None:
                from scripts.phase12.control import CLEANUP
                control.event('T1', queued=len(runner.runtime.actions),
                              pending=len(runner.runtime.pending_inferences))
                if not runner.runtime.await_inference_idle(CLEANUP / 2):
                    control.abort('inference_cleanup_timeout')
                if control.reason:
                    domain = env._env.env
                    gripper = domain.robots[0].gripper
                    control.event('paused_scene', sim_time=float(sim.data.time),
                                  contacts=sorted(k for k, obj in domain.objects_dict.items()
                                                  if domain.check_contact(gripper, obj)),
                                  gripper_qpos=sim.data.qpos[domain.robots[0]._ref_gripper_joint_pos_indexes].tolist())
                report['stop_evidence'] = control.finish(report['status'], runner.runtime)
                control.save()
                if control.reason:
                    report['status'] = control.reason
            if prepared is not None:
                report['queue_after_stop'] = len(runner.runtime.actions)
                report['pending_after_stop'] = len(runner.runtime.pending_inferences)
        if runner.first is not None and not (control and runner.runtime.inference_draining):
            np.savez_compressed(out / 'first.npz', **{chunk_key: runner.first}, **runner.inputs)
        np.save(out / 'executed.npy', np.asarray(actions))
        save_json(out / 'report.json', report)
        if video:
            video.close()
        if arm is not None and managed:
            backend.save(out)
        print('END', index, report['status'], len(actions), report['wall_s'])
    return report


def parse_args(*, continuous=False):
    parser = argparse.ArgumentParser(description=__doc__)
    if continuous:
        parser.add_argument('--backend', choices=['smolwam', 'smolvla'], default='smolwam')
    parser.add_argument('--group', choices=['A', 'B', 'C'], required=True)
    parser.add_argument('--inspection-size', type=int, choices=(360, 900), default=360)
    parser.add_argument('--suite', default=SUITE)
    parser.add_argument('--task-name', help='Exact LIBERO task name, selected outside the planner')
    parser.add_argument('--score-target', help='Experiment-only object identifier for basket scoring')
    parser.add_argument('--ids', nargs='+', type=int, default=[0])
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--steps', type=int, default=280)
    parser.add_argument('--instruction', help='Policy text for the current LIBERO task')
    parser.add_argument('--episode-id', help='Caller ID for a single episode')
    parser.add_argument('--output', type=Path, default=ROOT / 'artifacts/phase06/20hz/smoke')
    parser.add_argument('--device', choices=['cpu', 'mps', 'cuda'], default='cuda')
    parser.add_argument('--model', type=Path, default=os.getenv('VLA_MODEL_DIR', CACHE / f'smolvla-libero-{REVISION}'))
    parser.add_argument('--vlm', type=Path, default=os.getenv('VLA_VLM_DIR', CACHE / f'smolvlm2-{VLM_REV}'))
    parser.add_argument('--revision', default=REVISION)
    parser.add_argument('--delay-ms', type=int, default=0)
    parser.add_argument('--reset-in-flight', action='store_true',
                        help='interrupt C during prefetch, then start a second initial state')
    parser.add_argument('--no-video', action='store_true')
    args = parser.parse_args()
    if args.delay_ms < 0 or (args.delay_ms and args.group == 'A'):
        parser.error('extra inference delay only supported in B/C')
    if args.reset_in_flight and (args.group != 'C' or len(set(args.ids)) != 2
                                 or len(args.ids) != 2 or args.delay_ms):
        parser.error('use --group C --ids 1 0 without artificial delay to test reset')
    if args.steps < 1 or len(args.ids) != len(set(args.ids)):
        parser.error('use a positive step budget and distinct initial state IDs')
    if args.episode_id and len(args.ids) != 1:
        parser.error('an episode ID identifies one initial state')
    torch.set_num_threads(4)
    print('GPU probe', (torch.ones((2, 2), device=args.device) @ torch.eye(2, device=args.device)).cpu())
    return args


def load_runner(args):
    started = monotonic()
    components = load_policy_components(args.model, args.device, args.vlm)
    runner = Driver(components, args.device, args.group, args.delay_ms)
    load_s = monotonic() - started
    with (args.model / 'model.safetensors').open('rb') as stream:
        model_hash = file_digest(stream, 'sha256').hexdigest()
    setup = {'device': args.device, 'render': os.getenv('MUJOCO_GL'),
             'python': platform.python_version(), 'load_s': load_s, 'delay_ms': args.delay_ms,
             'versions': {p: version(p) for p in ('lerobot', 'hf-libero', 'mujoco', 'torch', 'robosuite')},
             'revision': args.revision, 'model_sha256': model_hash,
             'config_sha256': sha256((args.model / 'config.json').read_bytes()).hexdigest(),
             'chunk_size': runner.config.chunk_size, 'horizon': runner.config.n_action_steps}
    print('CONFIG', setup)
    return runner, setup


def main():
    args = parse_args()
    env, canonical = environment(args.suite, args.task_name)
    # The environment can only score the task it was configured to evaluate.
    if args.score_target:
        env.close()
        raise SystemExit('Per-object scoring requires --prepare-scene')
    if args.instruction is not None and args.instruction != env.task_description:
        env.close()
        raise SystemExit('unsupported instruction for the current LIBERO task')
    runner, setup = load_runner(args)
    try:
        for index in args.ids:
            report = episode(args, runner, env, canonical, index, setup)
            if args.reset_in_flight:
                if index == args.ids[0]:
                    assert report['status'] == 'reset' and not runner.runtime.actions
                    assert not runner.runtime.pending_inferences
                    dropped = report['discarded'][0]
                    assert dropped['running'] and 'return_step' in dropped
                    print('RESET_IN_FLIGHT', dropped)
                else:
                    assert report['events'][0]['first_index'] == 0
                    assert all(e['epoch'] > dropped['epoch'] for e in report['events'])
                    print('CLEAN_START', report['events'][0])
    finally:
        runner.close()
        env.close()


if __name__ == '__main__':
    main()

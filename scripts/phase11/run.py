"""Run one controlled SmolWAM experiment using the original episode and worker."""

import argparse
from contextlib import ExitStack, nullcontext
import json
from pathlib import Path
from tempfile import mkdtemp
from time import monotonic
from unittest.mock import patch

import numpy as np
import torch

from scripts.phase06 import run
from scripts.wam import driver
from scripts.phase09e.scene import check_inputs


def capture_times(stack):
    """Time the actual first camera render of each observation without extra images."""
    from robosuite.utils.binding_utils import MjSim

    render = MjSim.render
    last = {}

    def timed(sim, *args, **kwargs):
        name = kwargs.get('camera_name')
        if name in ('agentview', 'robot0_eye_in_hand'):
            last[name] = monotonic()
        return render(sim, *args, **kwargs)

    stack.enter_context(patch.object(MjSim, 'render', timed))
    return last


def capture_handoff(stack, runner, probe, trace):
    """Timestamp host boundaries only. No new device barrier or simulator step."""
    runtime = runner.runtime
    model = runner.model
    requests = trace['requests']
    commands = trace['commands'] = []
    execute = run.ArmExecution.execute_step
    decode = model.normalizer.unnormalize

    def forward_returned(module, inputs, output):
        # Host return, not a GPU completion event. CPU transfer follows in predict_action.
        requests[-1]['forward_return_s'] = monotonic()

    def unnormalize(x, key):
        if key == 'actions':
            requests[-1]['cpu_copy_done_s'] = monotonic()
        return decode(x, key)

    def measured(arm, command, *, epoch, step):
        q = runtime.active_trace
        begin = float(probe.sim.data.time)
        submitted = monotonic()
        feedback = execute(arm, command, epoch=epoch, step=step)
        done = monotonic()
        fingers = probe.sim.data.qpos[probe.robot._ref_gripper_joint_pos_indexes]
        commands.append(dict(epoch=epoch, step=step, request_id=q['request_id'], seq=q['seq'],
            index=step-q['observation_step'], submitted_s=submitted, completed_s=done,
            sim_start_s=begin, sim_end_s=float(probe.sim.data.time),
            gap_m=float(fingers[0]-fingers[1]), gripper=float(command[-1])))
        return feedback

    stack.callback(model.model.register_forward_hook(forward_returned).remove)
    stack.enter_context(patch.object(model.normalizer, 'unnormalize', unnormalize))
    stack.enter_context(patch.object(run.ArmExecution, 'execute_step', measured))


def trial(root, runner, setup, state, mode, delay_ms, instruction, *, record_steps=False,
          arm_backend='osc', jtc_profile='hermite-zero', osc_profile=None):
    from scripts.phase11.motion import MotionProbe

    with ExitStack() as stack:
        env, canonical = driver.environment(run.SUITE, None)
        stack.callback(env.close)
        cameras = capture_times(stack)
        from scripts.phase11.record_original import record_execution, record_setup

        with record_setup() if record_steps else nullcontext() as initialization:
            obs, meta = run.prepare_scene(env, canonical, state, 42 + state)
        ready = monotonic()
        if len(cameras) != 2:
            raise RuntimeError(f'Missing camera timing: {cameras}')
        check_inputs(env, obs)
        probe = MotionProbe(env)
        if record_steps:
            meta['original_path'] = record_execution(stack, runner, env, probe, initialization)
        states = [probe.sample()]
        trace = dict(observation_s=[ready], captures=[cameras.copy()], predictions=[], requests=[])
        capture_handoff(stack, runner, probe, trace)
        meta.update(
            block_trace=trace, warmup=env.num_steps_wait, mode=mode, delay_ms=delay_ms, motion=states
        )

        def sample(action):
            trace['captures'].append(cameras.copy())
            states.append(probe.sample(action))
            states[-1]['bowl_m'] = probe.sim.data.body_xpos[probe.bowl_id].tolist()

        args = argparse.Namespace(
            output=root,
            group=mode,
            arm_backend=arm_backend, jtc_profile=jtc_profile, osc_profile=osc_profile,
            episode_id=root.name,
            instruction=instruction,
            suite=run.SUITE,
            seed=42,
            steps=280,
            no_video=False,
            reset_in_flight=False,
        )
        runtime = runner.runtime
        runtime.scheduler.prefetch = mode != 'S'
        runtime.return_delay_s = delay_ms / 1000
        meta['prefetch_cap'] = runtime.scheduler.max_prefetch_steps if mode == 'A' else 0
        report = run.episode(
            args, runner, env, canonical, state, setup, prepared=(obs, meta), on_step=sample,
        )
        report['motion_summary'] = probe.summary()
        report['policy_mode'] = mode
        report['trace_finished_s'] = monotonic()
        path = root / mode / f'{state:02d}'
        run.save_json(path / 'report.json', report)
        return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--arm-backend', choices=('osc', 'kdl-jtc', 'crisp'), default='osc')
    parser.add_argument('--jtc-profile', choices=('stop', 'hermite-zero'), default='hermite-zero',
                        help='Continue the reference with zero end velocity. stop replays the old measured start.')
    parser.add_argument('--osc-profile', choices=('direct', 'hermite-zero', 'hermite'),
                        help='Trace OSC at 500 Hz, optionally smooth XYZ with one-step lookahead')
    parser.add_argument('--record-steps', action='store_true', help='Trace original OSC inputs and post-step poses')
    parser.add_argument('--fp16', action='store_true', help='Experimental precision, changes actions')
    parser.add_argument('--full-trunk', action='store_true', help='Compare with preceding MPS execution')
    parser.add_argument('--cases', nargs='+', default=['S:0'], help='mode:initial_state[:return_delay_ms]')
    parser.add_argument(
        '--prefetch-cap',
        type=int,
        choices=range(1, 17),
        help='Override the SmolWAM prefetch limit for a controlled comparison',
    )
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument(
        '--warm', action='store_true', help='Measure a separate cold query before scored trials'
    )
    parser.add_argument(
        '--source', type=Path, default=run.ROOT / 'artifacts/phase09e/live-qio4__ye/command-1.json'
    )
    args = parser.parse_args()
    if args.osc_profile and (args.arm_backend != 'osc' or args.record_steps):
        parser.error('--osc-profile uses its own OSC trace. Select osc without --record-steps.')
    if args.arm_backend != 'osc' and args.record_steps:
        parser.error('OSC taps only apply to --arm-backend osc. Other controllers save their own steps automatically.')
    base = run.ROOT / 'artifacts/phase11'
    base.mkdir(exist_ok=True, parents=True)
    root = args.output or Path(mkdtemp(prefix='bench-', dir=base))
    root.mkdir(exist_ok=True, parents=True)
    print('OUTPUT', root, flush=True)
    instruction = json.loads(args.source.read_text())['instruction']
    if not torch.backends.mps.is_available():
        raise RuntimeError('MPS required')
    torch.set_num_threads(4)
    torch.manual_seed(42)
    np.random.seed(42)
    with ExitStack() as stack:
        runner, setup = driver.load_runner(
            argparse.Namespace(device='mps'), dtype=torch.float16 if args.fp16 else None
        )
        if args.full_trunk:
            runner.actions_only = None
        stack.callback(runner.close)
        if args.prefetch_cap is not None:
            runner.runtime.scheduler.max_prefetch_steps = args.prefetch_cap
        if args.warm:
            env, canonical = driver.environment(run.SUITE, None)
            try:
                obs, _ = run.prepare_scene(env, canonical, 0, 42)
                start = monotonic()
                from scripts.wam.single_frame import single_frame_encoder

                with single_frame_encoder(runner.model.vae.encoder):
                    predict = runner.actions_only or runner.model.predict_action
                    predict(*driver.prepare(obs, instruction))
                setup['unscored_cold_s'] = monotonic() - start
            finally:
                env.close()
        for repeat in range(args.repeat):
            for spec in args.cases:
                mode, idx, *extra = spec.split(':')
                state = int(idx)
                delay = int(extra[0]) if extra else 0
                if mode not in ('S', 'A') or delay not in (0, 100, 200) or len(extra) > 1:
                    parser.error(f'Invalid case {spec}')
                name = f'{mode}-{state:02d}-{delay}-{repeat:02d}'
                path = root / name
                path.mkdir()
                print('TRIAL', name, flush=True)
                result = trial(path, runner, setup, state, mode, delay, instruction,
                               record_steps=args.record_steps, arm_backend=args.arm_backend,
                               jtc_profile=args.jtc_profile, osc_profile=args.osc_profile)
                with (root / 'episodes.jsonl').open('a') as f:
                    f.write(
                        json.dumps(dict(name=name, report=str((result / 'report.json').relative_to(root))))
                        + '\n'
                    )

    from scripts.phase11.analyze import summarize

    summarize(root)


if __name__ == '__main__':
    main()

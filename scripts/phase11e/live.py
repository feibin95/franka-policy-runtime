"""11E.3: run the real 09E tool with a scripted request and measured feedback."""
from argparse import SUPPRESS, ArgumentParser, Namespace
from contextlib import ExitStack
import json
import os
import signal
from pathlib import Path
import subprocess
from time import monotonic, perf_counter
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
ROUTES = dict(A='osc', B='kdl-jtc', C='crisp')
SEED = 42
BUDGET = 280


def read(path):
    return json.loads(path.read_text())


def save(path, record):
    path.write_text(json.dumps(record, ensure_ascii=False, indent=2) + '\n')


def worker(out, controller, index):
    """CGL stays on this process's main thread, exactly as in 09E."""
    import torch

    from scripts.phase06 import run
    from scripts.phase09c import scene as continuous
    from scripts.phase09e import scene as live
    from scripts.phase11.motion import MotionProbe

    if not torch.backends.mps.is_available():
        raise RuntimeError('SmolWAM 09E requires MPS')
    torch.set_num_threads(4)
    prepare = run.prepare_scene
    episode = run.episode
    execute = run.ArmExecution.execute_step
    snapshot = continuous.snapshot
    case_seed = SEED + index
    arm_calls = physics_steps = resets = 0
    probe = None

    class Inspector(live.Inspector):
        def before_motion(self, env, obs):
            inputs = live.check_inputs(env, obs)
            save(out / 'policy-input.json', inputs)

    def prepare_once(env, canonical, stock_index, seed):
        nonlocal probe, resets
        if resets or stock_index != 0 or seed != case_seed:
            raise RuntimeError('Unexpected continuous-scene reset')
        resets += 1
        obs, meta = prepare(env, canonical, index, seed)
        probe = MotionProbe(env)
        sim = probe.sim
        original_step = sim.step

        def count_step(*args, **kwargs):
            nonlocal physics_steps
            result = original_step(*args, **kwargs)
            physics_steps += 1
            return result

        stack.enter_context(patch.object(sim, 'step', count_step))
        save(out / 'initial-evidence.json', dict(initial_state_id=index, seed=seed,
             reset_calls=resets, initial_sha256=meta['initial_sha256'],
             settled_sha256=meta['settled_sha256'], warmup=env.num_steps_wait,
             motion=probe.sample()))
        return obs, meta

    def measured_snapshot(env, obs):
        return dict(snapshot(env, obs), physics_steps=physics_steps, arm_calls=arm_calls)

    def publish(path, record):
        if path.name == 'scene.json':
            record = dict(record, initial_state_id=index)
        continuous_publish(path, record)

    def measured_episode(args, runner, env, canonical, stock_index, setup, **kwargs):
        if stock_index != 0 or kwargs.get('prepared') is None:
            raise RuntimeError('Expected the single prepared scene')
        if setup['dtype'] != 'torch.float32' or runner.runtime.scheduler.prefetch:
            raise RuntimeError('Expected synchronous FP32 policy')
        # Phase 06 uses args.seed + index for policy RNG. The scene already uses case_seed.
        episode_args = Namespace(**vars(args))
        episode_args.seed = SEED
        report = episode(episode_args, runner, env, canonical, index, setup, **kwargs)
        inputs = read(out / 'policy-input.json')
        observed = {name: run.digest(runner.inputs[name]) for name in inputs}
        if observed != inputs or report['task'] != report['language_blocks'][0]['text']:
            raise RuntimeError('First policy call did not consume the prepared inputs')
        save(out / 'first-policy.json', dict(seed=report['seed'], instruction=report['task'],
             dtype=report['dtype'], prefetch=runner.runtime.scheduler.prefetch,
             inputs_sha256=observed, first_chunk_sha256=run.digest(runner.first)))
        return report

    def measured_step(arm, command, *, epoch, step):
        nonlocal arm_calls
        before = physics_steps
        arm_calls += 1
        started = perf_counter()
        try:
            feedback = execute(arm, command, epoch=epoch, step=step)
        except BaseException as exc:
            elapsed = perf_counter() - started
            trace.write(json.dumps(dict(step=step + 1, execution_s=elapsed,
                        physics_steps=physics_steps - before, error=repr(exc))) + '\n')
            raise
        elapsed = perf_counter() - started
        _, reward, terminated, truncated, info = feedback
        motion = probe.sample(command)
        trace.write(json.dumps(dict(motion, execution_s=elapsed, epoch=epoch,
                    physics_steps=physics_steps - before, physics_steps_total=physics_steps,
                    action=command.tolist(), reward=float(reward), success=bool(info['is_success']),
                    terminated=bool(terminated), truncated=bool(truncated))) + '\n')
        return feedback

    continuous_publish = continuous.publish
    args = Namespace(backend='smolwam', arm_backend=controller, group='B', ids=[0],
                     device='mps', steps=BUDGET, suite=run.SUITE, output=out, task_name=None,
                     episode_id=out.name, seed=case_seed, reset_in_flight=False)
    with ExitStack() as stack:
        trace = stack.enter_context((out / 'steps.jsonl').open('w', buffering=1))
        stack.enter_context(patch.object(run, 'prepare_scene', prepare_once))
        stack.enter_context(patch.object(run, 'episode', measured_episode))
        stack.enter_context(patch.object(run.ArmExecution, 'execute_step', measured_step))
        stack.enter_context(patch.object(continuous, 'snapshot', measured_snapshot))
        stack.enter_context(patch.object(live, 'snapshot', measured_snapshot))
        stack.enter_context(patch.object(continuous, 'publish', publish))
        try:
            continuous.serve(args, Inspector(out))
        finally:
            if probe is not None:
                save(out / 'motion.json', probe.summary())


def launch(options, out):
    from contextlib import closing

    from scripts.phase11c.audit import check_manager
    from scripts.phase11.regression import (
        NullDashboardEventSink, Scene, SceneTools, check, init_output_dir, invoke, turn,
    )

    index = options.initial_state
    controller = ROUTES[options.route]
    source = ROOT / 'artifacts/phase09e/live-qio4__ye/command-1.json'
    instruction = read(source)['instruction']
    args = Namespace(arm_backend=controller, pair=False, interrupt_second=False,
                     recover_once=False, first_steps=BUDGET, instruction=instruction,
                     backend='smolwam')
    summary = dict(route=options.route, arm_backend=controller, initial_state_id=index,
                   scene_seed=SEED + index, policy_seed=SEED + index, budget=BUDGET, instruction=instruction,
                   preview=options.preview, remote_planner=False, status='error')
    record = dict(summary, mode='scripted_tool_live_simulation', turns=[], checks={},
                  sdk_receipts='simulated_from_real_tool_images')
    sim_deps = ROOT / 'artifacts/phase06/sim-deps'
    base = Path(os.environ.get('VLA_EXPERIMENT_ROOT',
                Path.home() / 'Documents/Codex/expert-rl-cpu-walkthrough'))
    python = os.environ.get('VLA_PYTHON', str(base / '.venv/bin/python'))

    class MeasuredScene(Scene):
        def start(self):
            cmd = [python, '-B', '-u', '-m', 'scripts.phase11e.live', str(out),
                   options.route, str(index), '--worker']
            env = dict(os.environ, PYTHONPATH=os.pathsep.join(map(str, (
                       sim_deps, ROOT / 'src/robot_policy_demo'))), MUJOCO_GL='cgl',
                       LIBERO_CONFIG_PATH=str(ROOT / 'artifacts/phase06/libero_config'),
                       HF_HUB_OFFLINE='1', TOKENIZERS_PARALLELISM='false')
            with (out / 'run.log').open('a') as log:
                self.proc = subprocess.Popen(cmd, cwd=ROOT, stdin=subprocess.PIPE,
                                             text=True, stdout=log, stderr=subprocess.STDOUT, env=env)
            self.initial = self.wait_record('scene.json')

        def wait_record(self, name, timeout=60):
            try:
                return super().wait_record(name, timeout=timeout)
            except RuntimeError:
                if self.proc.poll() is None:
                    # Unwind the existing video/episode contexts so partial evidence is saved.
                    self.proc.send_signal(signal.SIGINT)
                    raise TimeoutError(f'Timed out after {timeout}s waiting for {name}') from None
                raise

    def check_read(scene, initial, operation):
        view = read(out / f'view-{scene.read_id}.json')
        check(record, f'{operation}_{scene.read_id}_zero_motion',
              scene.state() == initial and view['operation'] == operation
              and view['step'] == 0 and view['before'] == view['after']
              and view['before']['physics_steps'] == view['before']['arm_calls'] == 0
              and view['queue_before'] == view['queue_after'] == 0
              and not view['worker_created'])
        print('READ_ONLY', operation, 'global_step=0 physics_steps=0 arm_calls=0', flush=True)
        return view

    report_path = out / f'call-1/B/{index:02d}/report.json'
    summary['report'] = str(report_path.relative_to(out))
    init_output_dir(out / 'tool-log')
    started = monotonic()
    scene = MeasuredScene(out, args)
    try:
        with closing(scene), closing(SceneTools(scene, NullDashboardEventSink())) as tools:
            scene.start()
            initial = scene.state()
            record['scene'] = scene.initial
            check(record, 'initial_state', initial['step'] == 0 and scene.initial['seed'] == SEED + index
                  and scene.initial['initial_state_id'] == index)
            if options.preview:
                turn(tools, record, 'preview', instruction)
                invoke(tools, record, 'observe_scene')
                check_read(scene, initial, 'observe')
                preview = invoke(tools, record, 'preview_wam', dict(
                    instruction=instruction, evidence='脚本对照预览同一回合。'))
                view = check_read(scene, initial, 'preview')
                check(record, 'preview_images', len(preview.images) == 2)
                summary['preview_model_load_s'] = view.get('load_s')
            turn(tools, record, 'execute', instruction)
            invoke(tools, record, 'observe_scene')
            check_read(scene, initial, 'observe')
            result = invoke(tools, record, 'execute_wam', dict(
                instruction=instruction, evidence='复用 09E 黑碗场景和工具实参的脚本对照。'))
            report = read(report_path)
            check_manager(report, controller)
            execution = report['execution']
            check(record, 'policy_inputs', read(out / 'first-policy.json')['seed'] == SEED + index
                  and report['task'] == instruction and report['budget'] == BUDGET)
            snapshots = scene.results[-1]
            check(record, 'physics_steps', snapshots['after']['physics_steps'] == 25 * report['steps']
                  and snapshots['after']['arm_calls'] == report['steps'])
            check(record, 'execution_feedback', not execution['unknown'] and
                  execution['calls'] == execution['completed'] == report['steps'] == result.data['steps']
                  and report['success'] == result.data['success'])
            summary.update(status=report['status'], success=report['success'], tool=result.data)
        if scene.proc.returncode:
            raise subprocess.CalledProcessError(scene.proc.returncode, scene.proc.args)
    except BaseException as exc:
        summary.update(status='error', error=repr(exc))
        raise
    finally:
        if report_path.exists():
            report = read(report_path)
            waits = report.get('waits_s', [])
            summary.update(model_load_s=report.get('load_s'), model_reused=report.get('reused_model'),
                           simulation_s=report.get('simulation_s'), episode_wall_s=report.get('wall_s'),
                           steps=report['steps'], execution=report.get('execution'),
                           waits_count=len(waits), waits_s=sum(waits),
                           initial_wait_s=report.get('initial_wait_s'),
                           pacing_sleep_s=report.get('pacing_sleep_s'),
                           inferences=len(report['events']))
        if (out / 'steps.jsonl').exists():
            rows = [json.loads(line) for line in (out / 'steps.jsonl').read_text().splitlines()]
            summary.update(execution_measured_count=len(rows),
                           execution_s=sum(row['execution_s'] for row in rows),
                           physics_steps=sum(row['physics_steps'] for row in rows))
        summary.update(total_wall_s=monotonic() - started, checks=record['checks'])
        scene.save(dict(record, summary=summary))
        save(out / 'summary.json', summary)
        print('RESULT', summary['status'], 'steps', summary.get('steps'),
              'execution_s', summary.get('execution_s'), out / 'summary.json', flush=True)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('route', choices=ROUTES)
    parser.add_argument('initial_state', type=int, choices=(0, 1, 5))
    parser.add_argument('--preview', action='store_true')
    parser.add_argument('--worker', action='store_true', help=SUPPRESS)
    args = parser.parse_args()
    if args.worker:
        worker(args.output, ROUTES[args.route], args.initial_state)
    else:
        out = args.output.resolve() / f'{args.route}-{args.initial_state:02d}'
        out.mkdir(parents=True)
        print('OUTPUT', out, flush=True)
        launch(args, out)


if __name__ == '__main__':
    main()

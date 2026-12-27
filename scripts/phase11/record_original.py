"""Optional read-only taps on the original LIBERO path. No policy or simulation loop here."""

from contextlib import contextmanager, ExitStack
from importlib.metadata import version
import platform
from unittest.mock import patch

import numpy as np

from scripts.phase06.run import digest


@contextmanager
def record_setup():
    """The lazy environment can reset twice before installing the requested state."""
    from lerobot.sim.integrations.libero import OffScreenRenderEnv

    events = []

    def tap(method, original):
        def call(inner, *args, **kwargs):
            result = original(inner, *args, **kwargs)
            row = dict(method=method, time_s=float(inner.sim.data.time))
            if method == 'set_init_state':
                row['initial_sha256'] = digest(args[0])
            if method == 'step':
                row['settle_action'] = list(args[0])
            events.append(row)
            return result

        return call

    with ExitStack() as stack:
        for name in ('reset', 'seed', 'set_init_state', 'step'):
            stack.enter_context(
                patch.object(OffScreenRenderEnv, name, tap(name, getattr(OffScreenRenderEnv, name)))
            )
        yield events


def record_execution(stack, runner, env, probe, initialization):
    """Snapshots are taken from the same env, with no forward, reset, render or extra step."""
    sim, robot = probe.sim, probe.robot
    osc = robot.controller
    site = sim.model.site_name2id(probe.eef_site)
    steps, blocks = [], []
    ticks = 0

    def pose():
        data = sim.data
        return dict(
            sim_time_s=float(data.time),
            eef_world_m=data.site_xpos[site].tolist(),
            eef_world_rotation=data.site_xmat[site].reshape(3, 3).tolist(),
            arm_qpos_rad=data.qpos[robot._ref_joint_pos_indexes].tolist(),
            gripper_qpos_m=data.qpos[robot._ref_gripper_joint_pos_indexes].tolist(),
            bowl_world_m=data.body_xpos[probe.bowl_id].tolist(),
            plate_world_m=data.body_xpos[probe.plate_id].tolist(),
        )

    normalizer = runner.model.normalizer
    unnormalize = normalizer.unnormalize
    take = runner.runtime.take_action
    scale = osc.scale_action
    compute = osc.run_controller
    low, high = robot.torque_limits
    advance = sim.step
    step = env.step

    def decode(x, key):
        out = unnormalize(x, key)
        if key == 'actions':
            # CPU output, before the author binarizes the final column in place.
            blocks.append(dict(normalized=x.tolist(), unnormalized=out.tolist()))
        return out

    def pop(index):
        command = take(index)
        steps.append(dict(step=index + 1, submitted=command.tolist()))
        return command

    def scale_action(action):
        result = scale(action)
        steps[-1].update(
            arm_input=action.tolist(),
            scaled_delta=result.tolist(),
            reference_world_m=osc.ee_pos.tolist(),
            reference_rotation=osc.ee_ori_mat.tolist(),
        )
        return result

    def torque():
        value = compute()
        steps[-1]['saturated_ticks'] += int(np.any((value < low) | (value > high)))
        return value

    def physics(*args, **kwargs):
        nonlocal ticks
        result = advance(*args, **kwargs)
        ticks += 1
        return result

    def receive(action):
        row = steps[-1]
        row['saturated_ticks'] = 0
        row['env_input'] = action.tolist()
        before = ticks
        result = step(action)
        _, reward, terminated, truncated, info = result
        row.update(
            after=pose(),
            goal_world_m=osc.goal_pos.tolist(),
            goal_rotation=osc.goal_ori.tolist(),
            physics_steps=ticks - before,
            is_success=bool(info['is_success']),
            reward=float(reward),
            terminated=bool(terminated),
            truncated=bool(truncated),
        )
        return result

    for obj, name, observer in (
        (normalizer, 'unnormalize', decode),
        (runner.runtime, 'take_action', pop),
        (osc, 'scale_action', scale_action),
        (osc, 'run_controller', torque),
        (sim, 'step', physics),
        (env, 'step', receive),
    ):
        stack.enter_context(patch.object(obj, name, observer))
    return dict(
        versions={name: version(name) for name in ('lerobot', 'hf-libero', 'robosuite', 'mujoco', 'torch')},
        python=platform.python_version(),
        initialization=initialization,
        initial=pose(),
        robot=type(robot).__name__,
        gripper=type(robot.gripper).__name__,
        eef_site=probe.eef_site,
        domain=type(probe.domain).__name__,
        goal=list(probe.goal),
        hard_reset=env.hard_reset,
        cameras=env.camera_name_mapping,
        control_dt_s=float(probe.domain.control_timestep),
        physics_dt_s=float(sim.model.opt.timestep),
        relative=bool(osc.use_delta),
        impedance=osc.impedance_mode,
        limits={
            k: np.asarray(getattr(osc, k)).tolist()
            for k in (
                'input_min',
                'input_max',
                'output_min',
                'output_max',
                'position_limits',
                'orientation_limits',
            )
        },
        blocks=blocks,
        steps=steps,
    )

"""11E.1: three fixed pose commands on the live LIBERO simulation clock."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from robot_policy_demo.arm_execution import ArmExecution
from scripts.phase06 import run
from scripts.phase11.motion import MotionProbe
from scripts.phase11.replay import snapshot
from scripts.phase11c.backend import ManagedArm
from scripts.phase11c.kinematics import pose_error
from scripts.wam.driver import environment

ROUTES = dict(A1='osc', A2='osc', B='kdl-jtc', C='crisp')
STAGES = [('hold', 0., 10), ('translate', .005, 20), ('return', 0., 20)]
# Deterministic reset, FP32 command and a 5 mm excursion. Set before collecting A1.
LIMITS = dict(initial_abs_SI=1e-9, target_m=1e-6, target_rad=1e-5, repeat_mm=.05, finger_mm=.01)
SETTLE = 140


def initial_state(probe, owner):
    data, robot = probe.sim.data, probe.robot
    base, axes = owner.kin._base()
    return dict(**snapshot(probe), base_m=base.tolist(), axes=axes.tolist(),
                q_rad=data.qpos[owner.osc.qpos_index].tolist(),
                dq_rad_s=data.qvel[owner.osc.qvel_index].tolist(),
                gripper_dq_m_s=data.qvel[robot._ref_gripper_joint_vel_indexes].tolist(),
                gripper_input=robot.gripper.current_action.tolist(),
                bowl_R=data.body_xmat[probe.bowl_id].tolist(),
                plate_R=data.body_xmat[probe.plate_id].tolist())


def metrics(trace):
    t, xyz = trace['time_s'], trace['xyz_mm']
    hold, moved, back = [xyz[(t > end - .1 + 1e-9) & (t <= end)].mean(axis=0)
                         for end in (.5, 1.5, 2.5)]
    delta = moved - hold
    rise = xyz[(t >= .5) & (t <= 1.5), 0] - hold[0]
    return dict(target_x_mm=trace['target_mm'][250, 0], dx_mm=delta[0],
                delta_mm=delta.tolist(), lateral_mm=np.linalg.norm(delta[1:]),
                max_angle_deg=max(trace['angle_deg']), return_mm=np.linalg.norm(back),
                hold_mm=np.linalg.norm(hold), hold_xyz_mm=hold.tolist(),
                peak_hold_mm=np.linalg.norm(xyz[t <= .5], axis=1).max(),
                overshoot_mm=max(0., rise.max() - 5), x_50ms_mm=rise[25],
                gripper_max_drift_mm=float(np.abs(trace['gripper_m'] - trace['gripper_m'][0]).max()*1000))


def probe_case(root, name):
    mode = ROUTES[name]
    out = root / name
    out.mkdir()
    log = dict(case=name, mode=mode, limits=LIMITS, stages=STAGES, commands=[])
    run.save_json(out / 'protocol.json', log)
    with ExitStack() as stack:
        env, canonical = environment(run.SUITE, None)
        stack.callback(env.close)
        _, meta = run.prepare_scene(env, canonical, 0, 42)
        probe = MotionProbe(env)
        sim, robot = probe.sim, probe.robot
        sim.forward()
        # The stock reset ends with the fingers still opening. Let the original
        # OSC hold one measured pose before acquiring any of the three backends.
        robot.controller.update(force=True)
        robot.controller.reset_goal()
        with patch.object(robot.controller, 'set_goal', lambda _: None):
            for _ in range(SETTLE):
                _, _, done, cut, info = env.step(np.zeros(7, np.float32))
                assert not (done or cut or info['is_success'])
        sim.forward()
        log.update(extra_settle_frames=SETTLE, start_sha256=run.digest(sim.get_state().flatten()))
        initial_contact = probe.sample()['contact']
        assert not any(initial_contact.values()), initial_contact
        owner = ManagedArm(env, crisp=mode == 'crisp')
        stack.callback(owner.close)
        # Zero angular increment means "retain goal orientation". Clear the reset
        # controller's old goal before acquiring a new lease. No joint writes.
        owner.osc.update(force=True)
        owner.osc.reset_goal()
        session = owner.start(mode)
        arm = ArmExecution(session, epoch=1)
        stack.callback(arm.stop)
        data, site, bridge = sim.data, owner.kin.site, owner.bridge
        initial = initial_state(probe, owner)
        log.update(initial=initial, initial_contact=initial_contact, scene=meta, task=env.task_description,
                   suite=run.SUITE, task_id=env.task_id, state_id=0, seed=42, warmup=env.num_steps_wait,
                   site=probe.eef_site, world_scale=owner.osc.scale_action(np.ones(6)).tolist(),
                   profile=session.jtc_profile, activation=session.activation)
        run.save_json(out / 'initial.json', log)
        ref = initial
        if name != 'A1':
            prior = json.loads((root / 'A1/result.json').read_text())
            ref = prior['initial']
            assert meta['settled_sha256'] == prior['scene']['settled_sha256']
            assert log['start_sha256'] == prior['start_sha256']
            for k, value in ref.items():
                np.testing.assert_allclose(initial[k], value, atol=LIMITS['initial_abs_SI'], rtol=0, err_msg=k)
        p0, r0, base, axes = (np.asarray(ref[k]) for k in ('eef_world_m', 'eef_world_rotation','base_m','axes'))
        assert bridge.ticks == bridge.accepted_targets == 0
        assert np.allclose(log['world_scale'], [.05]*3 + [.5]*3)
        start = float(data.time)
        times, positions, angles, grip, targets, torques, q, dq = [], [], [], [], [], [], [], []
        refs, gripper_ctrl = [], []
        saturation = consecutive = 0
        physics = sim.step
        grip_ids = robot._ref_joint_gripper_actuator_indexes
        arm_ids = robot._ref_joint_actuator_indexes
        log['actuator_ids'] = np.asarray(arm_ids).tolist()
        log['gripper_actuator_ids'] = np.asarray(grip_ids).tolist()
        original_grip = data.ctrl[grip_ids].copy()

        def measure():
            p, r = data.site_xpos[site], data.site_xmat[site].reshape(3, 3)
            t = round(float(data.time) - start, 9)
            times.append(t)
            positions.append(1000 * (axes.T @ (p - p0)))
            angles.append(np.rad2deg(Rotation.from_matrix(r @ r0.T).magnitude()))
            grip.append(data.qpos[robot._ref_gripper_joint_pos_indexes].copy())
            if np.max(np.abs(grip[-1] - grip[0])) * 1000 > LIMITS['finger_mm']:
                raise RuntimeError(f'Gripper still moving at {t}')
            if (not np.isfinite(np.r_[p, r.ravel(), data.qvel, data.ctrl]).all()
                    or np.linalg.norm(p - p0) > .03 or angles[-1] > np.rad2deg(.2)):
                raise RuntimeError(f'Abnormal motion at {t}')
            for contact in data.contact[:data.ncon]:
                if contact.geom1 in probe.arm_geoms or contact.geom2 in probe.arm_geoms:
                    raise RuntimeError(f'Unexpected arm contact at {t}')

        def checked_step():
            # SingleArm.control has already written the limited effort. Measure
            # the current pose after sim.forward(), then advance the original tick.
            nonlocal consecutive, saturation
            measure()
            if bridge.accepted_targets != len(log['commands']):
                raise RuntimeError('A goal was missed or refreshed during a hold')
            cmd = log['commands'][-1]
            if mode == 'kdl-jtc':
                row = session.rows[-1]
                p, r = np.array(row['goal_m']), np.array(row['goal_rotation'])
                reference = session.ticks[-1][3]
                refs.append(reference.copy())
                np.testing.assert_allclose(session.servo.goal_qpos, reference, atol=1e-12, rtol=0)
                if len(refs) - cmd['tick'] >= 25:
                    np.testing.assert_allclose(reference, row['q_goal'], atol=1e-10, rtol=0)
                requested = session.ticks[-1][4]
            elif mode == 'crisp':
                pose = np.asarray(bridge.rows[-1]['pose_base_xyz_xyzw'])
                p, r = base + axes @ pose[:3], axes @ Rotation.from_quat(pose[3:]).as_matrix()
                requested = bridge.samples[-1][-2]
            else:
                p, r = owner.osc.goal_pos, owner.osc.goal_ori
                requested = owner.osc.torques
            actual_target = 1000 * (axes.T @ (p - p0))
            targets.append(actual_target)
            pe, re = pose_error(p, r, target, r0)
            if 'accepted_s' not in cmd:
                cmd.update(accepted_s=times[-1], xyz_mm=actual_target.tolist(), angle_error_rad=re,
                           position_error_m=pe, first_effort_Nm=data.ctrl[arm_ids].tolist())
                if mode == 'kdl-jtc':
                    cmd.update(ik_q_rad=row['q_goal'], ik_error_m=row['ik_error_m'],
                               first_reference_rad=reference.tolist())
                print('COMMAND', cmd, flush=True)
            if pe > LIMITS['target_m'] or re > LIMITS['target_rad']:
                raise RuntimeError(f'Wrong target: {pe} m, {re} rad')
            applied = data.ctrl[arm_ids].copy()
            limited = np.clip(requested, *robot.torque_limits)
            if not np.array_equal(applied, limited) or not np.array_equal(data.ctrl[grip_ids], original_grip):
                raise RuntimeError('Unexpected arm or finger actuator write')
            clipped = not np.array_equal(requested, limited)
            saturation += int(clipped)
            consecutive = consecutive + 1 if clipped else 0
            if consecutive >= 25:
                raise RuntimeError('Sustained torque saturation')
            torques.append(applied)
            gripper_ctrl.append(data.ctrl[grip_ids].copy())
            q.append(data.qpos[owner.osc.qpos_index].copy())
            dq.append(data.qvel[owner.osc.qvel_index].copy())
            physics()

        try:
            with patch.object(sim, 'step', checked_step):
                for stage, offset, frames in STAGES:
                    sim.forward()
                    target = p0 + axes[:, 0] * offset
                    rotation = r0 @ data.site_xmat[site].reshape(3, 3).T
                    action = np.r_[target - data.site_xpos[site], Rotation.from_matrix(rotation).as_rotvec()]
                    action = np.r_[action / log['world_scale'], 0.].astype(np.float32)
                    assert np.max(np.abs(action)) < 1
                    log['commands'].append(dict(stage=stage, tick=bridge.ticks,
                        submitted_s=round(float(data.time)-start, 9), action=action.tolist()))
                    _, _, done, cut, info = arm.execute_step(action, epoch=1, step=arm.completed)
                    assert not (done or cut or info['is_success'])
                    # Diagnostic dwell only. Keep the same environment clock and
                    # constraint checks, skip the outer action-to-goal refresh.
                    with patch.object(session, 'set_goal', lambda _: None):
                        for _ in range(frames - 1):
                            _, _, done, cut, info = env.step(np.zeros(7, np.float32))
                            assert not (done or cut or info['is_success'])
                    assert len(torques) == bridge.ticks == log['commands'][-1]['tick'] + frames * 25
                    if mode == 'kdl-jtc':
                        log['commands'][-1]['last_reference_rad'] = refs[-1].tolist()
            sim.forward()
            measure()
            targets.append(targets[-1])
            np.testing.assert_allclose(times, np.arange(1251)*.002, atol=1e-9, rtol=0)
            assert arm.completed == bridge.accepted_targets == 3
        except BaseException as error:
            log['error'] = repr(error)
            raise
        finally:
            arm.stop()
            log.update(manager=session.diagnostics(), saturation_ticks=saturation, writes=len(torques))
            trace = dict(time_s=np.array(times), xyz_mm=np.array(positions), target_mm=np.array(targets),
                         angle_deg=np.array(angles), gripper_m=np.array(grip), torque_Nm=np.array(torques),
                         gripper_ctrl=np.array(gripper_ctrl), q_rad=np.array(q), dq_rad_s=np.array(dq))
            if refs:
                trace['reference_rad'] = np.asarray(refs)
            np.savez_compressed(out / ('partial.npz' if 'error' in log else 'trace.npz'), **trace)
            run.save_json(out / 'result.json', log)
        log['metrics'] = metrics(trace)
        if name == 'A2':
            with np.load(root / 'A1/trace.npz') as first:
                diff = np.linalg.norm(first['xyz_mm'] - trace['xyz_mm'], axis=1)
            log['repeat_peak_mm'] = float(max(diff))
            assert log['repeat_peak_mm'] <= LIMITS['repeat_mm']
        run.save_json(out / 'result.json', log)
        print('RESULT', name, log['metrics'], flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('case', choices=ROUTES)
    args = parser.parse_args()
    probe_case(args.directory, args.case)

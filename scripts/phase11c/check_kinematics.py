"""Replay the recorded 11B.1 effort-control episode and check the sidecar KDL path."""
import json
from pathlib import Path
import platform
from unittest.mock import patch

import mujoco
import numpy as np

from scripts.phase06 import run
from scripts.phase11.motion import MotionProbe
from scripts.phase11c.kinematics import (
    Kinematics,
    POSITION_TOLERANCE_M,
    ROTATION_TOLERANCE_RAD,
    osc_target,
    pose_error,
    reorder,
)
from scripts.wam import driver


BASELINE = Path('artifacts/phase11b/original-M62SZei6/trial/S-00-0-00/S/00')
OUTPUT = Path('artifacts/phase11c')


def site_pose(kin):
    data = kin.robot.sim.data
    return data.site_xpos[kin.site].copy(), data.site_xmat[kin.site].reshape(3, 3).copy()


def ik_case(kin, q, p, rotation):
    target = kin.ik(q, p, rotation)
    pe, re = pose_error(*kin.fk(target), p, rotation)
    return dict(q_start_rad=q.tolist(), goal_world_m=p.tolist(), goal_world_rotation=rotation.tolist(),
                q_target_rad=target.tolist(), position_error_m=pe, orientation_error_deg=float(np.rad2deg(re)),
                max_joint_change_rad=float(np.max(np.abs(target - q))))


def accepted_error(result):
    assert result[0] <= POSITION_TOLERANCE_M, result
    assert result[1] <= ROTATION_TOLERANCE_RAD, result
    return dict(position_error_m=result[0], orientation_error_deg=float(np.rad2deg(result[1])))


def actuator(sim, index):
    model = sim.model._model
    metadata = dict(
        name=sim.model.actuator_id2name(index),
        transmission=str(mujoco.mjtTrn(model.actuator_trntype[index])),
        gain_type=str(mujoco.mjtGain(model.actuator_gaintype[index])),
        bias_type=str(mujoco.mjtBias(model.actuator_biastype[index])),
        dynamics=str(mujoco.mjtDyn(model.actuator_dyntype[index])),
        gear=model.actuator_gear[index].tolist(),
        gain_parameters=model.actuator_gainprm[index, :3].tolist(),
        bias_parameters=model.actuator_biasprm[index, :3].tolist(),
        ctrl_range=model.actuator_ctrlrange[index].tolist(),
        ctrl_limited=bool(model.actuator_ctrllimited[index]),
    )
    if model.actuator_trntype[index] == mujoco.mjtTrn.mjTRN_JOINT:
        metadata['joint'] = sim.model.joint_id2name(int(model.actuator_trnid[index, 0]))
    return metadata


def geometry(probe, kin):
    robot = probe.robot
    sim = probe.sim
    base_p, base_r = kin._base()
    p, rotation = site_pose(kin)
    flange_id = sim.model.body_name2id(robot.robot_model.eef_name)
    flange_p = sim.data.body_xpos[flange_id]
    flange_r = sim.data.body_xmat[flange_id].reshape(3, 3)
    return dict(
        architecture=platform.machine(),
        robot=type(robot.robot_model).__name__, root_body=robot.robot_model.root_body,
        joint_names=list(kin.names), qpos_indices=kin.qpos_indices.tolist(),
        qpos0_rad=kin.qzero.tolist(), lower_rad=kin.lower.tolist(), upper_rad=kin.upper.tolist(),
        base_world_m=base_p.tolist(), base_world_rotation=base_r.tolist(),
        flange_body=robot.robot_model.eef_name, end_effector_site=robot.controller.eef_name,
        flange_to_site_m=(flange_r.T @ (p - flange_p)).tolist(),
        flange_to_site_rotation=(flange_r.T @ rotation).tolist(),
        gripper_joints=list(robot.gripper.joints), gripper=type(robot.gripper).__name__,
        gripper_format_action_rule='clip(current_action + sign(policy_action) * speed * [-1,+1], -1, +1)',
        gripper_speed=robot.gripper.speed,
        arm_actuators=[actuator(sim, i) for i in robot._ref_joint_actuator_indexes],
        gripper_actuators=[actuator(sim, i) for i in robot._ref_joint_gripper_actuator_indexes],
        policy_hz=1 / probe.domain.control_timestep, physics_step_s=sim.model.opt.timestep,
        physics_steps_per_policy=int(probe.domain.control_timestep / probe.domain.model_timestep),
        # The installed original path runs both the OSC torque calculation and gripper
        # formatting per simulation substep while setting the arm goal only once.
        original_torque_update_hz=1 / probe.domain.model_timestep,
        original_gripper_update_hz=1 / probe.domain.model_timestep,
    )


def replay(env, probe, kin, baseline, actions):
    sim, controller = probe.sim, probe.robot.controller
    original = baseline['original_path']
    state0 = probe.sample()
    assert not any(state0['contact'].values()), state0
    sim.forward()
    q = sim.data.qpos[kin.qpos_indices].copy()
    assert min(np.min(q - kin.lower), np.min(kin.upper - q)) > 0.1
    p, rotation = site_pose(kin)
    axis_world = kin._base()[1][:, 0]
    cases = {
        'hold': ik_case(kin, q, p, rotation),
        '5mm': ik_case(kin, q, p + axis_world * 0.005, rotation),
        'recorded_action': ik_case(kin, q, *osc_target(controller, actions[0])),
    }
    rotated_elbow = q.copy()
    rotated_elbow[3] += 0.9
    failures = {}
    for name, q_seed, bad_target in (
        ('unreachable', q, (p + np.array([10, 0, 0]), rotation)),
        ('nonfinite', q, (np.array([np.nan, 0, 0]), rotation)),
        ('seed_out_of_limits', kin.upper + 0.1, (p, rotation)),
        ('joint_step_too_large', q, kin.fk(rotated_elbow)),
    ):
        try:
            kin.ik(q_seed, *bad_target)
        except ValueError as error:
            failures[name] = str(error)
        else:
            raise AssertionError(f'IK accepted {name}')

    # A zero-rotation action retains the last accepted goal even while the
    # measured orientation differs because the arm is still tracking.
    _, previous = osc_target(controller, actions[0])
    zeros = np.zeros(7)
    p_zero, r_zero = osc_target(controller, zeros, previous_orientation=previous)
    np.testing.assert_array_equal(r_zero, previous)
    np.testing.assert_array_equal(p_zero, p)

    # Deliberately permute the coordinates before mapping by name into KDL order.
    permutation = [6, 0, 2, 5, 3, 1, 4]
    permuted_names = [kin.names[i] for i in permutation]
    recovered = reorder(q[permutation], permuted_names, kin.names)
    np.testing.assert_array_equal(recovered, q)
    accepted_error(pose_error(*kin.fk(recovered), p, rotation))
    (OUTPUT / 'kin-5mm.json').write_text(json.dumps(dict(
        joint_names=list(kin.names), q_start_rad=q.tolist(), q_5mm_rad=cases['5mm']['q_target_rad'],
        direction='base +X', direction_world=axis_world.tolist(), displacement_m=0.005,
        position_error_m=cases['5mm']['position_error_m'],
        orientation_error_deg=cases['5mm']['orientation_error_deg'],
    ), indent=2) + '\n')

    fk = []
    goals = []
    close = baseline['motion_summary']['first_close_step']
    lift = baseline['motion_summary']['first_grasp_step']
    selected = {0: 'initial', close - 1: 'approach', lift: 'lifted'}
    probe_scales = []
    scale = controller.scale_action

    def take_scale(action):
        result = scale(action)
        probe_scales.append((result.copy(), controller.ee_pos.copy(), controller.ee_ori_mat.copy()))
        return result

    for index, (action, row) in enumerate(zip(actions, original['steps'], strict=True)):
        # Robosuite makes this same forward call inside OSC.update before taking its reference.
        sim.forward()
        if index in selected:
            qs = sim.data.qpos[kin.qpos_indices].copy()
            ps, rs = site_pose(kin)
            fk.append(dict(step=index, stage=selected[index], q_rad=qs.tolist(),
                           actual_world_m=ps.tolist(), actual_world_rotation=rs.tolist(),
                           kdl_world_m=kin.fk(qs)[0].tolist(),
                           kdl_world_rotation=kin.fk(qs)[1].tolist(),
                           **accepted_error(pose_error(*kin.fk(qs), ps, rs))))
        target = osc_target(controller, action)
        np.testing.assert_array_equal(action, row['env_input'])
        probe_scales.clear()
        with patch.object(controller, 'scale_action', take_scale):
            _, _, _, _, info = env.step(action)
        assert len(probe_scales) == 1
        scaled, ref_p, ref_r = probe_scales[0]
        np.testing.assert_allclose(scaled, row['scaled_delta'], atol=1e-12, rtol=0)
        converted = accepted_error(pose_error(*target, controller.goal_pos, controller.goal_ori))
        reference = accepted_error(pose_error(ref_p, ref_r,
                                              np.array(row['reference_world_m']), np.array(row['reference_rotation'])))
        recorded = accepted_error(pose_error(controller.goal_pos, controller.goal_ori,
                                             np.array(row['goal_world_m']), np.array(row['goal_rotation'])))
        goals.append(dict(step=index + 1, conversion_error=converted, baseline_reference_error=reference,
                          baseline_goal_error=recorded))
        assert bool(info['is_success']) == row['is_success']
    return dict(
        cases=cases, failures=failures, initial_contact=state0['contact'], reordered_names=permuted_names,
        fk_samples=fk, replay_steps=len(goals), success=bool(info['is_success']),
        first_action=dict(
            normalized=original['blocks'][0]['normalized'][0],
            unnormalized=original['blocks'][0]['unnormalized'][0],
            submitted=original['steps'][0]['submitted'],
            scaled_delta=original['steps'][0]['scaled_delta'],
            reference_world_m=original['steps'][0]['reference_world_m'],
            reference_rotation=original['steps'][0]['reference_rotation'],
            goal_world_m=original['steps'][0]['goal_world_m'],
            goal_rotation=original['steps'][0]['goal_rotation'],
        ),
        goal_checks=goals, new_backend_actuator_writes=0,
    )


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    baseline = json.loads((BASELINE / 'report.json').read_text())
    actions = np.load(BASELINE / 'executed.npy', allow_pickle=False)
    env, canonical = driver.environment(run.SUITE, None)
    try:
        _, meta = run.prepare_scene(env, canonical, 0, 42)
        for field in ('initial_sha256', 'settled_sha256'):
            assert meta[field] == baseline[field], (field, meta[field], baseline[field])
        probe = MotionProbe(env)
        kin = Kinematics(probe.robot)
        (OUTPUT / 'kin-arm.urdf').write_text(kin.urdf + '\n')
        run.save_json(OUTPUT / 'kin-geometry.json', geometry(probe, kin))
        result = replay(env, probe, kin, baseline, actions)
        run.save_json(OUTPUT / 'kin-replay.json', result)
        print(f"{len(result['fk_samples'])} FK samples, {result['replay_steps']} OSC targets, "
              f"replay success={result['success']}, new-backend actuator writes=0")
    finally:
        env.close()


if __name__ == '__main__':
    main()

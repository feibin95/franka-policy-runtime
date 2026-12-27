"""Re-evaluate 11B's issued actions without a policy, scheduler, or extra settle."""
from argparse import ArgumentParser
from copy import copy
from pathlib import Path
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from robot_policy_demo.arm_execution import ArmExecution
from scripts.phase06.run import ROOT, digest, save_json
from scripts.phase11.replay import snapshot, rotation_error
from scripts.phase11c.kinematics import osc_target
from scripts.phase11c.replay_managed import (SCENE, advance, bridge_counts, compare, ended,
                                            load_recording, prepared)

SOURCE = ROOT / 'artifacts/phase11b/original-M62SZei6/trial/S-00-0-00/S/00'
ROUTES = dict(A='osc', B='kdl-jtc', C='crisp')


def frozen_targets(owner, original, actions):
    """All three ManagedSession modes call osc_target before branching to control."""
    rows = []
    fingers = copy(owner.robot.gripper)
    fingers.current_action = fingers.current_action.copy()
    for i, action in enumerate(actions):
        # PandaGripper integrates the command once per physical tick. Work on a copy.
        for _ in range(25):
            fingers.format_action(action[-1:])
        if i + 1 not in (1, 20, 32, 33, 34, 35, 36):
            continue
        source = original[i]
        origin = np.asarray(source['reference_world_m']), np.asarray(source['reference_rotation'])
        old = np.asarray(original[i-1]['goal_rotation']) if i else owner.osc.goal_ori
        p, r = osc_target(owner.osc, action, previous_orientation=old, origin=origin)
        np.testing.assert_allclose(p, source['goal_world_m'], atol=1e-12, rtol=0)
        np.testing.assert_allclose(r, source['goal_rotation'], atol=1e-12, rtol=0)
        scaled = owner.osc.scale_action(action[:6].astype(float))
        np.testing.assert_allclose(scaled, source['scaled_delta'], atol=1e-12, rtol=0)
        rows.append(dict(step=i+1, origin_m=origin[0].tolist(), origin_R=origin[1].tolist(),
                         previous_R=old.tolist(), action=action.tolist(), scaled=scaled.tolist(),
                         clipped=bool(np.any(np.abs(action[:6]) > 1)), p_m=p.tolist(), R=r.tolist(),
                         finger_target=fingers.current_action.tolist()))
    return rows


def replay(path, key, report, actions, recording):
    mode = ROUTES[key[0]]
    path.mkdir()
    with prepared(report, crisp=mode=='crisp') as (_, probe, owner, meta, inputs, physics):
        sim, data = probe.sim, probe.sim.data
        initial = snapshot(probe)
        assert initial == recording['initial']
        assert all(meta[k] == report[k] for k in SCENE)
        arm = ArmExecution(owner.start(mode), epoch=1)
        backend = arm.backend
        rows, contacts = [], []
        result = dict(scene={k: meta[k] for k in SCENE}, initial=initial, mode=mode,
                      source=str(SOURCE), actions_sha256=digest(actions), steps=rows)
        try:
            state = digest(sim.get_state().flatten())
            result['frozen'] = frozen_targets(owner, recording['steps'], actions)
            assert not physics.call_count and not inputs and not owner.bridge.ticks
            assert digest(sim.get_state().flatten()) == state
            probe.sample()
            t0 = data.time
            first = {}
            def sample_physics():
                # At this boundary the controller has consumed the goal and written ctrl.
                tick = physics.call_count
                if tick % 25 == 0:
                    assert owner.bridge.accepted_targets == 1 + tick // 25
                    first.update(accepted_step=owner.bridge.accepted_targets,
                                 accepted_s=round(float(data.time-t0), 9), before=snapshot(probe),
                                 first_torque_Nm=data.ctrl[owner.robot._ref_joint_actuator_indexes].tolist())
                if not contacts:
                    for c in data.contact[:data.ncon]:
                        a, b = int(c.geom1), int(c.geom2)
                        if ((a in probe.arm_geoms and b not in probe.robot_geoms) or
                                (b in probe.arm_geoms and a not in probe.robot_geoms)):
                            contacts.append(dict(tick=tick, step=tick//25+1, time_s=round(float(data.time-t0), 9),
                                                 geoms=[sim.model.geom_id2name(i) for i in (a,b)]))
                            break
                physics()

            with patch.object(sim, 'step', sample_physics):
                for action in actions:
                    row = advance(arm, action, probe, inputs, physics)
                    assert row['physics_steps'] == 25 and row['step'] == first['accepted_step']
                    assert first['accepted_s'] == round((row['step']-1)*.05, 9)
                    assert row['env_input'] == action.tolist()
                    if mode == 'osc':
                        p, r = owner.osc.goal_pos, owner.osc.goal_ori
                    elif mode == 'kdl-jtc':
                        j = backend.rows[-1]
                        p, r = np.asarray(j['goal_m']), np.asarray(j['goal_rotation'])
                        np.testing.assert_allclose(j['q_goal'], j['reference'], atol=1e-12, rtol=0)
                        row.update(ik_error_m=j['ik_error_m'], ik_q_rad=j['q_goal'])
                    else:
                        cmd = owner.bridge.rows[-1]
                        base, axes = owner.kin._base()
                        pose = np.asarray(cmd['pose_base_xyz_xyzw'])
                        p = base + axes @ pose[:3]
                        r = axes @ Rotation.from_quat(pose[3:]).as_matrix()
                        np.testing.assert_allclose(p, cmd['goal_world_m'], atol=1e-12, rtol=0)
                        # Compare rotations, not every entry of the slightly non-orthogonal
                        # robosuite matrix before CRISP converts it to a unit quaternion.
                        raw_R = np.asarray(cmd['goal_world_rotation'])
                        row['projection_max_entry'] = float(abs(r - raw_R).max())
                        row['projection_rad'] = float((Rotation.from_matrix(r) *
                                                       Rotation.from_matrix(raw_R).inv()).magnitude())
                        assert row['projection_rad'] < 1e-12
                    row.update(**first, goal_m=p.tolist(), goal_R=r.tolist(), motion=probe.sample(action),
                               finger_target=owner.robot.gripper.current_action.tolist())
                    rows.append(row)
                    if ended(row):
                        break
        finally:
            arm.stop()
            result.update(attempts=arm.attempts, completed=arm.completed, env_calls=len(inputs),
                          physics_steps=physics.call_count, bridge=bridge_counts(owner),
                          contact=contacts[0] if contacts else None, manager=backend.diagnostics())
            save_json(path / 'replay.json', result)
        assert len(rows)==len(inputs)==arm.completed==arm.attempts==owner.bridge.accepted_targets
        assert physics.call_count == owner.bridge.ticks == 25 * len(rows)
        if mode == 'osc':
            check=compare(recording,result)
            save_json(path/'original-check.json',check)
            assert check['identical'], check
        print(key, len(rows), 'success', rows[-1]['is_success'], 'contact', result['contact'], flush=True)
        return result


def gap(a, b):
    return float(np.linalg.norm(np.subtract(a, b)) * 1000)


def differences(a, b):
    values = []
    for x,y in zip(a['steps'],b['steps']):
        for k in ('step','accepted_s','env_input','finger_target'):
            assert x[k] == y[k], (x['step'],k)
        values.append(dict(step=x['step'], target_mm=gap(x['goal_m'],y['goal_m']),
                           eef_mm=gap(x['after']['eef_world_m'], y['after']['eef_world_m']),
                           rotation_deg=float(np.rad2deg(rotation_error(x['after']['eef_world_rotation'],
                                                                       y['after']['eef_world_rotation']))),
                           gripper_mm=gap(x['after']['gripper_qpos_m'],y['after']['gripper_qpos_m'])))
    return values


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    root = args.output
    root.mkdir(parents=True)
    report, actions, recording = load_recording('osc', SOURCE)
    assert report['backend']=='smolwam' and report['steps']==len(actions)
    assert all(x['submitted']==x['env_input'] for x in recording['steps'])
    results = {}
    for key in ('A1','A2','B1','C1','B2','C2'):
        result = replay(root/key, key, report, actions, recording)
        results[key]=result
        assert result['frozen'] == results['A1']['frozen']
    noise = max(x['eef_mm'] for x in differences(results['A1'],results['A2']))
    summary = dict(source=str(SOURCE), repeat_mm=noise, fixed_target_steps=[
        x['step'] for x in results['A1']['frozen']], runs={}, first_difference={})
    for k,r in results.items():
        last = r['steps'][-1]
        summary['runs'][k]=dict(steps=last['step'],success=last['is_success'],
            reason='environment' if ended(last) else 'end_of_recording',contact=r['contact'])
    for k in ('B','C'):
        one, two = results[k+'1'],results[k+'2']
        repeat = compare(one,two)
        diffs = differences(results['A1'],one)
        save_json(root/f'A-{k}.json',dict(repeat=repeat,steps=diffs))
        assert repeat['identical'], repeat
        first = next(d for d in diffs if d['eef_mm']>max(noise,1e-6))
        assert all(r['contact'] is None or first['step'] < r['contact']['step']
                   for r in (one,two,results['A1']))
        summary['first_difference'][k] = first
    save_json(root/'summary.json',summary)
    print('REPLAY VERIFIED',summary['first_difference'])


if __name__=='__main__':
    main()

"""Run a no-contact translation, gripper and reset check before testing the policy."""
from contextlib import ExitStack
from pathlib import Path
from tempfile import mkdtemp
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from robot_policy_demo.arm_execution import ArmExecution
from scripts.phase06 import run
from scripts.phase11.motion import MotionProbe
from scripts.phase11c.backend import ManagedArm
from scripts.phase11c.kinematics import pose_error
from scripts.wam import driver


def main():
    base = Path('artifacts/phase11c')
    out = Path(mkdtemp(prefix='diagnose-', dir=base))
    print('OUTPUT', out, flush=True)
    inputs = np.load('artifacts/phase11b/original-M62SZei6/trial/S-00-0-00/S/00/executed.npy')
    with ExitStack() as stack:
        env, canonical = driver.environment(run.SUITE, None)
        stack.callback(env.close)
        _, meta = run.prepare_scene(env, canonical, 0, 42)
        probe = MotionProbe(env)
        owner = ManagedArm(env)
        stack.callback(owner.close)
        backend = owner.start('kdl-jtc')
        arm = ArmExecution(backend, epoch=1)
        stack.callback(arm.stop)
        site = backend.kin.site
        data = probe.sim.data
        p0 = data.site_xpos[site].copy()
        r0 = data.site_xmat[site].reshape(3, 3).copy()
        assert not any(probe.sample()['contact'].values())
        stages = {}
        video = run.Video(out / 'episode.mp4', size=256)
        stack.callback(video.close)
        with patch.object(owner.osc, 'run_controller', side_effect=AssertionError('OSC active')) as osc, \
             patch.object(probe.sim, 'step', wraps=probe.sim.step) as physics:
            for stage, count, offset, grip in (
                ('hold', 6, 0, -1), ('translate', 24, .005, -1),
                ('return', 24, 0, -1), ('close', 8, 0, 1),
                ('open', 8, 0, -1), ('recorded_prefix', 5, 0, -1),
            ):
                for i in range(count):
                    # Re-express one fixed world goal at 20 Hz; no qpos writes.
                    if stage == 'recorded_prefix':
                        action = inputs[i]
                    else:
                        probe.sim.forward()
                        xyz = p0 + np.array([offset, 0, 0]) - data.site_xpos[site]
                        rotation = r0 @ data.site_xmat[site].reshape(3, 3).T
                        action = np.r_[xyz / .05, Rotation.from_matrix(rotation).as_rotvec() / .5, grip]
                    raw, _, done, cut, info = arm.execute_step(action, epoch=1, step=arm.completed)
                    assert not (done or cut or info['is_success'])
                    video.write(canonical(raw))
                    row = backend.rows[-1]
                    probe.sample(action)
                    row.update(stage=stage, bowl_m=data.body_xpos[probe.bowl_id].tolist())
                    assert physics.call_count == backend.bridge.ticks == 25 * arm.completed
                pe, re = pose_error(data.site_xpos[site], data.site_xmat[site].reshape(3, 3),
                                    p0 + np.array([offset, 0, 0]), r0)
                stages[stage] = dict(step=arm.completed, sim_s=float(data.time),
                    delta_mm=((data.site_xpos[site] - p0) * 1000).tolist(),
                    goal_error_mm=pe * 1000 if stage != 'recorded_prefix' else None,
                    attitude_error_deg=float(np.rad2deg(re)), gripper_m=row['gripper_m'],
                    arm_contact=probe.latest['contact']['arm_environment'])
                print(stage, stages[stage])
            assert osc.call_count == 0
        backend.save(out)
        arm.stop()
        owner.close()
        _, second = run.prepare_scene(env, canonical, 0, 42)
        assert meta['settled_sha256'] == second['settled_sha256']
        fresh = ManagedArm(env)
        stack.callback(fresh.close)
        new = ArmExecution(fresh.start('kdl-jtc'), epoch=2)
        stack.callback(new.stop)
        for session in (arm, new):
            try:
                session.execute_step(inputs[0], epoch=1, step=session.completed)
            except RuntimeError:
                pass
            else:
                raise AssertionError('stale action accepted')
        assert new.backend.bridge.ticks == 0
        new.execute_step(np.r_[np.zeros(6), -1], epoch=2, step=0)
        assert new.backend.bridge.accepted_targets == 1
        summary = dict(initial=meta['settled_sha256'], start_m=p0.tolist(), stages=stages,
                       stale_rejected=True, osc_torque_calls=osc.call_count,
                       env_steps=arm.completed, physics_steps=physics.call_count,
                       jtc_updates=backend.bridge.ticks, saturated_ticks=sum(r['saturated_ticks'] for r in backend.rows))
        run.save_json(out / 'summary.json', summary)
        assert stages['translate']['goal_error_mm'] < 1 and stages['return']['goal_error_mm'] < 1
        assert abs(np.diff(stages['close']['gripper_m'])[0]) < abs(np.diff(stages['open']['gripper_m'])[0])
        print('PASS', arm.completed, physics.call_count, backend.bridge.ticks)


if __name__ == '__main__':
    main()

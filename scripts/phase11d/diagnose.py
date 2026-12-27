"""Closed-loop CRISP motion probe. No policy, no joint or object writes."""
from contextlib import ExitStack
from pathlib import Path
from tempfile import mkdtemp
from time import monotonic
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
    base = Path('artifacts/phase11d')
    base.mkdir(parents=True, exist_ok=True)
    out = Path(mkdtemp(prefix='probe-', dir=base))
    print('OUTPUT', out, flush=True)
    with ExitStack() as stack:
        env, canonical = driver.environment(run.SUITE, None)
        stack.callback(env.close)
        _, meta = run.prepare_scene(env, canonical, 0, 42)
        probe = MotionProbe(env)
        owner = ManagedArm(env, crisp=True)
        stack.callback(owner.close)
        arm = ArmExecution(owner.start('crisp'), epoch=1)
        stack.callback(arm.stop)
        sim, data, site = probe.sim, probe.sim.data, owner.kin.site
        sim.forward()
        p0 = data.site_xpos[site].copy()
        r0 = data.site_xmat[site].reshape(3, 3).copy()
        axes = owner.kin._base()[1].copy()
        assert not any(probe.sample()['contact'].values())
        stages = {}
        summary = dict(initial=meta['settled_sha256'], p0=p0.tolist(), stages=stages)
        osc = stack.enter_context(patch.object(owner.osc, 'run_controller', side_effect=AssertionError('OSC active')))
        physics = stack.enter_context(patch.object(sim, 'step', wraps=sim.step))
        video = run.Video(out / 'episode.mp4', size=256)
        stack.callback(video.close)
        start = monotonic()
        try:
            for stage, offset in (('hold', 0.), ('translate', .005), ('return', 0.)):
                target = p0 + axes[:, 0] * offset
                for _ in range(40):
                    sim.forward()
                    delta = target - data.site_xpos[site]
                    dr = Rotation.from_matrix(r0 @ data.site_xmat[site].reshape(3, 3).T).as_rotvec()
                    action = np.r_[delta / .05, dr / .5, -1.]
                    raw, _, done, cut, info = arm.execute_step(action, epoch=1, step=arm.completed)
                    assert not (done or cut or info['is_success'])
                    assert physics.call_count == owner.bridge.ticks == 25 * arm.completed
                    video.write(canonical(raw))
                    sim.forward()
                    p, r = data.site_xpos[site], data.site_xmat[site].reshape(3, 3)
                    pe, re = pose_error(p, r, target, r0)
                    delta_mm = 1000 * (axes.T @ (p - p0))
                    row = owner.bridge.rows[-1]
                    row.update(stage=stage, measured_mm=delta_mm.tolist(), error_mm=pe * 1000,
                               rotation_deg=np.rad2deg(re))
                    if (not np.isfinite(np.r_[p, r.ravel(), data.qvel]).all() or pe > .03
                            or re > .2 or probe.sample(action)['contact']['arm_environment']):
                        raise RuntimeError(f'Unexpected free-space state at {stage} step {arm.completed}')
                batch = owner.bridge.rows[-40:]
                stages[stage] = dict(step=arm.completed, measured_mm=delta_mm.tolist(),
                    error_mm=pe * 1000, rotation_deg=np.rad2deg(re),
                    lateral_mm=float(np.linalg.norm(delta_mm[1:])),
                    max_error_mm=max(x['error_mm'] for x in batch),
                    saturation_ticks=sum(x['saturated_ticks'] for x in batch))
                print(stage, stages[stage], flush=True)
                if stage == 'hold':
                    # Fix the criterion before translating. Never hide >1 mm rest drift.
                    drift = max(x['error_mm'] for x in batch[-10:])
                    summary.update(rest_drift_mm=drift, threshold_mm=max(.25, min(1., 3 * drift)))
                    print('BEFORE_MOVE', summary['threshold_mm'], flush=True)
                    if drift > 1.:
                        raise RuntimeError('Settled drift exceeds 1 mm')
            assert osc.call_count == 0
            assert all(s['error_mm'] <= summary['threshold_mm'] for s in stages.values())
            assert all(s['rotation_deg'] < 1 for s in stages.values())
            assert all(s['saturation_ticks'] == 0 for s in stages.values())
            summary['motion_pass'] = True
        except BaseException as error:
            summary.update(motion_pass=False, error=repr(error))
            raise
        finally:
            elapsed = monotonic() - start
            arm.stop()
            arm.backend.save(out)
            times = np.asarray([(x[0], x[1]) for x in owner.bridge.samples])
            summary.update(executed=arm.completed, physics=physics.call_count, other_controller=osc.call_count,
                           manager=arm.backend.diagnostics(), wall_s=elapsed, sim_s=.05*arm.completed)
            if len(times) > 1:
                periods = np.diff(times, axis=0)
                summary.update(sim_hz=1 / np.mean(periods[:,0]), wall_hz=len(times)/elapsed,
                               max_sim_ms=1000*max(periods[:,0]), max_wall_ms=1000*max(periods[:,1]))
            run.save_json(out / 'result.json', summary)
        # A second lease starts from the current state. Activation and stop never step the scene.
        count = physics.call_count
        new = ArmExecution(owner.start('crisp'), epoch=2)
        try:
            for session in (arm, new):
                try:
                    session.execute_step(action, epoch=1, step=session.completed)
                except RuntimeError:
                    continue
                raise AssertionError('Old session accepted')
            assert physics.call_count == count and not owner.bridge.ticks
            sim.forward()
            restart_pose = data.site_xmat[site].reshape(3, 3).copy()
            new.execute_step(np.r_[np.zeros(6), -1.], epoch=2, step=0)
            np.testing.assert_allclose(owner.bridge.rows[0]['goal_world_rotation'], restart_pose,
                                       atol=1e-12, rtol=0)
            assert owner.bridge.ticks == 25 and owner.bridge.accepted_targets == 1
        finally:
            new.stop()
        summary['restart'] = new.backend.diagnostics()
        run.save_json(out / 'result.json', summary)
        print('PASS', out, flush=True)


if __name__ == '__main__':
    main()

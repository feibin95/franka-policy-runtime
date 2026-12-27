"""Export a MuJoCo fixture and compare it with Pinocchio under its own Python.

Run with the LIBERO Python: python -m scripts.phase11d.test_geometry export
Run with the Pinocchio Python: python -m scripts.phase11d.test_geometry verify
"""

import argparse
import json
from pathlib import Path

import numpy as np


OUTPUT = Path('artifacts/phase11d/geometry')


def export():
    import mujoco

    from scripts.phase06 import run
    from scripts.phase11.motion import MotionProbe
    from scripts.phase11c.kinematics import Kinematics
    from scripts.phase11d.geometry import armature_radial_inertia, inertial_urdf
    from scripts.wam import driver

    env, canonical = driver.environment(run.SUITE, None)
    try:
        _, meta = run.prepare_scene(env, canonical, 0, 42)
        kin = Kinematics(MotionProbe(env).robot)
        sim = kin.robot.sim
        sim.forward()
        model, live = sim.model._model, sim.data._data
        arm_dofs = model.jnt_dofadr[kin.joint_ids]
        armature = armature_radial_inertia(kin)
        finger_ids = [sim.model.joint_name2id(name) for name in kin.robot.gripper.joints]
        full_mass = np.empty((model.nv, model.nv))
        sample = mujoco.MjData(model)

        def sample_at(q, dq):
            sample.qpos[:] = live.qpos
            sample.qpos[kin.qpos_indices] = q
            sample.qvel[arm_dofs] = dq
            mujoco.mj_forward(model, sample)
            mujoco.mj_fullM(model, full_mass, sample.qM)
            base_p = sample.xpos[kin.base_body]
            base_r = sample.xmat[kin.base_body].reshape(3, 3)
            site_p = sample.site_xpos[kin.site]
            site_r = sample.site_xmat[kin.site].reshape(3, 3)
            bias = sample.qfrc_bias[arm_dofs].copy()
            sample.qvel[:] = 0
            mujoco.mj_forward(model, sample)
            gravity = sample.qfrc_bias[arm_dofs].copy()
            jacp = np.zeros((3, model.nv))
            jacr = np.zeros_like(jacp)
            mujoco.mj_jacSite(model, sample, jacp, jacr, kin.site)
            return dict(q_rad=(q - kin.qzero).tolist(), dq_rad_s=dq.tolist(),
                        position_m=(base_r.T @ (site_p - base_p)).tolist(),
                        rotation=(base_r.T @ site_r).tolist(),
                        jacobian=np.r_[base_r.T @ jacp[:, arm_dofs],
                                       base_r.T @ jacr[:, arm_dofs]].tolist(),
                        mass_kg_m2=full_mass[np.ix_(arm_dofs, arm_dofs)].tolist(),
                        gravity_nm=gravity.tolist(), bias_nm=bias.tolist())

        q = live.qpos[kin.qpos_indices].copy()
        dq = live.qvel[arm_dofs].copy()
        p_kdl, r_kdl = kin.fk(q)
        np.testing.assert_allclose(p_kdl, live.site_xpos[kin.site], atol=1e-12, rtol=0)
        np.testing.assert_allclose(r_kdl, live.site_xmat[kin.site].reshape(3, 3), atol=1e-12, rtol=0)
        base_p, base_r = kin._base()
        effort_lower, effort_upper = kin.robot.torque_limits
        fixture = sample_at(q, dq)
        fixture.update(joint_names=list(kin.names), qzero_rad=kin.qzero.tolist(),
                       base_world_m=base_p.tolist(), base_world_rotation=base_r.tolist(),
                       gravity_base_m_s2=(base_r.T @ model.opt.gravity).tolist(),
                       armature_kg_m2=armature.tolist(), settled_sha256=meta['settled_sha256'],
                       effort_lower_nm=effort_lower.tolist(), effort_upper_nm=effort_upper.tolist(),
                       site_name=kin.robot.controller.eef_name,
                       finger_position_m=live.qpos[model.jnt_qposadr[finger_ids]].tolist(),
                       additional_samples=[
                           sample_at(q + np.array([.2, .12, -.17, -.24, .13, .25, -.15]),
                                     np.array([.4, -.31, .23, -.2, .14, -.18, .28])),
                           sample_at(q + np.array([-.27, -.18, .21, .39, -.18, -.24, .15]),
                                     np.array([-.2, .17, -.12, .31, -.34, .27, -.13])),
                       ])
        OUTPUT.mkdir(parents=True, exist_ok=True)
        (OUTPUT / 'arm.urdf').write_text(inertial_urdf(kin) + '\n')
        (OUTPUT / 'initial.json').write_text(json.dumps(fixture, indent=2) + '\n')
        print(OUTPUT)
    finally:
        env.close()


def verify():
    import pinocchio as pin

    fixture = json.loads((OUTPUT / 'initial.json').read_text())
    model = pin.buildModelFromUrdf(str(OUTPUT / 'arm.urdf'))
    assert model.nq == model.nv == 7
    assert list(model.names)[1:] == fixture['joint_names']
    np.testing.assert_array_equal(model.effortLimit, fixture['effort_upper_nm'])
    np.testing.assert_array_equal(-model.effortLimit, fixture['effort_lower_nm'])
    model.gravity.linear = np.asarray(fixture['gravity_base_m_s2'])
    data = model.createData()
    tcp = model.getFrameId('control_point')
    armature = np.diag(fixture['armature_kg_m2'])
    report = []
    for row in [fixture, *fixture['additional_samples']]:
        q, dq = np.asarray(row['q_rad']), np.asarray(row['dq_rad_s'])
        pin.framesForwardKinematics(model, data, q)
        pose = data.oMf[tcp]
        position = pose.translation.copy()
        rotation = pose.rotation.copy()
        jacobian = pin.computeFrameJacobian(model, data, q, tcp, pin.LOCAL_WORLD_ALIGNED)
        rigid_mass = pin.crba(model, data, q).copy()
        gravity = pin.computeGeneralizedGravity(model, data, q).copy()
        bias = pin.nonLinearEffects(model, data, q, dq).copy()
        errors = {
            'position_m': np.linalg.norm(position - row['position_m']),
            'rotation_matrix': np.max(np.abs(rotation - row['rotation'])),
            'jacobian': np.max(np.abs(jacobian - row['jacobian'])),
            'mass_with_armature_kg_m2': np.max(np.abs(rigid_mass + armature - row['mass_kg_m2'])),
            'gravity_nm': np.max(np.abs(gravity - row['gravity_nm'])),
            'bias_nm': np.max(np.abs(bias - row['bias_nm'])),
        }
        assert max(errors.values()) < 1e-10, errors
        report.append(dict(errors, mass_rigid_only_kg_m2=float(np.max(np.abs(
            rigid_mass - row['mass_kg_m2'])))))
    result = dict(pinocchio_version=pin.__version__, samples=report)
    (OUTPUT / 'verification.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('export', 'verify'))
    {'export': export, 'verify': verify}[parser.parse_args().mode]()

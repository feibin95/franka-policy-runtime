"""Fixed-base Panda description from the LIBERO MuJoCo model."""

from xml.etree import ElementTree as ET

import mujoco
import numpy as np

from scripts.phase11c.kinematics import _numbers, _rotation


# Nominal Panda speeds from robosuite's bundled panda_description/urdf/panda_arm.urdf.
# MuJoCo does not impose a joint velocity limit here.
PANDA_VELOCITY_LIMITS = (2.175, 2.175, 2.175, 2.175, 2.610, 2.610, 2.610)


def armature_radial_inertia(kin):
    """Return joint-space rotor inertia, which standard URDF cannot encode."""
    model = kin.robot.sim.model._model
    return model.dof_armature[model.jnt_dofadr[kin.joint_ids]].copy()


def _add_inertial(link, model, body):
    if model.body_mass[body] == 0:
        return
    inertia = ET.SubElement(link, 'inertial')
    ET.SubElement(inertia, 'origin', xyz=_numbers(model.body_ipos[body]),
                  rpy=_numbers(_rotation(model.body_iquat[body]).as_euler('xyz')))
    ET.SubElement(inertia, 'mass', value=_numbers([model.body_mass[body]]))
    ixx, iyy, izz = _numbers(model.body_inertia[body]).split()
    ET.SubElement(inertia, 'inertia', ixx=ixx, iyy=iyy, izz=izz, ixy='0', ixz='0', iyz='0')


def _effort_limits(kin, model):
    limits = {}
    for i in kin.robot._ref_joint_actuator_indexes:
        if (model.actuator_trntype[i] != mujoco.mjtTrn.mjTRN_JOINT
                or model.actuator_gaintype[i] != mujoco.mjtGain.mjGAIN_FIXED
                or model.actuator_biastype[i] != mujoco.mjtBias.mjBIAS_NONE
                or model.actuator_dyntype[i] != mujoco.mjtDyn.mjDYN_NONE
                or not model.actuator_ctrllimited[i]):
            raise ValueError('Expected a bounded direct torque actuator for each arm joint')
        torque = model.actuator_gainprm[i, 0] * model.actuator_gear[i, 0]
        if model.actuator_forcelimited[i]:
            force_range = model.actuator_forcerange[i]
        else:
            force_range = (-np.inf, np.inf)
        force = np.clip(model.actuator_gainprm[i, 0] * model.actuator_ctrlrange[i],
                        *force_range)
        joint = int(model.actuator_trnid[i, 0])
        lower, upper = np.sort(force * model.actuator_gear[i, 0])
        if model.jnt_actfrclimited[joint]:
            lower = max(lower, model.jnt_actfrcrange[joint, 0])
            upper = min(upper, model.jnt_actfrcrange[joint, 1])
        if torque == 0 or lower >= 0 or upper <= 0:
            raise ValueError('Expected bidirectional actuator effort')
        limits[joint] = min(-lower, upper)
    return [limits[int(joint)] for joint in kin.joint_ids]


def inertial_urdf(kin):
    """Preserve the KDL chain and attach actual MuJoCo rigid-body inertias.

    The finger joints are held at their measured positions when building the
    description. The mount and other bodies fixed to the stationary base
    do not affect the seven-joint dynamics.
    """
    sim = kin.robot.sim
    model = sim.model._model
    tree = ET.fromstring(kin.urdf)
    links = {link.attrib['name']: link for link in tree.findall('link')}
    bodies = {
        kin.base_body: links['arm_base'],
        **{int(name.removeprefix('mj_body_')): link for name, link in links.items()
           if name.startswith('mj_body_')},
    }
    fingers = {sim.model.joint_name2id(name) for name in kin.robot.gripper.joints}
    # MuJoCo numbers each parent before its children.
    for body in range(kin.base_body + 1, model.nbody):
        parent = int(model.body_parentid[body])
        if body in bodies or parent not in bodies:
            continue
        pos = model.body_pos[body].copy()
        rot = _rotation(model.body_quat[body])
        if model.body_jntnum[body]:
            joint = int(model.body_jntadr[body])
            if (model.body_jntnum[body] != 1 or joint not in fingers
                    or model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_SLIDE):
                raise ValueError('Unexpected moving body outside the KDL chain')
            qpos = int(model.jnt_qposadr[joint])
            displacement = sim.data.qpos[qpos] - model.qpos0[qpos]
            pos += rot.apply(model.jnt_axis[joint] * displacement)
        name = f'mj_body_{body}'
        bodies[body] = ET.SubElement(tree, 'link', name=name)
        joint = ET.SubElement(tree, 'joint', name=f'fixed_{body}', type='fixed')
        ET.SubElement(joint, 'parent', link=bodies[parent].attrib['name'])
        ET.SubElement(joint, 'child', link=name)
        ET.SubElement(joint, 'origin', xyz=_numbers(pos), rpy=_numbers(rot.as_euler('xyz')))

    for body, link in bodies.items():
        _add_inertial(link, model, body)
    for name, effort, velocity in zip(
            kin.names, _effort_limits(kin, model), PANDA_VELOCITY_LIMITS, strict=True):
        limit = tree.find(f"./joint[@name='{name}']/limit")
        limit.set('effort', _numbers([effort]))
        limit.set('velocity', str(velocity))
    ET.indent(tree)
    return ET.tostring(tree, encoding='unicode')

"""Orocos KDL geometry generated from the Franka actually loaded in LIBERO."""
import ctypes
from functools import lru_cache
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


LIBRARY = Path(__file__).resolve().parents[2] / 'artifacts/phase11c/kin-chain.dylib'
POSITION_TOLERANCE_M = 0.001
ROTATION_TOLERANCE_RAD = np.deg2rad(0.5)
MAX_JOINT_STEP_RAD = 0.5


def pose_error(p, rotation, target_p, target_rotation):
    return (float(np.linalg.norm(p - target_p)),
            float(Rotation.from_matrix(rotation @ target_rotation.T).magnitude()))


def reorder(values, source_names, target_names):
    """Reorder named coordinates, rejecting missing and duplicate entries."""
    source_names, target_names = tuple(source_names), tuple(target_names)
    values = np.asarray(values)
    if (values.shape != (len(source_names),) or len(set(source_names)) != len(source_names)
            or len(set(target_names)) != len(target_names) or set(source_names) != set(target_names)):
        raise ValueError('Joint names must identify each coordinate exactly once')
    return values[[source_names.index(name) for name in target_names]]


def osc_target(controller, action, *, previous_orientation=None, origin=None):
    """Match OSC_POSE goal conversion. Caller refreshes sim site transforms first."""
    from robosuite.utils.control_utils import set_goal_orientation, set_goal_position

    action = np.asarray(action)
    if action.shape != (7,) or not np.all(np.isfinite(action)):
        raise ValueError('Expected seven finite LIBERO action values')
    if not (controller.use_delta and controller.use_ori and controller.impedance_mode == 'fixed'):
        raise ValueError('Expected relative fixed-impedance OSC_POSE')
    site = controller.sim.model.site_name2id(controller.eef_name)
    data = controller.sim.data
    delta = controller.scale_action(action[:6])
    # Only a look-ahead tangent uses an estimated pose. A committed command
    # is always relative to the current measured end effector.
    p, r = (data.site_xpos[site], data.site_xmat[site].reshape(3, 3)) if origin is None else origin
    position = set_goal_position(delta[:3], p, controller.position_limits)
    if np.any(delta[3:] != 0):
        orientation = set_goal_orientation(
            delta[3:], r, controller.orientation_limits,
        )
    else:
        orientation = controller.goal_ori if previous_orientation is None else previous_orientation
    return position, orientation.copy()


@lru_cache(maxsize=1)
def _load():
    lib = ctypes.CDLL(str(LIBRARY))
    array = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
    lib.kin_create.argtypes = [ctypes.c_char_p, ctypes.c_char_p]
    lib.kin_create.restype = ctypes.c_void_p
    lib.kin_destroy.argtypes = [ctypes.c_void_p]
    lib.kin_destroy.restype = None
    lib.kin_fk.argtypes = [ctypes.c_void_p, array, array]
    lib.kin_ik.argtypes = [ctypes.c_void_p, array, array, array, array, array]
    lib.kin_fk.restype = lib.kin_ik.restype = ctypes.c_int
    return lib


def _numbers(values):
    return ' '.join(format(float(value), '.17g') for value in values)


def _rotation(quat_wxyz):
    return Rotation.from_quat(np.roll(quat_wxyz, -1))


class Kinematics:
    """World-frame FK and bounded, seeded IK for the live arm's OSC control site."""

    def __init__(self, robot):
        self.robot = robot
        sim = robot.sim
        model = sim.model._model
        self.names = tuple(robot.robot_model.joints)
        if len(self.names) != 7:
            raise ValueError('Expected seven arm joints')
        self.joint_ids = np.array([sim.model.joint_name2id(name) for name in self.names])
        self.qpos_indices = model.jnt_qposadr[self.joint_ids].copy()
        self.qzero = model.qpos0[self.qpos_indices].copy()
        self.lower, self.upper = model.jnt_range[self.joint_ids].T.copy()
        self.site = sim.model.site_name2id(robot.controller.eef_name)
        self.base_body = sim.model.body_name2id(robot.robot_model.root_body)
        self.urdf = self._urdf(model)
        self._lib = _load()
        expected = ''.join(f'{name}\n' for name in self.names)
        self._chain = self._lib.kin_create(self.urdf.encode(), expected.encode())
        if not self._chain:
            raise ValueError('kdl_parser could not load the expected seven-joint arm chain')

    def __del__(self):
        if getattr(self, '_chain', None):
            self._lib.kin_destroy(self._chain)

    def _urdf(self, model):
        urdf = ET.Element('robot', name='libero_franka_kinematics')
        ET.SubElement(urdf, 'link', name='arm_base')

        def add_joint(name, parent, child, pos, rotation, axis=None, limits=None):
            ET.SubElement(urdf, 'link', name=child)
            joint = ET.SubElement(urdf, 'joint', name=name, type='fixed' if axis is None else 'revolute')
            ET.SubElement(joint, 'parent', link=parent)
            ET.SubElement(joint, 'child', link=child)
            ET.SubElement(joint, 'origin', xyz=_numbers(pos), rpy=_numbers(rotation.as_euler('xyz')))
            if axis is not None:
                ET.SubElement(joint, 'axis', xyz=_numbers(axis))
                ET.SubElement(joint, 'limit', lower=str(limits[0]), upper=str(limits[1]), effort='0', velocity='0')

        body = int(model.site_bodyid[self.site])
        path = []
        while body != self.base_body:
            if body == 0:
                raise ValueError('Control site is outside the arm base subtree')
            path.append(body)
            body = int(model.body_parentid[body])
        if model.body_jntnum[self.base_body]:
            raise ValueError('Expected a stationary arm base')
        parent = 'arm_base'
        for body in reversed(path):
            child = f'mj_body_{body}'
            pos = model.body_pos[body]
            rot = _rotation(model.body_quat[body])
            count = model.body_jntnum[body]
            if count == 0:
                add_joint(f'fixed_{body}', parent, child, pos, rot)
            else:
                joint = int(model.body_jntadr[body])
                if (count != 1 or joint not in self.joint_ids or not model.jnt_limited[joint]
                        or model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_HINGE):
                    raise ValueError('Unexpected moving joint on the arm chain')
                index = list(self.joint_ids).index(joint)
                pivot = model.jnt_pos[joint]
                moving = f'hinge_{body}'
                add_joint(
                    self.names[index], parent, moving, pos + rot.apply(pivot), rot,
                    model.jnt_axis[joint],
                    (self.lower[index] - self.qzero[index], self.upper[index] - self.qzero[index]),
                )
                add_joint(f'offset_{body}', moving, child, -pivot, Rotation.identity())
            parent = child
        add_joint('control_site_offset', parent, 'control_point',
                  model.site_pos[self.site], _rotation(model.site_quat[self.site]))
        return ET.tostring(urdf, encoding='unicode')

    def _base(self):
        data = self.robot.sim.data
        return data.body_xpos[self.base_body], data.body_xmat[self.base_body].reshape(3, 3)

    def _joint_vector(self, q):
        q = np.asarray(q, dtype=np.float64)
        if q.shape != (7,) or not np.all(np.isfinite(q)):
            raise ValueError('Expected seven finite joint positions')
        return q

    def fk(self, q):
        q = self._joint_vector(q)
        pose = np.empty(12)
        if self._lib.kin_fk(self._chain, q - self.qzero, pose) < 0:
            raise ValueError('KDL FK failed')
        base_p, base_r = self._base()
        return base_p + base_r @ pose[:3], base_r @ pose[3:].reshape(3, 3)

    def ik(self, q, p_world, R_world):
        q = self._joint_vector(q)
        if np.any(q < self.lower) or np.any(q > self.upper):
            raise ValueError('IK seed outside joint limits')
        p, rotation = np.asarray(p_world), np.asarray(R_world)
        if (p.shape != (3,) or rotation.shape != (3, 3) or not np.all(np.isfinite(p))
                or not np.all(np.isfinite(rotation))):
            raise ValueError('Expected a finite target position and rotation')
        if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
                or not np.isclose(np.linalg.det(rotation), 1, atol=1e-6)):
            raise ValueError('Invalid target rotation')
        base_p, base_r = self._base()
        pose = np.concatenate((base_r.T @ (p - base_p), (base_r.T @ rotation).ravel()))
        target = np.empty(7)
        result = self._lib.kin_ik(self._chain, q - self.qzero, self.lower - self.qzero,
                                  self.upper - self.qzero, pose, target)
        if result == -101:
            raise ValueError('KDL IK solution near a singularity')
        if result < 0:
            raise ValueError(f'KDL IK failed (status {result})')
        target += self.qzero
        if not np.all(np.isfinite(target)) or np.any(target < self.lower) or np.any(target > self.upper):
            raise ValueError('KDL IK solution non-finite or outside joint limits')
        if np.max(np.abs(target - q)) > MAX_JOINT_STEP_RAD:
            raise ValueError('KDL IK solution exceeds the per-action joint step limit')
        pos_error, rot_error = pose_error(*self.fk(target), p, rotation)
        if pos_error > POSITION_TOLERANCE_M or rot_error > ROTATION_TOLERANCE_RAD:
            raise ValueError('KDL IK solution exceeds the Cartesian tolerances')
        return target

"""Same LIBERO clock. CRISP alone owns seven joint efforts in an isolated ROS process."""
from pathlib import Path
import subprocess
from time import monotonic
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.phase11c.jtc import BridgeProcess
from scripts.phase11c.kinematics import pose_error
from scripts.phase11d.geometry import armature_radial_inertia, inertial_urdf


def describe_effort(urdf, names):
    robot = ET.fromstring(urdf)
    control = ET.SubElement(robot, 'ros2_control', name='libero_effort', type='system')
    ET.SubElement(ET.SubElement(control, 'hardware'), 'plugin').text = 'phase11d/LiberoEffort'
    for name in names:
        joint = ET.SubElement(control, 'joint', name=name)
        ET.SubElement(joint, 'command_interface', name='effort')
        ET.SubElement(joint, 'state_interface', name='position')
        ET.SubElement(joint, 'state_interface', name='velocity')
    return ET.tostring(robot, encoding='unicode').replace('\n', ' ')


class CrispBridge(BridgeProcess):
    """One fresh controller per activation. No simulation clock in the manager."""

    def __init__(self, kin):
        self.kin = kin
        self.robot = kin.robot
        self.sim = self.robot.sim
        self.velocity_indices = self.robot.controller.qvel_index
        self.ticks = self.accepted_targets = 0
        self.mode = 'off'
        self._child = None

    def close(self):
        if self._child is not None:
            super().close()

    def switch(self, mode, time_s, q, dq):
        extra = {}
        if mode == 'crisp' and self.mode == 'off':
            if np.any(self.kin.qzero):
                raise ValueError('Expected a zero-offset LIBERO Panda')
            self.rows, self.samples = [], []
            self.saturated = 0
            self.ticks = self.accepted_targets = 0
            self.urdf = describe_effort(inertial_urdf(self.kin), self.kin.names)
            self._child = subprocess.Popen(
                [str(Path(__file__).with_name('bridge') / 'run.sh')],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
            )
            self.pid = self._child.pid
            try:
                self._send([self.urdf])
                self.armature = armature_radial_inertia(self.kin)
                self._send((*self._joints(q), *self._joints(dq), *self._joints(self.armature)))
                # The bridge checks the actual active controller, seven claims,
                # OSC parameters and the only target publisher before READY.
                if self._receive(timeout=60) != ["READY"]:
                    raise RuntimeError('CRISP did not activate')
            except BaseException:
                self.close()
                raise
            claimed = 7
        elif mode == 'off' and self.mode == 'crisp':
            try:
                self._send(['STOP'])
                reply = self._receive()
                if reply != ['STOPPED', str(self.ticks), str(self.ticks), '0']:
                    raise RuntimeError(f'Unexpected CRISP release {reply}')
                extra['osc_updates'] = int(reply[2])
                claimed = int(reply[3])
            finally:
                self.close()
        else:
            raise RuntimeError('Choose CRISP or the OSC/JTC manager before starting a scene')
        self.mode = mode
        return dict(request=mode, mode=mode, accepted=True, sim_s=time_s,
                    active_count=int(mode == 'crisp'), claimed_interfaces=claimed,
                    tick=self.ticks, accepted_total=self.accepted_targets, **extra)

    def effort(self, goal):
        """Read q/dq, publish at most one absolute pose, then consume exactly one effort sample."""
        time = monotonic()
        data = self.sim.data
        stamp = round(float(data.time) * 1e9)
        q = data.qpos[self.kin.qpos_indices]
        dq = data.qvel[self.velocity_indices]
        pose = ()
        if goal is not None:
            base, axes = self.kin._base()
            rotation = axes.T @ goal[3:].reshape(3, 3)
            pose = np.r_[axes.T @ (goal[:3] - base), Rotation.from_matrix(rotation).as_quat()]
            self.rows.append(dict(step=len(self.rows) + 1, goal_world_m=goal[:3].tolist(),
                                  goal_world_rotation=goal[3:].reshape(3, 3).tolist(),
                                  pose_base_xyz_xyzw=pose.tolist(), saturated_ticks=0))
        self._send((stamp, int(goal is not None), *self._joints(q), *self._joints(dq), *pose))
        reply = self._receive()
        accepted = self.accepted_targets + int(goal is not None)
        if len(reply) != 10 or reply[:3] != ['TICK', str(stamp), str(accepted)]:
            raise RuntimeError(f'Invalid CRISP tick {reply}')
        tau = self._joints(reply[3:])
        self.ticks += 1
        self.accepted_targets = accepted
        low, high = self.robot.torque_limits
        clipped = bool(np.any((tau < low) | (tau > high)))
        self.saturated = self.saturated + 1 if clipped else 0
        self.rows[-1]['saturated_ticks'] += int(clipped)
        self.samples.append((data.time, time, q.copy(), dq.copy(), tau, np.clip(tau, low, high)))
        if self.saturated >= 25:
            raise RuntimeError('CRISP exceeded actuator limits for a full policy interval')
        # SingleArm.control clamps this command at the existing MuJoCo limits.
        return tau

    def record_step(self, action):
        data = self.sim.data
        p = data.site_xpos[self.kin.site]
        r = data.site_xmat[self.kin.site].reshape(3, 3)
        row = self.rows[-1]
        applied = data.ctrl[self.robot._ref_joint_actuator_indexes]
        if not np.array_equal(applied, self.samples[-1][-1]):
            raise RuntimeError('Applied actuator command differs from the limited CRISP effort')
        pe, re = pose_error(p, r, np.asarray(row['goal_world_m']), np.asarray(row['goal_world_rotation']))
        row.update(end_s=float(data.time), action=action.tolist(), eef_m=p.tolist(),
                   eef_rotation=r.tolist(), tracking_m=pe, tracking_rad=re,
                   gripper_m=data.qpos[self.robot._ref_gripper_joint_pos_indexes].tolist())

    def save(self, out):
        from scripts.phase06.run import save_json
        out.mkdir(exist_ok=True, parents=True)
        (out / 'crisp.urdf').write_text(self.urdf)
        save_json(out / 'crisp_steps.json', dict(joints=self.kin.names, ticks=self.ticks,
                  accepted=self.accepted_targets, armature_kg_m2=self.armature.tolist(), steps=self.rows))
        if self.samples:
            t, wall, q, dq, tau, sent = zip(*self.samples)
            np.savez_compressed(out / 'crisp_ticks.npz', time_s=t, wall_s=wall, q_rad=q, dq_rad_s=dq,
                                requested_torque_Nm=tau, limited_torque_Nm=sent)

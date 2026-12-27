"""The scene owns a single ros2_control manager. Only LIBERO advances time."""

import numpy as np
from robosuite.controllers.joint_pos import JointPositionController

from scripts.phase11c.jtc import ControlBridge
from scripts.phase11c.kinematics import Kinematics, osc_target, pose_error


class ManagedArm:
    """Borrow a prepared LIBERO world. Each tool call holds a separate lease."""

    def __init__(self, env, *, crisp=False):
        self.env = env
        self.robot = env._env.robots[0]
        self.sim = self.robot.sim
        if self.robot.control_freq != 20 or self.sim.model.opt.timestep != 0.002:
            raise ValueError('This Franka bridge requires 20 Hz outer and 500 Hz inner simulation')
        self.osc = self.robot.controller
        self.kin = Kinematics(self.robot)
        if crisp:
            from scripts.phase11d.crisp import CrispBridge
            self.bridge = CrispBridge(self.kin)
        else:
            self.bridge = ControlBridge(self.kin.names, self.sim.data.qpos[self.kin.qpos_indices],
                                        self.kin.urdf)
        self.active = None

    def _switch(self, mode):
        data = self.sim.data
        return self.bridge.switch(mode, float(data.time), data.qpos[self.osc.qpos_index],
                                  data.qvel[self.osc.qvel_index])

    def start(self, mode, *, profile='hermite-zero', osc_profile=None):
        if osc_profile is not None and (mode != 'osc' or osc_profile not in ('direct', 'hermite-zero', 'hermite')):
            raise ValueError(f'Invalid OSC experiment: {mode} / {osc_profile}')
        if profile not in ('stop', 'hermite-zero'):
            raise ValueError(f'Unknown JTC profile {profile}')
        if self.active is not None or self.robot.controller is not self.osc or self.env._env.sim is not self.sim:
            raise RuntimeError('Arm is busy or the scene has been reset')
        if mode not in ('osc', 'kdl-jtc', 'crisp'):
            raise ValueError(f'Unknown arm mode {mode}')
        activation = self._switch(mode)
        try:
            session = ManagedSession(self, activation, profile, osc_profile)
        except BaseException:
            self._switch('off')
            raise
        self.active = self.robot.controller = session
        return session

    def close(self):
        try:
            if self.active is not None:
                self.active.stop()
        finally:
            self.bridge.close()


class ManagedSession:
    """One authorized session. SingleArm calls set_goal once, run_controller 25 times."""

    control_dim = 6  # the original seventh component still goes to the gripper

    def __init__(self, owner, activation, profile, osc_profile=None):
        self.owner = owner
        self.robot, self.sim = owner.robot, owner.sim
        self.bridge, self.kin = owner.bridge, owner.kin
        self.mode = activation['mode']  # confirmed mode from hardware, not the requested flag
        self.controller_label = {
            'osc': 'OSC_POSE', 'crisp': 'CRISP OSC',
            'kdl-jtc': 'KDL + ros2_control JTC + JointPositionController',
        }[self.mode]
        self.activation, self.release = activation, None
        self.start_ticks = self.bridge.ticks
        self.start_targets = self.bridge.accepted_targets
        self.pending = None
        self.rows, self.ticks = [], []
        self.jtc_profile = profile if self.mode == 'kdl-jtc' else None
        self.osc_trial = None
        if osc_profile:
            from scripts.phase11c.osc_hermite import OscTrial
            self.osc_trial = OscTrial(osc_profile)
        self.anchor = None
        self.segment = {}
        self.control_limits = owner.osc.control_limits
        self.servo = owner.osc
        if self.mode == 'kdl-jtc':
            self.servo = JointPositionController(
                sim=self.sim, eef_name=owner.osc.eef_name,
                joint_indexes=self.robot.controller_config['joint_indexes'],
                actuator_range=self.robot.torque_limits, kp=150., damping_ratio=1,
                qpos_limits=np.stack((self.kin.lower, self.kin.upper)),
                policy_freq=self.robot.control_freq)
            if not np.array_equal(self.kin.qpos_indices, self.servo.qpos_index):
                raise ValueError('KDL/servo arm joint order mismatch')
        # After a handoff a zero rotation must not pull the arm back to an old goal.
        self.orientation = (owner.osc.goal_ori.copy() if not self.start_ticks else
                            self.sim.data.site_xmat[self.kin.site].reshape(3, 3).copy())

    def __getattr__(self, name):
        # Preserve robosuite's end-effector measurements and controller diagnostics.
        return getattr(self.servo, name)

    def set_goal(self, action):
        self.servo.update(force=True)
        if self.mode == 'crisp' and not self.bridge.accepted_targets:
            # Each CRISP lease has its own process. A zero rotation at handoff
            # holds this scene's measured pose, never the bootstrap OSC target.
            self.orientation = self.servo.ee_ori_mat
        p, r = osc_target(self.owner.osc, np.r_[action, 0.0], previous_orientation=self.orientation)
        self.orientation = r
        if self.mode in ('osc', 'crisp'):
            self.pending = np.r_[p, r.ravel()]
        else:
            q = self.kin.ik(self.servo.joint_pos, p, r)
            self.pending = q
            reason = 'stop_profile'
            if self.jtc_profile == 'hermite-zero':
                # Keep the reference continuous. Only the first segment starts at measurement.
                start, velocity = self.anchor or (self.servo.joint_pos.copy(), self.servo.joint_vel.copy())
                self.segment = dict(start_q=start, start_velocity=velocity, end_velocity=np.zeros_like(q))
                reason = 'zero_end_velocity'
            pe, re = pose_error(*self.kin.fk(q), p, r)
            self.rows.append(dict(step=len(self.rows) + 1, start_s=float(self.sim.data.time),
                                  before_m=self.ee_pos.tolist(), before_rotation=self.ee_ori_mat.tolist(),
                                  goal_m=p.tolist(), goal_rotation=r.tolist(), q_goal=q.tolist(),
                                  ik_error_m=pe, ik_error_rad=re, saturated_ticks=0,
                                  slope_source=reason, **{k: v.tolist() for k, v in self.segment.items()}))

    def run_controller(self):
        if self.mode == 'crisp':
            # The simulator calls us once per physical tick. CRISP already
            # includes dynamics compensation. Never call the OSC/JTC torque loops.
            goal, self.pending = self.pending, None
            return self.bridge.effort(goal)
        self.servo.update()
        stamp = float(self.sim.data.time)
        ref = self.bridge.update(stamp, self.joint_pos, self.joint_vel, self.pending, **self.segment)
        self.segment = {}
        new_goal = self.pending is not None
        self.pending = None
        if self.mode == 'osc':
            # Only use the absolute reference returned by hardware.write(). Do not
            # re-scale or re-apply a relative action on each of the 25 substeps.
            if self.osc_trial:
                self.osc_trial.apply(self.servo, ref, new_goal)
            elif new_goal:
                self.servo.set_goal(None, set_pos=ref[:3], set_ori=ref[3:].reshape(3, 3))
        else:
            if np.any(ref < self.kin.lower) or np.any(ref > self.kin.upper):
                raise ValueError('JTC reference outside arm position limits')
            # set_qpos overrides robosuite's required seven-value placeholder.
            self.servo.set_goal(np.zeros(7), set_qpos=ref)
        torque = self.servo.run_controller()
        if not np.isfinite(torque).all():
            raise ValueError('Non-finite arm torque')
        if self.osc_trial:
            self.osc_trial.record(stamp, self.servo, torque)
        if self.mode == 'kdl-jtc':
            low, high = self.robot.torque_limits
            self.rows[-1]['saturated_ticks'] += int(np.any((torque < low) | (torque > high)))
            self.ticks.append((stamp, self.joint_pos.copy(), self.joint_vel.copy(), ref, torque.copy(),
                               self.bridge.reference_velocity))
        return torque

    def step(self, action):
        if (self.owner.active is not self or self.robot.controller is not self
                or self.owner.env._env.sim is not self.sim or self.mode != self.bridge.mode):
            raise RuntimeError('Arm is stopped or the scene has been reset')
        start, accepted = self.bridge.ticks, self.bridge.accepted_targets
        t = float(self.sim.data.time)
        feedback = self.owner.env.step(action)
        n = self.bridge.ticks - start
        if (n != 25 or self.bridge.accepted_targets != accepted + 1
                or abs(float(self.sim.data.time) - t - .05) > 1e-8):
            raise RuntimeError('Expected one target and 25 control ticks per physics interval')
        if self.mode == 'kdl-jtc':
            self._record_joint_step(action, n)
        elif self.mode == 'crisp':
            self.bridge.record_step(action)
        return feedback

    def _record_joint_step(self, action, n):
        data = self.sim.data
        p = data.site_xpos[self.kin.site]
        r = data.site_xmat[self.kin.site].reshape(3, 3)
        ref = self.ticks[-1][3]
        if self.jtc_profile == 'hermite-zero':
            self.anchor = (ref.copy(), self.bridge.reference_velocity.copy())
        actual = data.qpos[self.servo.qpos_index]
        row = self.rows[-1]
        pe, re = pose_error(p, r, np.array(row['goal_m']), self.orientation)
        row.update(end_s=float(data.time), updates=n, action=action.tolist(),
                   reference=ref.tolist(), actual=actual.tolist(), eef_m=p.tolist(),
                   eef_rotation=r.tolist(), joint_error_rad=float(np.max(np.abs(actual - ref))),
                   tracking_m=pe, tracking_rad=re,
                   gripper_m=data.qpos[self.robot._ref_gripper_joint_pos_indexes].tolist())

    def stop(self):
        if self.owner.active is not self:
            return
        self.pending = None
        self.anchor = None
        if self.osc_trial:
            self.osc_trial.clear()
        self.segment = {}
        self.owner.active = None
        if self.robot.controller is self:
            self.robot.controller = self.owner.osc
        try:
            self.release = self.owner._switch('off')
        except Exception:
            self.bridge.close()
            raise

    def diagnostics(self):
        ticks = self.release['tick'] if self.release else self.bridge.ticks
        targets = self.release['accepted_total'] if self.release else self.bridge.accepted_targets
        return dict(manager_pid=self.bridge.pid, mode=self.mode, activation=self.activation,
                    **({'osc_profile': self.osc_trial.profile} if self.osc_trial else {}),
                    jtc_profile=self.jtc_profile,
                    release=self.release, ticks=ticks - self.start_ticks, targets=targets - self.start_targets)

    def save(self, out):
        if self.osc_trial:
            self.osc_trial.save(out)
        if self.mode == 'crisp':
            self.bridge.save(out)
        if self.mode != 'kdl-jtc':
            return
        from scripts.phase06.run import save_json

        out.mkdir(exist_ok=True, parents=True)
        stats = self.diagnostics()
        save_json(out / 'joint_steps.json', dict(
            profile=stats['jtc_profile'], kp=self.servo.kp.tolist(), kd=self.servo.kd.tolist(), duration_s=.05,
            joints=self.kin.names, ticks=stats['ticks'], lower_rad=self.kin.lower.tolist(),
            upper_rad=self.kin.upper.tolist(), accepted=stats['targets'], steps=self.rows))
        if self.ticks:
            t, q, dq, ref, tau, dref = zip(*self.ticks)
            np.savez_compressed(out / 'ticks.npz', time_s=t, q_rad=q, dq_rad_s=dq,
                                reference_rad=ref, reference_velocity_rad_s=dref, requested_torque_Nm=tau)

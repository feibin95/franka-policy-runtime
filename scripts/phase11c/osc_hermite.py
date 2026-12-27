"""Opt-in 20 Hz XYZ references for the existing 500 Hz robosuite OSC."""
import numpy as np
from scipy.interpolate import CubicHermiteSpline

from scripts.phase11c.kinematics import osc_target
from scripts.phase11c.tangent import through_velocity


DT = .002
TICKS = 25
PERIOD = DT * TICKS


def segment(start, velocity, target, following):
    """One 50 ms segment. Its endpoint is the current target, never the preview."""
    end_velocity = through_velocity(start, target, following, PERIOD)
    spline = CubicHermiteSpline([0., PERIOD], [start, target], [velocity, end_velocity])
    samples = spline(np.arange(1, TICKS + 1) * DT)
    samples[-1] = target
    return samples, end_velocity


class OscTrial:
    def __init__(self, profile):
        self.profile = profile
        self.trace = []
        self.clear()

    def clear(self):
        self.anchor = self.samples = self.target = None
        self.preview = None
        self.lookahead = False

    def apply(self, servo, pose, new_goal):
        # Use the absolute pose already accepted by the ros2_control bridge.
        orientation = pose[3:].reshape(3, 3)
        if new_goal:
            preview, self.preview = self.preview, None
            self.target = pose[:3].copy()
            if self.profile == 'direct':
                servo.set_goal(None, set_pos=self.target, set_ori=orientation)
                return
            start, velocity = self.anchor or (servo.ee_pos, servo.ee_pos_vel)
            self.lookahead = self.profile == 'hermite' and preview is not None
            following = None
            if self.lookahead:
                following, _ = osc_target(servo, preview, origin=(self.target, orientation),
                                          previous_orientation=orientation)
            samples, end_velocity = segment(start, velocity, self.target, following)
            self.anchor = self.target, end_velocity
            self.samples = iter(samples)
        if self.profile != 'direct':
            # Keep OSC's rotation target, damping and the independent gripper unchanged.
            servo.set_goal(None, set_pos=next(self.samples), set_ori=orientation)

    def record(self, stamp, servo, torque):
        self.trace.append((stamp, self.target, servo.goal_pos.copy(), servo.ee_pos.copy(),
                           servo.ee_pos_vel.copy(), torque.copy(), self.lookahead))

    def save(self, out):
        if self.trace:
            out.mkdir(parents=True, exist_ok=True)
            keys = ('time_s', 'target_m', 'ref_m', 'actual_m', 'velocity_m_s', 'torque_nm', 'lookahead')
            np.savez_compressed(out / 'osc_ticks.npz', **dict(zip(keys, zip(*self.trace), strict=True)))

"""Joint waypoint derivatives for equal-time, relative Franka actions."""
import numpy as np


def through_velocity(q0, q1, q2, dt=.05):
    """PCHIP interior slope. A reversal, flat joint or missing successor stops that axis."""
    if q2 is None:
        return np.zeros_like(q1)
    a, b = (q1 - q0) / dt, (q2 - q1) / dt
    return np.divide(2 * a * b, a + b, out=np.zeros_like(a), where=a * b > 0)

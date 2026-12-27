"""Piecewise cubic Hermite interpolation for a one-dimensional trajectory."""

from bisect import bisect_right
from math import isfinite


class TrajectoryInterpolator:
    """Interpolate position and velocity within a time-stamped trajectory."""

    def __init__(self, times, positions):
        self.times = tuple(times)
        self.positions = tuple(positions)
        if len(self.times) < 2 or len(self.times) != len(self.positions):
            raise ValueError('times and positions must have the same length of at least two')
        if not all(isfinite(value) for value in self.times + self.positions):
            raise ValueError('times and positions must be finite')
        if any(a >= b for a, b in zip(self.times, self.times[1:])):
            raise ValueError('times must be strictly increasing')

        def slope(left, right):
            return ((self.positions[right] - self.positions[left]) /
                    (self.times[right] - self.times[left]))

        self.velocities = (slope(0, 1),) + tuple(
            slope(i - 1, i + 1) for i in range(1, len(self.times) - 1)
        ) + (slope(-2, -1),)

    def sample(self, t):
        """Return position and its time derivative; reject times outside the path."""
        if not isfinite(t) or not self.times[0] <= t <= self.times[-1]:
            raise ValueError('sample time must be finite and inside the trajectory')
        i = min(bisect_right(self.times, t) - 1, len(self.times) - 2)
        duration = self.times[i + 1] - self.times[i]
        u = (t - self.times[i]) / duration
        p0, p1 = self.positions[i:i + 2]
        v0, v1 = self.velocities[i:i + 2]
        position = ((2*u**3 - 3*u**2 + 1)*p0 +
                    (u**3 - 2*u**2 + u)*duration*v0 +
                    (-2*u**3 + 3*u**2)*p1 +
                    (u**3 - u**2)*duration*v1)
        velocity = (((6*u**2 - 6*u)*p0 + (-6*u**2 + 6*u)*p1) / duration +
                    (3*u**2 - 4*u + 1)*v0 + (3*u**2 - 2*u)*v1)
        return position, velocity

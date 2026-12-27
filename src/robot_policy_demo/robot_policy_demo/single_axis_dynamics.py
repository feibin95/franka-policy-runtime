"""Fixed-step dynamics of a point mass moving along one axis, in SI units."""

from math import isfinite


class SingleAxisDynamics:
    """Advance position and velocity under a force held between simulation steps."""

    DT_SECONDS = 0.01

    def __init__(self, mass: float = 1.0):
        if not isfinite(mass) or mass <= 0:
            raise ValueError('mass must be finite and positive')
        self.mass = mass
        self.position = 0.0
        self.velocity = 0.0
        self.force = 0.0

    def set_force(self, newtons: float) -> None:
        """Hold this net force until the next call to set_force."""
        if not isfinite(newtons):
            raise ValueError('force must be finite')
        self.force = newtons

    def get_state(self) -> tuple[float, float]:
        """Return position in metres and velocity in metres per second."""
        return self.position, self.velocity

    def step(self) -> None:
        """Advance simulation time by 10 ms using semi-implicit Euler."""
        acceleration = self.force / self.mass
        self.velocity += acceleration * self.DT_SECONDS
        self.position += self.velocity * self.DT_SECONDS

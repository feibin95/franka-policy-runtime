"""Position and velocity tracking along one axis."""


class PDController:
    """Map position error and measured velocity to a force in newtons."""

    def __init__(self, kp: float = 4.0, kd: float = 4.0):
        self.kp = kp  # N/m
        self.kd = kd  # N s/m

    def update(self, target_position: float, position: float, velocity: float,
               reference_velocity: float = 0.0) -> float:
        """Compute force using the current measurement."""
        return self.kp * (target_position - position) + self.kd * (reference_velocity - velocity)

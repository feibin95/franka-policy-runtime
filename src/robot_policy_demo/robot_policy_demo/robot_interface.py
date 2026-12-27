"""State and force interface for a single-axis robot."""

from typing import Protocol

from robot_policy_demo.single_axis_dynamics import SingleAxisDynamics


class RobotInterface(Protocol):
    def read(self) -> tuple[float, float]:
        """Return position in metres and velocity in metres per second."""
        ...

    def write(self, force: float) -> None:
        """Apply force in newtons."""
        ...


class SimRobot:
    """Simulate one fixed dynamics step for each applied force."""

    def __init__(self, mass: float = 1.0, *, dynamics=None):
        self._dynamics = SingleAxisDynamics(mass) if dynamics is None else dynamics

    def read(self) -> tuple[float, float]:
        return self._dynamics.get_state()

    def write(self, force: float) -> None:
        self._dynamics.set_force(force)
        self._dynamics.step()

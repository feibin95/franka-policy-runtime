"""Track a reference with a single-axis feedback control loop."""

from robot_policy_demo.pd_controller import PDController
from robot_policy_demo.robot_interface import RobotInterface, SimRobot
from robot_policy_demo.trajectory_interpolator import TrajectoryInterpolator


class System0:
    """Run one feedback tick against the injected robot."""

    def __init__(self, robot: RobotInterface, controller: PDController):
        self._robot = robot
        self._controller = controller
        self.hold(0.0)

    def hold(self, position: float) -> None:
        """Replace the current reference with a stationary position."""
        self._hold_position = position
        self._trajectory = None

    def set_trajectory(self, times, positions) -> None:
        """Set a trajectory with a position anchor at time zero."""
        trajectory = TrajectoryInterpolator(times, positions)
        if trajectory.times[0] != 0.0:
            raise ValueError('trajectory must start at time zero')
        self._trajectory = trajectory

    def sample(self, t: float) -> tuple[float, float]:
        """Return the reference at trajectory time t, holding after the endpoint."""
        trajectory = self._trajectory
        if trajectory is None:
            return self._hold_position, 0.0
        if t >= trajectory.times[-1]:
            return trajectory.positions[-1], 0.0
        return trajectory.sample(t)

    def step(self, t: float) -> float:
        """Use the start-of-tick state and reference to apply one force."""
        return _feedback_step(self._robot, self._controller, self.sample, t)


def control_step(plant, controller: PDController, target_position: float) -> float:
    """Read state, compute and write force, then advance the plant by 10 ms."""
    return track_step(plant, controller, lambda _: (target_position, 0.0), 0.0)


def track_step(plant, controller, reference_at, t):
    """Adapt the standalone experiments that pass a raw dynamics object."""
    return _feedback_step(SimRobot(dynamics=plant), controller, reference_at, t)


def _feedback_step(robot, controller, reference_at, t):
    position, velocity = robot.read()
    reference_position, reference_velocity = reference_at(t)
    force = controller.update(reference_position, position, velocity, reference_velocity)
    robot.write(force)
    return force

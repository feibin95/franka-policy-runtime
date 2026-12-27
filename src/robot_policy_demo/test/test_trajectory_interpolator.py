"""Tests for piecewise Hermite trajectory sampling."""

import unittest

from robot_policy_demo.trajectory_interpolator import TrajectoryInterpolator


class TestTrajectoryInterpolator(unittest.TestCase):
    """Check the interpolation, derivative, and input contract."""

    def test_two_points_are_linear_including_endpoints(self):
        trajectory = TrajectoryInterpolator([2, 5], [1, 7])
        for t, position in [(2, 1), (3.5, 4), (5, 7)]:
            self.assertEqual(trajectory.sample(t), (position, 2))

    def test_nonuniform_nonlinear_trajectory_and_knots(self):
        trajectory = TrajectoryInterpolator([0, 1, 3], [0, 2, 3])
        for t, expected in [(0, (0, 2)), (1, (2, 1)), (3, (3, 0.5))]:
            self.assertEqual(trajectory.sample(t), expected)
        # First segment at u=0.5, with endpoint velocities 2 and 1.
        position, velocity = trajectory.sample(0.5)
        self.assertAlmostEqual(position, 1.125)
        self.assertAlmostEqual(velocity, 2.25)
        # Second segment at u=0.5, with endpoint velocities 1 and 0.5.
        position, velocity = trajectory.sample(2)
        self.assertAlmostEqual(position, 2.625)
        self.assertAlmostEqual(velocity, 0.375)

    def test_velocity_continuity_at_knot_and_derivative(self):
        trajectory = TrajectoryInterpolator([0, 1, 3], [0, 2, 3])
        epsilon = 1e-6
        left = trajectory.sample(1 - epsilon)
        knot = trajectory.sample(1)
        right = trajectory.sample(1 + epsilon)
        for sample in (left, right):
            self.assertAlmostEqual(sample[0], knot[0], delta=2e-6)
            self.assertAlmostEqual(sample[1], knot[1], delta=5e-6)
        for t in (0.4, 1.8):
            numerical = (trajectory.sample(t + epsilon)[0] -
                         trajectory.sample(t - epsilon)[0]) / (2 * epsilon)
            self.assertAlmostEqual(trajectory.sample(t)[1], numerical, places=8)

    def test_invalid_input_and_outside_sample(self):
        for times, positions in [([], []), ([0], [1]), ([0, 1], [0]),
                                 ([0, 0], [0, 1]), ([1, 0], [0, 1]),
                                 ([0, float('nan')], [0, 1]),
                                 ([0, 1], [0, float('inf')])]:
            with self.subTest(times=times, positions=positions):
                with self.assertRaises(ValueError):
                    TrajectoryInterpolator(times, positions)
        trajectory = TrajectoryInterpolator([0, 1], [0, 1])
        for t in (-0.1, 1.1, float('nan'), float('inf')):
            with self.subTest(t=t), self.assertRaises(ValueError):
                trajectory.sample(t)


if __name__ == '__main__':
    unittest.main()

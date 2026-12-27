"""Offline checks for waypoint tangents and read-only policy lookahead."""
from collections import deque
from types import SimpleNamespace
import unittest

import numpy as np
from scipy.interpolate import PchipInterpolator

from scripts.phase11c.tangent import through_velocity


class TangentTest(unittest.TestCase):
    def test_equal_time_pchip(self):
        waypoints = np.array([[0., 0., 3.], [1., 2., 2.], [3., 3., -1.]])
        dt = .05
        derivative = PchipInterpolator([0., dt, 2 * dt], waypoints).derivative()(dt)
        np.testing.assert_allclose(through_velocity(*waypoints, dt=dt), derivative)

    def test_reversal_flat_and_missing_successor(self):
        q0 = np.array([0., 0., 1., 0.])
        q1 = np.array([1., -1., 1., 1.])
        q2 = np.array([0., 0., 2., 1.])
        np.testing.assert_array_equal(through_velocity(q0, q1, q2), np.zeros(4))
        np.testing.assert_array_equal(through_velocity(q0, q1, None), np.zeros(4))

    def test_peek_does_not_consume_or_activate(self):
        try:
            from robot_policy_demo.libero_runtime import LiberoRuntime
        except ModuleNotFoundError as exc:
            if exc.name == 'robot_policy_demo':
                self.skipTest('Add src/robot_policy_demo to PYTHONPATH for runtime checks')
            raise
        first = np.arange(7.)
        second = -first
        runtime = SimpleNamespace(actions=deque([first, second]), pending_inferences=[object()])
        pending = runtime.pending_inferences.copy()
        preview = LiberoRuntime.peek_action(runtime)
        np.testing.assert_array_equal(preview, first)
        preview[:] = 0.
        np.testing.assert_array_equal(first, np.arange(7.))
        self.assertIs(runtime.actions[0], first)
        self.assertIs(runtime.actions[1], second)
        self.assertEqual(runtime.pending_inferences, pending)
        runtime.actions.clear()
        self.assertIsNone(LiberoRuntime.peek_action(runtime))
        self.assertEqual(runtime.pending_inferences, pending)


if __name__ == '__main__':
    unittest.main()

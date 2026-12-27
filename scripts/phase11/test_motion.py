"""Model-free simulation smoke test. Run with the Phase 06 LIBERO environment."""

import json
import unittest

import numpy as np

from scripts.phase06.run import environment, prepare_scene
from scripts.phase11.motion import MotionProbe


class MotionProbeTest(unittest.TestCase):
    def test_spatial_episode_sampling(self):
        env, canonical = environment(size=64)
        self.addCleanup(env.close)
        prepare_scene(env, canonical, 0, 0)
        probe = MotionProbe(env)
        sim = env._env.sim
        initial_state = sim.get_state().flatten()
        initial = probe.sample()
        np.testing.assert_array_equal(sim.get_state().flatten(), initial_state)
        self.assertFalse(initial['contact']['arm_within_clearance'])
        self.assertFalse(initial['free'])

        previous = initial
        for step, command in enumerate((-1.0, 1.0, 0.0, -1.0), start=1):
            action = np.array([0.1, 0.1, 0.1, 0.0, 0.0, 0.0, command])
            env.step(action)
            state = sim.get_state().flatten()
            current = probe.sample(action)
            np.testing.assert_array_equal(sim.get_state().flatten(), state)
            np.testing.assert_allclose(
                current['eef_velocity_delta'],
                np.asarray(current['eef_velocity']) - previous['eef_velocity'],
            )
            self.assertEqual(current['step'], step)
            self.assertAlmostEqual(current['sim_time_s'] - previous['sim_time_s'], 0.05)
            self.assertTrue(current['free'])
            previous = current

        summary = probe.summary()
        self.assertEqual(summary['first_close_step'], 2)
        self.assertEqual(summary['first_open_after_close'], previous)
        self.assertIsNone(summary['first_grasp_step'])
        self.assertIsNone(summary['first_placed_step'])
        json.dumps(summary, allow_nan=False)


if __name__ == '__main__':
    unittest.main()

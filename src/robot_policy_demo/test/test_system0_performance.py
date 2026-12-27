"""Check the measurement clock, the external force and the settling criterion."""

import importlib.util
from pathlib import Path
import unittest


SCRIPT = Path(__file__).resolve().parents[3] / 'scripts' / 'measure_system0.py'
spec = importlib.util.spec_from_file_location('measure_system0', SCRIPT)
experiment = importlib.util.module_from_spec(spec)
spec.loader.exec_module(experiment)


class TestPerformanceTrials(unittest.TestCase):
    def test_same_tick_reference_at_all_ten_waypoints(self):
        rows = experiment.run_trial('trajectory')
        stats = experiment.metrics('trajectory', rows)
        self.assertEqual(len(stats['waypoints']), 10)
        for i, row in enumerate(stats['waypoints'], start=1):
            self.assertAlmostEqual(row['time_s'], i * 0.05)
            self.assertAlmostEqual(row['reference_position_m'], i * 0.01)
        for row in rows:
            t = row['time_s']
            self.assertAlmostEqual(row['reference_position_m'], min(t * 0.2, 0.1))
            self.assertAlmostEqual(row['reference_velocity_m_s'], 0.2 if t < 0.50 else 0.0)
        self.assertIsNotNone(stats['settling_time_s'])
        self.assertIsNone(stats['recovery_time_s'])

    def test_disturbance_and_recovery_without_updating_the_goal(self):
        rows = experiment.run_trial('disturbance')
        baseline = experiment.run_trial('static')
        self.assertEqual(rows[:600], baseline[:600])
        self.assertAlmostEqual(rows[600]['actual_position_m'], 1.0, delta=0.01)
        self.assertAlmostEqual(rows[600]['actual_velocity_m_s'], 0.0, delta=0.01)
        for tick, (row, following) in enumerate(zip(rows, rows[1:])):
            external = 2.0 if 600 <= tick < 620 else 0.0
            self.assertEqual(row['external_force_N'], external)
            reference = (row['reference_position_m'], row['reference_velocity_m_s'])
            self.assertEqual(reference, (1.0, 0.0))
            velocity = row['actual_velocity_m_s']
            force = 4 * (1.0 - row['actual_position_m']) - 4 * velocity
            self.assertAlmostEqual(row['control_force_N'], force)
            next_v = velocity + (force + external) * 0.01
            self.assertAlmostEqual(following['actual_velocity_m_s'], next_v)
            next_x = row['actual_position_m'] + next_v * 0.01
            self.assertAlmostEqual(following['actual_position_m'], next_x)
        stats = experiment.metrics('disturbance', rows)
        self.assertGreater(stats['disturbance_phase']['peak_abs_error_m'], experiment.POSITION_TOL)
        self.assertIsNotNone(stats['recovery_time_s'])
        self.assertIsNotNone(stats['settling_time_s'])
        self.assertLess(stats['settling_time_s'], experiment.PULSE_START)
        entry_tick = round((experiment.PULSE_END + stats['recovery_time_s']) / experiment.DT)

        def in_band(row):
            return abs(row['position_error_m']) <= 0.01 and abs(row['actual_velocity_m_s']) <= 0.01

        self.assertTrue(all(in_band(r) for r in rows[entry_tick:]))
        self.assertFalse(in_band(rows[entry_tick - 1]))

    def test_last_sample_alone_cannot_establish_settling(self):
        rows = [{'time_s': t, 'actual_position_m': 1.0, 'actual_velocity_m_s': v}
                for t, v in [(0.0, 0.0), (0.01, 0.05), (0.02, 0.0)]]
        self.assertIsNone(experiment.settle_delay(rows, 1.0))

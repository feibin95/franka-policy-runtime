"""Integration checks for the reproducible two-reference experiment."""

import importlib.util
import math
from pathlib import Path
import unittest

SCRIPT = Path(__file__).resolve().parents[3] / 'scripts' / 'compare_trajectory_tracking.py'
spec = importlib.util.spec_from_file_location('compare_trajectory_tracking', SCRIPT)
experiment = importlib.util.module_from_spec(spec)
spec.loader.exec_module(experiment)


class TestTrajectoryTracking(unittest.TestCase):
    def test_same_waypoints_clock_and_real_state(self):
        traces = experiment.run()
        stats = experiment.metrics(traces)
        for name, rows in traces.items():
            self.assertEqual(len(rows), round(experiment.END_TIME / experiment.DT) + 1)
            for time, target in zip(experiment.TIMES, experiment.POSITIONS):
                row = rows[round(time / experiment.DT)]
                self.assertAlmostEqual(row['time_s'], time)
                self.assertAlmostEqual(row['reference_position_m'], target)
            self.assertLess(abs(rows[-1]['actual_position_m'] - experiment.POSITIONS[-1]), 1e-5)
            self.assertLess(abs(rows[-1]['actual_velocity_m_s']), 1e-5)
            self.assertTrue(any(abs(rows[round(t / experiment.DT)]['actual_velocity_m_s']) > 1e-6
                                for t in experiment.TIMES[1:]))
            errors = [r['actual_position_m'] - r['reference_position_m'] for r in rows]
            self.assertAlmostEqual(stats[name]['reference_rmse_m'],
                                   math.sqrt(sum(e * e for e in errors) / len(errors)))
            for point, time, target in zip(stats[name]['waypoint_errors'], experiment.TIMES[1:],
                                           experiment.POSITIONS[1:]):
                row = rows[round(time / experiment.DT)]
                self.assertAlmostEqual(point['error_m'], row['actual_position_m'] - target)
        interpolator = experiment.TrajectoryInterpolator(experiment.TIMES, experiment.POSITIONS)
        for row in traces['interpolated']:
            if row['time_s'] < experiment.TIMES[-1]:
                expected = interpolator.sample(row['time_s'])
                self.assertAlmostEqual(row['reference_position_m'], expected[0])
                self.assertAlmostEqual(row['reference_velocity_m_s'], expected[1])
            else:
                self.assertEqual((row['reference_position_m'], row['reference_velocity_m_s']),
                                 (experiment.POSITIONS[-1], 0.0))
        self.assertTrue(all(r['reference_velocity_m_s'] == 0 for r in traces['discrete']))
        self.assertTrue(any(abs(r['reference_velocity_m_s']) > 1e-6
                            for r in traces['interpolated']))
        for t in experiment.TIMES[1:-1]:
            sample = traces['interpolated'][round(t / experiment.DT)]
            self.assertGreater(sample['reference_velocity_m_s'], 0.0)
            self.assertGreater(sample['actual_velocity_m_s'], 0.0)
        self.assertNotEqual(traces['interpolated'][2]['actual_position_m'],
                            traces['discrete'][2]['actual_position_m'])

    def test_discrete_switches_at_arrival_not_before(self):
        for time, previous, target in zip(experiment.TIMES[1:], experiment.POSITIONS,
                                          experiment.POSITIONS[1:]):
            self.assertEqual(experiment.discrete_reference(time - experiment.DT)[0], previous)
            self.assertEqual(experiment.discrete_reference(time), (target, 0.0))

    def test_force_drives_next_sample(self):
        for rows in experiment.run().values():
            for current, following in zip(rows, rows[1:]):
                error = current['reference_position_m'] - current['actual_position_m']
                speed_error = current['reference_velocity_m_s'] - current['actual_velocity_m_s']
                expected_force = 4 * error + 4 * speed_error
                self.assertAlmostEqual(current['applied_force_N'], expected_force)
                dv = current['applied_force_N'] * experiment.DT
                velocity = current['actual_velocity_m_s'] + dv
                position = current['actual_position_m'] + velocity * experiment.DT
                self.assertAlmostEqual(following['actual_velocity_m_s'], velocity)
                self.assertAlmostEqual(following['actual_position_m'], position)


if __name__ == '__main__':
    unittest.main()

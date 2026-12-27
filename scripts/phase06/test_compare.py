"""Offline comparisons with temporary synthetic episodes."""

import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from compare import OBSERVATIONS, TENSORS, compare


class CompareTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)

    def episode(self, group, index, **changes):
        path = self.root / group / f'{index:02d}'
        path.mkdir(parents=True)
        report = dict(group=group, initial_state_id=index, seed=42 + index,
                      task='task', initial_sha256=f'{index:064x}', settled_sha256=f'{index+10:064x}',
                      model_sha256='a' * 64, revision='revision', control_mode='relative',
                      horizon=2, chunk_size=4, budget=10, frequency=20, wall_frequency=20,
                      pacing_sleep_s=.02, dispatch_s=[.5, .55, .65],
                      observations={key: [[1], 'float32', 0, 0, 'b' * 64] for key in OBSERVATIONS},
                      status='success', success=True, steps=3, simulation_s=.15, wall_s=5.,
                      load_s=9., latencies_s=[.5, .2], waits_s=[] if group == 'A' else [.3, .1])
        report.update(changes)
        (path / 'report.json').write_text(json.dumps(report))
        data = {key: np.ones((1, 2)) for key in TENSORS}
        data['normalized_chunk'] = np.ones((1, 4, 7))
        np.savez(path / 'first.npz', **data)
        np.save(path / 'executed.npy', np.ones((report['steps'], 7)))
        return path

    def test_match_and_timing(self):
        for group in ('A', 'B', 'C'):
            for index in (0, 1):
                path = self.episode(group, index)
                if group == 'C':
                    np.save(path / 'executed.npy', np.zeros((3, 7)))
        result = compare(self.root, ['A', 'B', 'C'], [0, 1])
        self.assertTrue(result['matched'], result['mismatches'])
        a = result['groups']['A']
        self.assertEqual(a['success'], 2)
        self.assertEqual(a['cold_inference_s'], .5)
        self.assertEqual(a['stable_latencies_s']['count'], 3)
        self.assertEqual(a['wait_count'], 0)
        self.assertEqual(a['dispatch_intervals']['count'], 4)
        self.assertAlmostEqual(a['dispatch_intervals']['min_s'], .05)
        self.assertAlmostEqual(a['pacing_sleep_s'], .04)
        self.assertEqual(result['groups']['C']['wait_count'], 4)
        self.assertEqual(result['pairs']['A/B']['00']['executed_prefix']['max_abs_diff'], 0)
        self.assertEqual(result['B_C_timing']['B']['wall_s'], 10)

    def test_reject_fast_dispatch_even_if_average_is_slow(self):
        self.episode('A', 0, dispatch_s=[.5, .54, .8])
        result = compare(self.root, ['A'], [0])
        self.assertFalse(result['matched'])
        self.assertIn('below 50 ms', result['mismatches'][0])

    def test_reject_wrong_rate_or_missing_timestamp(self):
        self.episode('A', 0, wall_frequency=30)
        self.episode('A', 1, dispatch_s=[.5, .55])
        result = compare(self.root, ['A'], [0, 1])
        self.assertEqual(len(result['mismatches']), 2)

    def test_mismatch_and_failure(self):
        self.episode('A', 0)
        path = self.episode('B', 0, seed=9, success=False, status='terminated')
        np.save(path / 'executed.npy', np.zeros((3, 7)))
        result = compare(self.root, ['A', 'B'], [0])
        self.assertFalse(result['matched'])
        self.assertEqual(result['groups']['B']['success'], 0)
        self.assertTrue(any('seed mismatch' in message for message in result['mismatches']))
        self.assertTrue(any('executed_prefix' in message for message in result['mismatches']))

    def test_skip_at_activation_even_if_inference_returned_earlier(self):
        events = [
            dict(request_step=0, return_step=0, activation_step=0, first_index=0,
                 length=2, old_remaining=0, request_queue=0),
            dict(request_step=1, return_step=1, activation_step=2, first_index=0,
                 length=2, old_remaining=0, request_queue=1),
        ]
        self.episode('C', 0, events=events)
        result = compare(self.root, ['C'], [0])
        self.assertTrue(any('bad alignment' in item for item in result['mismatches']))

    def test_empty_nonfinite_missing_and_duplicate(self):
        self.episode('A', 0, steps=0, dispatch_s=[])
        path = self.episode('A', 1, initial_sha256='0' * 64)
        np.save(path / 'executed.npy', np.full((3, 7), np.nan))
        result = compare(self.root, ['A', 'B'], [0, 1])
        self.assertFalse(result['matched'])
        self.assertTrue(any('initial states' in message for message in result['mismatches']))
        self.assertEqual(sum('invalid executed.npy' in message for message in result['mismatches']), 2)
        self.assertEqual(result['groups']['B']['total'], 2)
        self.assertEqual(result['groups']['B']['success'], 0)


if __name__ == '__main__':
    unittest.main()

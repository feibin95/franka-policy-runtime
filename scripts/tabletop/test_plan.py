"""Check that replayed observations and incomplete plans fail admission."""

import unittest

from scripts.tabletop.plan import validate_plan


class ValidatePlanTest(unittest.TestCase):
    def setUp(self):
        self.objects = ['soup', 'sauce', 'cheese', 'butter', 'juice', 'milk', 'ketchup']
        self.result = {'decision': 'plan', 'targets': self.objects[::-1], 'evidence': '篮子在左侧。'}
        self.audit = {'events': [
            {'tool': 'observe_scene', 'status': 'completed', 'image_sha256': ['image'],
             'completed_at_ms': 1},
            {'tool': 'finish', 'status': 'completed', 'image_sha256': []},
        ], 'finish_started_ms': 2}

    def test_keeps_planner_order(self):
        self.assertEqual(validate_plan(self.result, self.audit, 'image', self.objects), self.objects[::-1])

    def test_rejects_wrong_scene(self):
        with self.assertRaisesRegex(ValueError, 'exact PNG'):
            validate_plan(self.result, self.audit, 'new-image', self.objects)

    def test_rejects_duplicate_or_missing_target(self):
        self.result['targets'][-1] = self.result['targets'][0]
        with self.assertRaisesRegex(ValueError, 'exactly once'):
            validate_plan(self.result, self.audit, 'image', self.objects)

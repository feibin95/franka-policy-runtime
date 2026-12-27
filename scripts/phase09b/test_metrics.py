"""Offline unit tests for the read-only basket metrics."""

import json
from types import SimpleNamespace
import unittest

from scripts.phase09b.metrics import BasketMetrics, OBJECTS, STABLE_STEPS


class FakeDomain:
    """The small subset of LIBERO/robosuite queried by BasketMetrics."""

    def __init__(self):
        self.names = list(OBJECTS.values()) + ['basket_1']
        self.obj_body_id = {body: i for i, body in enumerate(self.names)}
        self.positions = [[0, 0, 0.8], [0.1, 0, 0.8], [0, 0.2, 0.8]]
        self.velocities = {body: [0, 0, 0] for body in self.names}
        self.angular = {body: [0, 0, 0] for body in self.names}
        self.inside = set()
        self.contacts = set()
        self.grasp = set()
        self.robots = [SimpleNamespace(gripper=object())]
        self.parsed_problem = {'goal_state': [
            ['in', body, 'basket_1_contain_region'] for body in OBJECTS.values()
        ]}
        self.sim = SimpleNamespace(data=SimpleNamespace(
            body_xpos=self.positions,
            get_body_xvelp=self.velocities.__getitem__,
            get_body_xvelr=self.angular.__getitem__,
        ))

    def get_object(self, name):
        return SimpleNamespace(root_body=name)

    def _eval_predicate(self, goal):
        return goal[1] in self.inside

    def check_contact(self, gripper, obj):
        return obj.root_body in self.contacts

    def _check_grasp(self, gripper, obj):
        return obj.root_body in self.grasp

    def env(self):
        return SimpleNamespace(_env=SimpleNamespace(env=self))


class BasketMetricsTest(unittest.TestCase):
    def test_contact_lift_release_and_stability(self):
        domain = FakeDomain()
        metrics = BasketMetrics(domain.env(), 'butter')
        domain.contacts.add('butter_1')
        self.assertFalse(metrics.update(1))
        domain.grasp.add('butter_1')
        self.assertFalse(metrics.update(2))
        self.assertIsNone(metrics.report()['first_grasp'])
        domain.positions[0][2] += 0.04
        self.assertFalse(metrics.update(3))
        self.assertEqual(metrics.report()['first_grasp'],
                         {'object': 'butter', 'step': 3, 'candidates': ['butter']})
        domain.inside.add('butter_1')
        self.assertFalse(metrics.update(4))  # In is true while still held.
        domain.contacts.clear()
        domain.grasp.clear()
        domain.velocities['butter_1'] = [0.05, 0, 0]
        self.assertFalse(metrics.update(5))  # Release while moving.
        domain.velocities['butter_1'] = [0, 0, 0]
        for step in range(6, 6 + STABLE_STEPS - 1):
            self.assertFalse(metrics.update(step))
        self.assertTrue(metrics.update(6 + STABLE_STEPS - 1))
        report = metrics.report()
        events = report['objects']['butter']
        self.assertEqual(events['first_in_basket_step'], 4)
        self.assertEqual(events['first_release_step'], 5)
        self.assertEqual(events['first_released_in_basket_step'], 5)
        self.assertEqual(report['success_start_step'], 6)
        self.assertEqual(report['success_step'], 10)
        self.assertEqual(report['initial']['objects']['butter']['position_m'][2], 0.8)
        json.dumps(report, allow_nan=False)

    def test_other_object_interrupts_stable_run_and_no_grasp_does_not_block(self):
        domain = FakeDomain()
        metrics = BasketMetrics(domain.env(), 'cream_cheese')
        domain.inside.add('cream_cheese_1')
        self.assertFalse(metrics.update(1))
        domain.inside.add('butter_1')
        self.assertFalse(metrics.update(2))
        domain.inside.remove('butter_1')
        for step in range(3, 3 + STABLE_STEPS - 1):
            self.assertFalse(metrics.update(step))
        self.assertTrue(metrics.update(3 + STABLE_STEPS - 1))
        report = metrics.report()
        self.assertIsNone(report['first_grasp'])
        self.assertIsNone(report['objects']['cream_cheese']['first_release_step'])
        self.assertEqual(report['success_start_step'], 3)
        self.assertFalse(report['final']['objects']['butter']['in_basket'])

    def test_invalid_initial_and_observe_only_cannot_claim_success(self):
        domain = FakeDomain()
        domain.inside.add('butter_1')
        metrics = BasketMetrics(domain.env(), 'butter')
        self.assertFalse(metrics.report()['initial_valid'])
        for step in range(1, STABLE_STEPS + 2):
            self.assertFalse(metrics.update(step))
        self.assertIsNone(metrics.report()['success_step'])
        domain.inside.clear()
        metrics = BasketMetrics(domain.env())
        domain.inside.add('cream_cheese_1')
        for step in range(1, STABLE_STEPS + 1):
            self.assertFalse(metrics.update(step))
        self.assertEqual(metrics.report()['objects']['cream_cheese']['first_in_basket_step'], 1)

    def test_second_object_requires_both_objects_stable_for_five_steps(self):
        domain = FakeDomain()
        domain.inside.add('butter_1')
        metrics = BasketMetrics(domain.env(), 'cream_cheese', previous='butter')
        self.assertTrue(metrics.report()['initial_valid'])
        self.assertEqual(metrics.report()['initial']['step'], 0)

        domain.inside.add('cream_cheese_1')
        for step in range(1, STABLE_STEPS):
            self.assertFalse(metrics.update(step))
        self.assertFalse(metrics.report()['success'])

        domain.inside.remove('butter_1')
        self.assertFalse(metrics.update(STABLE_STEPS))
        dropped = metrics.report()['final']
        self.assertFalse(dropped['objects']['butter']['in_basket'])
        self.assertEqual(dropped['target_stable_steps'], 0)

        domain.inside.add('butter_1')
        domain.contacts.add('butter_1')
        self.assertFalse(metrics.update(6))
        domain.contacts.clear()
        domain.angular['butter_1'] = [0, 0, 0.6]
        self.assertFalse(metrics.update(7))
        domain.angular['butter_1'] = [0, 0, 0]
        for step in range(8, 8 + STABLE_STEPS - 1):
            self.assertFalse(metrics.update(step))
        self.assertTrue(metrics.update(8 + STABLE_STEPS - 1))
        report = metrics.report()
        self.assertEqual(report['success_start_step'], 8)
        self.assertTrue(all(state['stable_in_basket'] for state in report['final']['objects'].values()))

    def test_second_object_requires_valid_previous_object_initial_state(self):
        domain = FakeDomain()
        metrics = BasketMetrics(domain.env(), 'cream_cheese', previous='butter')
        self.assertFalse(metrics.report()['initial_valid'])

        domain.inside.add('butter_1')
        domain.velocities['butter_1'] = [0.04, 0, 0]
        metrics = BasketMetrics(domain.env(), 'cream_cheese', previous='butter')
        self.assertFalse(metrics.report()['initial_valid'])

        with self.assertRaises(ValueError):
            BasketMetrics(domain.env(), 'butter', previous='butter')

    def test_grasp_tie_is_ambiguous_and_skipped_steps_rejected(self):
        domain = FakeDomain()
        metrics = BasketMetrics(domain.env(), 'butter')
        domain.contacts.update(OBJECTS.values())
        domain.grasp.update(OBJECTS.values())
        domain.positions[0][2] += 0.04
        domain.positions[1][2] += 0.04
        self.assertFalse(metrics.update(1))
        grasp = metrics.report()['first_grasp']
        self.assertIsNone(grasp['object'])
        self.assertEqual(set(grasp['candidates']), set(OBJECTS))
        with self.assertRaises(ValueError):
            metrics.update(3)


if __name__ == '__main__':
    unittest.main()

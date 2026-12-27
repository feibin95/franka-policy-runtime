"""Callback unit tests; no ROS graph, executor, or message transport is exercised.

Included in the workspace task `pixi run --locked verify-faults`.
"""
import math
from pathlib import Path
import sys
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'robot_policy_demo'))

from robot_policy_interfaces.msg import ScheduledAction
from robot_policy_demo.execution_guard import ExecutionGuard
from robot_policy_demo.execution_permit import ExecutionPermit
from robot_policy_demo.protocol import observation_key, PLAN_TIMEOUT_NS, PlanningRound
from robot_policy_demo.sim_robot import SimRobot


class FakeLogger:
    def __init__(self):
        self.messages = []

    def warning(self, message):
        self.messages.append(message)

    def info(self, message):
        self.messages.append(message)


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def make_action(value):
    ns = time.time_ns()
    action = ScheduledAction()
    action.header.stamp.sec, action.header.stamp.nanosec = divmod(ns, 1_000_000_000)
    action.header.frame_id = 'world'
    action.observation_id = ns
    action.chunk_id = 1
    action.action_index = 0
    action.action_count = 1
    action.vector.x = value
    return action, ns


class GuardFixture:
    """Run the real callbacks with a controllable ROS clock and recording publishers."""

    on_observation = ExecutionGuard.on_observation
    on_action = ExecutionGuard.on_action
    check_timeouts = ExecutionGuard.check_timeouts
    check_heartbeat = ExecutionGuard.check_heartbeat
    stop = ExecutionGuard.stop
    publish_permit = ExecutionGuard.publish_permit

    def __init__(self, now_ns):
        self.now_ns = now_ns
        self.state = 'RUNNING'
        self.reset_cutoff_ns = now_ns - 1
        self.latest_observation_id = self.reset_cutoff_ns
        self.current_round = None
        self.last_policy_heartbeat = time.monotonic()
        self.heartbeat_timed_out = False
        self.command_pub = FakePublisher()
        self.permit_pub = FakePublisher()
        self.logger = FakeLogger()

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.now_ns))

    def get_logger(self):
        return self.logger


def make_sim(action, guard):
    return SimpleNamespace(
        x=1.0, permit=SimpleNamespace(cutoff=guard.reset_cutoff_ns), last_applied_ns=0,
        current_round=PlanningRound(observation_key(action.header)), observation_mode='periodic',
        get_clock=guard.get_clock, get_logger=guard.get_logger, check_permit=lambda: None,
    )


class ExecutionTests(unittest.TestCase):
    def test_delayed_permit_keeps_only_remaining_time_and_cannot_revive(self):
        permit = ExecutionPermit()
        with patch('robot_policy_demo.execution_permit.time_ns', return_value=2_000_000_000), \
                patch('robot_policy_demo.execution_permit.monotonic') as steady:
            steady.return_value = 10.0
            permit.receive(100, 1_400_000_000)  # 0.6 s already spent in transit.
            self.assertAlmostEqual(permit.deadline, 10.2)
            permit.receive(0, 1_300_000_000)  # Older message arrived out of order.
            self.assertEqual(permit.cutoff, 100)
            steady.return_value = 10.21
            self.assertTrue(permit.expire())
            permit.receive(100, 1_900_000_000)
            self.assertEqual(permit.cutoff, 0)
            permit.receive(200, 2_000_000_000)
            self.assertEqual(permit.cutoff, 200)

    def test_rejected_values_do_not_consume_the_step(self):
        for value in (math.nan, math.inf, -math.inf):
            with self.subTest(value=value):
                action, ns = make_action(value)
                guard = GuardFixture(ns)
                guard.on_observation(action)
                sim = make_sim(action, guard)
                guard.on_action(action)
                SimRobot.on_command(sim, action)
                self.assertEqual(guard.command_pub.messages, [])
                self.assertEqual(sim.x, 1.0)
                self.assertEqual(sum('NON_FINITE_DISPLACEMENT' in m
                                     for m in guard.logger.messages), 2)
                action.vector.x = 0.5
                guard.on_action(action)
                SimRobot.on_command(sim, action)
                self.assertEqual(guard.command_pub.messages, [action])
                self.assertEqual(sim.x, 1.5)
                self.assertIsNone(guard.current_round)
                self.assertIsNone(sim.current_round)

    def test_early_action_is_discarded_and_completed_observation_cannot_reopen(self):
        action, ns = make_action(0.1)
        guard = GuardFixture(ns)
        guard.on_action(action)
        guard.on_observation(action)
        self.assertEqual(guard.command_pub.messages, [])
        guard.on_action(action)
        guard.on_observation(action)
        guard.on_action(action)
        self.assertIsNone(guard.current_round)
        self.assertEqual(len(guard.command_pub.messages), 1)

    def test_capture_time_is_the_deadline_origin_for_both_nodes(self):
        action, ns = make_action(0.1)
        action.action_count = 2
        guard = GuardFixture(ns)
        sim = make_sim(action, guard)
        guard.now_ns = ns + PLAN_TIMEOUT_NS - 1
        guard.on_observation(action)
        guard.on_action(action)
        SimRobot.on_command(sim, action)
        self.assertEqual(sim.x, 1.1)
        self.assertEqual(len(guard.command_pub.messages), 1)
        guard.now_ns += 1
        action.action_index = 1
        guard.on_action(action)
        SimRobot.on_command(sim, action)
        self.assertEqual(guard.state, 'STOPPED')
        self.assertEqual(guard.permit_pub.messages[-1].data, 0)
        self.assertEqual(len(guard.command_pub.messages), 1)
        self.assertEqual(sim.x, 1.1)

    def test_guard_and_sim_reject_duplicate_skipped_and_changed_chunk(self):
        action, ns = make_action(0.5)
        action.action_count = 3
        guard = GuardFixture(ns)
        guard.on_observation(action)
        sim = make_sim(action, guard)
        for index, chunk in ((0, 1), (0, 1), (2, 1), (1, 2), (1, 1)):
            action.action_index = index
            action.chunk_id = chunk
            guard.on_action(action)
            SimRobot.on_command(sim, action)
        self.assertEqual(len(guard.command_pub.messages), 2)
        self.assertEqual(sim.x, 2.0)
        messages = guard.logger.messages
        self.assertEqual(sum('ACTION_REJECTED reason=INVALID_CHUNK_STEP' in m for m in messages), 3)
        self.assertEqual(sum('COMMAND_REJECTED reason=STALE_OR_UNMATCHED' in m for m in messages), 3)


if __name__ == '__main__':
    unittest.main(verbosity=2)

"""Exercise trajectory acceptance and motion handoffs at control boundaries."""

from collections import deque
from concurrent.futures import Future
from queue import SimpleQueue
from threading import Event
from unittest.mock import Mock

import pytest
from rclpy.time import Time
from robot_policy_demo import integrated_robot
from robot_policy_demo.integrated_robot import IntegratedRobot
from robot_policy_demo.pd_controller import PDController
from robot_policy_demo.protocol import PLAN_TIMEOUT_NS
from robot_policy_demo.robot_interface import SimRobot
from robot_policy_demo.system0 import System0
from robot_policy_interfaces.msg import TimedTrajectory


NOW_NS = 10_000_000_000


def execution_loop():
    node = IntegratedRobot.__new__(IntegratedRobot)
    node.inbox = SimpleQueue()
    node.faults = SimpleQueue()
    node.task_stop = Event()
    node.reports = deque()
    node.last_policy_heartbeat = None
    node.active = False
    node.tick = 0
    node.robot = SimRobot()
    node.system0 = System0(node.robot, PDController())
    node.get_clock = Mock()
    node.get_clock.return_value.now.return_value = Time(nanoseconds=NOW_NS)
    return node


def switch(node, active=True):
    ack = Future()
    node.inbox.put((active, ack))
    node.receive()
    return ack.result(timeout=0.1)


def trajectory(request_id, **fields):
    values = {'request_id': request_id, 'observation_id': NOW_NS - 1, 'chunk_id': 1,
              'expected_count': 0, 'source_offset': 0, 'times': [0.05], 'positions': [0.1]}
    return TimedTrajectory(**(values | fields))


def deliver(node, chunk):
    node.on_trajectory(chunk)
    node.receive()


def test_switch_preserves_physics_and_ticks_and_rejects_old_trajectory():
    node = execution_loop()
    node.robot.write(1.0)
    assert switch(node) == 1
    node.control_tick()
    assert node.reports[-1].motion_start_tick == 1
    deliver(node, trajectory(1))
    for _ in range(3):
        node.control_tick()
    assert node.reports[-1].remaining_count == 1

    previous_tick = node.tick
    previous_state = node.robot.read()
    assert switch(node) == previous_tick + 1
    deliver(node, trajectory(previous_tick))
    assert node.trajectory is None
    assert node.robot.read() == previous_state
    assert node.system0.sample(0.0) == (previous_state[0], 0.0)
    node.control_tick()
    assert node.reports[-1].motion_start_tick == previous_tick + 1
    assert node.reports[-1].waiting_for_chunk
    deliver(node, trajectory(node.tick))
    assert node.trajectory is not None

    assert switch(node, active=False) == node.tick + 1
    node.control_tick()
    assert node.trajectory is None
    assert node.reports[-1].motion_start_tick == 0
    assert not node.reports[-1].waiting_for_chunk


def test_emergency_hold_latches_against_inflight_commands():
    node = execution_loop()
    switch(node)
    node.control_tick()
    deliver(node, trajectory(1))
    node.inbox.put('stop')
    assert switch(node) == 0
    deliver(node, trajectory(1))
    assert node.task_stop.is_set() and not node.active
    assert node.trajectory is None
    assert node.system0.sample(0.0) == (node.robot.read()[0], 0.0)


def test_policy_heartbeat_loss_holds_at_the_control_tick(monkeypatch):
    clock = Mock(return_value=10.0)
    monkeypatch.setattr(integrated_robot, 'monotonic', clock)
    node = execution_loop()
    switch(node)
    node.control_tick()
    deliver(node, trajectory(1))

    clock.return_value = 11.5
    node.control_tick()
    assert node.active and node.reports[-1].remaining_count == 1
    node.heartbeat(None)
    clock.return_value = 13.49
    node.control_tick()
    assert node.active and node.faults.empty()

    hold_position = node.robot.read()[0]
    clock.return_value = 13.5
    node.control_tick()
    assert node.task_stop.is_set() and not node.active
    assert node.trajectory is None
    assert node.reports[-1].motion_start_tick == 0
    assert node.system0.sample(0.0) == (hold_position, 0.0)
    assert node.faults.get_nowait() == 'Policy 心跳超时'

    node.heartbeat(None)
    assert switch(node) == 0
    node.control_tick()
    assert not node.active and node.faults.empty()


def test_policy_heartbeat_timeout_is_disabled_outside_task_mode():
    node = execution_loop()
    node.task_stop = None
    node.active = True
    node.last_policy_heartbeat = 0.0
    node.check_policy_heartbeat()
    assert node.active


@pytest.mark.parametrize('fields', [
    {'observation_id': NOW_NS - PLAN_TIMEOUT_NS},
    {'observation_id': NOW_NS + 1},
    {'expected_count': 1},
    {'request_id': 3},
    {'chunk_id': 0},
    {'times': []},
    {'times': [0.05, 0.1]},
    {'times': [0.0]},
    {'times': [0.05, 0.05], 'positions': [0.1, 0.2]},
    {'times': [float('nan')]},
    {'positions': [float('inf')]},
    {'source_offset': 2**32 - 1, 'times': [0.05, 0.1], 'positions': [0.1, 0.2]},
])
def test_invalid_trajectory_leaves_active_reference_intact(fields):
    node = execution_loop()
    switch(node)
    node.control_tick()
    original = trajectory(1)
    deliver(node, original)
    node.control_tick()

    deliver(node, trajectory(**({'request_id': 2, 'chunk_id': 2} | fields)))
    assert node.trajectory is original
    assert node.elapsed_ticks == 1
    assert node.system0.sample(0.05) == (0.1, 0.0)


def test_nonuniform_waypoints_feedback_and_cumulative_progress():
    node = execution_loop()
    switch(node)
    node.control_tick()
    chunk = trajectory(1, times=[0.004, 0.008, 0.022], positions=[0.01, 0.02, 0.03],
                       source_offset=3)
    deliver(node, chunk)
    assert node.system0.sample(0.0)[0] == node.robot.read()[0]
    node.control_tick()
    feedback = node.reports[-1]
    assert (feedback.executed_count, feedback.total_executed_count) == (2, 2)
    assert (feedback.source_index, feedback.remaining_count) == (4, 1)
    assert feedback.remaining_time_s == pytest.approx(0.012)
    assert feedback.motion_start_tick == 1

    deliver(node, trajectory(1, chunk_id=2, expected_count=2))
    deliver(node, trajectory(2, chunk_id=2, expected_count=0))
    assert node.trajectory is chunk
    for _ in range(3):
        node.control_tick()
    feedback = node.reports[-1]
    assert (feedback.executed_count, feedback.total_executed_count) == (3, 3)
    assert (feedback.remaining_count, feedback.remaining_time_s) == (0, 0.0)
    assert feedback.waiting_for_chunk
    assert (feedback.reference_position, feedback.reference_velocity) == (0.03, 0.0)

    deliver(node, trajectory(node.tick, chunk_id=2, expected_count=3, source_offset=6,
                             times=[0.02]))
    node.control_tick()
    feedback = node.reports[-1]
    assert (feedback.chunk_id, feedback.executed_count, feedback.source_index) == (2, 0, 6)
    assert feedback.total_executed_count == 3
    node.control_tick()
    feedback = node.reports[-1]
    assert (feedback.executed_count, feedback.total_executed_count) == (1, 4)

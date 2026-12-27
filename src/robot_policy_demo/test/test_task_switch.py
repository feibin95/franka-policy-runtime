"""Exercise System 1 task handoffs, inference delay and stale job rejection."""

import asyncio
from concurrent.futures import Future
from unittest.mock import Mock
from uuid import uuid4

from lerobot.inference import ActionChunk as NativeChunk
from lerobot.inference import ActionProvenance
from rclpy.action import GoalResponse
from rclpy.time import Time
from robot_policy_demo.policy_runtime import PolicyRuntime
from robot_policy_demo.trajectory_scheduler import TrajectoryScheduler
from robot_policy_interfaces.action import MoveTo
from robot_policy_interfaces.msg import (
    ActionChunk, ExecutionFeedback, PlanningObservation, TimedTrajectory,
)
from robot_policy_interfaces.srv import SetMotion
import torch


def test_motion_wire_contract_has_no_task_identity():
    for msg in (ActionChunk, PlanningObservation, ExecutionFeedback, TimedTrajectory,
                SetMotion.Request, SetMotion.Response):
        assert 'execution_epoch' not in msg.get_fields_and_field_types()
    assert list(SetMotion.Request.get_fields_and_field_types()) == ['active']


def runtime():
    policy = PolicyRuntime.__new__(PolicyRuntime)
    policy.task_mode = True
    policy.stop_future = None
    policy.execution_epoch = 0
    policy.pending_inferences = []
    policy.observation_count = 0
    policy.inference_delay_ms = 200
    policy.first_response_delay_s = 0.0
    policy.motion_client = Mock()
    policy.motion_client.call_async.side_effect = lambda request: Future()
    policy.chunk_size = 50
    policy.worker = Mock()
    policy.worker.submit.side_effect = lambda *a, **kw: Future()
    policy.active_goal = None
    policy.scheduler = TrajectoryScheduler()
    policy.chunk_type = ActionChunk
    policy.action_pub = Mock()
    policy.planning_pub = Mock()
    policy.raw_pub = Mock()
    policy.trajectory_pub = Mock()
    policy.get_logger = Mock()
    policy.get_clock = Mock()
    policy.get_clock.return_value.now.return_value = Time(seconds=10)
    return policy


def prediction(delta=.01):
    return NativeChunk(None, torch.full((50, 1), delta, dtype=torch.float64),
                       ActionProvenance(0., ''), 50)


def frame(tick, start, position=0.0):
    return ExecutionFeedback(control_tick=tick, motion_start_tick=start, position=position,
                             timestamp=Time(seconds=10).to_msg())


def start(policy, position):
    goal = MoveTo.Goal(position_m=position)
    assert policy.check_goal(goal) == GoalResponse.ACCEPT
    handle = Mock(request=goal)
    handle.goal_id.uuid = uuid4().bytes
    policy.accept_goal(handle)
    return policy.execution_epoch


def settle(policy, tick):
    handle = policy.active_goal
    target = handle.request.position_m
    for i in range(tick, tick + 51):
        policy.on_feedback(frame(i, policy.first_tick, target))
    assert not policy.motion_client.call_async.call_args.args[0].active
    policy.motion_future.set_result(SetMotion.Response(first_tick=tick + 51))
    policy.on_feedback(frame(tick + 51, 0, target))
    assert asyncio.run(policy.execute_goal(handle)).holding
    handle.succeed.assert_called_once()


def test_goal_change_drops_pending_and_late_inference():
    """Early feedback can race the reply, and an old job can still return later."""
    policy = runtime()
    first = start(policy, 3.0)
    policy.motion_future.set_result(SetMotion.Response(first_tick=1))
    old = frame(25, 1)
    policy.on_feedback(old)
    _, old_job = policy.pending_inferences[0]
    settle(policy, 26)
    second = start(policy, 1.0)
    assert second != first
    assert not policy.pending_inferences
    policy.on_feedback(frame(80, 80))
    policy.on_feedback(old)
    assert not policy.pending_inferences
    policy.motion_future.set_result(SetMotion.Response(first_tick=80))
    policy.on_feedback(old)
    policy.publish_action(*old_job, prediction())
    policy.action_pub.publish.assert_not_called()
    policy.trajectory_pub.publish.assert_not_called()
    assert len(policy.pending_inferences) == 1
    _, (_, obs, target, epoch) = policy.pending_inferences[0]
    assert (obs.request_id, target, epoch) == (80, 1.0, second)
    settle(policy, 81)
    assert not policy.pending_inferences


def test_duplicate_or_concurrent_goal_cannot_restart_motion():
    policy = runtime()
    start(policy, 3.0)
    for target in (3.0, 1.0):
        assert policy.check_goal(MoveTo.Goal(position_m=target)) == GoalResponse.REJECT
    policy.motion_client.call_async.assert_called_once()


def test_adapter_replacement_reuses_scheduler_and_trajectory_contract():
    policy = runtime()
    policy.inference_delay_ms = 0
    start(policy, 1.0)
    policy.motion_future.set_result(SetMotion.Response(first_tick=10))
    policy.on_feedback(frame(10, 10, 3.0))
    snapshot = policy.worker.submit.call_args.args[0]
    assert snapshot.observation_id == '10'
    assert snapshot.capture_time == policy.scheduler.pending.executed_monotonic_ns / 1e9
    assert snapshot.features['observation.state'].tolist() == [3.0]
    assert snapshot.features['observation.environment_state'].tolist() == [1.0]
    policy.trajectory_pub.publish.assert_not_called()
    policy.pending_inferences[0][0].set_result(prediction(-.01))
    policy.finish_inferences()
    sent = policy.trajectory_pub.publish.call_args.args[0]
    assert isinstance(sent, TimedTrajectory)
    assert len(sent.positions) == 10 and sent.positions[0] == 2.99
    assert sent.times[0] == 0.05 and sent.times[-1] == 0.5
    assert sent.observation_id == 10_000_000_000
    assert policy.scheduler.pending is not None
    settle(policy, 11)
    start(policy, 10.0)
    assert policy.scheduler.pending is None
    policy.dispatch()
    policy.trajectory_pub.publish.assert_called_once()


def test_expired_result_keeps_original_stamp_and_requests_new_feedback():
    policy = runtime()
    start(policy, 1.0)
    policy.motion_future.set_result(SetMotion.Response(first_tick=1))
    policy.on_feedback(frame(1, 1))
    policy.get_clock.return_value.now.return_value = Time(seconds=13)
    policy.publish_action(*policy.pending_inferences.pop()[1], prediction())
    policy.trajectory_pub.publish.assert_not_called()
    assert policy.action_pub.publish.call_args.args[0].observation_id == 10_000_000_000
    policy.on_feedback(frame(2, 1))
    assert policy.scheduler.pending.control_tick == 2


def test_standalone_stop_and_reset_discard_inflight_inference():
    policy = runtime()
    policy.task_mode = False
    policy.first_tick = None
    policy.target_x = 10.0
    policy.on_feedback(frame(10, 10))
    _, old_job = policy.pending_inferences[0]
    policy.on_feedback(frame(12, 0))
    assert not policy.pending_inferences and policy.scheduler.pending is None
    policy.on_feedback(frame(15, 15))
    policy.publish_action(*old_job, prediction())
    policy.trajectory_pub.publish.assert_not_called()
    assert policy.scheduler.pending.control_tick == 15


def test_dispatch_reuses_prediction_when_delivery_crosses_a_target(monkeypatch):
    """A prediction after A5 is first aligned at A7, then corrected at A8."""
    clock = Mock(side_effect=[0, 200_000_000, 450_000_000, 550_000_000])
    monkeypatch.setattr('robot_policy_demo.policy_runtime.monotonic_ns', clock)
    policy = runtime()
    start(policy, 3.0)
    policy.motion_future.set_result(SetMotion.Response(first_tick=1))
    policy.on_feedback(frame(1, 1))
    policy.publish_action(*policy.pending_inferences.pop()[1], prediction())

    def active(tick, consumed):
        report = frame(tick, 1, 0.02)
        report.request_id = 1
        report.executed_count = report.total_executed_count = consumed
        report.remaining_count = 10 - consumed
        report.remaining_time_s = report.remaining_count * 0.05
        policy.on_feedback(report)

    active(26, 5)
    active(36, 7)
    policy.publish_action(*policy.pending_inferences.pop()[1], prediction())
    active(41, 8)
    active(42, 8)
    confirmed = frame(43, 1)
    confirmed.request_id = 26
    confirmed.total_executed_count = 8
    confirmed.remaining_count = 10
    confirmed.remaining_time_s = 0.49
    policy.on_feedback(confirmed)
    sent = [call.args[0] for call in policy.trajectory_pub.publish.call_args_list]
    assert [(t.request_id, t.expected_count, t.source_offset) for t in sent] == [
        (1, 0, 0), (26, 7, 2), (26, 8, 3)]
    assert sent[1].positions[1:] == sent[2].positions[:-1]
    assert policy.action_pub.publish.call_count == 2
    assert policy.scheduler.pending is None


def test_late_running_future_cannot_replace_current_plan():
    policy = runtime()
    start(policy, 3.0)
    policy.motion_future.set_result(SetMotion.Response(first_tick=1))
    policy.on_feedback(frame(1, 1))
    old = policy.pending_inferences[0][0]
    assert old.set_running_or_notify_cancel()
    settle(policy, 2)
    start(policy, 1.0)
    policy.motion_future.set_result(SetMotion.Response(first_tick=60))
    policy.on_feedback(frame(60, 60))
    old.set_result([[[100.0]] * 50])
    policy.finish_inferences()
    policy.action_pub.publish.assert_not_called()
    policy.trajectory_pub.publish.assert_not_called()
    policy.pending_inferences[0][0].set_result(prediction())
    policy.finish_inferences()
    policy.trajectory_pub.publish.assert_called_once()
    assert policy.trajectory_pub.publish.call_args.args[0].request_id == 60


def test_worker_failure_holds_robot_before_any_invalid_trajectory():
    policy = runtime()
    policy.stop_client = Mock()
    start(policy, 3.0)
    policy.motion_future.set_result(SetMotion.Response(first_tick=1))
    policy.on_feedback(frame(1, 1))
    policy.pending_inferences[0][0].set_exception(RuntimeError('processor failed'))
    policy.finish_inferences()
    policy.stop_client.call_async.assert_called_once()
    assert 'processor failed' in policy.stop_reason
    policy.trajectory_pub.publish.assert_not_called()
    assert not policy.pending_inferences


def test_nonfinite_prediction_never_reaches_system0():
    policy = runtime()
    policy.stop_client = Mock()
    start(policy, 1.0)
    policy.motion_future.set_result(SetMotion.Response(first_tick=1))
    policy.on_feedback(frame(1, 1))
    policy.pending_inferences[0][0].set_result(prediction(float('nan')))
    policy.finish_inferences()
    policy.trajectory_pub.publish.assert_not_called()
    assert 'non-finite' in policy.stop_reason

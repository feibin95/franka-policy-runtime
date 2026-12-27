"""Check MoveTo completion, cancellation and faults at the System 1 boundary."""

import asyncio
from unittest.mock import Mock

import pytest
from rclpy.action import CancelResponse, GoalResponse
from rclpy.task import Future
from robot_policy_demo.policy_runtime import PolicyRuntime
from robot_policy_interfaces.action import MoveTo
from robot_policy_interfaces.msg import ExecutionFeedback
from robot_policy_interfaces.srv import SetMotion
from std_msgs.msg import String
from std_srvs.srv import Trigger


@pytest.fixture
def policy():
    node = PolicyRuntime.__new__(PolicyRuntime)
    node.task_mode = True
    node.get_logger = Mock()
    node.action_server = Mock()
    node.active_goal = None
    node.stop_future = None
    node.heartbeat_pub = Mock()
    node.scheduler = Mock()
    node.scheduler.observe.return_value = False
    node.dispatch = Mock()
    node.pending_inferences = []
    node.motion_client = Mock()
    node.motion_client.call_async.side_effect = lambda request: Future()
    node.stop_client = Mock()
    node.stop_client.call_async.return_value = Future()
    return node


def begin(node):
    handle = Mock(request=MoveTo.Goal(position_m=3.0), is_cancel_requested=False)
    handle.goal_id.uuid = bytes(range(16))
    node.accept_goal(handle)
    handle.execute.assert_called_once()
    return handle


def frame(tick, start=10, position=3.0, velocity=0.0):
    return ExecutionFeedback(control_tick=tick, motion_start_tick=start,
                             position=position, velocity=velocity)


@pytest.mark.parametrize('position', [-0.1, 10.1, float('nan'), float('inf'), -float('inf')])
def test_axis_limits_also_apply_to_direct_action_clients(policy, position):
    assert policy.check_goal(MoveTo.Goal(position_m=position)) == GoalResponse.REJECT
    for target in (0.0, 10.0):
        assert policy.check_goal(MoveTo.Goal(position_m=target)) == GoalResponse.ACCEPT
    policy.motion_client.call_async.assert_not_called()


@pytest.mark.parametrize('early_hold', [True, False])
def test_only_settled_motion_and_confirmed_hold_complete_the_action(policy, early_hold):
    handle = begin(policy)
    policy.on_feedback(frame(10))
    policy.motion_future.set_result(SetMotion.Response(first_tick=10))
    policy.on_feedback(frame(11, start=4))
    policy.on_feedback(frame(10))
    policy.on_feedback(frame(11, velocity=0.03))
    for tick in range(12, 62):
        policy.on_feedback(frame(tick))
    assert not policy.goal_done.done()
    policy.motion_client.call_async.assert_called_once()
    policy.on_feedback(frame(62))
    assert not policy.motion_client.call_async.call_args.args[0].active
    assert not policy.goal_done.done()
    samples = [call.args[0] for call in handle.publish_feedback.call_args_list]
    assert [f.control_tick for f in samples] == list(range(10, 63))
    assert samples[1].velocity == 0.03
    assert policy.check_goal(handle.request) == GoalResponse.REJECT

    holding = frame(65, start=0, position=2.999)
    if early_hold:
        policy.on_feedback(holding)
        assert not policy.goal_done.done()
    policy.motion_future.set_result(SetMotion.Response(first_tick=65))
    if not early_hold:
        policy.on_feedback(frame(64, start=0))
        policy.on_feedback(frame(65, start=10))
        assert not policy.goal_done.done()
        policy.on_feedback(holding)
    assert policy.goal_done.done()
    result = asyncio.run(policy.execute_goal(handle))
    handle.succeed.assert_called_once()
    assert result.holding and result.has_position and result.actual_position == 2.999
    assert policy.active_goal is None
    assert policy.check_goal(handle.request) == GoalResponse.ACCEPT


def test_cancellation_waits_for_stop_and_ignores_late_frames(policy):
    handle = begin(policy)
    ack = policy.motion_future
    assert policy.cancel_goal(Mock()) == CancelResponse.REJECT
    assert policy.cancel_goal(handle) == CancelResponse.ACCEPT
    handle.is_cancel_requested = True
    ack.set_result(SetMotion.Response(first_tick=10))
    policy.on_feedback(frame(10))
    handle.publish_feedback.assert_not_called()
    assert policy.cancel_goal(handle) == CancelResponse.REJECT
    # Drive the coroutine once to prove it suspends until the stop reply.
    execution = policy.execute_goal(handle)
    assert execution.send(None) is policy.stop_future
    handle.canceled.assert_not_called()
    policy.stop_future.set_result(Trigger.Response(success=True))
    with pytest.raises(StopIteration) as done:
        execution.send(None)
    result = done.value.value
    assert result.holding and not result.has_position
    handle.canceled.assert_called_once()
    handle.succeed.assert_not_called()
    assert policy.check_goal(handle.request) == GoalResponse.REJECT


@pytest.mark.parametrize('when', ['motion', 'hold', 'progress'])
def test_stale_or_stalled_feedback_aborts(policy, monkeypatch, when):
    now = 0.0
    monkeypatch.setattr('robot_policy_demo.policy_runtime.monotonic', lambda: now)
    handle = begin(policy)
    policy.motion_future.set_result(SetMotion.Response(first_tick=10))
    if when == 'hold':
        for tick in range(10, 61):
            policy.on_feedback(frame(tick))
    if when == 'progress':
        for now in range(11):
            policy.on_feedback(frame(10 + now, position=0.0))
            policy.publish_heartbeat()
    else:
        now = 2.0
        policy.publish_heartbeat()
    policy.stop_future.set_result(Trigger.Response(success=True))
    result = asyncio.run(policy.execute_goal(handle))
    assert result.reason == ('无进展' if when == 'progress' else '反馈超时')
    assert result.holding
    handle.abort.assert_called_once()


@pytest.mark.parametrize('fault', ['alarm', 'motion', 'invalid', 'drift'])
def test_abort_is_latched_and_missing_ack_never_confirms_hold(policy, fault):
    handle = begin(policy)
    policy.motion_future.set_result(SetMotion.Response(first_tick=0 if fault == 'motion' else 10))
    if fault == 'alarm':
        policy.on_fault(String(data='control loop exited'))
    elif fault == 'invalid':
        policy.on_feedback(frame(10, velocity=float('nan')))
    elif fault == 'drift':
        for tick in range(10, 61):
            policy.on_feedback(frame(tick))
        policy.motion_future.set_result(SetMotion.Response(first_tick=61))
        policy.on_feedback(frame(61, start=0, position=2.8))
    reason = policy.stop_reason
    policy.on_fault(String(data='secondary fault'))
    policy.stop_deadline = 0.0
    policy.publish_heartbeat()
    result = asyncio.run(policy.execute_goal(handle))
    handle.abort.assert_called_once()
    assert not result.holding and result.reason == reason
    assert not asyncio.run(policy.stop(None, Trigger.Response())).success
    policy.stop_client.call_async.assert_called_once()
    policy.heartbeat_pub.publish.assert_called_once()

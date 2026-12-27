"""Exercise the caller's Action result and cancellation contract without DDS."""

from concurrent.futures import Future
import re
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
import pytest
from robot_policy_demo import motion_client
from robot_policy_interfaces.action import MoveTo
from std_srvs.srv import Trigger


def resolved(result):
    future = Future()
    future.set_result(result)
    return future


def terminal(status, holding=True, position=3.0, reason=''):
    return SimpleNamespace(status=status, result=MoveTo.Result(
        holding=holding, has_position=position is not None,
        actual_position=position if position is not None else 0.0, reason=reason))


@pytest.fixture
def client(monkeypatch):
    action = Mock()
    stop = Mock()
    logger = Mock()
    monkeypatch.setattr(motion_client.Node, '__init__', lambda self, name: None)
    monkeypatch.setattr(motion_client.Node, 'create_client', Mock(return_value=stop))
    monkeypatch.setattr(motion_client.Node, 'get_logger', Mock(return_value=logger))
    monkeypatch.setattr(motion_client, 'ActionClient', Mock(return_value=action))
    now = Mock(return_value=0.0)
    monkeypatch.setattr(motion_client, 'monotonic', now)

    def advance(node, timeout_sec):
        now.return_value += timeout_sec

    monkeypatch.setattr(motion_client.rclpy, 'spin_once', advance)
    node = motion_client.MotionClient()
    assert motion_client.ActionClient.call_args.args == (node, MoveTo, '/policy/move_to')
    return node, action, stop, logger, now


def accept(action, result_future):
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = result_future
    action.send_goal_async.return_value = resolved(handle)
    return handle


def test_two_goals_finish_with_confirmed_hold(client):
    node, action, stop, logger, _ = client
    accept(action, resolved(terminal(GoalStatus.STATUS_SUCCEEDED)))
    assert node.ready()
    assert not node.finish_task()
    first = node.move_to(3.0, 5.0)
    second = node.move_to(1.0, 5.0)
    assert first['status'] == second['status'] == 'succeeded'
    assert first['actual_m'] == 3.0 and second['target_m'] == 1.0
    assert re.fullmatch('[0-9a-f]{32}', first['goal_id'])
    assert second['goal_id'] != first['goal_id']
    for call, report in zip(action.send_goal_async.call_args_list, (first, second)):
        assert call.args[0].position_m == report['target_m']
        assert bytes(call.kwargs['goal_uuid'].uuid).hex() == report['goal_id']
    assert node.finish_task()
    assert node.move_to(2.0, 5.0)['status'] == 'rejected'
    assert action.send_goal_async.call_count == 2
    logger.info.assert_any_call('Policy 已确认进入位置保持')
    stop.call_async.assert_not_called()


@pytest.mark.parametrize(('status', 'holding', 'expected'), [
    (GoalStatus.STATUS_ABORTED, True, 'failed'),
    (GoalStatus.STATUS_ABORTED, False, 'failed'),
    (GoalStatus.STATUS_CANCELED, True, 'cancelled'),
    (GoalStatus.STATUS_SUCCEEDED, False, 'failed'),
])
def test_terminal_failure_preserves_server_stop_result(client, status, holding, expected):
    node, action, stop, _, _ = client
    handle = accept(action, resolved(terminal(status, holding, None, 'drive fault')))
    result = node.move_to(3.0, 5.0)
    assert result['status'] == expected
    assert result['actual_m'] is None and result['reason'] == 'drive fault'
    assert result['stop_confirmed'] is holding
    assert node.cancel_task('task failed') is holding
    assert not node.finish_task()
    handle.cancel_goal_async.assert_not_called()
    stop.call_async.assert_not_called()


def test_rejected_goal_never_stops_another_task(client):
    node, action, stop, _, _ = client
    action.send_goal_async.return_value = resolved(Mock(accepted=False))
    result = node.move_to(3.0, 5.0)
    assert result['status'] == 'rejected' and result['stop_confirmed'] is None
    assert not node.cancel_task('task failed')
    stop.call_async.assert_not_called()


@pytest.mark.parametrize('status', ['timeout', 'cancelled'])
def test_interrupted_motion_waits_for_result_without_reversing_failure(client, status):
    node, action, stop, _, _ = client
    pending = Future()
    handle = accept(action, pending)
    handle.cancel_goal_async.side_effect = lambda: pending.set_result(
        terminal(GoalStatus.STATUS_SUCCEEDED))
    cancelled = (lambda: handle.get_result_async.called) if status == 'cancelled' else None
    result = node.move_to(3.0, 1.0, cancelled=cancelled)
    assert result['status'] == status and result['reason']
    assert result['actual_m'] == 3.0 and result['stop_confirmed']
    assert not node.finish_task()
    handle.cancel_goal_async.assert_called_once()
    stop.call_async.assert_not_called()


@pytest.mark.parametrize('accepted', [True, False])
@pytest.mark.parametrize('stop_reply', [True, False, None])
def test_missing_action_reply_uses_bounded_stop_fallback(client, accepted, stop_reply):
    node, action, stop, _, _ = client
    if accepted:
        handle = accept(action, Future())
    else:
        action.send_goal_async.return_value = Future()
    stop.call_async.return_value = (Future() if stop_reply is None
                                    else resolved(Trigger.Response(success=stop_reply)))
    result = node.move_to(3.0, 1.0)
    assert result['status'] == 'timeout' and result['actual_m'] is None
    assert result['stop_confirmed'] is stop_reply
    assert result['elapsed_s'] <= 1.0 + 2 * node.RESPONSE_TIMEOUT + 1e-8
    assert node.move_to(2.0, 5.0)['status'] == 'rejected'
    assert action.send_goal_async.call_count == 1
    stop.call_async.assert_called_once()
    if accepted:
        handle.cancel_goal_async.assert_called_once()


def test_caller_can_cancel_before_first_goal(client):
    node, action, stop, _, _ = client
    stop.call_async.return_value = resolved(Trigger.Response(success=True))
    assert node.cancel_task('规划器连接中断')
    assert node.failure == '规划器连接中断'
    action.send_goal_async.assert_not_called()
    stop.call_async.assert_called_once()


def test_late_rejection_does_not_trigger_stop(client, monkeypatch):
    node, action, stop, _, now = client
    pending = Future()
    action.send_goal_async.return_value = pending

    def reject_after_move_deadline(node, timeout_sec):
        now.return_value += timeout_sec
        if now.return_value > 1.0:
            pending.set_result(Mock(accepted=False))

    monkeypatch.setattr(motion_client.rclpy, 'spin_once', reject_after_move_deadline)
    result = node.move_to(3.0, 1.0)
    assert result['status'] == 'timeout' and result['stop_confirmed'] is None
    assert not node.cancel_task('task failed')
    stop.call_async.assert_not_called()


def test_unknown_action_result_uses_stop_fallback(client):
    node, action, stop, _, _ = client
    handle = accept(action, resolved(terminal(GoalStatus.STATUS_UNKNOWN)))
    stop.call_async.return_value = resolved(Trigger.Response(success=True))
    result = node.move_to(3.0, 1.0)
    assert result['status'] == 'failed' and result['stop_confirmed']
    handle.cancel_goal_async.assert_called_once()
    stop.call_async.assert_called_once()


@pytest.mark.parametrize('position', [None, float('nan')])
def test_no_success_without_measured_position(client, position):
    node, action, *_ = client
    accept(action, resolved(terminal(GoalStatus.STATUS_SUCCEEDED, position=position)))
    result = node.move_to(3.0, 5.0)
    assert result['status'] == 'failed' and result['actual_m'] is None
    assert not node.finish_task()

"""Exercise real DDS acceptance, progress, single-goal exclusivity and cancellation."""
from time import monotonic

from action_msgs.msg import GoalStatus
import rclpy
from robot_policy_interfaces.action import MoveTo

from run_demo import demo_parser, run_demo


def check(node):
    def get(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
        assert future.done()
        return future.result()

    received = []

    def request(x):
        return get(node.client.send_goal_async(
            MoveTo.Goal(position_m=x), feedback_callback=received.append))

    assert not request(10.1).accepted
    active = request(3.0)
    assert active.accepted
    uuid = bytes(active.goal_id.uuid).hex()
    result = active.get_result_async()
    assert not request(1.0).accepted
    deadline = monotonic() + 4
    while monotonic() < deadline:
        if len(received) >= 25 and received[-1].feedback.position > 0.0:
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    ticks = [msg.feedback.control_tick for msg in received]
    assert len(ticks) >= 25 and ticks == sorted(set(ticks))
    assert all(msg.goal_id == active.goal_id for msg in received)
    assert received[-1].feedback.position > 0.0
    cancelled = get(active.cancel_goal_async())
    assert [item.goal_id for item in cancelled.goals_canceling] == [active.goal_id]
    terminal = get(result)
    assert terminal.status == GoalStatus.STATUS_CANCELED
    assert terminal.result.holding and terminal.result.has_position
    assert not request(10.0).accepted
    print(f'PASS UUID={uuid} samples={len(ticks)} rejected invalid/busy/after abort '
          f'status=CANCELED holding=True x={terminal.result.actual_position:.6f}')
    return 0


if __name__ == '__main__':
    parser = demo_parser(__doc__)
    raise SystemExit(run_demo(parser, parser.parse_args(), check))

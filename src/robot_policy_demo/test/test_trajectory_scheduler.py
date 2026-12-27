"""Use execution feedback to exercise the rolling scheduler independently of ROS."""

from types import SimpleNamespace

import pytest
from robot_policy_demo.legacy_policy import LegacyPolicy
from robot_policy_demo.trajectory_scheduler import TrajectoryScheduler


def report(tick, consumed=0, count=10, *, request_id=1, total=None, position=0.0):
    return SimpleNamespace(control_tick=tick, executed_count=consumed,
                           remaining_count=count - consumed, request_id=request_id,
                           remaining_time_s=(count - consumed) * 0.05,
                           total_executed_count=consumed if total is None else total,
                           position=position)


def start(scheduler, length=50, inference_s=0.2):
    assert scheduler.observe(report(1, count=0, request_id=0))
    scheduler.submit(1, [0.01] * length, inference_s)
    return scheduler.next_window()


@pytest.mark.parametrize('length,horizon,expected', [(6, 5, 5), (50, 10, 10), (3, 10, 3)])
def test_windows_are_limited_by_horizon(length, horizon, expected):
    scheduler = TrajectoryScheduler(horizon=horizon)
    times, positions, skip = start(scheduler, length)
    assert skip == 0 and len(positions) == len(times) == expected
    assert times[-1] == pytest.approx(expected * 0.05)
    assert positions[-1] == pytest.approx(expected * 0.01)
    assert scheduler.latest.total_executed_count == 0
    assert scheduler.next_window() is None


def test_async_triggers_once_on_consumption_and_keeps_original_source():
    scheduler = TrajectoryScheduler()
    start(scheduler)
    for tick in range(1, 26):
        due = scheduler.observe(report(tick + 1, tick // 5, position=tick * 0.002))
        assert due == (tick == 25)
    assert not scheduler.observe(report(26, 5))
    assert not scheduler.observe(report(25, 4))
    assert not scheduler.observe(report(36, 7))
    scheduler.submit(26, [0.01] * 50, 0.2)
    times, positions, skip = scheduler.next_window()
    assert skip == 2 and len(positions) == 10
    assert (positions[0], positions[-1]) == pytest.approx((0.08, 0.17))
    assert times == pytest.approx([i * .05 for i in range(1, 11)])
    assert not scheduler.observe(report(37, 0, request_id=26, total=7))
    assert scheduler.pending is None and scheduler.candidate is None


def test_realign_if_delivery_crosses_a_waypoint_without_repeating_prediction():
    scheduler = TrajectoryScheduler()
    start(scheduler)
    assert scheduler.observe(report(26, 5))
    assert not scheduler.observe(report(36, 7))
    scheduler.submit(26, [0.01] * 50, 0.2)
    assert scheduler.next_window()[2] == 2
    assert not scheduler.observe(report(37, 7))
    assert scheduler.next_window() is None
    assert not scheduler.observe(report(41, 8))
    _, positions, skip = scheduler.next_window()
    assert skip == 3 and positions[0] == pytest.approx(0.04)
    assert not scheduler.observe(report(42, 0, request_id=26, total=8))
    assert scheduler.next_window() is None


@pytest.mark.parametrize('delay, tick', [(0, 45), (0.1, 35), (0.2, 25), (0.4, 5), (0.8, 1)])
def test_time_budget_fires_once_and_never_expands_the_window(delay, tick):
    scheduler = TrajectoryScheduler()
    start(scheduler, inference_s=delay)
    assert scheduler.lead_s == pytest.approx(min(0.5, delay + 0.05))
    requests = []
    for step in range(1, 66):
        sample = report(1 + step, min(10, step // 5))
        sample.remaining_time_s = max(0.0, 0.5 - step * 0.01)
        if scheduler.observe(sample):
            requests.append(step)
    assert requests == [tick]
    # The result arrives 30 ms after our last feedback sample.
    warm_s = (65 - tick) * .01 + .03
    scheduler.submit(1 + tick, [0.01] * 50, warm_s)
    times, positions, skip = scheduler.next_window()
    assert skip == 10 - tick // 5
    assert len(positions) == len(times) == 10 and times[-1] == 0.5
    assert scheduler.lead_s == pytest.approx(min(.5, warm_s + .05))


def test_budget_uses_time_between_waypoints():
    scheduler = TrajectoryScheduler()
    start(scheduler, inference_s=0.126)
    before = report(33, 6)
    before.remaining_time_s = 0.18
    assert not scheduler.observe(before)
    after = report(34, 6)
    after.remaining_time_s = 0.17
    assert scheduler.observe(after)


def test_empty_window_requests_another_frame_without_replacing_current_trajectory():
    scheduler = TrajectoryScheduler(horizon=3)
    start(scheduler)
    assert scheduler.observe(report(6, 1, 3))
    assert not scheduler.observe(report(16, 3, 3))
    scheduler.submit(6, [5.0], 0.1)
    assert scheduler.next_window() is None
    assert scheduler.observe(report(17, 3, 3))
    assert not scheduler.observe(report(18, 3, 3))


def test_late_result_cannot_replace_a_new_request():
    scheduler = TrajectoryScheduler()
    start(scheduler)
    scheduler.reset()
    assert scheduler.observe(report(31, request_id=0, count=0))
    scheduler.submit(1, [99.0], 0.1)
    assert scheduler.next_window() is None
    scheduler.submit(31, [-.01] * 50, .1)
    assert scheduler.next_window()[1][0] == pytest.approx(-.01)


def test_legacy_fixture_emits_relative_steps_and_stops_at_goal():
    adapter = LegacyPolicy()
    assert adapter.predict(3.0, 1.0) == pytest.approx([-0.01] * 50)
    assert adapter.predict(0.0, 0.025) == pytest.approx([0.01, 0.01, 0.005] + [0.0] * 47)


def test_refill_excludes_cold_start_and_reserves_slowest_warm_result():
    scheduler = TrajectoryScheduler()
    start(scheduler, inference_s=.8)
    assert scheduler.latest.total_executed_count == 0
    # The first replacement can be requested before the first target is consumed.
    assert scheduler.observe(report(2))
    scheduler.submit(2, [.01] * 50, .18)
    assert scheduler.lead_s == pytest.approx(.23)
    assert scheduler.next_window()[2] == 0
    assert scheduler.observe(report(32, 6, request_id=2))
    scheduler.submit(32, [.01] * 50, .02)
    assert scheduler.lead_s == pytest.approx(.23)
    assert scheduler.latest.total_executed_count == 6


def test_changed_parent_trajectory_rejects_a_prediction_in_flight():
    scheduler = TrajectoryScheduler()
    start(scheduler)
    assert scheduler.observe(report(26, 5))
    assert not scheduler.observe(report(27, 0, total=5, request_id=999))
    scheduler.submit(26, [.01] * 50, .2)
    assert scheduler.next_window() is None
    assert scheduler.observe(report(28, 0, total=5, request_id=999))


def test_sparse_feedback_skips_elapsed_targets_even_with_tracking_error():
    scheduler = TrajectoryScheduler()
    start(scheduler)
    assert scheduler.observe(report(26, 5, position=1.0))
    # No intermediate reports. Four waypoints elapsed, even if the axis is lagging.
    assert not scheduler.observe(report(46, 9, position=1.01))
    scheduler.submit(26, [.01, .02, .03, .04] + [.005] * 46, .2)
    _, positions, skip = scheduler.next_window()
    assert skip == 4 and len(positions) == 10
    assert positions[0] == pytest.approx(1.105)
    assert not scheduler.observe(report(47, 0, total=9, request_id=26))
    assert scheduler.candidate is None

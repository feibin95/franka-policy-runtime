# Copyright 2026
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for goal arrival and fault detection from execution feedback."""

from types import SimpleNamespace

import pytest

from robot_policy_demo.goal_monitor import GoalMonitor


def feedback(tick, position=0.01, velocity=-0.01):
    """Build feedback with queue and reference values unrelated to settling."""
    return SimpleNamespace(
        control_tick=tick,
        position=position,
        velocity=velocity,
        remaining_count=1000,
        reference_position=1000.0,
    )


@pytest.mark.parametrize('target', [float('nan'), float('inf'), float('-inf')])
def test_reject_nonfinite_target(target):
    """A movement target must be finite."""
    with pytest.raises(ValueError):
        GoalMonitor(target, 0.0)


def test_goal_requires_half_second_from_first_feedback():
    """A new goal starts its dwell at the first accepted tick."""
    monitor = GoalMonitor(3.0, 0.0)
    assert monitor.latest is None
    first_tick = 100_000
    for offset in range(50):
        assert monitor.observe(feedback(first_tick + offset, position=3.0), offset / 100)
        assert not monitor.settled
    last_report = feedback(first_tick + 50, position=3.0)
    assert monitor.observe(last_report, 0.51)
    assert monitor.settled
    assert not monitor.observe(feedback(first_tick + 51, position=4.0), 0.52)
    assert monitor.latest is last_report
    assert monitor.fault(100.0) == ''


def test_gap_restarts_dwell_and_ignores_stale_feedback():
    """Missing ticks break settling and stale samples leave it unchanged."""
    monitor = GoalMonitor(0.0, 0.0)
    for tick in range(1, 50):
        assert monitor.observe(feedback(tick), tick / 100)

    for tick in range(51, 101):
        assert monitor.observe(feedback(tick), tick / 100)
        assert not monitor.observe(feedback(tick, position=9.0), tick / 100)
        assert not monitor.observe(feedback(tick - 1, position=9.0), tick / 100)
        assert not monitor.settled
    assert monitor.observe(feedback(101), 1.01)
    assert monitor.settled


def test_configured_control_period_changes_required_tick_span():
    """The same dwell time can span fewer ticks at a slower control rate."""
    monitor = GoalMonitor(0.0, 0.0, dt=0.25)
    assert monitor.observe(feedback(20), 0.0)
    assert monitor.observe(feedback(21), 0.25)
    assert not monitor.settled
    assert monitor.observe(feedback(22), 0.5)
    assert monitor.settled


@pytest.mark.parametrize('position, velocity', [(0.02, 0.0), (0.0, 0.02)])
def test_outside_tolerance_restarts_dwell(position, velocity):
    """Either measured position or measured speed can break settling."""
    monitor = GoalMonitor(0.0, 0.0)
    for tick in range(1, 51):
        assert monitor.observe(feedback(tick), tick / 100)
    assert monitor.observe(feedback(51, position, velocity), 0.51)

    for tick in range(52, 102):
        assert monitor.observe(feedback(tick), tick / 100)
        assert not monitor.settled
    assert monitor.observe(feedback(102), 1.02)
    assert monitor.settled


def test_feedback_timeout_uses_last_new_valid_report():
    """Invalid ticks, non-finite values, and old ticks cannot refresh the timer."""
    monitor = GoalMonitor(0.0, 4.0)
    assert monitor.fault(5.99) == ''
    assert monitor.fault(6.0) == '反馈超时'

    last_report = feedback(10)
    assert monitor.observe(last_report, 5.0)
    assert not monitor.observe(feedback(11, position=float('nan')), 6.5)
    assert not monitor.observe(feedback(11, velocity=float('inf')), 6.5)
    assert not monitor.observe(feedback(-1), 6.5)
    assert not monitor.observe(feedback(11.5), 6.5)
    assert not monitor.observe(feedback(10), 6.5)
    assert not monitor.observe(feedback(9), 6.5)
    assert monitor.latest is last_report
    assert monitor.fault(6.99) == ''
    assert monitor.fault(7.0) == '反馈超时'


def test_stationary_or_retreating_robot_has_no_progress():
    """Fresh samples and motion away from the goal cannot clear a stalled timer."""
    monitor = GoalMonitor(3.0, 0.0)
    for tick in range(10):
        assert monitor.observe(feedback(tick, position=-0.5 * tick), float(tick))
        assert monitor.fault(float(tick)) == ''
    assert monitor.observe(feedback(10, position=0.0009), 10.0)
    assert monitor.fault(10.0) == '无进展'


def test_small_improvements_accumulate():
    """Sub-millimetre steps regularly accumulate into measurable progress."""
    monitor = GoalMonitor(1.0, 0.0)
    for tick in range(30):
        assert monitor.observe(feedback(tick, position=0.0002 * tick), float(tick))
        assert monitor.fault(float(tick)) == ''


def test_final_hold_confirms_first_valid_report():
    """Final hold confirms after the first valid feedback sample."""
    monitor = GoalMonitor(None, 0.0)
    assert not monitor.observe(feedback(2, velocity=float('nan')), 0.2)
    assert not monitor.settled
    assert monitor.fault(2.0) == '反馈超时'
    last_report = feedback(3, position=10.0, velocity=0.1)
    assert monitor.observe(last_report, 2.1)
    assert monitor.latest is last_report
    assert monitor.settled
    assert monitor.fault(100.0) == ''

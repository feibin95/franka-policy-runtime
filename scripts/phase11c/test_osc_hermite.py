"""The OSC experiment only smooths XYZ. No extra controller or policy steps."""
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from scripts.phase11c.osc_hermite import DT, TICKS, OscTrial, segment


def test_constant_speed_and_exact_target():
    velocity = np.array([.2, -.2, .1])
    goal = velocity * DT * TICKS
    positions, final = segment(np.zeros(3), velocity, goal, goal * 2)
    np.testing.assert_allclose(positions, np.arange(1, 26)[:, None] * DT * velocity)
    np.testing.assert_array_equal(positions[-1], goal)
    np.testing.assert_allclose(final, velocity)


def test_missing_or_reversing_preview():
    p = np.zeros(3)
    target = np.array([.01, -.01, 0])
    for following in (None, p):
        positions, final = segment(p, p, target, following)
        np.testing.assert_array_equal(final, p)
        assert np.all(np.abs(positions) <= np.abs(target))


def test_preview_only_affects_interior_and_never_changes_rotation():
    rotation = np.diag([-1., -1., 1.])
    goal = np.array([.01, .02, 0])
    pose = np.r_[goal, rotation.ravel()]
    with patch('scripts.phase11c.osc_hermite.osc_target', return_value=(goal*2, np.eye(3))) as predict:
        commands = {}
        for profile in ('direct', 'hermite-zero', 'hermite'):
            trial = OscTrial(profile)
            servo = SimpleNamespace(ee_pos=np.zeros(3), ee_pos_vel=np.zeros(3), set_goal=Mock())
            trial.preview = np.ones(7)
            for i in range(TICKS):
                trial.apply(servo, pose, i == 0)
            assert trial.preview is None
            calls = servo.set_goal.call_args_list
            assert len(calls) == (1 if profile == 'direct' else TICKS)
            for call in calls:
                np.testing.assert_array_equal(call.kwargs['set_ori'], rotation)
            commands[profile] = np.array([call.kwargs['set_pos'] for call in calls])
            np.testing.assert_array_equal(commands[profile][-1], goal)
            trial.clear()
            assert trial.anchor is None and trial.samples is None and not trial.lookahead
        predict.assert_called_once()
        assert not np.allclose(commands['hermite'], commands['hermite-zero'])

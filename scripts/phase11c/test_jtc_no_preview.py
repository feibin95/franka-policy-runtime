"""Exercise the JTC session without starting the simulator or controller manager."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from scripts.phase11c import backend


@pytest.fixture
def arm(monkeypatch):
    joints = np.arange(7)
    data = SimpleNamespace(time=0., qpos=np.arange(8) * .01, qvel=np.full(8, .2),
                           site_xpos=np.zeros((1, 3)), site_xmat=np.eye(3).reshape(1, 9))
    sim = SimpleNamespace(data=data, model=SimpleNamespace(site_name2id=lambda _: 0))
    servo = SimpleNamespace(
        update=Mock(), set_goal=Mock(), run_controller=lambda: np.zeros(7),
        qpos_index=joints, joint_pos=data.qpos[:7], joint_vel=data.qvel[:7],
        ee_pos=data.site_xpos[0], ee_ori_mat=np.eye(3),
    )
    monkeypatch.setattr(backend, 'JointPositionController', lambda **_: servo)
    owner = backend.ManagedArm.__new__(backend.ManagedArm)
    owner.active, owner.sim = None, sim
    owner.osc = SimpleNamespace(
        sim=sim, eef_name='eef', goal_ori=np.eye(3), control_limits=None,
        use_delta=True, use_ori=True, impedance_mode='fixed', position_limits=None,
        scale_action=lambda action: action, qpos_index=joints, qvel_index=joints,
    )
    owner.robot = SimpleNamespace(
        controller=owner.osc, controller_config={'joint_indexes': {}}, control_freq=20,
        torque_limits=(np.full(7, -10.), np.full(7, 10.)),
        _ref_gripper_joint_pos_indexes=[7],
    )
    owner.env = SimpleNamespace(_env=SimpleNamespace(sim=sim))
    owner.kin = SimpleNamespace(
        lower=np.full(7, -2.), upper=np.full(7, 2.), site=0, qpos_indices=joints,
        ik=Mock(return_value=np.full(7, .3)),
        fk=lambda _: (data.site_xpos[0], np.eye(3)),
    )
    owner.bridge = SimpleNamespace(
        ticks=0, accepted_targets=0, pid=123, reference_velocity=np.full(7, .15),
        switch=Mock(return_value={'mode': 'kdl-jtc'}),
        update=Mock(return_value=np.full(7, .25)),
    )
    return owner


def test_default_jtc_segment_starts_from_measured_state_then_carries_reference(arm):
    session = arm.start('kdl-jtc')
    assert session.diagnostics()['jtc_profile'] == 'hermite-zero'
    action = np.zeros(7)

    session.set_goal(action[:6])
    session.run_controller()
    first = arm.bridge.update.call_args.kwargs
    np.testing.assert_array_equal(first['start_q'], session.servo.joint_pos)
    np.testing.assert_array_equal(first['start_velocity'], session.servo.joint_vel)
    np.testing.assert_array_equal(first['end_velocity'], np.zeros(7))
    assert arm.kin.ik.call_count == 1

    session._record_joint_step(action, 25)
    session.servo.joint_pos[:] = .1
    session.servo.joint_vel[:] = -.2

    session.set_goal(action[:6])
    session.run_controller()
    second = arm.bridge.update.call_args.kwargs
    np.testing.assert_array_equal(second['start_q'], arm.bridge.update.return_value)
    np.testing.assert_array_equal(second['start_velocity'], arm.bridge.reference_velocity)
    np.testing.assert_array_equal(second['end_velocity'], np.zeros(7))
    assert arm.kin.ik.call_count == 2


def test_stop_replay_leaves_segment_start_to_bridge(arm):
    session = arm.start('kdl-jtc', profile='stop')
    assert session.diagnostics()['jtc_profile'] == 'stop'

    action = np.zeros(7)
    for expected_ik_calls in (1, 2):
        session.set_goal(action[:6])
        session.run_controller()
        assert arm.bridge.update.call_args.kwargs == {}
        assert arm.kin.ik.call_count == expected_ik_calls
        session._record_joint_step(action, 25)

"""Offline fault injection through the actual phase 12 control and arm."""

from concurrent.futures import ThreadPoolExecutor
import json
from threading import Event
from time import monotonic
from types import SimpleNamespace

import numpy as np
import pytest

from scripts.phase12 import control as phase12
from robot_policy_demo.arm_execution import ArmExecution


ACTION = np.array([0.2, 0, 0, 0, 0, 0, 1], dtype=np.float32)
WAIT = 3.0


class Recorder:
    def __init__(self):
        self.calls = []
        self.stops = 0

    def step(self, action):
        self.calls.append(action.copy())
        return {'step': len(self.calls)}, 0.0, False, False, {}

    def stop(self):
        self.stops += 1


def setup_control(tmp_path, *, backend=None, fault=None, deadline=None, start=True):
    control = phase12.Control(tmp_path, {
        'episode_id': 'episode', 'task_id': 'task', 'execution_id': 'execution',
        'call': 1, 'deadline': monotonic() + WAIT if deadline is None else deadline,
        'fault': fault,
    })
    backend = Recorder() if backend is None else backend
    arm = ArmExecution(backend, epoch=1, execution_id=control.execution_id,
                       on_event=control.event)
    sim = SimpleNamespace(data=SimpleNamespace(time=0.0))
    if start:
        control.start(arm, sim.data.time)
    else:
        control.arm = arm
    return control, arm, backend, sim


def finish(control, arm):
    arm.stop()
    return close(control)


def close(control):
    return control.finish('finished', SimpleNamespace(
        actions=[], pending_inferences=[], inference_draining=False,
    ))


def reconcile_status(control):
    return [item['status'] for item in control.events if item['event'] == 'reconcile']


def test_c03_heartbeats_reject_old_identity_and_out_of_order_sequence(tmp_path):
    control, arm, backend, sim = setup_control(tmp_path, start=False)
    progress = phase12.Progress(control.execution_id, now=10.0)
    current = {'execution_id': control.execution_id}
    assert progress.receive(dict(current, seq=1), now=11.0)
    boundary = 11.0 + phase12.HEARTBEAT
    assert not progress.receive({'execution_id': 'old', 'seq': 99}, now=boundary - .2)
    assert not progress.receive(dict(current, seq=0), now=boundary - .1)
    assert not progress.receive(dict(current, seq=1), now=boundary - .1)
    assert not progress.lost(boundary - .01)
    assert progress.lost(boundary)
    control.abort('heartbeat_lost')
    assert progress.receive(dict(current, seq=2), now=boundary + .01)
    assert not progress.lost(boundary + .01)
    with pytest.raises(phase12.Halt, match='heartbeat_lost'):
        control.submit(ACTION, 1, 0, sim)
    assert not backend.calls
    assert finish(control, arm)['confirmed']


def test_c04_heartbeats_do_not_hide_an_unfinished_step(tmp_path, monkeypatch):
    monkeypatch.setattr(phase12, 'STEP', .45)
    entered, release = Event(), Event()

    class Blocked(Recorder):
        def step(self, action):
            result = super().step(action)
            entered.set()
            assert release.wait(WAIT)
            return result

    control, arm, backend, sim = setup_control(tmp_path, backend=Blocked())
    pulse = tmp_path / 'pulse-execution.json'

    def observe_frozen_progress():
        try:
            assert entered.wait(WAIT)
            assert control.halted.wait(WAIT)
            row = json.loads(pulse.read_text())
            assert row['seq'] >= 2
            assert row['arm']['completed'] == 0
            assert row['arm']['pending'] == 0
            assert not arm.snapshot()['confirmed']
            assert backend.stops == 0
        finally:
            release.set()

    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            observer = pool.submit(observe_frozen_progress)
            assert control.submit(ACTION, 1, 0, sim)[0] == {'step': 1}
            observer.result(WAIT)
        with pytest.raises(phase12.Halt, match='step_timeout'):
            control.submit(ACTION, 1, 1, sim)
        assert reconcile_status(control) == ['completed']
        assert len(backend.calls) == 1
    finally:
        result = finish(control, arm)
    assert result['confirmed'] and not result['execution_uncertain']
    assert {event['sim_s'] for event in control.events} == {0.0}


def test_c05_frozen_sim_and_unconfirmed_stop_use_wall_clock(tmp_path, monkeypatch):
    class NoStopAck(Recorder):
        def stop(self):
            raise TimeoutError('stop receipt unavailable')

    monkeypatch.setattr(phase12, 'STEP', .03)
    control, arm, backend, sim = setup_control(tmp_path, backend=NoStopAck(), fault='drop_ack')
    try:
        for step in range(5):
            control.submit(ACTION, 1, step, sim)
        with pytest.raises(phase12.Halt, match='step_timeout'):
            control.submit(ACTION, 1, 5, sim)
        with pytest.raises(TimeoutError):
            arm.stop()
    finally:
        result = close(control)
    assert result['fired']
    assert result['reason'] == 'step_timeout'
    assert result['execution_uncertain'] and not result['confirmed']
    assert backend.stops == 0 and len(backend.calls) == 5
    sent = next(event['monotonic_s'] for event in control.events
                if event['event'] == 'submit' and event['step'] == 4)
    assert phase12.STEP <= result['t0'] - sent < WAIT
    assert {event['sim_s'] for event in control.events} == {0.0}


@pytest.mark.parametrize(('now', 'task_deadline', 'first'), [
    (19.99, 20.0, None),
    (20.0, 20.0, 'task_timeout'),
    (20.01, 20.0, 'task_timeout'),
    (20.0, 21.0, 'step_timeout'),
])
def test_c06_deadline_boundary_and_precedence(tmp_path, now, task_deadline, first):
    control, arm, backend, _ = setup_control(tmp_path, deadline=task_deadline, start=False)
    control.unacked = (0, 20.0)
    control.poll(now)
    assert control.reason == first
    assert arm.snapshot()['stopped'] == (first is not None)
    if first:
        control.abort('user_cancel')
        assert control.reason == first
    assert not backend.calls
    finish(control, arm)


def test_d01_request_never_reaches_arm(tmp_path, monkeypatch):
    monkeypatch.setattr(phase12, 'STEP', .03)
    control, arm, backend, sim = setup_control(tmp_path)
    def lose_request(*args, **kwargs):
        assert control.halted.wait(WAIT)
    monkeypatch.setattr(arm, 'execute_step', lose_request)
    try:
        # A query miss alone does not prove that a request could not still arrive.
        assert arm.query(0, execution_id=control.execution_id)['status'] == 'unknown'
        with pytest.raises(phase12.Halt, match='step_timeout'):
            control.submit(ACTION, 1, 0, sim)
        with pytest.raises(phase12.Halt, match='step_timeout'):
            control.submit(ACTION, 1, 1, sim)
    finally:
        result = finish(control, arm)
    assert reconcile_status(control) == ['not_accepted']
    assert result['confirmed'] and not result['execution_uncertain']
    assert len(backend.calls) == result['accepted'] == 0


@pytest.mark.parametrize('query_available', [True, False])
def test_d02_d03_lost_receipt_reconciles_without_replay(tmp_path, monkeypatch, query_available):
    monkeypatch.setattr(phase12, 'STEP', .03)
    control, arm, backend, sim = setup_control(tmp_path, fault='drop_ack')
    original_query = arm.query

    def lose_query(*args, **kwargs):
        raise TimeoutError('receipt store unavailable')

    if not query_available:
        monkeypatch.setattr(arm, 'query', lose_query)
    try:
        for step in range(4):
            control.submit(ACTION, 1, step, sim)
        if query_available:
            response = control.submit(ACTION, 1, 4, sim)
            receipt = original_query(4, execution_id=control.execution_id)
            assert response is receipt['feedback']
            assert arm.execute_step(ACTION, epoch=1, step=4,
                                    execution_id=control.execution_id) is response
        else:
            with pytest.raises(phase12.Halt, match='step_timeout'):
                control.submit(ACTION, 1, 4, sim)
        with pytest.raises(phase12.Halt, match='step_timeout'):
            control.submit(ACTION, 1, 5, sim)
    finally:
        result = finish(control, arm)
    assert result['fired']
    assert result['completed'] == result['accepted'] == len(backend.calls) == 5
    assert result['confirmed'] == query_available
    assert result['execution_uncertain'] != query_available
    assert result['pending'] == (None if query_available else 4)
    assert result['last_step'] == (4 if query_available else 3)
    assert reconcile_status(control) == ['completed' if query_available else 'unknown']
    assert sum(item['event'] == 'receipt' and item['step'] == 4
               for item in control.events) == int(query_available)

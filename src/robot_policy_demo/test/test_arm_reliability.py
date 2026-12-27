"""System 0 fault injection with a recording backend and bounded barriers."""

from concurrent.futures import ThreadPoolExecutor
from threading import Event, current_thread

import numpy as np
import pytest

from robot_policy_demo.arm_execution import ArmExecution


ACTION = [0.4, 0, 0, 0, 0, 0, 1]
TIMEOUT = 5


class Recorder:
    def __init__(self):
        self.steps = []
        self.stops = []
        self.entered = Event()
        self.release = Event()
        self.release.set()

    def step(self, action):
        self.steps.append(action.copy())
        self.entered.set()
        assert self.release.wait(TIMEOUT)
        return {'step': len(self.steps)}, 0.0, False, False, {}

    def stop(self):
        self.stops.append(current_thread())


def submit(arm, step=0, action=ACTION, *, execution_id=None, epoch=1):
    return arm.execute_step(
        action, epoch=epoch, step=step,
        execution_id=arm.execution_id if execution_id is None else execution_id,
    )


def query(arm, step=0):
    return arm.query(step, execution_id=arm.execution_id)['status']


@pytest.mark.parametrize('cancel_first', [True, False])
def test_cancel_competes_with_final_success(cancel_first):
    class FinalStep(Recorder):
        def step(self, action):
            super().step(action)
            if cancel_first:
                arm.inhibit('user_cancelled')
            return {}, 1., True, False, {'is_success': True}

    backend = FinalStep()
    arm = ArmExecution(backend, epoch=1)
    assert submit(arm)[4]['is_success']
    arm.stop('user_cancelled')
    arm.stop('user_cancelled')
    assert arm.snapshot()['reason'] == ('user_cancelled' if cancel_first else 'terminated')
    assert len(backend.stops) == len(backend.steps) == 1
    assert arm.snapshot()['confirmed'] and query(arm) == 'completed'


def test_stop_before_acceptance_and_missing_request():
    """B02 and D01: until inhibited, a missing receipt alone proves nothing."""
    backend = Recorder()
    arm = ArmExecution(backend, epoch=1, execution_id='not-arrived')
    assert query(arm) == 'unknown'
    with ThreadPoolExecutor(max_workers=1) as pool:
        pool.submit(arm.stop, 'user_cancel').result(TIMEOUT)
    assert query(arm) == 'not_accepted'
    assert not backend.stops and not arm.snapshot()['confirmed']
    with pytest.raises(RuntimeError):
        submit(arm)
    arm.stop('second_stop')
    assert not backend.steps
    assert backend.stops == [current_thread()]
    assert arm.snapshot()['confirmed']
    assert arm.snapshot()['reason'] == 'user_cancel'


@pytest.mark.parametrize('conflict', [False, True])
def test_inflight_duplicate_and_stop(conflict):
    """B03, B04, B06 and D04: exactly one accepted step can settle."""
    backend = Recorder()
    backend.release.clear()
    ready = Event()
    shared = {}
    events = []

    def run():
        def record(name, **fields):
            # Reenter snapshot to verify the callback is outside the arm lock.
            events.append((name, fields, arm.snapshot()))

        arm = shared['arm'] = ArmExecution(
            backend, epoch=1, execution_id='inflight', on_event=record,
        )
        shared['owner'] = current_thread()
        ready.set()
        return submit(arm)

    with ThreadPoolExecutor(max_workers=1) as pool:
        result = pool.submit(run)
        try:
            assert ready.wait(TIMEOUT)
            assert backend.entered.wait(TIMEOUT)
            arm = shared['arm']
            assert query(arm) == 'pending'
            with pytest.raises(RuntimeError, match='pending'):
                submit(arm)
            if conflict:
                with pytest.raises(RuntimeError, match='conflicting'):
                    submit(arm, action=np.zeros(7))
            arm.stop('user_cancel')
            arm.stop('repeated_cancel')
            assert arm.snapshot()['pending'] == 0
            assert not arm.snapshot()['confirmed'] and not backend.stops
            with pytest.raises(RuntimeError):
                submit(arm, step=1)
        finally:
            backend.release.set()
        feedback = result.result(TIMEOUT)

    assert submit(arm) is feedback
    assert len(backend.steps) == 1
    assert backend.stops == [shared['owner']]
    assert arm.snapshot()['confirmed']
    assert arm.snapshot()['reason'] == ('command_conflict' if conflict else 'user_cancel')
    assert [item[0] for item in events] == [
        'accepted', 'inhibited', 'completed', 'backend_stopped',
    ]
    timestamps = [item[1]['monotonic_s'] for item in events]
    assert timestamps == sorted(timestamps)


@pytest.mark.parametrize('action', [np.zeros(6), [float('nan')] * 7, [float('inf')] * 7])
def test_invalid_command_and_stale_epoch(action):
    """C07: invalid input and old generation cannot reach the backend."""
    backend = Recorder()
    arm = ArmExecution(backend, epoch=1)
    with pytest.raises(ValueError):
        submit(arm, action=action)
    with pytest.raises(RuntimeError, match='stale'):
        submit(arm, epoch=0)
    assert arm.snapshot()['accepted'] == 0
    assert not backend.steps


@pytest.mark.parametrize('feedback', [
    None, ({}, 0, None, False, {}), ({}, np.nan, False, False, {}),
    (np.array([np.inf]), 0., False, False, {}),
])
def test_invalid_feedback_keeps_past_execution_unknown(feedback):
    """C07 and D03: physical application can precede feedback failure."""
    class InvalidFeedback(Recorder):
        def step(self, action):
            super().step(action)
            return feedback

    backend = InvalidFeedback()
    arm = ArmExecution(backend, epoch=1)
    with pytest.raises((TypeError, ValueError)):
        submit(arm)
    assert len(backend.steps) == 1
    assert query(arm) == 'unknown'
    assert arm.snapshot()['pending'] == 0
    assert arm.snapshot()['backend_stopped']
    assert not arm.snapshot()['confirmed']
    with pytest.raises(RuntimeError):
        submit(arm)
    with pytest.raises(RuntimeError):
        submit(arm, step=1)
    assert len(backend.steps) == 1


def test_receipt_available_after_response_is_discarded():
    """D02 at the backend boundary: a discarded response does not erase evidence."""
    backend = Recorder()
    arm = ArmExecution(backend, epoch=1)
    submit(arm)
    arm.stop('response_missing')
    record = arm.query(0, execution_id=arm.execution_id)
    assert record['status'] == 'completed'
    assert submit(arm) is record['feedback']
    assert arm.snapshot()['accepted'] == arm.snapshot()['completed'] == len(backend.steps) == 1


def test_equal_actions_keep_different_step_ids_and_expired_receipts_stay_ineligible():
    """D04 and D05: the high water mark survives receipt eviction."""
    backend = Recorder()
    arm = ArmExecution(backend, epoch=1)
    count = arm._RECEIPT_LIMIT + 1
    for step in range(count):
        submit(arm, step=step)
    assert query(arm) == 'unknown'
    with pytest.raises(RuntimeError):
        submit(arm)
    assert len(backend.steps) == count


def test_stale_execution_and_stop_do_not_affect_new_session():
    """B05 and D05: even an epoch reused after restart needs a fresh identity."""
    old_backend = Recorder()
    old = ArmExecution(old_backend, epoch=1, execution_id='old')
    old_feedback = submit(old)
    old.stop()
    new_backend = Recorder()
    new = ArmExecution(new_backend, epoch=1, execution_id='new')
    assert new.query(0, execution_id=old.execution_id)['status'] == 'unknown'
    with pytest.raises(RuntimeError, match='stale'):
        submit(new, execution_id=old.execution_id)
    with pytest.raises(RuntimeError, match='stale'):
        new.execute_step(ACTION, epoch=1, step=0)
    old.stop('late_cancel')
    assert submit(old) is old_feedback
    assert not new.snapshot()['stopped']
    submit(new)
    assert len(old_backend.steps) == len(new_backend.steps) == 1
    assert ArmExecution(Recorder(), epoch=1).execution_id != ArmExecution(
        Recorder(), epoch=1,
    ).execution_id


def test_duplicate_attempt_before_owner_admission_is_unknown():
    backend = Recorder()
    arm = ArmExecution(backend, epoch=1, execution_id='owner-only')
    with ThreadPoolExecutor(max_workers=1) as pool:
        early = pool.submit(submit, arm)
        with pytest.raises(RuntimeError, match='simulator thread'):
            early.result(TIMEOUT)
    assert query(arm) == 'unknown'
    assert not backend.steps
    feedback = submit(arm)
    assert submit(arm) is feedback
    assert len(backend.steps) == 1


def test_backend_stop_failure_does_not_confirm_stop():
    class BrokenStop(Recorder):
        def stop(self):
            super().stop()
            raise OSError('stop acknowledgement missing')

    backend = BrokenStop()
    arm = ArmExecution(backend, epoch=1, execution_id='broken-stop')
    submit(arm)
    with pytest.raises(OSError):
        arm.stop('user_cancel')
    arm.stop()
    assert len(backend.stops) == 1
    assert arm.snapshot()['stopped']
    assert not arm.snapshot()['confirmed']
    assert query(arm) == 'completed'
    with pytest.raises(RuntimeError):
        submit(arm, step=1)


def test_completed_command_conflict_closes_gate():
    backend = Recorder()
    arm = ArmExecution(backend, epoch=1, execution_id='finished-conflict')
    submit(arm)
    with pytest.raises(RuntimeError, match='conflicting'):
        submit(arm, action=np.zeros(7))
    assert arm.snapshot()['confirmed']
    assert arm.snapshot()['reason'] == 'command_conflict'
    with pytest.raises(RuntimeError):
        submit(arm, step=1)
    assert len(backend.steps) == 1

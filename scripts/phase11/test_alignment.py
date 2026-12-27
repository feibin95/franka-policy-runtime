"""Exercise the 16-step asynchronous OSC path without simulator or model."""

from concurrent.futures import Future, ThreadPoolExecutor
from threading import Event, get_ident
from types import SimpleNamespace

import pytest
import torch

from robot_policy_demo.libero_runtime import LiberoRuntime


CONFIG = SimpleNamespace(n_action_steps=16, chunk_size=16, max_action_dim=None)


def chunk(label, dx=0):
    actions = torch.zeros(1, 16, 7)
    actions[0, :, 0] = dx
    actions[0, :, 6] = torch.arange(label, label + 16)
    return actions


def metrics():
    return {'events': [], 'waits_s': []}


@pytest.fixture
def controlled(monkeypatch):
    runtime = LiberoRuntime(SimpleNamespace(config=CONFIG), lambda obs, task: (obs, task), prefetch=True)
    runtime.check_prefix = True
    runtime.reset(metrics(), 42)
    submissions = []

    def submit(batch, **kwargs):
        future = Future()
        submissions.append((batch, future))
        return future

    monkeypatch.setattr(runtime.worker, 'submit', submit)
    yield runtime, submissions
    for _, future in submissions:
        if not future.done():
            future.set_result(None)
    runtime.close()


def deliver(runtime, prediction, *, elapsed=0.1, returned_step=None, future=None):
    pending, (_, _, start) = runtime.pending_inferences[0]
    if returned_step is None:
        returned_step = runtime.completed
    (future if future is not None else pending).set_result((prediction, start + elapsed, returned_step))


def take(runtime):
    step = runtime.completed
    runtime.observe(f'obs-{step}', 'task', step)
    action = runtime.take_action(step)
    runtime.completed += 1
    return int(action[6])


def start_prefetch(runtime):
    runtime.observe('obs-0', 'task', 0)
    deliver(runtime, chunk(0))
    assert [take(runtime) for _ in range(13)] == list(range(13))
    runtime.observe('obs-13', 'task', 13)
    assert runtime.scheduler.pending.total_executed_count == 13


def test_activation_crops_against_consumption_and_replaces_old_tail(controlled):
    runtime, _ = controlled
    start_prefetch(runtime)
    assert take(runtime) == 13
    deliver(runtime, chunk(100), returned_step=14)
    # Delivery and activation can happen at different step counts.
    runtime.observe('obs-14', 'task', 14)
    assert int(runtime.actions.popleft()[6]) == 14
    runtime.completed += 1
    assert take(runtime) == 102
    assert [int(action[6]) for action in runtime.actions] == list(range(103, 116))
    event = runtime.metrics['events'][-1]
    assert (
        event['return_step'],
        event['activation_step'],
        event['first_index'],
        event['old_remaining'],
        event['length'],
    ) == (14, 15, 2, 1, 14)


@pytest.mark.parametrize("ready_at_empty", [True, False])
def test_exhaustion_waits_for_same_request_and_crops_once(controlled, ready_at_empty):
    runtime, submissions = controlled
    start_prefetch(runtime)
    pending, _ = runtime.pending_inferences[0]
    assert pending.set_running_or_notify_cancel()
    assert [take(runtime) for _ in range(3)] == [13, 14, 15]
    if ready_at_empty:
        deliver(runtime, chunk(100))
    runtime.observe('latest', 'task', 16)
    runtime.observe('latest', 'task', 16)
    assert len(submissions) == 2 and runtime.pending_inferences[0][0] is pending
    if not ready_at_empty:
        # Complete precisely when the control thread starts its blocking wait.
        result = pending.result

        def finish():
            if not pending.done():
                assert runtime.completed == 16 and not runtime.actions
                deliver(runtime, chunk(100))
            return result()

        pending.result = finish
    assert int(runtime.take_action(16)[6]) == 103
    assert len(runtime.actions) == 12  # 13 retained, one just dispatched.
    assert not runtime.pending_inferences and not runtime.metrics.get('discarded')
    assert len(runtime.metrics['waits_s']) == int(not ready_at_empty)
    assert runtime.metrics['events'][-1]['old_remaining'] == 0


def test_large_prefix_difference_rejects_and_replans(controlled):
    runtime, submissions = controlled
    start_prefetch(runtime)
    assert [take(runtime) for _ in range(2)] == [13, 14]
    runtime.observe('latest', 'task', 15)
    deliver(runtime, chunk(100, dx=1))
    runtime.finish_inferences()
    assert runtime.metrics['discarded'][-1]['reason'] == 'prefix_diverged'
    assert submissions[-1][0] == ('latest', 'task')
    assert not runtime.actions
    deliver(runtime, chunk(200))
    assert int(runtime.take_action(15)[6]) == 200


def test_changed_active_request_invalidates_result(controlled):
    runtime, submissions = controlled
    start_prefetch(runtime)
    runtime.active += 1
    runtime.completed += 1
    runtime.observe('latest', 'task', 14)
    deliver(runtime, chunk(100))
    runtime.finish_inferences()
    assert runtime.metrics['discarded'][-1]['reason'] == 'expired_or_stale'
    assert submissions[-1][0] == ('latest', 'task')
    assert not runtime.actions


def test_reset_cancels_pending_and_rejects_previous_epoch(controlled):
    runtime, _ = controlled
    runtime.observe('old', 'task', 0)
    future, job = runtime.pending_inferences[0]
    runtime.reset(metrics(), 43)
    assert future.cancelled()
    runtime.observe('new', 'task', 0)
    runtime.publish_action(*job, (chunk(100), job[-1], 0))
    assert not runtime.metrics['events'] and not runtime.actions
    deliver(runtime, chunk(200))
    assert int(runtime.take_action(0)[6]) == 200


def test_reset_drains_running_work_and_keeps_policy_on_one_thread(monkeypatch):
    events = []
    entered = Event()
    release = Event()
    invalidated = Event()

    def reset():
        events.append(('reset', get_ident()))

    def predict(obs, *, noise):
        events.append((obs, get_ident()))
        if obs == 'old':
            entered.set()
            assert release.wait(5)
        return chunk(100 if obs == 'old' else 200)

    policy = SimpleNamespace(config=CONFIG, reset=reset, predict_action_chunk=predict)
    runtime = LiberoRuntime(policy, lambda obs, task: obs, prefetch=True)
    runtime.check_prefix = True
    original_invalidate = runtime.worker.invalidate

    def invalidate():
        original_invalidate()
        invalidated.set()

    monkeypatch.setattr(runtime.worker, 'invalidate', invalidate)
    previous_metrics = metrics()
    try:
        runtime.reset(previous_metrics, 42)
        runtime.observe('old', 'task', 0)
        assert entered.wait(5)
        with ThreadPoolExecutor(max_workers=1) as caller:
            reset_future = caller.submit(runtime.reset, metrics(), 43)
            try:
                assert invalidated.wait(5)
                assert not reset_future.done()
            finally:
                release.set()
            reset_future.result(timeout=5)
        assert previous_metrics['discarded'][0]['running']
        assert not runtime.metrics['events']
        runtime.observe('new', 'task', 0)
        assert int(runtime.take_action(0)[6]) == 200
        assert [name for name, _ in events] == ['reset', 'old', 'reset', 'new']
        worker_threads = {thread for _, thread in events}
        assert len(worker_threads) == 1 and get_ident() not in worker_threads
    finally:
        release.set()
        runtime.close()


def test_instruction_change_cannot_consume_previous_actions(controlled):
    runtime, _ = controlled
    start_prefetch(runtime)
    with pytest.raises(ValueError, match='Reset'):
        runtime.observe('same-scene', 'other instruction', 13)
    assert not runtime.actions and not runtime.pending_inferences
    assert runtime.metrics['discarded'][-1]['reason'] == 'instruction_changed'


def test_exhaustion_does_not_override_prefix_check(controlled):
    runtime, submissions = controlled
    start_prefetch(runtime)
    for _ in range(3):
        take(runtime)
    runtime.observe('latest', 'task', 16)
    deliver(runtime, chunk(100, dx=1))
    runtime.finish_inferences()
    assert not runtime.actions and runtime.metrics['discarded'][-1]['reason'] == 'prefix_diverged'
    assert len(submissions) == 3 and submissions[-1][0] == ('latest', 'task')
    deliver(runtime, chunk(200))
    assert int(runtime.take_action(16)[6]) == 200


@pytest.mark.parametrize(('latency', 'remaining'), [(0.72, 7), (0.10, 3)])
def test_limit_restricts_early_prefetch_but_keeps_dynamic_watermark(controlled, latency, remaining):
    runtime, jobs = controlled
    runtime.scheduler.max_prefetch_steps = 7
    runtime.observe('obs-0', 'task', 0)
    deliver(runtime, chunk(0), elapsed=latency)
    assert [take(runtime) for _ in range(16 - remaining)] == list(range(16 - remaining))
    assert len(jobs) == 1
    runtime.observe('threshold', 'task', runtime.completed)
    assert len(jobs) == 2
    assert len(runtime.actions) == remaining
    assert jobs[1][0] == ('threshold', 'task')


def test_fully_expired_block_never_replayed(controlled):
    runtime, jobs = controlled
    start_prefetch(runtime)
    runtime.completed = 29
    runtime.actions.clear()
    runtime.observe('after-16', 'task', 29)
    deliver(runtime, chunk(100))
    runtime.finish_inferences()
    assert not runtime.actions
    assert runtime.metrics['discarded'][-1]['reason'] == 'expired_or_stale'
    assert len(jobs) == 3 and jobs[-1][0] == ('after-16', 'task')
    deliver(runtime, chunk(200))
    assert int(runtime.take_action(29)[6]) == 200

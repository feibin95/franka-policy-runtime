"""Synthetic OSC commands for the production dispatch path. Slots are zero based."""
from collections import deque
from concurrent.futures import Future
from types import SimpleNamespace

import numpy as np
import pytest
import torch

from robot_policy_demo.libero_runtime import LiberoRuntime, Progress, gripper_conflict


def prediction():
    data = torch.zeros(1, 10, 7)
    data[0, :, 0] = torch.arange(10) / 100
    data[0, :, 6] = -1
    return data


@pytest.fixture
def rt(monkeypatch):
    model = SimpleNamespace(config=SimpleNamespace(chunk_size=10, n_action_steps=10, max_action_dim=None))
    r = LiberoRuntime(model, lambda obs, task: obs, prefetch=True)
    monkeypatch.setattr(r.worker, 'submit', lambda *args, **kw: Future())
    r.reset(dict(events=[], waits_s=[]), 1)
    yield r
    r.close()


def stage(r, c, data=None):
    s = 40
    q = Progress(s+1, s, 7, .35)
    r.active = 7
    assert r.scheduler.observe(q)
    r.completed = c
    r.actions = deque(prediction()[0, :max(0, 47-c)].numpy())
    fut = Future()
    fut.set_result((prediction() if data is None else data, 1., c))
    r.pending_inferences.append((fut, (r.epoch, q, .8)))
    if c >= s:
        r.scheduler.observe(Progress(c + 1, c, 7, .1))
    return q


@pytest.mark.parametrize('cursor', [40,45,49])
def test_kept_indices_and_no_old_tail(rt,cursor):
    stage(rt,cursor)
    rt.actions.extend([np.full(7,9.)]*12)
    rt.finish_inferences()
    assert rt.metrics['events'][0]['first_index']==cursor-40
    np.testing.assert_array_equal(rt.actions, prediction()[0,cursor-40:])


def test_committed_step_is_not_withdrawable(rt):
    stage(rt,44)
    rt.committed=45
    rt.actions.popleft()
    rt.finish_inferences()
    assert rt.metrics['events'][0]['first_index']==5
    with pytest.raises(RuntimeError,match='committed'):
        rt.take_action(44)
    np.testing.assert_array_equal(rt.take_action(45),prediction()[0,5])


def test_current_cursor_wins_over_worker_return(rt):
    stage(rt,45)
    rt.completed=46
    rt.finish_inferences()
    assert rt.metrics['events'][0]['first_index']==6


@pytest.mark.parametrize('c', [50,52])
def test_expired_requests_fresh_observation_without_replacing_valid_actions(rt,c):
    stage(rt,c)
    rt.actions.append(np.ones(7))
    rt.check_prefix=True
    rt.latest_input=({},'goal',c)
    rt.finish_inferences()
    assert rt.metrics['discarded'][-1]['reason']=='expired_or_stale'
    assert rt.scheduler.pending.total_executed_count==c
    np.testing.assert_array_equal(rt.actions, np.ones((1,7)))


def test_future_result_preserves_bridge(rt):
    stage(rt,38)
    rt.actions=deque([np.full(7,38),np.full(7,39)])
    for step in (38,39):
        assert rt.take_action(step)[0]==step
        rt.completed+=1
    assert rt.take_action(40)[0]==0
    assert rt.metrics['events'][0]['activation_step']==40


def test_gap_does_not_dispatch_future_action(rt):
    stage(rt,38)
    rt.actions.clear()
    with pytest.raises(RuntimeError,match='No valid OSC'):
        rt.take_action(38)
    assert not rt.metrics['events']


def test_missing_bridge_reobserves_at_current_slot(rt, monkeypatch):
    stage(rt, 38)
    rt.actions.clear()
    rt.check_prefix = True
    rt.latest_input = ({}, 'goal', 38)
    replacement = prediction()
    replacement[0, 0, 0] = .42
    future = Future()
    future.set_result((replacement, 1., 38))
    monkeypatch.setattr(rt.worker, 'submit', lambda *args, **kwargs: future)
    assert rt.take_action(38)[0] == pytest.approx(.42)
    assert rt.metrics['discarded'][0]['reason'] == 'missing_bridge'
    assert rt.metrics['events'][0]['request_step'] == 38


def test_one_tick_difference_is_not_a_missed_closure():
    old = prediction()[0, :7].numpy()
    old[:, 6] = 1
    new = old.copy()
    new[0, 6] = -1
    assert not gripper_conflict(old, new, .0314, previous=-1)
    assert gripper_conflict(old, new, .0314, previous=1)


def test_skipping_a_release_while_still_holding_is_rejected():
    old = prediction()[0, :7].numpy()
    old[:, 6] = 1
    new = old.copy()
    new[-2:, 6] = -1
    assert gripper_conflict(old, new, .007, previous=1)


@pytest.mark.parametrize('bad', [float('nan'),float('inf')])
def test_invalid_tail_cannot_enter_queue(rt,bad):
    data=prediction()
    data[0,-1,3]=bad
    stage(rt,40,data)
    with pytest.raises(ValueError,match='non-finite'):
        rt.take_action(40)
    assert not rt.metrics['events'] and rt.committed==0


@pytest.mark.parametrize('old_close, gap, conflict', [(False,.079,True),(True,.079,True),(True,.024,False)])
def test_missed_or_unrealized_close_replans(rt,old_close,gap,conflict):
    data=prediction()
    data[0,2:,6]=1
    stage(rt,45,data)
    rt.check_prefix=True
    rt.latest_input=({'wam.proprio':[gap/2,-gap/2]},'goal',45)
    rt.prefix=tuple((data if old_close else prediction())[0,:7].numpy())
    rt.finish_inferences()
    if conflict:
        assert rt.metrics['discarded'][0]['reason']=='gripper_conflict'
        assert rt.scheduler.pending.total_executed_count==45
        assert not rt.actions
    else:
        assert rt.take_action(45)[6]==1

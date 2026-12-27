"""System 1 execution on one LIBERO arm, without ROS, JTC or a second policy queue."""

from collections import deque
from concurrent.futures import wait
from dataclasses import dataclass
from itertools import groupby
from time import monotonic, sleep

from robot_policy_demo.inference_worker import InferenceWorker, PolicyRuntimeCore
from robot_policy_demo.trajectory_scheduler import TrajectoryScheduler


CONTROL_HZ = 20


def gripper_gap(obs):
    """SmolWAM's two Panda finger coordinates, metres. Not a grasp classifier."""
    if isinstance(obs, dict) and 'wam.proprio' in obs:
        left, right = obs['wam.proprio'][:2]
        return float(abs(left - right))
    return None


def gripper_conflict(old, new, gap, previous=None):
    """Compare ordered open/close changes, allowing timing differences within a prefix."""
    def signs(rows):
        # Include the command just before the observation. Closing on the first
        # or second predicted slot is the same transition if both end closed.
        states = [] if previous is None else [previous > 0]
        states.extend(float(row[6]) > 0 for row in rows)
        return [closed for closed, _ in groupby(states)]

    if signs(old) != signs(new):
        return True
    # A commanded closure is not evidence of physical closure. Refuse to rely on
    # two consecutive closes if the Panda is still in its measured open band.
    return gap is not None and gap >= 0.075 and len(new) >= 2 and all(x[6] > 0 for x in new[-2:])


def wait_until(deadline):
    """Wait only for the unused part of a control period, never a full extra tick."""
    start = monotonic()
    if start >= deadline:
        return 0.0
    sleep(deadline - start)
    return monotonic() - start


@dataclass(frozen=True)
class Progress:
    """Only a completed env.step advances total_executed_count."""

    control_tick: int
    total_executed_count: int
    request_id: int
    remaining_time_s: float
    timing: dict | None = None
    deadline: float | None = None
    control: object = None


class LiberoRuntime(PolicyRuntimeCore):
    """Use the project worker and scheduler to dispatch one relative OSC command per tick."""

    def __init__(self, policy, prepare, *, prefetch=False, delay_s=0.0):
        self.config = policy.config
        self.prepare = prepare
        self.delay_s = delay_s
        self.return_delay_s = 0.0
        self.check_prefix = False
        self.latest_input = None
        self.worker = InferenceWorker(policy, predict=self._predict)
        self.scheduler = TrajectoryScheduler(self.config.n_action_steps, CONTROL_HZ,
                                             prefetch=prefetch, relative_osc=True)
        self.pending_inferences = []
        self.actions = deque()
        self.epoch = 0
        self.control = None
        self._draining = []

    @staticmethod
    def _inference_event(source, epoch, name, **fields):
        if source.control is not None:
            source.control.event(name, epoch=epoch, request_id=source.control_tick,
                                 step=source.total_executed_count, **fields)

    @property
    def inference_draining(self):
        """A retired call owns the policy until its worker exits."""
        self._draining = [future for future in self._draining if not future.done()]
        return bool(self._draining)

    def await_inference_idle(self, timeout_s):
        """Allow normal retirement to join at most for the caller's cleanup budget."""
        if self.inference_draining:
            wait(self._draining, timeout=timeout_s)
        return not self.inference_draining

    def _check(self, source=None):
        if self.control is None:
            return
        try:
            if source is not None and source.deadline is not None:
                task_deadline = self.control.deadline
                if (task_deadline is None or source.deadline < task_deadline) and monotonic() >= source.deadline:
                    self.control.abort('inference_timeout')
            self.control.check()
        except RuntimeError as exc:
            reason = getattr(exc, 'reason', str(exc))
            if source is not None and not self.pending_inferences:
                self._inference_event(source, self.epoch, 'inference_discarded', reason=reason)
            self.retire(reason)
            raise

    def _predict(self, batch, *, timing=None, request=None, **kwargs):
        try:
            return self._predict_block(batch, timing=timing, request=request, **kwargs)
        finally:
            if request is not None:
                epoch, source = request
                self._inference_event(source, epoch, 'inference_finished')

    def _predict_block(self, batch, *, timing, request, **kwargs):
        if request is not None:
            epoch, source = request
            source.control.check()
            self._inference_event(source, epoch, 'inference_started')
        if timing is not None:
            timing['worker_start_s'] = monotonic()
            timing['prediction_id'] = len(self.metrics['block_trace']['predictions'])
        result = self.worker.policy.predict_action_chunk(batch, **kwargs)
        computed = monotonic()
        # The unscored warm-up runs outside this worker. Delay every scored
        # result here, never the caller that advances the simulation.
        delay = self.return_delay_s
        if timing is not None:
            timing.update(compute_done_s=computed, compute_done_step=self.completed,
                          planned_release_s=computed + delay, delay_s=delay)
        if delay:
            wait_until(computed + delay)
        if request is not None:
            if source is not self.scheduler.pending or monotonic() >= source.deadline:
                return None
            source.control.check()
            source.control.after_prediction(source.total_executed_count)
            source.control.check()
        ready, step = monotonic(), self.completed
        if timing is not None:
            timing.update(worker_ready_s=ready, worker_ready_step=step, delivered_s=ready)
        return result, ready, step

    def retire(self, reason):
        """Invalidate unissued actions and retain any running controlled work in isolation."""
        pending = list(self.pending_inferences)
        self.clear_planning()
        self.actions.clear()
        self.latest_input = None
        for future, (epoch, source, _) in pending:
            self._inference_event(source, epoch, 'inference_discarded', reason=reason)
            dropped = {'epoch': epoch, 'request_step': source.total_executed_count,
                       'reason': reason, 'running': future.running()}
            if source.timing is not None:
                source.timing.update(rejection=reason, retained=0, retired_at_step=self.completed)
            self.metrics.setdefault('discarded', []).append(dropped)
            if source.control is not None and not future.done():
                self._draining.append(future)
                continue
            if not future.cancelled():
                # A failed future must not prevent the caller from writing its error report.
                error = future.exception()
                if error is not None:
                    dropped['error'] = repr(error)
                elif (result := future.result()) is not None:
                    dropped['return_step'] = result[2]

    def reset(self, metrics, seed):
        """Retire all requests before the worker resets the policy for the new generation."""
        import torch

        self.retire('reset')
        if self.inference_draining:
            raise RuntimeError('Previous policy inference has not exited')
        self._check()
        self.epoch += 1
        self.completed = 0
        self.committed = 0
        self.last_gripper = self.prefix_gripper = None
        self.metrics = metrics
        self.active = -1
        self.active_trace = None
        self.rng = torch.Generator().manual_seed(seed)

    def observe(self, obs, task, step):
        """Start eligible inference immediately, even before the next dispatch deadline."""
        import torch

        self._check(self.pending_inferences[0][1][1] if self.pending_inferences else None)
        if self.check_prefix and self.scheduler.prefetch:
            if self.latest_input and self.latest_input[1] != task:
                self.retire('instruction_changed')
                raise ValueError('Reset the rollout before switching instructions')
            self.latest_input = (obs, task, step)
            # Even with no actions left, a paused simulation has a valid cursor.
            # Keep the outstanding request. take_action waits, then crops once.
        period = self.scheduler.period
        trace = self.metrics.get('block_trace', {})
        timing = {} if 'requests' in trace else None
        control = self.control
        deadline = monotonic() + control.inference_timeout_s if control is not None else None
        state = Progress(step + 1, step, self.active, len(self.actions) * period, timing,
                         deadline, control)
        if self.scheduler.observe(state):
            start = monotonic()
            noise = None  # Some policies supply their own fixed noise.
            if self.config.max_action_dim is not None:
                noise = torch.randn((1, self.config.chunk_size, self.config.max_action_dim),
                                    generator=self.rng)
            self.prefix = tuple(self.actions) if self.check_prefix and self.scheduler.prefetch else ()
            self.prefix_gripper = self.last_gripper
            batch = self.prepare(obs, task)
            if timing is not None:
                timing.update(epoch=self.epoch, request_id=state.control_tick, observation_step=step,
                              seq=len(trace['requests'])+1,
                              queue=len(self.actions), submitted_s=monotonic(), prepare_start_s=start)
                trace['requests'].append(timing)
            worker_args = {}
            if control is not None:
                self._check(state)
                self._inference_event(state, self.epoch, 'inference_requested', deadline=state.deadline)
                worker_args = {'request': (self.epoch, state), 'check': control.check}
            self.submit_inference(batch, (self.epoch, state, start), timing=timing,
                                  generation=self.epoch, noise=noise, delay_s=self.delay_s,
                                  **worker_args)

    def _reject(self, source, step, reason):
        self._inference_event(source, self.epoch, 'inference_discarded', reason=reason)
        self.metrics.setdefault('discarded', []).append(dict(epoch=self.epoch,
            request_step=source.total_executed_count, retired_at_step=step, reason=reason))
        if source.timing is not None:
            source.timing.update(rejection=reason, retained=0, retired_at_step=step,
                                 remaining=len(self.actions), skipped=step-source.total_executed_count)

    def peek_action(self):
        """Copy the next uncommitted action without consuming it or requesting inference."""
        return self.actions[0].copy() if self.actions else None

    def take_action(self, step):
        """Activate completed work at dispatch time, blocking only on an empty window."""
        self._check()
        if step < self.committed:
            raise RuntimeError('OSC step already committed')
        while True:
            # A future-dated result must stay pending until its own slot. Never
            # fill a gap with a repeated displacement or a command from the future.
            if self.pending_inferences:
                future, (_, source, _) = self.pending_inferences[0]
                self._check(source)
                if step < source.total_executed_count:
                    if self.actions:
                        break
                    if self.latest_input is not None and self.latest_input[2] == step:
                        current = self.latest_input
                        self.retire('missing_bridge')
                        self.observe(*current)
                        continue
                    raise RuntimeError('No valid OSC action before future prediction')
            if not self.actions:
                if not self.pending_inferences:
                    raise RuntimeError('No active prediction or action')
                future, (_, source, _) = self.pending_inferences[0]
                if not future.done():
                    before = monotonic()
                    if source.control is None:
                        future.result()
                    else:
                        source.control.event('inference_waiting', epoch=self.epoch,
                                             request_id=source.control_tick,
                                             step=source.total_executed_count)
                        while not future.done():
                            self._check(source)
                            wait((future,), timeout=min(0.01, max(0.0, source.deadline - monotonic())))
                        self._check(source)
                    elapsed = monotonic() - before
                    if source.timing is not None:
                        source.timing.update(wait_start_s=before, wait_s=elapsed, wait_end_s=before+elapsed,
                                             wait_step=step)
                    if step:
                        self.metrics['waits_s'].append(elapsed)
                    else:
                        self.metrics['initial_wait_s'] = elapsed
            self.finish_inferences()
            if self.actions:
                break
        command = self.actions.popleft()
        self._check()
        self.committed = step + 1
        self.last_gripper = float(command[6])
        return command

    def publish_action(self, epoch, source, start, result):
        """Activate the window selected by actual consumption, without accumulating deltas."""
        if epoch != self.epoch or source is not self.scheduler.pending or self.scheduler.sent_count is not None:
            self._inference_event(source, epoch, 'inference_discarded', reason='stale_request')
            return
        self._check(source)
        prediction, completed_at, returned_step = result
        if source.timing is not None:
            source.timing['pickup_s'] = monotonic()
        import numpy as np

        actions = prediction[0].cpu().numpy()
        if actions.shape != (self.config.chunk_size, 7):
            raise ValueError('expected a full seven-dimensional OSC chunk')
        if not np.isfinite(actions).all():
            self._reject(source, self.completed, 'non_finite')
            raise ValueError('non-finite OSC prediction')
        elapsed = completed_at - start
        self.scheduler.submit(source.control_tick, actions, elapsed)
        # Only the dispatch thread consumes and publishes. The worker only
        # returns a Future. Read this cursor at commit, never at worker return.
        step = max(self.completed, self.committed)
        if self.scheduler.latest is not None:
            step = max(step, self.scheduler.latest.total_executed_count)
        selected = self.scheduler.next_window(cursor=step)
        if selected is None:
            self._reject(source, step, 'expired_or_stale')
            if self.latest_input is not None:
                if self.scheduler.latest is None:  # The source plan itself was invalidated.
                    self.actions.clear()
                self.scheduler.reset()
                self.observe(*self.latest_input)
            return
        _, window, skip = selected
        if self.check_prefix and skip:
            # Compare the two plans over the same already consumed slots. A full
            # translation command of disagreement is an experimental rejection limit.
            if skip > len(self.prefix):
                raise RuntimeError('Executed beyond the captured OSC window')
            old = np.asarray(self.prefix[:skip])[:, :3].clip(-1, 1)
            new = actions[:skip, :3].clip(-1, 1)
            drift = float(np.linalg.norm((old - new).sum(axis=0)))
            gap = gripper_gap(self.latest_input[0])
            conflict = gripper_conflict(self.prefix[:skip], actions[:skip], gap, self.prefix_gripper)
            if source.timing is not None:
                source.timing.update(prefix_difference=drift, gap_m=gap, gripper_conflict=conflict)
            if conflict or drift > 1.0:
                self._reject(source, step, 'gripper_conflict' if conflict else 'prefix_diverged')
                self.actions.clear()
                self.scheduler.reset()
                self.observe(*self.latest_input)
                return
        event = {
            'epoch': epoch, 'request_step': source.total_executed_count,
            'return_step': returned_step,
            'request_queue': round(source.remaining_time_s / self.scheduler.period),
            'activation_step': step, 'discarded_tail': len(actions) - skip - len(window),
            'first_index': skip, 'old_remaining': len(self.actions), 'length': len(window),
            'reason': 'replace_unsent' if self.actions else 'empty',
            'lead_s': self.scheduler.lead_s, 'round_trip_s': elapsed,
        }
        self._check(source)
        self.metrics['events'].append(event)
        self.active = source.control_tick
        self.active_trace = source.timing
        self.actions = deque(window)
        self._inference_event(source, epoch, 'inference_accepted', activation_step=step)
        if 'block_trace' in self.metrics:
            event['enqueued_s'] = monotonic()
        if source.timing is not None:
            source.timing.update(activation_step=step, returned_step=returned_step, skipped=skip,
                                 retained=len(window), remaining=event['old_remaining'],
                                 enqueued_s=event['enqueued_s'], rejection=None)
        print(f'System1 InferenceWorker → TrajectoryScheduler {event}', flush=True)

    def close(self, *, finalize=None):
        """Cancel queued work and defer model cleanup until running inference exits."""
        self.retire('closed')
        draining = self.inference_draining
        try:
            self.worker.shutdown(wait=not draining)
        finally:
            if finalize is not None:
                if draining:
                    # Queued requests were cancelled by retire(), so only the
                    # running future can remain on this single-thread executor.
                    self._draining[-1].add_done_callback(lambda _: finalize())
                else:
                    finalize()

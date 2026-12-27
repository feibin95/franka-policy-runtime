"""Run one policy serially, leaving ROS communication on the executor thread."""

from concurrent.futures import ThreadPoolExecutor
from threading import Event


class InferenceWorker:
    """Keep policy state, reset and inference on the same worker thread."""

    def __init__(self, policy, *, predict=None):
        self.policy = policy
        self.predict = predict or policy.predict_action_chunk
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='policy')
        self._generation = None
        self._cancel = Event()

    def submit(self, batch, *, generation, delay_s=0.0, check=None, **kwargs):
        """Return a future. Its owner checks the generation again before dispatch."""
        return self._pool.submit(self._run, batch, generation, self._cancel, delay_s, check, kwargs)

    def _run(self, batch, generation, cancel, delay_s, check, kwargs):
        if cancel.wait(delay_s):
            return None
        if check is not None:
            check()
        if generation != self._generation:
            self.policy.reset()
            self._generation = generation
        if check is not None:
            if cancel.is_set():
                return None
            check()
        return self.predict(batch, **kwargs)

    def invalidate(self):
        """Wake any artificial delay. A real in-flight call can finish in isolation."""
        self._cancel.set()
        self._cancel = Event()

    def shutdown(self, *, wait=True):
        """Release the worker once the current policy call exits."""
        self._cancel.set()
        self._pool.shutdown(wait=wait, cancel_futures=True)


class PolicyRuntimeCore:
    """Shared System 1 request lifecycle for ROS trajectories and LIBERO actions."""

    def submit_inference(self, batch, job, **kwargs):
        """Keep source metadata with the worker future until the owner consumes it."""
        future = self.worker.submit(batch, **kwargs)
        self.pending_inferences.append((future, job))

    def finish_inferences(self):
        """Only the runtime thread replaces active actions."""
        while self.pending_inferences and self.pending_inferences[0][0].done():
            future, job = self.pending_inferences.pop(0)
            self.publish_action(*job, future.result())

    def clear_planning(self):
        """Forget queued work, including a sent trajectory awaiting activation."""
        if self.pending_inferences:
            self.worker.invalidate()
            for future, _ in self.pending_inferences:
                future.cancel()
            self.pending_inferences.clear()
        self.scheduler.reset()

"""No simulation or model calls. Exercise the real admission path with a fake pipe."""
from concurrent.futures import ThreadPoolExecutor
from io import StringIO
from threading import Event
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from scripts.phase09c.planner import outcome
from scripts.phase09c.run import ContinuousScene
from scripts.phase09d.recovery import can_recover, progress, remaining


BUTTER = 'pick up the butter and place it in the basket'
CHEESE = 'pick up the cream cheese box and place it in the basket'


def state(inside):
    return dict(in_basket=inside, stable_in_basket=inside, gripper_contact=False)


class RecoveryTest(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        args = SimpleNamespace(recover_once=True, interrupt_second=True,
                               instruction='把黄油和奶油奶酪盒都放进篮子里。')
        self.scene = ContinuousScene(Path(directory.name), args)
        self.pipe = StringIO()
        self.scene.proc = SimpleNamespace(stdin=self.pipe, poll=lambda: None)
        self.scene.read_frame = lambda: b'observation'
        self.r = dict(episode_id='simulated', call=2, target='butter', instruction=BUTTER,
                      remaining_steps=374, global_step=146, recovery_left=1, interrupted=True,
                      stop='call_budget', can_continue=True, terminated=False, truncated=False,
                      native_success=False, target_success=False, both_in_basket=False,
                      gripper_empty=True, queue_after=0, pending=0, order_allowed=True,
                      stable_steps=dict(cream_cheese=5, butter=0),
                      after=dict(objects=dict(cream_cheese=state(True), butter=state(False))))
        self.scene.results = [dict(target='cream_cheese'), self.r]

    def denied(self, instruction=BUTTER, visible=True):
        self.scene.stopped = False
        with self.assertRaises(ValueError):
            self.scene.execute(instruction, visible=visible)
        self.assertEqual(self.pipe.getvalue(), '')
        self.assertEqual(self.scene.credit, 1)

    def test_extra_failure_no_fourth_call(self):
        self.scene.wait_record = Mock(return_value=dict(self.r, call=3, recovery_left=0,
                                                       global_step=426, can_continue=False))
        self.scene.execute(BUTTER, visible=True)
        self.assertEqual(self.scene.credit, 0)
        with self.assertRaises(ValueError):
            self.scene.execute(BUTTER, visible=True)
        cmd = json.loads(self.pipe.getvalue())  # exactly one additional command
        self.assertEqual((cmd['call'], cmd['budget'], cmd['target']), (3, 280, 'butter'))

    def test_concurrent_recovery_spends_one_credit(self):
        entered, release = Event(), Event()

        def exchange(name, timeout):
            entered.set()
            self.assertTrue(release.wait(2))
            return dict(self.r, call=3, recovery_left=0, can_continue=False)

        self.scene.wait_record = exchange
        with ThreadPoolExecutor(max_workers=2) as pool:
            first = pool.submit(self.scene.execute, BUTTER, visible=True)
            try:
                self.assertTrue(entered.wait(2))
                with self.assertRaises(ValueError):
                    pool.submit(self.scene.execute, BUTTER, visible=True).result(1)
            finally:
                release.set()
            first.result(2)
        self.assertEqual((self.scene.credit, len(self.pipe.getvalue().splitlines())), (0, 1))

    def test_uncertain_conflicting_or_still_active(self):
        closed = dict(execution_id='id', confirmed=True, pending=None, inference_draining=False)
        self.r.update(execution_id='id', dispatch_end=closed)
        for changes in [dict(confirmed=False), dict(execution_id='old'), dict(pending=0),
                        dict(inference_draining=True)]:
            self.r['dispatch_end'] = dict(closed, **changes)
            self.denied()
        self.r.update(dispatch_end=closed, execution_uncertain=True)
        self.denied()
        self.r.update(execution_uncertain=False, stop_evidence={'reason': 'user_cancelled'})
        self.denied()

    def test_uncertain_delivery_never_refunds_credit(self):
        self.scene.wait_record = Mock(side_effect=RuntimeError('lost result'))
        with self.assertRaises(RuntimeError):
            self.scene.execute(BUTTER, visible=True)
        self.assertEqual(self.scene.credit, 0)
        with self.assertRaises(ValueError):
            self.scene.execute(BUTTER, visible=True)
        self.assertEqual(len(self.pipe.getvalue().splitlines()), 1)

    def test_forbidden(self):
        for key, value in dict(cancelled=True, truncated=True, terminated=True,
                               remaining_steps=0, stop='total_budget', native_success=True,
                               pending=1, queue_after=1, gripper_empty=False, order_allowed=False,
                               recovery_left=0, interrupted=False).items():
            with self.subTest(key=key):
                old = self.r.get(key)
                self.r[key] = value
                self.denied()
                self.r[key] = old

    def test_visual_or_request_mismatch(self):
        self.denied(visible=False)
        self.denied(CHEESE)
        self.scene.goals = {'cream_cheese'}
        self.denied()

    def test_reassess_both_goals(self):
        self.assertEqual(remaining(self.r), 'butter')
        self.r['after']['objects']['cream_cheese'] = state(False)
        self.denied()  # neither finished
        self.r['after']['objects']['butter'] = state(True)
        self.r['stable_steps'] = dict(cream_cheese=0, butter=5)
        self.assertEqual(remaining(self.r), 'cream_cheese')
        self.r['order_allowed'] = False
        self.denied(CHEESE)

    def test_completion_outweighs_interruption_but_requires_both_scores(self):
        self.r['after']['objects']['butter'] = state(True)
        self.r.update(both_in_basket=True, native_success=True)
        self.assertEqual(progress(self.r)['butter'], 'unknown')
        self.assertFalse(outcome(self.r)['verified_all'])
        self.r['stable_steps']['butter'] = 5
        self.assertTrue(outcome(self.r)['verified_all'])
        self.r['native_success'] = False
        self.assertFalse(outcome(self.r)['verified_all'])
        self.denied()

    def test_real_local_timeout_does_not_require_the_fault_switch(self):
        self.r['interrupted'] = False
        self.assertTrue(can_recover(self.r, inject=False))
        self.r['after']['objects']['butter']['gripper_contact'] = True
        self.assertFalse(can_recover(self.r, inject=False))

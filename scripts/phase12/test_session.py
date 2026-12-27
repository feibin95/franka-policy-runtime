"""Parent session tests, fake child process, real stop channel."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from scripts.phase09e.run import Scene
from scripts.phase12.control import publish


class SessionTest(unittest.TestCase):
    def setUp(self):
        root = TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.scene = Scene(Path(root.name), SimpleNamespace(pair=False))
        self.scene.proc = SimpleNamespace(poll=lambda: None)
        self.scene.managed_calls = True

    def test_retired_cancel_and_duplicate(self):
        s = self.scene
        old = s.task_id
        s.begin_task('new', monotonic()+1)
        s.active = dict(task_id='new', execution_id='current', episode_id=s.out.name, call=1)
        self.assertFalse(s.cancel('user_cancelled', task_id=old))
        self.assertFalse(s.stopped)
        self.assertTrue(s.cancel('user_cancelled', task_id='new'))
        self.assertFalse(s.cancel('task_timeout', task_id='new'))
        self.assertEqual(json.loads((s.out/'cancel-current.json').read_text())['reason'], 'user_cancelled')
        with self.assertRaises(RuntimeError):
            s.begin_task('again', monotonic()+1)

    def test_monitor_timeout_before_stuck_backend_returns(self):
        s = self.scene
        def send(cmd):
            publish(s.out/f"pulse-{cmd['execution_id']}.json",
                    dict(**s.active, seq=1, reason='step_timeout', arm=dict(last_step=2, pending=3)))
        s.send = send
        with patch('scripts.phase09e.run.CLEANUP', .03):
            result = s.exchange(dict(call=1))
        self.assertEqual(result['stop'], 'step_timeout')
        self.assertTrue(result['execution_uncertain'])
        self.assertFalse(result['can_continue'])
        self.assertEqual(result['stop_evidence']['pending'], 3)
        self.assertFalse(result['stop_evidence']['confirmed'])
        with self.assertRaises(RuntimeError):
            s.begin_task('again', monotonic()+1)

"""Isolated System 2 tests using RPent's installed Toolkit and terminal input."""
import asyncio
from contextlib import nullcontext
from copy import deepcopy
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from time import monotonic
from types import SimpleNamespace
import unittest

import httpx
from unittest.mock import AsyncMock, patch

from rpent.dashboard.events import NullDashboardEventSink
from rpent.planner.utils.http_mcp_server import mcp_result
from rpent.utils.logging import init_output_dir

from scripts.phase09e import planner
from scripts.phase09e.test_tools import ARGS, FakeScene
from scripts.phase12.interactive import is_stop


class StopScene(FakeScene):
    recovery = False

    def __init__(self, out, *, uncertain=False, blocked=False):
        super().__init__(out)
        self.results = []
        self.task_id = None
        self.cancel_reason = None
        self.evidence = {}
        self.executing = Event()
        self.cancelled = Event()
        self.release = Event()
        self.hooks_called = Event()
        self.uncertain = uncertain
        self.blocked = blocked
        self.begun = []
        self.record = None

    @property
    def stop_evidence(self):
        return self.evidence.copy()

    def begin_task(self, task_id, deadline):
        self.begun.append((task_id, deadline))
        self.task_id = task_id

    def cancel(self, reason, *, task_id):
        if task_id != self.task_id:
            return
        if self.cancel_reason:
            self.hooks_called.set()
            return
        self.cancel_reason = reason
        self.stopped = True
        if not self.executing.is_set():
            self.evidence = dict(confirmed=True, last_step=None, pending=None, completed=0)
        self.cancelled.set()

    def execute(self, instruction, visible):
        self.motions.append(instruction)
        self.step = 1
        self.executing.set()
        if not self.uncertain and not self.cancelled.wait(timeout=2):
            raise RuntimeError('missing test cancellation')
        if not self.uncertain and not self.hooks_called.wait(timeout=2):
            raise RuntimeError('native RPent cancellation hook did not run')
        if self.blocked and not self.release.wait(timeout=2):
            raise RuntimeError('test tool was not released')
        self.evidence = dict(confirmed=not self.uncertain, last_step=None if self.uncertain else 0,
                             pending=0 if self.uncertain else None, completed=0 if self.uncertain else 1)
        return dict(stop=self.cancel_reason or 'execution_unknown', stop_evidence=self.evidence,
                    execution_uncertain=self.uncertain, can_continue=False, steps=1)

    def save(self, record):
        self.record = deepcopy(record)


def fake_client():
    thread = SimpleNamespace(id='isolated-thread', read=AsyncMock(return_value=SimpleNamespace(
        thread=SimpleNamespace(model=planner.MODEL, ephemeral=True))))
    client = SimpleNamespace(thread_start=AsyncMock(return_value=thread))
    return nullcontext(client)


class PlannerTest(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        scratch = TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)
        init_output_dir(self.root / 'log')

    def setup_dialog(self, **scene_options):
        scene = StopScene(self.root, **scene_options)
        tools = planner.SceneTools(scene, NullDashboardEventSink())
        self.addCleanup(tools.close)
        dialog = SimpleNamespace(_repo_root=self.root, _timeout_s=1,
                                 _thread_options={}, _build_config=lambda url: {})
        return scene, tools, dialog

    def test_only_standalone_commands_cancel(self):
        for word in (' 停！ ', '停止。', '取消当前任务', '停止!'):
            self.assertTrue(is_stop(word), word)
        for word in ('不要停', '停止后会发生什么', '停止？', '停?', '我说“停”是什么意思'):
            self.assertFalse(is_stop(word), word)

    async def test_terminal_stop_while_native_tool_in_flight(self):
        await self.run_with_terminal_stop()

    async def test_stop_deadline_reports_unknown_even_if_tool_later_confirms(self):
        await self.run_with_terminal_stop(blocked=True)

    async def run_with_terminal_stop(self, blocked=False):
        scene, tools, dialog = self.setup_dialog(blocked=blocked)
        record = dict(turns=[])
        results = []
        worker = None

        async def run_turn(tools, thread, row, stream):
            nonlocal worker
            self.assertEqual(row['task_id'], scene.task_id)
            self.assertGreater(scene.begun[0][1], monotonic())
            tools.begin('execute', stream)
            row['calls'] = tools.calls
            worker = asyncio.create_task(asyncio.to_thread(tools.execute_tool, 'execute_wam', ARGS))
            await asyncio.Future()

        dialog.run_turn = run_turn
        reader, writer = os.pipe()
        with os.fdopen(reader, encoding='utf-8') as stdin, os.fdopen(writer, 'wb') as output:
            with patch.object(planner.sdk, 'AsyncCodex', lambda config: fake_client()), \
                 patch('sys.stdin', stdin), patch.object(tools, 'observed', return_value=True), \
                 patch.object(planner, 'STOP_WAIT_S', 0.05 if blocked else 1):
                running = asyncio.create_task(planner.Conversation.dialog(
                    dialog, tools, ['移动黑碗', '不要继续处理此请求'], record))
                try:
                    self.assertTrue(await asyncio.to_thread(scene.executing.wait, 1))
                    output.write('停止后会发生什么\n'.encode())
                    output.flush()
                    self.assertFalse(await asyncio.to_thread(scene.cancelled.wait, 0.05))
                    output.write('停！\n'.encode())
                    output.flush()
                    await asyncio.wait_for(running, 2)
                    self.assertTrue(scene.hooks_called.is_set())
                    self.assertEqual(len(record['turns']), 1)
                    row = record['turns'][0]
                    self.assertEqual(row['stop'], 'user_cancelled')
                    self.assertIs(row['execution_uncertain'], blocked)
                    self.assertFalse(row['can_continue'])
                    self.assertIn('执行状态未知' if blocked else '已确认停止', row['reply'])
                    self.assertFalse(scene.release.is_set())
                finally:
                    scene.release.set()
                    if worker is not None:
                        results.append(await worker)
                    await asyncio.gather(running, return_exceptions=True)
        self.assertEqual(len(scene.motions), 1)
        self.assertEqual(results[0].data['stop'], 'user_cancelled')
        self.assertTrue(tools.execute_tool('execute_wam', ARGS).is_error)

    async def test_cancel_before_classification_finishes(self):
        scene, tools, dialog = self.setup_dialog()
        entered = asyncio.Event()
        record = dict(turns=[])

        async def classify(question):
            self.assertEqual(scene.begun[0][0], scene.task_id)
            entered.set()
            await asyncio.Future()

        async def run_turn(tools, thread, row, stream):
            await planner.Conversation.run_turn(dialog, tools, thread, row, stream)

        dialog.run_turn = run_turn
        reader, writer = os.pipe()
        with os.fdopen(reader, encoding='utf-8') as stdin, os.fdopen(writer, 'wb') as output:
            with patch.object(planner.sdk, 'AsyncCodex', lambda config: fake_client()), \
                 patch('sys.stdin', stdin), patch.object(planner, 'classify', classify):
                running = asyncio.create_task(planner.Conversation.dialog(dialog, tools, None, record))
                output.write('移动黑碗\n'.encode())
                output.flush()
                await asyncio.wait_for(entered.wait(), 2)
                output.write('取消当前任务\n'.encode())
                output.flush()
                await asyncio.wait_for(running, 2)
        self.assertFalse(scene.motions)
        self.assertEqual(record['turns'][0]['stop'], 'user_cancelled')
        self.assertFalse(record['turns'][0]['execution_uncertain'])

    async def test_planner_deadline_covers_classification(self):
        scene, tools, dialog = self.setup_dialog()
        dialog._timeout_s = 0.02
        record = dict(turns=[])

        async def classify(question):
            await asyncio.Future()

        async def run_turn(tools, thread, row, stream):
            await planner.Conversation.run_turn(dialog, tools, thread, row, stream)

        dialog.run_turn = run_turn
        with open(os.devnull, encoding='utf-8') as stdin:
            with patch.object(planner.sdk, 'AsyncCodex', lambda config: fake_client()), \
                 patch('sys.stdin', stdin), patch.object(planner, 'classify', classify):
                await planner.Conversation.dialog(dialog, tools, ['移动黑碗'], record)
        self.assertFalse(scene.motions)
        self.assertEqual(scene.cancel_reason, 'planner_timeout')
        self.assertEqual(record['turns'][0]['stop'], 'planner_timeout')
        self.assertFalse(record['turns'][0]['execution_uncertain'])

    async def test_eof_during_explicit_request_and_visible_uncertain_result(self):
        scene, tools, dialog = self.setup_dialog(uncertain=True)
        record = dict(turns=[])

        async def run_turn(tools, thread, row, stream):
            tools.begin('execute', stream)
            row['calls'] = tools.calls
            result = await asyncio.to_thread(tools.execute_tool, 'execute_wam', ARGS)
            self.assertTrue(result.execution_uncertain)
            self.assertTrue(result.data['execution_uncertain'])
            self.assertIn('execution_uncertain', mcp_result(result)['content'][0]['text'])
            self.assertEqual(result.images, [])
            self.assertTrue(tools.execute_tool('execute_wam', ARGS).is_error)
            row['messages'].append('模型误报完成')

        dialog.run_turn = run_turn
        with open(os.devnull, encoding='utf-8') as stdin:
            with patch.object(planner.sdk, 'AsyncCodex', lambda config: fake_client()), \
                 patch('sys.stdin', stdin), patch.object(tools, 'observed', return_value=True):
                await planner.Conversation.dialog(dialog, tools, ['移动黑碗'], record)
        self.assertEqual(len(scene.motions), 1)
        self.assertIn('本次调用第 1 步的命令还未确认', record['turns'][0]['reply'])
        self.assertTrue(record['turns'][0]['execution_uncertain'])

    async def test_terminal_tool_result_stops_planner_over_actual_mcp(self):
        scene, tools, dialog = self.setup_dialog(uncertain=True)
        record = dict(turns=[])
        tool_reply = None

        def configure(url):
            dialog.url = url
            return {}

        async def call_tool():
            headers = {'Accept': 'application/json, text/event-stream'}
            async with httpx.AsyncClient(headers=headers, trust_env=False) as client:
                reply = await client.post(dialog.url, json=dict(
                    jsonrpc='2.0', id=1, method='tools/call',
                    params=dict(name='execute_wam', arguments=ARGS)))
                reply.raise_for_status()
                return reply.json()['result']['content'][0]['text']

        async def run_turn(tools, thread, row, stream):
            nonlocal tool_reply
            tools.begin('execute', stream)
            row['calls'] = tools.calls
            tool_reply = asyncio.create_task(call_tool())
            await asyncio.Future()

        dialog._build_config = configure
        dialog.run_turn = run_turn
        with open(os.devnull, encoding='utf-8') as stdin:
            with patch.object(planner.sdk, 'AsyncCodex', lambda config: fake_client()), \
                 patch('sys.stdin', stdin), patch.object(tools, 'observed', return_value=True):
                await planner.Conversation.dialog(dialog, tools, ['移动黑碗'], record)
                self.assertIn('execution_uncertain', await tool_reply)
        self.assertEqual(len(scene.motions), 1)
        self.assertEqual(len(record['turns']), 1)
        self.assertEqual(record['turns'][0]['stop'], 'execution_unknown')
        self.assertIsNone(scene.cancel_reason)


if __name__ == '__main__':
    unittest.main()

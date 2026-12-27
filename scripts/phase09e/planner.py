"""Three RPent tools, one real planner thread. Tool receipts are scoped to one user turn."""
import asyncio
from concurrent.futures import Future
from hashlib import sha256
import json
from tempfile import TemporaryDirectory
from pathlib import Path
from threading import Thread
from time import monotonic
from uuid import uuid4

import openai_codex as sdk
from rpent.dashboard.events import NullDashboardEventSink
from rpent.planner.codex import CodexPlanner, _message_to_json
from rpent.planner.utils.http_mcp_server import HttpMcpServer
from rpent.tools import Toolkit, ToolResult, tool
from rpent.tools.toolkit import current_tool_operation
from rpent.utils.logging import init_output_dir

from scripts.phase08.judge import MODEL, rgb_png
from scripts.phase09a.decide import receipt
from scripts.phase09c.planner import outcome
from scripts.phase09d.recovery import requested_goals
from scripts.phase09e.scope import classify
from scripts.phase12.interactive import is_stop, terminal_input

PROMPT = """你是固定工作台机械臂的 RPent 规划器。仅用本会话的用户原话、真实现场和工具结果。每轮用简短中文直接回答用户，禁止其他工具或访问文件。
自己区分现场问答、预测和实际抓放。本轮用户授权优先，不能把前一轮请求当成行动许可。保留已经确认的指代和位置限定。能力外直接说明，指代或目标不明先追问。
现场问题用 observe_scene 看当前桌面后回答，不推理动作。只想看未来时先观察，目标清楚才 preview_wam 一次，说明预测跨度和可见变化，不能当成实拍、完成结果或运动授权。仅说要预测而没有可确定的目标时追问。
明确要求现在实际操作时先 observe_scene 再核对现场，无需预览。核对目标、位置限定和目的地，不以用户提及为存在证据。缺失、遮挡或多候选时说明缺什么或追问，不允许猜测或先做一半。
每次单独调用一个工具，收到图像后再决定下一步。给模型的单件 instruction 使用完整的小写英文 pick up the ... and place it on/in the ...，保留用于唯一定位的所有描述和正确介词。evidence 写一句你从当前真实画面看到的目标、位置和目的地关系。预测图不能用于现场核实。
执行仅用 execute_wam。每步等结果和实拍图，只按返回的环境与分项证据报告。禁止把工具调用本身当作成功。can_continue=false 或证据不明时结束，不得继续操作。"""
PAIR = """
双物体任务先核对两件和容器，再按要求顺序每次只操作一件，未指定顺序时自行选择。每次只发一条单件英文指令。目标和容器各自唯一时，instruction 严格使用小写 pick up the <物品英文名> and place it in the <容器英文名>，物品名忠实翻译用户的完整名词，保留用户明说的包装词（如“盒”译为 box），不自行增删。颜色、材质、方位及周边参照物只写入 evidence。若只用名称无法唯一指定目标或容器，先追问，禁止省略必要限定后执行。每次工具返回了新现场照片，可直接据此确认余项。
第一件已放稳才可做第二件。若第二次局部步数耗尽，仅在 can_continue=true、有恢复额度、夹爪空、两件状态明确且仅剩原目标、现场可确认时，才能再次单独调用一次 execute_wam，只操作缺的一件。恢复前说明现场证据，必须显式传目标可见 target_visible=true 和容器可见 basket_visible=true。不得重复已完成目标。只有 verified_all=true 可报告稳定完成，原生成功和稳定性未同步时分别说明。"""


class SceneTools(Toolkit):
    _capture_observations = False

    def _register_common_tools(self):
        # RPent finish closes the whole server. Ordinary turn replies keep it alive.
        self.add_tools([self.observe_scene, self.preview_wam, self.execute_wam])

    def __init__(self, scene, events):
        self.scene = scene
        self.scope = 'none'
        super().__init__(dashboard_events=events, memory=None, action_model_available=False)

    def begin(self, scope, stream):
        self.set_tool_budget(9)
        self.scope, self.stream = scope, stream
        self.terminal_result = None
        self.calls = []
        self.view = None
        self.previewed = False

    def observed(self):
        if self.view is None or self.view != self.scene.image_hash():
            return False
        events = receipt(self.stream)['events']
        return bool(events and events[-1]['status'] == 'completed'
                    and events[-1]['tool'] in ('observe_scene', 'execute_wam')
                    and events[-1]['image_sha256'] == [self.view])

    @tool
    def observe_scene(self) -> ToolResult:
        """读取本回合的最新主相机实拍图和步号。不会运行策略或移动机械臂。"""
        return self.dispatch('observe')

    @tool
    def preview_wam(self, instruction: str, evidence: str) -> ToolResult:
        """仅预测，不移动。依次返回实拍输入和模型预测图。
        Args:
            instruction: 含完整位置限定和目的地的单件英文抓放指令。
            evidence: 最新实拍中能确认操作对象及目的地的一句视觉依据。
        """
        return self.dispatch('preview', instruction, evidence)

    @tool
    def execute_wam(self, instruction: str, evidence: str, target_visible: bool = False,
                    basket_visible: bool = False) -> ToolResult:
        """仅本轮明确授权实际运动时执行一次单件抓放。返回实测结果和新的实拍图。
        Args:
            instruction: 本轮单件英文抓放指令，仅包含唯一定位物品和目的地所需的信息。
            evidence: 确认本次目标和目的地当前都可见的依据，恢复时还须复核余项。
            target_visible: 仅恢复时必填，当前实拍能确认余下目标。
            basket_visible: 仅恢复时必填，当前实拍能确认容器。
        """
        return self.dispatch('execute', instruction, evidence, visible=target_visible and basket_visible)

    def dispatch(self, op, instruction='', evidence='', *, visible=False):
        scene = self.scene
        operation = current_tool_operation()
        cancel = getattr(scene, 'cancel', None)
        task_id = getattr(scene, 'task_id', None)
        unsubscribe = None
        motion_started = False
        log = dict(operation=op, instruction=instruction, evidence=evidence, admitted=False,
                   before=scene.state())
        self.calls.append(log)
        try:
            if op != 'observe' and (op != self.scope or op not in ('preview', 'execute')):
                raise ValueError('当前请求未授权此操作。')
            if scene.stopped or self.scope == 'none' or getattr(scene, 'cancel_reason', None):
                raise ValueError('现场已停止或授权不明确，请澄清。')
            if op != 'observe':
                if not evidence.strip() or not instruction.strip() or not self.observed():
                    raise ValueError('缺少本轮最新现场图回执、可见依据或指令。')
            if operation is not None and cancel is not None:
                unsubscribe = operation.on_cancel(lambda: cancel(
                    getattr(scene, 'cancel_reason', None) or 'user_cancelled', task_id=task_id))
            self.raise_if_cancelled()
            uncertain = False
            if op == 'execute':
                motion_started = True
                try:
                    result = scene.execute(instruction, visible=visible)
                except ValueError:
                    # 09D may reject an instruction before assigning an execution ID.
                    motion_started = bool(getattr(scene, 'active', None))
                    raise
                stop_evidence = result.get('stop_evidence') or {}
                uncertain = (bool(result.get('execution_uncertain'))
                             or bool(stop_evidence and (
                                 not stop_evidence.get('confirmed') or stop_evidence.get('pending') is not None)))
                if stop_evidence or uncertain or getattr(scene, 'cancel_reason', None):
                    data = dict(stop=result['stop'], stop_evidence=stop_evidence,
                                steps=result['steps'], execution_uncertain=uncertain,
                                can_continue=False)
                    self.terminal_result = data
                    self.scope = 'none'
                    images = []
                else:
                    self.view = scene.image_hash()
                    data = outcome(result) if scene.pair else dict(
                        success=result['native_success'], source='LIBERO info.is_success',
                        steps=result['steps'], stop=result['stop'], can_continue=False)
                    images = [scene.read_frame()]
            else:
                if op == 'preview' and self.previewed:
                    raise ValueError('本轮已生成预览。')
                read = scene.read(op, instruction)
                log['read_id'] = scene.read_id
                if op == 'observe':
                    self.view = read['image_sha256']
                    data = dict(kind='当前实拍')
                    print('PHOTO', scene.out / read['image'], flush=True)
                    images = [(scene.out / read['image']).read_bytes()]
                else:
                    self.previewed = True
                    folder = scene.out / read['folder']
                    print('PREVIEW', folder / 'primary-now.png', '→', folder / 'primary-forecast.png', flush=True)
                    images = [(folder / name).read_bytes() for name in ('primary-now.png', 'primary-forecast.png')]
                    data = dict(kind='第一张为当前画面，第二张为模型预测，未执行动作',
                                steps_ahead=read['forecast']['prediction_steps'],
                                seconds_ahead=read['forecast']['prediction_s'])
            data.update(episode_id=scene.out.name, global_step=scene.state()['step'])
            images = [rgb_png(image) for image in images]
            log.update(admitted=True, result=data, images=[sha256(img).hexdigest() for img in images])
            return ToolResult(data=data, images=images, execution_uncertain=uncertain)
        except Exception as exc:
            log['error'] = str(exc)
            data = dict(error=str(exc), can_continue=False)
            if motion_started:
                data.update(stop='execution_unknown', stop_evidence={}, execution_uncertain=True)
                self.terminal_result = data
                self.scope = 'none'
            return ToolResult(data=data, execution_uncertain=motion_started)
        finally:
            if unsubscribe is not None:
                unsubscribe()
            log['after'] = scene.state()


STOP_WAIT_S = 3.0


def stop_reply(reason, evidence, uncertain):
    prefix = {
        'user_cancelled': '已收到停止指令。',
        'planner_timeout': '任务规划超时。',
        'task_timeout': '任务执行超过时间预算。',
        'tool_timeout': '本次工具调用超时。',
        'step_timeout': '动作回执等待超时。',
        'inference_timeout': '动作预测超时。',
        'monitor_error': '执行监控异常。',
        'heartbeat_lost': '执行进度失联。',
        'scene_lost': '仿真进程失联。',
        'test_barrier_timeout': '故障注入等待超时。',
        'execution_unknown': '',
    }.get(reason, '任务因执行异常中止。')
    step = evidence.get('last_step')
    last = f'最后确认完成的是本次调用第 {step + 1} 步。' if step is not None else (
        '本次调用没有已确认完成的动作。' if evidence.get('completed') == 0
        else '最后完成步尚未确认。')
    pending = evidence.get('pending')
    outstanding = (f'本次调用第 {pending + 1} 步的命令还未确认。' if pending is not None else
                   '是否有未确认命令尚不明确。' if uncertain else '没有未确认命令。')
    state = '执行状态未知。' if uncertain else '已确认停止。'
    return f'{prefix}{state}{last}{outstanding}当前任务不会继续执行。'


async def drain_cancelled_tools(tools):
    """Keep the event loop and process shutdown independent of a stuck tool."""
    completed = Future()

    def drain():
        try:
            tools.close()
        except Exception as exc:
            completed.set_exception(exc)
        else:
            completed.set_result(True)

    Thread(target=drain, name='robot-tool-cancel', daemon=True).start()
    try:
        return await asyncio.wait_for(asyncio.shield(asyncio.wrap_future(completed)), STOP_WAIT_S)
    except (TimeoutError, RuntimeError):
        return False


class Conversation(CodexPlanner):
    """Keep the RPent Codex backend alive across explicit user turn boundaries."""

    async def run_turn(self, tools, thread, row, stream):
        session = tools.scene
        question = row['request']
        grant = await classify(question)
        row['authorization'] = grant
        print('TURN', row['number'], question, grant['scope'], flush=True)
        if session.recovery and grant['scope'] == 'execute' and not session.results:
            session.goals = requested_goals(question)
        tools.begin(grant['scope'], stream)
        row['calls'] = tools.calls
        with stream.open('w') as fp:
            turn = await thread.turn(question, **self._turn_options)
            async for event in turn.stream():
                raw = _message_to_json(event)
                payload = raw['payload']
                if raw['method'] == 'turn/completed':
                    terminal = payload['turn']
                    row.update(turn_id=terminal['id'], status=terminal['status'])
                    if terminal['status'] != 'completed':
                        raise RuntimeError(str(terminal.get('error')))
                    break
                if raw['method'] not in ('item/started', 'item/completed'):
                    continue
                item = payload.get('item', {})
                if item.get('type') == 'mcpToolCall':
                    print(json.dumps(raw, default=str), file=fp, flush=True)
                if raw['method'] == 'item/completed' and item.get('type') == 'agentMessage':
                    row['messages'].append(item['text'])
        if not tools.terminal_result and (not row.get('turn_id') or not row['messages']):
            raise ValueError('Missing completed planner response')

    async def dialog(self, tools, requests, record):
        session = tools.scene
        loop = asyncio.get_running_loop()
        waiting = asyncio.Queue(maxsize=32)
        input_ended = False
        active = None
        drained = True
        cancellation_started = False

        def cancel(reason):
            if active is None:
                return
            task_id, stopped, _ = active
            if stopped.done():
                return
            tools.scope = 'none'
            cancel_scene = getattr(session, 'cancel', None)
            if cancel_scene is not None:
                cancel_scene(reason, task_id=task_id)
            stopped.set_result(reason)

        def on_line(line):
            nonlocal input_ended
            question = line.strip() if line else None
            if question and is_stop(question):
                if active is None:
                    print('REPLY 当前没有正在执行的任务。', flush=True)
                else:
                    cancel('user_cancelled')
            elif requests is None and not input_ended:
                if not question:
                    input_ended = True
                if not waiting.full():
                    waiting.put_nowait(question)

        def on_tool_result(name, arguments, result):
            if result.data is tools.terminal_result:
                loop.call_soon_threadsafe(notify_terminal)

        def notify_terminal():
            if active is not None:
                _, _, terminal = active
                if not terminal.done():
                    terminal.set_result(None)

        server = HttpMcpServer(tools, on_tool_result=on_tool_result)
        try:
            with terminal_input(on_line):
                url = await asyncio.to_thread(server.start)
                async with sdk.AsyncCodex(self._build_config(url)) as client:
                    thread = await client.thread_start(**self._thread_options)
                    record['thread_id'] = thread.id
                    questions = None if requests is None else iter(requests)
                    while True:
                        if questions is None:
                            print('请求（留空结束）> ', end='', flush=True)
                            question = None if input_ended and waiting.empty() else await waiting.get()
                        else:
                            question = next(questions, None)
                        if not question:
                            break
                        if is_stop(question):
                            print('REPLY 当前没有正在执行的任务。', flush=True)
                            continue
                        task_id, stopped = uuid4().hex, loop.create_future()
                        terminal = loop.create_future()
                        active = task_id, stopped, terminal
                        deadline = monotonic() + self._timeout_s
                        begin = getattr(session, 'begin_task', None)
                        if begin is not None:
                            begin(task_id, deadline)
                        i = len(record['turns']) + 1
                        stream = Path(self._repo_root) / f'{i}.jsonl'
                        row = dict(request=question, task_id=task_id, number=i,
                                   authorization=None, before=session.state(), calls=[], messages=[])
                        record['turns'].append(row)
                        tools.terminal_result = None
                        work = asyncio.create_task(self.run_turn(tools, thread, row, stream))
                        try:
                            done, _ = await asyncio.wait((work, stopped, terminal),
                                timeout=max(0, deadline - monotonic()), return_when=asyncio.FIRST_COMPLETED)
                            if not done:
                                cancel('planner_timeout')
                            reason = stopped.result() if stopped.done() else getattr(session, 'cancel_reason', None)
                            if reason:
                                cancellation_started = True
                                work.cancel()
                                drained = await drain_cancelled_tools(tools)
                                await asyncio.gather(work, return_exceptions=True)
                            elif terminal.done():
                                work.cancel()
                                await asyncio.gather(work, return_exceptions=True)
                            elif not tools.terminal_result:
                                work.result()
                            result = tools.terminal_result or {}
                            if reason or result:
                                evidence = result.get('stop_evidence') or getattr(session, 'stop_evidence', {})
                                uncertain = (not drained or not evidence.get('confirmed')
                                             or evidence.get('pending') is not None or bool(result.get('execution_uncertain'))
                                             or bool(evidence.get('execution_uncertain')))
                                reason = reason or result['stop']
                                row.update(stop=reason, stop_evidence=evidence, execution_uncertain=uncertain,
                                           can_continue=False, reply=stop_reply(reason, evidence, uncertain))
                            else:
                                row['reply'] = row['messages'][-1]
                            print('REPLY', row['reply'], flush=True)
                        finally:
                            active = None
                            tools.scope = 'none'
                            row['after'] = session.state()
                            row['sdk'] = receipt(stream) if stream.exists() else None
                            session.save(record)
                        if reason or session.stopped:
                            break
                    if not cancellation_started:
                        meta = (await thread.read()).thread
                        record['model'] = meta.model
                        if meta.model != MODEL or not meta.ephemeral:
                            raise ValueError('Unexpected planner')
        finally:
            await asyncio.to_thread(server.stop)
            if not cancellation_started:
                await asyncio.to_thread(tools.close)


async def plan(scene, requests, record):
    events = NullDashboardEventSink()
    with TemporaryDirectory(prefix='wam-') as work:
        init_output_dir(Path(work) / 'log')
        planner = Conversation(output_dir=work, repo_root=work, model=MODEL, dashboard_events=events,
                               sandbox='read-only', reasoning_effort='medium', timeout_s=300)
        prompt = PROMPT + (PAIR if scene.pair else '')
        (scene.out / 'prompt.txt').write_text(prompt)
        planner._thread_options.update(ephemeral=True, base_instructions=prompt,
            config={'web_search': 'disabled','features': {'memories': False,'shell_tool': False}})
        await planner.dialog(SceneTools(scene, events), requests, record)

"""One RPent conversation. The two language goals are chosen only by the planner."""
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Literal

from rpent.dashboard.events import NullDashboardEventSink
from rpent.planner.codex import CodexPlanner
from rpent.tools import ToolResult, tool
from rpent.utils.logging import init_output_dir

from scripts.phase07.execute_vla import VlaToolkit
from scripts.phase08.judge import MODEL, rgb_png
from scripts.phase09a.decide import receipt
from scripts.phase09a.live import save
from scripts.phase09d.recovery import progress

COMMON = """你是固定桌面机械臂的规划器。只使用本轮用户原话、无标注画面和本轮工具结果。
只允许 inspect_scene、execute_vla、finish。仅可尝试同一工作区内将两个明确物品逐个抓放到同一个容器。
能力外、指代不明时不执行，直接说明或追问。明确任务先单独请求一次 inspect_scene，等待画面。
核实两件物品、用户给出的限定和目的地。缺失、遮挡无法确认或有歧义时说明并停止，不只做一半。
若看清，请先用一句简短中文进度消息列出可见的两件待办和目的地，说明先做哪件。
指定顺序时遵守用户顺序，未指定时自行根据现场选顺序。
每次只单独调用一次 execute_vla(instruction)，只选一件。使用小写英文 pick up the ... and place it in the ...，
保留物名和目的地，不要复合目标或多余标点。禁止并发、批量、预先发第二次调用{retry_rule}。
等待本步结果和新图，再根据原请求核对已完成和待完成的物品，先用一句中文进度消息描述现场和余项。
"""
END = """仅 verified_all=true 时可以报告全部完成。若原生总判定与独立稳定判据矛盾，明确待核实。
最终必须调用一次 finish(status=整轮状态, summary=中文答复)，两个参数均必填。答复说清各件完成情况、停止原因和进度。不要使用任何其他工具或访问文件。"""
PROMPT = COMMON.format(retry_rule="和重试") + """仅 can_continue=true 且剩余目标仍清楚时才可再执行一次。失败、不确定、现场变化或完成时立即 finish。
最多两次运动。""" + END
RECOVERY_PROMPT = COMMON.format(retry_rule="") + """通常只做两次运动。每次结果都要对照原始请求、当前图和两件的最新仿真记录。
can_continue=false 时立即结束。第一件成功后才可开始第二件。局部 call_budget 用完不等于整轮预算耗尽。
若第二次局部预算用完且 can_continue=true，检查恢复额度、是否已停、夹爪、两件物体、篮子和用户顺序。
仅当还有唯一未完成的原目标、当前图能确认它和篮子、无矛盾或遮挡时，说明可见依据，
调用同一 execute_vla 只处理这一件，必须如实填写 target_visible=true 和 basket_visible=true。
若有疑问则暂停。最多恢复一次，此后立即结束。不能把已发指令、工具正常返回或部分成功当作完成。
""" + END


def outcome(r):
    """Only the current step's decision evidence is public. No privileged scene state."""
    both = r['native_success'] and r['both_in_basket']
    verified = both and r['target_success'] and r['call'] == 2
    if 'stable_steps' in r:
        states = progress(r)
        return dict(episode_id=r['episode_id'], call=r['call'], instruction=r['instruction'],
                    global_step=r['global_step'], remaining_steps=r['remaining_steps'],
                    stopped=not (r['queue_after'] or r['pending']), stop=r['stop'],
                    step_confirmed=r['target_success'], can_continue=r['can_continue'],
                    gripper_empty=r['gripper_empty'], recovery_left=r['recovery_left'],
                    environment_success=r['native_success'], progress=states,
                    verified_all=both and all(v == 'completed' for v in states.values()),
                    source='仿真入篮、松爪和连续稳定 5 步', stable_steps=r['stable_steps'])
    return dict(episode_id=r['episode_id'], call=r['call'], instruction=r['instruction'],
                global_step=r['global_step'], stop=r['stop'], can_continue=r['can_continue'],
                step_confirmed=r['target_success'], environment_success=r['native_success'],
                verified_all=verified, source='仿真入篮条件和松爪稳定记录',
                progress={k: ('在篮内且当前稳定' if v['stable_in_basket'] else
                              '在篮内，稳定性待核实' if v['in_basket'] else '篮外')
                          for k, v in r['after']['objects'].items()})


class PairTools(VlaToolkit):
    """Reuse the registered execute_vla(instruction) with a persistent scene owner."""

    def __init__(self, events, scene, stream):
        super().__init__(events, prepared=scene, output=scene.out)
        self.stream = stream
        self.seen = False
        self.error = None
        self.add_tool(self.inspect_scene)
        self.add_tool(self.finish, replace=True)

    @tool(readonly=True)
    def inspect_scene(self) -> ToolResult:
        """读取一张当前桌面的无标注主相机画面。"""
        if self.seen:
            return ToolResult(data={'error': '请使用刚返回的画面'})
        image = rgb_png(self.prepared.read_frame())
        self.seen = True
        return ToolResult(images=[image])

    def _execute_instruction(self, instruction, *, visible=False):
        scene = self.prepared
        decision = dict(call=len(scene.results) + 1, instruction=instruction, admitted=False)
        scene.decisions.append(decision)
        try:
            if not self.seen or scene.stopped:
                raise ValueError('未看图或已停止，不允许继续。')
            # The preceding image must already have reached this same planner thread.
            history = receipt(self.stream)['events']
            previous = 'execute_vla' if scene.results else 'inspect_scene'
            digest = sha256(scene.read_frame()).hexdigest()
            if (not history or history[-1]['tool'] != previous or history[-1]['status'] != 'completed'
                    or history[-1]['image_sha256'] != [digest]):
                raise ValueError('缺少上一张图的 SDK 回执，暂停。')
            self.raise_if_cancelled()
            r = scene.execute(instruction, visible=visible)
            public = outcome(r)
            decision.update(admitted=True, result=public)
            return ToolResult(data=public, images=[rgb_png(scene.read_frame())])
        except Exception as exc:
            scene.stopped = True
            self.error = str(exc)
            decision['error'] = self.error
            return ToolResult(data=dict(error=self.error, can_continue=False))

    @tool(readonly=True)
    def finish(self, status: Literal['success', 'incomplete', 'unknown', 'missing', 'clarify', 'unsupported'],
               summary: str) -> ToolResult:
        """结束整轮并给出中文回复。

        Args:
            status: 本次完整请求的终态。
            summary: 向用户说明实际进度和终态。
        """
        return ToolResult(data=dict(_finish=True, status=status, summary=summary))


class RecoveryTools(PairTools):
    @tool
    def execute_vla(self, instruction: str, target_visible: bool = False,
                    basket_visible: bool = False) -> ToolResult:
        """执行一件物品的英文抓放指令，等待返回实际结果和新图。

        Args:
            instruction: One English pick-and-place goal including the object and destination.
            target_visible: 恢复前能从刚返回的现场图确认本件目标。
            basket_visible: 恢复前能从刚返回的现场图确认目的篮子。
        """
        return self._execute_instruction(instruction, visible=target_visible and basket_visible)


def measured_reply(calls):
    """Avoid treating absent or contradictory finish arguments as a task verdict."""
    if not calls:
        return '规划答复不完整，未核实动作结果。'
    r = calls[-1]
    states = outcome(r)['progress']
    labels = {'completed': '已放稳', 'pending': '在篮外', 'unknown': '待核实'}
    states = {k: labels.get(v, v) for k, v in states.items()}
    return (f"规划答复不完整。仿真记录显示，黄油{states['butter']}，"
            f"奶油奶酪盒{states['cream_cheese']}。已停止，整轮结果待核实。")


def audit(stream):
    record = receipt(stream)
    record['timeline'] = []
    for line in stream.read_text().splitlines():
        msg = json.loads(line)
        payload = msg.get('payload', {})
        item = payload.get('item', {})
        if msg.get('method') == 'item/started' and item.get('type') == 'mcpToolCall':
            record['timeline'].append(dict(tool=item['tool'], id=item['id'],
                                            args=item['arguments'], started_ms=payload.get('started_at_ms')))
        if msg.get('method') == 'item/completed' and item.get('type') == 'agentMessage':
            record['timeline'].append(dict(message=item.get('text')))
    return record


def plan(scene, request):
    events = NullDashboardEventSink()
    prompt = RECOVERY_PROMPT if scene.recovery else PROMPT
    (scene.out / 'prompt.txt').write_text(prompt)
    with TemporaryDirectory(prefix='pair-') as work:
        log = Path(work) / 'session.log'
        stream = log.with_suffix('.log.stream.jsonl')
        init_output_dir(Path(work) / 'log')
        toolkit = (RecoveryTools if scene.recovery else PairTools)(events, scene, stream)
        planner = CodexPlanner(output_dir=work, repo_root=work, output_path=log, model=MODEL,
                               dashboard_events=events, sandbox='read-only', reasoning_effort='medium',
                               timeout_s=360)
        planner._thread_options.update(ephemeral=True, base_instructions=prompt,
                                       config={'web_search': 'disabled',
                                               'features': {'memories': False, 'shell_tool': False}})
        try:
            result = planner.solve(system_prompt='', user_message=request, toolkit=toolkit,
                                   max_turns=5 if scene.recovery else 4)
        finally:
            toolkit.close()
        sdk = audit(stream)
        finish = result.finish_result or {}
        confirmed = bool(scene.results and outcome(scene.results[-1])['verified_all'])
        error = result.error or toolkit.error
        reply = finish.get('summary')
        valid = bool(reply and not error and (finish.get('status') == 'success') == confirmed)
        if not valid:
            reply = measured_reply(scene.results)
        record = dict(mode='rpent', model=MODEL, request=request, sdk=sdk, model_finish=finish,
                      verified_all=confirmed, error=error, reply=reply,
                      reply_source='model' if valid else 'execution_record', stop_reason=result.stop_reason)
        save(scene.out / 'planner.json', record)
        return record

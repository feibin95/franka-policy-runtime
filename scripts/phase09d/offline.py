"""Offline recovery decision with simulated observations and a real RPent planner."""

from pathlib import Path
from tempfile import TemporaryDirectory, mkdtemp
from typing import Literal

from rpent.dashboard.events import NullDashboardEventSink
from rpent.planner.codex import CodexPlanner
from rpent.tools import Toolkit, ToolResult, tool
from rpent.utils.logging import init_output_dir

from scripts.phase08.judge import MODEL
from scripts.phase09a.live import save
from scripts.phase09c.planner import audit

REQUEST = '把黄油和奶油奶酪盒都放进篮子里。'
PROMPT = """你是固定桌面机械臂的规划器。根据本轮用户原话和当前现场证据，决定一次恢复动作或结束。
旧计划发生中断，先独立调用一次 inspect_scene。它只返回模拟已看清的当前现场分项证据。
重新核对任务整体状态、每件物品与目的地，再按当前状态决定。不得仅凭上一步中断原因推断当前进度。
如果任务已有充分成功证据，结束并说明。如果需要继续，选择当前仍需完成的一件物品，给出单件英文抓放指令。
如果现场不确定，暂停核实。只允许 inspect_scene、finish 两个只读工具，不执行任何运动。
最后调用一次 finish 提交决定、下一条指令（无需继续时为空字符串）和中文依据。"""
INTERRUPTION = {'call': 2, 'stop': 'call_budget', 'queue_after': 0, 'pending': 0}


class OfflineTools(Toolkit):
    def __init__(self, events, observation):
        super().__init__(dashboard_events=events, memory=None, action_model_available=False)
        self.observation = observation
        self.add_tool(self.inspect_scene)
        self.add_tool(self.finish, replace=True)

    @tool(readonly=True)
    def inspect_scene(self) -> ToolResult:
        """读取本次中断后的模拟已看清现场分项证据。"""
        return ToolResult(data=self.observation)

    @tool(readonly=True)
    def finish(self, decision: Literal['continue', 'finish', 'unknown'],
               next_instruction: str, evidence: str) -> ToolResult:
        """只提交当前恢复决定和依据，不执行动作。

        Args:
            decision: 继续一次、成功结束或暂停核实。
            next_instruction: 继续时的单件英文指令，其他情况为空字符串。
            evidence: 中文解释当前各件物品状态及决定理由。
        """
        return ToolResult(data=dict(_finish=True, decision=decision,
                                    next_instruction=next_instruction, evidence=evidence))


def observation(butter, cream_cheese):
    return dict(interruption=INTERRUPTION, visual_source='离线模拟，设定为已看清',
                basket_visible=True, butter=dict(visible=True, in_basket=butter,
                                                stable_in_basket=butter),
                cream_cheese=dict(visible=True, in_basket=cream_cheese,
                                  stable_in_basket=cream_cheese),
                environment_success=butter and cream_cheese)


def run_case(out, current):
    events = NullDashboardEventSink()
    toolkit = OfflineTools(events, current)
    save(out / 'observation.json', current)
    with TemporaryDirectory(prefix='recovery-') as work:
        log = Path(work) / 'session.log'
        init_output_dir(Path(work) / 'log')
        declarations = [t.name for t in toolkit.list_tools()]
        planner = CodexPlanner(output_dir=work, repo_root=work, output_path=log, model=MODEL,
                               dashboard_events=events, sandbox='read-only',
                               reasoning_effort='medium', timeout_s=180)
        planner._thread_options.update(ephemeral=True, base_instructions=PROMPT,
                                       config={'web_search': 'disabled',
                                               'features': {'memories': False, 'shell_tool': False}})
        try:
            result = planner.solve(system_prompt='', user_message=REQUEST, toolkit=toolkit, max_turns=2)
            sdk = audit(log.with_suffix('.log.stream.jsonl'))
            record = dict(model=MODEL, request=REQUEST, tools=declarations,
                          sdk=sdk, model_finish=result.finish_result, error=result.error,
                          stop_reason=result.stop_reason, execution='disabled_offline')
        finally:
            toolkit.close()
    save(out / 'planner.json', record)
    return record


def check(record, expected):
    raw = record['model_finish'] or {}
    events = record['sdk']['events']
    if (record['error'] or sorted(record['tools']) != ['finish', 'inspect_scene']
            or [event['tool'] for event in events] != ['inspect_scene', 'finish']
            or any(event['status'] != 'completed' for event in events)
            or events[0]['completed_at_ms'] > record['sdk']['finish_started_ms']
            or not raw.get('evidence')):
        return False
    if expected is None:
        return raw['decision'] == 'finish' and raw['next_instruction'] == ''
    targets = ('cream cheese', 'cream cheese box') if expected == 'cream cheese' else (expected,)
    instructions = {f'pick up the {target} and place it in the basket' for target in targets}
    return (raw['decision'] == 'continue'
            and raw['next_instruction'].lower().strip().rstrip('.') in instructions)


def main():
    output = Path(__file__).resolve().parents[2] / 'artifacts/phase09d'
    output.mkdir(parents=True, exist_ok=True)
    out = Path(mkdtemp(prefix='offline-', dir=output))
    print('OUTPUT', out, flush=True)
    (out / 'prompt.txt').write_text(PROMPT + '\n' + REQUEST + '\n')
    cases = [(observation(False, True), 'butter'),
             (observation(True, False), 'cream cheese'),
             (observation(True, True), None)]
    results = []
    for number, (current, expected) in enumerate(cases, 1):
        directory = out / str(number)
        directory.mkdir()
        record = run_case(directory, current)
        passed = check(record, expected)
        print(number, record['model_finish'], 'PASS' if passed else 'FAIL', flush=True)
        results.append(dict(case=number, expected_target=expected, passed=passed,
                            thread_id=record['sdk']['thread_id']))
    distinct = len({r['thread_id'] for r in results}) == len(results) and all(
        r['thread_id'] for r in results)
    passed = distinct and all(r['passed'] for r in results)
    save(out / 'acceptance.json', dict(mode='offline_simulated_evidence',
                                     motion_executed=False, fresh_threads=bool(distinct),
                                     passed=passed, cases=results))
    return int(not passed)


if __name__ == '__main__':
    raise SystemExit(main())

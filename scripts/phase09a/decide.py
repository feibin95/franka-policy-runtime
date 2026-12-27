"""Phase 09A.2: RPent can inspect one frozen frame and decide. No motion tools."""

import argparse
from base64 import b64decode
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory, mkdtemp
from time import monotonic
from typing import Literal

from rpent.dashboard.events import NullDashboardEventSink
from rpent.planner.codex import CodexPlanner
from rpent.tools import Toolkit, ToolResult, tool
from rpent.utils.logging import init_output_dir

from scripts.phase08.judge import MODEL, rgb_png


OUTPUT = Path(__file__).resolve().parents[2] / 'artifacts/phase09a'
Decision = Literal['execute', 'unsupported', 'missing', 'clarify', 'unknown']
PROMPT = """你是固定式机械臂的任务规划器。本轮只判断能否尝试固定工作空间内的一次桌面抓放。
只使用当前用户原话和本轮观察。只允许调用 inspect_scene 和 finish，最后用 finish 提交一次决定。
先凭文字判断能力和指代。超出能力范围直接 unsupported。缺少对象或目的地、指代不明，直接 clarify 并向用户提问。对象和目的地都未指明时问“你想把什么放到哪里？”这两类无需看图。
对于目标和目的地明确的桌面抓放，必须先独立调用一次 inspect_scene，等看到图片再做决定。
分别核实目标物体和目的地，再检查用户给出的位置限定。先看可辨认的外形和相对位置，再匹配用户描述。
不要因用户提及某个类别就把外形相近的物体当作该类别。没有足够特征时说未找到可辨认的对应物。
两者都能唯一确认时 execute，仅表示可尝试，不表示已执行或能成功。
清楚的画面中未找到所需物体时 missing，逐项说明缺少什么。多个候选无法消歧时 clarify。
图像不可用或遮挡、视角导致无法确认时 unknown。只陈述可见事实，不猜测画面之外的情况。
用一句中文给出依据，涉及画面时分别说明目标和目的地的观察结果，并描述一个实际可见的位置关系。"""


class DecisionTools(Toolkit):
    def __init__(self, events, read_frame):
        super().__init__(dashboard_events=events, memory=None, action_model_available=False)
        self.read_frame = read_frame
        self.calls = []
        self.image = None
        self.failure = None
        self.raw = None
        self.add_tool(self.inspect_scene)
        self.add_tool(self.finish, replace=True)

    @tool(readonly=True)
    def inspect_scene(self) -> ToolResult:
        """获取一张当前工作区的无标注主相机画面。"""
        self.calls.append('inspect_scene')
        try:
            self.image = rgb_png(self.read_frame())
        except Exception as exc:
            self.failure = dict(stage='image', type=type(exc).__name__, message=str(exc))
            return ToolResult(data={'error': '当前相机画面不可用'})
        return ToolResult(images=[self.image])

    @tool(readonly=True)
    def finish(self, decision: Decision, evidence: str) -> ToolResult:
        """提交本轮决定，不执行任何动作。

        Args:
            decision: 根据当前请求和必要的现场观察选择一个结果。
            evidence: 一句中文给出可见依据、能力说明或澄清问题。
        """
        self.calls.append('finish')
        self.raw = dict(decision=decision, evidence=evidence)
        return ToolResult(data={'_finish': True, **self.raw})


def receipt(stream):
    """Read only tool evidence from the planner's SDK events. Never expose the trace to the model."""
    events = []
    thread = None
    finish_at = None
    for line in stream.read_text().splitlines():
        msg = json.loads(line)
        payload = msg.get('payload', {})
        thread = thread or payload.get('threadId') or payload.get('thread_id')
        item = payload.get('item', {})
        if item.get('type') != 'mcpToolCall' or item.get('server') != 'rpent':
            continue
        if msg.get('method') == 'item/started' and item['tool'] == 'finish':
            finish_at = payload.get('started_at_ms')
        if msg.get('method') != 'item/completed':
            continue
        images = [sha256(b64decode(b['data'])).hexdigest()
                  for b in (item.get('result') or {}).get('content', []) if b.get('type') == 'image']
        events.append(dict(tool=item['tool'], id=item['id'], status=item['status'],
                           arguments=item.get('arguments'), completed_at_ms=payload.get('completed_at_ms'),
                           image_sha256=images))
    return dict(thread_id=thread, events=events, finish_started_ms=finish_at)


def decide(request, read_frame, *, prompt=PROMPT):
    events = NullDashboardEventSink()
    tools = DecisionTools(events, read_frame)
    started = monotonic()
    audit, error = {}, None
    with TemporaryDirectory() as work:
        log = Path(work) / 'session.log'
        init_output_dir(Path(work) / 'log')
        declarations = [t.name for t in tools.list_tools()]
        planner = CodexPlanner(output_dir=work, repo_root=work, output_path=log, model=MODEL,
                               dashboard_events=events, sandbox='read-only', reasoning_effort='medium',
                               timeout_s=90)
        # The installed RPent backend passes these options directly to SDK thread_start.
        planner._thread_options.update(ephemeral=True, base_instructions=prompt,
                                       config={'web_search': 'disabled',
                                               'features': {'memories': False, 'shell_tool': False}})
        try:
            result = planner.solve(system_prompt='', user_message=request, toolkit=tools, max_turns=2)
            if result.error or not result.finish_result:
                error = dict(stage='planner', reason=str(result.stop_reason), message=str(result.error or 'No finish'))
            audit = receipt(log.with_suffix('.log.stream.jsonl'))
        except Exception as exc:
            error = dict(stage='planner', type=type(exc).__name__, message=str(exc))
        finally:
            tools.close()
    error = tools.failure or error
    raw = tools.raw
    if not error and (not raw or not raw['evidence'].strip()):
        error = dict(stage='parse', message='No valid decision')
    digest = sha256(tools.image).hexdigest() if tools.image else None
    if not error and raw['decision'] in ('execute', 'missing'):
        seen = [e for e in audit['events'] if e['tool'] == 'inspect_scene' and e['status'] == 'completed'
                and e['image_sha256'] == [digest] and e['completed_at_ms'] and audit['finish_started_ms']
                and e['completed_at_ms'] <= audit['finish_started_ms']]
        if not seen:
            error = dict(stage='observation', message='Missing SDK image receipt before decision')
    return dict(request=request, model=MODEL, elapsed_s=round(monotonic() - started, 3),
                tools=declarations, calls=tools.calls,
                image_sha256=digest,
                sdk=audit, model_decision=raw, error=error,
                decision='unknown' if error else raw['decision'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path, required=True)
    parser.add_argument('--instruction', required=True)
    args = parser.parse_args()
    OUTPUT.mkdir(exist_ok=True, parents=True)
    out = Path(mkdtemp(prefix='decision-', dir=OUTPUT))
    print('OUTPUT', out, flush=True)
    (out / 'prompt.txt').write_text(PROMPT + '\n')
    record = decide(args.instruction, args.image.read_bytes)
    record['execution'] = 'disabled_offline'
    (out / 'decision.json').write_text(json.dumps(record, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(record, ensure_ascii=False))
    return int(record['error'] is not None)


if __name__ == '__main__':
    raise SystemExit(main())

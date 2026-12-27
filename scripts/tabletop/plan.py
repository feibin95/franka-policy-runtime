"""Use RPent to produce a visual plan for one authorized tabletop request."""

from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path
from typing import Literal

from rpent.dashboard.events import NullDashboardEventSink
from rpent.planner.codex import CodexPlanner
from rpent.tools import Toolkit, ToolResult, tool
from rpent.utils.logging import init_output_dir

from scripts.phase08.judge import MODEL
from scripts.phase09a.decide import receipt


REQUEST = '把桌面所有的东西都逐一放到篮子里'
PROMPT = """你是固定 LIBERO 桌面的 RPent 规划器。这一轮只拟定计划，不执行运动。
仅支持把全部桌面物品装进篮子。若用户未明确要求这项操作，提交 unknown 和空列表。
先独立调用一次 observe_scene，收到主相机照片后再做决定。工具给出的物品标识是无顺序的词表，
用于辨认图中物品。它不保证物品在图中可见。用外观、包装辨认所有七个桌面可移动物品，
同时识别目标篮子；篮子、机器人和桌子本身不参与搬运。不能辨认任一项时提交 unknown、空列表和一句依据。
自行根据现场选完整顺序。优先从靠近镜头、抓取路线清楚的位置开始；通常先清理矮扁盒，
再考虑罐头、随后较高的盒装和瓶装物品，避免擦碰周围物品；以照片实际相对位置和遮挡为准。
通过 finish 一次提交 decision=plan、按顺序排列的七个物品标识及一句简短中文视觉依据，
指出画面里篮子与物品的位置或外观，并说明为何选择这个顺序。不要把计划当成完成结果。
只用 observe_scene 和 finish。"""


class PlanningTools(Toolkit):
    _capture_observations = False

    def __init__(self, events, image, objects):
        self.image = image
        self.objects = objects
        self.observed = False
        super().__init__(dashboard_events=events, memory=None, action_model_available=False)
        self.add_tool(self.observe_scene)
        self.add_tool(self.finish, replace=True)

    @tool(readonly=True)
    def observe_scene(self) -> ToolResult:
        """读取本次桌面照片、照片指纹和无顺序的目标识别词表。"""
        if self.observed:
            return ToolResult(data={'error': '请使用已返回的同一张照片'})
        self.observed = True
        return ToolResult(
            data={'image_sha256': sha256(self.image).hexdigest(), 'object_vocabulary': sorted(self.objects)},
            images=[self.image],
        )

    @tool(readonly=True)
    def finish(self, decision: Literal['plan', 'unknown'], targets: list[str], evidence: str) -> ToolResult:
        """提交按顺序排列的物品标识和一句简短视觉依据，不执行运动。"""
        return ToolResult(data=dict(_finish=True, decision=decision, targets=targets, evidence=evidence))


def validate_plan(result, audit, image_hash, objects):
    """Only pass forward a complete, image-bound planner decision."""
    events = audit['events']
    if ([event['tool'] for event in events] != ['observe_scene', 'finish']
            or any(event['status'] != 'completed' for event in events)
            or events[0]['image_sha256'] != [image_hash]
            or audit['finish_started_ms'] is None
            or events[0]['completed_at_ms'] is None
            or events[0]['completed_at_ms'] > audit['finish_started_ms']):
        raise ValueError('RPent did not observe this exact PNG before submitting the plan')
    if not result or result['decision'] != 'plan':
        raise ValueError('RPent could not confirm a complete visual plan')
    targets = result['targets']
    if len(targets) != len(objects) or set(targets) != set(objects):
        raise ValueError('Plan must include every supported object exactly once')
    if not result['evidence'].strip():
        raise ValueError('Plan is missing visual evidence')
    return targets


def plan(image_path, output, objects, request=REQUEST):
    if len(objects) != 7 or len(set(objects)) != 7:
        raise ValueError('The scene requires seven distinct movable object IDs')
    image = image_path.read_bytes()
    if not image.startswith(b'\x89PNG\r\n\x1a\n'):
        raise ValueError('Expected a PNG scene image')
    image_hash = sha256(image).hexdigest()
    output.mkdir(parents=True, exist_ok=False)
    log = output / 'session.log'
    stream = log.with_suffix('.log.stream.jsonl')
    init_output_dir(output / 'log')
    events = NullDashboardEventSink()
    planner = CodexPlanner(
        output_dir=str(output), repo_root=output, output_path=log, model=MODEL,
        dashboard_events=events, sandbox='read-only', reasoning_effort='medium', timeout_s=180,
    )
    planner._thread_options.update(
        ephemeral=True, base_instructions=PROMPT,
        config={'web_search': 'disabled', 'features': {'memories': False, 'shell_tool': False}},
    )
    toolkit = PlanningTools(events, image, objects)
    record = dict(accepted=False, request=request, image_sha256=image_hash, model=MODEL,
                  targets=[], evidence='', object_vocabulary=sorted(objects))
    try:
        result = planner.solve(system_prompt='', user_message=request, toolkit=toolkit, max_turns=2)
        record['sdk'] = receipt(stream) if stream.exists() else {'events': []}
        record['model_finish'] = result.finish_result
        record['stop_reason'] = result.stop_reason
        if result.error:
            raise ValueError(result.error)
        record['targets'] = validate_plan(result.finish_result, record['sdk'], image_hash, objects)
        record.update(accepted=True, evidence=result.finish_result['evidence'])
    except ValueError as exc:
        record['error'] = str(exc)
    finally:
        toolkit.close()
        (output / 'plan.json').write_text(json.dumps(record, ensure_ascii=False, indent=2) + '\n')
    return record


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True, help='New directory for this planning run')
    parser.add_argument('--objects', nargs=7, required=True)
    parser.add_argument('--request', default=REQUEST)
    args = parser.parse_args()
    try:
        record = plan(args.image.resolve(), args.output.resolve(), args.objects, args.request)
    except ValueError as exc:
        parser.error(str(exc))
    print(args.output / 'plan.json', flush=True)
    if not record['accepted']:
        print(record['error'], flush=True)
        return 1
    print(' → '.join(record['targets']), record['evidence'], flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

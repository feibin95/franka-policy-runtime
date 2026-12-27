"""Let RPent select a skill for a Chinese request. Run with python -m scripts.phase07.plan_vla."""

import argparse
import asyncio
from hashlib import sha256
import json
import os
import sys
from pathlib import Path
from tempfile import mkdtemp, TemporaryDirectory

from rpent.dashboard.events import TranscriptEvent
from rpent.utils.logging import init_output_dir

from scripts.phase07.execute_vla import OUTPUT, VlaToolkit
from scripts.rpent_planner import make_planner


# The active scene advertises the exact text accepted by the B runner.
SCENE = 'pick up the black bowl between the plate and the ramekin and place it on the plate'
PROMPT = f"""你负责 LIBERO 仿真机械臂。当前场景只能验证下列任务，英文原文为
{SCENE}
根据用户的请求选择 RPent 工具。只有物体、相对位置和目的地都匹配时，
才能调用一次 execute_vla，instruction 必须使用上面的完整英文原文。等待结果，不重试。
如果请求不匹配或有歧义，直接调用 finish 表示不支持，禁止执行动作。
只有工具返回 status=success 且 success=true 才能报告成功。
最后调用 finish，status 填 success 或 failure，summary 用简短中文说明结果和原因。
有执行记录时附回合 ID 和实际步数。只允许使用 RPent 的 execute_vla 和 finish，
不要使用其他工具、命令或文件。"""


# For a live scene the only source of the goal is the user's current request.
LIVE_PROMPT = """你负责固定工作台上的单次抓放。现场已独立检查。只将本条中文请求转为一句简短的英文动作指令。
使用小写、不带句末标点的 pick up the ... and place it ... 格式，准确保留物体、位置限定、目的地和空间关系。
禁止添加其他对象、额外动作或改变目标。无法忠实表达时用 finish 说明原因。不要访问文件或其他工具。
只调用一次 execute_vla(instruction)，等待结果，禁止重试。随后调用 finish。
只在工具返回 status=success 且 success=true 时填 success。其他情况填 failure，不能确认时明确说未确认。
summary 用中文如实反馈本次指定目标的结果，有执行记录时附回合 ID 和步数。"""


class PlannerEvents:
    """Keep tool selections from the planner transcript, separate from execution evidence."""
    enabled = False

    def __init__(self):
        self.calls = []

    def emit(self, event):
        if isinstance(event, TranscriptEvent) and event.payload.get('type') == 'tool_call':
            self.calls.append(event.payload)


def save_vision(out, task, execution):
    """Inspect only the finished episode, after the planner has returned its answer."""
    if (execution.get('episode_id') != out.name or not execution.get('steps')
            or execution.get('status') not in ('success', 'exhausted', 'terminated')):
        return
    record = dict(episode_id=out.name, task=task, steps=execution['steps'])
    try:
        from scripts.phase08.judge import judge_placement

        episode = Path(execution['report']).parent
        pair = [(episode / name).read_bytes() for name in ('main.png', 'last.png')]
        record['sha256'] = [sha256(png).hexdigest() for png in pair]
        record.update(asyncio.run(judge_placement(task, *pair)))
    except Exception as exc:
        record.update(raw=None, parsed=None, error=dict(stage='vision', type=type(exc).__name__,
                                                       message=str(exc)))
    path = out / 'vision.json'
    try:
        path.write_text(json.dumps(record, ensure_ascii=False, indent=2) + '\n')
        print('VISION_REPORT', path, file=sys.stderr)
    except OSError as exc:
        print('VISION_WRITE_ERROR', exc, file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--instruction', required=True)
    parser.add_argument('--initial-state', type=int, default=0)
    parser.add_argument('--steps', type=int, default=280)
    parser.add_argument('--vision-check', action='store_true',
                        help='Run one independent image check after the original RPent reply')
    args = parser.parse_args()
    output = OUTPUT.with_name('phase08') if args.vision_check else OUTPUT
    output.mkdir(parents=True, exist_ok=True)
    out = Path(mkdtemp(prefix='rpent-', dir=output))
    ok, reply, report = plan(args, out)
    print('RPENT_REPORT', out / 'planner.json')
    print(reply)
    if args.vision_check:
        sys.stdout.flush()
        save_vision(out, args.instruction, report['execution'])
    return 0 if ok else 1


def plan(args, out, *, prepared=None):
    """Keep the original text-only planner and its evidence check for either execution path."""
    backend = os.getenv('RPENT_MODEL', 'codex')
    if backend == 'codex':
        os.environ.setdefault('CODEX_MODEL', 'gpt-6.2-sol')
    events = PlannerEvents()
    print('RPENT_REQUEST', out.name, args.instruction, flush=True)
    with TemporaryDirectory(prefix='rpent-arm-') as work:
        init_output_dir(Path(work) / 'log')
        toolkit = VlaToolkit(events, initial_state=args.initial_state, steps=args.steps,
                             output=out, prepared=prepared)
        planner = make_planner(dict(model=backend, fixture=None, timeout=240), events, work)
        prompt = PROMPT if prepared is None else LIVE_PROMPT
        if prepared is not None:
            (out / 'execution_prompt.txt').write_text(prompt + '\n')
            if backend == 'codex':
                planner._thread_options.update(ephemeral=True, base_instructions=prompt,
                                               config={'web_search': 'disabled', 'features': {
                                                   'memories': False, 'shell_tool': False}})
                prompt = ''
        try:
            result = planner.solve(system_prompt=prompt, user_message=args.instruction,
                                   toolkit=toolkit, max_turns=2)
        finally:
            toolkit.close()

    path = out / 'result.json'
    execution = json.loads(path.read_text()) if path.exists() else {}
    finish = result.finish_result or {}
    expected = SCENE if prepared is None else prepared.instruction
    verified = (expected is not None and execution.get('episode_id') == out.name
                and execution.get('instruction') == expected
                and execution.get('status') == 'success' and execution.get('success') is True)
    ok = verified and finish.get('status') == 'success' and not result.error
    report = dict(user_request=args.instruction, backend=backend,
                  requested_model=os.getenv('CODEX_MODEL') if backend == 'codex' else backend,
                  planner_calls=events.calls, execution=execution, model_finish=finish,
                  stop_reason=result.stop_reason, error=result.error, verified_success=verified)
    (out / 'planner.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    if ok or (not verified and finish.get('status') == 'failure'):
        reply = finish.get('summary')
    else:
        reply = result.error or '规划结论与执行证据不完整或不一致，无法确认任务完成。'
    return ok, reply, report


if __name__ == '__main__':
    raise SystemExit(main())

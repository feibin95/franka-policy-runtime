"""Run the RPent planner for the two-goal tabletop demonstration."""

from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from rpent.dashboard.events import NullDashboardEventSink
from rpent.planner.codex import CodexPlanner
from rpent.tools import Toolkit, ToolResult, tool
from rpent.utils.logging import init_output_dir

from scripts.phase08.judge import MODEL
from scripts.phase09a.decide import receipt


TARGETS = {
    "put the bowl on the plate": "bowl",
    "put the wine bottle on the rack": "wine_bottle",
}
RESULT_FIELDS = ("target", "success", "stable", "can_continue", "step", "reason")
PROMPT = """你负责在仿真桌面上完成本轮用户请求。仅使用原话、实拍图和工具反馈。禁止访问文件或调用其他工具。
只执行用户明确授权且由下述两个技能支持的操作。没有明确授权或请求超出能力时，不执行动作并说明原因。
先单独调用 observe_scene，等照片返回后核对每个物品和对应目的地。当物品已经在目的地时跳过。画面看不清或无法确认时不要猜测。
自行决定先操作哪一个尚未放好的物品。每次独立调用 execute_wam，等到收到执行反馈和新的照片后才决定是否需要下一次操作。禁止并行调用、提前提交多个动作或重复操作同一个物品。
instruction 必须为 put the bowl on the plate 或 put the wine bottle on the rack。evidence 写一句当前照片中能看到的物品与目的地关系。
can_continue=false 时不再操作。两件均已放好、没有可确认的待办动作或不能再继续时，调用 finish(reply="中文答复")，用简短中文说明每件已经就位、执行结果如何或为什么不能确认。请区分现场本来已就位、实际执行成功和未能确认。"""


def write_json(path, data):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n")
    temporary.replace(path)


def read_image(path):
    image = path.read_bytes()
    if not image.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError(f"不是 PNG 照片：{path.name}")
    return image


class GoalTools(Toolkit):
    _capture_observations = False

    def _register_common_tools(self):
        self.add_tools([self.observe_scene, self.execute_wam, self.finish])

    def __init__(self, events, root, stream, feedback_timeout_s=300):
        self.root = root
        self.stream = stream
        self.feedback_timeout_s = feedback_timeout_s
        self.calls = []
        self.views = []
        self.targets = set()
        self.stable = set()
        self.can_continue = True
        self.finished = False
        super().__init__(dashboard_events=events, memory=None, action_model_available=False)

    def _reply(self, call, data, image=None):
        if image is not None:
            call["image_sha256"] = sha256(image).hexdigest()
            self.views.append((call["tool"], call["image_sha256"]))
        call["result"] = data
        return ToolResult(data=data, images=[image] if image is not None else [])

    def _record(self, name, **arguments):
        call = dict(tool=name, arguments=arguments, admitted=False)
        self.calls.append(call)
        return call

    def _reject(self, call, reason):
        self.can_continue = False
        return self._reply(call, dict(source="planner_guard", reason=reason, can_continue=False))

    def _seen_latest(self):
        if not self.views or not self.stream.exists():
            return False
        events = receipt(self.stream)["events"]
        seen = [
            (event["tool"], digest)
            for event in events
            if event["status"] == "completed"
            for digest in event["image_sha256"]
        ]
        return seen == self.views

    @tool
    def observe_scene(self) -> ToolResult:
        """Return the initial camera photograph without moving the robot."""
        call = self._record("observe_scene")
        if self.views or self.finished:
            return self._reject(call, "使用已返回的最新现场照片。")
        image = read_image(self.root / "initial.png")
        call["admitted"] = True
        return self._reply(call, {"kind": "现场照片"}, image)

    @tool
    def execute_wam(self, instruction: str, evidence: str) -> ToolResult:
        """Run one supported grasp-and-place instruction and return feedback and a fresh camera photograph."""
        call = self._record("execute_wam", instruction=instruction, evidence=evidence)
        target = TARGETS.get(instruction)
        if (
            not self.can_continue
            or self.finished
            or not self._seen_latest()
            or not target
            or target in self.targets
            or target in self.stable
            or not evidence.strip()
        ):
            return self._reject(
                call, "动作未获准。须等待最新实拍回执，只能操作有可见依据且未完成、未操作过的支持目标。"
            )

        self.targets.add(target)
        self.can_continue = False
        index = len(self.targets)
        command = self.root / f"command-{index}.json"
        response = self.root / f"result-{index}.json"
        self.raise_if_cancelled()
        write_json(command, call["arguments"])
        call.update(admitted=True, command=command.name)
        try:
            deadline = monotonic() + self.feedback_timeout_s
            while not response.exists():
                self.raise_if_cancelled()
                if monotonic() >= deadline:
                    raise TimeoutError("等待仿真执行回执超时。")
                sleep(0.05)
            feedback = json.loads(response.read_text())
            data = {key: feedback[key] for key in RESULT_FIELDS}
            if (
                data["target"] != target
                or type(data["success"]) is not bool
                or type(data["can_continue"]) is not bool
                or not isinstance(data["stable"], list)
                or not set(data["stable"]).issubset(TARGETS.values())
            ):
                raise ValueError("仿真执行回执不符合交接协议。")
            image = read_image(self.root / f"after-{index}.png")
            self.stable = set(data["stable"])
            self.can_continue = data["success"] and data["can_continue"]
            data["can_continue"] = self.can_continue
            return self._reply(call, data, image)
        except Exception as exc:
            data = dict(source="planner_bridge", reason=str(exc), can_continue=False)
            call["result"] = data
            return ToolResult(data=data, execution_uncertain=True)

    @tool
    def finish(self, reply: str) -> ToolResult:
        """Finish the task with a short Chinese reply reporting the actual outcome for each requested object."""
        call = self._record("finish", reply=reply)
        if self.finished or not self._seen_latest() or not reply.strip():
            return self._reject(call, "请先看现场实拍，再逐项说明结果。")
        self.finished = True
        call["admitted"] = True
        return self._reply(call, {"_finish": True, "reply": reply})


def plan(root, request):
    log = root / "session.log"
    stream = log.with_suffix(".log.stream.jsonl")
    events = NullDashboardEventSink()
    tools = GoalTools(events, root, stream)
    record = dict(
        request=request,
        model=MODEL,
        calls=tools.calls,
        reply=None,
        finish=None,
        sdk={"events": []},
        sdk_stream=None,
    )
    try:
        with TemporaryDirectory(prefix="rpent-goal-pair-") as work:
            init_output_dir(Path(work) / "log")
            planner = CodexPlanner(
                output_dir=work,
                repo_root=work,
                output_path=log,
                model=MODEL,
                dashboard_events=events,
                sandbox="read-only",
                reasoning_effort="medium",
                timeout_s=600,
            )
            planner._thread_options.update(
                ephemeral=True,
                base_instructions=PROMPT,
                config={"web_search": "disabled", "features": {"memories": False, "shell_tool": False}},
            )
            result = planner.solve(system_prompt="", user_message=request, toolkit=tools, max_turns=6)
        record.update(
            finish=result.finish_result,
            stop_reason=result.stop_reason,
            reply=(result.finish_result or {}).get("reply") or result.final_response,
        )
        if result.error or not tools.finished or not result.finish_result:
            record["error"] = str(result.error or "缺少有效的 RPent finish 回执。")
    except Exception as exc:
        record["error"] = str(exc)
    finally:
        try:
            tools.close()
            if stream.exists():
                record["sdk_stream"] = stream.name
                record["sdk"] = receipt(stream)
        except Exception as exc:
            record["error"] = str(exc)
        finally:
            write_json(root / "plan.json", record)
    return record


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--request", required=True)
    args = parser.parse_args()
    record = plan(args.root.resolve(), args.request)
    return int("error" in record)


if __name__ == "__main__":
    raise SystemExit(main())

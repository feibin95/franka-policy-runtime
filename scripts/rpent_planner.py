"""Python 3.11 RPent process. Only the ROS-side MotionClient can issue a goal."""

import asyncio
import json
import os
import sys
from math import isfinite
from multiprocessing.connection import Connection
from pathlib import Path
from tempfile import TemporaryDirectory

from rpent.dashboard.events import NullDashboardEventSink
from rpent.planner.base import Planner, PlannerCancellation, build_api_model
from rpent.tools import Toolkit, ToolResult, tool
from rpent.utils.logging import init_output_dir


PROMPT = """Control a simulated single axis in absolute metres. Use only move_to and finish.
Visit each explicitly requested position in order, one tool call per reply. Wait for
the measured result before deciding the next call. Never retry a move. If the task is
ambiguous, outside the rail, or a tool fails, finish with status failure. Only after
every requested stop has succeeded call finish with status success and a short summary.
Do not use shell, files, other tools, or write code."""


class AxisToolkit(Toolkit):
    # The single-axis result already contains telemetry. There is no camera or EnvState.
    _capture_observations = False

    def __init__(self, events, execute, notify):
        super().__init__(dashboard_events=events, memory=None, action_model_available=False)
        self.execute = execute
        self.notify = notify
        self.cancellation = PlannerCancellation()
        self.add_tool(self.move_to)

    @tool
    def move_to(self, position_m: float) -> ToolResult:
        """Move once and wait for the measured position and speed to settle.

        Args:
            position_m: Absolute position in metres on the closed interval [0, 10].
        """
        if self.cancellation.requested:
            return ToolResult(data={'error': 'Task already failed'})
        if not isfinite(position_m) or not 0 <= position_m <= 10:
            result = dict(goal_id=None, target_m=position_m if isfinite(position_m) else None,
                          actual_m=None, status='rejected', reason='目标须为 0–10 m 的有限值',
                          elapsed_s=0.0)
            self.notify({'rejected': result})
        else:
            result = self.execute(position_m)
        if result['status'] != 'succeeded':
            self.cancellation.cancel()
            result['error'] = result['reason']
        return ToolResult(data=result)


def make_planner(config, events, directory) -> Planner:
    if config['fixture'] is not None:
        from rpent_offline import recorded_model
        model = recorded_model(config['fixture'])
    elif config['model'] == 'codex':
        from rpent.planner.codex import CodexPlanner
        return CodexPlanner(output_dir=directory, repo_root=directory, sandbox='read-only',
                            reasoning_effort='medium', output_path=Path(directory) / 'session.log',
                            dashboard_events=events, timeout_s=config['timeout'])
    else:
        model = build_api_model(config['model'], os.getenv('RPENT_BASE_URL'))

    from rpent.planner.api_loop import ApiAgentLoop
    return ApiAgentLoop(model=model, dashboard_events=events, no_images=True,
                        timeout_s=config['timeout'])


def run(channel):
    def send(message):
        channel.send_bytes(json.dumps(message, allow_nan=False).encode())

    def execute(position_m):
        send({'move_to': position_m})
        return json.loads(channel.recv_bytes())

    os.environ.setdefault('PYDANTIC_AI_NO_BANNER', '1')
    config = json.loads(channel.recv_bytes())
    events = NullDashboardEventSink()
    with TemporaryDirectory(prefix='rpent-axis-') as directory:
        init_output_dir(Path(directory) / 'log')
        toolkit = AxisToolkit(events, execute, send)
        planner = make_planner(config, events, directory)
        try:
            result = planner.solve(system_prompt=PROMPT, user_message=config['instruction'],
                                   toolkit=toolkit, max_turns=config['max_calls'],
                                   cancellation=toolkit.cancellation)
        except asyncio.CancelledError:
            # The parent already has the failed move and owns stop confirmation.
            return
        send({'finish': result.finish_result, 'error': result.error,
              'stop_reason': result.stop_reason, 'calls': toolkit.tool_calls_used})


if __name__ == '__main__':
    with Connection(int(sys.argv[1])) as pipe:
        run(pipe)

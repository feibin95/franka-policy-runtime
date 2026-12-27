"""Shared RPent skill for one LIBERO episode. The CLI calls it without a planner."""

import argparse
import json
from pathlib import Path
import subprocess
from tempfile import mkdtemp, TemporaryDirectory
from time import monotonic

from rpent.dashboard.events import NullDashboardEventSink
from rpent.tools import Toolkit, ToolResult, tool
from rpent.utils.logging import init_output_dir


ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / 'artifacts/phase07'


class VlaToolkit(Toolkit):
    _capture_observations = False  # System 1 owns both cameras.

    def __init__(self, events, *, initial_state=0, steps=280, output=None, prepared=None):
        super().__init__(dashboard_events=events, memory=None, action_model_available=False)
        self.initial_state = initial_state
        self.steps = steps
        self.output = output
        self.prepared = prepared
        self.started = False
        self.add_tool(self.execute_vla)

    @tool
    def execute_vla(self, instruction: str) -> ToolResult:
        """Run one synchronous robot skill and wait for the measured result.

        Args:
            instruction: One English pick-and-place goal including the object, qualifiers and destination.
        """
        return self._execute_instruction(instruction)

    def _execute_instruction(self, instruction):
        if self.started:
            return ToolResult(data={'error': 'Only one episode is allowed per request'})
        self.started = True
        if not isinstance(instruction, str) or not instruction.strip():
            return ToolResult(data={'error': '缺少有效策略指令，未启动动作'})
        OUTPUT.mkdir(parents=True, exist_ok=True)
        out = self.output or Path(mkdtemp(prefix='vla-', dir=OUTPUT))
        episode = out / 'B' / f'{self.initial_state:02d}'
        log = out / 'run.log'
        data = dict(episode_id=out.name, skill_id='execute_vla', instruction=instruction,
                    status='error', success=None, steps=None, reason=None, log=str(log))
        # RPent and the MPS runner use separate Python environments.
        command = [str(ROOT / 'scripts/phase06/mac.sh'), '--group', 'B',
                   '--ids', str(self.initial_state), '--steps', str(self.steps),
                   '--instruction', instruction, '--episode-id', out.name, '--output', str(out)]
        start = monotonic()
        with log.open('a') as stream:
            print('TOOL_CALL', out.name, 'execute_vla', repr(instruction), file=stream, flush=True)
            try:
                if self.prepared is None:
                    subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT,
                                   check=True, timeout=180)
                else:
                    self.prepared.execute(instruction)
                report = json.loads((episode / 'report.json').read_text())
                if report['episode_id'] != out.name or report['task'] != instruction:
                    raise ValueError('episode or instruction mismatch')
                data.update(status=report['status'], success=report['success'],
                            steps=report['steps'], wall_s=report['wall_s'],
                            report=str(episode / 'report.json'), video=str(episode / 'episode.mp4'))
                if 'target_success' in report:
                    data.update(environment_success=report['success'], success=report['target_success'],
                                status='success' if report['target_success'] else 'incomplete',
                                stop_reason=report['status'])
                    if not report['target_success']:
                        data['reason'] = '已停止执行，未确认本次单目标达成'
                elif report.get('score_source') == 'unscored':
                    data.update(environment_success=report['success'], success=None, status='unknown',
                                reason='本场景未配置单目标判据，无法确认本次目标')
                elif report['status'] != 'success' or report['success'] is not True:
                    data['reason'] = f"LIBERO did not confirm success ({report['status']})"
            except subprocess.TimeoutExpired:
                data.update(status='timeout', reason='System 1 exceeded 180 s')
            except KeyboardInterrupt:
                data.update(status='cancelled', reason='Interrupted by user')
            except subprocess.CalledProcessError as error:
                data['reason'] = f'System 1 exited with {error.returncode}, see run.log'
            except (OSError, ValueError, KeyError) as error:
                data['reason'] = str(error)
            data['elapsed_s'] = monotonic() - start
            if data['reason']:
                data['error'] = data['reason']
            print('TOOL_RESULT', out.name, data['status'], data['success'], file=stream)
        (out / 'result.json').write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
        if self.prepared is not None and 'environment_success' in data:
            # Report only this request to the planner. Keep the original benchmark in result.json.
            fields = ('episode_id', 'instruction', 'steps', 'status', 'success', 'reason', 'error')
            return ToolResult(data={key: data[key] for key in fields if key in data})
        return ToolResult(data=data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--instruction', required=True)
    parser.add_argument('--initial-state', type=int, default=0)
    parser.add_argument('--steps', type=int, default=280)
    args = parser.parse_args()
    with TemporaryDirectory(prefix='rpent-direct-') as directory:
        init_output_dir(directory)
        toolkit = VlaToolkit(NullDashboardEventSink(), initial_state=args.initial_state,
                             steps=args.steps)
        result = toolkit.execute_tool('execute_vla', {'instruction': args.instruction})
        print(json.dumps(result.data, ensure_ascii=False, indent=2))
        return int(result.is_error)


if __name__ == '__main__':
    raise SystemExit(main())

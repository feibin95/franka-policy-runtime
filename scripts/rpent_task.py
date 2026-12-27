"""Bridge the isolated RPent planner to the ROS motion client."""

import json
import os
import subprocess
from contextlib import contextmanager
from multiprocessing import Pipe
from pathlib import Path
from time import monotonic

import rclpy


def run_task(node, instruction, fixture, timeout):
    """Run one task. The only motion operation on the private pipe is move_to."""
    scripts = Path(__file__).resolve().parent
    python = scripts.parent / '.rpent-venv/bin/python'
    config = dict(instruction=instruction, model=os.getenv('RPENT_MODEL', 'codex'),
                  fixture=json.loads(fixture.read_text()) if fixture else None,
                  timeout=timeout, max_calls=8)
    moves = []
    report = dict(backend='offline' if fixture else config['model'],
                  model_finish=None, moves=moves, holding=False, reason=None)
    if not python.exists():
        raise RuntimeError('请先运行 scripts/setup_rpent_env.sh')
    with _planner(python, scripts, config) as channel:
        deadline = monotonic() + timeout
        try:
            while True:
                if monotonic() >= deadline:
                    raise TimeoutError('规划超时')
                if not channel.poll():
                    rclpy.spin_once(node, timeout_sec=0.02)
                    continue
                event = json.loads(channel.recv_bytes())
                if 'move_to' in event:
                    target = event['move_to']
                    print(f'RPent → move_to({target:g})', flush=True)
                    # RPent waits for this reply. EOF here means the planner has gone away.
                    result = node.move_to(target, min(90.0, deadline - monotonic()),
                                          cancelled=channel.poll)
                    moves.append(result)
                    print('MOVE_RESULT', json.dumps(result, ensure_ascii=False), flush=True)
                    channel.send_bytes(json.dumps(result).encode())
                    if result['status'] != 'succeeded':
                        raise RuntimeError(result['reason'])
                elif 'rejected' in event:
                    moves.append(event['rejected'])
                    raise RuntimeError(event['rejected']['reason'])
                else:
                    report['model_finish'] = event['finish']
                    report['stop_reason'] = event['stop_reason']
                    report['calls'] = event['calls']
                    if event['error'] or (event['finish'] or {}).get('status') != 'success':
                        raise RuntimeError(event['error'] or (event['finish'] or {}).get('summary')
                                           or event['stop_reason'] or '模型未确认结束')
                    if not moves:
                        raise RuntimeError('模型结束，但没有经实测确认的目标')
                    if not node.finish_task():
                        raise RuntimeError(node.failure or '未确认位置保持')
                    report['holding'] = True
                    break
        except (Exception, KeyboardInterrupt) as exc:
            reason = ('用户取消' if isinstance(exc, KeyboardInterrupt)
                      else str(exc) or '规划器连接中断')
            report['reason'] = node.failure or reason
            report['holding'] = node.cancel_task(reason)
            if not report['holding']:
                report['reason'] += '，执行状态未知'
    print('RPENT_REPORT', json.dumps(report, ensure_ascii=False), flush=True)
    return 1 if report['reason'] else 0


@contextmanager
def _planner(python, scripts, config):
    # Pass JSON through an inherited pipe. No ROS imports or model credentials in messages.
    parent, child = Pipe()
    with parent, child, subprocess.Popen(
        [python, '-E', scripts / 'rpent_planner.py', str(child.fileno())],
        pass_fds=(child.fileno(),), start_new_session=True,
    ) as proc:
        child.close()
        parent.send_bytes(json.dumps(config).encode())
        try:
            yield parent
        finally:
            parent.close()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()

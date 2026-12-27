#!/usr/bin/env python3
"""Measure the real direct Robot/Policy/Scheduler processes in isolated ROS domains.

Source install/setup.bash first. Example: python3 scripts/benchmark_inference.py
--target-position 1 --delays 0 200 --jobs 2
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import math
import os
import re
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import tempfile
import time

from run_demo import stop_children

ROOT = Path(__file__).resolve().parents[1]


def stats(values):
    if not values:
        return {'count': 0, 'min': None, 'mean': None, 'median': None, 'p95': None, 'max': None}
    ordered = sorted(values)
    return {'count': len(values), 'min': ordered[0], 'mean': statistics.mean(values),
            'median': statistics.median(values), 'p95': ordered[math.ceil(.95 * len(ordered)) - 1],
            'max': ordered[-1]}


def worker(mode, delay, target, timeout, domain):
    # Each worker is a separate Python process: DDS domain selection precedes rclpy.init().
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_STATIC_PEERS', None)
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    from ament_index_python.packages import get_package_prefix
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from robot_policy_interfaces.msg import DirectActionChunk, DirectExecutionFeedback
    from std_msgs.msg import Empty
    from std_srvs.srv import Trigger

    children, feedback, chunks, heartbeat = [], [], [], []
    node = None
    result = {'mode': mode, 'delay_ms': delay, 'target_position': target,
              'domain_id': domain, 'status': 'failed', 'errors': [],
              'raw': {'feedback': feedback, 'chunks': chunks, 'heartbeat_monotonic_ns': heartbeat}}
    logfiles = []
    def on_feedback(m):
        feedback.append({k: getattr(m, k) for k in (
            'execution_epoch', 'observation_id', 'chunk_id', 'request_id',
            'total_executed_count', 'executed_monotonic_ns', 'executed_count',
            'action_count', 'source_index', 'position')})
    def on_chunk(m):
        chunks.append({k: getattr(m, k) for k in (
            'execution_epoch', 'observation_id', 'chunk_id', 'request_id',
            'observed_count', 'captured_monotonic_ns', 'inference_start_ns',
            'inference_end_ns', 'observed_position')} | {'action_count': len(m.actions),
            'action_x': [a.x for a in m.actions]})
    def check():
        for name, process in children:
            if process.poll() is not None:
                raise RuntimeError(f'{name} exited with status {process.returncode}')
    def interrupt(_signum, _frame):
        raise KeyboardInterrupt()
    try:
        signal.signal(signal.SIGTERM, interrupt)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('inference_benchmark_probe')
        node.create_subscription(DirectExecutionFeedback, '/robot/execution_feedback', on_feedback, 1000)
        node.create_subscription(DirectActionChunk, '/policy/action_chunk', on_chunk, 1000)
        node.create_subscription(Empty, '/policy/heartbeat', lambda _: heartbeat.append(time.monotonic_ns()), 1000)
        client = node.create_client(Trigger, '/scheduler/start')
        executable_dir = Path(get_package_prefix('robot_policy_demo')) / 'lib' / 'robot_policy_demo'
        specs = [('direct_robot', ['observation_mode:=completion']),
                 ('policy_adapter', ['direct_mode:=true', 'chunk_size:=50', f'inference_delay_ms:={delay}']),
                 ('direct_scheduler', [f'trigger_mode:={mode}', 'auto_start:=false',
                                       'execution_horizon:=10', 'low_watermark:=5', 'control_frequency:=20.0'])]
        for name, params in specs:
            log = tempfile.TemporaryFile(mode='w+t')
            logfiles.append((name, log))
            cmd = [str(executable_dir / name), '--ros-args']
            for param in params:
                cmd.extend(['-p', param])
            children.append((name, subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                                    start_new_session=True)))
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            check()
            rclpy.spin_once(node, timeout_sec=.05)
            if (client.service_is_ready() and node.count_publishers('/robot/execution_feedback') >= 1
                    and node.count_publishers('/policy/action_chunk') >= 1
                    and node.count_publishers('/policy/heartbeat') >= 1
                    and node.count_subscribers('/robot/planning_observation') >= 2
                    and node.count_subscribers('/policy/action_chunk') >= 2
                    and heartbeat):
                break
        else:
            raise RuntimeError('ROS discovery or heartbeat did not become ready within 20 seconds')
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 10
        while True:
            while not future.done() and time.monotonic() < deadline:
                check()
                rclpy.spin_once(node, timeout_sec=.05)
            if not future.done():
                raise RuntimeError('scheduler start timed out')
            response = future.result()
            if response.success:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError(f'scheduler start failed: {response.message}')
            rclpy.spin_once(node, timeout_sec=.1)
            future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + timeout
        while not feedback or feedback[-1]['position'] < target - 1e-9:
            check()
            if time.monotonic() >= deadline:
                raise RuntimeError(f'target not reached within {timeout}s')
            rclpy.spin_once(node, timeout_sec=.05)
        # Stop at the first observed target feedback; do not include later execution.
        result['status'] = 'completed'
    except (Exception, KeyboardInterrupt) as exc:
        result['errors'].append(f'{type(exc).__name__}: {exc}')
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        stop_children(children)
        for name, log in logfiles:
            log.seek(0)
            content = log.read()
            if name == 'direct_scheduler':
                result['raw']['scheduler_switches'] = [
                    {'request_id': int(m.group(1)), 'skipped': int(m.group(2)),
                     'cancelled': int(m.group(3)), 'selected': int(m.group(4)),
                     'sent': int(m.group(5))}
                    for m in re.finditer(r'SWITCH request=(\d+) skipped=(\d+) cancelled=(\d+) selected=(\d+) sent=(\d+)', content)]
            if result['status'] != 'completed':
                result.setdefault('process_logs', {})[name] = content[-12000:]
            log.close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    analyze(result)
    return result


def analyze(result):
    raw = result['raw']
    fb, chunks, hb = raw['feedback'], raw['chunks'], raw['heartbeat_monotonic_ns']
    errors = result['errors']
    by_key = {(c['execution_epoch'], c['request_id'], c['chunk_id']): c for c in chunks}
    intervals, boundaries, rounds = [], [], {}
    if fb and fb[0]['total_executed_count'] != 1:
        errors.append('first execution feedback was missed or execution did not start at one')
    for i, f in enumerate(fb):
        key = (f['execution_epoch'], f['request_id'], f['chunk_id'])
        c = by_key.get(key)
        if c is None:
            errors.append(f'feedback {i}: missing matching chunk {key}')
        else:
            expected = c['observed_count'] + f['source_index'] + 1
            if f['total_executed_count'] != expected:
                errors.append(f'feedback {i}: total {f["total_executed_count"]} != observed_count + source_index + 1 ({expected})')
            if f['observation_id'] != c['observation_id']:
                errors.append(f'feedback {i}: observation ID mismatch')
            if f['source_index'] >= c['action_count']:
                errors.append(f'feedback {i}: source index outside chunk')
            else:
                predicted = c['observed_position'] + sum(c['action_x'][:f['source_index'] + 1])
                if not math.isclose(f['position'], predicted, abs_tol=1e-8):
                    errors.append(f'feedback {i}: position does not match predicted action')
        group = rounds.setdefault(str(key), {'execution_epoch': key[0], 'request_id': key[1],
                                             'chunk_id': key[2], 'executed_steps': 0,
                                             'first_source_index': f['source_index'],
                                             'last_source_index': f['source_index']})
        if f['executed_count'] != group['executed_steps'] + 1:
            errors.append(f'feedback {i}: per-round execution count is not consecutive')
        if group['executed_steps'] and f['source_index'] != group['last_source_index'] + 1:
            errors.append(f'feedback {i}: source indices are not consecutive within round')
        group['executed_steps'] += 1
        group['last_source_index'] = f['source_index']
        if i:
            previous = fb[i - 1]
            dt = (f['executed_monotonic_ns'] - previous['executed_monotonic_ns']) / 1e6
            intervals.append(dt)
            if f['chunk_id'] != previous['chunk_id'] or f['request_id'] != previous['request_id']:
                boundaries.append(dt)
            if f['total_executed_count'] != previous['total_executed_count'] + 1:
                errors.append(f'feedback {i}: execution count is not consecutive')
            if dt <= 0:
                errors.append(f'feedback {i}: execution time is not increasing')
            if f['position'] < previous['position'] - 1e-8:
                errors.append(f'feedback {i}: position moved backwards')
    for group in rounds.values():
        group['skipped_steps'] = group['first_source_index']
    inference = [(c['inference_end_ns'] - c['inference_start_ns']) / 1e6 for c in chunks]
    if any(x < 0 for x in inference):
        errors.append('inference timestamps are reversed')
    hb = [t for t in hb if chunks and fb and chunks[0]['captured_monotonic_ns'] <= t <= fb[-1]['executed_monotonic_ns']]
    heartbeat_intervals = [(b - a) / 1e6 for a, b in zip(hb, hb[1:])]
    if heartbeat_intervals and max(heartbeat_intervals) > 1000:
        errors.append('heartbeat gap exceeded 1000 ms during measurement')
    if len(hb) < 2:
        errors.append('fewer than two heartbeats observed')
    if result['status'] == 'completed' and (not fb or not chunks):
        errors.append('missing feedback or chunks')
    duration = ((fb[-1]['executed_monotonic_ns'] - chunks[0]['captured_monotonic_ns']) / 1e9
                if fb and chunks else None)
    elapsed = ((fb[-1]['executed_monotonic_ns'] - fb[0]['executed_monotonic_ns']) / 1e9
               if len(fb) > 1 else None)
    used = {(f['execution_epoch'], f['request_id'], f['chunk_id']) for f in fb}
    if fb and not raw.get('scheduler_switches'):
        errors.append('scheduler switch log missing; replacement count unavailable')
    result['summary'] = {'measurement_start': 'first observation capture',
        'measurement_end': 'first feedback at or beyond target', 'task_duration_s': duration,
        'final_position': fb[-1]['position'] if fb else None, 'executed_steps': len(fb),
        'actual_execution_hz': (len(fb) - 1) / elapsed if elapsed and elapsed > 0 else None,
        'inference_ms': stats(inference), 'execution_interval_ms': stats(intervals),
        'cross_chunk_interval_ms': stats(boundaries), 'heartbeat_interval_ms': stats(heartbeat_intervals),
        'rounds': list(rounds.values()), 'skipped_steps': sum(r['skipped_steps'] for r in rounds.values()),
        'replacement_count': max(0, len(raw.get('scheduler_switches', [])) - 1),
        'cancelled_queued_steps': sum(x['cancelled'] for x in raw.get('scheduler_switches', [])),
        'chunks_received': len(chunks), 'chunks_with_execution': len(used),
        'chunks_without_observed_execution': sum((c['execution_epoch'], c['request_id'], c['chunk_id']) not in used for c in chunks)}
    if errors:
        result['status'] = 'failed'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target-position', type=float, default=10.0)
    parser.add_argument('--delays', nargs='+', type=int, default=[0, 100, 200, 400, 800, 1200])
    parser.add_argument('--modes', nargs='+', choices=['sync', 'async'], default=['sync', 'async'])
    parser.add_argument('--jobs', type=int, default=1)
    parser.add_argument('--timeout', type=float, default=600)
    parser.add_argument('--output', type=Path, default=ROOT / 'artifacts/inference-benchmark.json')
    parser.add_argument('--worker', nargs=4, metavar=('MODE', 'DELAY', 'DOMAIN', 'FILE'), help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not 0 < args.target_position <= 10 or not 1 <= args.jobs <= 22 or args.timeout <= 0 or any(d < 0 for d in args.delays):
        parser.error('target must be in (0, 10], jobs must be 1..22, timeout positive, delays non-negative')
    if args.worker:
        mode, delay, domain, path = args.worker
        result = worker(mode, int(delay), args.target_position, args.timeout, int(domain))
        Path(path).write_text(json.dumps(result, ensure_ascii=False, indent=2))
        return int(result['status'] != 'completed')
    cases = [(mode, delay) for mode in args.modes for delay in args.delays]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    results = [None] * len(cases)
    # Allocate fixed per-worker domains; processes on the same slot never overlap.
    import queue
    domains = queue.Queue()
    for domain in range(233 - min(args.jobs, len(cases)), 233):
        domains.put(domain)
    def run_case(index, case):
        domain = domains.get()
        try:
            with tempfile.TemporaryDirectory() as tmp:
                output = Path(tmp) / 'result.json'
                command = [sys.executable, __file__, '--worker', case[0], str(case[1]), str(domain), str(output),
                           '--target-position', str(args.target_position), '--timeout', str(args.timeout)]
                proc = subprocess.run(command)
                if output.exists():
                    return index, json.loads(output.read_text())
                return index, {'mode': case[0], 'delay_ms': case[1], 'status': 'failed',
                               'errors': [f'worker exited {proc.returncode} without report']}
        finally:
            domains.put(domain)
    try:
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            futures = [pool.submit(run_case, i, case) for i, case in enumerate(cases)]
            for future in as_completed(futures):
                i, result = future.result()
                results[i] = result
                print(f'{result["mode"]} {result["delay_ms"]}ms: {result["status"]}', flush=True)
                args.output.write_text(json.dumps({'configuration': {'target_position': args.target_position,
                    'delays_ms': args.delays, 'modes': args.modes, 'jobs': args.jobs,
                    'timeout_s': args.timeout, 'chunk_size': 50, 'horizon': 10,
                    'control_hz': 20, 'low_watermark': 5, 'dispatch_basis': 'published'}, 'results': results}, ensure_ascii=False, indent=2))
    except KeyboardInterrupt:
        print('Interrupted; partial results retained.', file=sys.stderr)
        return 130
    print(f'Results: {args.output}', flush=True)
    return int(any(r is None or r['status'] != 'completed' for r in results))


if __name__ == '__main__':
    sys.exit(main())

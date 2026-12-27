#!/usr/bin/env python3
"""Measure live controllers on an identical 10-point trajectory and a reversal."""

import argparse
import json
import os
import random
import subprocess
from bisect import bisect_right
from math import ceil, isclose
from pathlib import Path
from statistics import fmean
from tempfile import TemporaryFile
from time import monotonic

from ament_index_python.packages import get_package_prefix
import rclpy
from robot_policy_demo.trajectory_interpolator import TrajectoryInterpolator
from robot_policy_interfaces.msg import ExecutionFeedback, TimedTrajectory
from std_msgs.msg import Empty
from std_srvs.srv import Trigger

from ros2_control_backend import CONTROLLERS, start_ros2_control
from measure_system0 import (
    ACTION_PERIOD, DT, MIN_HOLD, POSITION_TOL, SPACING_M, SPEED_TOL, WAYPOINTS, metrics,
)
from run_demo import check_children, stop_children


OUTPUT = Path(__file__).resolve().parents[1] / 'artifacts' / 'jtc' / 'tracking.json'
STEPS = round(8.0 / DT)
WAYPOINT_TICKS = round(ACTION_PERIOD / DT)
TIMES = [(i * WAYPOINT_TICKS) * DT for i in range(1, WAYPOINTS + 1)]
POSITIONS = [i * SPACING_M for i in range(1, WAYPOINTS + 1)]
CHUNK_ID = 1
REFERENCE_TOL = 1e-8
SIGNALS = (
    'reference_position_m', 'reference_velocity_m_s', 'actual_position_m',
    'actual_velocity_m_s', 'control_force_N',
)


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


class Probe:
    def __init__(self, node, backend):
        self.backend = backend
        self.node = node
        self.previous = None
        self.first_active = None
        self.frames = []
        self.turn = []
        self.trajectory = node.create_publisher(TimedTrajectory, '/policy/trajectory', 10)
        self.heartbeat = node.create_publisher(Empty, '/policy/heartbeat', 1)
        self.feedback = node.create_subscription(
            ExecutionFeedback, '/robot/execution_feedback', self.record, 256)
        self.start = node.create_client(Trigger, '/scheduler/start')
        self.next_heartbeat = 0.0

    def record(self, report):
        if report.motion_start_tick and self.first_active is None:
            self.first_active = report
        if len(self.frames) == STEPS + 1:
            if report.chunk_id == CHUNK_ID + 1:
                if not self.turn:
                    self.turn.append(self.previous)
                self.turn.append(report)
            self.previous = report
            return
        if report.chunk_id == CHUNK_ID and not self.frames:
            require(self.previous is not None and self.previous.chunk_id == 0,
                    'Missing the measured tick immediately before trajectory activation')
            self.frames.append(self.previous)
        if self.frames:
            require(report.chunk_id == CHUNK_ID, 'Trajectory was replaced during the final hold')
            self.frames.append(report)
        self.previous = report

    def wait(self, condition, children, seconds, description):
        deadline = monotonic() + seconds
        while not condition():
            check_children(children)
            now = monotonic()
            require(now < deadline, f'Timed out waiting for {description}')
            if now >= self.next_heartbeat:
                self.heartbeat.publish(Empty())
                self.next_heartbeat = now + 0.1
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def capture(self, children):
        self.wait(lambda: self.start.service_is_ready()
                  and self.trajectory.get_subscription_count()
                  and self.heartbeat.get_subscription_count()
                  and self.node.count_publishers('/robot/execution_feedback'),
                  children, 15, 'scheduler, policy and feedback endpoints')
        # Discovery is asynchronous. The server may need one more heartbeat.
        deadline = monotonic() + 5
        while True:
            future = self.start.call_async(Trigger.Request())
            self.wait(future.done, children, max(0.0, deadline - monotonic()), 'start response')
            if future.result().success:
                break
        self.wait(lambda: self.first_active is not None, children, 3, 'first active feedback')
        first = self.first_active
        observation_id = first.timestamp.sec * 1_000_000_000 + first.timestamp.nanosec
        self.trajectory.publish(TimedTrajectory(
            times=TIMES, positions=POSITIONS, request_id=first.control_tick,
            observation_id=observation_id, expected_count=0, chunk_id=CHUNK_ID, source_offset=0))
        self.wait(lambda: len(self.frames) == STEPS + 1, children, 13, '8 s of trajectory feedback')
        require(all(frame.request_id == first.control_tick and frame.observation_id == observation_id
                    for frame in self.frames[1:]), 'Feedback did not echo the submitted trajectory IDs')
        return self.frames, self.check_turn(children)

    def check_turn(self, children):
        # Equal spacing on a straight line would also pass with a linear interpolator.
        times = [0.05, 0.10, 0.15, 0.20]
        positions = [0.11, 0.114, 0.109, 0.101]
        last = self.frames[-1]
        self.trajectory.publish(TimedTrajectory(
            times=times, positions=positions, request_id=last.control_tick,
            observation_id=last.timestamp.sec * 1_000_000_000 + last.timestamp.nanosec,
            expected_count=last.total_executed_count, chunk_id=CHUNK_ID + 1, source_offset=0))
        self.wait(lambda: len(self.turn) >= 23, children, 3, 'reversal and endpoint hold')
        spline = TrajectoryInterpolator([0.0, *times], [self.turn[0].position, *positions])
        x_ref, v_ref = spline.sample(0.0)
        errors = []
        for tick, (before, after) in enumerate(zip(self.turn, self.turn[1:]), 1):
            require(after.control_tick == before.control_tick + 1, 'Missing reversal tick')
            force = 4 * (x_ref - before.position) + 4 * (v_ref - before.velocity)
            t = tick * DT
            if self.backend == 'jtc_velocity':
                # The JTC uses the interval-end slope, including the final waypoint.
                # Feedback switches to a stationary reference once that interval ends.
                feedforward = spline.sample(t)[1] if t <= times[-1] else 0.0
                force = 4 * (feedforward + (x_ref - before.position) - before.velocity)
            if self.backend == 'forward_position':
                due = bisect_right(times, round(t, 10))
                x_ref = positions[due - 1] if due else self.turn[0].position
                v_ref = 0.0
            else:
                x_ref, v_ref = spline.sample(t) if t < times[-1] else (positions[-1], 0.0)
            if self.backend in ('forward_position', 'jtc_position'):
                force = 4 * (x_ref - before.position) - 4 * before.velocity
            errors.append((abs(after.reference_position - x_ref),
                           abs(after.reference_velocity - v_ref), abs(after.force - force)))
        maxima = list(map(max, zip(*errors)))
        require(max(maxima) <= REFERENCE_TOL, f'Reversal reference or effort mismatch: {maxima}')
        return dict(times_s=times, positions_m=positions, ticks=len(errors),
                    max_position_difference_m=maxima[0], max_velocity_difference_m_s=maxima[1],
                    max_force_difference_N=maxima[2])


def run_trial(backend):
    children = []
    node = None
    with TemporaryFile() as log:
        try:
            if backend != 'python':
                start_ros2_control(children, task_mode=False, log=log, controller=backend)
            else:
                executable = (Path(get_package_prefix('robot_policy_demo')) / 'lib'
                              / 'robot_policy_demo' / 'integrated_robot')
                command = [str(executable), '--ros-args', '-p', 'auto_start:=false',
                           '-p', 'mass:=1.0', '-p', 'kp:=4.0', '-p', 'kd:=4.0']
                children.append(('integrated_robot', subprocess.Popen(
                    command, start_new_session=True, stdout=log, stderr=subprocess.STDOUT)))
            node = rclpy.create_node('tracking_probe')
            return Probe(node, backend).capture(children)
        except Exception:
            log.seek(0)
            print(log.read().decode(errors='replace'), flush=True)
            raise
        finally:
            if node is not None:
                node.destroy_node()
            stop_children(children, task_mode=True)


def trace(frames):
    rows = []
    previous_ns = frames[0].executed_monotonic_ns
    for step, frame in enumerate(frames):
        require(frame.control_tick == frames[0].control_tick + step,
                f'Non-contiguous control ticks at sample {step}')
        time_s = round(step * DT, 10)
        expected_time = min(step * DT, TIMES[-1])
        expected_count = bisect_right(TIMES, expected_time)
        require(isclose(frame.trajectory_time_s, expected_time, abs_tol=1e-9),
                f'Unexpected trajectory time at sample {step}: {frame.trajectory_time_s}')
        require(frame.executed_count == frame.total_executed_count == expected_count,
                f'Unexpected waypoint consumption at sample {step}: {frame.executed_count}')
        if step:
            require(frame.action_count == WAYPOINTS
                    and frame.remaining_count == WAYPOINTS - expected_count
                    and frame.motion_start_tick == frames[0].motion_start_tick,
                    f'Trajectory state changed at sample {step}')
            require(frame.executed_monotonic_ns > previous_ns,
                    f'Execution monotonic timestamp did not advance at sample {step}')
        rows.append(dict(
            time_s=time_s, control_tick=frame.control_tick, chunk_id=frame.chunk_id,
            motion_start_tick=frame.motion_start_tick, trajectory_time_s=frame.trajectory_time_s,
            request_id=frame.request_id, observation_id=frame.observation_id,
            executed_count=frame.executed_count, total_executed_count=frame.total_executed_count,
            action_count=frame.action_count, remaining_count=frame.remaining_count,
            executed_monotonic_ns=frame.executed_monotonic_ns,
            period_ms=(frame.executed_monotonic_ns - previous_ns) / 1e6 if step else None,
            reference_position_m=frame.reference_position, reference_velocity_m_s=frame.reference_velocity,
            actual_position_m=frame.position, actual_velocity_m_s=frame.velocity,
            position_error_m=frame.reference_position - frame.position, control_force_N=frame.force))
        previous_ns = frame.executed_monotonic_ns
    require(rows[-1]['executed_count'] == WAYPOINTS
            and abs(rows[-1]['actual_position_m'] - POSITIONS[-1]) <= POSITION_TOL
            and abs(rows[-1]['actual_velocity_m_s']) <= SPEED_TOL,
            'Trajectory did not reach and hold the final target')
    for waypoint, target in enumerate(POSITIONS, start=1):
        require(isclose(rows[waypoint * WAYPOINT_TICKS]['reference_position_m'], target,
                        abs_tol=REFERENCE_TOL, rel_tol=0.0),
                f'Reference did not reach waypoint {waypoint}')
    return rows


def summarize(rows):
    summary = metrics('trajectory', rows)
    periods = sorted(row['period_ms'] for row in rows[1:])
    summary['control_period_ms'] = dict(mean=fmean(periods),
                                        p95=periods[ceil(0.95 * len(periods)) - 1],
                                        max=periods[-1])
    require(summary['settling_time_s'] is not None, 'Final hold did not satisfy settling criteria')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controllers', action='store_true', help='Include all ros2_control modes')
    args = parser.parse_args()
    output = OUTPUT.parents[1] / 'controllers' / 'tracking.json' if args.controllers else OUTPUT
    backends = ('python', *CONTROLLERS) if args.controllers else ('python', 'jtc_effort')
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(151, 180))
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_STATIC_PEERS', None)
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    traces = {}
    turns = {}
    rclpy.init()
    try:
        for backend in backends:
            try:
                key = 'jtc' if not args.controllers and backend == 'jtc_effort' else backend
                frames, turns[key] = run_trial(backend)
                traces[key] = trace(frames)
            except Exception as exc:
                raise RuntimeError(f'{backend} backend: {exc}') from exc

    finally:
        rclpy.try_shutdown()

    differences = {
        signal: max(abs(a[signal] - b[signal])
                    for a, b in zip(traces['python'][1:], traces['jtc_effort' if args.controllers else 'jtc'][1:]))
        for signal in SIGNALS
    }
    report = dict(
        dt_s=DT, mass_kg=1.0, kp=4.0, kd=4.0, control_steps=STEPS, duration_s=STEPS * DT,
        waypoint_times_s=TIMES, waypoint_positions_m=POSITIONS,
        position_tolerance_m=POSITION_TOL, speed_tolerance_m_s=SPEED_TOL, min_hold_s=MIN_HOLD,
        reference_absolute_tolerance=REFERENCE_TOL,
        sample_definition=('Time zero is the measured hold tick immediately before activation. '
                           'Chunk frames report end-of-step state; force applies to the preceding interval.'),
        difference_definition='Python vs JTC Effort, matching ticks from activation through 8 s.',
        control_period_definition='Adjacent execution-side monotonic timestamps. P95 is nearest rank.',
        max_same_tick_absolute_difference=differences,
        reversal_check=turns,
        metrics={backend: summarize(rows) for backend, rows in traces.items()},
        traces=traces,
    )
    if not args.controllers:
        report['reversal_vs_hermite'] = report.pop('reversal_check')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    require(all(differences[signal] <= REFERENCE_TOL for signal in SIGNALS),
            f'Same-tick references, measured states or forces differ beyond tolerance; see {output}')
    print(output)


if __name__ == '__main__':
    main()

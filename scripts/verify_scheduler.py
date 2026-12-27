"""Verify the installed ROS nodes in a private domain with real DDS traffic."""
import json
import os
import random
import re
import subprocess
import sys
import tempfile
import time
import traceback
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PointStamped, Vector3
from robot_policy_interfaces.msg import ActionChunk, ScheduledAction
from std_msgs.msg import Empty, Int64
from std_srvs.srv import Trigger


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def header_key(header):
    return stamp_ns(header.stamp), header.frame_id


def signature(msg):
    return [*header_key(msg.header), msg.observation_id, msg.chunk_id,
            msg.action_index, msg.action_count, msg.vector.x, msg.vector.y, msg.vector.z]


class Probe:
    def __init__(self, predicted=50, selected=10):
        self.predicted = predicted
        self.selected = selected
        self.report = {'domain': int(os.environ['ROS_DOMAIN_ID']), 'checks': {}, 'errors': []}
        self.node = rclpy.create_node('scheduler_verifier')
        self.children = []
        self.logs = {}
        self.observations = []
        self.planning_frames = []
        self.forwarded = None
        self.cutoff = 0
        self.permits = []
        self.heartbeats = 0
        self.chunks = []
        self.proposals = []
        self.commands = []
        self.gate = self.node.create_publisher(PointStamped, '/robot/planning_observation', 10)
        self.node.create_subscription(PointStamped, '/robot/observation', self.observations.append, 10)
        self.node.create_subscription(PointStamped, '/test/planning_observation', self.on_observation, 10)
        self.node.create_subscription(ActionChunk, '/policy/action_chunk', self.chunks.append, 10)
        self.node.create_subscription(ScheduledAction, '/policy/proposed_action', self.capture(self.proposals), 10)
        self.node.create_subscription(ScheduledAction, '/robot/command', self.capture(self.commands), 10)
        self.node.create_subscription(Int64, '/execution/permit', lambda m: self.permits.append(m.data), 10)
        self.node.create_subscription(Empty, '/policy/heartbeat', self.on_heartbeat, 10)
        self.reset = self.node.create_client(Trigger, '/execution/reset')

    def on_heartbeat(self, _):
        self.heartbeats += 1

    def on_observation(self, msg):
        self.planning_frames.append(msg)

    @staticmethod
    def capture(target):
        def callback(msg, info):
            target.append((msg, info['source_timestamp']))
        return callback

    def wait(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            rclpy.spin_once(self.node, timeout_sec=0.02)
        if not predicate():
            raise RuntimeError(f'timed out: {description}')

    def settle(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def check(self, name, condition, evidence):
        self.report['checks'][name] = {'passed': bool(condition), 'evidence': evidence}

    def launch(self, name, args=(), log_name=None):
        log_name = log_name or name
        log = tempfile.TemporaryFile(mode='w+')
        self.logs[log_name] = log
        executable = Path(get_package_prefix('robot_policy_demo')) / 'lib' / 'robot_policy_demo' / name
        self.children.append(subprocess.Popen([str(executable), *args], stdout=log, stderr=subprocess.STDOUT))

    def log(self, name):
        log = self.logs[name]
        log.flush()
        log.seek(0)
        return log.read()

    def stop_children(self):
        for child in self.children:
            if child.poll() is None:
                child.terminate()
        for child in self.children:
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        self.children.clear()

    def full_stack(self, mode, frequency):
        for name in ('policy_adapter', 'action_scheduler', 'execution_guard'):
            args = []
            if self.predicted == 5 and name == 'policy_adapter':
                args = ['--ros-args', '-p', 'chunk_size:=5']
            elif self.selected == 5 and name == 'action_scheduler':
                args = ['--ros-args', '-p', 'execution_horizon:=5']
            self.launch(name, args)
        robot_args = ['--ros-args', '-r', '/robot/planning_observation:=/test/planning_observation']
        if mode == 'completion':
            robot_args.extend(['-p', 'observation_mode:=completion'])
        elif frequency != 2.0:
            robot_args.extend(['-p', f'observation_frequency:={frequency}'])
        self.launch('sim_robot', robot_args)
        self.wait(lambda: self.reset.service_is_ready() and self.heartbeats > 0
                  and self.gate.get_subscription_count() >= 2
                  and self.node.count_subscribers('/execution/permit') >= 3
                  and self.node.count_publishers('/test/planning_observation') == 1,
                  10, 'full stack discovery and heartbeat')
        # Guard and the probe discover the heartbeat publisher independently.
        deadline = time.monotonic() + 5
        while True:
            future = self.reset.call_async(Trigger.Request())
            self.wait(future.done, 3, 'reset response')
            if future.result().success:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError(f'reset failed: {future.result().message}')
            self.settle(0.1)
        self.wait(lambda: bool(self.permits) and self.permits[-1] > 0, 3, 'valid permit')
        self.cutoff = self.permits[-1]
        self.wait(lambda: bool(self.planning_frames), 3, 'first planning observation')
        self.forwarded = self.planning_frames[0]
        if stamp_ns(self.forwarded.header.stamp) <= self.cutoff:
            raise RuntimeError('planning observation predates reset')
        self.gate.publish(self.forwarded)
        self.wait(lambda: self.forwarded is not None and len(self.commands) >= self.selected, 5, 'selected commands')
        self.wait(lambda: len(self.planning_frames) >= 2, 3, 'next planning observation')
        self.settle(0.3)
        next_frame = self.planning_frames[1]
        between = [o for o in self.observations
                   if stamp_ns(self.forwarded.header.stamp) < stamp_ns(o.header.stamp)
                   < stamp_ns(next_frame.header.stamp)]
        self.check('planning_after_last_command',
                   len(self.planning_frames) == 2 and next_frame in self.observations
                   and stamp_ns(next_frame.header.stamp) >= self.commands[-1][1]
                   and (mode != 'completion' or not between),
                   {'mode': mode, 'intermediate_raw_frames': len(between)})
        if mode == 'periodic':
            frames = [self.forwarded, *between, next_frame]
            intervals = [(stamp_ns(b.header.stamp) - stamp_ns(a.header.stamp)) / 1e9
                         for a, b in zip(frames, frames[1:])]
            mean_period = sum(intervals) / len(intervals)
            self.check('raw_period', abs(mean_period * frequency - 1) < 0.15
                       and (frequency == 2.0 or len(between) > 0),
                       {'requested_hz': frequency, 'mean_period_s': mean_period})
        self.check_full_stack()

    def check_full_stack(self):
        observation = self.forwarded
        chunk = self.chunks[0]
        source = header_key(observation.header)
        chunk_stamp = stamp_ns(chunk.generated_at)
        vectors = [[v.x, v.y, v.z] for v in chunk.actions]
        valid_chunk = (len(self.chunks) == 1 and header_key(chunk.header) == source
                       and chunk.observation_id == source[0] and chunk.chunk_id > 0
                       and chunk_stamp >= source[0] and len(vectors) == self.predicted
                       and all(abs(v[0] - 0.5 / self.predicted) < 1e-9 and v[1:] == [0.0, 0.0] for v in vectors))
        self.check('single_source_chunk', valid_chunk,
                   {'source': source, 'generated_at_ns': chunk_stamp, 'vectors': vectors,
                    'chunk_count': len(self.chunks), 'chunk_id': chunk.chunk_id})
        proposed = [signature(m) for m, _ in self.proposals]
        commanded = [signature(m) for m, _ in self.commands]
        valid_actions = (len(proposed) == self.selected and proposed == commanded
                         and all(row[:2] == list(source) and row[2] == source[0]
                                 and row[3] == chunk.chunk_id and row[4] == i and row[5] == self.selected
                                 and abs(row[6] - vectors[i][0]) < 1e-9 and row[7:] == [0.0, 0.0]
                                 for i, row in enumerate(proposed)))
        self.check('ordered_proposals_and_commands', valid_actions, proposed)
        intervals = [(self.proposals[i+1][1] - self.proposals[i][1]) / 1e6 for i in range(self.selected - 1)]
        self.check('20hz_source_timestamps', all(35 <= x <= 65 for x in intervals),
                   {'intervals_ms': intervals, 'tolerance_ms': [35, 65]})
        publishers = [p.node_name for p in self.node.get_publishers_info_by_topic('/robot/command')]
        self.check('guard_only_command_publisher', publishers == ['execution_guard'], publishers)
        transitions = re.findall(r'x: ([\d.-]+) -> ([\d.-]+)', self.log('sim_robot'))
        step = 0.5 / self.predicted
        expected = [(f'{i * step:.2f}', f'{(i + 1) * step:.2f}')
                    for i in range(self.selected)]
        self.check('robot_execution', transitions == expected, transitions)
        subsequent = [o.point.x for o in self.planning_frames[1:]]
        self.check('next_observation_position', bool(subsequent) and abs(subsequent[0] - self.selected * step) < 1e-9, subsequent)
        remaining = re.findall(r'ACTION_PUBLISHED .*?step=(\d+) remaining=(\d+)', self.log('action_scheduler'))
        accepted = re.findall(
            r'CHUNK_ACCEPTED chunk=(\d+) observation=(\d+) predicted=(\d+) selected=(\d+) trimmed=(\d+)',
            self.log('action_scheduler'))
        expected_accept = (str(chunk.chunk_id), str(chunk.observation_id), str(self.predicted),
                           str(self.selected), str(self.predicted - self.selected))
        self.check('chunk_acceptance_log', accepted == [expected_accept], accepted)
        self.check('queue_drained_no_replay', len(proposed) == self.selected and
                   remaining == [(str(i), str(self.selected - 1 - i))
                                 for i in range(self.selected)], remaining)

    def make_chunk(self, chunk_id):
        now = time.time_ns()
        msg = ActionChunk()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 1_000_000_000)
        msg.header.frame_id = 'world'
        msg.observation_id = now
        msg.chunk_id = chunk_id
        msg.actions = [Vector3(x=(i + 1) / 1000) for i in range(50)]
        return msg

    def wait_count(self, count):
        self.wait(lambda: len(self.proposals) >= count, 3, f'{count} proposals')

    def ids_since(self, index):
        return [(m.chunk_id, m.action_index) for m, _ in self.proposals[index:]]

    def prefix_valid(self, index, chunk):
        actions = [m for m, _ in self.proposals[index:]]
        return all(header_key(m.header) == header_key(chunk.header)
                   and m.observation_id == chunk.observation_id and m.chunk_id == chunk.chunk_id
                   and m.action_index == i and m.action_count == 10
                   and m.vector.x == chunk.actions[i].x and m.vector.y == 0.0
                   and m.vector.z == 0.0 for i, m in enumerate(actions))

    def isolated_scheduler(self):
        self.stop_children()
        self.wait(lambda: not any(info.node_name == 'action_scheduler' for info in
                                  self.node.get_subscriptions_info_by_topic('/policy/action_chunk')),
                  10, 'previous scheduler departure')
        self.launch('action_scheduler', log_name='isolated')
        permit = self.node.create_publisher(Int64, '/execution/permit', 10)
        chunks = self.node.create_publisher(ActionChunk, '/policy/action_chunk', 10)
        # Inspect endpoint identity: the probe itself also subscribes to both topics.
        def scheduler_ready():
            return all(any(info.node_name == 'action_scheduler' for info in
                           self.node.get_subscriptions_info_by_topic(topic))
                       for topic in ('/execution/permit', '/policy/action_chunk'))
        self.wait(scheduler_ready, 10, 'isolated scheduler subscriptions')
        def send_permit(value):
            permit.publish(Int64(data=value))
        initial_generation = time.time_ns()
        send_permit(initial_generation)
        self.settle(0.05)
        a = self.make_chunk(101)
        base = len(self.proposals)
        chunks.publish(a)
        self.wait_count(base + 1)
        chunks.publish(a)
        chunks.publish(self.make_chunk(102))
        self.wait_count(base + 10)
        send_permit(initial_generation)
        self.settle(0.12)
        busy = self.ids_since(base)
        self.check('busy_preserves_first_chunk',
                   busy == [(101, i) for i in range(10)] and self.prefix_valid(base, a),
                   {'ids': busy, 'vectors': [signature(m) for m, _ in self.proposals[base:]]})
        chunks.publish(a)
        self.settle(0.12)
        self.check('duplicate_no_replay', len(self.proposals) == base + 10, self.ids_since(base))
        send_permit(initial_generation)
        self.stop_and_recover(send_permit, chunks)
        self.expire_and_recover(send_permit, chunks)
        fault_log = self.log('isolated')
        reasons = re.findall(r'CHUNK_DROPPED[^\n]*', fault_log)
        accepted = re.findall(
            r'CHUNK_ACCEPTED chunk=(\d+) observation=(\d+) predicted=(\d+) selected=(\d+) trimmed=(\d+)',
            fault_log)
        drops = re.findall(r'CHUNK_DROPPED reason=(\w+) remaining=(\d+) chunk=(\d+)', fault_log)
        self.check('acceptance_logs', all(any(row[0] == str(chunk_id) and row[2:] == ('50', '10', '40')
                                               for row in accepted)
                                          for chunk_id in (101, 103, 104, 105, 106)), accepted)
        self.check('fault_logs', all('reason=' + reason in fault_log for reason in
                   ('BUSY', 'DUPLICATE')) and
                   any(reason == 'GUARD_STOPPED' and chunk == '103' and int(left) == 9
                       for reason, left, chunk in drops) and
                   any(reason == 'PERMIT_TIMEOUT' and chunk == '105' and 0 < int(left) < 10
                       for reason, left, chunk in drops), {'lines': reasons, 'parsed': drops})

    def stop_and_recover(self, permit, chunks):
        c = self.make_chunk(103)
        base = len(self.proposals)
        chunks.publish(c)
        self.wait_count(base + 1)
        permit(0)
        self.settle(0.3)
        stopped = self.ids_since(base)
        stopped_prefix = self.prefix_valid(base, c)
        generation = time.time_ns()
        permit(generation)
        self.settle(0.05)
        chunks.publish(c)
        self.settle(0.12)
        after = len(self.proposals)
        permit(generation)
        recovery = self.make_chunk(104)
        chunks.publish(recovery)
        self.wait_count(after + 10)
        self.settle(0.08)
        recovered = self.ids_since(after)
        self.check('stop_clears_and_reset_recovers', stopped == [(103, 0)] and stopped_prefix and
                   after == base + 1 and recovered == [(104, i) for i in range(10)] and
                   self.prefix_valid(after, recovery),
                   {'before_reset': stopped, 'after_reset': recovered})

    def expire_and_recover(self, permit, chunks):
        permit(0)
        self.settle(0.05)
        permit(time.time_ns())
        self.settle(0.70)
        e = self.make_chunk(105)
        base = len(self.proposals)
        chunks.publish(e)
        self.wait_count(base + 1)
        self.settle(0.35)
        expired = self.ids_since(base)
        expired_prefix = self.prefix_valid(base, e)
        generation = time.time_ns()
        permit(generation)
        self.settle(0.05)
        chunks.publish(e)
        self.settle(0.12)
        after = len(self.proposals)
        permit(generation)
        recovery = self.make_chunk(106)
        chunks.publish(recovery)
        self.wait_count(after + 10)
        self.settle(0.08)
        recovered = self.ids_since(after)
        self.check('expiry_clears_and_reset_recovers', 1 <= len(expired) < 10 and
                   expired == [(105, i) for i in range(len(expired))] and expired_prefix and
                   after == base + len(expired) and
                   recovered == [(106, i) for i in range(10)] and
                   self.prefix_valid(after, recovery),
                   {'before_expiry': expired, 'after_reset': recovered})

    def close(self):
        self.stop_children()
        for log in self.logs.values():
            log.close()
        self.node.destroy_node()


def main():
    os.environ['ROS_DOMAIN_ID'] = str(random.SystemRandom().randrange(1, 91))
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    os.environ.pop('ROS_STATIC_PEERS', None)
    rclpy.init()
    report = {'domain': int(os.environ['ROS_DOMAIN_ID']), 'checks': {}, 'errors': []}
    try:
        for predicted, selected, mode, frequency in (
            (50, 10, 'periodic', 2.0), (5, 5, 'periodic', 2.0),
            (50, 10, 'completion', None), (50, 10, 'periodic', 30.0),
        ):
            probe = Probe(predicted, selected)
            try:
                probe.full_stack(mode, frequency)
                if predicted == 50 and frequency == 2.0:
                    probe.isolated_scheduler()
            except Exception:
                probe.report['errors'].append(traceback.format_exc())
            finally:
                probe.close()
            prefix = f'{predicted}_to_{selected}'
            if mode == 'completion':
                prefix += '.completion'
            elif frequency != 2.0:
                prefix += f'.{frequency:g}Hz'
            report['checks'].update({f'{prefix}.{name}': value
                                     for name, value in probe.report['checks'].items()})
            report['errors'].extend(f'{prefix}: {error}' for error in probe.report['errors'])
    finally:
        rclpy.shutdown()
    report['passed'] = not report['errors'] and bool(report['checks']) and all(
        check['passed'] for check in report['checks'].values())
    out = Path(__file__).resolve().parents[1] / 'artifacts' / 'action-scheduler.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())

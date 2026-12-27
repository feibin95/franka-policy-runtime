"""Exercise the scheduler with controlled ROS traffic and no execution feedback."""
import json
import os
import random
import subprocess
import tempfile
import time
import traceback
from pathlib import Path

# Set before importing rclpy: this probe must not interact with a running demo.
os.environ['ROS_DOMAIN_ID'] = str(random.randint(181, 183))
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Vector3
from robot_policy_demo.direct_robot import DirectRobot
from robot_policy_demo.protocol import observation_key, stamp_ns
from robot_policy_interfaces.msg import DirectActionChunk, ObservationRequest, ScheduledAction
from std_msgs.msg import Empty


class Probe:
    def __init__(self):
        self.node = rclpy.create_node('switch_verifier')
        self.requests, self.commands = [], []
        self.request_times, self.command_times = [], []
        self.request_sub = self.node.create_subscription(
            ObservationRequest, '/robot/observation_request', self.on_request, 10)
        self.command_sub = self.node.create_subscription(
            ScheduledAction, '/robot/command', self.on_command, 10)
        self.chunk_pub = self.node.create_publisher(DirectActionChunk, '/policy/action_chunk', 10)
        self.heartbeat_pub = self.node.create_publisher(Empty, '/policy/heartbeat', 10)
        self.heartbeat = self.node.create_timer(0.1, lambda: self.heartbeat_pub.publish(Empty()))
        self.child = None
        self.log = None
        self.report = {'domain': int(os.environ['ROS_DOMAIN_ID']), 'checks': {}, 'errors': []}
        self.chunk_serial = 0

    def on_request(self, msg):
        self.requests.append(msg)
        self.request_times.append(time.monotonic())

    def on_command(self, msg):
        self.commands.append(msg)
        self.command_times.append(time.monotonic())

    def wait(self, predicate, description, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            if self.child and self.child.poll() is not None:
                raise RuntimeError(f'scheduler exited while waiting for {description}')
            rclpy.spin_once(self.node, timeout_sec=0.01)
        if not predicate():
            raise AssertionError(f'timed out waiting for {description}')

    def settle(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def check(self, name, condition, evidence):
        self.report['checks'][name] = {'passed': bool(condition), 'evidence': evidence}
        if not condition:
            raise AssertionError(f'{name}: {evidence}')

    def start(self, mode):
        self.requests.clear()
        self.commands.clear()
        self.request_times.clear()
        self.command_times.clear()
        executable = Path(get_package_prefix('robot_policy_demo')) / 'lib/robot_policy_demo/direct_scheduler'
        self.log = tempfile.TemporaryFile(mode='w+')
        self.child = subprocess.Popen(
            [str(executable), '--ros-args', '-p', f'trigger_mode:={mode}', '-p', 'auto_start:=true'],
            stdout=self.log, stderr=subprocess.STDOUT)
        self.wait(lambda: len(self.requests) >= 1, f'{mode} initial request')

    def stop(self):
        if self.child:
            if self.child.poll() is None:
                self.child.terminate()
            try:
                self.child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()
            self.child = None
        if self.log:
            self.log.seek(0)
            output = self.log.read()
            self.log.close()
            self.log = None
            return output
        return ''

    def chunk(self, request, observed_count, position):
        msg = DirectActionChunk()
        self.chunk_serial += 1
        ns = time.time_ns() + self.chunk_serial
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        msg.header.frame_id = 'base_link'
        msg.observation_id = msg.chunk_id = ns
        msg.execution_epoch, msg.request_id = request.execution_epoch, request.request_id
        msg.observed_count, msg.observed_position = observed_count, position
        now = time.monotonic_ns()
        msg.captured_monotonic_ns = now - 2_000_000
        msg.inference_start_ns = now - 1_000_000
        msg.inference_end_ns = now
        msg.generated_at = msg.header.stamp
        msg.actions = [Vector3(x=0.01, y=0.0, z=0.0) for _ in range(50)]
        self.chunk_pub.publish(msg)
        return msg

    def check_rate(self, name, start, end):
        elapsed = self.command_times[end - 1] - self.command_times[start - 1]
        period = elapsed / (end - start)
        self.check(name, 0.035 <= period <= 0.065,
                   {'steps': [start, end], 'mean_period_ms': round(period * 1000, 2)})

    def async_switch(self):
        self.start('async')
        a = self.chunk(self.requests[0], 0, 0.0)
        self.wait(lambda: len(self.commands) >= 6 and len(self.requests) >= 2,
                  'A6 and asynchronous request')
        self.check('async_request_on_A5',
                   abs(self.request_times[1] - self.command_times[4]) < 0.035
                   and self.request_times[1] < self.command_times[5],
                   {'request_minus_A5_ms': round((self.request_times[1] - self.command_times[4]) * 1000, 2)})
        # Model a frame sampled after A6, then inference completes after A8.
        observed_count = len(self.commands)
        self.check('sample_after_A5', observed_count >= 6 and observed_count < 9,
                   {'observed_count': observed_count})
        self.wait(lambda: len(self.commands) >= 8, 'A8 before B arrives')
        b = self.chunk(self.requests[1], observed_count, observed_count * 0.01)
        self.wait(lambda: any(c.chunk_id == b.chunk_id for c in self.commands), 'first B command')
        first_b = next(i for i, c in enumerate(self.commands) if c.chunk_id == b.chunk_id)
        a_count = first_b
        self.check('A_sequence', all(c.chunk_id == a.chunk_id and c.source_index == i
                                     for i, c in enumerate(self.commands[:first_b])),
                   {'A_count': a_count, 'source_indices': [c.source_index for c in self.commands[:first_b]]})
        self.check('B_skips_since_sample',
                   self.commands[first_b].source_index == a_count - observed_count
                   and self.commands[first_b].action_index == 0,
                   {'observed_count': observed_count, 'A_count_at_switch': a_count,
                    'B_source_index': self.commands[first_b].source_index})
        self.check('unsent_A_exists', a_count < 10, {'A_count_at_switch': a_count})
        self.wait(lambda: len(self.commands) >= first_b + 3, 'three B commands')
        self.check('B_cancels_unsent_A', all(c.chunk_id == b.chunk_id for c in self.commands[first_b:]),
                   {'chunks_after_switch': [c.chunk_id for c in self.commands[first_b:]]})
        self.check_rate('async_20hz', 1, 8)
        self.stop()
        self.settle(0.2)

    def observation_before_command(self):
        # Force the legal cross-topic order: B is sampled before Robot receives A1.
        robot = DirectRobot()
        try:
            for request_id in (1, 2):
                robot.on_request(ObservationRequest(execution_epoch=1, request_id=request_id))
            for request_id, source_index in ((1, 0), (2, 1)):
                frame = robot.frames[request_id]
                robot.on_command(ScheduledAction(
                    header=frame.header, observation_id=stamp_ns(observation_key(frame.header)),
                    chunk_id=request_id, execution_epoch=1, request_id=request_id,
                    source_index=source_index, action_index=0, action_count=1,
                    vector=Vector3(x=0.01)))
            self.check('new_observation_preserves_in_transit_command',
                       robot.total_executed_count == 2 and abs(robot.x - 0.02) < 1e-9,
                       {'executed': robot.total_executed_count, 'position': robot.x})
        finally:
            robot.destroy_node()

    def sync_completion(self):
        self.start('sync')
        a = self.chunk(self.requests[0], 0, 0.0)
        self.wait(lambda: len(self.commands) >= 10 and len(self.requests) >= 2,
                  'ten sync commands and next request')
        self.check('sync_ten_steps', len(self.commands) == 10 and all(
            c.chunk_id == a.chunk_id and c.action_index == i and c.source_index == i
            for i, c in enumerate(self.commands)),
            {'commands': len(self.commands), 'indices': [c.source_index for c in self.commands]})
        self.check('sync_request_on_A10', abs(self.request_times[1] - self.command_times[9]) < 0.035,
                   {'request_minus_A10_ms': round((self.request_times[1] - self.command_times[9]) * 1000, 2)})
        self.check_rate('sync_20hz', 1, 10)
        self.settle(0.15)
        self.check('sync_waits_for_new_chunk', len(self.commands) == 10 and len(self.requests) == 2,
                   {'commands': len(self.commands), 'requests': len(self.requests)})
        self.stop()
        self.settle(0.2)


def main():
    rclpy.init(args=[])
    probe = Probe()
    try:
        probe.async_switch()
        probe.sync_completion()
        probe.observation_before_command()
    except Exception:
        probe.report['errors'].append(traceback.format_exc())
    finally:
        log = probe.stop()
        if probe.report['errors']:
            probe.report['scheduler_log'] = log
        probe.report['passed'] = not probe.report['errors'] and all(
            c['passed'] for c in probe.report['checks'].values())
        path = Path(__file__).resolve().parents[1] / 'artifacts' / 'switch-verification.json'
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(probe.report, ensure_ascii=False, indent=2) + '\n')
        probe.node.destroy_node()
        rclpy.shutdown()
        print(f"{'PASS' if probe.report['passed'] else 'FAIL'}: {path}")
    return 0 if probe.report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

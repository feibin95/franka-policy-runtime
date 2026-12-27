"""Verify direct-mode recovery using the real scheduler, robot and policy nodes."""
import json
import os
import subprocess
import tempfile
import time
import traceback
from pathlib import Path

os.environ['ROS_DOMAIN_ID'] = '184'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
import rclpy
from ament_index_python.packages import get_package_prefix
from robot_policy_interfaces.msg import (
    DirectActionChunk, DirectExecutionFeedback, DirectPlanningObservation,
    ObservationRequest, ScheduledAction,
)
from std_srvs.srv import Trigger


class Verification:
    def __init__(self):
        self.node = rclpy.create_node('direct_recovery_verifier')
        self.requests, self.observations, self.chunks = [], [], []
        self.commands, self.feedback = [], []
        for msg, topic, target in (
            (ObservationRequest, '/robot/observation_request', self.requests),
            (DirectPlanningObservation, '/robot/planning_observation', self.observations),
            (DirectActionChunk, '/policy/action_chunk', self.chunks),
            (ScheduledAction, '/robot/command', self.commands),
            (DirectExecutionFeedback, '/robot/execution_feedback', self.feedback),
        ):
            self.node.create_subscription(msg, topic, target.append, 100)
        self.stop_client = self.node.create_client(Trigger, '/scheduler/stop')
        self.reset_client = self.node.create_client(Trigger, '/scheduler/reset')
        self.children = []
        self.logs = []
        self.report = {'domain': 184, 'checks': {}, 'errors': []}

    def wait(self, condition, what, timeout=6):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            if any(p.poll() is not None for p in self.children):
                raise RuntimeError(f'node exited while waiting for {what}')
            rclpy.spin_once(self.node, timeout_sec=0.01)
        if not condition():
            raise AssertionError(f'timed out waiting for {what}')

    def settle(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def check(self, name, ok, evidence):
        self.report['checks'][name] = {'passed': bool(ok), 'evidence': evidence}
        if not ok:
            raise AssertionError(f'{name}: {evidence}')

    def start(self, delay, *, relay=False):
        self.requests.clear()
        self.observations.clear()
        self.chunks.clear()
        self.commands.clear()
        self.feedback.clear()
        root = Path(get_package_prefix('robot_policy_demo')) / 'lib/robot_policy_demo'
        for name, params in (
            ('direct_robot', ['-r', '/robot/command:=/test/command',
                              '-r', '/robot/execution_feedback:=/test/feedback'] if relay else []),
            ('policy_adapter', ['-p', 'direct_mode:=true', '-p', f'first_response_delay_s:={delay}']),
            ('direct_scheduler', ['-p', 'trigger_mode:=sync' if relay else 'trigger_mode:=async', '-p', 'auto_start:=true']),
        ):
            log = tempfile.TemporaryFile(mode='w+')
            self.logs.append((name, log))
            self.children.append(subprocess.Popen(
                [str(root / name), '--ros-args', *params], stdout=log, stderr=subprocess.STDOUT))
        self.wait(lambda: bool(self.observations), 'initial observation')
        self.wait(lambda: self.stop_client.service_is_ready() and self.reset_client.service_is_ready(),
                  'scheduler services')

    def stop_nodes(self):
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
        logs = {}
        for name, log in self.logs:
            log.seek(0)
            logs[name] = log.read()
            log.close()
        self.logs.clear()
        return logs

    def call(self, client, name):
        future = client.call_async(Trigger.Request())
        self.wait(future.done, f'{name} response')
        response = future.result()
        self.check(f'{name}_service_{len(self.report["checks"])}', response.success,
                   {'success': response.success, 'message': response.message})

    def recovery(self):
        self.start(1.5)
        old_epoch = self.observations[0].execution_epoch
        self.call(self.stop_client, 'stop_inference')
        self.settle(0.15)
        self.check('stopped_before_first_inference', not self.commands and not self.feedback,
                   {'commands': len(self.commands), 'feedback': len(self.feedback)})
        self.call(self.reset_client, 'reset_after_stop')
        self.wait(lambda: any(o.execution_epoch != old_epoch for o in self.observations), 'new epoch observation')
        new_epoch = next(o.execution_epoch for o in self.observations if o.execution_epoch != old_epoch)
        self.wait(lambda: any(f.execution_epoch == new_epoch for f in self.feedback), 'motion after reset')
        self.wait(lambda: any(c.execution_epoch == old_epoch for c in self.chunks), 'old delayed inference')
        self.settle(0.2)
        self.check('old_inference_cannot_move_robot', not any(f.execution_epoch == old_epoch for f in self.feedback),
                   {'old_epoch': old_epoch, 'new_epoch': new_epoch,
                    'old_chunks': sum(c.execution_epoch == old_epoch for c in self.chunks),
                    'old_feedback': sum(f.execution_epoch == old_epoch for f in self.feedback)})
        self.check('recovered_after_stop', any(f.execution_epoch == new_epoch for f in self.feedback),
                   {'new_epoch_feedback': sum(f.execution_epoch == new_epoch for f in self.feedback)})
        # Direct reset while moving must start a new epoch and resume actual motion.
        self.call(self.reset_client, 'reset_while_running')
        self.wait(lambda: any(o.execution_epoch not in (old_epoch, new_epoch) for o in self.observations),
                  'running reset observation')
        third_epoch = next(o.execution_epoch for o in self.observations
                           if o.execution_epoch not in (old_epoch, new_epoch))
        self.wait(lambda: any(f.execution_epoch == third_epoch for f in self.feedback),
                  'motion after running reset')
        self.check('running_reset_resumes', third_epoch > new_epoch and
                   any(f.execution_epoch == third_epoch for f in self.feedback),
                   {'previous_epoch': new_epoch, 'new_epoch': third_epoch,
                    'new_epoch_feedback': sum(f.execution_epoch == third_epoch for f in self.feedback)})
        self.stop_nodes()
        self.settle(0.3)

    def lose_last(self, drop):
        # Relay only in the test process. Robot still applies real commands and counts them.
        applied = []
        command_pub = self.node.create_publisher(ScheduledAction, '/test/command', 10)
        feedback_pub = self.node.create_publisher(DirectExecutionFeedback, '/robot/execution_feedback', 10)

        def command(msg):
            if drop != 'command' or msg.action_index + 1 < msg.action_count:
                command_pub.publish(msg)

        def feedback(msg):
            applied.append(msg)
            if drop != 'feedback' or msg.executed_count < msg.action_count:
                feedback_pub.publish(msg)

        cmd_sub = self.node.create_subscription(ScheduledAction, '/robot/command', command, 10)
        fb_sub = self.node.create_subscription(DirectExecutionFeedback, '/test/feedback', feedback, 10)
        try:
            self.start(0.3, relay=True)
            # Dispatch progresses after publication even if the last step is unconfirmed.
            self.wait(lambda: len(self.observations) >= 2, 'next request after last publication')
            self.settle(0.15)
            first = self.observations[0].request_id
            counts = tuple(sum(m.request_id == first for m in stream)
                           for stream in (self.commands, applied, self.feedback))
            expected = (10, 9 if drop == 'command' else 10, 9)
            self.check(f'lost_last_{drop}', counts == expected,
                       dict(sent=counts[0], applied=counts[1], reported=counts[2]))
        finally:
            self.stop_nodes()
            self.node.destroy_subscription(cmd_sub)
            self.node.destroy_subscription(fb_sub)
            self.node.destroy_publisher(command_pub)
            self.node.destroy_publisher(feedback_pub)
            self.settle(0.3)

    def expired_plan(self):
        self.start(3.5)
        epoch = self.observations[0].execution_epoch
        self.wait(lambda: any(c.execution_epoch == epoch for c in self.chunks), 'expired inference', timeout=6)
        self.settle(0.5)
        self.check('expired_plan_no_motion',
                   any(r.execution_epoch == epoch and r.request_id == 0 for r in self.requests)
                   and not self.commands and not self.feedback,
                   {'commands': len(self.commands), 'feedback': len(self.feedback),
                    'chunks': len(self.chunks), 'delay_seconds': 3.5})


def main():
    rclpy.init()
    test = Verification()
    try:
        test.recovery()
        test.lose_last('command')
        test.lose_last('feedback')
        test.expired_plan()
    except Exception:
        test.report['errors'].append(traceback.format_exc())
    finally:
        logs = test.stop_nodes()
        if test.report['errors']:
            test.report['logs'] = logs
        test.report['passed'] = not test.report['errors'] and all(
            check['passed'] for check in test.report['checks'].values())
        path = Path(__file__).resolve().parents[1] / 'artifacts/direct-recovery-verification.json'
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(test.report, ensure_ascii=False, indent=2) + '\n')
        test.node.destroy_node()
        rclpy.shutdown()
        print(f"{'PASS' if test.report['passed'] else 'FAIL'}: {path}")
    return 0 if test.report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

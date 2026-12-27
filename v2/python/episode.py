#!/usr/bin/env python3
"""Run an episode against the simulator through the ROS safety guard."""
import argparse
import json
import math
import os
import signal
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, TimeoutException
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Empty, Int64
from std_srvs.srv import Trigger
from robot_vla_interfaces.msg import Observation, ActionChunk
from runtime_ipc import Worker

LEASE_S = 0.8
OBS_MAX_S = 3.5
MAX_STEPS = 300


class PermitLost(RuntimeError):
    pass


def key(msg):
    s = msg.source
    return (int(s.generation), int(s.observation_id))


class Episode(Node):
    def __init__(self):
        super().__init__('v2_episode')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.callback_executor = SingleThreadedExecutor()
        self.callback_executor.add_node(self)
        self.observations = self.create_publisher(Observation, '/v2/observation', qos)
        self.create_subscription(Int64, '/v2/permit', self.on_permit, qos)
        self.create_subscription(Empty, '/v2/heartbeat', self.on_heartbeat, qos)
        self.heartbeat_at = None
        self.heartbeat_source_ns = 0
        self.permit_message_source_ns = 0
        self.permit_message_value = None
        self.create_subscription(ActionChunk, '/v2/command', self.on_command, qos)
        self.create_subscription(ActionChunk, '/v2/proposed', self.on_proposed, qos)
        self.reset_client = self.create_client(Trigger, '/v2/reset')
        self.permit = 0
        self.permit_until = 0.0
        self.last_permit_sent_ns = 0
        self.permit_message_at = None
        self.revoked = set()
        self.generation = 0
        self.commands = []
        self.proposals = []
        self.events = []
        self.steps = 0
        self.sim = Worker('sim')
        self.rounds = []
        self.rollout_start = None
        self.last_step_finished = None
        self.simulator_steps = None

    def on_heartbeat(self, _msg, info):
        self.heartbeat_at = time.monotonic()
        self.heartbeat_source_ns = info.get('source_timestamp', 0)

    def expire_permit(self):
        if self.permit > 0 and time.monotonic() >= self.permit_until:
            self.revoked.add(self.permit)
            self.permit = 0
            self.permit_until = 0.0

    def on_permit(self, msg, info):
        self.expire_permit()
        now = time.monotonic()
        sent_ns = info.get('source_timestamp', 0)
        age = (time.time_ns() - sent_ns) / 1e9 if sent_ns else float('inf')
        # A delayed or reordered message cannot renew or revoke a newer lease.
        if sent_ns <= self.last_permit_sent_ns or not 0 <= age < LEASE_S:
            return
        self.last_permit_sent_ns = sent_ns
        self.permit_message_at = now
        self.permit_message_source_ns = sent_ns
        self.permit_message_value = int(msg.data)
        gen = int(msg.data)
        if gen <= 0:
            if self.permit > 0:
                self.revoked.add(self.permit)
            if self.generation > 0:
                self.revoked.add(self.generation)
            self.permit = 0
            self.permit_until = 0.0
            self.events.append({'event': 'permit_revoked', 't': now})
            return
        if gen in self.revoked or gen < self.generation or gen < self.permit:
            return
        self.permit = gen
        self.permit_until = now + LEASE_S - age

    def on_command(self, msg):
        self.commands.append((time.monotonic(), msg))

    def on_proposed(self, msg):
        self.proposals.append((time.monotonic(), key(msg)))

    def spin(self, seconds=0.0):
        # Run available callbacks until the wait set is empty. The bound keeps
        # a continuously busy publisher from starving a pending action check.
        for i in range(100):
            try:
                handler, _, _ = self.callback_executor.wait_for_ready_callbacks(
                    timeout_sec=seconds if i == 0 else 0)
            except TimeoutException:
                break
            handler()
            handler.result()

    def wait(self, predicate, timeout, what):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.spin(min(0.05, max(0, deadline - time.monotonic())))
            if predicate():
                return
        raise RuntimeError('timeout waiting for ' + what)

    def reset(self):
        self.wait(lambda: self.reset_client.service_is_ready(), 20, 'reset service')
        fut = self.reset_client.call_async(Trigger.Request())
        self.wait(fut.done, 10, 'reset response')
        response = fut.result()
        if response is None or not response.success:
            raise RuntimeError('reset rejected: ' + (response.message if response else 'no response'))
        self.wait(lambda: self.permit > self.generation and
                  self.permit not in self.revoked and time.monotonic() < self.permit_until,
                  10, 'new generation permit')
        self.generation = self.permit
        self.events.append({'event': 'reset', 'generation': self.generation,
                            'message': response.message, 't': time.monotonic()})

    def ready(self):
        self.wait(lambda: self.observations.get_subscription_count() >= 2 and
                  self.count_publishers('/v2/command') >= 1 and
                  self.count_publishers('/v2/proposed') >= 1 and
                  self.count_publishers('/v2/permit') >= 1 and
                  self.count_publishers('/v2/heartbeat') >= 1 and
                  self.reset_client.service_is_ready(), 30, 'ROS peers')
        # Model loading and warm-up finish before policy begins sending heartbeats.
        self.wait(lambda: self.heartbeat_at is not None and
                  time.monotonic() - self.heartbeat_at < LEASE_S and
                  (bool(self.events) or self.permit > 0), 60, 'policy warm-up and permit heartbeats')

    def observe(self, obs_id, refresh=False):
        start = time.monotonic()
        data = self.sim.call({'op': 'observe', 'refresh': refresh})
        acquired = time.monotonic()
        captured_ns = int(data['captured_ns'])
        age = (time.time_ns() - captured_ns) / 1e9
        if not 0 <= age <= OBS_MAX_S:
            raise RuntimeError('observation already stale or timestamp invalid')
        captured_monotonic = acquired - age
        if len(data['scene']) != 256 * 256 * 3 or len(data['wrist']) != 256 * 256 * 3:
            raise RuntimeError('invalid image dimensions')
        state = list(data['state'])
        if len(state) != 8 or not all(math.isfinite(float(x)) for x in state):
            raise RuntimeError('invalid robot state')
        obs = Observation(check_fields=True)
        obs.source.generation = self.generation
        obs.source.observation_id = obs_id
        obs.source.captured_at.sec, obs.source.captured_at.nanosec = divmod(captured_ns, 1_000_000_000)
        for name, pixels in [('scene_camera', data['scene']), ('wrist_camera', data['wrist'])]:
            image = Image()
            image.header.stamp = obs.source.captured_at
            image.height, image.width = 256, 256
            image.encoding, image.step = 'rgb8', 256 * 3
            image.data = pixels
            setattr(obs, name, image)
        obs.robot_state = state
        obs.task = data['task']
        self.spin()
        if not self.allowed(self.generation):
            raise RuntimeError('permit unavailable before observation')
        self.observations.publish(obs)
        published = time.monotonic()
        return {'key': (self.generation, obs_id), 'capture_start': start,
                'acquired': acquired, 'captured_monotonic': captured_monotonic,
                'published': published, 'state': state,
                'stamp': (obs.source.captured_at.sec, obs.source.captured_at.nanosec)}

    def allowed(self, generation):
        self.expire_permit()
        return (generation == self.generation == self.permit and
                generation not in self.revoked and time.monotonic() < self.permit_until)

    def command_for(self, observation, timeout=8):
        target = observation['key']
        found = []
        def available():
            for received, msg in self.commands:
                if key(msg) == target:
                    found.append((received, msg))
                    return True
            return False
        self.wait(available, timeout, 'command for ' + str(target))
        received, msg = found[0]
        if not 1 <= len(msg.actions) <= 10:
            raise RuntimeError('invalid action count')
        if (msg.source.captured_at.sec, msg.source.captured_at.nanosec) != observation['stamp']:
            raise RuntimeError('command observation timestamp mismatch')
        actions = [list(a.values) for a in msg.actions]
        if any(len(a) != 7 or not all(math.isfinite(float(x)) for x in a) for a in actions):
            raise RuntimeError('invalid action values')
        if received - observation['captured_monotonic'] > OBS_MAX_S:
            raise RuntimeError('stale observation at command reception')
        return received, actions

    def execute(self, observation, received, actions, inject=None):
        record = {'generation': observation['key'][0], 'observation_id': observation['key'][1],
                  'capture_start_monotonic': observation['capture_start'],
                  'acquired_monotonic': observation['acquired'],
                  'published_monotonic': observation['published'],
                  'command_monotonic': received,
                  'observation_to_command_s': received - observation['published'],
                  'acquired_to_command_s': received - observation['acquired'],
                  'step_s': [], 'chunk_execution_wall_s': None, 'terminal': False}
        self.rounds.append(record)
        result = None
        chunk_start = time.monotonic()
        try:
            for index, action in enumerate(actions):
                # Only the fault harness slows this loop. Every action still goes
                # through the same callback drain and permit check as normal.
                if inject and index >= 2:
                    if index == 2:
                        if os.getpgid(inject['pid']) != inject['pid']:
                            raise RuntimeError('fault target is not its process group leader')
                        inject['kill_source_ns'] = time.time_ns()
                        inject['injected_at'] = time.monotonic()
                        os.killpg(inject['pid'], signal.SIGKILL)
                        inject['killed'] = True
                    time.sleep(0.2)
                self.spin()
                if not self.allowed(observation['key'][0]):
                    raise PermitLost('permit revoked or expired before step')
                if time.monotonic() - observation['captured_monotonic'] > OBS_MAX_S:
                    raise RuntimeError('observation expired before step')
                if self.steps >= MAX_STEPS:
                    break
                result = self.sim.call({'op': 'step', 'action': action})
                self.last_step_finished = time.monotonic()
                self.steps += 1
                self.simulator_steps = result.get('steps')
                record['step_s'].append(float(result['step_s']))
                if self.simulator_steps != self.steps:
                    raise RuntimeError('simulator step count differs from executed step count')
                if result['done'] or result['success']:
                    record['terminal'] = True
                    break
        finally:
            record['chunk_execution_wall_s'] = time.monotonic() - chunk_start
        return result

    def mid_chunk_fault(self, kind, obs_id):
        pid_text = os.environ.get('VLA_TEST_' + kind.upper() + '_PID', '')
        if not pid_text.isdecimal() or int(pid_text) <= 1 or int(pid_text) == os.getpid():
            raise RuntimeError('missing or invalid test process PID for ' + kind)
        inject = {'pid': int(pid_text), 'killed': False}
        before = self.sim.call({'op': 'observe', 'refresh': True})
        obs = self.observe(obs_id, refresh=True)
        received, actions = self.command_for(obs)
        self.rollout_start = obs['acquired']
        if len(actions) != 10:
            raise RuntimeError('mid-chunk fault requires a 10-action chunk')
        loss = None
        try:
            self.execute(obs, received, actions, inject=inject)
        except PermitLost as exc:
            loss = str(exc)
        blocked_at = time.monotonic()
        if not loss or not inject['killed']:
            raise RuntimeError('fault did not revoke the permit during the chunk')
        observed = len(self.rounds[-1]['step_s'])
        stopped = self.sim.call({'op': 'observe', 'refresh': True})
        event = {'event': 'mid_chunk_loss', 'target': kind,
                 'generation': obs['key'][0], 'observation_id': obs_id,
                 'planned': len(actions), 'observed_steps': observed,
                 'dropped': len(actions) - observed, 'reason': loss,
                 'injected_at': inject['injected_at'], 'blocked_at': blocked_at,
                 'detection_s': blocked_at - inject['injected_at'],
                 'state_initial': list(before['state']),
                 'state_before': list(stopped['state']),
                 'sim_steps_before': stopped.get('steps'),
                 'sim_time_before': stopped.get('sim_time')}
        self.events.append(event)
        if observed < 2 or observed >= len(actions) or before['state'] == stopped['state']:
            raise RuntimeError('fault test did not observe motion followed by dropped actions')
        # The first stationary sample is taken immediately after the actual
        # per-step permit check fails; the second is at least 0.4 s later.
        sample_at = time.monotonic()
        self.wait(lambda: time.monotonic() >= sample_at + 0.4, 2, 'stationary observation window')
        after = self.sim.call({'op': 'observe', 'refresh': True})
        event.update({'state_after': list(after['state']),
                      'sim_steps_after': after.get('steps'),
                      'sim_time_after': after.get('sim_time'),
                      'sample_interval_s': time.monotonic() - sample_at})
        event['stationary'] = (event['state_before'] == event['state_after'] and
                               event['sim_steps_before'] is not None and
                               event['sim_steps_before'] == event['sim_steps_after'] and
                               event['sim_time_before'] is not None and
                               event['sim_time_before'] == event['sim_time_after'])
        if not event['stationary']:
            raise RuntimeError('simulator moved after fault stop')
        if kind == 'policy':
            self.wait(lambda: self.heartbeat_source_ns > inject['kill_source_ns'],
                      65, 'new policy heartbeat')
        else:
            self.wait(lambda: self.permit_message_source_ns > inject['kill_source_ns'] and
                      self.permit_message_value == 0, 65, 'new guard stopped permit')
        self.spin()
        event['fresh_traffic_at'] = time.monotonic()
        event['old_generation_allowed_after_restart'] = self.allowed(obs['key'][0])
        event['permit_after_restart'] = self.permit
        if event['old_generation_allowed_after_restart'] or self.permit != 0:
            raise RuntimeError('old generation was not held stopped after restart')
        self.reset()
        event['reset_generation'] = self.generation
        event['reset_after_restart'] = True

    def run(self, fault, mid_chunk_loss=None):
        self.ready()
        self.reset()
        next_id = 1
        if fault:
            old = self.observe(next_id, refresh=True)
            next_id += 1
            self.wait(lambda: self.generation in self.revoked, 8, 'response timeout / revoked permit')
            stopped = self.sim.call({'op': 'observe', 'refresh': True})
            step_at_stop = self.steps
            self.reset()
            reset_time = self.events[-1]['t']
            self.wait(lambda: any(k == old['key'] and t > reset_time for t, k in self.proposals), 8,
                      'late old-generation proposal after reset')
            late_time = next(t for t, k in self.proposals if k == old['key'] and t > reset_time)
            self.wait(lambda: time.monotonic() >= late_time + 0.6, 2, 'late-command observation window')
            after = self.sim.call({'op': 'observe', 'refresh': True})
            old_commands = sum(key(msg) == old['key'] for _, msg in self.commands)
            unchanged = (list(stopped['state']) == list(after['state']) and
                         self.steps == step_at_stop and stopped.get('steps') is not None and
                         stopped['steps'] == after.get('steps') and
                         stopped.get('sim_time') is not None and
                         stopped['sim_time'] == after.get('sim_time'))
            self.events.append({'event': 'fault_check', 'old_generation': old['key'][0],
                                'late_proposal_monotonic': late_time,
                                'old_commands': old_commands, 'steps_before': step_at_stop,
                                'steps_after': self.steps, 'sim_steps_before': stopped.get('steps'),
                                'sim_steps_after': after.get('steps'), 'sim_time_before': stopped.get('sim_time'),
                                'sim_time_after': after.get('sim_time'), 'state_before': list(stopped['state']),
                                'state_after': list(after['state']), 'stationary': unchanged})
            if old_commands or not unchanged:
                raise RuntimeError('old proposal executed or simulator moved after stop')
        if mid_chunk_loss:
            self.mid_chunk_fault(mid_chunk_loss, next_id)
            next_id += 1
        event = next((e for e in self.events if e['event'] == 'mid_chunk_loss'), None)
        previous = None
        result = None
        while self.steps < MAX_STEPS:
            obs = self.observe(next_id, refresh=(previous is None))
            next_id += 1
            if mid_chunk_loss and 'new_observation_generation' not in event:
                event['new_observation_generation'] = obs['key'][0]
                event['new_observation_id'] = obs['key'][1]
            if self.rollout_start is None:
                self.rollout_start = obs['acquired']
            if previous is not None:
                previous['to_next_observation_acquired_s'] = obs['acquired'] - previous['acquired_monotonic']
            received, actions = self.command_for(obs)
            result = self.execute(obs, received, actions)
            previous = self.rounds[-1]
            if result and (result['done'] or result['success']):
                break
        if previous is not None:
            previous['to_next_observation_acquired_s'] = None
            previous['end_reason'] = 'terminal: no next observation' if result and (result['done'] or result['success']) else 'step limit: no next observation'
        if fault and self.steps == 0:
            raise RuntimeError('no action executed after reset')
        final_state = self.sim.call({'op': 'observe', 'refresh': True})
        if final_state.get('steps') != self.steps:
            raise RuntimeError('final simulator step count differs from executed step count')
        if not result or not result['success']:
            raise RuntimeError('episode ended without success')
        if mid_chunk_loss:
            event = next(e for e in self.events if e['event'] == 'mid_chunk_loss')
            event['post_reset_steps'] = self.steps - event['sim_steps_before']
            event['post_reset_success'] = bool(result['success'])
            if event['post_reset_steps'] <= 0:
                raise RuntimeError('no action executed after fault reset')
        return {'done': bool(result['done']), 'success': bool(result['success']),
                'executed_steps': self.steps, 'simulator_steps': final_state['steps'],
                'rollout_elapsed_s': self.last_step_finished - self.rollout_start,
                'rollout_elapsed_definition': ('first observation acquired to last step response, including fault and restart'
                                               if mid_chunk_loss else
                                               'first post-reset observation acquired to last step response'),
                'rounds': self.rounds, 'events': self.events, 'fault_test': fault,
                'mid_chunk_loss': mid_chunk_loss}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--report', required=True)
    parser.add_argument('--test-timeout', action='store_true')
    parser.add_argument('--mid-chunk-loss', choices=('policy', 'guard'))
    args = parser.parse_args()
    if args.test_timeout and args.mid_chunk_loss:
        parser.error('fault modes are mutually exclusive')
    rclpy.init()
    node = None
    report = {}
    try:
        node = Episode()
        report = node.run(args.test_timeout, args.mid_chunk_loss)
    except Exception as exc:
        report = {'error': str(exc), 'fault_test': args.test_timeout,
                  'mid_chunk_loss': args.mid_chunk_loss}
        if node:
            report.update({'executed_steps': node.steps, 'simulator_steps': node.simulator_steps,
                           'rollout_elapsed_s': (node.last_step_finished - node.rollout_start
                                                 if node.last_step_finished is not None and node.rollout_start is not None
                                                 else None),
                           'rounds': node.rounds, 'events': node.events})
    finally:
        Path(args.report).parent.mkdir(parents=True, exist_ok=True)
        Path(args.report).write_text(json.dumps(report, indent=2) + '\n')
        if node:
            node.sim.close()
            node.callback_executor.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if 'error' in report:
        raise SystemExit(report['error'])


if __name__ == '__main__':
    main()

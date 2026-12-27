#!/usr/bin/env python3
"""Black-box contract for a separately started default-config v2 Guard."""
import argparse
import json
import math
import sys
import time
import traceback
from pathlib import Path

import rclpy
from rclpy.node import Node
from robot_vla_interfaces.msg import Observation, Action7, ActionChunk
from std_msgs.msg import Empty, Int64
from std_srvs.srv import Trigger


class Probe(Node):
    def __init__(self):
        super().__init__('guard_contract_probe')
        self.obs = self.create_publisher(Observation, '/v2/observation', 10)
        self.prop = self.create_publisher(ActionChunk, '/v2/proposed', 10)
        self.hb = self.create_publisher(Empty, '/v2/heartbeat', 10)
        self.commands, self.permits = [], []
        self.create_subscription(ActionChunk, '/v2/command', self.commands.append, 10)
        self.create_subscription(Int64, '/v2/permit', self.permits.append, 10)
        self.reset_client = self.create_client(Trigger, '/v2/reset')
        self.heartbeat = False
        self.last_hb = 0.0
        self.next_id = 0
        self.generation = 0

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.heartbeat and time.monotonic() - self.last_hb >= .15:
                self.hb.publish(Empty())
                self.last_hb = time.monotonic()
            rclpy.spin_once(self, timeout_sec=min(.03, max(0., end-time.monotonic())))

    def reset(self):
        future = self.reset_client.call_async(Trigger.Request())
        end = time.monotonic() + 3
        while not future.done() and time.monotonic() < end:
            self.pump(.05)
        if not future.done():
            raise AssertionError('reset service timed out')
        return future.result()

    def start(self):
        self.heartbeat = True
        self.pump(.35)
        result = self.reset()
        assert result.success, f'reset rejected: {result.message}'
        self.pump(.3)
        positives = [p.data for p in self.permits if p.data > 0]
        assert positives, 'no positive generation permit after reset'
        self.generation = positives[-1]
        return self.generation

    def pair(self, offset=0, generation=None):
        self.next_id += 1
        ns = time.time_ns() + int(offset * 1e9)
        o = Observation()
        o.source.generation = self.generation if generation is None else generation
        o.source.observation_id = self.next_id
        o.source.captured_at.sec, o.source.captured_at.nanosec = divmod(ns, 1_000_000_000)
        a = ActionChunk()
        a.source = o.source
        a.actions = [Action7(values=[.125, -.25, .375, .5, -.625, .75, -.875]),
                     Action7(values=[1., 2., 3., 4., 5., 6., 7.])]
        return o, a

    def verify_recovery(self):
        """Prove the test connection still works after a rejected input."""
        self.start()
        observation, action = self.pair()
        before = self.count()
        self.obs.publish(observation)
        self.pump(.1)
        self.prop.publish(action)
        self.pump(.35)
        assert len(self.commands) == before + 1 and self.commands[-1] == action, (
            'fresh control did not pass after reset')
        return {'fresh_control_commands': 1}

    def count(self):
        self.pump(.15)
        return len(self.commands)

    def unchanged(self, before, delay=.35):
        self.pump(delay)
        assert len(self.commands) == before, f'unexpected command(s): {len(self.commands)-before}'


def run(probe):
    cases = {}
    def case(name, fn):
        try:
            evidence = fn()
            cases[name] = {'passed': True, 'evidence': evidence}
        except Exception as exc:
            cases[name] = {'passed': False, 'evidence': str(exc), 'traceback': traceback.format_exc()}
        print(f'{name}: {"PASS" if cases[name]["passed"] else "FAIL"}', flush=True)

    def startup():
        probe.pump(1.2)
        assert probe.permits and all(x.data == 0 for x in probe.permits), 'startup permits missing or nonzero'
        result = probe.reset()
        assert not result.success, f'reset unexpectedly succeeded: {result.message}'
        return {'permit': 0, 'reset_success': result.success, 'message': result.message}
    case('startup_without_heartbeat', startup)

    def normal():
        generation = probe.start()
        o, a = probe.pair()
        before = probe.count()
        probe.obs.publish(o)
        probe.pump(.1)
        probe.prop.publish(a)
        probe.pump(.35)
        assert len(probe.commands) == before + 1, 'expected exactly one command'
        got = probe.commands[-1]
        assert got == a, 'forwarded command differs from proposal'
        probe.prop.publish(a)
        probe.obs.publish(o)
        probe.pump(.35)
        assert len(probe.commands) == before + 1, 'duplicate forwarded'
        return {'generation': generation, 'commands': 1, 'payload_equal': True, 'duplicate_commands': 0}
    case('normal_and_duplicate', normal)

    def ordering():
        probe.start()
        o, a = probe.pair()
        before = probe.count()
        probe.prop.publish(a)
        probe.unchanged(before)
        probe.obs.publish(o)
        probe.pump(.35)
        assert len(probe.commands) == before + 1 and probe.commands[-1] == a, 'early proposal not matched exactly once'
        o2, a2 = probe.pair()
        o3, _ = probe.pair()
        probe.prop.publish(a2)
        probe.obs.publish(o3)
        probe.unchanged(before + 1)
        return {'before_match': 0, 'after_match': 1, 'unmatched': 0}
    case('proposal_first_and_unmatched', ordering)

    def latest_observation_and_reused_id():
        probe.start()
        first_o, first_a = probe.pair()
        second_o, second_a = probe.pair()
        before = probe.count()
        # A arrives first, then B is completed. A is now obsolete.
        probe.obs.publish(first_o)
        probe.pump(.1)
        probe.obs.publish(second_o)
        probe.pump(.1)
        probe.prop.publish(second_a)
        probe.pump(.35)
        assert len(probe.commands) == before + 1 and probe.commands[-1] == second_a, (
            'newest observation B did not pass')
        probe.prop.publish(first_a)
        probe.unchanged(before + 1)
        # Reusing B's observation ID with a new timestamp must not make a new action.
        changed_o, changed_a = probe.pair()
        changed_o.source.observation_id = second_o.source.observation_id
        changed_a.source.observation_id = second_o.source.observation_id
        assert changed_o.source.captured_at != second_o.source.captured_at, 'timestamps unexpectedly equal'
        probe.obs.publish(changed_o)
        probe.pump(.1)
        probe.prop.publish(changed_a)
        probe.unchanged(before + 1)
        assert probe.permits[-1].data == probe.generation, 'stale input stopped the guard'
        # A newer valid observation must still pass without another reset.
        control_o, control_a = probe.pair()
        probe.obs.publish(control_o)
        probe.pump(.1)
        probe.prop.publish(control_a)
        probe.pump(.35)
        assert len(probe.commands) == before + 2 and probe.commands[-1] == control_a, (
            'same-generation control did not pass after stale inputs')
        return {'generation': probe.generation, 'b_commands': 1, 'late_a_commands': 0,
                'reused_id_commands': 0, 'same_generation_control_commands': 1}
    case('latest_observation_and_reused_id', latest_observation_and_reused_id)

    def expired_source():
        generation = probe.start()
        observation, action = probe.pair()
        captured_ns = (observation.source.captured_at.sec * 1_000_000_000
                       + observation.source.captured_at.nanosec)
        assert captured_ns > generation, 'expired sample predates reset generation'
        # Keep heartbeat alive while the sample itself ages past the 3.5 s limit.
        probe.pump(3.8)
        age_seconds = (time.time_ns() - captured_ns) / 1e9
        assert age_seconds > 3.5, f'sample was not expired: {age_seconds}'
        before = probe.count()
        probe.obs.publish(observation)
        probe.prop.publish(action)
        probe.unchanged(before)
        assert probe.permits[-1].data == 0, 'expired action did not stop guard'
        return {'generation': generation, 'captured_at_ns': captured_ns,
                'age_seconds': age_seconds, 'commands': 0, 'permit': 0,
                **probe.verify_recovery()}
    case('expired_source', expired_source)

    def future_source():
        generation = probe.start()
        observation, action = probe.pair(offset=5)
        captured_ns = (observation.source.captured_at.sec * 1_000_000_000
                       + observation.source.captured_at.nanosec)
        age_seconds = (time.time_ns() - captured_ns) / 1e9
        assert captured_ns > generation and age_seconds < 0, 'sample is not in the future'
        before = probe.count()
        probe.obs.publish(observation)
        probe.prop.publish(action)
        probe.unchanged(before)
        assert probe.permits[-1].data == 0, 'future action did not stop guard'
        return {'generation': generation, 'captured_at_ns': captured_ns,
                'age_seconds': age_seconds, 'commands': 0, 'permit': 0,
                **probe.verify_recovery()}
    case('future_source', future_source)

    def invalid_payload(kind):
        probe.start()
        o, a = probe.pair()
        before = probe.count()
        if kind == 'empty': a.actions = []
        else: a.actions[0].values = [math.nan, 0., 0., 0., 0., 0., 0.]
        probe.obs.publish(o)
        probe.pump(.1)
        probe.prop.publish(a)
        probe.unchanged(before)
        assert probe.permits and probe.permits[-1].data == 0, 'invalid action did not stop guard'
        return {'kind': kind, 'commands': 0, 'permit': 0, **probe.verify_recovery()}
    case('empty_chunk', lambda: invalid_payload('empty'))
    case('nan_action', lambda: invalid_payload('nan'))

    def idl():
        rejected = []
        for name, operation in [
            ('action_dimension', lambda: Action7(values=[0.] * 6, check_fields=True)),
            ('observation_dimension', lambda: Observation(robot_state=[0.] * 7, check_fields=True)),
            ('chunk_count', lambda: ActionChunk(actions=[Action7()] * 11, check_fields=True)),
        ]:
            try:
                operation()
            except (AssertionError, ValueError, TypeError):
                rejected.append(name)
        assert len(rejected) == 3, f'IDL did not reject: {set(["action_dimension", "observation_dimension", "chunk_count"]) - set(rejected)}'
        return {'rejected': rejected}
    case('idl_bounds', idl)

    def timeout():
        probe.start()
        o, a = probe.pair()
        before = probe.count()
        probe.obs.publish(o)
        probe.pump(2.9)
        assert probe.permits[-1].data == 0, 'response timeout did not revoke permit'
        probe.prop.publish(a)
        probe.unchanged(before)
        return {'wait_seconds': 2.9, 'permit': 0, 'late_commands': 0}
    case('response_timeout', timeout)

    def retagged_old_timestamp():
        probe.start()
        old_o, old_a = probe.pair()
        old_stamp = old_o.source.captured_at.sec * 1_000_000_000 + old_o.source.captured_at.nanosec
        generation = probe.start()
        old_o.source.generation = generation
        old_a.source.generation = generation
        before = probe.count()
        probe.obs.publish(old_o)
        probe.pump(.1)
        probe.prop.publish(old_a)
        probe.unchanged(before)
        return {'captured_at_ns': old_stamp, 'new_generation': generation, 'commands': 0, **probe.verify_recovery()}
    case('old_timestamp_retagged_new_generation', retagged_old_timestamp)

    def heartbeat_recovery():
        old = probe.start()
        o, a = probe.pair()
        before = probe.count()
        probe.heartbeat = False
        probe.pump(1.2)
        assert probe.permits[-1].data == 0, 'heartbeat timeout did not revoke permit'
        result = probe.reset()
        assert not result.success, 'reset succeeded without fresh heartbeat'
        probe.heartbeat = True
        probe.pump(.4)
        probe.obs.publish(o)
        probe.prop.publish(a)
        probe.unchanged(before)
        assert probe.permits[-1].data == 0, 'heartbeat alone resumed guard'
        new = probe.start()
        assert new != old, 'reset did not change generation'
        probe.obs.publish(o)
        probe.prop.publish(a)
        probe.unchanged(before)
        fresh_o, fresh_a = probe.pair()
        probe.obs.publish(fresh_o)
        probe.pump(.1)
        probe.prop.publish(fresh_a)
        probe.pump(.35)
        assert len(probe.commands) == before + 1 and probe.commands[-1] == fresh_a, 'fresh generation did not recover'
        return {'old_generation': old, 'new_generation': new, 'old_replay_commands': 0, 'fresh_commands': 1}
    case('heartbeat_loss_explicit_recovery_and_old_replay', heartbeat_recovery)
    return cases


def main():
    if not __debug__:
        raise SystemExit('guard_contract.py requires Python without -O (assertions must run)')
    parser = argparse.ArgumentParser()
    parser.add_argument('--report', required=True)
    args = parser.parse_args()
    report = {'schema_version': 1, 'cases': [], 'passed': False}
    node = None
    try:
        rclpy.init()
        node = Probe()
        if not node.reset_client.wait_for_service(timeout_sec=10):
            raise RuntimeError('/v2/reset unavailable after 10 seconds')
        node.pump(.5)
        results = run(node)
        report['cases'] = [{'name': name, **case} for name, case in results.items()]
        report['passed'] = all(c['passed'] for c in report['cases']) and bool(report['cases'])
    except Exception as exc:
        report['error'] = str(exc)
        report['traceback'] = traceback.format_exc()
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        path = Path(args.report)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    return 0 if report['passed'] else 1

if __name__ == '__main__':
    raise SystemExit(main())

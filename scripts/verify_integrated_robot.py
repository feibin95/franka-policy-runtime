#!/usr/bin/env python3
"""Exercise the installed robot/policy loop in an isolated ROS domain.

Source install/setup.bash first. Writes raw observations and control samples as well
as assertions, so a failure can be investigated without rerunning the simulator.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import tempfile
import time

from run_demo import stop_children

ROOT = Path(__file__).resolve().parents[1]
PROBE = '/integrated_runtime_probe'
SYSTEM0_NODES = {'python': 'sim_robot', 'ros2_control': 'axis_controller'}
CONTROLLERS = {
    'forward_position': ('single_axis_control/TimedForwardController', 'axis/position'),
    'jtc_position': ('single_axis_control/TimedTrajectoryController', 'axis/position'),
    'jtc_velocity': ('single_axis_control/TimedTrajectoryController', 'axis/velocity'),
    'jtc_effort': ('single_axis_control/TimedTrajectoryController', 'axis/effort'),
}
PLANTS = {
    'simple': 'single_axis_control/SingleAxisHardware',
    'mujoco': 'single_axis_control/MujocoHardware',
}


def business_links(system0):
    robot = '/' + SYSTEM0_NODES[system0]
    return {
        '/robot/execution_feedback': ({robot}, {PROBE, '/policy_runtime'}),
        '/robot/planning_observation': ({'/policy_runtime'}, {PROBE}),
        '/policy/action_chunk': ({'/policy_runtime'}, {PROBE}),
        '/policy/trajectory': ({'/policy_runtime'}, {PROBE, robot}),
    }


def stats(values):
    if not values:
        return {'count': 0, 'min': None, 'mean': None, 'median': None, 'p95': None, 'max': None}
    values = sorted(values)
    return {'count': len(values), 'min': values[0], 'mean': statistics.mean(values),
            'median': statistics.median(values), 'p95': values[math.ceil(.95 * len(values)) - 1],
            'max': values[-1]}


def endpoint_name(endpoint):
    return f"{endpoint.node_namespace.rstrip('/')}/{endpoint.node_name}"


def discover_links(node, expected_links):
    return {
        topic: {
            'publishers': sorted(map(endpoint_name, node.get_publishers_info_by_topic(topic))),
            'subscribers': sorted(map(endpoint_name, node.get_subscriptions_info_by_topic(topic))),
        }
        for topic in expected_links
    }


def links_match(links, expected_links):
    return all(set(links.get(topic, {}).get('publishers', [])) == publishers and
               set(links.get(topic, {}).get('subscribers', [])) == subscribers
               for topic, (publishers, subscribers) in expected_links.items())


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def run(args):
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_STATIC_PEERS', None)
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from ament_index_python.packages import get_package_prefix
    from robot_policy_interfaces.msg import (
        ActionChunk, ExecutionFeedback, PlanningObservation, TimedTrajectory,
    )
    from std_srvs.srv import Trigger

    feedback, observations, chunks, trajectories = [], [], [], []
    expected_links = business_links(args.system0)
    result = {'status': 'failed', 'errors': [], 'checks': {},
              'configuration': {'system0': args.system0, 'domain_id': args.domain,
                                'controller': args.controller if args.system0 == 'ros2_control' else None,
                                'plant': args.plant if args.system0 == 'ros2_control' else None,
                                'inference_delay_ms': args.delay,
                                'timeout_s': args.timeout},
              'raw': {'feedback': feedback, 'observations': observations, 'chunks': chunks,
                      'trajectories': trajectories}}
    children, logs, node = [], [], None
    def record(msg, fields, collection):
        collection.append({name: getattr(msg, name) for name in fields} |
                          {'received_monotonic_ns': time.monotonic_ns()})
    feedback_fields = ('request_id', 'observation_id', 'chunk_id',
                       'executed_count', 'action_count', 'total_executed_count', 'source_index',
                       'position', 'executed_monotonic_ns', 'control_tick', 'motion_start_tick',
                       'trajectory_time_s',
                       'remaining_time_s', 'remaining_count', 'waiting_for_chunk',
                       'reference_position', 'reference_velocity', 'velocity', 'position_error',
                       'velocity_error', 'force')
    observation_fields = ('request_id', 'total_executed_count',
                          'captured_monotonic_ns', 'position')
    chunk_fields = ('request_id', 'observation_id', 'chunk_id',
                    'observed_count', 'captured_monotonic_ns', 'inference_start_ns',
                    'inference_end_ns', 'observed_position')
    trajectory_fields = ('request_id', 'observation_id', 'chunk_id', 'expected_count',
                         'source_offset')
    def on_feedback(m):
        record(m, feedback_fields, feedback)
        feedback[-1]['timestamp_ns'] = stamp_ns(m.timestamp)
    def on_observation(m):
        record(m, observation_fields, observations)
        observations[-1]['observation_id'] = stamp_ns(m.header.stamp)
    def on_chunk(m):
        record(m, chunk_fields, chunks)
        chunks[-1]['action_count'] = len(m.actions)
        chunks[-1]['action_x'] = [a.x for a in m.actions]
    def on_trajectory(m):
        record(m, trajectory_fields, trajectories)
        trajectories[-1]['times'] = list(m.times)
        trajectories[-1]['positions'] = list(m.positions)
    def check_children():
        for name, process in children:
            if process.poll() is not None:
                raise RuntimeError(f'{name} exited with status {process.returncode}')
    def stop_signal(_signum, _frame):
        raise KeyboardInterrupt()
    try:
        signal.signal(signal.SIGTERM, stop_signal)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('integrated_runtime_probe')
        # Reliable QoS matches the robot's publisher; a deep queue preserves each tick.
        node.create_subscription(ExecutionFeedback, '/robot/execution_feedback', on_feedback, 10000)
        node.create_subscription(PlanningObservation, '/robot/planning_observation', on_observation, 1000)
        node.create_subscription(ActionChunk, '/policy/action_chunk', on_chunk, 1000)
        node.create_subscription(TimedTrajectory, '/policy/trajectory', on_trajectory, 1000)
        client = node.create_client(Trigger, '/scheduler/start')
        executable_dir = Path(get_package_prefix('robot_policy_demo')) / 'lib' / 'robot_policy_demo'
        processes = [('policy_runtime', [f'inference_delay_ms:={args.delay}'])]
        if args.system0 == 'ros2_control':
            from ros2_control_backend import start_ros2_control

            log = tempfile.TemporaryFile(mode='w+t')
            logs.append(('ros2_control', log))
            start_ros2_control(children, task_mode=False, log=log, controller=args.controller,
                               plant=args.plant)
        else:
            processes.insert(0, ('integrated_robot', ['auto_start:=false']))
        for name, params in processes:
            log = tempfile.TemporaryFile(mode='w+t')
            logs.append((name, log))
            command = [str(executable_dir / name), '--ros-args']
            if name == 'policy_runtime':
                command.insert(0, str(ROOT / 'scripts/policy_python.sh'))
            for param in params:
                command.extend(['-p', param])
            children.append((name, subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                                    start_new_session=True)))
        deadline = time.monotonic() + 90
        while time.monotonic() < deadline:
            check_children()
            rclpy.spin_once(node, timeout_sec=.02)
            result['discovered_nodes'] = sorted(node.get_node_names())
            result['discovered_links'] = discover_links(node, expected_links)
            if (client.service_is_ready() and
                    {SYSTEM0_NODES[args.system0], 'policy_runtime'} <= set(result['discovered_nodes']) and
                    links_match(result['discovered_links'], expected_links)):
                break
        else:
            raise RuntimeError('ROS discovery did not become ready within 90 seconds')
        if args.system0 == 'ros2_control':
            from controller_manager_msgs.srv import ListControllers, ListHardwareComponents

            def query_manager(service, name):
                manager = node.create_client(service, f'/controller_manager/{name}')
                if not manager.wait_for_service(timeout_sec=5):
                    raise RuntimeError(f'controller manager {name} service unavailable')
                future = manager.call_async(service.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=5)
                if not future.done():
                    raise RuntimeError(f'controller manager {name} timed out')
                return future.result()

            controllers = query_manager(ListControllers, 'list_controllers')
            result['axis_controller'] = [
                {'name': c.name, 'state': c.state, 'type': c.type,
                 'claimed_interfaces': list(c.claimed_interfaces)}
                for c in controllers.controller if c.name == 'axis_controller'
            ]
            hardware = query_manager(ListHardwareComponents, 'list_hardware_components')
            result['hardware_components'] = [
                {'name': component.name, 'state': component.state.label,
                 'plugin_name': component.plugin_name}
                for component in hardware.component
            ]
        deadline = time.monotonic() + 10
        while True:
            future = client.call_async(Trigger.Request())
            while not future.done() and time.monotonic() < deadline:
                check_children()
                rclpy.spin_once(node, timeout_sec=.02)
            if not future.done():
                raise RuntimeError('scheduler start timed out')
            response = future.result()
            if response.success:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError(f'scheduler start failed: {response.message}')
            rclpy.spin_once(node, timeout_sec=.1)
        deadline = time.monotonic() + args.timeout
        # See the second chunk installed and enough samples after its arrival.
        while time.monotonic() < deadline:
            check_children()
            rclpy.spin_once(node, timeout_sec=.02)
            if len(chunks) >= 2 and len(observations) >= 2 and feedback:
                second = chunks[1]
                used = [f for f in feedback if f['request_id'] == second['request_id'] and
                        f['chunk_id'] == second['chunk_id']]
                if len(used) >= 5 and any(t['chunk_id'] == second['chunk_id'] for t in trajectories):
                    break
        else:
            raise RuntimeError('second chunk was not applied before timeout')
        result['discovered_links'] = discover_links(node, expected_links)
        result['status'] = 'completed'
    except (Exception, KeyboardInterrupt) as exc:
        result['errors'].append(f'{type(exc).__name__}: {exc}')
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        stop_children(children)
        for name, log in logs:
            log.seek(0)
            result.setdefault('process_logs', {})[name] = log.read()[-16000:]
            log.close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    analyze(result)
    return result


def analyze_trajectories(feedback, observations, chunks, trajectories, check):
    reports = {f['control_tick']: f for f in feedback}
    observations_by_request = {o['request_id']: o for o in observations}
    installations = {(after['request_id'], after['chunk_id']): (prior, after)
                     for prior, after in zip(feedback, feedback[1:])
                     if after['chunk_id'] and after['chunk_id'] != prior['chunk_id']}
    check('trajectory_time_grid', bool(trajectories) and all(
        0 < len(t['times']) == len(t['positions']) <= 10 and
        all(math.isclose(seconds, index * .05, rel_tol=0, abs_tol=1e-12)
            for index, seconds in enumerate(t['times'], 1)) and
        all(map(math.isfinite, t['positions']))
        for t in trajectories), {'messages': len(trajectories)})
    applied = []
    for chunk in chunks[:2]:
        request_id, chunk_id = chunk['request_id'], chunk['chunk_id']
        observation = observations_by_request.get(request_id)
        report = reports.get(request_id)
        observation_matches = bool(observation and report and
            observation['captured_monotonic_ns'] == chunk['captured_monotonic_ns'] ==
            report['executed_monotonic_ns'] and
            observation['observation_id'] == chunk['observation_id'] == report['timestamp_ns'] and
            observation['position'] == chunk['observed_position'] == report['position'] and
            observation['total_executed_count'] == chunk['observed_count'] == report['total_executed_count'])
        prior, after = installations.get((request_id, chunk_id), (None, None))
        expected_count = prior['total_executed_count'] if prior else None
        source_offset = expected_count - chunk['observed_count'] if prior else None
        attempts = [t for t in trajectories if t['request_id'] == request_id and t['chunk_id'] == chunk_id]
        def targets_match(trajectory):
            offset = trajectory['source_offset']
            count = min(10, chunk['action_count'] - offset)
            return (trajectory['observation_id'] == chunk['observation_id'] and
                    trajectory['expected_count'] == chunk['observed_count'] + offset and
                    0 < count == len(trajectory['positions']) and
                    all(math.isclose(target, chunk['observed_position'] + sum(chunk['action_x'][:index]),
                                     rel_tol=0, abs_tol=1e-9)
                        for index, target in enumerate(trajectory['positions'], offset + 1)))
        matches = [t for t in attempts if t['expected_count'] == expected_count and
                   t['source_offset'] == source_offset]
        aligned = bool(after and matches and after['source_index'] == source_offset and
                       after['observation_id'] == chunk['observation_id'] and
                       after['action_count'] == len(matches[0]['positions']))
        detail = {'request_id': request_id, 'chunk_id': chunk_id,
                  'predicted_count': chunk['action_count'], 'sent_attempts': len(attempts),
                  'expected_count': expected_count, 'source_offset': source_offset,
                  'applied_tick': after['control_tick'] if after else None,
                  'applied_target_count': after['action_count'] if after else None,
                  'observation_matches_feedback': observation_matches,
                  'aligned_with_prior_feedback': aligned,
                  'absolute_targets_match': bool(attempts) and all(map(targets_match, attempts))}
        applied.append(detail)
    check('first_two_trajectory_contracts', len(applied) == 2 and all(
        item['predicted_count'] == 50 and item['observation_matches_feedback'] and
        item['aligned_with_prior_feedback'] and item['absolute_targets_match']
        for item in applied), applied)
    return applied


def analyze_position_reference(controller, feedback, trajectories, applied, check):
    by_tick = {f['control_tick']: f for f in feedback}
    results = []
    for item in applied:
        tick = item['applied_tick']
        path = next((t for t in trajectories if
                     (t['request_id'], t['chunk_id'], t['expected_count'], t['source_offset']) ==
                     (item['request_id'], item['chunk_id'], item['expected_count'], item['source_offset'])),
                    None)
        prior = by_tick.get(tick - 1) if tick is not None else None
        if not (prior and path and path['positions'] and path['times'] and path['times'][0] > 0):
            continue
        anchor = prior['position']
        target = path['positions'][0]
        duration = path['times'][0]
        start_slope = (target - anchor) / duration
        end_slope = ((path['positions'][1] - anchor) / path['times'][1]
                     if len(path['positions']) > 1 else start_slope)
        samples = []
        for f in feedback:
            if (f['request_id'], f['chunk_id']) != (item['request_id'], item['chunk_id']):
                continue
            step = f['control_tick'] - tick + 1
            if controller == 'forward_position':
                completed = min(step // 5, len(path['positions']))
                position = path['positions'][completed - 1] if completed else anchor
                velocity = 0.0
            elif step <= 5:
                # JTC uses a cubic through the known knot positions and velocities.
                fraction = step * .01 / duration
                correction = end_slope - start_slope
                position = anchor + (target - anchor) * fraction + (
                    duration * correction * fraction ** 2 * (fraction - 1)
                )
                velocity = (start_slope + correction * fraction * (3 * fraction - 2)
                            if f['remaining_count'] else 0.0)
            else:
                break
            samples.append((abs(f['reference_position'] - position),
                            abs(f['reference_velocity'] - velocity)))
        results.append({
            'chunk_id': item['chunk_id'], 'samples': len(samples), 'anchor': anchor,
            'first_target': target,
            'max_position_error': max((p for p, _ in samples), default=None),
            'max_velocity_error': max((v for _, v in samples), default=None),
        })
    check('position_reference_profile', len(results) == 2 and all(
        r['samples'] >= 5 and abs(r['anchor'] - r['first_target']) > 1e-9 and
        r['max_position_error'] <= 1e-9 and r['max_velocity_error'] <= 1e-9
        for r in results), results)


def analyze(result):
    fb = result['raw']['feedback']
    observations = result['raw']['observations']
    chunks = result['raw']['chunks']
    trajectories = result['raw']['trajectories']
    checks, errors = result['checks'], result['errors']
    def check(name, ok, detail):
        checks[name] = {'passed': bool(ok), 'detail': detail}
        if not ok:
            errors.append(name + ': ' + str(detail))
    system0 = result['configuration']['system0']
    controller = result['configuration']['controller']
    position_control = controller in ('forward_position', 'jtc_position')
    nodes = result.get('discovered_nodes', [])
    expected_nodes = {PROBE.lstrip('/'), SYSTEM0_NODES[system0], 'policy_runtime'}
    if system0 == 'ros2_control':
        expected_nodes.update({'controller_manager', 'robot_state_publisher'})
        plugin, interface = CONTROLLERS[controller]
        actual = result.get('axis_controller', [])
        check('active_controller_and_claimed_interface', actual == [
            {'name': 'axis_controller', 'state': 'active', 'type': plugin,
             'claimed_interfaces': [interface]}
        ], actual)
        hardware = result.get('hardware_components', [])
        expected_plugin = PLANTS[result['configuration']['plant']]
        check('active_hardware_plugin', len(hardware) == 1 and
              hardware[0]['plugin_name'] == expected_plugin and hardware[0]['state'] == 'active',
              {'expected_plugin': expected_plugin, 'components': hardware})
    check('business_nodes', expected_nodes == set(nodes) if system0 == 'python'
          else expected_nodes <= set(nodes), nodes)
    links = result.get('discovered_links', {})
    check('business_links', links_match(links, business_links(system0)), links)
    applied = analyze_trajectories(fb, observations, chunks, trajectories, check)
    if position_control:
        analyze_position_reference(controller, fb, trajectories, applied, check)
    check('tick_sequence', bool(fb) and all(b['control_tick'] == a['control_tick'] + 1
          for a, b in zip(fb, fb[1:])), {'samples': len(fb),
          'first': fb[0]['control_tick'] if fb else None, 'last': fb[-1]['control_tick'] if fb else None})
    wall = [(b['executed_monotonic_ns'] - a['executed_monotonic_ns']) / 1e6 for a, b in zip(fb, fb[1:])]
    sim = [(b['trajectory_time_s'] - a['trajectory_time_s']) * 1000 for a, b in zip(fb, fb[1:])
           if b['chunk_id'] == a['chunk_id'] and b['trajectory_time_s'] >= a['trajectory_time_s']]
    integration = [(abs(b['velocity'] - (a['velocity'] + b['force'] * .01)),
                    abs(b['position'] - (a['position'] + b['velocity'] * .01)))
                   for a, b in zip(fb, fb[1:])]
    check('continuous_physics_integration', bool(integration) and
          all(ve < 1e-10 and pe < 1e-10 for ve, pe in integration),
          {'dt_s': .01, 'mass': 1.0, 'pairs': len(integration),
           'max_velocity_error': max((ve for ve, _ in integration), default=None),
           'max_position_error': max((pe for _, pe in integration), default=None)})
    if position_control:
        force_errors = [abs(b['force'] - (4 * (b['reference_position'] - a['position']) -
                                         4 * a['velocity']))
                        for a, b in zip(fb, fb[1:]) if b['control_tick'] == a['control_tick'] + 1]
    elif controller == 'jtc_velocity':
        # The velocity JTC feeds forward the upcoming sample's velocity and adds
        # the current position error. The plant applies a velocity servo to it.
        # At the final waypoint the report replaces the one-sided slope with zero.
        force_errors = [abs(b['force'] - 4 * (b['reference_velocity'] +
                                            (a['reference_position'] - a['position']) -
                                            a['velocity']))
                        for a, b in zip(fb, fb[1:]) if a['chunk_id'] and b['remaining_count'] > 0 and
                        (a['request_id'], a['chunk_id']) == (b['request_id'], b['chunk_id']) and
                        b['control_tick'] == a['control_tick'] + 1]
    else:
        force_errors = [abs(b['force'] - (4 * (a['reference_position'] - a['position']) +
                                         4 * (a['reference_velocity'] - a['velocity'])))
                        for a, b in zip(fb, fb[1:]) if a['chunk_id'] and
                        (a['request_id'], a['chunk_id']) == (b['request_id'], b['chunk_id']) and
                        b['control_tick'] == a['control_tick'] + 1]
    force_tolerance = 1e-7
    force_check = 'velocity_servo_force' if controller == 'jtc_velocity' else 'pd_force_equivalence'
    check(force_check, bool(force_errors) and
          all(error <= force_tolerance for error in force_errors),
          {'pairs': len(force_errors), 'max_force_error': max(force_errors, default=None),
           'force_tolerance': force_tolerance})
    handoff = None
    first_full = next((i for i, f in enumerate(fb) if f['remaining_count'] == 10), None)
    full_transitions = [i for i, (a, b) in enumerate(zip(fb, fb[1:]), 1)
                        if a['remaining_count'] == 0 and b['remaining_count'] == 10]
    check('first_chunk_0_to_10', bool(full_transitions),
          {'transition_samples': full_transitions, 'first_full_sample': first_full})
    if len(chunks) >= 2:
        b = chunks[1]
        inference_s = (b['inference_end_ns'] - b['inference_start_ns']) / 1e9
        infer = [f for f in fb if b['inference_start_ns'] <= f['executed_monotonic_ns'] <= b['inference_end_ns']]
        changing = len(infer) >= 2 and max(f['position'] for f in infer) - min(f['position'] for f in infer) > 1e-9
        check('control_continues_during_second_inference', changing or
              (len(infer) < 2 and 0 <= inference_s < .02),
              {'samples': len(infer), 'first_tick': infer[0]['control_tick'] if infer else None,
               'last_tick': infer[-1]['control_tick'] if infer else None,
               'position_delta': infer[-1]['position'] - infer[0]['position'] if infer else None,
               'inference_ms': inference_s * 1000})
        first = chunks[0]
        a_samples = [f for f in fb if f['chunk_id'] == first['chunk_id']]
        first_trajectory = next((t for t in trajectories
                                 if t['request_id'] == first['request_id'] and
                                 t['chunk_id'] == first['chunk_id'] and t['source_offset'] == 0), None)
        sampled_waypoints = {round(f['trajectory_time_s'] * 100): f for f in a_samples}
        last_time = a_samples[-1]['trajectory_time_s'] if a_samples else 0.0
        waypoint_errors = []
        if first_trajectory:
            for seconds, position in zip(first_trajectory['times'], first_trajectory['positions']):
                if seconds > last_time + 1e-12:
                    break
                sample = sampled_waypoints.get(round(seconds * 100))
                waypoint_errors.append(abs(sample['reference_position'] - position)
                                       if sample is not None else None)
        # ACT predicts variable displacements. Compare against the actual knots,
        # not a constant 0.2 m/s profile from the earlier deterministic demo.
        from robot_policy_demo.trajectory_interpolator import TrajectoryInterpolator
        speed_errors = []
        if first_trajectory and a_samples:
            index = fb.index(a_samples[0])
            if index > 0:
                profile = TrajectoryInterpolator(
                    [0.] + first_trajectory['times'],
                    [fb[index - 1]['position']] + first_trajectory['positions'])
                for f in a_samples:
                    if not 0 < f['trajectory_time_s'] < .5:
                        continue
                    velocity = (0.0 if controller == 'forward_position'
                                else profile.sample(f['trajectory_time_s'])[1])
                    speed_errors.append(abs(f['reference_velocity'] - velocity))
        check('first_chunk_reference', bool(waypoint_errors) and
              all(error is not None and error <= 1e-9 for error in waypoint_errors) and
              bool(speed_errors) and all(error <= 1e-9 for error in speed_errors),
              {'waypoint_position_errors': waypoint_errors, 'velocity_samples': len(speed_errors),
               'max_velocity_error': max(speed_errors, default=None)})
        first_inference_s = (first['inference_end_ns'] - first['inference_start_ns']) / 1e9
        budget_s = min(.5, first_inference_s + .05)
        eligible = next((f for f in a_samples if f['remaining_time_s'] <= budget_s + 1e-9), None)
        trigger_sample = next((f for f in a_samples if f['control_tick'] == b['request_id']), None)
        trigger_tick = (trigger_sample['control_tick'] - a_samples[0]['control_tick'] + 1
                        if trigger_sample else None)
        check('request_at_dynamic_watermark', first_inference_s >= 0 and bool(trigger_sample) and
              trigger_sample is eligible and
              b['observed_count'] == trigger_sample['total_executed_count'] and
              b['captured_monotonic_ns'] == trigger_sample['executed_monotonic_ns'],
              {'first_inference_ms': first_inference_s * 1000, 'budget_s': budget_s,
               'trigger_tick_within_first_chunk': trigger_tick, 'request_id': b['request_id'],
               'first_eligible_control_tick': eligible['control_tick'] if eligible else None,
               'remaining_time_s': trigger_sample['remaining_time_s'] if trigger_sample else None,
               'remaining_count': trigger_sample['remaining_count'] if trigger_sample else None})
        boundaries = [(a, c) for a, c in zip(fb, fb[1:]) if a['chunk_id'] != c['chunk_id'] and
                      a['chunk_id'] and c['chunk_id']]
        switched = [(a, c) for a, c in boundaries if c['chunk_id'] == b['chunk_id']]
        prior, after = switched[0] if switched else (None, None)
        before_switch = [o for o in observations if not after or
                         o['request_id'] < after['control_tick']]
        expected_observations = [(c['request_id'], c['captured_monotonic_ns']) for c in (first, b)]
        actual_observations = [(o['request_id'], o['captured_monotonic_ns']) for o in before_switch]
        check('single_watermark_request', actual_observations == expected_observations,
              {'before_switch_request_ids': [o['request_id'] for o in before_switch],
               'expected_request_ids': [first['request_id'], b['request_id']],
               'switch_tick': after['control_tick'] if after else None})
        waiting = [f for f in a_samples if f['waiting_for_chunk']]
        exhausted = [f for f in a_samples if f['remaining_count'] == 0]
        last_target = first_trajectory['positions'][-1] if first_trajectory else None
        wait_s = ((after['executed_monotonic_ns'] - waiting[0]['executed_monotonic_ns']) / 1e9
                  if waiting and after else 0.0)
        check('holds_reference_while_waiting', waiting == exhausted and
              (not waiting or (last_target is not None and
               all(abs(f['reference_velocity']) < 1e-9 and
                   abs(f['reference_position'] - last_target) < 1e-9 for f in waiting))),
              {'samples': len(waiting), 'exhausted_samples': len(exhausted), 'duration_s': wait_s,
               'reference_positions': sorted(set(f['reference_position'] for f in waiting)),
               'max_reference_velocity': max((abs(f['reference_velocity']) for f in waiting), default=None)})
        skipped = after['source_index'] if after else None
        expected_skip = prior['total_executed_count'] - b['observed_count'] if prior else None
        check('replacement_skips_elapsed_actions', bool(prior and after) and
              prior['chunk_id'] == first['chunk_id'] and skipped == expected_skip and
              0 <= skipped < b['action_count'],
              {'old_remaining_at_switch': prior['remaining_count'] if prior else None,
               'new_first_source_index': skipped, 'expected_skip': expected_skip})
        handoff = {'trigger_remaining_time_s': trigger_sample['remaining_time_s'] if trigger_sample else None,
                   'trigger_tick_within_first_chunk': trigger_tick, 'budget_s': budget_s,
                   'first_inference_s': first_inference_s, 'second_inference_s': inference_s,
                   'old_remaining_at_switch': prior['remaining_count'] if prior else None,
                   'skipped_actions': skipped, 'waiting_samples': len(waiting), 'waiting_duration_s': wait_s}
        ordinary = [abs(c['position'] - a['position']) for a, c in zip(fb, fb[1:]) if a['chunk_id'] == c['chunk_id']]
        bound = max(ordinary, default=0) * 3 + 1e-6
        check('no_position_jump_across_chunk', bool(boundaries) and
              all(abs(c['position'] - a['position']) <= bound for a, c in boundaries),
              {'boundary_position_deltas': [c['position'] - a['position'] for a, c in boundaries],
               'comparison_bound': bound})
    else:
        check('second_chunk_observed', False, {'chunks': len(chunks)})
    result['summary'] = {'feedback_samples': len(fb), 'observations': len(observations), 'chunks': len(chunks),
                         'trajectories': len(trajectories), 'applied_trajectories': applied,
                         'control_wall_interval_ms': stats(wall), 'control_sim_step_ms': 10.0,
                         'within_chunk_trajectory_increment_ms': stats(sim),
                         'remaining_count_range': [min((f['remaining_count'] for f in fb), default=None),
                                                   max((f['remaining_count'] for f in fb), default=None)],
                         'remaining_count_samples': {str(n): sum(f['remaining_count'] == n for f in fb)
                                                     for n in sorted({f['remaining_count'] for f in fb})},
                         'first_handoff': handoff,
                         'inference_ms': stats([(c['inference_end_ns'] - c['inference_start_ns']) / 1e6 for c in chunks])}
    if errors:
        result['status'] = 'failed'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain', type=int, default=231)
    parser.add_argument('--delay', type=int, default=400)
    parser.add_argument('--system0', choices=SYSTEM0_NODES, default='python')
    parser.add_argument('--controller', choices=CONTROLLERS)
    parser.add_argument('--plant', choices=PLANTS, default='simple')
    parser.add_argument('--timeout', type=float, default=40)
    parser.add_argument('--output', type=Path, default=ROOT / 'artifacts/integrated-runtime.json')
    args = parser.parse_args()
    if args.controller is not None and args.system0 != 'ros2_control':
        parser.error('--controller requires --system0 ros2_control')
    if args.plant != 'simple' and args.system0 != 'ros2_control':
        parser.error('--plant mujoco requires --system0 ros2_control')
    if args.system0 == 'ros2_control':
        args.controller = args.controller or 'jtc_effort'
    if not 0 <= args.domain <= 232 or args.delay < 0 or args.timeout <= 0:
        parser.error('domain must be 0..232, delay non-negative, timeout positive')
    result = run(args)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps({'status': result['status'], 'errors': result['errors'],
                      'summary': result['summary'], 'output': str(args.output)}, ensure_ascii=False, indent=2))
    return int(result['status'] != 'completed')


if __name__ == '__main__':
    sys.exit(main())

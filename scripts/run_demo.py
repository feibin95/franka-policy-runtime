#!/usr/bin/env python3
"""Run the trajectory simulation, optionally with an RPent instruction."""

import argparse
import os
import random
import signal
import subprocess
import sys
from functools import partial
from pathlib import Path
from time import monotonic, sleep

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

from ros2_control_backend import CONTROLLERS, PLANTS, start_ros2_control


EXECUTABLES = ('sim_robot', 'policy_adapter', 'action_scheduler', 'execution_guard')


def check_children(children):
    for name, child in children:
        if child.poll() is not None:
            raise RuntimeError(f'{name} exited with status {child.returncode}')


def signal_child(child, sig):
    try:
        os.killpg(child.pid, sig)
    except ProcessLookupError:
        pass


def stop_children(children, *, task_mode=False):
    # Use rclpy's SIGTERM shutdown for the feedback stream. A Python SIGINT
    # may interrupt deserialization in the middle of a 100 Hz callback.
    for _, child in children:
        if child.poll() is None:
            signal_child(child, signal.SIGTERM if task_mode else signal.SIGINT)
    deadline = monotonic() + 3
    while monotonic() < deadline and any(child.poll() is None for _, child in children):
        sleep(0.05)
    for _, child in children:
        if child.poll() is None:
            signal_child(child, signal.SIGTERM)
    for _, child in children:
        try:
            child.wait(timeout=2)
        except subprocess.TimeoutExpired:
            signal_child(child, signal.SIGKILL)
            child.wait()


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def demo_parser(description):
    """Shared simulator and controller settings for demos and regression runs."""
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('--chunk-size', type=int, default=50)
    parser.add_argument('--execution-horizon', type=int, default=10)
    parser.add_argument('--control-frequency', type=float, default=20.0)
    parser.add_argument('--observation-mode', choices=('periodic', 'completion'), default=None)
    parser.add_argument('--observation-frequency', type=float, default=2.0)
    parser.add_argument('--guarded', action='store_true', help='Run the original four-node demo')
    parser.add_argument('--system0', choices=('python', 'ros2_control'), default='python',
                        help='Select the System 0 backend')
    parser.add_argument('--plant', choices=PLANTS, help='Hardware for ros2_control (default: simple)')
    parser.add_argument('--controller', choices=CONTROLLERS,
                        help='Controller for --system0 ros2_control (default: jtc_effort)')
    parser.add_argument('--policy-path', type=Path, help='Local LeRobot checkpoint (default: bundled axis-act)')
    parser.add_argument('--device', choices=('cpu', 'mps'), default='cpu')
    parser.add_argument('--inference-delay-ms', type=int, default=0)
    parser.add_argument('--kp', type=float, default=4.0)
    parser.add_argument('--kd', type=float, default=4.0)
    parser.add_argument('--mass', type=float, default=1.0)
    return parser


def main():
    parser = demo_parser(__doc__)
    parser.add_argument('--instruction', help='Run System 2 with a natural-language RPent task')
    parser.add_argument('--rpent-fixture', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--task-timeout', type=float, default=240.0,
                        help='Overall RPent time limit in seconds, including moves')
    args = parser.parse_args()
    if args.rpent_fixture and not args.instruction:
        parser.error('--rpent-fixture requires --instruction')
    if args.instruction is None:
        return run_demo(parser, args)
    if not args.instruction.strip() or not 0 < args.task_timeout < float('inf'):
        parser.error('provide a nonempty instruction and a finite positive task timeout')
    from rpent_task import run_task
    task = partial(run_task, instruction=args.instruction, fixture=args.rpent_fixture,
                   timeout=args.task_timeout)
    return run_demo(parser, args, task)


def run_demo(parser, args, task=None):
    """Start the same ROS nodes for standalone control or one System 2 caller."""
    task_mode = task is not None
    if args.guarded and args.policy_path:
        parser.error('--policy-path requires the integrated runtime')
    if not args.guarded and (args.observation_mode or args.observation_frequency != 2.0):
        parser.error('manual observation settings are only available with --guarded')
    if args.guarded and task_mode:
        parser.error('System 2 requires the integrated Robot')
    if args.guarded and args.system0 == 'ros2_control':
        parser.error('--system0 ros2_control requires the integrated demo')
    if (args.controller or args.plant) and args.system0 != 'ros2_control':
        parser.error('--controller and --plant require --system0 ros2_control')
    if args.system0 == 'ros2_control':
        args.controller = args.controller or 'jtc_effort'
        args.plant = args.plant or 'simple'
        print(f'ros2_control · {args.controller} · {args.plant}', flush=True)
    args.observation_mode = args.observation_mode or ('periodic' if args.guarded else 'completion')
    parameters = {
        'sim_robot': [
            '--ros-args', '-p', f'observation_mode:={args.observation_mode}',
            '-p', f'observation_frequency:={args.observation_frequency}',
        ],
        'policy_adapter': ['--ros-args', '-p', f'chunk_size:={args.chunk_size}'],
        'action_scheduler': [
            '--ros-args', '-p', f'execution_horizon:={args.execution_horizon}',
            '-p', f'control_frequency:={args.control_frequency}',
        ],
    }
    parameters['policy_adapter'] += ['-p', f'inference_delay_ms:={args.inference_delay_ms}']
    names = EXECUTABLES
    if not args.guarded:
        names = ('integrated_robot', 'policy_runtime')
        parameters['policy_runtime'] = parameters['policy_adapter'] + parameters['action_scheduler'][1:]
        parameters['policy_runtime'] += ['-p', f'device:={args.device}']
        if args.policy_path:
            parameters['policy_runtime'] += [
                '-p', f'policy_path:={args.policy_path.expanduser().resolve()}',
            ]
        parameters['integrated_robot'] = [
            '--ros-args', '-p', 'auto_start:=false',
            '-p', f'kp:={args.kp}', '-p', f'kd:={args.kd}', '-p', f'mass:={args.mass}',
        ]
        if task_mode:
            for name in names:
                parameters[name] += ['-p', 'task_mode:=true']
    os.environ.setdefault('ROS_DOMAIN_ID', str(random.randint(151, 180)))
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_STATIC_PEERS', None)
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    print(
        f"ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']} "
        f"ROS_AUTOMATIC_DISCOVERY_RANGE={os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']}",
        flush=True,
    )
    children = []
    node = None
    try:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        signal.signal(signal.SIGTERM, interrupt)
        executable_dir = Path(get_package_prefix('robot_policy_demo')) / 'lib' / 'robot_policy_demo'
        for name in names:
            if name == 'integrated_robot' and args.system0 == 'ros2_control':
                start_ros2_control(
                    children, task_mode=task_mode, mass=args.mass, kp=args.kp, kd=args.kd,
                    controller=args.controller, plant=args.plant,
                )
                continue
            command = [str(executable_dir / name), *parameters.get(name, [])]
            if name == 'policy_runtime':
                command = [str(Path(__file__).with_name('policy_python.sh')), *command]
            child = subprocess.Popen(command, start_new_session=True)
            children.append((name, child))
        if task_mode:
            from robot_policy_demo.motion_client import MotionClient
            node = MotionClient()
            deadline = monotonic() + 90
            while not node.ready():
                check_children(children)
                if monotonic() >= deadline:
                    raise RuntimeError('等待 Policy 运动 Action 超时')
                rclpy.spin_once(node, timeout_sec=0.1)
            return task(node)
        node = rclpy.create_node('demo_reset_client')
        client = node.create_client(Trigger, '/execution/reset' if args.guarded else '/scheduler/start')
        deadline = monotonic() + (15 if args.guarded else 90)
        reset = False
        while monotonic() < deadline:
            check_children(children)
            if not client.wait_for_service(timeout_sec=0.25):
                continue
            if args.guarded and (node.count_subscribers('/robot/planning_observation') < 2
                    or not node.count_subscribers('/policy/action_chunk')
                    or not node.count_subscribers('/policy/proposed_action')
                    or not node.count_subscribers('/robot/command')
                    or node.count_subscribers('/execution/permit') < 2):
                sleep(0.05)
                continue
            future = client.call_async(Trigger.Request())
            while not future.done() and monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                check_children(children)
            if future.done():
                response = future.result()
                if response.success:
                    mode = ('四节点 Guard' if args.guarded else
                            f'System 0 ({args.system0})，动态水位')
                    print(f'{mode} 已启动。按 Ctrl+C 退出。', flush=True)
                    reset = True
                    break
                sleep(0.2)
        if not reset:
            raise RuntimeError('未能按时启动演示，请检查节点和 ROS 环境')
        node.destroy_node()
        node = None
        while True:
            check_children(children)
            sleep(0.2)
    except KeyboardInterrupt:
        print('\n正在停止演示…', flush=True)
    except Exception as exc:
        print(f'演示启动或运行失败：{exc}', file=sys.stderr, flush=True)
        return 1
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            stop_children(children, task_mode=task_mode)
        finally:
            try:
                if node is not None:
                    node.destroy_node()
            finally:
                if rclpy.ok():
                    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

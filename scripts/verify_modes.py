"""Verify ros2_control command-mode handoffs through live ROS services and topics."""

import argparse
import json
import os
from pathlib import Path
import random
import time
import traceback

from ros2_control_backend import PLANTS, start_modes
from run_demo import stop_children


CLAIMS = {
    'joint_state_broadcaster': [],
    'axis_position': ['axis/position'],
    'axis_velocity': ['axis/velocity'],
    'axis_effort': ['axis/effort'],
    'wrist_position': ['wrist/position'],
    'wrist_velocity': ['wrist/velocity'],
    'wrist_effort': ['wrist/effort'],
    'wrist_position_alt': ['wrist/position'],
    'pair_position': ['axis/position', 'wrist/position'],
}
INTERFACES = {interface for claims in CLAIMS.values() for interface in claims}


class Probe:
    def __init__(self, rclpy, children, report):
        from controller_manager_msgs.srv import (
            ListControllers, ListHardwareComponents, ListHardwareInterfaces, SwitchController,
        )
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64MultiArray

        self.ros = rclpy
        self.node = rclpy.create_node('mode_verifier')
        self.children = children
        self.report = report
        self.samples = []
        self.stamps = []
        self.report['switches'] = []
        self.subscription = self.node.create_subscription(
            JointState, '/joint_states', self.on_state, 10)
        self.publishers = {
            name: self.node.create_publisher(Float64MultiArray, f'/{name}/commands', 10)
            for name in CLAIMS if name != 'joint_state_broadcaster'
        }
        self.command_type = Float64MultiArray
        self.switch_type = SwitchController
        self.components_type = ListHardwareComponents
        self.components_client = self.node.create_client(
            ListHardwareComponents, '/controller_manager/list_hardware_components')
        self.list_type = ListControllers
        self.interfaces_type = ListHardwareInterfaces
        self.switch_client = self.node.create_client(
            SwitchController, '/controller_manager/switch_controller')
        self.controllers_client = self.node.create_client(
            ListControllers, '/controller_manager/list_controllers')
        self.interfaces_client = self.node.create_client(
            ListHardwareInterfaces, '/controller_manager/list_hardware_interfaces')

    def on_state(self, msg):
        indices = [msg.name.index(joint) for joint in ('axis', 'wrist') if joint in msg.name]
        if len(indices) != 2 or min(len(msg.position), len(msg.velocity), len(msg.effort)) <= max(indices):
            return
        self.stamps.append(msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)
        self.samples.append({
            joint: {'position': msg.position[index], 'velocity': msg.velocity[index],
                    'effort': msg.effort[index]}
            for joint, index in zip(('axis', 'wrist'), indices)
        })

    def wait(self, predicate, description, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            for name, child in self.children:
                if child.poll() is not None:
                    raise RuntimeError(f'{name} 提前退出（{child.returncode}）')
            self.ros.spin_once(self.node, timeout_sec=0.02)
        if not predicate():
            raise TimeoutError(f'等待超时：{description}')

    def call(self, client, request):
        self.wait(client.service_is_ready, client.srv_name)
        future = client.call_async(request)
        self.wait(future.done, client.srv_name)
        return future.result()

    def fresh(self):
        count = len(self.samples)
        self.wait(lambda: len(self.samples) > count, '/joint_states 双关节状态')
        return self.samples[-1]

    def observe(self, seconds):
        start = len(self.samples)
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.ros.spin_once(self.node, timeout_sec=0.02)
        samples = self.samples[start:]
        if not samples:
            raise RuntimeError('观察窗口内未收到双关节状态')
        return samples

    def send(self, controller, *targets):
        publisher = self.publishers[controller]
        self.wait(lambda: publisher.get_subscription_count() > 0, f'/{controller}/commands')
        publisher.publish(self.command_type(data=list(targets)))

    def check(self, name, passed, **evidence):
        self.report['checks'][name] = {'passed': passed, **evidence}
        print(f"{'通过' if passed else '失败'}  {name}", flush=True)
        if not passed:
            raise AssertionError(name)

    def ownership(self, name, *active, **evidence):
        active = {*active, 'joint_state_broadcaster'}
        controllers = self.call(self.controllers_client, self.list_type.Request()).controller
        hardware = self.call(self.interfaces_client, self.interfaces_type.Request())
        observed = {
            c.name: {'state': c.state, 'claimed': sorted(c.claimed_interfaces)}
            for c in controllers
        }
        expected = {
            name: {'state': 'active' if name in active else 'inactive',
                   'claimed': sorted(claims) if name in active else []}
            for name, claims in CLAIMS.items()
        }
        expected_claims = {interface for name in active for interface in CLAIMS[name]}
        available = {i.name for i in hardware.command_interfaces if i.is_available}
        claimed = {i.name for i in hardware.command_interfaces if i.is_claimed}
        self.check(name, observed == expected and claimed == expected_claims and available == INTERFACES
                   and evidence.get('switch_ok') == evidence.get('expected_ok'),
                   controllers=observed, expected_controllers=expected,
                   hardware_claimed=sorted(claimed), hardware_available=sorted(available), **evidence)

    def switch(self, name, *, activate=(), deactivate=(), active=(), ok=True):
        before = self.fresh()
        start = len(self.samples)
        request = self.switch_type.Request(
            activate_controllers=list(activate), deactivate_controllers=list(deactivate),
            strictness=self.switch_type.Request.STRICT, activate_asap=False)
        request.timeout.sec = 3
        result = self.call(self.switch_client, request)
        after = self.fresh()
        self.report['switches'].append(dict(
            name=name, begin=start - 1, end=len(self.samples) - 1, ok=result.ok,
            activate=list(activate), deactivate=list(deactivate)))
        self.ownership(name, *active, activate=list(activate), deactivate=list(deactivate),
                       switch_ok=result.ok, expected_ok=ok, message=result.message,
                       before=before, after=after)
        return before, self.samples[start:], after

    def continuity(self, name, transition):
        before, samples, after = transition
        frames = [before, *samples]
        step = max(abs(b[joint]['position'] - a[joint]['position'])
                   for a, b in zip(frames, frames[1:]) for joint in ('axis', 'wrist'))
        velocity_step = max(abs(b['wrist']['velocity'] - a['wrist']['velocity'])
                            for a, b in zip(frames, frames[1:]))
        axis_kept_moving = all(sample['axis']['velocity'] > 0.12 for sample in frames)
        self.check(name, step < 0.12 and velocity_step < 0.15 and axis_kept_moving,
                   max_wrist_velocity_step=velocity_step,
                   max_position_step=step, axis_kept_moving=axis_kept_moving,
                   before=before, after=after)

    def motion(self, name, seconds, condition):
        start = self.fresh()
        samples = self.observe(seconds)
        end = samples[-1]
        self.check(name, condition(start, samples, end), start=start, end=end,
                   sample_count=len(samples))
        return end

    def run(self):
        components = self.call(self.components_client, self.components_type.Request()).component
        actual = [(c.name, c.plugin_name, c.state.label) for c in components]
        self.check('双轴本体插件已激活',
                   actual == [('TwoAxisSystem', PLANTS[self.report['plant']], 'active')],
                   components=actual)
        self.ownership('初始接口空闲')
        self.switch('两轴独立分配', activate=('axis_velocity', 'wrist_position'),
                    active=('axis_velocity', 'wrist_position'))
        self.send('axis_velocity', 0.45)
        self.send('wrist_position', 0.9)
        self.motion('滑轨速度与转轴位置并行生效', 0.6, lambda start, _, end:
                    end['axis']['position'] > start['axis']['position'] + 0.1
                    and end['wrist']['position'] > start['wrist']['position'] + 0.2
                    and end['wrist']['velocity'] > 0.15)

        for name, contender in (
            ('拒绝重复占用相同接口', 'wrist_position_alt'),
            ('拒绝同轴不同模式并存', 'wrist_velocity'),
        ):
            self.switch(name, activate=(contender,), active=('axis_velocity', 'wrist_position'), ok=False)
        self.motion('冲突后原控制器仍在推动两轴', 0.25, lambda start, _, end:
                    end['axis']['position'] > start['axis']['position'] + 0.05
                    and end['wrist']['position'] > start['wrist']['position'] + 0.025)

        handoff = self.switch('转轴位置移交速度', activate=('wrist_velocity',),
                              deactivate=('wrist_position',), active=('axis_velocity', 'wrist_velocity'))
        self.continuity('位置移交时双轴连续且滑轨继续运行', handoff)
        self.send('wrist_velocity', -0.75)
        self.motion('转轴按负速度指令反转', 0.55, lambda start, _, end:
                    end['wrist']['velocity'] < -0.42
                    and end['wrist']['position'] < start['wrist']['position'] - 0.12)

        handoff = self.switch('转轴速度移交力矩', activate=('wrist_effort',),
                              deactivate=('wrist_velocity',), active=('axis_velocity', 'wrist_effort'))
        self.continuity('力矩移交时双轴连续且滑轨继续运行', handoff)
        self.motion('新力矩控制器等待指令且未继承速度指令', 0.1, lambda _, samples, __:
                    all(abs(sample['wrist']['effort']) < 0.05 for sample in samples))
        self.send('wrist_effort', 2.0)
        self.motion('正力矩驱动转轴再次反转', 0.65, lambda _, samples, end:
                    end['wrist']['velocity'] > 0.2
                    and all(abs(sample['wrist']['effort'] - 2.0) < 0.05 for sample in samples[-3:]))

        self.switch('释放滑轨但保留转轴力矩', deactivate=('axis_velocity',), active=('wrist_effort',))
        self.switch('双轴申请遇冲突时滑轨保持空闲', activate=('pair_position',),
                    active=('wrist_effort',), ok=False)
        self.motion('双轴申请失败后原力矩保持', 0.12, lambda _, samples, __:
                    all(abs(sample['wrist']['effort'] - 2.0) < 0.05 for sample in samples))
        self.switch('释放最后一个命令接口', deactivate=('wrist_effort',))
        self.switch('重新分配转轴力矩接口', activate=('wrist_effort',), active=('wrist_effort',))
        self.motion('重新激活时未重放旧力矩', 0.25, lambda _, samples, __:
                    all(abs(sample['wrist']['effort']) < 0.05 for sample in samples))

        self.switch('完整释放后由双轴控制器同时接管', activate=('pair_position',),
                    deactivate=('wrist_effort',), active=('pair_position',))
        baseline = self.fresh()
        self.send('pair_position', baseline['axis']['position'] - 0.45,
                  baseline['wrist']['position'] + 0.55)
        self.motion('双轴控制器按各自位置目标运动', 0.65, lambda start, _, end:
                    end['axis']['position'] < start['axis']['position'] - 0.12
                    and end['wrist']['position'] > start['wrist']['position'] + 0.12)
        self.switch('验收后释放双轴', deactivate=('pair_position',))
        self.report['trace'] = [dict(time_s=(stamp - self.stamps[0]) * 1e-9, **sample)
                                for stamp, sample in zip(self.stamps, self.samples)]


def main():
    parser = argparse.ArgumentParser(description='通过 ROS 2 验收双关节控制模式切换')
    parser.add_argument('--plant', choices=('simple', 'mujoco'), default='simple')
    parser.add_argument('--domain', type=int, choices=range(233), metavar='0–232')
    args = parser.parse_args()
    domain = args.domain if args.domain is not None else random.randint(184, 229)
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_STATIC_PEERS', None)
    os.environ.pop('ROS_LOCALHOST_ONLY', None)

    report = {'plant': args.plant, 'domain': domain, 'checks': {}, 'errors': []}
    path = Path(__file__).resolve().parents[1] / 'artifacts' / 'modes' / f'{args.plant}.json'
    children = []
    probe = None
    initialized = False
    log_path = path.with_suffix('.log')
    path.parent.mkdir(parents=True, exist_ok=True)
    report['backend_log'] = str(log_path)
    with log_path.open('w', encoding='utf-8') as log:
        try:
            import rclpy

            rclpy.init(args=[])
            initialized = True
            probe = Probe(rclpy, children, report)
            print(f'启动 {args.plant} 双关节实验（ROS domain {domain}）', flush=True)
            start_modes(children, plant=args.plant, log=log)
            probe.run()
        except Exception:
            report['errors'].append(traceback.format_exc())
        finally:
            stop_children(children, task_mode=True)
            if probe is not None:
                probe.node.destroy_node()
            if initialized:
                rclpy.try_shutdown()
            if report['errors']:
                print(report['errors'][-1], flush=True)
                print(f'现场日志 {log_path}', flush=True)

    report['passed'] = not report['errors']
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(f"{'验收通过' if report['passed'] else '验收失败'}  {path}")
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

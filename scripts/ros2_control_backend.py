"""Launch the V2 trajectory runtime or a two-joint ros2_control resource lab."""

import subprocess
import tempfile
import xml.etree.ElementTree as ET
from math import isfinite
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import yaml


CONTROLLERS = ('forward_position', 'jtc_position', 'jtc_velocity', 'jtc_effort')
PLANTS = {'simple': 'single_axis_control/SingleAxisHardware',
          'mujoco': 'single_axis_control/MujocoHardware'}


def robot_description(config_dir, model, plant, **parameters):
    robot = ET.parse(config_dir / f'{model}.urdf').getroot()
    hardware = robot.find('ros2_control/hardware')
    hardware.find('plugin').text = PLANTS[plant]
    if plant == 'mujoco':
        ET.SubElement(hardware, 'param', name='model_path').text = str(config_dir / f'{model}.xml')
    for name, value in parameters.items():
        hardware.find(f'param[@name="{name}"]').text = str(value)
    return ET.tostring(robot, encoding='unicode')


def launch_manager(children, description, config, active, inactive=(), log=None):
    """Start a supplied SystemInterface URDF and ControllerInterface configuration."""
    publisher = Path(get_package_prefix('robot_state_publisher')) / 'lib/robot_state_publisher'
    manager = Path(get_package_prefix('controller_manager')) / 'lib/controller_manager'
    config['robot_state_publisher'] = {'ros__parameters': {'robot_description': description}}
    output = {'stdout': log, 'stderr': subprocess.STDOUT if log is not None else None}
    with tempfile.TemporaryDirectory(prefix='v2-control-') as temp_dir:
        params_file = Path(temp_dir) / 'controllers.yaml'
        params_file.write_text(yaml.safe_dump(config), encoding='utf-8')
        for executable in (publisher / 'robot_state_publisher', manager / 'ros2_control_node'):
            child = subprocess.Popen(
                [str(executable), '--ros-args', '--params-file', str(params_file)],
                start_new_session=True, **output)
            children.append((executable.name, child))

        def spawn(*names):
            subprocess.run(
                [str(manager / 'spawner'), *names, '-p', str(params_file),
                 '--controller-manager-timeout', '35', '--service-call-timeout', '20'],
                check=True, timeout=65, **output)

        spawn(active)
        if inactive:
            spawn(*inactive, '--inactive')


def start_ros2_control(children, *, task_mode, log=None, mass=1.0, kp=4.0, kd=4.0,
                       controller='jtc_effort', plant='simple'):
    """Feed a single axis from the existing System 1 trajectory protocol."""
    if not isfinite(mass) or mass <= 0.0:
        raise ValueError('mass 必须是有限正数')
    if not all(isfinite(gain) and gain >= 0.0 for gain in (kp, kd)):
        raise ValueError('kp 和 kd 必须是有限非负数')
    if controller not in CONTROLLERS:
        raise ValueError(f'未知控制器 {controller!r}')
    config_dir = Path(get_package_share_directory('single_axis_control')) / 'config'
    description = robot_description(config_dir, 'axis', plant, mass=mass, kp=kp, kd=kd)
    with (config_dir / 'controllers.yaml').open() as source:
        config = yaml.safe_load(source)
    params = config['axis_controller']['ros__parameters']
    if controller == 'forward_position':
        config['controller_manager']['ros__parameters']['axis_controller']['type'] = (
            'single_axis_control/TimedForwardController')
        params = {'joints': ['axis'], 'interface_name': 'position'}
        config['axis_controller']['ros__parameters'] = params
    else:
        interface = controller.removeprefix('jtc_')
        params['command_interfaces'] = [interface]
        if interface == 'effort':
            params['gains']['axis'].update(p=float(kp), d=float(kd))
        elif interface == 'velocity':
            # JTC computes a speed. The hardware drive converts speed error to effort.
            params['gains']['axis'].update(p=1.0, i=0.0, d=0.0, ff_velocity_scale=1.0)
        else:
            del params['gains']
    params['task_mode'] = bool(task_mode)
    launch_manager(children, description, config, 'axis_controller', log=log)


def mode_configuration():
    """Return an editable controller_manager configuration for the joint lab."""
    broadcaster = 'joint_state_broadcaster'
    manager = {'update_rate': 100, broadcaster: {'type': 'joint_state_broadcaster/JointStateBroadcaster'}}
    config = {'controller_manager': {'ros__parameters': manager}}
    controllers = {f'{joint}_{mode}': ([joint], mode)
                   for joint in ('axis', 'wrist') for mode in ('position', 'velocity', 'effort')}
    controllers['wrist_position_alt'] = (['wrist'], 'position')
    controllers['pair_position'] = (['axis', 'wrist'], 'position')
    for name, (joints, mode) in controllers.items():
        manager[name] = {'type': 'forward_command_controller/ForwardCommandController'}
        config[name] = {'ros__parameters': {'joints': joints, 'interface_name': mode}}
    return config


def start_modes(children, *, plant='simple', log=None):
    """Load the official Forward controllers without giving any of them ownership."""
    config_dir = Path(get_package_share_directory('single_axis_control')) / 'config'
    description = robot_description(config_dir, 'two_axes', plant)
    config = mode_configuration()
    inactive = [key for key in config if key not in ('controller_manager', 'joint_state_broadcaster')]
    launch_manager(children, description, config, 'joint_state_broadcaster', inactive, log=log)

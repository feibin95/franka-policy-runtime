#!/usr/bin/env python3
"""Keep the two-joint simulator running for interactive ros2 control commands."""
import argparse
import os
import signal
from time import sleep

from ros2_control_backend import PLANTS, start_modes
from run_demo import check_children, interrupt, stop_children


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plant', choices=PLANTS, default='simple')
    parser.add_argument('--domain', type=int, choices=range(233), metavar='0–232', default=145)
    args = parser.parse_args()
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_STATIC_PEERS', None)
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    signal.signal(signal.SIGTERM, interrupt)
    children = []
    try:
        start_modes(children, plant=args.plant)
        print(f'{args.plant} 双轴仿真就绪。所有命令接口空闲，按 Ctrl+C 退出。\n'
              f'在另一终端执行 export ROS_DOMAIN_ID={args.domain} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST\n'
              'pixi run --locked ros2 control list_controllers', flush=True)
        while True:
            check_children(children)
            sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        stop_children(children, task_mode=True)


if __name__ == '__main__':
    main()

"""Order ROS shutdown after callbacks and the System 0 worker have finished."""

import signal

import rclpy
from rclpy.signals import SignalHandlerOptions


def run_node(factory, args, **kwargs):
    """Let a termination signal finish the current callback before closing ROS."""
    stopping = False

    def stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = factory(**kwargs)
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    try:
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    finally:
        executor.remove_node(node)
        node.destroy_node()
        rclpy.try_shutdown()

from math import isfinite

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from robot_policy_demo.execution_permit import ExecutionPermit
from robot_policy_demo.protocol import (
    observation_key, PERMIT_TOPIC, PlanningRound, stamp_ns,
)
from robot_policy_interfaces.msg import ScheduledAction
from std_msgs.msg import Int64


class SimRobot(Node):
    def __init__(self):
        super().__init__('sim_robot')
        self.get_logger().info('Sim Robot 已启动')

        self.x = 0.0
        self.observation_mode = self.declare_parameter('observation_mode', 'periodic').value
        frequency = self.declare_parameter('observation_frequency', 2.0).value
        if self.observation_mode not in ('periodic', 'completion'):
            raise ValueError('observation_mode must be periodic or completion')
        if not isfinite(frequency) or frequency <= 0:
            raise ValueError('observation_frequency must be positive and finite')
        self.current_round = None
        self.last_applied_ns = 0
        self.permit = ExecutionPermit()
        self.observation_pub = self.create_publisher(
            PointStamped, '/robot/observation', 10
        )
        self.planning_pub = self.create_publisher(
            PointStamped, '/robot/planning_observation', 10
        )
        self.command_sub = self.create_subscription(
            ScheduledAction,
            '/robot/command',
            self.on_command,
            10,
        )
        if self.observation_mode == 'periodic':
            self.timer = self.create_timer(1.0 / frequency, self.publish_observation)
        self.permit_sub = self.create_subscription(Int64, PERMIT_TOPIC, self.on_permit, 1)
        self.permit_watchdog = self.create_timer(
            0.05, self.check_permit,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def check_permit(self):
        if self.permit.expire():
            self.current_round = None
            self.get_logger().warning('SIM_EXECUTION state=STOPPED reason=PERMIT_TIMEOUT')

    def on_permit(self, permit, info):
        self.check_permit()
        was_running = bool(self.permit.cutoff)
        result = self.permit.receive(permit.data, info['source_timestamp'])
        if result == 'stopped':
            if was_running:
                self.current_round = None
                self.get_logger().warning('SIM_EXECUTION state=STOPPED reason=GUARD_STOPPED')
            return
        if result == 'ignored':
            return
        if result == 'changed':
            self.current_round = None
        if not was_running:
            self.get_logger().info('SIM_EXECUTION state=RUNNING')
        # Bootstrap a round after reset, including late discovery of subscribers.
        if self.observation_mode == 'completion' and self.current_round is None:
            self.publish_observation()

    def on_command(self, command):
        self.check_permit()
        key = observation_key(command.header)
        observed_ns = stamp_ns(key)
        now_ns = self.get_clock().now().nanoseconds
        if self.permit.cutoff == 0:
            self.get_logger().warning('COMMAND_REJECTED reason=NO_EXECUTION_PERMIT')
            return
        if observed_ns <= self.permit.cutoff:
            self.get_logger().warning('COMMAND_REJECTED reason=BEFORE_RESET')
            return
        if (self.current_round is None or key != self.current_round.key
                or self.current_round.expired(now_ns) or observed_ns < self.last_applied_ns
                or observed_ns > now_ns):
            self.get_logger().warning('COMMAND_REJECTED reason=STALE_OR_UNMATCHED')
            return
        if not all(isfinite(v) for v in (command.vector.x, command.vector.y, command.vector.z)):
            self.get_logger().warning('COMMAND_REJECTED reason=NON_FINITE_DISPLACEMENT')
            return
        if not self.current_round.accept(command):
            self.get_logger().warning(
                f'COMMAND_REJECTED reason=STALE_OR_UNMATCHED '
                f'chunk={command.chunk_id} index={command.action_index}'
            )
            return
        self.last_applied_ns = observed_ns
        previous_x = self.x
        self.x += command.vector.x
        self.get_logger().info(
            f'执行位移 dx={command.vector.x:.2f}，'
            f'x: {previous_x:.2f} -> {self.x:.2f} '
            f'chunk={command.chunk_id} index={command.action_index}'
        )

        if self.current_round.complete:
            self.current_round = None
            if self.observation_mode == 'completion':
                self.publish_observation()

    def publish_observation(self):
        self.check_permit()
        observation = PointStamped()
        observation.header.stamp = self.get_clock().now().to_msg()
        observation.header.frame_id = 'world'
        observation.point.x = self.x
        self.observation_pub.publish(observation)
        self.get_logger().info(f'发布观测 x={self.x:.2f}')
        # Only a selected frame creates a response obligation for the Guard.
        if not self.permit.cutoff or self.current_round is not None:
            return
        if not self.planning_pub.get_subscription_count():
            return
        self.current_round = PlanningRound(observation_key(observation.header))
        self.planning_pub.publish(observation)


def main(args=None):
    rclpy.init(args=args)
    node = SimRobot()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

from math import isfinite
from time import monotonic

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from robot_policy_demo.protocol import (
    NANOSECONDS_PER_SECOND, observation_key, PERMIT_PERIOD_S, PERMIT_TOPIC, PlanningRound,
)
from robot_policy_interfaces.msg import ScheduledAction
from std_msgs.msg import Empty, Int64
from std_srvs.srv import Trigger

HEARTBEAT_TIMEOUT_S = 0.8
WATCHDOG_PERIOD_S = 0.05


class ExecutionGuard(Node):
    def __init__(self):
        super().__init__('execution_guard')
        self.current_round = None
        self.latest_observation_id = 0
        self.last_policy_heartbeat = None
        self.heartbeat_timed_out = False
        self.state = 'STOPPED'
        self.reset_cutoff_ns = 0
        self.command_pub = self.create_publisher(
            ScheduledAction, '/robot/command', 10
        )
        self.permit_pub = self.create_publisher(Int64, PERMIT_TOPIC, 1)
        self.permit_timer = self.create_timer(
            PERMIT_PERIOD_S, self.refresh_permit,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.action_sub = self.create_subscription(
            ScheduledAction,
            '/policy/proposed_action',
            self.on_action,
            10,
        )
        self.observation_sub = self.create_subscription(
            PointStamped, '/robot/planning_observation', self.on_observation, 10
        )
        self.heartbeat_sub = self.create_subscription(
            Empty, '/policy/heartbeat', self.on_heartbeat, 1
        )
        self.reset_service = self.create_service(Trigger, '/execution/reset', self.on_reset)
        self.watchdog = self.create_timer(
            WATCHDOG_PERIOD_S, self.check_timeouts,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.get_logger().info('GUARD_STATE state=STOPPED reason=STARTUP')

    def on_heartbeat(self, _message):
        now = monotonic()
        self.check_heartbeat(now)
        if self.heartbeat_timed_out:
            self.get_logger().info('POLICY_HEARTBEAT_RESUMED')
        elif self.last_policy_heartbeat is None:
            self.get_logger().info('POLICY_HEARTBEAT_SEEN')
        self.last_policy_heartbeat = now
        self.heartbeat_timed_out = False

    def on_reset(self, _request, response):
        self.check_heartbeat(monotonic())
        if self.last_policy_heartbeat is None or self.heartbeat_timed_out:
            response.message = 'Policy heartbeat is unavailable'
            return response

        self.current_round = None
        self.reset_cutoff_ns = self.get_clock().now().nanoseconds
        self.latest_observation_id = self.reset_cutoff_ns
        self.state = 'RUNNING'
        self.publish_permit()
        self.get_logger().info('GUARD_STATE state=RUNNING reason=RESET')
        response.success = True
        response.message = 'Guard is RUNNING'
        return response

    def stop(self, reason):
        if self.state == 'STOPPED':
            return
        self.state = 'STOPPED'
        self.current_round = None
        self.publish_permit()
        self.get_logger().warning(f'GUARD_STATE state=STOPPED reason={reason}')

    def publish_permit(self):
        cutoff = self.reset_cutoff_ns if self.state == 'RUNNING' else 0
        self.permit_pub.publish(Int64(data=cutoff))

    def refresh_permit(self):
        self.check_timeouts()
        self.publish_permit()

    def on_observation(self, observation):
        if self.state != 'RUNNING' or self.current_round is not None:
            return
        plan = PlanningRound(observation_key(observation.header))
        if not self.latest_observation_id < plan.observed_ns <= self.get_clock().now().nanoseconds:
            return
        self.latest_observation_id = plan.observed_ns
        self.current_round = plan
        self.check_timeouts()

    def on_action(self, action):
        self.check_timeouts()
        if self.state != 'RUNNING':
            self.get_logger().warning('ACTION_REJECTED reason=STOPPED')
            return
        plan = self.current_round
        if plan is None or observation_key(action.header) != plan.key:
            self.get_logger().warning('ACTION_REJECTED reason=UNMATCHED')
            return
        if not all(isfinite(v) for v in (action.vector.x, action.vector.y, action.vector.z)):
            self.get_logger().warning('ACTION_REJECTED reason=NON_FINITE_DISPLACEMENT')
            return
        if not plan.accept(action):
            self.get_logger().warning('ACTION_REJECTED reason=INVALID_CHUNK_STEP')
            return
        self.command_pub.publish(action)
        self.get_logger().info(
            f'转发动作 dx={action.vector.x:.2f} chunk={action.chunk_id} '
            f'index={action.action_index}'
        )
        if plan.complete:
            self.current_round = None

    def check_heartbeat(self, now):
        if self.last_policy_heartbeat is not None and not self.heartbeat_timed_out:
            silence = now - self.last_policy_heartbeat
            if silence >= HEARTBEAT_TIMEOUT_S:
                self.heartbeat_timed_out = True
                self.get_logger().warning(f'HEARTBEAT_TIMEOUT silence_s={silence:.3f}')
                self.stop('HEARTBEAT_TIMEOUT')

    def check_timeouts(self):
        self.check_heartbeat(monotonic())
        plan = self.current_round
        if plan is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        if now_ns < plan.observed_ns:
            self.stop('INVALID_OBSERVATION_TIME')
            return
        if plan.expired(now_ns):
            age_s = (now_ns - plan.observed_ns) / NANOSECONDS_PER_SECOND
            self.get_logger().warning(f'PLAN_EXPIRED observation={plan.key} age_s={age_s:.3f}')
            self.stop('PLAN_EXPIRED')


def main(args=None):
    rclpy.init(args=args)
    node = ExecutionGuard()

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

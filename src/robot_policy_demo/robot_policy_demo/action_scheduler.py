from collections import deque
from math import isfinite

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from robot_policy_demo.execution_permit import ExecutionPermit
from robot_policy_demo.protocol import observation_key, PERMIT_TOPIC, stamp_ns
from robot_policy_interfaces.msg import ActionChunk, ScheduledAction
from std_msgs.msg import Int64


class ActionScheduler(Node):
    def __init__(self):
        super().__init__('action_scheduler')
        self.execution_horizon = self.declare_parameter('execution_horizon', 10).value
        if not 1 <= self.execution_horizon <= ActionChunk.MAX_ACTIONS:
            raise ValueError(f'execution_horizon must be in [1, {ActionChunk.MAX_ACTIONS}]')
        frequency = self.declare_parameter('control_frequency', 20.0).value
        if not isfinite(frequency) or frequency <= 0:
            raise ValueError('control_frequency must be positive and finite')
        self.queue = deque()
        self.permit = ExecutionPermit()
        self.last_observation_id = 0
        self.publisher = self.create_publisher(ScheduledAction, '/policy/proposed_action', 10)
        self.create_subscription(ActionChunk, '/policy/action_chunk', self.on_chunk, 10)
        self.create_subscription(Int64, PERMIT_TOPIC, self.on_permit, 1)
        self.timer = self.create_timer(
            1.0 / frequency, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        self.permit_watchdog = self.create_timer(
            0.05, self.check_permit, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def clear(self, reason):
        if self.queue:
            self.get_logger().warning(
                f'CHUNK_DROPPED reason={reason} remaining={len(self.queue)} '
                f'chunk={self.queue[0].chunk_id}'
            )
            self.queue.clear()

    def check_permit(self):
        if self.permit.expire():
            self.clear('PERMIT_TIMEOUT')

    def on_permit(self, permit, info):
        self.check_permit()
        result = self.permit.receive(permit.data, info['source_timestamp'])
        if result == 'stopped':
            self.clear('GUARD_STOPPED')
        elif result == 'changed':
            self.clear('GENERATION_CHANGED')
            self.last_observation_id = 0

    def on_chunk(self, chunk):
        self.check_permit()
        if not self.permit.cutoff or chunk.observation_id <= self.permit.cutoff:
            self.get_logger().warning(
                f'CHUNK_DROPPED chunk={chunk.chunk_id} reason=NO_PERMIT_OR_BEFORE_RESET'
            )
            return
        if (not chunk.actions or not chunk.chunk_id
                or chunk.observation_id != stamp_ns(observation_key(chunk.header))
                or chunk.observation_id > self.get_clock().now().nanoseconds):
            self.get_logger().warning(f'CHUNK_DROPPED chunk={chunk.chunk_id} reason=INVALID')
            return
        if self.queue:
            self.get_logger().warning(f'CHUNK_DROPPED chunk={chunk.chunk_id} reason=BUSY')
            return
        if chunk.observation_id <= self.last_observation_id:
            self.get_logger().warning(f'CHUNK_DROPPED chunk={chunk.chunk_id} reason=DUPLICATE')
            return
        self.last_observation_id = chunk.observation_id
        selected = chunk.actions[:self.execution_horizon]
        self.get_logger().info(
            f'CHUNK_ACCEPTED chunk={chunk.chunk_id} observation={chunk.observation_id} '
            f'predicted={len(chunk.actions)} selected={len(selected)} '
            f'trimmed={len(chunk.actions) - len(selected)}'
        )
        for index, vector in enumerate(selected):
            action = ScheduledAction()
            action.header = chunk.header
            action.observation_id = chunk.observation_id
            action.chunk_id = chunk.chunk_id
            action.action_index = index
            action.action_count = len(selected)
            action.vector = vector
            self.queue.append(action)

    def tick(self):
        self.check_permit()
        if self.permit.cutoff and self.queue:
            action = self.queue.popleft()
            self.publisher.publish(action)
            self.get_logger().info(
                f'ACTION_PUBLISHED chunk={action.chunk_id} step={action.action_index} '
                f'remaining={len(self.queue)} published_ns={self.get_clock().now().nanoseconds}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = ActionScheduler()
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

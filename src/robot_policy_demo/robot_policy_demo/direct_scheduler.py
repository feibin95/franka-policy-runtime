"""Schedule the single-axis simulator by published step count, with one request in flight."""

from collections import deque
from math import isfinite
from time import time_ns

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from robot_policy_demo.protocol import observation_key, PLAN_TIMEOUT_NS, stamp_ns
from robot_policy_interfaces.msg import (
    DirectActionChunk, DirectPlanningObservation, ObservationRequest, ScheduledAction,
)
from std_msgs.msg import Empty
from std_srvs.srv import Trigger


class DirectScheduler(Node):
    def __init__(self):
        super().__init__('action_scheduler')
        self.mode = self.declare_parameter('trigger_mode', 'async').value
        self.horizon = self.declare_parameter('execution_horizon', 10).value
        self.watermark = self.declare_parameter('low_watermark', 5).value
        frequency = self.declare_parameter('control_frequency', 20.0).value
        request_hz = self.declare_parameter('inference_frequency', 2.0).value
        self.auto_start = self.declare_parameter('auto_start', True).value
        if self.mode not in ('sync', 'async', 'fixed_rate'):
            raise ValueError('trigger_mode must be sync, async or fixed_rate')
        if not 1 <= self.horizon <= DirectActionChunk.MAX_ACTIONS or self.watermark < 0:
            raise ValueError('invalid execution_horizon or low_watermark')
        if not all(isfinite(hz) and hz > 0 for hz in (frequency, request_hz)):
            raise ValueError('frequencies must be positive and finite')

        self.requests = self.create_publisher(ObservationRequest, '/robot/observation_request', 10)
        self.commands = self.create_publisher(ScheduledAction, '/robot/command', 10)
        self.create_subscription(
            DirectPlanningObservation, '/robot/planning_observation', self.on_observation, 10)
        self.create_subscription(DirectActionChunk, '/policy/action_chunk', self.on_chunk, 10)
        self.create_subscription(Empty, '/policy/heartbeat', self.on_heartbeat, 1)
        self.create_service(Trigger, '/scheduler/start', self.start)
        self.create_service(Trigger, '/scheduler/reset', self.start)
        self.create_service(Trigger, '/scheduler/stop', self.stop)
        self.policy_seen = False
        self.epoch = 0
        self.running = False
        self.queue = deque()
        self.clear_motion()
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / frequency, self.tick, clock=steady)
        if self.mode == 'fixed_rate':
            self.create_timer(1.0 / request_hz, self.request_observation, clock=steady)

    def clear_motion(self):
        self.queue.clear()
        self.request_id = 0
        self.pending_stamp = None
        self.pending = False
        self.sent = 0

    def on_heartbeat(self, _message):
        self.policy_seen = True

    def ready(self):
        return (self.policy_seen and self.requests.get_subscription_count() > 0
                and self.commands.get_subscription_count() > 0
                and self.count_publishers('/policy/action_chunk') > 0)

    def begin(self):
        self.clear_motion()
        self.epoch = max(time_ns(), self.epoch + 1)
        self.running = True
        self.auto_start = False
        self.request_observation()

    def start(self, _request, response):
        if not self.ready():
            response.message = 'Waiting for Robot and Policy'
            return response
        self.begin()
        response.success = True
        response.message = f'Started epoch {self.epoch}'
        return response

    def halt(self, reason):
        self.running = False
        self.auto_start = False
        self.requests.publish(ObservationRequest(execution_epoch=self.epoch, request_id=0))
        self.clear_motion()
        self.get_logger().warning(f'SCHEDULER_STOPPED reason={reason}')

    def stop(self, _request, response):
        self.halt('MANUAL')
        response.success = True
        response.message = 'Stopped'
        return response

    def request_observation(self):
        if not self.running or self.pending:
            return
        # Even a fast fixed-rate trigger must let each new window start.
        if self.queue and self.queue[0].action_index == 0:
            return
        self.request_id += 1
        self.pending = True
        self.requests.publish(ObservationRequest(
            execution_epoch=self.epoch, request_id=self.request_id,
        ))
        self.get_logger().info(
            f'REQUEST id={self.request_id} sent={self.sent} remaining={len(self.queue)}'
        )

    def on_observation(self, observation):
        if (self.pending and observation.execution_epoch == self.epoch
                and observation.request_id == self.request_id):
            self.pending_stamp = stamp_ns(observation_key(observation.header))

    def on_chunk(self, chunk):
        if (not self.running or not self.pending or chunk.execution_epoch != self.epoch
                or chunk.request_id != self.request_id):
            return
        if self.expired(chunk):
            self.halt('PLAN_EXPIRED')
            return
        if (not chunk.actions or not chunk.chunk_id
                or chunk.observation_id != stamp_ns(observation_key(chunk.header))):
            self.halt('INVALID_RESULT')
            return
        self.pending_stamp = None
        self.pending = False
        cancelled = len(self.queue)
        self.queue.clear()
        # Commands already published stay ahead of the new window in the same FIFO.
        skip = self.sent - chunk.observed_count
        if not 0 <= skip < len(chunk.actions):
            self.get_logger().warning('Prediction has no aligned window, requesting a fresh frame')
            self.request_observation()
            return
        selected = chunk.actions[skip:skip + self.horizon]
        for index, vector in enumerate(selected):
            self.queue.append(ScheduledAction(
                header=chunk.header, observation_id=chunk.observation_id, chunk_id=chunk.chunk_id,
                execution_epoch=self.epoch, request_id=chunk.request_id, source_index=skip + index,
                action_index=index, action_count=len(selected), vector=vector,
            ))
        self.get_logger().info(
            f'SWITCH request={chunk.request_id} skipped={skip} cancelled={cancelled} '
            f'selected={len(selected)} sent={self.sent}'
        )

    def expired(self, action):
        age = self.get_clock().now().nanoseconds - action.observation_id
        return not 0 <= age < PLAN_TIMEOUT_NS

    def tick(self):
        if not self.running:
            if self.auto_start and self.ready():
                self.begin()
            return
        if self.pending_stamp is not None:
            age = self.get_clock().now().nanoseconds - self.pending_stamp
            if not 0 <= age < PLAN_TIMEOUT_NS:
                self.halt('PLAN_EXPIRED')
                return
        if not self.queue:
            return
        action = self.queue.popleft()
        if self.expired(action):
            self.halt('PLAN_EXPIRED')
            return
        self.commands.publish(action)
        self.sent += 1
        remaining = len(self.queue)
        if ((self.mode == 'sync' and remaining == 0)
                or (self.mode == 'async' and remaining <= self.watermark)):
            self.request_observation()
        self.get_logger().debug(
            f'SENT chunk={action.chunk_id} step={action.action_index + 1}/{action.action_count} '
            f'source_step={action.source_index + 1} remaining={len(self.queue)} '
            f'published_ns={self.get_clock().now().nanoseconds}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = DirectScheduler()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

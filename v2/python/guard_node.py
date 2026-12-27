#!/usr/bin/env python3
"""Fail-closed action guard with explicit generation resets."""
import argparse
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from robot_vla_interfaces.msg import Observation, ActionChunk
from std_msgs.msg import Empty, Int64
from std_srvs.srv import Trigger


def key(source):
    return (source.generation, source.observation_id,
            source.captured_at.sec, source.captured_at.nanosec)


def age(source):
    return time.time() - (source.captured_at.sec + source.captured_at.nanosec / 1e9)


class Guard(Node):
    def __init__(self, response_timeout=2.5, max_age=3.5, heartbeat_timeout=0.8):
        super().__init__('v2_guard')
        self.response_timeout = response_timeout
        self.max_age = max_age
        self.heartbeat_timeout = heartbeat_timeout
        self.generation = 0
        self.running = False
        self.heartbeat_at = None
        self.last_heartbeat_stamp_ns = 0
        self.latest = None
        self.pending = {}
        self.early = {}
        self.finished = set()
        self.command = self.create_publisher(ActionChunk, '/v2/command', 10)
        self.permit = self.create_publisher(Int64, '/v2/permit', 10)
        self.create_subscription(Observation, '/v2/observation', self.on_observation, 10)
        self.create_subscription(ActionChunk, '/v2/proposed', self.on_proposal, 10)
        self.create_subscription(Empty, '/v2/heartbeat', self.on_heartbeat, 10)
        self.create_service(Trigger, '/v2/reset', self.on_reset)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.2, self.refresh, clock=steady)
        self.create_timer(0.05, self.watchdog, clock=steady)
        self.get_logger().info('GUARD_STATE state=STOPPED reason=STARTUP')

    def publish_permit(self):
        self.permit.publish(Int64(data=self.generation if self.running else 0))

    def stop(self, reason):
        if self.running:
            self.running = False
            self.pending.clear()
            self.early.clear()
            self.publish_permit()
            self.get_logger().warning(f'GUARD_STATE state=STOPPED reason={reason}')

    def check_heartbeat(self, now):
        if self.heartbeat_at is None or now - self.heartbeat_at >= self.heartbeat_timeout:
            self.stop('HEARTBEAT_TIMEOUT')
            return False
        return True

    def on_heartbeat(self, _msg, info):
        now = time.monotonic()
        self.check_heartbeat(now)
        sent_ns = info.get('source_timestamp', 0)
        age_s = (time.time_ns() - sent_ns) / 1e9
        if sent_ns <= self.last_heartbeat_stamp_ns or not 0 <= age_s < self.heartbeat_timeout:
            return
        self.last_heartbeat_stamp_ns = sent_ns
        self.heartbeat_at = now - age_s

    def invalid_source(self, source, age_s):
        stamp = source.captured_at
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        return (not 0 <= age_s <= self.max_age or stamp.nanosec >= 1_000_000_000
                or stamp_ns <= self.generation)

    def on_reset(self, _request, response):
        if not self.check_heartbeat(time.monotonic()):
            response.success = False
            response.message = 'Policy heartbeat unavailable'
            return response
        self.generation = max(time.time_ns(), self.generation + 1)
        self.latest = None
        self.pending.clear()
        self.early.clear()
        self.finished.clear()
        self.running = True
        self.publish_permit()
        response.success = True
        response.message = f'RUNNING generation={self.generation}'
        self.get_logger().info(f'GUARD_STATE state=RUNNING reason=RESET generation={self.generation}')
        return response

    def refresh(self):
        self.check_heartbeat(time.monotonic())
        self.publish_permit()

    def on_observation(self, msg):
        if not self.running or not self.check_heartbeat(time.monotonic()):
            return
        k = key(msg.source)
        if k[0] != self.generation or (self.latest is not None and k[1] <= self.latest[1]):
            return
        a = age(msg.source)
        if self.invalid_source(msg.source, a):
            self.get_logger().warning(f'OBSERVATION_REJECTED reason=INVALID_OR_EXPIRED key={k} age_s={a:.3f}')
            return
        now = time.monotonic()
        # Only the newest observation in this generation can authorize motion.
        self.latest = k
        self.pending.clear()
        self.finished.clear()
        self.early = {other: proposal for other, proposal in self.early.items()
                      if other == k or other[1] > k[1]}
        self.pending[k] = now
        early = self.early.pop(k, None)
        if early is not None and now - early[0] <= self.response_timeout:
            self.on_proposal(early[1])

    def on_proposal(self, msg):
        k = key(msg.source)
        if k[0] != self.generation:
            self.get_logger().warning(f'ACTION_REJECTED reason=OLD_OR_UNKNOWN_GENERATION key={k} current_generation={self.generation}')
            return
        if not self.running or not self.check_heartbeat(time.monotonic()):
            self.get_logger().warning(f'ACTION_REJECTED reason=STOPPED key={k}')
            return
        if self.latest is not None and k != self.latest and k[1] <= self.latest[1]:
            self.get_logger().warning(f'ACTION_REJECTED reason=SUPERSEDED key={k}')
            return
        if k in self.finished:
            self.get_logger().warning(f'ACTION_REJECTED reason=ALREADY_FINISHED key={k}')
            return
        a = age(msg.source)
        if self.invalid_source(msg.source, a):
            self.get_logger().warning(f'ACTION_REJECTED reason=INVALID_OR_EXPIRED key={k} age_s={a:.3f}')
            self.stop('ACTION_EXPIRED')
            return
        if not msg.actions or any(not math.isfinite(x) for action in msg.actions for x in action.values):
            self.get_logger().warning(f'ACTION_REJECTED reason=INVALID_VALUES key={k}')
            self.stop('INVALID_VALUES')
            return
        now = time.monotonic()
        started = self.pending.get(k)
        if started is None:
            self.early.setdefault(k, (now, msg))
            return
        elapsed = now - started
        if elapsed >= self.response_timeout:
            self.get_logger().warning(f'RESPONSE_TIMEOUT key={k} elapsed_s={elapsed:.3f}')
            self.stop('RESPONSE_TIMEOUT')
            return
        del self.pending[k]
        self.finished.add(k)
        self.command.publish(msg)
        self.get_logger().info(f'ACTION_FORWARDED key={k} elapsed_s={elapsed:.3f} age_s={a:.3f} count={len(msg.actions)}')

    def watchdog(self):
        now = time.monotonic()
        if not self.check_heartbeat(now) or not self.running:
            return
        for k, started in list(self.pending.items()):
            if now - started >= self.response_timeout:
                self.get_logger().warning(f'RESPONSE_TIMEOUT key={k} elapsed_s={now-started:.3f}')
                self.stop('RESPONSE_TIMEOUT')
                return
        self.early = {k: item for k, item in self.early.items()
                      if now - item[0] < self.response_timeout}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--response-timeout', type=float, default=2.5)
    parser.add_argument('--max-age', type=float, default=3.5)
    parser.add_argument('--heartbeat-timeout', type=float, default=0.8)
    args = parser.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in (args.response_timeout, args.max_age, args.heartbeat_timeout)):
        parser.error('timeouts must be finite and positive')
    # Finish node cleanup while ROS publishers still have a live context.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Guard(args.response_timeout, args.max_age, args.heartbeat_timeout)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop('SHUTDOWN')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

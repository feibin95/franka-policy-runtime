#!/usr/bin/env python3
"""ROS policy bridge: the model worker never blocks the ROS heartbeat."""
import argparse
from collections import OrderedDict
import queue
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from robot_vla_interfaces.msg import Observation, ActionChunk, Action7
from std_msgs.msg import Empty, Int64

from runtime_ipc import Worker


class Policy(Node):
    def __init__(self, delay_first=0.0):
        super().__init__('v2_policy')
        self.delay_first = delay_first
        self.jobs = queue.Queue()
        self.stopping = threading.Event()
        self.worker = None
        self.ready = threading.Event()
        self.waiting = OrderedDict()
        self.permit = 0
        self.seen = set()
        self.proposals = self.create_publisher(ActionChunk, '/v2/proposed', 10)
        self.heartbeat = self.create_publisher(Empty, '/v2/heartbeat', 10)
        self.create_subscription(Observation, '/v2/observation', self.on_observation, 10)
        self.create_subscription(Int64, '/v2/permit', self.on_permit, 10)
        self.create_timer(0.2, self.publish_heartbeat)
        self.thread = threading.Thread(target=self.run_worker, daemon=True)
        self.thread.start()

    def publish_heartbeat(self):
        worker = self.worker
        if self.ready.is_set() and worker is not None and worker.process.poll() is None:
            self.heartbeat.publish(Empty())

    def on_permit(self, msg):
        if msg.data != self.permit:
            self.permit = msg.data
            self.seen.clear()
        now = time.monotonic()
        for k, (received, observation) in list(self.waiting.items()):
            if now - received > 3.5 or (self.permit and k[0] < self.permit):
                del self.waiting[k]
            elif self.permit and k[0] == self.permit:
                del self.waiting[k]
                self.enqueue(k, observation)

    def enqueue(self, k, msg):
        if k not in self.seen:
            self.seen.add(k)
            self.jobs.put(msg)

    def on_observation(self, msg):
        k = (msg.source.generation, msg.source.observation_id,
             msg.source.captured_at.sec, msg.source.captured_at.nanosec)
        if self.permit and k[0] == self.permit:
            self.enqueue(k, msg)
        elif k[0] and (not self.permit or k[0] > self.permit):
            # Permit and observation are separate topics and may arrive in either order.
            self.waiting[k] = (time.monotonic(), msg)
            while len(self.waiting) > 32:
                self.waiting.popitem(last=False)

    def run_worker(self):
        worker = None
        first = True
        try:
            worker = Worker('policy')
            self.worker = worker
            self.ready.set()
            self.get_logger().info('POLICY_WORKER_READY')
            while not self.stopping.is_set():
                try:
                    msg = self.jobs.get(timeout=0.1)
                except queue.Empty:
                    continue
                # Discard queued work from a previous permit; in-flight work is
                # still published so the guard can explicitly reject it.
                if msg.source.generation != self.permit:
                    continue
                if first:
                    first = False
                    if self.stopping.wait(self.delay_first):
                        break
                start = time.monotonic()
                try:
                    result = worker.call({'op': 'predict', 'scene': bytes(msg.scene_camera.data),
                                          'wrist': bytes(msg.wrist_camera.data),
                                          'state': list(msg.robot_state), 'task': msg.task})
                    actions = [Action7(values=[float(v) for v in values], check_fields=True)
                               for values in result['actions']]
                    chunk = ActionChunk(source=msg.source, actions=actions, check_fields=True)
                    if self.stopping.is_set():
                        break
                    self.proposals.publish(chunk)
                    self.get_logger().info(
                        f'POLICY_RESULT generation={msg.source.generation} id={msg.source.observation_id} '
                        f'inference_s={result["inference_s"]:.3f} elapsed_s={time.monotonic()-start:.3f}')
                except Exception as exc:
                    self.get_logger().error(f'POLICY_WORKER_ERROR {exc}')
        except Exception as exc:
            self.get_logger().error(f'POLICY_WORKER_UNAVAILABLE {exc}')
        finally:
            self.ready.clear()
            if worker is not None and hasattr(worker, 'close'):
                worker.close()

    def shutdown_worker(self):
        self.stopping.set()
        self.thread.join(timeout=1.0)
        worker = self.worker
        if self.thread.is_alive() and worker is not None and worker.process.poll() is None:
            worker.process.terminate()
            self.thread.join(timeout=2.0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--delay-first', type=float, default=0.0)
    args = parser.parse_args()
    if args.delay_first < 0:
        parser.error('--delay-first must be nonnegative')
    # Finish node cleanup while ROS publishers still have a live context.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Policy(args.delay_first)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown_worker()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

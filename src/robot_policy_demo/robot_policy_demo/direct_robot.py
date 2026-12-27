"""Single-axis robot for the direct request/feedback protocol."""
from math import isclose, isfinite
from time import monotonic_ns

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from robot_policy_demo.protocol import observation_key, PLAN_TIMEOUT_NS, PlanningRound, stamp_ns
from robot_policy_interfaces.msg import (
    DirectExecutionFeedback, DirectPlanningObservation, ObservationRequest, ScheduledAction,
)


class DirectRobot(Node):
    def __init__(self):
        super().__init__('sim_robot')
        self.x = 0.0
        self.total_executed_count = 0
        self.execution_epoch = None
        self.last_request_id = None
        self.stopped = False
        self.pending_request = None
        self.frames = {}
        self.current_round = None
        self.current_request_id = None
        self.current_observed_count = 0
        self.observation_mode = self.declare_parameter('observation_mode', 'completion').value
        frequency = self.declare_parameter('observation_frequency', 2.0).value
        if self.observation_mode not in ('periodic', 'completion'):
            raise ValueError('observation_mode must be periodic or completion')
        if not isfinite(frequency) or frequency <= 0:
            raise ValueError('observation_frequency must be positive and finite')
        self.observation_pub = self.create_publisher(PointStamped, '/robot/observation', 10)
        self.planning_pub = self.create_publisher(
            DirectPlanningObservation, '/robot/planning_observation', 10)
        self.feedback_pub = self.create_publisher(
            DirectExecutionFeedback, '/robot/execution_feedback', 10)
        self.request_sub = self.create_subscription(
            ObservationRequest, '/robot/observation_request', self.on_request, 10)
        self.command_sub = self.create_subscription(
            ScheduledAction, '/robot/command', self.on_command, 10)
        if self.observation_mode == 'periodic':
            self.timer = self.create_timer(1.0 / frequency, self.publish_observation)

    def on_request(self, request):
        if self.execution_epoch is None:
            self.execution_epoch = request.execution_epoch
        elif request.execution_epoch != self.execution_epoch:
            if request.execution_epoch <= self.execution_epoch:
                return
            self.execution_epoch = request.execution_epoch
            self.last_request_id = None
            self.stopped = False
            self.total_executed_count = 0
            self.pending_request = None
            self.frames.clear()
            self.current_round = None
            self.current_request_id = None
        if request.request_id == 0:
            self.stopped = True
            self.pending_request = None
            self.frames.clear()
            self.current_round = None
            self.current_request_id = None
            return
        if self.stopped or (self.last_request_id is not None and
                            request.request_id <= self.last_request_id):
            self.get_logger().warning('REQUEST_REJECTED reason=STOPPED_OR_DUPLICATE')
            return
        self.last_request_id = request.request_id
        self.pending_request = request
        if self.observation_mode == 'completion':
            self.publish_observation()

    def publish_observation(self):
        raw = PointStamped()
        raw.header.stamp = self.get_clock().now().to_msg()
        raw.header.frame_id = 'world'
        raw.point.x = self.x
        captured_ns = monotonic_ns()
        self.observation_pub.publish(raw)
        request = self.pending_request
        if request is None:
            return
        self.pending_request = None
        observation = DirectPlanningObservation()
        observation.header = raw.header
        observation.position = self.x
        observation.execution_epoch = request.execution_epoch
        observation.request_id = request.request_id
        observation.total_executed_count = self.total_executed_count
        observation.captured_monotonic_ns = captured_ns
        # A later request can arrive before an earlier command on the other topic.
        # Keep its reference frame until the corresponding window starts or expires.
        now = self.get_clock().now().nanoseconds
        self.frames = {
            key: frame for key, frame in self.frames.items()
            if now - stamp_ns(observation_key(frame.header)) < PLAN_TIMEOUT_NS
        }
        self.frames[request.request_id] = observation
        self.planning_pub.publish(observation)

    def on_command(self, command):
        if self.stopped or command.execution_epoch != self.execution_epoch:
            return
        age = self.get_clock().now().nanoseconds - command.observation_id
        if not 0 <= age < PLAN_TIMEOUT_NS:
            return
        if not all(isfinite(v) for v in (command.vector.x, command.vector.y, command.vector.z)):
            return
        current = self.current_round
        is_current = (current is not None and command.request_id == self.current_request_id
                      and observation_key(command.header) == current.key)
        if is_current:
            if command.source_index != self.total_executed_count - self.current_observed_count:
                return
            if not current.accept(command):
                return
        else:
            observation = self.frames.get(command.request_id)
            if (observation is None or
                    observation_key(command.header) != observation_key(observation.header) or
                    command.source_index + observation.total_executed_count !=
                    self.total_executed_count):
                return
            candidate = PlanningRound(observation_key(observation.header))
            if not candidate.accept(command):
                return
            self.frames = {key: frame for key, frame in self.frames.items()
                           if key > command.request_id}
            self.current_round = candidate
            self.current_request_id = command.request_id
            self.current_observed_count = observation.total_executed_count
        self.x += command.vector.x
        if isclose(self.x, 10.0, rel_tol=0.0, abs_tol=1e-12):
            self.x = 10.0
        self.total_executed_count += 1
        feedback = DirectExecutionFeedback()
        feedback.execution_epoch = command.execution_epoch
        feedback.observation_id = command.observation_id
        feedback.chunk_id = command.chunk_id
        feedback.request_id = command.request_id
        feedback.total_executed_count = self.total_executed_count
        feedback.executed_monotonic_ns = monotonic_ns()
        feedback.executed_count = self.current_round.next_index
        feedback.action_count = command.action_count
        feedback.source_index = command.source_index
        feedback.position = self.x
        feedback.timestamp = self.get_clock().now().to_msg()
        self.feedback_pub.publish(feedback)


def main(args=None):
    rclpy.init(args=args)
    node = DirectRobot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

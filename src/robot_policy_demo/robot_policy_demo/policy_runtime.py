"""ROS 2 boundary of System 1, shared by the active demo and legacy launchers."""

from math import isfinite
from time import monotonic, monotonic_ns

from geometry_msgs.msg import PointStamped, Vector3
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.task import Future
from robot_policy_demo.goal_monitor import GoalMonitor
from robot_policy_demo.inference_worker import InferenceWorker, PolicyRuntimeCore
from robot_policy_demo.node_runner import run_node
from robot_policy_demo.policy_adapter import axis_deltas, axis_observation, load_axis_policy
from robot_policy_demo.protocol import observation_key, PLAN_TIMEOUT_NS, stamp_ns
from robot_policy_interfaces.action import MoveTo
from robot_policy_interfaces.msg import (
    ActionChunk, DirectActionChunk, DirectPlanningObservation, ExecutionFeedback,
    PlanningObservation, TimedTrajectory,
)
from robot_policy_interfaces.srv import SetMotion
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger


class PolicyRuntime(PolicyRuntimeCore, Node):
    """Run a replaceable predictor and scheduler, and report results to System 2."""

    def __init__(self, adapter=None, scheduler=None, *, legacy_launcher=False):
        super().__init__('policy_adapter' if legacy_launcher else 'policy_runtime')
        self.task_mode = self.declare_parameter('task_mode', False).value
        self.target_x = None if self.task_mode else 10.0
        self.execution_epoch = 0
        self.chunk_size = self.declare_parameter('chunk_size', 50).value
        if not 1 <= self.chunk_size <= ActionChunk.MAX_ACTIONS:
            raise ValueError(f'chunk_size must be in [1, {ActionChunk.MAX_ACTIONS}]')
        policy_path = self.declare_parameter('policy_path', '').value
        device = self.declare_parameter('device', 'cpu').value
        integrated = self.declare_parameter('integrated_mode', not legacy_launcher).value
        integrated = integrated or self.task_mode
        self.scheduler = None
        if integrated:
            self.scheduler = scheduler if scheduler is not None else self.make_scheduler()
            if adapter is None:
                adapter = load_axis_policy(
                    policy_path, self.chunk_size, device, self.scheduler.period)
                config = adapter.policy.config
                self.get_logger().info(
                    f'LeRobot {config.type} | {device} | PolicyRunner | System 0 feedback | '
                    f'{config.pretrained_path}')
            self.worker = InferenceWorker(adapter, predict=adapter.predict)
        else:
            from robot_policy_demo.legacy_policy import LegacyPolicy

            self.worker = InferenceWorker(adapter or LegacyPolicy(self.chunk_size))
        self.first_response_delay_s = self.declare_parameter(
            'first_response_delay_s', 0.0
        ).value
        if not isfinite(self.first_response_delay_s) or self.first_response_delay_s < 0:
            raise ValueError('first_response_delay_s must be finite and non-negative')
        self.delay_on_observation = self.declare_parameter('delay_on_observation', 1).value
        if self.delay_on_observation < 1:
            raise ValueError('delay_on_observation must be at least 1')
        legacy = self.declare_parameter('direct_mode', False).value and not integrated
        self.chunk_type = DirectActionChunk if legacy else ActionChunk
        self.inference_delay_ms = self.declare_parameter('inference_delay_ms', 0).value
        if self.inference_delay_ms < 0:
            raise ValueError('inference_delay_ms must be non-negative')
        self.observation_count = 0
        self.pending_inferences = []
        self.inference_timer = self.create_timer(
            0.01, self.finish_inferences, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        self.action_pub = self.create_publisher(
            self.chunk_type, '/policy/action_chunk', 10
        )
        if integrated:
            self.first_tick = None
            self.early_feedback = None
            self.feedback = self.create_subscription(
                ExecutionFeedback, '/robot/execution_feedback', self.on_feedback, 256)
            self.trajectory_pub = self.create_publisher(TimedTrajectory, '/policy/trajectory', 10)
            # These two streams and /policy/action_chunk are diagnostic taps only.
            self.planning_pub = self.create_publisher(
                PlanningObservation, '/robot/planning_observation', 10)
            self.raw_pub = self.create_publisher(PointStamped, '/robot/observation', 10)
        else:
            observation_type = DirectPlanningObservation if legacy else PointStamped
            self.create_subscription(
                observation_type, '/robot/planning_observation', self.on_observation, 10)
        self.heartbeat_pub = self.create_publisher(Empty, '/policy/heartbeat', 1)
        if self.task_mode:
            self.motion_client = self.create_client(SetMotion, '/scheduler/set_motion')
            self.motion_future = None
            self.action_server = None
            self.active_goal = None
            self.fault_sub = self.create_subscription(String, '/robot/fault', self.on_fault, 10)
            self.stop_client = self.create_client(Trigger, '/scheduler/stop')
            # Keep the client's response and the heartbeat runnable while the
            # service awaits the Robot control thread's acknowledgement.
            self.stop_group = MutuallyExclusiveCallbackGroup()
            self.create_service(Trigger, '/policy/stop', self.stop, callback_group=self.stop_group)
            self.stop_future = None
        self.heartbeat_timer = self.create_timer(
            0.2, self.publish_heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        self.get_logger().info('Policy Runtime 已启动，等待反馈' if integrated else '等待观测')

    def destroy_node(self):
        """Join the prediction thread before disposing of ROS handles."""
        if self.task_mode and self.action_server is not None:
            self.action_server.destroy()
        self.worker.shutdown()
        return super().destroy_node()

    def make_scheduler(self):
        """Use a fixed execution window with a measured inference budget."""
        from robot_policy_demo.trajectory_scheduler import TrajectoryScheduler

        horizon = self.declare_parameter('execution_horizon', 10).value
        if horizon > self.chunk_size:
            raise ValueError('execution_horizon exceeds the prediction size')
        frequency = self.declare_parameter('control_frequency', 20.0).value
        return TrajectoryScheduler(horizon, frequency)

    def publish_heartbeat(self):
        self.heartbeat_pub.publish(Empty())
        if not self.task_mode:
            return
        # Advertise only when the control command, trajectory and feedback can be delivered.
        if (self.action_server is None and self.feedback.get_publisher_count()
                and self.fault_sub.get_publisher_count() and self.stop_client.service_is_ready()
                and self.motion_client.service_is_ready()
                and self.trajectory_pub.get_subscription_count()):
            self.action_server = ActionServer(
                self, MoveTo, '/policy/move_to', self.execute_goal,
                goal_callback=self.check_goal, handle_accepted_callback=self.accept_goal,
                cancel_callback=self.cancel_goal)
        if self.stop_future is not None:
            if not self.stop_future.done() and monotonic() >= self.stop_deadline:
                self.stop_future.cancel()
        elif self.active_goal is not None:
            reason = self.monitor.fault(monotonic())
            if reason:
                self.request_stop(reason)

    def check_goal(self, goal):
        """Admit just one absolute target on the simulated axis."""
        if self.active_goal is not None or self.stop_future is not None:
            return GoalResponse.REJECT
        if not 0.0 <= goal.position_m <= 10.0:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def accept_goal(self, handle):
        """Reserve the axis before scheduling the asynchronous execute callback."""
        self.active_goal = handle
        self.goal_done = Future()
        self.latest_report = None
        self.execution_epoch = bytes(handle.goal_id.uuid).hex()
        self.get_logger().info(
            f'MoveTo accepted goal_id={self.execution_epoch} target_m={handle.request.position_m}')
        handle.execute()
        self.switch_motion(handle.request.position_m)

    def switch_motion(self, target):
        """Start a plan or clear it and hold at the next control boundary."""
        self.clear_planning()
        self.first_tick = None
        self.target_x = target
        self.monitor = GoalMonitor(target, monotonic())
        self.motion_future = self.motion_client.call_async(
            SetMotion.Request(active=target is not None))
        self.motion_future.add_done_callback(self.on_motion)

    async def execute_goal(self, handle):
        """Yield to feedback, heartbeat and cancellation while the axis moves."""
        await self.goal_done
        if self.stop_future is None:
            handle.succeed()
            holding, reason = True, ''
        else:
            reply = await self.stop_reply()
            holding, reason = reply.success, self.stop_reason
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        report = self.latest_report
        self.active_goal = None
        return MoveTo.Result(holding=holding, reason=reason, has_position=report is not None,
                             actual_position=report.position if report is not None else 0.0)

    def cancel_goal(self, handle):
        """Accept cancellation only for the current, unfinished move."""
        if handle is not self.active_goal or self.goal_done.done():
            return CancelResponse.REJECT
        self.request_stop('目标已取消')
        return CancelResponse.ACCEPT

    def on_fault(self, message):
        """Turn a lower-level alarm into a failure of the active goal."""
        self.request_stop(f'Robot 报警：{message.data}')

    def request_stop(self, reason):
        """Latch abort and share one control-thread acknowledgement."""
        if self.stop_future is None:
            self.clear_planning()
            self.target_x = None
            self.stop_reason = reason
            self.stop_deadline = monotonic() + 1.0
            self.stop_future = self.stop_client.call_async(Trigger.Request())
            if self.active_goal is not None and not self.goal_done.done():
                self.goal_done.set_result(None)

    async def stop_reply(self):
        """Bound the wait for System 0, including a lost service reply."""
        try:
            reply = await self.stop_future
        except Exception as exc:
            return Trigger.Response(message=str(exc))
        return reply or Trigger.Response(message='等待执行端保持确认超时')

    async def stop(self, _request, _response):
        """Fallback for a caller with no usable Action goal handle."""
        self.request_stop('上层请求中止')
        return await self.stop_reply()

    def on_motion(self, future):
        """Admit only frames captured after the execution loop cleared its old plan."""
        if future is not self.motion_future or self.stop_future is not None:
            return
        self.motion_future = None
        if future.cancelled() or future.exception() is not None or not future.result().first_tick:
            self.request_stop('执行端未确认切换')
            return
        self.first_tick = future.result().first_tick
        if self.early_feedback is not None:
            report, self.early_feedback = self.early_feedback, None
            self.on_feedback(report)

    def clear_planning(self):
        """Discard any buffered ROS sample along with the active prediction."""
        super().clear_planning()
        self.early_feedback = None

    def on_feedback(self, report):
        """Monitor real execution and drive the trajectory window from the same sample."""
        if self.task_mode:
            if self.active_goal is None or self.goal_done.done():
                return
            if self.first_tick is None:
                # Feedback may arrive before the SetMotion reply.
                if (self.early_feedback is None
                        or report.control_tick > self.early_feedback.control_tick):
                    self.early_feedback = report
                return
            if report.control_tick < self.first_tick:
                return
            holding = self.target_x is None
            if report.motion_start_tick != (0 if holding else self.first_tick):
                return
            if self.latest_report and report.control_tick <= self.latest_report.control_tick:
                return
            if not isfinite(report.position) or not isfinite(report.velocity):
                self.request_stop('执行端位置或速度无效')
                return
            self.latest_report = report
            self.monitor.observe(report, monotonic())
            if holding:
                target = self.active_goal.request.position_m
                if (abs(report.position - target) > GoalMonitor.POSITION_TOLERANCE
                        or abs(report.velocity) > GoalMonitor.VELOCITY_TOLERANCE):
                    self.request_stop('进入保持时超出到位容差')
                else:
                    self.goal_done.set_result(None)
                return
            self.active_goal.publish_feedback(MoveTo.Feedback(
                control_tick=report.control_tick, position=report.position,
                velocity=report.velocity))
            if self.monitor.settled:
                self.switch_motion(None)
                return
        else:
            # Standalone demo: /scheduler/start, reset and stop are local to the executor.
            if self.scheduler.latest and report.control_tick <= self.scheduler.latest.control_tick:
                return
            if report.motion_start_tick != self.first_tick:
                self.clear_planning()
                self.first_tick = report.motion_start_tick
            if not self.first_tick:
                return

        if self.scheduler.observe(report):
            raw = PointStamped()
            raw.header.stamp = report.timestamp
            raw.header.frame_id = 'world'
            raw.point.x = report.position
            self.raw_pub.publish(raw)
            frame = PlanningObservation(
                header=raw.header, request_id=report.control_tick, position=report.position,
                total_executed_count=report.total_executed_count,
                captured_monotonic_ns=report.executed_monotonic_ns)
            self.planning_pub.publish(frame)
            self.on_observation(frame)
        else:
            self.dispatch()

    def dispatch(self):
        """Send only future absolute targets, never the prediction or task ID."""
        source = self.scheduler.pending
        if source is None or self.scheduler.candidate is None:
            return
        stamp = source.timestamp
        observed_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if not 0 <= self.get_clock().now().nanoseconds - observed_ns < PLAN_TIMEOUT_NS:
            self.scheduler.clear_pending()
            return
        window = self.scheduler.next_window()
        if window is not None:
            times, positions, skip = window
            self.trajectory_pub.publish(TimedTrajectory(
                times=times, positions=positions, request_id=source.control_tick,
                observation_id=observed_ns, chunk_id=observed_ns, source_offset=skip,
                expected_count=self.scheduler.latest.total_executed_count))

    def on_observation(self, observation):
        self.observation_count += 1
        start_ns = monotonic_ns()
        delay = self.inference_delay_ms / 1000.0
        if self.first_response_delay_s > 0 and self.observation_count == self.delay_on_observation:
            delay += self.first_response_delay_s
        if self.scheduler is not None:
            batch = axis_observation(observation, self.target_x)
        else:
            position = (observation.point.x if isinstance(observation, PointStamped)
                        else observation.position)
            batch = {'observation.state': [position],
                     'observation.environment_state': [self.target_x]}
        job = (start_ns, observation, self.target_x, self.execution_epoch)
        generation = (self.execution_epoch, self.first_tick if self.scheduler else None)
        self.submit_inference(batch, job, generation=generation, delay_s=delay)

    def finish_inferences(self):
        """Convert policy exceptions to a latched stop for ROS task execution."""
        try:
            super().finish_inferences()
        except Exception as exc:
            if not self.task_mode:
                raise
            self.request_stop(f'策略推理失败：{exc}')

    def publish_action(self, inference_start_ns, observation, target, epoch, result):
        if self.task_mode and (self.target_x is None or epoch != self.execution_epoch):
            return
        if self.scheduler is not None:
            source = self.scheduler.pending
            if source is None or source.control_tick != observation.request_id:
                return
            deltas = axis_deltas(result.canonical_actions.unsqueeze(0), self.chunk_size)
        else:
            deltas = axis_deltas(result, self.chunk_size)
        raw = isinstance(observation, PointStamped)
        start = observation.point.x if raw else observation.position
        actions = [Vector3(x=dx) for dx in deltas]

        chunk = self.chunk_type()
        chunk.header = observation.header
        chunk.observation_id = stamp_ns(observation_key(observation.header))
        chunk.chunk_id = chunk.observation_id
        chunk.generated_at = self.get_clock().now().to_msg()
        chunk.actions = actions
        if not raw:
            if isinstance(chunk, DirectActionChunk):
                chunk.execution_epoch = observation.execution_epoch
            chunk.request_id = observation.request_id
            chunk.observed_count = observation.total_executed_count
            chunk.captured_monotonic_ns = observation.captured_monotonic_ns
            chunk.inference_start_ns = inference_start_ns
            chunk.inference_end_ns = monotonic_ns()
            chunk.observed_position = observation.position
        self.action_pub.publish(chunk)
        if self.scheduler is not None:
            elapsed_s = (chunk.inference_end_ns - inference_start_ns) / 1e9
            self.scheduler.submit(observation.request_id, deltas, elapsed_s)
            self.dispatch()

        self.get_logger().info(
            f'收到观测 x={start:.2f}，'
            f'目标 x={target:.2f}，预测 {len(actions)} 步，'
            f'整块位移 dx={sum(deltas):.2f}'
        )


def legacy_main(args=None):
    """Keep the earlier direct and guarded experiment launch commands working."""
    main(args, legacy_launcher=True)


def main(args=None, *, legacy_launcher=False):
    run_node(PolicyRuntime, args, legacy_launcher=legacy_launcher)


if __name__ == '__main__':
    main()

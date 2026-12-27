"""Execute externally planned trajectories on a 100 Hz System 0 thread."""

from bisect import bisect_right
from collections import deque
from concurrent.futures import Future
from math import isfinite
from queue import Empty as QueueEmpty, SimpleQueue
from threading import Event, Thread
from time import monotonic, monotonic_ns

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from robot_policy_demo.node_runner import run_node
from robot_policy_demo.pd_controller import PDController
from robot_policy_demo.protocol import PLAN_TIMEOUT_NS
from robot_policy_demo.robot_interface import RobotInterface, SimRobot
from robot_policy_demo.system0 import System0
from robot_policy_interfaces.msg import ExecutionFeedback, TimedTrajectory
from robot_policy_interfaces.srv import SetMotion
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger


DT = 0.01
POLICY_HEARTBEAT_TIMEOUT_S = 2.0


class IntegratedRobot(Node):
    """Keep ROS callbacks on the executor and motion state on the control thread."""

    def __init__(self, robot: RobotInterface | None = None, system0_factory=System0):
        super().__init__('sim_robot')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.robot = SimRobot(param('mass', 1.0)) if robot is None else robot
        controller = PDController(param('kp', 4.0), param('kd', 4.0))
        if not all(isfinite(k) and k >= 0 for k in (controller.kp, controller.kd)):
            raise ValueError('PD gains must be finite and non-negative')
        self.system0 = system0_factory(self.robot, controller)
        self.inbox = SimpleQueue()
        # Slow diagnostic subscribers may lose old reports without stalling physics.
        self.reports = deque(maxlen=256)
        self.report_pub = self.create_publisher(
            ExecutionFeedback, '/robot/execution_feedback', 256)
        self.create_subscription(TimedTrajectory, '/policy/trajectory', self.on_trajectory, 10)
        self.create_subscription(Empty, '/policy/heartbeat', self.heartbeat, 1)
        task_mode = param('task_mode', False)
        self.task_stop = Event() if task_mode else None
        if task_mode:
            self.faults = SimpleQueue()
            self.fault_pub = self.create_publisher(String, '/robot/fault', 10)
            self.create_service(SetMotion, '/scheduler/set_motion', self.set_motion)
        else:
            self.create_service(Trigger, '/scheduler/start', self.start)
            self.create_service(Trigger, '/scheduler/reset', self.start)
        self.create_service(Trigger, '/scheduler/stop', self.stop)
        self.auto_start = param('auto_start', True) and not task_mode
        self.last_policy_heartbeat = None
        self.task_started_at = None
        self.create_timer(DT / 2, self.exchange, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.tick = 0
        self.started = False
        self.active = False
        self.motion_start_tick = 0
        self.trajectory = None
        self.elapsed_ticks = 0
        self.consumed = 0
        self.total_consumed = 0
        self.quit = Event()
        self.worker = Thread(target=self.control_loop, name='system0')
        self.worker.start()

    def on_trajectory(self, trajectory):
        self.inbox.put(trajectory)

    def heartbeat(self, _msg):
        self.last_policy_heartbeat = monotonic()

    def ready(self):
        return (self.last_policy_heartbeat is not None
                and self.report_pub.get_subscription_count() > 0
                and self.count_publishers('/policy/trajectory') > 0)

    def start(self, _request, response):
        if self.ready():
            self.auto_start = False
            self.inbox.put('start')
            response.success = True
            response.message = 'Started'
        else:
            response.message = 'Waiting for Policy'
        return response

    def set_motion(self, request, response):
        """Replace the plan at a control boundary and acknowledge its first tick."""
        ack = Future()
        self.inbox.put((request.active, ack))
        try:
            response.first_tick = ack.result(timeout=0.5)
        except TimeoutError:
            ack.cancel()
        return response

    def stop(self, _request, response):
        self.auto_start = False
        if self.task_stop is not None:
            # In task mode this service is reserved for aborts. Confirmation must
            # come from the control thread, not just from enqueueing the request.
            if not self.task_stop.is_set():
                self.inbox.put('stop')
            response.success = self.task_stop.wait(timeout=0.5)
            response.message = 'Holding position' if response.success else 'Control tick timeout'
            return response
        self.inbox.put('stop')
        response.success = True
        response.message = 'Holding position'
        return response

    def exchange(self):
        """Publish on the ROS thread so DDS never holds up the control loop."""
        if not self.worker.is_alive():
            if self.task_stop is not None:
                self.fault_pub.publish(String(data='System 0 控制线程退出'))
            raise RuntimeError('System 0 control thread exited')
        if self.task_stop is not None:
            while not self.faults.empty():
                self.fault_pub.publish(String(data=self.faults.get_nowait()))
        if self.auto_start and self.ready():
            self.auto_start = False
            self.inbox.put('start')
        for _ in range(len(self.reports)):
            self.report_pub.publish(self.reports.popleft())

    def control_loop(self):
        deadline = monotonic()
        while not self.quit.is_set():
            deadline += DT
            if self.quit.wait(max(0.0, deadline - monotonic())):
                return
            self.receive()
            if self.started:
                self.control_tick()
            # Recover from a process suspension without issuing a burst of ticks.
            if monotonic() - deadline >= DT:
                deadline = monotonic()

    def receive(self):
        while True:
            try:
                event = self.inbox.get_nowait()
            except QueueEmpty:
                return
            if isinstance(event, TimedTrajectory):
                self.accept(event)
                continue
            if isinstance(event, tuple):
                active, ack = event
                if not ack.set_running_or_notify_cancel():
                    continue
                if self.task_stop.is_set():
                    ack.set_result(0)
                    continue
                if active and not self.active:
                    self.task_started_at = monotonic()
                self.active = active
                self.clear_plan()
                ack.set_result(self.tick + 1)
                continue
            if event == 'stop' and self.task_stop is not None:
                self.hold_task('收到紧急停止请求')
                continue
            self.active = event == 'start'
            self.clear_plan()

    def clear_plan(self):
        self.system0.hold(self.robot.read()[0])
        self.motion_start_tick = self.tick + 1 if self.active else 0
        self.trajectory = None
        self.elapsed_ticks = 0
        self.consumed = 0
        self.total_consumed = 0
        self.started = True

    def hold_task(self, reason):
        if self.task_stop.is_set():
            return
        self.active = False
        self.clear_plan()
        self.task_stop.set()
        self.faults.put(reason)

    def check_policy_heartbeat(self):
        if self.task_stop is None or not self.active:
            return
        last_heartbeat = self.last_policy_heartbeat
        if last_heartbeat is None:
            last_heartbeat = self.task_started_at
        if monotonic() - last_heartbeat >= POLICY_HEARTBEAT_TIMEOUT_S:
            self.hold_task('Policy 心跳超时')

    def accept(self, trajectory):
        if (not self.active
                or not self.motion_start_tick <= trajectory.request_id <= self.tick
                or (self.trajectory is not None
                    and trajectory.request_id <= self.trajectory.request_id)
                or trajectory.expected_count != self.total_consumed):
            return
        age = self.get_clock().now().nanoseconds - trajectory.observation_id
        times, positions = trajectory.times, trajectory.positions
        if (not 0 <= age < PLAN_TIMEOUT_NS or trajectory.chunk_id == 0
                or len(times) == 0 or len(times) != len(positions)
                or trajectory.source_offset + len(times) > 2**32
                or not all(map(isfinite, times)) or not all(map(isfinite, positions))
                or times[0] <= 0 or any(a >= b for a, b in zip(times, times[1:]))):
            return
        self.system0.set_trajectory([0.0, *times], [self.robot.read()[0], *positions])
        self.trajectory = trajectory
        self.elapsed_ticks = 0
        self.consumed = 0

    def control_tick(self):
        self.check_policy_heartbeat()
        force = self.system0.step(self.trajectory_time())
        if self.trajectory is not None and self.consumed < len(self.trajectory.times):
            self.elapsed_ticks += 1
            consumed = bisect_right(self.trajectory.times, self.trajectory_time())
            self.total_consumed += consumed - self.consumed
            self.consumed = consumed
        self.tick += 1
        self.report(force, self.robot.read())

    def trajectory_time(self):
        if self.trajectory is None:
            return 0.0
        return min(self.elapsed_ticks * DT, self.trajectory.times[-1])

    def report(self, applied_force, state):
        report = ExecutionFeedback()
        report.control_tick = self.tick
        report.motion_start_tick = self.motion_start_tick
        report.trajectory_time_s = self.trajectory_time()
        if self.trajectory is not None:
            report.chunk_id = self.trajectory.chunk_id
            report.request_id = self.trajectory.request_id
            report.observation_id = self.trajectory.observation_id
            report.source_index = self.trajectory.source_offset + max(0, self.consumed - 1)
            report.action_count = len(self.trajectory.times)
            report.remaining_time_s = self.trajectory.times[-1] - report.trajectory_time_s
        report.executed_count = self.consumed
        report.total_executed_count = self.total_consumed
        report.remaining_count = report.action_count - report.executed_count
        report.waiting_for_chunk = self.active and report.remaining_count == 0
        report.reference_position, report.reference_velocity = self.system0.sample(
            report.trajectory_time_s)
        report.position, report.velocity = state
        report.position_error = report.reference_position - report.position
        report.velocity_error = report.reference_velocity - report.velocity
        report.force = applied_force
        report.timestamp = self.get_clock().now().to_msg()
        report.executed_monotonic_ns = monotonic_ns()
        self.reports.append(report)

    def destroy_node(self):
        self.quit.set()
        self.worker.join()
        return super().destroy_node()


def main(args=None):
    run_node(IntegratedRobot, args)

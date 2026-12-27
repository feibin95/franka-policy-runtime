"""Send one caller-supplied motion goal and wait for Policy's terminal result."""

from math import isfinite
from time import monotonic
from uuid import uuid4

from action_msgs.msg import GoalStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from robot_policy_interfaces.action import MoveTo
from std_srvs.srv import Trigger
from unique_identifier_msgs.msg import UUID


class MotionClient(Node):
    RESPONSE_TIMEOUT = 2.0

    def __init__(self):
        super().__init__('motion_client')
        self.client = ActionClient(self, MoveTo, '/policy/move_to')
        self.stop_client = self.create_client(Trigger, '/policy/stop')
        self.failure = None
        self.stop_confirmed = None
        self._moving = False
        self._finished = False

    def ready(self):
        return self.client.server_is_ready()

    def move_to(self, position_m, timeout_s, *, cancelled=None):
        """Wait for one motion, with a bounded cancellation and stop fallback."""
        report = {
            'goal_id': None, 'target_m': position_m, 'actual_m': None,
            'status': 'rejected', 'reason': self.failure or '任务不可接受新目标',
            'elapsed_s': 0.0, 'stop_confirmed': self.stop_confirmed,
        }
        if (self._finished or self.failure or self._moving
                or not isfinite(timeout_s) or timeout_s <= 0):
            return report

        started = monotonic()
        deadline = started + timeout_s
        goal_id = uuid4()
        report['goal_id'] = goal_id.hex
        self._moving = True
        self.stop_confirmed = None
        pending_goal = None
        handle = None
        pending_result = None
        status = 'failed'
        try:
            pending_goal = self.client.send_goal_async(
                MoveTo.Goal(position_m=float(position_m)),
                goal_uuid=UUID(uuid=list(goal_id.bytes)),
            )
            self._wait(pending_goal, min(deadline, started + self.RESPONSE_TIMEOUT), cancelled)
            handle = pending_goal.result()
            if handle.accepted:
                self.get_logger().info(f'目标 {position_m:g} m，执行目标 {goal_id.hex}')
                pending_result = handle.get_result_async()
                self._wait(pending_result, deadline, cancelled)
                terminal = self._terminal_result(pending_result, report)
                result = terminal.result
                if (terminal.status == GoalStatus.STATUS_SUCCEEDED and result.holding
                        and report['actual_m'] is not None):
                    self.stop_confirmed = True
                    status = 'succeeded'
                else:
                    status = ('cancelled' if terminal.status == GoalStatus.STATUS_CANCELED
                              else 'failed')
                    self._record_failure(result.reason or '缺少有效实测位置或保持确认')
                    self._report_stop(result.holding)
            else:
                status = 'rejected'
                self._record_failure('Policy 拒绝目标')
        except TimeoutError as exc:
            status = 'timeout'
            self._record_failure(str(exc))
            self._cancel_motion(pending_goal, handle, pending_result, report)
        except (InterruptedError, KeyboardInterrupt) as exc:
            status = 'cancelled'
            self._record_failure(str(exc) or '用户取消')
            self._cancel_motion(pending_goal, handle, pending_result, report)
        except Exception as exc:
            self._record_failure(f'Policy 运动请求失败：{exc}')
            self._cancel_motion(pending_goal, handle, pending_result, report)
        finally:
            self._moving = False

        report.update(status=status, reason=self.failure,
                      elapsed_s=monotonic() - started, stop_confirmed=self.stop_confirmed)
        return report

    def finish_task(self):
        """Close the task using the hold already confirmed by its last motion."""
        if self.failure or not self.stop_confirmed or self._moving:
            return False
        if not self._finished:
            self._finished = True
            self.get_logger().info('Policy 已确认进入位置保持')
        return True

    def cancel_task(self, reason):
        """End a task when the caller fails between motion requests."""
        if self._finished:
            return self.stop_confirmed
        if not self.failure:
            self._record_failure(reason or '任务已取消')
            if not self.stop_confirmed:
                self._stop()
        return self.stop_confirmed is True

    def _wait(self, future, deadline, cancelled=None):
        while True:
            if cancelled is not None and cancelled():
                raise InterruptedError('规划器在运动期间断开')
            remaining = deadline - monotonic()
            if remaining <= 0:
                raise TimeoutError('任务等待超时')
            if future.done():
                return
            rclpy.spin_once(self, timeout_sec=min(0.1, remaining))

    def _record_failure(self, reason):
        self.failure = reason
        self.get_logger().error(reason)

    def _cancel_motion(self, pending_goal, handle, pending_result, report):
        deadline = monotonic() + self.RESPONSE_TIMEOUT
        try:
            if handle is None and pending_goal is not None:
                self._wait(pending_goal, deadline)
                handle = pending_goal.result()
            if handle is not None:
                if not handle.accepted:
                    return
                if pending_result is None:
                    pending_result = handle.get_result_async()
                handle.cancel_goal_async()
                self._wait(pending_result, deadline)
                terminal = self._terminal_result(pending_result, report)
                self._report_stop(terminal.result.holding)
                return
        except (Exception, KeyboardInterrupt):
            pass
        self._stop()

    def _terminal_result(self, future, report):
        terminal = future.result()
        if terminal.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                                   GoalStatus.STATUS_CANCELED):
            raise RuntimeError('Policy 未返回有效的运动结果')
        if terminal.result.has_position and isfinite(terminal.result.actual_position):
            report['actual_m'] = terminal.result.actual_position
        return terminal

    def _stop(self):
        try:
            future = self.stop_client.call_async(Trigger.Request())
            self._wait(future, monotonic() + self.RESPONSE_TIMEOUT)
            response = future.result()
            self._report_stop(response.success, response.message)
        except (Exception, KeyboardInterrupt) as exc:
            self.get_logger().error(f'Policy 保持请求失败，执行状态未知：{exc}')

    def _report_stop(self, holding, message=''):
        self.stop_confirmed = holding
        if holding:
            self.get_logger().info('Policy 已确认中止执行并保持位置')
        else:
            self.get_logger().error(f'Policy 无法确认保持，执行状态未知：{message}')

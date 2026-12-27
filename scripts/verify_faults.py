"""Exercise the installed ROS 2 nodes and check their externally visible behavior."""

import argparse
from copy import deepcopy
import json
import math
import re
import os
import tempfile
import traceback
from datetime import datetime, timezone
from pathlib import Path
import signal
import subprocess
from random import SystemRandom
from time import monotonic

import rclpy
from geometry_msgs.msg import PointStamped
from robot_policy_interfaces.msg import ActionChunk, ScheduledAction
from robot_policy_demo.protocol import PLAN_TIMEOUT_NS
from rcl_interfaces.msg import Log
from std_msgs.msg import Empty, Int64
from std_srvs.srv import Trigger


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def json_safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    return value


def key(message):
    stamp = message.header.stamp
    return stamp.sec, stamp.nanosec, message.header.frame_id


class FaultProbe:
    def __init__(self, report):
        self.report = report
        self.active_scenario = None
        self.node = rclpy.create_node("fault_probe")
        self.events = []
        self.observations = []
        self.planning_observations = []
        self.proposals = []
        self.chunks = []
        self.commands = []
        self.heartbeats = []
        self.permits = []
        self.children = []
        for message_type, topic, callback in (
            (Log, "/rosout", self.on_log),
            (PointStamped, "/robot/observation", self.on_observation),
            (PointStamped, "/robot/planning_observation", self.on_planning_observation),
            (ActionChunk, "/policy/action_chunk", self.on_chunk),
            (ScheduledAction, "/policy/proposed_action", self.on_proposal),
            (ScheduledAction, "/robot/command", self.on_command),
            (Empty, "/policy/heartbeat", self.on_heartbeat),
            (Int64, "/execution/permit", self.on_permit),
        ):
            self.node.create_subscription(message_type, topic, callback, 100)
        self.proposed_pub = self.node.create_publisher(
            ScheduledAction, "/policy/proposed_action", 10
        )
        self.command_pub = self.node.create_publisher(
            ScheduledAction, "/robot/command", 10
        )
        self.reset_client = self.node.create_client(Trigger, "/execution/reset")

    def record(self, kind, **data):
        self.report["measurements"].append(
            json_safe(
                {"utc": utc_now(), "monotonic_s": monotonic(), "kind": kind, **data}
            )
        )

    def on_permit(self, msg):
        self.permits.append(msg)
        self.record("permit", cutoff_ns=msg.data)

    def on_heartbeat(self, _msg):
        self.heartbeats.append(monotonic())
        self.record("heartbeat")

    def on_observation(self, msg):
        self.observations.append(msg)
        self.record("observation", key=key(msg), x=msg.point.x)

    def on_planning_observation(self, msg):
        self.planning_observations.append(msg)
        self.record("planning_observation", key=key(msg), x=msg.point.x)

    def on_chunk(self, msg):
        self.chunks.append(msg)
        self.record("action_chunk", key=key(msg), chunk_id=msg.chunk_id, count=len(msg.actions))

    def on_proposal(self, msg):
        self.proposals.append(msg)
        self.record("proposal", key=key(msg), dx=msg.vector.x)

    def on_command(self, msg):
        self.commands.append(msg)
        self.record("command_topic", key=key(msg), dx=msg.vector.x)

    def scenario(self, name):
        self.finish_scenario("passed")
        self.active_scenario = {
            "name": name,
            "status": "running",
            "start_utc": utc_now(),
            "start_monotonic_s": monotonic(),
            "measurement_start_index": len(self.report["measurements"]),
        }
        self.report["scenarios"].append(self.active_scenario)
        print(f"-- {name}", flush=True)

    def finish_scenario(self, status, error=None):
        if self.active_scenario is not None:
            self.active_scenario.update(
                status=status,
                end_utc=utc_now(),
                end_monotonic_s=monotonic(),
                measurement_end_index_exclusive=len(self.report["measurements"]),
            )
            if error:
                self.active_scenario["error"] = error
            self.active_scenario = None

    def on_log(self, log):
        if log.name in ("execution_guard", "sim_robot"):
            self.events.append(log.msg)
            self.record("log", node=log.name, message=log.msg)

    def launch(self, executable, *args):
        output = tempfile.TemporaryFile()
        child = subprocess.Popen(
            ["ros2", "run", "robot_policy_demo", executable, *args],
            start_new_session=True,
            stderr=output,
        )
        self.children.append((executable, child, output))
        return child

    def wait_for(self, description, ready, seconds=6):
        deadline = monotonic() + seconds
        while not ready():
            if monotonic() >= deadline:
                raise AssertionError(f"Timed out waiting for {description}")
            rclpy.spin_once(self.node, timeout_sec=0.025)

    def event(self, prefix, since=0):
        return next(
            (event for event in self.events[since:] if event.startswith(prefix)), None
        )

    def wait_event(self, prefix, since=0):
        self.wait_for(prefix, lambda: self.event(prefix, since))
        return self.event(prefix, since)

    def reset(self):
        self.record("reset_request")
        result = self.reset_client.call_async(Trigger.Request())
        self.wait_for("reset response", result.done)
        self.record(
            "reset_response",
            success=result.result().success,
            message=result.result().message,
        )
        assert result.result().success, result.result().message

    def sample(self):
        count = len(self.observations)
        self.wait_for("next robot position", lambda: len(self.observations) > count)
        return self.observations[-1]

    def inject(self, source, publisher, dx=9.0):
        msg = ScheduledAction()
        msg.header = source.header if hasattr(source, "header") else source
        msg.observation_id = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        msg.chunk_id = getattr(source, "chunk_id", 1)
        msg.action_index = getattr(source, "action_index", 0)
        msg.action_count = getattr(source, "action_count", 1)
        if isinstance(source, ActionChunk):
            msg.action_count = min(10, len(source.actions))
        msg.vector.x = dx
        self.record(
            "injection",
            topic=("proposal" if publisher is self.proposed_pub else "command"),
            key=key(msg),
            dx=msg.vector.x,
        )
        publisher.publish(msg)

    def assert_old_proposal_not_executed(self, command_start):
        assert not any(msg.vector.x == 8.0 for msg in self.commands[command_start:]), (
            "old proposal marker appeared on command topic"
        )
        assert not any(event.startswith("执行位移 dx=8.00") for event in self.events), (
            "old proposal marker appeared in simulator execution log"
        )

    def assert_stopped_position(self):
        obs = self.sample()
        planning_count = len(self.planning_observations)
        since = len(self.events)
        self.inject(obs.header, self.command_pub)
        self.wait_event("COMMAND_REJECTED reason=NO_EXECUTION_PERMIT", since)
        assert self.sample().point.x == obs.point.x
        assert len(self.planning_observations) == planning_count, "planning frame published while stopped"
        assert not any(event.startswith("执行位移") for event in self.events[since:]), (
            "simulator reported execution during stopped-position check"
        )
        return obs

    def run(self, demo=False):
        self.scenario("normal_motion")
        guard = self.launch("execution_guard")
        policy = self.launch(
            "policy_adapter",
            "--ros-args",
            "-p",
            "first_response_delay_s:=3.5",
            "-p",
            "delay_on_observation:=3",
        )
        self.wait_for(
            "Guard ready and heartbeat seen",
            lambda: (
                self.reset_client.service_is_ready()
                and self.event("POLICY_HEARTBEAT_SEEN")
                and self.proposed_pub.get_subscription_count() >= 2  # probe and Guard
            ),
        )
        self.reset()
        self.wait_for(
            "execution permit before the first observation",
            lambda: any(permit.data > 0 for permit in self.permits),
        )
        assert not self.commands
        scheduler = self.launch("action_scheduler")
        self.launch("sim_robot", "--ros-args", "-p", "observation_frequency:=1.0")
        self.wait_for(
            "third planning observation after normal motion", lambda: len(self.planning_observations) >= 3
        )
        delayed_obs = self.planning_observations[2]
        assert delayed_obs.point.x > 0.0
        self.wait_event("SIM_EXECUTION state=RUNNING")
        print(f"PASS normal motion before fault, x={delayed_obs.point.x:.2f}")

        self.scenario("slow_policy_live_heartbeat")
        heartbeat_start = len(self.heartbeats)
        timeout = self.wait_event("PLAN_EXPIRED observation=")
        assert f"observation={key(delayed_obs)}" in timeout
        self.wait_event("GUARD_STATE state=STOPPED reason=PLAN_EXPIRED")
        self.wait_event("SIM_EXECUTION state=STOPPED reason=GUARD_STOPPED")
        self.wait_for(
            "late policy chunk",
            lambda: any(key(msg) == key(delayed_obs) for msg in self.chunks),
        )
        late = next(msg for msg in self.chunks if key(msg) == key(delayed_obs))
        assert not any(key(msg) == key(delayed_obs) for msg in self.proposals)
        since = len(self.events)
        self.inject(late, self.proposed_pub, dx=8.0)
        self.wait_event("ACTION_REJECTED reason=STOPPED", since)
        assert len(self.heartbeats) - heartbeat_start >= 3
        assert not self.event("HEARTBEAT_TIMEOUT")
        assert all(key(msg) != key(delayed_obs) for msg in self.commands)
        assert self.sample().point.x == delayed_obs.point.x
        print(f"PASS slow Policy with live heartbeat, no motion. {timeout}")

        self.scenario("reset_after_timeout")
        self.reset()
        self.wait_for(
            "motion after reset",
            lambda: (self.observations[-1].point.x > delayed_obs.point.x),
        )
        print(f"PASS normal motion after reset, x={self.observations[-1].point.x:.2f}")

        self.scenario("interrupted_plan")
        # Stop the scheduler after a real first step, before the selected chunk ends.
        command_start = len(self.commands)
        self.wait_for(
            "first step of a new plan",
            lambda: any(c.action_index == 0 and c.action_count > 1
                        for c in self.commands[command_start:]),
        )
        first = next(c for c in self.commands[command_start:]
                     if c.action_index == 0 and c.action_count > 1)
        self.record("signal_sent", pid=scheduler.pid, signal="SIGSTOP")
        os.killpg(scheduler.pid, signal.SIGSTOP)
        try:
            since = len(self.events)
            self.inject(first, self.proposed_pub)
            self.wait_event("ACTION_REJECTED reason=INVALID_CHUNK_STEP", since)
            assert not any(c.vector.x == 9.0 for c in self.commands[command_start:])
            since = len(self.events)
            expired = self.wait_event(f"PLAN_EXPIRED observation={key(first)}", since)
            self.wait_event("GUARD_STATE state=STOPPED reason=PLAN_EXPIRED", since)
            self.wait_event("SIM_EXECUTION state=STOPPED reason=GUARD_STOPPED", since)
            assert not any(c.action_index + 1 == c.action_count and key(c) == key(first)
                           for c in self.commands[command_start:]), "plan finished before scheduler stopped"
            age = re.search(r"age_s=([0-9.]+)", expired)
            assert age and float(age.group(1)) >= PLAN_TIMEOUT_NS / 1_000_000_000 - 0.001
            before_reset = self.assert_stopped_position()
            since = len(self.events)
            self.inject(first, self.proposed_pub, dx=8.0)
            self.wait_event("ACTION_REJECTED reason=STOPPED", since)
            assert self.sample().point.x == before_reset.point.x
        finally:
            self.record("signal_sent", pid=scheduler.pid, signal="SIGCONT")
            os.killpg(scheduler.pid, signal.SIGCONT)
        print(f"PASS interrupted plan watchdog stops motion. {expired}")

        self.scenario("old_messages_after_reset")
        since = len(self.events)
        self.reset()
        self.wait_event("SIM_EXECUTION state=RUNNING", since)
        command_count = len(self.commands)
        # Distinct markers distinguish a Guard-forwarded proposal from our command.
        self.inject(first, self.proposed_pub, dx=8.0)
        self.wait_event("ACTION_REJECTED reason=UNMATCHED", since)
        future = deepcopy(first)
        future.header.stamp.sec += 60
        since_future = len(self.events)
        self.inject(future, self.proposed_pub, dx=8.0)
        self.wait_event("ACTION_REJECTED reason=UNMATCHED", since_future)
        self.inject(before_reset.header, self.command_pub, dx=9.0)
        self.wait_event("COMMAND_REJECTED reason=BEFORE_RESET", since)
        self.wait_for(
            "fresh action after reset",
            lambda: (self.observations[-1].point.x > before_reset.point.x),
        )
        assert self.observations[-1].point.x < before_reset.point.x + 2
        assert not self.event("GUARD_STATE state=STOPPED", since)
        self.assert_old_proposal_not_executed(command_count)
        print(
            "PASS old and future proposals and old command rejected after reset, fresh command moves robot"
        )

        self.scenario("duplicate_and_out_of_order_commands")
        def fresh_commands():
            return [c for c in self.commands[command_count:] if c.vector.x != 9.0]

        # Replay the older block while its observation is still within the age limit.
        self.wait_for("two distinct observations with commands",
                      lambda: len({key(c) for c in fresh_commands()}) >= 2)
        older = fresh_commands()[0]
        newer = fresh_commands()[-1]
        command_index = len(self.commands)
        since = len(self.events)
        self.inject(older, self.proposed_pub)
        self.wait_event("ACTION_REJECTED reason=UNMATCHED", since)
        self.wait_for("completed newer block", lambda: any(
            key(c) == key(newer) and c.action_index + 1 == c.action_count
            for c in fresh_commands()
        ))
        since = len(self.events)
        self.inject(newer, self.proposed_pub)
        self.wait_event("ACTION_REJECTED reason=UNMATCHED", since)
        assert not any(c.vector.x == 9.0 for c in self.commands[command_index:])
        since = len(self.events)
        self.inject(newer, self.command_pub)
        self.wait_event("COMMAND_REJECTED reason=STALE_OR_UNMATCHED", since)
        since = len(self.events)
        self.inject(older, self.command_pub)
        self.wait_event("COMMAND_REJECTED reason=STALE_OR_UNMATCHED", since)
        position = self.sample().point.x
        assert position < before_reset.point.x + 5.0
        print("PASS repeated and older proposals and commands rejected while running")

        self.scenario("heartbeat_loss_and_restart")
        since = len(self.events)
        self.terminate(policy, signal.SIGKILL)
        lost = self.wait_event("HEARTBEAT_TIMEOUT silence_s=", since)
        self.wait_event("GUARD_STATE state=STOPPED reason=HEARTBEAT_TIMEOUT", since)
        self.wait_event("SIM_EXECUTION state=STOPPED reason=GUARD_STOPPED", since)
        stopped = self.assert_stopped_position()
        self.launch("policy_adapter")
        self.wait_event("POLICY_HEARTBEAT_RESUMED", since)
        assert self.sample().point.x == stopped.point.x
        assert self.sample().point.x == stopped.point.x
        print(f"PASS Policy exit stops motion, restart alone leaves it stopped. {lost}")

        self.scenario("reset_after_heartbeat_loss")
        self.reset()
        self.wait_for(
            "motion after Policy restart and reset",
            lambda: (self.observations[-1].point.x > stopped.point.x),
        )
        if not demo:
            self.scenario("reach_and_hold_target")
            self.wait_for(
                # At 1 Hz the selected prefix advances at most 0.1 m per observation.
                "target x=10", lambda: self.observations[-1].point.x == 10.0, seconds=120
            )
            target_samples = [self.observations[-1].point.x]
            for _ in range(3):
                target_samples.append(self.sample().point.x)
            assert target_samples == [10.0] * 4, target_samples
            self.record("target_hold_samples", values=target_samples)
            print(f"PASS target reached and held: {target_samples}")
        self.scenario("guard_exit")
        since = len(self.events)
        self.terminate(guard, signal.SIGKILL)
        self.wait_event("SIM_EXECUTION state=STOPPED reason=PERMIT_TIMEOUT", since)
        final = self.assert_stopped_position()
        print(f"PASS Guard exit expires permit, x={final.point.x:.2f}")
        self.assert_old_proposal_not_executed(command_count)
        assert not any(event.startswith("执行位移 dx=9.00") for event in self.events), (
            "injected command marker appeared in simulator execution log"
        )
        self.finish_scenario("passed")

    def terminate(self, child, signum):
        if child.poll() is None:
            try:
                self.record(
                    "signal_sent", pid=child.pid, signal=signal.Signals(signum).name
                )
                os.killpg(child.pid, signum)
            except ProcessLookupError:
                pass
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait(timeout=3)

    def close(self, failed):
        for name, child, output in self.children:
            self.terminate(child, signal.SIGINT)
            if failed:
                output.seek(0)
                tail = output.read().decode(errors="replace")[-3000:]
                print(f"{name} log tail:\n{tail}")
                self.report.setdefault("child_log_tails", {})[name] = tail
            output.close()
        self.node.destroy_node()


SCENARIOS = (
    "normal_motion",
    "slow_policy_live_heartbeat",
    "reset_after_timeout",
    "interrupted_plan",
    "old_messages_after_reset",
    "duplicate_and_out_of_order_commands",
    "heartbeat_loss_and_restart",
    "reset_after_heartbeat_loss",
    "reach_and_hold_target",
    "guard_exit",
)


def build_summary(run):
    """Index the recorded evidence; timestamps are probe receipt times."""
    measurements = run["measurements"]
    summaries = []
    for scenario in run["scenarios"]:
        if scenario["status"] == "not_tested":
            continue
        start = scenario["measurement_start_index"]
        end = scenario["measurement_end_index_exclusive"]
        items = measurements[start:end]
        logs = [m for m in items if m["kind"] == "log"]
        executions = [
            m
            for m in logs
            if m["node"] == "sim_robot" and m["message"].startswith("执行位移 dx=")
        ]
        resets = [m for m in items if m["kind"] == "reset_request"]
        first_nonzero_after_reset = None
        if resets:
            first_nonzero_after_reset = next(
                (
                    m
                    for m in executions
                    if m["monotonic_s"] >= resets[0]["monotonic_s"]
                    and (match := re.match(r"执行位移 dx=([-+0-9.]+)", m["message"]))
                    and float(match.group(1)) != 0
                ),
                None,
            )
        stopped = next(
            (
                m
                for m in logs
                if m["node"] == "sim_robot"
                and m["message"].startswith("SIM_EXECUTION state=STOPPED")
            ),
            None,
        )
        after_stop = (
            [m for m in executions if m["monotonic_s"] >= stopped["monotonic_s"]]
            if stopped
            else None
        )
        positions_after_stop = (
            [
                m
                for m in items
                if m["kind"] == "observation"
                and m["monotonic_s"] >= stopped["monotonic_s"]
            ]
            if stopped
            else None
        )
        triggers = [m for m in items if m["kind"] in ("signal_sent", "injection")]
        if scenario["name"] == "slow_policy_live_heartbeat":
            prior = [m for m in measurements[:start] if m["kind"] == "planning_observation"]
            if prior:
                triggers.insert(0, prior[-1])
        summaries.append(
            {
                "scenario": scenario["name"],
                "status": scenario["status"],
                "measurement_index_range": [start, end],
                "trigger_evidence": triggers,
                "guard_timeout_rejection_and_stop_logs": [
                    m
                    for m in logs
                    if m["node"] == "execution_guard"
                    and (
                        "TIMEOUT" in m["message"]
                        or "PLAN_EXPIRED" in m["message"]
                        or "state=STOPPED" in m["message"]
                        or "ACTION_REJECTED" in m["message"]
                    )
                ],
                "sim_stop_log": stopped,
                "executions_after_sim_stop": after_stop,
                "first_trigger_to_sim_stop_s": (
                    stopped["monotonic_s"] - triggers[0]["monotonic_s"]
                    if stopped and triggers
                    else None
                ),
                "reset_to_first_nonzero_execution_s": (
                    first_nonzero_after_reset["monotonic_s"] - resets[0]["monotonic_s"]
                    if resets and first_nonzero_after_reset
                    else None
                ),
                "positions_after_sim_stop": positions_after_stop,
                "reset_requests": resets,
                "first_nonzero_execution_after_reset": first_nonzero_after_reset,
                "all_sim_executions": executions,
            }
        )
    return summaries


def main():
    if not __debug__:
        raise SystemExit(
            "Do not run this verification script with Python optimization (-O)."
        )
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--demo",
        action="store_true",
        help="one fault demonstration; target hold is not tested",
    )
    parser.add_argument(
        "--report",
        help="JSON report path (default: artifacts/fault-verification-{full,demo}.json)",
    )
    args = parser.parse_args()
    default_name = (
        "fault-verification-demo.json" if args.demo else "fault-verification-full.json"
    )
    path = (
        Path(args.report).expanduser()
        if args.report
        else Path(__file__).resolve().parent.parent / "artifacts" / default_name
    ).resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    report = {
        "mode": "demo" if args.demo else "full",
        "start_utc": utc_now(),
        "start_monotonic_s": monotonic(),
        "runs": [],
        "measurement_notes": "Times are probe receipt/injection times; command_topic includes injected commands, not proof of execution. Simulator execution logs and position observations provide execution evidence.",
    }

    def save():
        path.write_text(
            json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        )

    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    os.environ.pop("ROS_STATIC_PEERS", None)
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    count = 1 if args.demo else 2
    failures = 0
    for index, domain in enumerate(
        SystemRandom().sample(range(100, 151), count), start=1
    ):
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        print(f"Run {index}/{count}, isolated ROS domain {domain}", flush=True)
        run = {
            "index": index,
            "domain": domain,
            "start_utc": utc_now(),
            "start_monotonic_s": monotonic(),
            "scenarios": [],
            "measurements": [],
        }
        report["runs"].append(run)
        probe = None
        failed = True
        try:
            rclpy.init()
            probe = FaultProbe(run)
            probe.run(args.demo)
            failed = False
        except Exception:
            failures += 1
            run["error"] = traceback.format_exc()
            print(run["error"], flush=True)
            if probe:
                probe.finish_scenario("failed", run["error"])
        finally:
            if probe:
                probe.close(failed)
            if rclpy.ok():
                rclpy.shutdown()
            executed = {scenario["name"] for scenario in run["scenarios"]}
            for name in SCENARIOS:
                if name not in executed:
                    run["scenarios"].append(
                        {
                            "name": name,
                            "status": "not_tested",
                            "reason": "demo mode"
                            if args.demo and name == "reach_and_hold_target"
                            else "earlier failure",
                        }
                    )
            run["summary"] = build_summary(run)
            run.update(
                status="failed" if failed else "passed",
                end_utc=utc_now(),
                end_monotonic_s=monotonic(),
            )
            save()
    report.update(
        status="failed" if failures else "passed",
        end_utc=utc_now(),
        end_monotonic_s=monotonic(),
    )
    save()
    print(f"Report: {path}", flush=True)
    if failures:
        raise SystemExit(1)
    if args.demo:
        print("PASS: one fault demonstration run", flush=True)
    else:
        print("PASS: both complete fault verification runs", flush=True)


if __name__ == "__main__":
    main()

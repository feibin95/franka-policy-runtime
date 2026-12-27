"""Exercise native JTC on seven GenericSystem joints with an isolated mock clock."""
import argparse
from contextlib import contextmanager
import json
import math
from pathlib import Path
import subprocess
import tempfile
from time import monotonic
from xml.etree import ElementTree as ET

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml


NS = "/phase11c_mock"
RATE = 100
TOL = 1e-6


def description(names, positions):
    robot = ET.Element("robot", name="phase11c_mock")
    ET.SubElement(robot, "link", name="base")
    hardware = ET.SubElement(robot, "ros2_control", name="mock_arm", type="system")
    ET.SubElement(ET.SubElement(hardware, "hardware"), "plugin").text = (
        "mock_components/GenericSystem"
    )
    parent = "base"
    for i, (name, position) in enumerate(zip(names, positions, strict=True)):
        link = f"link_{i}"
        ET.SubElement(robot, "link", name=link)
        joint = ET.SubElement(robot, "joint", name=name, type="continuous")
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=link)
        ET.SubElement(joint, "axis", xyz="0 0 1")
        parent = link
        joint = ET.SubElement(hardware, "joint", name=name)
        ET.SubElement(joint, "command_interface", name="position")
        for interface, initial in (("position", position), ("velocity", 0.0)):
            state = ET.SubElement(joint, "state_interface", name=interface)
            ET.SubElement(state, "param", name="initial_value").text = str(initial)
    return ET.tostring(robot, encoding="unicode")


def configuration(names, positions):
    return {
        f"{NS}/robot_state_publisher": {"ros__parameters": {
            "robot_description": description(names, positions), "use_sim_time": True,
        }},
        f"{NS}/controller_manager": {"ros__parameters": {
            "update_rate": RATE, "use_sim_time": True,
            "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"},
            "arm_controller": {"type": "joint_trajectory_controller/JointTrajectoryController"},
        }},
        f"{NS}/joint_state_broadcaster": {"ros__parameters": {
            "use_local_topics": True, "use_sim_time": True,
        }},
        f"{NS}/arm_controller": {"ros__parameters": {
            "joints": names, "command_interfaces": ["position"],
            "state_interfaces": ["position", "velocity"], "use_sim_time": True,
            "constraints": {"goal_time": 0.5},
        }},
    }


def executable(package, name):
    return str(Path(get_package_prefix(package)) / "lib" / package / name)


@contextmanager
def manager(names, positions, output):
    children = []
    with tempfile.TemporaryDirectory(prefix="phase11c-mock-") as temporary, output.open("w") as log:
        params = Path(temporary) / "controllers.yaml"
        params.write_text(yaml.safe_dump(configuration(names, positions)), encoding="utf-8")
        try:
            for package, name in (("robot_state_publisher", "robot_state_publisher"),
                                  ("controller_manager", "ros2_control_node")):
                children.append(subprocess.Popen(
                    [executable(package, name), "--ros-args", "-r", f"__ns:={NS}",
                     "-r", f"/clock:={NS}/clock", "--params-file", str(params)],
                    stdout=log, stderr=subprocess.STDOUT,
                ))
            yield [executable("controller_manager", "spawner"), "joint_state_broadcaster",
                   "arm_controller", "-c", f"{NS}/controller_manager", "-p", str(params),
                   "--controller-manager-timeout", "25", "--service-call-timeout", "15",
                   "--ros-args", "-r", f"__ns:={NS}"]
        finally:
            for child in children:
                child.terminate()
            for child in children:
                try:
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def distance(a, b):
    return max(abs(x - y) for x, y in zip(a, b, strict=True))


def require(condition, note):
    if not condition:
        raise RuntimeError(note)


class Verification:
    def __init__(self, names):
        self.names = names
        self.sim_tick = 100
        self.states = []
        self.feedback = []
        self.joints = None
        self.node = rclpy.create_node("verify", namespace=NS)
        self.clock = self.node.create_publisher(Clock, f"{NS}/clock", 10)
        self.node.create_timer(1 / RATE, self.advance_clock)
        self.node.create_subscription(
            JointTrajectoryControllerState, f"{NS}/arm_controller/controller_state",
            self.save_state, qos_profile_sensor_data,
        )
        self.node.create_subscription(
            JointState, f"{NS}/joint_state_broadcaster/joint_states",
            self.save_joints, qos_profile_sensor_data,
        )
        self.topic = self.node.create_publisher(
            JointTrajectory, f"{NS}/arm_controller/joint_trajectory", 10,
        )
        self.action = ActionClient(self.node, FollowJointTrajectory,
                                   f"{NS}/arm_controller/follow_joint_trajectory")

    @property
    def sim_time(self):
        return self.sim_tick / RATE

    def advance_clock(self):
        self.sim_tick += 1
        msg = Clock()
        msg.clock.sec, tick = divmod(self.sim_tick, RATE)
        msg.clock.nanosec = tick * (10**9 // RATE)
        self.clock.publish(msg)

    def save_state(self, msg):
        require(list(msg.joint_names) == self.names, "JTC order differs from kinematics report")
        self.states.append(dict(t=seconds(msg.header.stamp), reference=list(msg.reference.positions),
                                feedback=list(msg.feedback.positions),
                                output=list(msg.output.positions)))

    def save_joints(self, msg):
        positions = dict(zip(msg.name, msg.position, strict=True))
        self.joints = dict(t=seconds(msg.header.stamp),
                           positions=[positions[name] for name in self.names])

    def save_feedback(self, msg):
        data = msg.feedback
        self.feedback.append(dict(t=seconds(data.header.stamp), desired=list(data.desired.positions),
                                  actual=list(data.actual.positions)))

    def wait(self, predicate, note, timeout=10):
        deadline = monotonic() + timeout
        while not predicate():
            if monotonic() > deadline:
                raise TimeoutError(note)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def trajectory(self, target, duration_ms):
        msg = JointTrajectory()
        msg.joint_names = self.names
        sec, millis = divmod(duration_ms, 1000)
        msg.points = [JointTrajectoryPoint(positions=target, time_from_start=Duration(
            sec=sec, nanosec=millis * 10**6))]
        return msg

    def run(self, spawner, start, target, report):
        cli_path = report.pop("cli_path")
        with cli_path.open("w") as log:
            child = subprocess.Popen(spawner, stdout=log, stderr=subprocess.STDOUT)
            try:
                self.wait(lambda: child.poll() is not None, "controller spawner", 45)
                require(child.returncode == 0, f"controller spawner failed, see {cli_path}")
                for command in ("list_controller_types", "list_controllers", "list_hardware_interfaces"):
                    args = ["ros2", "control", command, "-c", f"{NS}/controller_manager"]
                    print("$", " ".join(args), file=log, flush=True)
                    cli = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
                    try:
                        self.wait(lambda: cli.poll() is not None, command, 15)
                        require(cli.returncode == 0, f"{command} failed")
                    finally:
                        if cli.poll() is None:
                            cli.kill()
                            cli.wait()
            finally:
                if child.poll() is None:
                    child.kill()
                    child.wait()

        self.wait(lambda: self.states and self.joints and self.action.server_is_ready()
                  and self.topic.get_subscription_count(), "controller state and action discovery")
        initial = self.joints
        report["initial_feedback"] = initial
        require(distance(initial["positions"], start) < TOL, "incorrect initial state")
        before = len(self.states)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = self.trajectory(target, 600)
        sim_start, wall_start = self.sim_time, monotonic()
        future = self.action.send_goal_async(goal, feedback_callback=self.save_feedback)
        self.wait(future.done, "action goal accepted")
        handle = future.result()
        require(handle.accepted, "action goal rejected")
        result = handle.get_result_async()
        self.wait(result.done, "action goal result")
        response = result.result()
        require(response.status == GoalStatus.STATUS_SUCCEEDED
                and response.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL,
                "action failed")
        self.wait(lambda: distance(self.joints["positions"], target) < TOL, "joint feedback target")
        interpolated = [row for row in self.states[before:]
                        if distance(row["reference"], start) > TOL
                        and distance(row["reference"], target) > TOL]
        require(interpolated and self.feedback, "missing interpolated references or action feedback")
        report["action"] = dict(sim_send_s=sim_start, sim_result_s=self.sim_time,
                                wall_elapsed_s=monotonic() - wall_start,
                                status=response.status, error_code=response.result.error_code,
                                final_feedback=self.joints, first_motion=interpolated[0],
                                sample_count=len(interpolated), feedback=self.feedback)

        sent = []
        seq_start = self.sim_tick + 5
        for i, scale in enumerate((1.0, -1.0, 0.5, -0.5)):
            tick = seq_start + i * (RATE // 20)
            self.wait(lambda: self.sim_tick >= tick, "20 Hz dispatch")
            point = [q + scale * (q - q0) for q0, q in zip(start, target, strict=True)]
            sample_before = len(self.states)
            self.topic.publish(self.trajectory(point, 200))
            sent.append(dict(t=self.sim_time, target=point, sample=sample_before, scale=scale))
        require(all(round((b["t"] - a["t"]) * RATE) == RATE // 20
                    for a, b in zip(sent, sent[1:])), "command cadence was not 20 Hz")
        self.wait(lambda: self.sim_tick >= seq_start + 20, "stop after sequence")
        hold_position = self.joints["positions"]
        hold_send_s = self.sim_time
        self.topic.publish(self.trajectory(hold_position, 10))
        self.wait(lambda: self.sim_time >= hold_send_s + 0.35, "hold past old command deadline")
        stable = [row for row in self.states if row["t"] >= hold_send_s + 0.10]
        require(stable and all(distance(row["feedback"], hold_position) < TOL for row in stable),
                "joint moved after hold")
        for i, row in enumerate(sent):
            end = sent[i + 1]["sample"] if i + 1 < len(sent) else len(self.states)
            rows = self.states[row["sample"] - 1:end]
            # JTC may still report the old reference on the switch cycle. Its output
            # is the position command actually written for the next read cycle.
            first = next((sample for prev, sample in zip(rows, rows[1:])
                          if sample["t"] >= row["t"]
                          and distance(sample["output"], row["target"]) + TOL
                          < distance(prev["output"], row["target"])), None)
            require(first is not None, f"no output toward command {i} in its window")
            require(distance(first["output"], row["target"]) > TOL,
                    f"command {i} jumped directly to its target")
            window = [sample for sample in rows if first["t"] <= sample["t"] < hold_send_s]
            require(all(distance(sample["output"], row["target"]) > TOL for sample in window),
                    f"command {i} reached its endpoint before replacement")
            row["first_output_toward_target"] = first
            row["first_output_delay_s"] = round(first["t"] - row["t"], 9)
            row["first_output_delay_ticks"] = round(first["t"] * RATE - row["t"] * RATE)
        report["sequence"] = dict(period_s=0.05, trajectory_duration_s=0.2, sent=sent,
                                  hold_send_s=hold_send_s, hold_target=hold_position,
                                  final_feedback=self.joints, stable_samples=len(stable))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kinematics_json", type=Path, help="JSON with joint_names, q_start_rad, q_5mm_rad")
    parser.add_argument("output", type=Path, help="Output JSON, with sibling CLI and manager logs")
    args = parser.parse_args()
    data = json.loads(args.kinematics_json.read_text())
    names, start, target = data["joint_names"], data["q_start_rad"], data["q_5mm_rad"]
    require(len(names) == len(set(names)) == len(start) == len(target) == 7,
            "expected seven uniquely named joints and seven angles per vector")
    require(all(map(math.isfinite, start + target)) and distance(start, target) > TOL,
            "need finite nonzero trajectory")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    logs = args.output.with_suffix
    report = dict(passed=False, source=str(args.kinematics_json), control_frequency_hz=RATE,
                  namespace=NS, names=names, q_start_rad=start, q_5mm_rad=target,
                  cli_path=logs(".cli.log"))
    rclpy.init()
    trial = Verification(names)
    try:
        with manager(names, start, logs(".manager.log")) as spawner:
            trial.run(spawner, start, target, report)
        report["passed"] = True
        print(f"11C.3 PASS: {args.output}")
    finally:
        report.pop("cli_path", None)
        report["jtc_states"] = trial.states
        args.output.write_text(json.dumps(report, indent=2) + "\n")
        trial.action.destroy()
        trial.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

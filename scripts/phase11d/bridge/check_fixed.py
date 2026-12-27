"""Compare hold and +5 mm targets with identical fixed joint feedback."""

import json
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]
GEOMETRY = ROOT / "artifacts/phase11d/geometry"
WORK = ROOT / "build/phase11d"
FIRST_STAMP_NS = 500_000_000
TICK_NS = 2_000_000
STEP_TICK = 100
TOTAL_TICKS = 126


def initial_fixture():
    initial = json.loads((GEOMETRY / "initial.json").read_text())
    robot = ET.parse(GEOMETRY / "arm.urdf").getroot()
    control = ET.SubElement(robot, "ros2_control", name="LiberoEffort", type="system")
    ET.SubElement(ET.SubElement(control, "hardware"), "plugin").text = "phase11d/LiberoEffort"
    for name in initial["joint_names"]:
        joint = ET.SubElement(control, "joint", name=name)
        ET.SubElement(joint, "command_interface", name="effort")
        ET.SubElement(joint, "state_interface", name="position")
        ET.SubElement(joint, "state_interface", name="velocity")
    urdf = "".join(ET.tostring(robot, encoding="unicode").splitlines())
    q_dq = " ".join(map(str, initial["q_rad"] + [0] * 7))

    # This fixture's quaternion has a nonzero x component near sqrt(1/2).
    r = initial["rotation"]
    s = 2 * math.sqrt(1 + r[0][0] - r[1][1] - r[2][2])
    xyzw = [
        s / 4, (r[0][1] + r[1][0]) / s, (r[0][2] + r[2][0]) / s,
        (r[2][1] - r[1][2]) / s,
    ]
    return urdf, q_dq, initial["position_m"] + xyzw, initial["gravity_nm"], initial["armature_kg_m2"]


def run_fixed(name, offset_m, urdf, q_dq, hold_pose, armature):
    commands = [urdf, q_dq + " " + " ".join(map(str, armature))]
    for tick in range(TOTAL_TICKS):
        stamp = FIRST_STAMP_NS + tick * TICK_NS
        if tick in (0, STEP_TICK):
            pose = hold_pose.copy()
            if tick == STEP_TICK:
                pose[0] += offset_m
            commands.append(f"{stamp} 1 {q_dq} " + " ".join(map(str, pose)))
        else:
            commands.append(f"{stamp} 0 {q_dq}")

    stdin = "\n".join([*commands, "STOP", ""])
    (WORK / f"fixed-{name}.stdin").write_text(stdin)
    result = subprocess.run(
        [str(Path(__file__).with_name("run.sh"))], input=stdin,
        text=True, capture_output=True, timeout=60, check=False,
    )
    (WORK / f"fixed-{name}.stdout").write_text(result.stdout)
    (WORK / f"fixed-{name}.stderr").write_text(result.stderr)
    result.check_returncode()

    lines = result.stdout.splitlines()
    assert lines[0] == "READY", lines[0]
    assert lines[-1] == f"STOPPED {TOTAL_TICKS} {TOTAL_TICKS} 0", lines[-1]
    assert len(lines) == TOTAL_TICKS + 2, len(lines)
    efforts = []
    for tick, line in enumerate(lines[1:-1]):
        kind, stamp, accepted, *values = line.split()
        assert kind == "TICK", line
        assert int(stamp) == FIRST_STAMP_NS + TICK_NS * tick, line
        assert int(accepted) == 1 + (tick >= STEP_TICK), line
        parsed = list(map(float, values))
        assert len(parsed) == 7 and all(map(math.isfinite, parsed)), line
        efforts.append(parsed)
    print(f"{name}: {lines[-1]}")
    return efforts


def main():
    WORK.mkdir(parents=True, exist_ok=True)
    urdf, q_dq, hold_pose, gravity, armature = initial_fixture()
    hold = run_fixed("hold", 0.0, urdf, q_dq, hold_pose, armature)
    move = run_fixed("move", 0.005, urdf, q_dq, hold_pose, armature)
    zero_armature = run_fixed("zero-armature", 0.005, urdf, q_dq, hold_pose, [0.0] * 7)
    assert hold[:STEP_TICK] == move[:STEP_TICK]
    pre_step_difference = max(
        abs(a - b)
        for baseline, variant in zip(hold[:STEP_TICK], zero_armature[:STEP_TICK])
        for a, b in zip(baseline, variant)
    )
    assert pre_step_difference < 1e-9, pre_step_difference
    armature_effect = max(abs(a - b) for a, b in zip(move[-1], zero_armature[-1]))
    assert armature_effect > 1e-4, armature_effect
    first_error = max(abs(torque - expected) for torque, expected in zip(hold[0], gravity))
    assert first_error < 1e-9, first_error
    delta = [b - a for a, b in zip(hold[STEP_TICK], move[STEP_TICK])]
    assert any(abs(value) > 1e-4 for value in delta), delta
    print(f"Maximum armature effect at the last tick (N·m): {armature_effect:.6g}")
    print(f"Maximum first-tick gravity error (N·m): {first_error:.3g}")
    print(f"Hold comparison effort (N·m): {hold[STEP_TICK]}")
    print(f"Move comparison effort (N·m): {move[STEP_TICK]}")
    print(f"Difference from the pose step (N·m): {delta}")


if __name__ == "__main__":
    main()

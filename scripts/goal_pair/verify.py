"""Verify a saved goal-pair run offline. Does not load the model or the simulator."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess

from scripts.phase09b.metrics import MAX_LINEAR_M_S, MAX_ANGULAR_RAD_S, STABLE_STEPS


def require(check, reason):
    if not check:
        raise ValueError(reason)


def load(path):
    return json.loads(path.read_text())


def check_planning(folder, rows, start_step):
    plan = load(folder / "plan.json")
    start = load(folder / "start.json")
    calls = plan["calls"]
    events = plan["sdk"]["events"]
    require(
        start["start"] == start_step and plan["stop_reason"] == "finish" and "error" not in plan,
        "Incomplete turn or wrong starting step",
    )
    expected = ["observe_scene"] + ["execute_wam"] * len(rows) + ["finish"]
    require([c["tool"] for c in calls] == [e["tool"] for e in events] == expected, "Tool count or order")
    for i, (call, event) in enumerate(zip(calls, events)):
        require(
            call["admitted"] and event["status"] == "completed" and call["arguments"] == event["arguments"],
            "Tool rejected or mismatched SDK receipt",
        )
        if event["tool"] == "finish":
            require(plan["reply"] == event["arguments"]["reply"], "Reply mismatch")
            continue
        image = folder / (f"after-{i}.png" if i else "initial.png")
        digest = sha256(image.read_bytes()).hexdigest()
        require([digest] == event["image_sha256"] and digest == call["image_sha256"], "Image mismatch")
        if i:
            row = rows[i - 1]
            require(
                call["arguments"]["instruction"] == row["instruction"]
                and row["target"] not in start["stable_before"]
                and call["result"]["target"] == row["target"]
                and call["result"]["success"] == row["success"],
                "Action differs from requested goal",
            )
    return len(rows)


def verify(root, ffprobe=False, showcase=False):
    ep = load(root / "episode.json")
    history = load(root / "states.json")
    rows = ep["calls"]
    require(ep["model"]["backend"] == "smolwam" and ep["fps"] == 20, "Unexpected model or frequency")
    require(len(history) == ep["steps"] + 1, "Missing steps")
    counts = {"bowl": 0, "wine_bottle": 0}
    for i, sample in enumerate(history):
        require(
            sample["step"] == i and abs(sample["sim_s"] - history[0]["sim_s"] - i / 20) < 1e-6,
            f"Physics discontinuity at {i}",
        )
        for key in counts:
            obj = sample["objects"][key]
            ok = (
                obj["on"]
                and not obj["contact"]
                and obj["linear"] <= MAX_LINEAR_M_S
                and obj["angular"] <= MAX_ANGULAR_RAD_S
            )
            counts[key] = counts[key] + 1 if ok else 0
            require(counts[key] == obj["streak"], f"Invalid stability count for {key} at {i}")
    require(ep["pair_success"] == all(n >= STABLE_STEPS for n in counts.values()), "Invalid pair success")
    require(len(set(r["target"] for r in rows)) == len(rows) <= 2, "Repeated skill")
    last, cursor = ep["settled"], 0
    for index, row in enumerate(rows, 1):
        report = load(root / f"call-{index}/B" / f"{ep['initial_state_id']:02d}" / "report.json")
        require(
            last == row["before"] == report["settled_sha256"]
            and cursor == row["start"]
            and report["episode_id"] == ep["episode_id"],
            "Scene discontinuity",
        )
        require(
            row["step"] - cursor
            == row["executed"]
            == report["execution"]["completed"]
            == report["execution"]["calls"]
            == report["steps"]
            and not report["queue_after_stop"]
            and not report["pending_after_stop"],
            "Execution count",
        )
        require(
            report["language_blocks"]
            and all(b["text"] == row["instruction"] for b in report["language_blocks"]),
            "Incorrect policy input",
        )
        last, cursor = row["after"], row["step"]
        stable = sorted(k for k, o in history[cursor]["objects"].items() if o["streak"] >= STABLE_STEPS)
        if row["source"] == "direct":
            require(
                len(rows) == 1
                and row["target"] == "pair"
                and not ep.get("clearance")
                and not (root / "planner").exists(),
                "Unexpected second instruction or handoff",
            )
            reached = len(stable) == len(counts)
        else:
            reached = row["target"] in stable
        require(stable == row["stable"] and row["success"] == reached, "Invalid subgoal")
        lift = ep.get("clearance")
        if index == 1 and lift:
            require(
                lift["before"] == last and lift["start"] == cursor and lift["step"] - cursor == lift["steps"],
                "Missing handoff steps",
            )
            for item in history[cursor + 1 : lift["step"] + 1]:
                require(
                    item["objects"][row["target"]]["on"]
                    and not any(o["contact"] for o in item["objects"].values()),
                    "Object disturbed in transit",
                )
            last, cursor = lift["after"], lift["step"]
    require(cursor == ep["steps"], "Unattributed motion")
    turns = []
    if (root / "planner").exists():
        commanded = [r for r in rows if r["source"] == "rpent"]
        turns.append(
            check_planning(root / "planner", commanded, commanded[0]["start"] if commanded else cursor)
        )
    if (root / "repeat").exists():
        turns.append(check_planning(root / "repeat", [], cursor))
        require(load(root / "repeat/start.json")["state_before"] == last, "Changed scene before repeat")
    if showcase:
        require(turns == [2, 0] and ep["pair_success"], "Expected two placements and a read-only repeat")
        require(
            load(root / "planner/plan.json")["request"] == load(root / "repeat/plan.json")["request"],
            "Request changed",
        )
        initial = load(root / "planner/start.json")
        require(
            initial["state_before"] == ep["settled"] and not initial["stable_before"], "Wrong starting scene"
        )
        end = load(root / "planner/end.json")
        require(
            end == load(root / "repeat/end.json") and end["step"] == cursor and end["state"] == last,
            "Read-only repeat moved the robot",
        )
        require(
            (root / "planner/after-2.png").read_bytes() == (root / "repeat/initial.png").read_bytes(),
            "Repeat image changed",
        )
        archive = load(root / "video.json")
        require(
            archive["sha256"] == sha256((root / "continuous.mp4").read_bytes()).hexdigest()
            and archive["frames"] == len(history)
            and archive["fps"] == ep["fps"],
            "Video mismatch",
        )
        commands = load(root / "open-hand.json")
        require(
            len(commands) == ep["clearance"]["steps"] and all(len(a) == 7 and a[-1] == -1 for a in commands),
            "Handoff gripper was not open",
        )
    if ffprobe:
        result = subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-select_streams",
                "v:0",
                "-count_frames",
                "-show_entries",
                "stream=nb_read_frames,avg_frame_rate",
                "-of",
                "json",
                str(root / "continuous.mp4"),
            ]
        )
        video = json.loads(result)["streams"][0]
        require(
            int(video["nb_read_frames"]) == len(history) and video["avg_frame_rate"] == "20/1",
            "Video count or FPS mismatch",
        )
    print(
        "Verified",
        ep["episode_id"],
        "steps",
        cursor,
        "RPent motion calls",
        turns,
        "stable",
        counts,
        "pair_success",
        ep["pair_success"],
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--ffprobe", action="store_true")
    parser.add_argument(
        "--showcase", action="store_true", help="Check the published two-call and zero-call proof"
    )
    args = parser.parse_args()
    verify(args.root, args.ffprobe, args.showcase)

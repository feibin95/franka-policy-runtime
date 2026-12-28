"""One policy, two distinct LIBERO-Goal skills, one physical episode."""

import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import subprocess
from time import sleep, monotonic
from unittest.mock import patch

from scripts.phase06 import run
from scripts.phase09a.scene import publish
from scripts.goal_pair.baseline import TASKS, setup_policy
from scripts.goal_pair.scene import Pair, SIZE
from scripts.goal_pair.video import record_video
from scripts.wam import driver

REQUEST = "帮我整理桌面，把碗放到盘子上，酒瓶放回酒架，已经放好的东西不用动。"


def decide(pair, folder, request):
    folder.mkdir()
    pair.save_view(folder / "initial.png")
    start = dict(start=pair.step, stable_before=pair.stable, state_before=pair.last_hash)
    run.save_json(folder / "start.json", start)
    child = os.environ.copy()
    child.pop("PYTHONPATH", None)
    cmd = [
        str(run.ROOT / ".rpent-venv/bin/python"),
        "-B",
        "-m",
        "scripts.goal_pair.planner",
        "--root",
        str(folder.resolve()),
        "--request",
        request,
    ]
    with subprocess.Popen(cmd, cwd=run.ROOT, env=child) as planner:
        deadline = monotonic() + 360
        number = 1
        try:
            while planner.poll() is None:
                path = folder / f"command-{number}.json"
                if monotonic() > deadline:
                    raise TimeoutError("RPent session timed out")
                if not path.exists():
                    sleep(0.1)
                    continue
                command = json.loads(path.read_text())
                name = next(
                    (k for k, task in TASKS.items() if task.replace("_", " ") == command["instruction"]), None
                )
                if (
                    name is None
                    or name in pair.stable
                    or number > 2
                    or any(row["target"] == name for row in pair.calls)
                    or pair.calls
                    and not pair.calls[-1]["can_continue"]
                ):
                    result = dict(
                        target=name,
                        success=False,
                        stable=pair.stable,
                        can_continue=False,
                        step=pair.step,
                        reason="not_eligible",
                    )
                else:
                    row = pair.execute(name, "rpent")
                    result = {
                        k: row[k] for k in ("target", "success", "stable", "can_continue", "step", "reason")
                    }
                result["step"] = pair.step
                pair.save_view(folder / f"after-{number}.png")
                publish(folder / f"result-{number}.json", result)
                number += 1
            if planner.returncode:
                raise RuntimeError(f"RPent failed, inspect {folder}")
        finally:
            if planner.poll() is None:
                planner.terminate()
    plan = json.loads((folder / "plan.json").read_text())
    if not pair.calls or pair.calls[-1]["step"] <= start["start"]:
        if pair.step != start["start"] or run.digest(pair.sim.get_state().flatten()) != start["state_before"]:
            raise RuntimeError("A read-only request changed the simulation")
    publish(folder / "end.json", dict(step=pair.step, stable=pair.stable, state=pair.last_hash))
    print("DECISION", folder, plan.get("reply"), pair.stable, pair.step, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    language = parser.add_mutually_exclusive_group()
    language.add_argument("--request", default=REQUEST)
    language.add_argument(
        "--direct", metavar="ENGLISH", help="Send one unchanged instruction to SmolWAM, without RPent"
    )
    parser.add_argument("--index", type=int, default=0)
    parser.add_argument(
        "--observe-pose",
        action="store_true",
        help="Move the open gripper to the viewing pose after the first placement",
    )
    parser.add_argument("--scripted-first", choices=TASKS, help="Fixed-order two-skill control, no planner")
    parser.add_argument("--preset", choices=TASKS, help="Use SmolWAM to place one object before the request")
    parser.add_argument("--repeat", action="store_true", help="Ask again after both are placed, with no reset")
    args = parser.parse_args()
    if args.direct is not None and (
        not args.direct.strip() or args.scripted_first or args.preset or args.repeat or args.observe_pose
    ):
        parser.error("--direct requires a nonempty instruction and no planner, preset or handoff options")
    if args.scripted_first and (args.preset or args.repeat):
        parser.error("Scripted control is separate from RPent runs")
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=False)
    with ExitStack() as stack:
        runner, setup = setup_policy()
        stack.callback(runner.close)
        env, canonical = driver.environment("libero_goal", TASKS["bowl"])
        stack.callback(env.close)
        _, meta = run.prepare_scene(env, canonical, args.index, 42)
        writer = stack.enter_context(record_video(root / "continuous.mp4", run.CONTROL_HZ, (SIZE, SIZE)))
        pair = Pair(env, canonical, meta, args.index, root, runner, setup, writer, args.observe_pose)
        # For this experiment only, stop at the joint goal, never at first contact.
        # Keep the actual On tests, dynamics, OSC and all source BDDL files intact.
        stack.enter_context(patch.object(pair.domain, "_check_success", pair.complete))
        pair.save_view(root / "initial.png")
        pair.save()
        if args.direct is not None:
            pair.execute("pair", "direct", instruction=args.direct)
        elif args.scripted_first:
            for name in sorted(TASKS, key=lambda k: k != args.scripted_first):
                if not pair.execute(name, "scripted")["can_continue"]:
                    break
        else:
            if args.preset and not pair.execute(args.preset, "setup")["can_continue"]:
                raise RuntimeError("Single-goal preparation failed")
            decide(pair, root / "planner", args.request)
            if args.repeat and pair.complete():
                decide(pair, root / "repeat", args.request)
        pair.save()
        pair.save_view(root / "final.png")
        print("FINAL", root, pair.step, pair.stable, "complete", pair.complete())


if __name__ == "__main__":
    main()

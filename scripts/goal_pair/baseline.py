"""Run the two unmodified LIBERO-Goal tasks separately on the same System 1."""

from contextlib import closing
from pathlib import Path
from types import SimpleNamespace
import random
import numpy as np
import torch

from robot_policy_demo.arm_execution import LiberoOscBackend
from scripts.phase06 import run
from scripts.wam import driver

TASKS = {"bowl": "put_the_bowl_on_the_plate", "wine_bottle": "put_the_wine_bottle_on_the_rack"}


def setup_policy():
    torch.set_num_threads(4)
    random.seed(42)
    np.random.seed(42)
    torch.manual_seed(42)
    return driver.load_runner(SimpleNamespace(device="mps", prefetch=False), dtype=torch.float32)


def params(output, instruction, episode_id):
    return SimpleNamespace(
        output=output,
        seed=42,
        group="B",
        suite="libero_goal",
        steps=280,
        instruction=instruction,
        episode_id=episode_id,
        no_video=True,
        reset_in_flight=False,
    )


def main(root):
    root.mkdir(parents=True, exist_ok=False)
    runner, setup = setup_policy()
    with closing(runner):
        for name, task in TASKS.items():
            env, canonical = driver.environment("libero_goal", task)
            with closing(env):
                args = params(root / name, env.task_description, root.name + "-" + name)
                args.no_video = False
                report = run.episode(args, runner, env, canonical, 0, setup, arm_backend=LiberoOscBackend(env))
                print("NATIVE", name, report["task"], report["success"], report["steps"])


if __name__ == "__main__":
    import sys

    main(Path(sys.argv[1]))

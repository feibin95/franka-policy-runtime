"""Continuous two-goal experiment. Neither official single-task file is modified."""

from math import dist
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from robot_policy_demo.arm_execution import ArmExecution, LiberoOscBackend
from scripts.phase06 import run
from scripts.phase09b.metrics import MAX_LINEAR_M_S, MAX_ANGULAR_RAD_S, STABLE_STEPS
from scripts.phase09c.scene import current_observation
from scripts.goal_pair.baseline import TASKS, params

SIZE = 720


class Pair:
    """Read both official On predicates. Only the custom pair ends on joint stability."""

    def __init__(self, env, canonical, meta, index, root, runner, setup, video, observe_pose=False):
        from libero.libero.envs.bddl_utils import robosuite_parse_problem

        self.env, self.canonical, self.meta = env, canonical, meta
        self.index, self.root, self.runner, self.setup = index, root, runner, setup
        self.video = video
        self.observe_pose = observe_pose
        self.domain, self.sim = env._env.env, env._env.sim
        self.calls, self.history, self.clearance = [], [], None
        self.site = self.domain.robots[0].eef_site_id
        # OSC uses the grip site. The network's proprio quaternion uses another frame.
        self.view_rotation = self.rotation()
        self.goals = {}
        for key, task in TASKS.items():
            path = Path(env._task_bddl_file).with_name(task + ".bddl")
            problem = robosuite_parse_problem(str(path))
            (self.goals[key],) = problem["goal_state"]
        self.step = 0
        self.start_time = float(self.sim.data.time)
        self.measure()
        if any(v["on"] for v in self.objects.values()):
            raise ValueError("Both objects must start away from their destinations")
        self.last_hash = meta["settled_sha256"]
        self.capture()

    def rotation(self):
        return Rotation.from_matrix(self.sim.data.site_xmat[self.site].reshape(3, 3))

    def measure(self):
        # The environment can query success repeatedly during one step. Only count
        # a new sample for each distinct, completed 20 Hz physics interval.
        now = float(self.sim.data.time)
        step = round((now - self.start_time) * run.CONTROL_HZ)
        if self.history and step == self.step:
            return
        if self.history and step != self.step + 1:
            raise RuntimeError("Unexpected physics advance")
        self.step = step
        previous = self.history[-1]["objects"] if self.history else {}
        objects = {}
        for name, predicate in self.goals.items():
            obj = self.domain.get_object(predicate[1])
            on = bool(self.domain._eval_predicate(predicate))
            contact = bool(self.domain.check_contact(self.domain.robots[0].gripper, obj))
            linear = dist(self.sim.data.get_body_xvelp(obj.root_body), (0, 0, 0))
            angular = dist(self.sim.data.get_body_xvelr(obj.root_body), (0, 0, 0))
            ok = on and not contact and linear <= MAX_LINEAR_M_S and angular <= MAX_ANGULAR_RAD_S
            streak = previous.get(name, {}).get("streak", 0) + 1 if ok else 0
            objects[name] = dict(on=on, contact=contact, linear=linear, angular=angular, streak=streak)
        self.objects = objects
        self.history.append(dict(step=step, sim_s=now, objects=objects))

    @property
    def stable(self):
        return sorted(key for key, state in self.objects.items() if state["streak"] >= STABLE_STEPS)

    def complete(self):
        self.measure()
        return len(self.stable) == len(self.goals)

    def capture(self, obs=None):
        self.frame = np.ascontiguousarray(
            self.sim.render(width=SIZE, height=SIZE, camera_name="agentview")[::-1, ::-1]
        )
        self.video.write(self.frame.tobytes())

    def save_view(self, path):
        Image.fromarray(self.frame).save(path)

    def update(self, step):
        self.measure()
        if self.step != self.start_step + step:
            raise RuntimeError("Mismatched policy and physics step counts")
        return self.complete() if self.target == "pair" else self.target in self.stable

    def report(self):
        return dict(target=self.target, predicates=self.goals, stable=self.stable, objects=self.objects)

    def execute(self, name, source, *, instruction=None):
        if name in self.stable or any(row["target"] == name for row in self.calls):
            raise ValueError("Already placed or attempted")
        if self.calls and not self.calls[-1]["can_continue"]:
            raise RuntimeError("Previous attempt disallows further actions")
        number = len(self.calls) + 1
        self.target, self.start_step = name, self.step
        before = run.digest(self.sim.get_state().flatten())
        if before != self.last_hash:
            raise RuntimeError("Scene changed while waiting")
        obs = current_observation(self.env, self.canonical)
        text = instruction if name == "pair" else TASKS[name].replace("_", " ")
        args = params(self.root / f"call-{number}", text, self.root.name)
        if name == "pair":
            # One uninterrupted call gets the same total policy budget as the two skills.
            args.steps *= len(TASKS)
        meta = dict(
            self.meta,
            initial_sim_s=float(self.sim.data.time),
            settled_sha256=before,
            observations={
                k: [list(v.shape), str(v.dtype), float(v.min()), float(v.max()), run.digest(v)]
                for k, v in obs.items()
            },
        )
        setup = dict(self.setup, call=number, global_start=self.start_step, score_source="custom_goal_pair")
        report = run.episode(
            args,
            self.runner,
            self.env,
            self.canonical,
            self.index,
            setup,
            prepared=(obs, meta),
            evaluator=self,
            frame_sink=self.capture,
            arm_backend=LiberoOscBackend(self.env),
        )
        self.last_hash = run.digest(self.sim.get_state().flatten())
        execution = report["execution"]
        if (
            report["queue_after_stop"]
            or report["pending_after_stop"]
            or execution["unknown"]
            or execution["completed"] != report["steps"]
            or execution["calls"] != report["steps"]
            or not report["language_blocks"]
            or any(b["text"] != text for b in report["language_blocks"])
        ):
            raise RuntimeError("Unverified handoff or instruction mismatch")
        success = self.complete() if name == "pair" else name in self.stable
        row = dict(
            target=name,
            instruction=text,
            source=source,
            start=self.start_step,
            step=self.step,
            success=success,
            stable=self.stable,
            reason=report["status"],
            can_continue=success
            and not report["terminated"]
            and not report["truncated"]
            and len(self.stable) < len(self.goals)
            and number < 2,
            pair_success=report["success"],
            epoch=execution["epoch"],
            executed=execution["completed"],
            before=before,
            after=self.last_hash,
            blocks=len(report["language_blocks"]),
            queue_after=report["queue_after_stop"],
            pending_after=report["pending_after_stop"],
        )
        self.calls.append(row)
        self.save_view(self.root / f"step-{self.step}.png")
        self.save()
        print("PLACEMENT", row, flush=True)
        if self.observe_pose and row["can_continue"]:
            self.retract()
        return row

    def retract(self):
        """Return the open hand to an observation pose via OSC, with no grasp commands."""
        if (
            len(self.calls) != 1
            or not self.calls[0]["can_continue"]
            or any(x["contact"] for x in self.objects.values())
        ):
            raise RuntimeError("No valid handoff")
        arm = ArmExecution(LiberoOscBackend(self.env), epoch=0)

        def pos():
            return self.sim.data.site_xpos[self.site].copy()

        # One object-independent camera-clear pose in the LIBERO-Goal workspace.
        # The empty hand goes up before travelling sideways. No object pose input.
        view = np.array([-0.20, 0.0, 1.18])
        start = pos()
        self.clearance = dict(
            start=self.step,
            before=self.last_hash,
            start_xyz=start.tolist(),
            command="open_gripper_observe",
            steps=0,
        )
        commands = []
        overhead = max(view[2], start[2] + 0.11)
        raised = False
        try:
            for i in range(160):
                xyz = pos()
                raised = raised or xyz[2] >= overhead - 0.01
                delta = view - xyz
                angle = (self.view_rotation * self.rotation().inv()).as_rotvec()
                if not raised or np.linalg.norm(delta[:2]) > 0.07:
                    delta[2] = overhead - xyz[2]
                if not raised:
                    delta[:2] = 0
                    angle[:] = 0
                if raised and np.linalg.norm(delta) < 0.006 and np.linalg.norm(angle) < 0.03:
                    break
                command = np.r_[np.clip(delta / 0.05, -0.52, 0.52), np.clip(angle / 0.5, -0.22, 0.22), -1.0]
                commands.append(command)
                _, _, terminated, truncated, _ = arm.execute_step(command, epoch=0, step=i)
                self.capture()
                self.measure()
                if (
                    terminated
                    or truncated
                    or not self.objects[self.target]["on"]
                    or any(obj["contact"] for obj in self.objects.values())
                ):
                    raise RuntimeError("Scene changed during clearance")
        finally:
            arm.stop()
            np.save(self.root / "open-hand.npy", commands)
            self.last_hash = run.digest(self.sim.get_state().flatten())
            self.clearance.update(
                step=self.step, steps=arm.completed, end_xyz=pos().tolist(), after=self.last_hash
            )
            self.save()
        print("CLEARANCE", self.clearance, flush=True)
        if self.stable != self.calls[0]["stable"]:
            raise RuntimeError("Placement not stable at handoff")
        if (
            np.linalg.norm(view - pos()) > 0.015
            or (self.view_rotation * self.rotation().inv()).magnitude() > 0.04
        ):
            raise RuntimeError("View pose not reached")

    def save(self):
        run.save_json(self.root / "states.json", self.history)
        run.save_json(
            self.root / "episode.json",
            dict(
                episode_id=self.root.name,
                suite="libero_goal",
                base=TASKS["bowl"],
                predicates=self.goals,
                initial_state_id=self.index,
                seed=42,
                init=self.meta["initial_sha256"],
                settled=self.meta["settled_sha256"],
                warmup=self.env.num_steps_wait,
                model=self.setup,
                mode="B",
                fps=run.CONTROL_HZ,
                calls=self.calls,
                clearance=self.clearance,
                sim_seconds=float(self.sim.data.time) - self.start_time,
                steps=self.step,
                stable=self.stable,
                pair_success=self.complete(),
                final=self.objects,
            ),
        )

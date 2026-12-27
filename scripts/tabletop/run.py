"""Plan once from the live camera, then record every OSC step in one continuous take."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
from uuid import uuid4

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from scripts.tabletop.scene import ITEMS, PARK, SIZE, prepare
from robot_policy_demo.arm_execution import ArmExecution, LiberoOscBackend

ROOT = Path(__file__).resolve().parents[2]
DOWN = np.array([[0., 1, 0], [1, 0, 0], [0, 0, -1]])


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


def request_plan(folder, request):
    # RPent has its own Python environment. Keep this exact MuJoCo scene paused.
    child = os.environ.copy()
    child.pop('PYTHONPATH', None)
    subprocess.run([str(ROOT / '.rpent-venv/bin/python'), '-B', '-m', 'scripts.tabletop.plan',
                    '--image', str(folder / 'initial.png'), '--output', str(folder / 'planner'),
                    '--objects', *sorted(ITEMS), '--request', request], env=child, cwd=ROOT, check=True)
    record = json.loads((folder / 'planner/plan.json').read_text())
    if (not record['accepted'] or record['request'] != request
            or record['image_sha256'] != digest(folder / 'initial.png')
            or sorted(record['targets']) != sorted(ITEMS)):
        raise RuntimeError('Missing, stale or incomplete plan')
    record['sdk'].pop('thread_id', None)
    (folder / 'plan.json').write_text(json.dumps(record, ensure_ascii=False, indent=2) + '\n')
    return record['targets']


class PickAndPlace:
    """Fixed-fixture pose feedback, not a neural policy. Only ArmExecution writes actions."""
    def __init__(self, scene, arm, video):
        self.scene, self.arm, self.video = scene, arm, video
        self.terminated = False
        self.return_at = None
        self.states = scene.inspect()
        self.visits = []

    def move(self, xyz, grip, *, hold=None, limit=.048):
        for _ in range(hold or 85):
            if self.terminated:
                raise RuntimeError('Premature termination')
            delta = xyz - self.scene.tool()
            hand = self.scene.sim.data.site_xmat[self.scene.arm.eef_site_id].reshape(3, 3)
            rot = Rotation.from_matrix(DOWN @ hand.T).as_rotvec()
            distance = np.linalg.norm(delta)
            if not hold and distance < .0016 and np.linalg.norm(rot) < .02:
                return
            # Relative OSC scales XYZ by 5 cm and the rotation vector by 0.5 rad.
            command = np.r_[delta * min(1.8, limit / max(1e-6, distance)) / .05, rot * 2.4, grip]
            if self.return_at is not None:
                self.scene.set_camera(min(1., (self.arm.completed - self.return_at + 1) / 46))
            _, _, self.terminated, truncated, _ = self.arm.execute_step(
                command, epoch=1, step=self.arm.completed, execution_id=self.arm.execution_id)
            self.states = self.scene.inspect()
            if not np.isclose(self.scene.sim.data.time - self.scene.meta['initial_sim_s'],
                              self.arm.completed / self.scene.domain.control_freq, atol=1e-6, rtol=0):
                raise RuntimeError('Non-contiguous simulation time')
            self.video.write(self.scene.frame().tobytes())
            if truncated:
                raise RuntimeError('Scene truncated')
            if self.terminated:
                if self.return_at is None or not self.scene.success():
                    raise RuntimeError('Unverified end of episode')
                return
        if not hold:
            raise RuntimeError(f'Waypoint did not converge at step {self.arm.completed}')

    def pick(self, name):
        start = self.arm.completed + 1
        xy = self.scene.pos(name)[:2]
        _, height, slot = ITEMS[name]
        dest = self.scene.pos('basket')[:2] + slot
        release_z = max(.547, height + .0165)
        self.move(np.r_[xy, .717], -1)
        self.move(np.r_[xy, height], -1, limit=.035)
        self.move(np.r_[xy, height], 1, hold=9)
        grasp = self.arm.completed
        dom = self.scene.domain
        if not dom._check_grasp(self.scene.arm.gripper, dom.get_object(name + '_1')):
            raise RuntimeError(f'Missed grasp: {name}')
        self.move(np.r_[xy, .717], 1, limit=.039)
        lift = self.arm.completed
        if self.scene.pos(name)[2] < .58:
            raise RuntimeError(f'Not lifted: {name}')
        self.move(np.r_[dest, .717], 1)
        self.move(np.r_[dest, release_z], 1, limit=.033)
        release = self.arm.completed + 1
        self.move(np.r_[dest, release_z], -1, hold=14)
        if name in ('milk', 'orange_juice'):
            # Center the open fingers around the gable top before withdrawing.
            self.move(np.r_[self.scene.pos(name)[:2], release_z], -1, hold=8)
        self.move(np.r_[dest, .717], -1)
        settled = sorted(key for key, s in self.states.items() if s['stable_steps'] >= 5)
        row = dict(target=name, start_step=start, grasp_step=grasp, lift_step=lift,
                   release_step=release, end_step=self.arm.completed, settled=settled)
        self.visits.append(row)
        print(json.dumps(row), flush=True)
        if settled != sorted(v['target'] for v in self.visits):
            raise RuntimeError('Basket contents do not match completed picks')

    def park(self):
        self.return_at = self.arm.completed
        self.move(PARK, -1)
        if not self.terminated:
            self.move(PARK, -1, hold=50)
        if not self.terminated or not self.scene.success():
            raise RuntimeError('Could not verify final placement')


def run(folder, request):
    folder.mkdir(parents=True, exist_ok=False)
    scene = prepare()
    arm = ArmExecution(LiberoOscBackend(scene.env), epoch=1, execution_id=uuid4().hex)
    path = folder / 'continuous.mp4'
    initial = scene.frame()
    try:
        Image.fromarray(initial).save(folder / 'initial.png')
        order = request_plan(folder, request)
        if not np.array_equal(scene.frame(), initial):
            raise RuntimeError('Scene changed during planning')
        fps = scene.domain.control_freq
        t0 = float(scene.sim.data.time)
        args = ['ffmpeg', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                '-s', f'{SIZE[0]}x{SIZE[1]}', '-framerate', str(fps), '-i', '-', '-an',
                '-c:v', 'libx264', '-threads', '4', '-preset', 'veryfast', '-crf', '16',
                '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(path)]
        with subprocess.Popen(args, stdin=subprocess.PIPE) as encoder:
            policy = PickAndPlace(scene, arm, encoder.stdin)
            initial_inside = [k for k, s in policy.states.items() if s['inside']]
            if initial_inside:
                raise RuntimeError('Basket must start empty')
            encoder.stdin.write(initial.tobytes())
            for name in order:
                policy.pick(name)
            policy.park()
        if encoder.returncode:
            raise RuntimeError('Video encoder failed')
        Image.fromarray(scene.frame()).save(folder / 'final.png')
        record = dict(episode_id=arm.execution_id, task='tabletop-seven-v1', request=request,
                      policy='pose-feedback', backend='LIBERO OSC_POSE', fps=fps, resets=1,
                      warmup=scene.env.num_steps_wait, initial_state_sha256=scene.meta['settled_sha256'],
                      initial_inside=initial_inside, visits=policy.visits, final=policy.states, steps=arm.completed,
                      park_steps=arm.completed - policy.return_at, frames=arm.completed + 1, sim_s=round(float(scene.sim.data.time) - t0, 6),
                      video=path.name, video_sha256=digest(path), initial_sha256=digest(folder / 'initial.png'),
                      final_sha256=digest(folder / 'final.png'), success=scene.success())
        (folder / 'episode.json').write_text(json.dumps(record, ensure_ascii=False, indent=2) + '\n')
        print(arm.completed, record['sim_s'], record['success'], path)
    finally:
        arm.stop()
        scene.env.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('request')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.output.resolve(), args.request)

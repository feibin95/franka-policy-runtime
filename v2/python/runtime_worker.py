#!/usr/bin/env python3
"""Isolated CPU policy and LIBERO workers, using a passed Unix socket FD."""
import argparse
import os
from pathlib import Path
import random
import sys
import tempfile
import time
from multiprocessing.connection import Connection

ROOT = Path(os.environ.get(
    'VLA_EXPERIMENT_ROOT', str(Path.home() / 'Documents/Codex/expert-rl-cpu-walkthrough')
))
CACHE = Path.home() / '.cache/robot-vla-m1'
MODEL = Path(os.environ.get(
    'VLA_MODEL_DIR', str(CACHE / 'smolvla-libero-1611e7bf8e0769ca05e39c7604fdee32a96dd82d')
))
VLM = Path(os.environ.get(
    'VLA_VLM_DIR', str(CACHE / 'smolvlm2-4cde9d208e19519c36917aa170fffc7e381aa0ad')
))
os.environ['HF_HUB_OFFLINE'] = '1'
os.environ['TRANSFORMERS_OFFLINE'] = '1'
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'vendor/lerobot_src'))


def seed():
    import numpy as np
    import torch
    random.seed(42)
    np.random.seed(42)
    torch.manual_seed(42)
    torch.set_num_threads(6)


class Policy:
    def __init__(self):
        import numpy as np
        import torch
        from lerobot.policies.factory import make_pre_post_processors
        from lerobot.policies.smolvla.configuration_smolvla import SmolVLAConfig
        from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
        seed()
        self.device = os.environ.get('VLA_DEVICE', 'cpu').lower()
        if self.device not in ('cpu', 'mps'):
            raise ValueError('VLA_DEVICE must be cpu or mps')
        if self.device == 'mps' and not torch.backends.mps.is_available():
            raise RuntimeError('MPS is not available')
        config = SmolVLAConfig.from_pretrained(str(MODEL))
        config.device = 'cpu'
        config.use_amp = False
        config.load_vlm_weights = False
        config.vlm_model_name = str(VLM)
        config.compile_model = False
        self.policy = SmolVLAPolicy.from_pretrained(str(MODEL), config=config, strict=True).float().eval()
        self.pre, self.post = make_pre_post_processors(
            config, pretrained_path=str(MODEL), preprocessor_overrides={
                'device_processor': {'device': 'cpu'},
                'tokenizer_processor': {'tokenizer_name': str(VLM)},
            },
        )
        self.policy = self.policy.to(self.device)
        if self.device == 'mps':
            torch.mps.synchronize()
        self.config = config
        # Warm-up must not consume random samples used by the first real prediction.
        rng = (random.getstate(), np.random.get_state(), torch.get_rng_state())
        mps_rng = torch.mps.get_rng_state() if self.device == 'mps' else None
        try:
            self.predict({
                'scene': bytes(256 * 256 * 3),
                'wrist': bytes(256 * 256 * 3),
                'state': [0.0] * 8,
                'task': 'pick up the black bowl on the wooden cabinet and place it on the plate',
            })
        finally:
            self.policy.reset()
            random.setstate(rng[0])
            np.random.set_state(rng[1])
            torch.set_rng_state(rng[2])
            if mps_rng is not None:
                torch.mps.set_rng_state(mps_rng)

    def predict(self, msg):
        import numpy as np
        import torch
        started = time.monotonic()
        batch = {'observation.state': torch.tensor(msg['state'], dtype=torch.float32), 'task': msg['task']}
        for key, field in [('observation.images.image', 'scene'), ('observation.images.image2', 'wrist')]:
            image = np.frombuffer(msg[field], dtype=np.uint8).reshape(256, 256, 3).copy()
            batch[key] = torch.from_numpy(image).permute(2, 0, 1).float() / 255
        with torch.inference_mode():
            batch = self.pre(batch)
            if self.device == 'mps':
                batch = {key: value.to('mps') if torch.is_tensor(value) else value
                         for key, value in batch.items()}
            actions = self.post(self.policy.predict_action_chunk(batch))[0].cpu().numpy()
            if self.device == 'mps':
                torch.mps.synchronize()
        if actions.shape != (self.config.chunk_size, 7) or not np.isfinite(actions).all():
            raise ValueError('policy returned invalid action chunk')
        return {'actions': actions[:10].tolist(), 'inference_s': time.monotonic() - started}

    def close(self):
        pass


class Sim:
    def __init__(self):
        import torch
        from env import env_cpu
        seed()
        # configure() writes its LIBERO config under HERE and expects assets there.
        self.work = tempfile.TemporaryDirectory(prefix='vla-sim-')
        env_cpu.HERE = Path(self.work.name)
        (env_cpu.HERE / 'assets').symlink_to(ROOT / 'env/assets', target_is_directory=True)
        env_cpu.configure()
        from libero.libero.envs import OffScreenRenderEnv
        suite = env_cpu.LIBERO / 'libero/libero'
        bddl = suite / 'bddl_files/libero_spatial' / (env_cpu.TASK + '.bddl')
        state_file = suite / 'init_files/libero_spatial' / (env_cpu.TASK + '.pruned_init')
        states = torch.load(state_file, map_location='cpu', weights_only=False)
        self.env = OffScreenRenderEnv(bddl_file_name=str(bddl), camera_heights=256, camera_widths=256)
        self.env.seed(42)
        self.env.reset()
        self.raw = self.env.set_init_state(states[0])
        for _ in range(10):
            self.captured_ns = time.time_ns()
            self.raw, _, _, _ = self.env.step([0, 0, 0, 0, 0, 0, -1])
        for robot in self.env.robots:
            robot.controller.use_delta = True
            robot.controller.reset_goal()
        if self.env.check_success():
            raise RuntimeError('episode already starts in a solved state')
        self.cpu = env_cpu.LiberoTask9CPU
        self.steps = 0

    def observe(self, msg):
        if msg.get('refresh', False):
            self.captured_ns = time.time_ns()
            self.raw = self.env.env._get_observations(force_update=True)
        obs = self.cpu.policy_observation(self.raw)
        return {
            'scene': obs['observation.images.image'].tobytes(),
            'wrist': obs['observation.images.image2'].tobytes(),
            'state': obs['observation.state'].tolist(),
            'task': self.cpu.task_description,
            'steps': self.steps,
            'sim_time': float(self.env.sim.data.time),
            'captured_ns': self.captured_ns,
        }

    def step(self, msg):
        import numpy as np
        action = np.asarray(msg['action'], dtype=np.float32)
        if action.shape != (7,) or not np.isfinite(action).all():
            raise ValueError('action must be a finite 7D action')
        started = time.monotonic()
        self.captured_ns = time.time_ns()
        self.raw, _, done, _ = self.env.step(action)
        step_s = time.monotonic() - started
        self.steps += 1
        return {
            'done': bool(done), 'success': bool(self.env.check_success()),
            'step_s': step_s, 'steps': self.steps,
        }

    def close(self):
        try:
            self.env.close()
        finally:
            self.work.cleanup()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('role', choices=('policy', 'sim'))
    parser.add_argument('--fd', type=int, required=True)
    args = parser.parse_args()
    conn = Connection(args.fd)
    worker = None
    try:
        worker = Policy() if args.role == 'policy' else Sim()
        conn.send({'ready': True})
        while True:
            try:
                msg = conn.recv()
            except EOFError:
                break
            op = msg['op']
            if op == 'close':
                break
            if args.role == 'policy' and op == 'predict':
                result = worker.predict(msg)
            elif args.role == 'sim' and op == 'observe':
                result = worker.observe(msg)
            elif args.role == 'sim' and op == 'step':
                result = worker.step(msg)
            else:
                raise ValueError('unsupported operation: ' + str(op))
            conn.send(result)
    except Exception as exc:
        try:
            conn.send({'error': str(exc)})
        except (BrokenPipeError, EOFError, OSError):
            pass
    finally:
        if worker is not None:
            worker.close()
        conn.close()


if __name__ == '__main__':
    main()

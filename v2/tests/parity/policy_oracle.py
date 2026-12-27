#!/usr/bin/env python3
"""Generate deterministic inputs and reference outputs using the original policy."""
import os
from pathlib import Path
import sys
import time

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "python"))
from runtime_worker import Policy  # noqa: E402

TASK = 'pick up the black bowl on the wooden cabinet and place it on the plate'
OUTPUT = Path(os.environ.get('VLA_VERIFY_DIR', ROOT / 'artifacts/native-policy-fixtures'))


def main():
    policy = Policy()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    for index in range(2):
        pixels = np.arange(256 * 256 * 3, dtype=np.uint32)
        scene = ((pixels * (3 + index * 2) + 17 + index) % 256).astype(np.uint8)
        wrist = ((pixels * (7 + index * 2) + 31 + index) % 256).astype(np.uint8)
        state = np.array([0.02 * (j - 4) + 0.01 * index for j in range(8)], dtype=np.float32)
        batch = {
            'observation.state': torch.from_numpy(state.copy()),
            'task': TASK,
            'observation.images.image': torch.from_numpy(scene.reshape(256, 256, 3).copy()).permute(2, 0, 1).float() / 255,
            'observation.images.image2': torch.from_numpy(wrist.reshape(256, 256, 3).copy()).permute(2, 0, 1).float() / 255,
        }
        with torch.inference_mode():
            batch = policy.pre(batch)
            started = time.monotonic()
            noise = torch.randn(1, policy.config.chunk_size, policy.config.max_action_dim)
            action = policy.post(policy.policy.predict_action_chunk(batch, noise=noise))[0, :10].numpy()
        (OUTPUT / f'case{index}.bin').write_bytes(
            scene.tobytes() + wrist.tobytes() + state.tobytes() + action.tobytes()
        )
        print('oracle', index, 'seconds', time.monotonic() - started, flush=True)


if __name__ == '__main__':
    main()

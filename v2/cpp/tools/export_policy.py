#!/usr/bin/env python3
"""Export the cached policy to a CPU TorchScript graph for the fixed LIBERO task."""
import hashlib
import json
import os
from pathlib import Path
import sys

import torch
from safetensors.torch import load_file

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "python"))
from runtime_worker import MODEL, Policy  # noqa: E402

TASK = 'pick up the black bowl on the wooden cabinet and place it on the plate'
REVISION = '1611e7bf8e0769ca05e39c7604fdee32a96dd82d'
WEIGHTS_SHA256 = '9a9f6413e42c0f332fccbce9a0dc796af2790f82cf002f791cdbf7e01e1afca8'
ASSETS = Path(os.environ.get('VLA_NATIVE_ASSETS', ROOT / 'artifacts/native-assets'))


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def atomic_text(path, text):
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(text)
    os.replace(temporary, path)


def export():
    ASSETS.mkdir(parents=True, exist_ok=True)
    weights_hash = sha256(MODEL / 'model.safetensors')
    if weights_hash != WEIGHTS_SHA256:
        raise ValueError(f'weights differ from the pinned LIBERO checkpoint {REVISION}')
    policy = Policy()
    rng_bytes = torch.get_rng_state().numpy().tobytes()
    rng_tmp = ASSETS / 'policy-rng.bin.tmp'
    rng_tmp.write_bytes(rng_bytes)
    base = policy.pre({
        'observation.state': torch.zeros(8), 'task': TASK,
        'observation.images.image': torch.zeros(3, 256, 256),
        'observation.images.image2': torch.zeros(3, 256, 256),
    })

    class Wrapper(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.policy = policy.policy

        def forward(self, image, wrist, state, noise):
            batch = dict(base)
            batch['observation.images.camera1'] = image
            batch['observation.images.camera2'] = wrist
            batch['observation.state'] = state
            return self.policy.predict_action_chunk(batch, noise=noise)

    wrapper = Wrapper().eval()
    args = (base['observation.images.camera1'], base['observation.images.camera2'],
            base['observation.state'], torch.randn(1, 50, 32))
    with torch.inference_mode():
        traced = torch.jit.trace(wrapper, args, check_trace=False, strict=False)
        errors = []
        for _ in range(2):
            inputs = (torch.rand_like(args[0]), torch.rand_like(args[1]),
                      torch.randn_like(args[2]), torch.randn_like(args[3]))
            error = (wrapper(*inputs) - traced(*inputs)).abs().max().item()
            if not error < 1e-4:
                raise RuntimeError(f'Trace parity failed: {error}')
            errors.append(error)
        temporary = ASSETS / 'policy.pt.tmp'
        traced.save(str(temporary))
    state_stats = load_file(str(MODEL / 'policy_preprocessor_step_5_normalizer_processor.safetensors'))
    action_stats = load_file(str(MODEL / 'policy_postprocessor_step_0_unnormalizer_processor.safetensors'))
    values = [*state_stats['observation.state.mean'], *state_stats['observation.state.std'],
              *action_stats['action.mean'], *action_stats['action.std']]
    graph_hash = sha256(temporary)
    manifest = {
        'model_revision': REVISION,
        'source_model_sha256': weights_hash,
        'graph_sha256': graph_hash, 'task': TASK, 'device': 'cpu',
        'inputs': {'images': [1, 3, 256, 256], 'normalized_state': [1, 8], 'noise': [1, 50, 32]},
        'output': [1, 50, 7], 'language': 'fixed task token IDs and attention mask embedded in graph',
        'trace_max_abs_errors': errors,
    }
    os.replace(rng_tmp, ASSETS / 'policy-rng.bin')
    os.replace(temporary, ASSETS / 'policy.pt')
    atomic_text(ASSETS / 'stats.txt', ' '.join(str(v.item()) for v in values))
    atomic_text(ASSETS / 'manifest.json', json.dumps(manifest, indent=2) + '\n')
    print(json.dumps(manifest, indent=2))


if __name__ == '__main__':
    export()

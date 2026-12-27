#!/usr/bin/env python3
"""Offline fixed-observation CPU/MPS policy benchmark; see README.md."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import statistics
import time

import sys
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'python'))
import runtime_worker  # Sets offline mode and the same local LeRobot source paths as runtime.

import numpy as np
import torch
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.configuration_smolvla import SmolVLAConfig
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device', required=True, choices=('cpu', 'mps'))
    parser.add_argument('--model', type=Path, default=runtime_worker.MODEL)
    parser.add_argument('--vlm', type=Path, default=runtime_worker.VLM)
    parser.add_argument('--input', type=Path, default=HERE / 'fixtures/black-bowl.npz')
    parser.add_argument('--output-dir', type=Path, default=HERE.parent / 'artifacts/benchmark/runs')
    args = parser.parse_args()
    if args.device == 'mps' and not torch.backends.mps.is_available():
        parser.error('MPS is unavailable')
    torch.set_num_threads(6)
    config = SmolVLAConfig.from_pretrained(str(args.model))
    config.device = 'cpu'
    config.use_amp = False
    config.load_vlm_weights = False
    config.vlm_model_name = str(args.vlm)
    config.compile_model = False
    policy = SmolVLAPolicy.from_pretrained(str(args.model), config=config, strict=True).float().eval()
    pre, post = make_pre_post_processors(config, pretrained_path=str(args.model), preprocessor_overrides={
        'device_processor': {'device': 'cpu'},
        'tokenizer_processor': {'tokenizer_name': str(args.vlm)},
    })
    policy = policy.to(args.device)
    config.device = args.device
    if args.device == 'mps':
        torch.mps.synchronize()
    if next(policy.parameters()).dtype != torch.float32:
        raise RuntimeError('expected FP32 policy')
    with np.load(args.input, allow_pickle=False) as data:
        state, scene, wrist, noise = (data[k].copy() for k in ('state', 'scene', 'wrist', 'noise'))
        task = str(data['task'])
    noise = torch.from_numpy(noise).to(args.device)
    policy.reset()
    if args.device == 'mps':
        torch.mps.synchronize()
    latencies = []
    with torch.inference_mode():
        for index in range(17):
            start = time.perf_counter()
            batch = {'observation.state': torch.from_numpy(state), 'task': task}
            for key, image in (('observation.images.image', scene), ('observation.images.image2', wrist)):
                batch[key] = torch.from_numpy(image).permute(2, 0, 1).float() / 255.0
            batch = pre(batch)
            batch = {key: value.to(args.device) if torch.is_tensor(value) else value
                     for key, value in batch.items()}
            actions = post(policy.predict_action_chunk(batch, noise=noise)).cpu()
            if args.device == 'mps':
                torch.mps.synchronize()
            elapsed = time.perf_counter() - start
            if tuple(actions.shape) != (1, 50, 7) or not bool(torch.isfinite(actions).all()):
                raise ValueError('expected finite actions with shape (1, 50, 7)')
            latencies.append(elapsed)
            if index == 0:
                print(f'First inference: {elapsed:.3f}s', flush=True)
    samples = latencies[2:]
    args.output_dir.mkdir(parents=True, exist_ok=True)
    np.save(args.output_dir / f'{args.device}_actions.npy', actions.numpy())
    report = {
        'device': args.device, 'torch': str(torch.__version__), 'dtype': 'float32',
        'model': str(args.model.resolve()), 'vlm': str(args.vlm.resolve()),
        'input_sha256': hashlib.sha256(args.input.read_bytes()).hexdigest(),
        'mps_fallback_environment': os.environ.get('PYTORCH_ENABLE_MPS_FALLBACK'),
        'warmup': 2, 'measured_calls': len(samples), 'first_s': latencies[0],
        'median_s': statistics.median(samples), 'p90_sample_s': sorted(samples)[13],
        'min_s': min(samples), 'max_s': max(samples), 'sample_s': samples,
    }
    (args.output_dir / f'{args.device}.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    comparison_path = args.output_dir / 'comparison.json'
    comparison_path.unlink(missing_ok=True)
    other = 'cpu' if args.device == 'mps' else 'mps'
    other_report = args.output_dir / f'{other}.json'
    other_actions = args.output_dir / f'{other}_actions.npy'
    if other_report.exists() and other_actions.exists():
        previous = json.loads(other_report.read_text())
        if (previous.get('input_sha256') == report['input_sha256']
                and previous.get('model') == report['model'] and previous.get('vlm') == report['vlm']):
            delta = np.abs(actions.numpy() - np.load(other_actions, allow_pickle=False))
            comparison = {'max_abs': float(delta.max()), 'mean_abs': float(delta.mean()),
                          'rmse': float(np.sqrt(np.mean(delta ** 2)))}
            comparison_path.write_text(json.dumps(comparison, indent=2) + '\n')
            print('CPU/MPS difference:', json.dumps(comparison))
        else:
            print('Skipped comparison: input/model/VLM differs from the other run.')


if __name__ == '__main__':
    main()

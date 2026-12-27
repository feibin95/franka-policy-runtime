"""Continuous batch-1 SmolVLA inference on the Mac, without execution or pacing."""

import argparse
from importlib.metadata import version
import os
from pathlib import Path
import random
import subprocess
from time import perf_counter

import numpy as np
import torch

from run import (CACHE, MAIN, REVISION, ROOT, STATE, VLM_REV, WRIST, LeRobotPolicy,
                 batch_for, digest, environment, load_policy_components, save_json)


def fixed_input(path):
    """Capture once, outside all benchmarks. No predicted action enters the simulator."""
    if not path.exists():
        random.seed(42)
        np.random.seed(42)
        env, canonical = environment()
        try:
            env.init_state_id = 0
            raw, _ = env.reset(seed=42)
            np.savez(path, task=env.task_description, **canonical(raw))
        finally:
            env.close()
    with np.load(path, allow_pickle=False) as data:
        return {key: data[key] for key in (MAIN, WRIST, STATE)}, data['task'].item()


def measure(call, noises, warmup, *, sync_each):
    """Drain the MPS stream before and after every timed series."""
    for noise in noises[:warmup]:
        call(noise)
    torch.mps.synchronize()
    times, outputs = [], []
    begin = prev = perf_counter()
    for noise in noises[warmup:]:
        outputs.append(call(noise))
        if sync_each:
            torch.mps.synchronize()
            now = perf_counter()
            times.append(now - prev)
            prev = now
    torch.mps.synchronize()
    elapsed = perf_counter() - begin
    values = torch.cat(outputs).cpu().numpy()
    if values.shape != (len(outputs), 50, 7) or not np.isfinite(values).all():
        raise ValueError(f'invalid model output {values.shape}')
    if np.any(np.all(values[1:] == values[:-1], axis=(1, 2))):
        raise ValueError('consecutive predictions were identical despite fresh noise')
    result = dict(calls=len(outputs), seconds=elapsed, chunks_per_s=len(outputs) / elapsed,
                  ms_per_chunk=1000 * elapsed / len(outputs), output_sha256=digest(values))
    if times:
        result.update(min_ms=min(times)*1000, p50_ms=float(np.median(times)*1000),
                      p95_ms=float(np.percentile(times, 95)*1000),
                      max_ms=max(times)*1000, samples_s=times)
    return result


@torch.inference_mode()
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples', type=int, default=100)
    parser.add_argument('--warmup', type=int, default=5)
    parser.add_argument('--output', type=Path, default=ROOT / 'artifacts/phase06/inference-only')
    args = parser.parse_args()
    if args.samples < 2 or args.warmup < 1:
        parser.error('need at least two samples and one warmup')
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(4)
    torch.manual_seed(42)
    obs, task = fixed_input(args.output / 'input.npz')
    print('Fixed input', task, {key: v.shape for key, v in obs.items()})
    model = Path(os.getenv('VLA_MODEL_DIR', CACHE / f'smolvla-libero-{REVISION}'))
    vlm = Path(os.getenv('VLA_VLM_DIR', CACHE / f'smolvlm2-{VLM_REV}'))
    components = load_policy_components(model, 'mps', vlm)
    policy, pre, _ = components
    pipeline = LeRobotPolicy(*components, 'mps')
    pipeline.reset()
    ready = {k: v.to('mps') if torch.is_tensor(v) else v
             for k, v in pre(batch_for(obs, task)).items()}
    cfg = policy.config
    rng = torch.Generator().manual_seed(42)
    noise_cpu = [torch.randn(1, cfg.chunk_size, cfg.max_action_dim, generator=rng)
                 for _ in range(args.samples + args.warmup)]
    noise_gpu = [n.to('mps') for n in noise_cpu]

    def model_only(noise):
        return policy.predict_action_chunk(dict(ready), noise=noise)

    def processed(noise):
        return pipeline.predict_action_chunk(batch_for(obs, task), noise=noise)

    torch.mps.synchronize()
    start = perf_counter()
    first = model_only(noise_gpu[0])
    torch.mps.synchronize()
    cold = perf_counter() - start
    result = dict(chip=subprocess.check_output(['sysctl', '-n', 'machdep.cpu.brand_string'],
                                              text=True).strip(),
                  device='mps', torch=torch.__version__, lerobot=version('lerobot'),
                  model=str(model), dtype=str(next(policy.parameters()).dtype),
                  task=task, seed=42, hashes={k: digest(v) for k, v in obs.items()},
                  shape=list(first.shape), sampling_steps=cfg.num_steps, warmup=args.warmup,
                  cold_predict_s=cold)
    print('Cold call', cold, result['shape'], result['dtype'])
    for mode, call, noises, sync_each in [
        ('model_serial', model_only, noise_gpu, True),
        ('pipeline_serial', processed, noise_cpu, True),
        ('model_stream', model_only, noise_gpu, False),
    ]:
        pipeline.reset()
        result[mode] = measure(call, noises, args.warmup, sync_each=sync_each)
        print(mode, {k: v for k, v in result[mode].items() if k != 'samples_s'})
        save_json(args.output / 'benchmark.json', result)
    assert result['model_serial']['output_sha256'] == result['model_stream']['output_sha256']


if __name__ == '__main__':
    main()

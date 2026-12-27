"""Interleave model-only timings on real observations. Never create an environment."""

from argparse import ArgumentParser
from contextlib import nullcontext
from functools import lru_cache
import json
from pathlib import Path
from time import monotonic

import numpy as np
import torch

from scripts.wam import driver
from scripts.wam.single_frame import single_frame_encoder
from scripts.phase06 import run


def bench(source, output, repeat, *, trunk=False, fp16=False):
    if not torch.backends.mps.is_available():
        raise RuntimeError('MPS required')
    torch.set_num_threads(4)
    model = driver.load_model('mps', dtype=torch.float16 if fp16 else None)
    predict_actions = driver.ActionForward(model) if trunk else None
    raw_encode = model.encode_instruction
    cached = lru_cache(maxsize=1)(raw_encode)
    heads = set()
    handle = model.model.register_forward_hook(lambda _m, _i, result: heads.update(result))
    cases = ['return_future', 'actions_only', 'reuse_text', 'single_frame']
    if trunk:
        cases = ['single_frame', 'action_forward']
    samples = []
    # Use real recorded inputs at three different initial states. No policy actions are dispatched.
    fixtures = []
    for state in (0, 1, 5):
        folder = source / f'S-{state:02}-0-00/S/{state:02}'
        r = json.loads((folder / 'report.json').read_text())
        assert r['revision'] == driver.REVISION and r['code'] == driver.CODE
        with np.load(folder / 'first.npz') as record:
            obs = {k: record[k] for k in ('primary_image', 'wrist_image', 'proprio')}
            fixtures.append((state, obs, r['task'], record['osc_chunk'][0]))
    try:
        for i in range(-1, repeat):
            state, obs, text, reference = fixtures[max(0, i) % len(fixtures)]
            # Rotate runs to avoid always measuring the same option first.
            offset = i % len(cases) if i >= 0 else 0
            for case in cases[offset:] + cases[:offset]:
                model.encode_instruction = (
                    cached if trunk or case in ('reuse_text', 'single_frame') else raw_encode
                )
                heads.clear()
                returns_future = case == 'return_future'
                start = monotonic()
                fast = (
                    single_frame_encoder(model.vae.encoder)
                    if trunk or case == 'single_frame'
                    else nullcontext(0)
                )
                with fast as layers:
                    if case == 'action_forward':
                        result = predict_actions(obs, text)
                    else:
                        result = model.predict_action(obs, text, return_future=returns_future)
                actions = result[0] if returns_future else result
                elapsed = monotonic() - start
                # predict_action already produces de-normalized CPU NumPy commands.
                diff = float(np.max(np.abs(reference - actions)))
                assert actions.shape == (16, 7) and np.isfinite(actions).all()
                if not fp16:
                    np.testing.assert_array_equal(actions, reference)
                samples.append(
                    dict(
                        case=case,
                        layers=layers,
                        warmup=i < 0,
                        state=state,
                        outputs=sorted(heads),
                        elapsed_ms=elapsed * 1000,
                        max_abs_diff=diff,
                        gripper_changes=int(np.count_nonzero(actions[:, -1] != reference[:, -1])),
                        author_s=dict(model.last_timing),
                    )
                )
    finally:
        handle.remove()
        model.encode_instruction = raw_encode
    stats = {}
    for case in cases:
        values = [q['elapsed_ms'] for q in samples if q['case'] == case and not q['warmup']]
        stats[case] = dict(
            n=len(values), p50_ms=float(np.median(values)), p95_ms=float(np.percentile(values, 95))
        )
    report = dict(
        revision=driver.REVISION,
        code=driver.CODE,
        device=str(model.device),
        dtype=str(model.dtype),
        source=str(source),
        steps=0,
        summary=stats,
        text_cache=cached.cache_info()._asdict(),
        samples=samples,
    )
    output.parent.mkdir(exist_ok=True, parents=True)
    with output.open('x') as stream:
        json.dump(report, stream, indent=2)
    print(output, stats, report['text_cache'])


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--source', type=Path, default=run.ROOT / 'artifacts/phase11/bench-jUk4HeDV')
    parser.add_argument('--repeat', type=int, default=12)
    parser.add_argument('--trunk', action='store_true', help='Compare full and execution-only FP32 or FP16')
    parser.add_argument('--fp16', action='store_true', help='Report drift against recorded FP32 actions')
    args = parser.parse_args()
    bench(args.source, args.output, args.repeat, trunk=args.trunk, fp16=args.fp16)

"""One forward pass. The caller supplies plain arrays, never a simulator or a runner."""
from pathlib import Path
from time import monotonic

import numpy as np
from PIL import Image

from scripts.phase06 import run
from scripts.wam import driver


def preview(model, inputs, instruction: str, out: Path):
    from smolwam.preprocessing import preprocess_env_frame
    if not instruction.strip():
        raise ValueError('A preview needs the requested instruction')
    out.mkdir(exist_ok=False, parents=True)
    started = monotonic()
    actions, future = model.predict_action(inputs, instruction, return_future=True)
    if actions.shape != (16, 7) or not np.isfinite(actions).all():
        raise ValueError('Invalid preview action block')
    forecast = model.decode_future(future)
    for camera in ('primary', 'wrist'):
        key = camera + '_image'
        Image.fromarray(preprocess_env_frame(inputs[key])).save(out / f'{camera}-now.png')
        Image.fromarray(forecast[key]).save(out / f'{camera}-forecast.png')
    # A digest enables offline comparisons. No playable command or latent escapes.
    record = dict(backend='smolwam', revision=driver.REVISION, code=driver.CODE,
                  device=str(model.device), dtype=str(model.dtype), instruction=instruction,
                  text_source='cache' if instruction in model.text_cache else 'bert',
                  input_hashes={k: run.digest(v) for k, v in inputs.items()},
                  prediction_steps=len(actions), prediction_s=len(actions) / run.CONTROL_HZ,
                  action_shape=list(actions.shape), action_sha256=run.digest(actions),
                  inference_s=model.last_timing['total'], elapsed_s=monotonic() - started)
    run.save_json(out / 'forecast.json', record)
    return record

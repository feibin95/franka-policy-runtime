"""SmolWAM on the existing System 1 worker, scheduler and relative LIBERO OSC."""
from contextlib import nullcontext
from functools import lru_cache, partial
import os
import sys
from time import monotonic
from types import SimpleNamespace

import numpy as np
import torch

from scripts.phase06 import run
from scripts.wam.prepare import ROOT, REVISION, CODE, checksum
from scripts.wam.action_forward import ActionForward
from scripts.wam.single_frame import single_frame_encoder


def with_proprio(canonical, raw):
    # Keep phase06 images and state for video and audit. The policy needs the original xyzw.
    result = canonical(raw)
    state = raw['robot_state']
    result['wam.proprio'] = np.concatenate((state['gripper']['qpos'], state['eef']['pos'],
                                           state['eef']['quat']))
    return result


def environment(suite, task):
    env, canonical = run.environment(suite, task, size=256)
    return env, partial(with_proprio, canonical)


def prepare(obs, instruction):
    # LeRobot flips both axes. Undo the horizontal flip for the SmolWAM convention.
    return dict(primary_image=obs[run.MAIN][:, ::-1].copy(),
                wrist_image=obs[run.WRIST][:, ::-1].copy(),
                proprio=obs['wam.proprio'].copy()), instruction


def load_model(device, *, dtype=None):
    """Load the local policy without creating a worker, scheduler or action queue."""
    sys.path.insert(0, str(ROOT / 'upstream'))
    from smolwam import SmolWAM
    weights = ROOT / 'weights'
    os.environ['SMOLWAM_WAN_VAE'] = str(weights / 'wan/Wan2.1_VAE.pth')
    model = SmolWAM.from_pretrained(weights / 'smolwam', device=device, dtype=dtype)
    model.config.text_encoder = str(weights / 'bert')
    return model


class WamDriver(run.Driver):
    """Stateless over chunks. SmolWAM uses its own fixed noise."""
    def __init__(self, device, model=None, *, prefetch=False):
        self.model = model if model is not None else load_model(device)
        from smolwam.layout import CHUNK
        self.config = SimpleNamespace(chunk_size=CHUNK, n_action_steps=CHUNK, max_action_dim=None)
        self.first = None
        self.runtime = run.LiberoRuntime(self, prepare, prefetch=prefetch)
        self.runtime.check_prefix = True
        # After cropping R slots and dispatching one action, retain R slots for
        # the next prefetch: 2R + 1 <= CHUNK. A faster policy can request later.
        self.runtime.scheduler.max_prefetch_steps = (CHUNK - 1) // 2
        self.capture_forecast = False
        self.actions_only = ActionForward(self.model) if self.model.device.type == 'mps' else None
        self._text = lru_cache(maxsize=1)(self.model.encode_instruction)
        self.model.encode_instruction = self._text
        self._hook = self.model.model.register_forward_pre_hook(self._trace_text)

    def close(self):
        self.runtime.close(finalize=self._restore_model)

    def _restore_model(self):
        self._hook.remove()
        self.model.encode_instruction = self._text.__wrapped__
        self._text.cache_clear()

    def _trace_text(self, module, args):
        # Record the actual effective BERT features, including the precomputed-cache path.
        _, features, mask, _ = args
        self.encoded = features[0][mask[0]].float().cpu().numpy()

    def reset(self, metrics=None, seed=None):
        if metrics is not None:  # The worker also calls reset() when the epoch changes.
            metrics['language_blocks'] = []
            super().reset(metrics, seed)
            self._text.cache_clear()

    def predict_action_chunk(self, batch, *, noise=None):
        inputs, instruction = batch
        trace = self.metrics.get('block_trace')
        if trace is not None:
            start_step = self.runtime.completed
            started = monotonic()
        # Forecast latents are only exported by the explicit diagnostic entry points.
        forecast = self.capture_forecast and self.first is None
        hits = self._text.cache_info().hits
        encoder = (single_frame_encoder(self.model.vae.encoder)
                   if self.model.device.type == 'mps' else nullcontext(0))
        with encoder as layers:
            if self.actions_only is not None and not forecast:
                result = self.actions_only(inputs, instruction)
            else:
                result = self.model.predict_action(inputs, instruction, return_future=forecast)
        self.metrics['action_forward'] = self.actions_only is not None and not forecast
        actions = result[0] if forecast else result
        self.metrics['single_frame_convs'] = layers
        if trace is not None:
            # predict_action returns CPU NumPy commands after denormalization.
            trace['predictions'].append(dict(start_s=started, cpu_ready_s=monotonic(),
                start_step=start_step, ready_step=self.runtime.completed, raw_steps=len(actions),
                model_timing_s=dict(self.model.last_timing), return_future=forecast, decode_future_s=0.0))
            if 'requests' in trace:
                trace['predictions'][-1]['osc'] = actions.tolist()
        if actions.shape != (self.config.chunk_size, 7) or not np.isfinite(actions).all():
            raise ValueError('Invalid SmolWAM OSC predictions')
        self.metrics['latencies_s'].append(self.model.last_timing['total'])
        self.metrics['language_blocks'].append(dict(
            step=self.runtime.completed, text=instruction, tokens=len(self.encoded),
            source='cache' if instruction in self.model.text_cache else 'bert',
            text_reused=self._text.cache_info().hits > hits,
            embedding_sha256=run.digest(self.encoded)))
        if self.first is None:
            self.first = actions[None].copy()
            self.inputs = dict(**inputs, text_features=self.encoded)
            if forecast:
                self.inputs['future_latents'] = result[1].cpu().numpy()
        elif self.capture_forecast and self.runtime.completed == self.config.n_action_steps:
            # Real next observation for comparing against the first 16-step forecast.
            self.inputs.update(next_primary=inputs['primary_image'], next_wrist=inputs['wrist_image'])
        return torch.from_numpy(actions[None])


def load_runner(args, *, model=None, dtype=None):
    start = monotonic()
    supplied = model is not None
    if not supplied:
        model = load_model(args.device, dtype=dtype)
    runner = WamDriver(args.device, model=model, prefetch=getattr(args, 'prefetch', False))
    setup = dict(backend='smolwam', device=str(runner.model.device), reused_model=supplied, revision=REVISION, code=CODE,
                 load_s=monotonic() - start,
                 model_sha256=checksum(ROOT / 'weights/smolwam/model.safetensors'),
                 config_sha256=checksum(ROOT / 'weights/smolwam/config.json'),
                 chunk_size=runner.config.chunk_size, horizon=runner.config.n_action_steps,
                 proprio_dim=9, input_size=256, dtype=str(runner.model.dtype))
    print('CONFIG', setup)
    return runner, setup

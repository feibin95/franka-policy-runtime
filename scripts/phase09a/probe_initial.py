"""9A.1: capture the first settled main RGB with the local Phase 06 Mac environment."""

from datetime import datetime, timezone
from hashlib import sha256
import json
import os
from pathlib import Path
import random
import sys
from tempfile import mkdtemp

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / 'artifacts'
os.environ.update(MUJOCO_GL='cgl', HF_HUB_OFFLINE='1',
                  LIBERO_CONFIG_PATH=str(DATA / 'phase06/libero_config'))
sys.path.insert(0, str(DATA / 'phase06/sim-deps'))
from scripts.phase06 import run


def main():
    base = DATA / 'phase09a'
    base.mkdir(exist_ok=True)
    out = Path(mkdtemp(prefix='probe-', dir=base))
    print('OUTPUT', out, flush=True)
    index, seed = 0, 42
    env, canonical = run.environment()  # Same CGL setup and task as the B runner.
    from libero.libero.envs.env_wrapper import ControlEnv
    from lerobot.sim.integrations.libero import get_libero_dummy_action

    watched = (type(env).reset, ControlEnv.reset, ControlEnv.set_init_state, ControlEnv.step,
               canonical, run.load_policy_components, run.Driver.next_action,
               run.LeRobotPolicy.predict_action_chunk, run.LiberoRuntime.publish_action, type(env).step)
    calls = {f.__code__: f.__qualname__ for f in watched}
    counts = dict.fromkeys(calls.values(), 0)
    trace = []
    dummy = get_libero_dummy_action()

    def observe(frame, event, arg):
        if event != 'call' or frame.f_code not in calls:
            return
        name = calls[frame.f_code]
        counts[name] += 1
        caller = frame.f_back
        trace.append(f'{Path(caller.f_code.co_filename).name}:{caller.f_lineno} '
                     f'{caller.f_code.co_qualname} -> {name}')
        if frame.f_code is ControlEnv.step.__code__:
            assert np.array_equal(frame.f_locals['action'], dummy)
        if frame.f_code is ControlEnv.set_init_state.__code__:
            assert np.array_equal(frame.f_locals['init_state'], env._init_states[index])

    try:
        random.seed(seed)
        np.random.seed(seed)
        run.torch.manual_seed(seed)
        env.init_state_id = index
        sys.setprofile(observe)
        try:
            raw, _ = env.reset(seed=seed)
            rgb = canonical(raw)[run.MAIN]
        finally:
            sys.setprofile(None)
        assert counts['ControlEnv.step'] == env.num_steps_wait
        assert np.array_equal(rgb, raw['pixels']['image'][::-1, ::-1])
        path = out / 'initial.png'
        Image.fromarray(rgb).save(path)
        sim = env._env.sim
        record = dict(probe=out.name, captured_utc=datetime.now(timezone.utc).isoformat(),
                      suite=run.SUITE, task_id=env.task_id, initial_state_id=index, seed=seed,
                      camera=env.camera_name_mapping, image_key=run.MAIN, shape=list(rgb.shape),
                      dtype=str(rgb.dtype), png_sha256=sha256(path.read_bytes()).hexdigest(),
                      rgb_sha256=run.digest(rgb), initial_sha256=run.digest(env._init_states[index]),
                      settled_sha256=run.digest(sim.get_state().flatten()),
                      sim_time_s=round(float(sim.data.time), 6), control_hz=env.control_freq,
                      warmup_steps=counts['ControlEnv.step'], calls=counts, trace=trace)
    finally:
        env.close()
    record['closed'] = True
    (out / 'capture.json').write_text(json.dumps(record, indent=2) + '\n')
    print('CAPTURE', record['shape'], record['sim_time_s'], counts, 'closed')
    print('IMAGE', path)


if __name__ == '__main__':
    main()

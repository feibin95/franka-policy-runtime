"""Compare native input packing and effective language on one scene, no policy actions."""
from contextlib import closing
from pathlib import Path
from tempfile import mkdtemp

import numpy as np
from PIL import Image
import torch

from scripts.phase06 import run
from scripts.phase09b.metrics import TASK
from scripts.wam import driver


def main():
    torch.set_num_threads(4)
    out = Path(mkdtemp(prefix='probe-', dir=driver.ROOT))
    print('OUTPUT', out)
    env, canonical = driver.environment('libero_10', TASK)
    with closing(env):
        obs, meta = run.prepare_scene(env, canonical, 0, 42)
        inputs, _ = driver.prepare(obs, '')
        with closing(driver.WamDriver('mps')) as runner:
            runner.capture_forecast = True
            from smolwam.envs.libero import policy_observation
            from smolwam.preprocessing import preprocess_env_frame
            expected = policy_observation(env._env.env._get_observations())
            for key, array in inputs.items():
                np.testing.assert_array_equal(array, expected[key])
            results = []
            for i, text in enumerate((env.task_description, 'pick up the butter and place it in the basket',
                                      'pick up the cream cheese box and place it in the basket')):
                metrics = {'latencies_s': [], 'events': [], 'waits_s': [], 'pacing_sleep_s': 0.0}
                runner.reset(metrics, 42)
                runner.next_action(obs, text, 0, 0)  # Take a command for inspection only, never env.step.
                if i == 0:
                    future = runner.model.decode_future(torch.from_numpy(runner.inputs['future_latents']))
                    for key, image in future.items():
                        Image.fromarray(preprocess_env_frame(inputs[key])).save(out / f'{key}-now.png')
                        Image.fromarray(image).save(out / f'{key}-forecast.png')
                record = dict(**metrics['language_blocks'][0], shape=list(runner.first.shape),
                              action_sha256=run.digest(runner.first), latency_s=metrics['latencies_s'][0],
                              future_shape=list(runner.inputs['future_latents'].shape))
                print(record)
                results.append(record)
            assert len({r['embedding_sha256'] for r in results}) == 3
            assert run.digest(env._env.sim.get_state().flatten()) == meta['settled_sha256']
            run.save_json(out / 'probe.json', dict(records=results, observation_match=True,
                          settled_sha256=meta['settled_sha256'], steps=0))


if __name__ == '__main__':
    main()

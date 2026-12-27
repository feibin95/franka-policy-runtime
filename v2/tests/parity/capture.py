"""Capture a reproducible Python reference episode for native replay."""
import json
import os
import sys
import tempfile
from pathlib import Path

import numpy as np
import mujoco

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "python"))
from runtime_worker import Policy, Sim

out = ROOT / 'artifacts/native-parity'
out.mkdir(parents=True, exist_ok=True)
# Stage all outputs before replacing any current reference files.
with tempfile.TemporaryDirectory(prefix='.capture-', dir=out) as staging:
    stage = Path(staging)
    sim = Sim()
    try:
        model, data = sim.env.sim.model, sim.env.sim.data
        robot = sim.env.robots[0]
        warmup = {
            'qpos': data.qpos.copy(), 'qvel': data.qvel.copy(),
            'act': data.act.copy(), 'ctrl': data.ctrl.copy(), 'time': data.time,
            'qacc_warmstart': data.qacc_warmstart.copy(),
            'initial_joint': robot.controller.initial_joint.copy(),
            'gripper_current_action': robot.gripper.current_action.copy(),
        }
        (stage / 'scene.xml').write_text(model.get_xml())
        raw_model, raw_data = model._model, data._data
        mujoco.mj_saveModel(raw_model, str(stage / 'black-bowl.mjb'), None)
        spec = mujoco.mjtState.mjSTATE_INTEGRATION
        integration = np.empty(mujoco.mj_stateSize(raw_model, spec), dtype=np.float64)
        mujoco.mj_getState(raw_model, raw_data, integration, spec)
        integration.tofile(stage / 'integration.bin')
        np.savez(stage / 'warmup.npz', **warmup)
        for name, value in warmup.items():
            (stage / f'{name}.txt').write_text(
                ''.join(f'{float(x):.17g}\n' for x in np.atleast_1d(value)))
        policy = Policy()
        actions, states, scenes, wrists, successes = [], [], [], [], []

        def save_observation():
            obs = sim.observe({})
            states.append(obs['state'])
            scenes.append(np.frombuffer(obs['scene'], np.uint8).copy())
            wrists.append(np.frombuffer(obs['wrist'], np.uint8).copy())
            return obs

        for chunk in range(100):
            result = policy.predict(sim.observe({}))
            for action in result['actions']:
                save_observation()
                actions.append(action)
                step = sim.step({'action': action})
                successes.append(step['success'])
                if step['success'] or step['done']:
                    break
            print('steps', len(actions), 'success', successes[-1], flush=True)
            if successes[-1] or step['done']:
                break
        obs = save_observation()
        trajectory = {
            'actions': np.asarray(actions, dtype=np.float32),
            'states': np.asarray(states, dtype=np.float32),
            'scenes': np.asarray(scenes, dtype=np.uint8),
            'wrists': np.asarray(wrists, dtype=np.uint8),
            'successes': np.asarray(successes, dtype=np.uint8),
        }
        np.savez_compressed(stage / 'trajectory.npz', **trajectory, task=obs['task'])
        for name, value in trajectory.items():
            value.tofile(stage / f'{name}.bin')
        (stage / 'summary.json').write_text(json.dumps({
            'steps': len(actions), 'success': bool(successes[-1]),
            'done': bool(step['done']), 'device': os.environ.get('VLA_DEVICE', 'cpu'),
        }, indent=2) + '\n')
        if not successes[-1]:
            raise RuntimeError('reference episode did not succeed; existing baseline retained')
        for item in stage.iterdir():
            os.replace(item, out / item.name)
    finally:
        sim.close()

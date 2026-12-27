"""8.1: copy lossless camera frames and verify their provenance by replaying saved actions."""

from hashlib import sha256
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
from tempfile import mkdtemp

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / 'artifacts'
os.environ.update(MUJOCO_GL='cgl', HF_HUB_OFFLINE='1',
                  LIBERO_CONFIG_PATH=str(DATA / 'phase06/libero_config'))
sys.path[:0] = [str(DATA / 'phase06/sim-deps'), str(ROOT / 'scripts/phase06')]
from run import MAIN, WRIST, STATE, digest, environment


# The later 20hz/awake C/05 succeeded. Keep the historical B/C pair together.
SOURCES = ('phase07/rpent-nblhjlgg/B/00', 'phase06/paired/B/05', 'phase06/paired/C/05')


def sample(env, canonical, source, target):
    folder = DATA / source
    report = json.loads((folder / 'report.json').read_text())
    actions = np.load(folder / 'executed.npy', allow_pickle=False)
    target.mkdir()
    for original, name in [('main.png', 'initial.png'), ('last.png', 'current.png')]:
        shutil.copyfile(folder / original, target / name)
        assert (target / name).read_bytes() == (folder / original).read_bytes()

    index, seed = report['initial_state_id'], report['seed']
    if (report['suite'], report['task_id'], report['task']) != (
            'libero_spatial', env.task_id, env.task_description):
        raise ValueError(f'Wrong scene for {source}')
    if actions.shape != (report['steps'], 7) or not len(actions):
        raise ValueError(f'Incomplete actions for {source}')
    random.seed(seed)
    np.random.seed(seed)
    env.init_state_id = index
    raw, _ = env.reset(seed=seed)
    sim = env._env.sim
    first = canonical(raw)
    initial_success = bool(env._env.check_success())  # reset info alone is hard-coded false
    checks = {
        'initial_state': digest(env._init_states[index]) == report['initial_sha256'],
        'settled_state': digest(sim.get_state().flatten()) == report['settled_sha256'],
        'cameras_and_state': all(digest(first[k]) == report['observations'][k][-1]
                                 for k in (MAIN, WRIST, STATE)),
        'initial_pixels': np.array_equal(first[MAIN], np.asarray(Image.open(target / 'initial.png'))),
    }
    start = float(sim.data.time)
    for step, action in enumerate(actions, 1):
        raw, _, terminated, truncated, info = env.step(action.copy())
        if terminated or truncated or info['is_success']:
            break
    current = canonical(raw)[MAIN]
    success = bool(info['is_success'])
    elapsed = float(sim.data.time) - start
    checks.update(
        step=step == report['steps'] and abs(elapsed - report['simulation_s']) < 1e-6,
        current_pixels=np.array_equal(current, np.asarray(Image.open(target / 'current.png'))),
        outcome=success == report['success'] and success == bool(env._env.check_success())
                and report['status'] in ('success', 'exhausted') and not initial_success,
    )
    # Diagnostics only. Never derive success from a distance or pass these values to a model.
    objects = env._env.env.object_states_dict
    bowl, plate = objects['akita_black_bowl_1'], objects['plate_1']
    delta = bowl.get_geom_state()['pos'] - plate.get_geom_state()['pos']
    frames = int(subprocess.check_output([
        'ffprobe', '-v', 'error', '-count_frames', '-select_streams', 'v:0',
        '-show_entries', 'stream=nb_read_frames', '-of', 'csv=p=0', str(folder / 'episode.mp4')
    ], text=True))
    return dict(sample=target.name, source=source, task=report['task'], suite=report['suite'],
                task_id=report['task_id'], initial_state_id=index, seed=seed,
                initial_sha256=report['initial_sha256'], settled_sha256=report['settled_sha256'],
                initial_observations=report['observations'], actions_sha256=digest(actions),
                main_camera='agentview_image', warmup_steps=env.num_steps_wait,
                initial_step=0, initial_success=initial_success, step=report['steps'],
                video_frames=frames, video_count_matches=frames == report['steps'] + 1,
                report_status=report['status'], report_success=report['success'],
                replay_step=step, replay_success=success, replay_time_s=round(elapsed, 6),
                bowl_plate_xy_mm=round(float(np.linalg.norm(delta[:2])) * 1000, 2),
                bowl_plate_contact=bool(plate.check_contact(bowl)), bowl_above=bool(delta[2] >= 0),
                png_sha256={p.name: sha256(p.read_bytes()).hexdigest() for p in target.glob('*.png')},
                checks=checks, aligned=all(checks.values()))


def main():
    base = DATA / 'phase08'
    base.mkdir(exist_ok=True)
    out = Path(mkdtemp(prefix='samples-', dir=base))
    print('OUTPUT', out, flush=True)
    env, canonical = environment()
    rows = []
    try:
        for n, source in enumerate(SOURCES, 1):
            row = sample(env, canonical, source, out / f'{n:02d}')
            rows.append(row)
            print(source, row['replay_step'], row['replay_success'], row['checks'], flush=True)
    finally:
        env.close()
    b, c = rows[1:]
    same = {key: b[key] == c[key] for key in ('task', 'suite', 'task_id', 'initial_state_id',
            'seed', 'initial_sha256', 'settled_sha256', 'initial_observations', 'main_camera')}
    audit = dict(paired_checks=same, samples=rows)
    (out / 'alignment.json').write_text(json.dumps(audit, ensure_ascii=False, indent=2) + '\n')
    return 0 if all(same.values()) and all(row['aligned'] for row in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())

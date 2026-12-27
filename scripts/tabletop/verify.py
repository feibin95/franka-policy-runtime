"""Check a recorded seven-object tabletop run against its evidence files."""

import argparse
from hashlib import sha256
import json
from math import isclose
from pathlib import Path
from shutil import which
import subprocess


def require(condition, message):
    if not condition:
        raise ValueError(message)


def file_hash(path):
    digest = sha256()
    with path.open('rb') as file:
        for chunk in iter(lambda: file.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def verify_plan(plan, initial_hash):
    require(plan['accepted'] is True, 'Plan was not accepted')
    require(plan['image_sha256'] == initial_hash, 'Plan initial image hash mismatch')
    ordered = plan['targets']
    vocabulary = plan['object_vocabulary']
    require(len(ordered) == len(vocabulary) == len(set(ordered)) == 7
            and set(ordered) == set(vocabulary), 'Plan must contain all seven unique object IDs')
    sdk = plan['sdk']
    events = sdk['events']
    require([event['tool'] for event in events] == ['observe_scene', 'finish']
            and all(event['status'] == 'completed' for event in events),
            'Plan must contain completed observe_scene and finish calls in order')
    observed, finish = events
    require(observed['image_sha256'] == [initial_hash], 'Observed image hash mismatch')
    require(observed['completed_at_ms'] <= sdk['finish_started_ms'] <= finish['completed_at_ms'],
            'Plan observation and submission timestamps are out of order')
    require(plan['stop_reason'] == 'finish', 'Plan did not finish')
    for result in (finish['arguments'], plan['model_finish']):
        require(result['decision'] == 'plan' and result['targets'] == ordered
                and result['evidence'] == plan['evidence'] and result['evidence'].strip(),
                'Plan, finish arguments and planner result disagree')
    return ordered


def verify_episode(episode, targets, initial_hash, final_hash):
    steps = episode['steps']
    require(type(steps) is int and steps > 0, 'Episode step count must be a positive integer')
    require(episode['fps'] == 20 and episode['frames'] == steps + 1
            and isclose(episode['sim_s'], steps / 20, rel_tol=0, abs_tol=1e-8),
            'Episode duration or frame count disagrees with the 20 Hz step count')
    require(episode['initial_sha256'] == initial_hash and episode['final_sha256'] == final_hash,
            'Episode image hash mismatch')
    require(episode['success'] is True and episode['resets'] == 1 and episode['initial_inside'] == [],
            'Episode must start with an empty basket and succeed after one reset')

    visits = episode['visits']
    require([visit['target'] for visit in visits] == targets, 'Execution order differs from the plan')
    previous_end = 0
    settled = set()
    for visit in visits:
        target = visit['target']
        start, grasp, lift, release, end = (visit[f'{event}_step'] for event in
                                             ('start', 'grasp', 'lift', 'release', 'end'))
        require(all(type(step) is int for step in (start, grasp, lift, release, end))
                and previous_end + 1 == start <= grasp < lift < release < end <= steps,
                f'Invalid sequence of step numbers for {target}')
        settled.add(target)
        require(len(visit['settled']) == len(settled) and set(visit['settled']) == settled,
                f'Settled objects after {target} disagree with completed visits')
        previous_end = end
    require(episode['park_steps'] >= 24 and previous_end + episode['park_steps'] == steps,
            'Final withdrawal and hold must follow the last placement')

    final = episode['final']
    require(set(final) == set(targets), 'Final status must cover exactly the seven planned objects')
    for target, state in final.items():
        require(state['inside'] is True and state['released'] is True
                and type(state['stable_steps']) is int and state['stable_steps'] >= 5,
                f'{target} was not released and stable in the basket for five steps')


def verify(directory, *, ffprobe=False):
    initial_hash = file_hash(directory / 'initial.png')
    final_hash = file_hash(directory / 'final.png')
    plan = json.loads((directory / 'plan.json').read_text())
    episode = json.loads((directory / 'episode.json').read_text())
    targets = verify_plan(plan, initial_hash)
    require(episode['request'] == plan['request'], 'Request differs from the plan')
    verify_episode(episode, targets, initial_hash, final_hash)

    video = Path(episode['video'])
    require(not video.is_absolute() and '..' not in video.parts and video.suffix.lower() == '.mp4',
            'Episode must reference an MP4 inside the evidence directory')
    video = directory / video
    require(file_hash(video) == episode['video_sha256'], 'Episode video hash mismatch')
    probe = which('ffprobe') if ffprobe else None
    if probe:
        frames = subprocess.check_output(
            [probe, '-v', 'error', '-select_streams', 'v:0', '-count_frames',
             '-show_entries', 'stream=nb_read_frames', '-of', 'csv=p=0', str(video.resolve())],
            text=True,
        )
        require(int(frames.strip()) == episode['frames'], 'Decoded MP4 frame count mismatch')
    return episode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--ffprobe', action='store_true', help='Check decoded frame count if ffprobe is installed')
    args = parser.parse_args()
    try:
        episode = verify(args.directory, ffprobe=args.ffprobe)
    except (OSError, KeyError, TypeError, ValueError, subprocess.CalledProcessError) as exc:
        parser.exit(1, f'Verification failed: {exc}\n')
    print(f"Verified {episode['episode_id']}: seven objects, {episode['steps']} steps, {episode['frames']} frames")


if __name__ == '__main__':
    main()

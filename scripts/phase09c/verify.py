"""Read-only checks of saved Phase 09C/09D evidence; no simulator or planner imports."""

import argparse
from hashlib import sha256
import json
import re
from math import dist, isclose
from pathlib import Path
import subprocess

OBJECTS = {'butter', 'cream_cheese'}


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def load(path):
    return json.loads(path.read_text())


def image(path, expected):
    require(sha256(path.read_bytes()).hexdigest() == expected, f'{path.name}: image digest')


def close(a, b):
    return isclose(a, b, abs_tol=1e-8, rel_tol=0)


def physical(result, report, phase_d=False):
    metrics = report['object_metrics']
    target = result['target']
    other = (OBJECTS - {target}).pop()
    require(metrics['initial_valid'] and metrics['target'] == target
            and metrics['other'] == other, 'object target and initial state')
    require({tuple(goal) for goal in metrics['original_goal_predicates']} ==
            {('in', name + '_1', 'basket_1_contain_region') for name in OBJECTS},
            'native two-object goal')
    samples = metrics['steps']
    require(len(samples) == result['steps'] + 1, 'physical sample count')
    require(samples[0] == metrics['initial'] and samples[-1] == metrics['final'],
            'physical sample endpoints')
    require(metrics['thresholds'] == dict(lift_m=0.03, max_linear_m_s=0.03,
            max_angular_rad_s=0.5, stable_steps=5), 'object scoring thresholds')
    for sample, boundary in ((samples[0], result['before']), (samples[-1], result['after'])):
        require(sample['basket_position_m'] == boundary['basket_position_m'], 'basket boundary')
        for name, state in boundary['objects'].items():
            require(all(sample['objects'][name][key] == value for key, value in state.items()),
                    f'{name}: physical boundary')
    streak = 0
    stable_steps = dict.fromkeys(OBJECTS, 0)
    touches = set()
    success_step = None
    for step, sample in enumerate(samples):
        require(sample['step'] == step and set(sample['objects']) == OBJECTS, 'physical step sequence')
        states = sample['objects']
        for name, state in states.items():
            released = state['in_basket'] and not state['gripper_contact']
            stable = released and state['linear_speed_m_s'] <= 0.03 and state['angular_speed_rad_s'] <= 0.5
            require(state['released_in_basket'] == released and state['stable_in_basket'] == stable,
                    f'{name}: release/stability at step {step}')
        if step == 0:
            continue
        for name, state in states.items():
            stable_steps[name] = stable_steps[name] + 1 if state['stable_in_basket'] else 0
        if phase_d:
            contacts = sample['contacts']
            require(isinstance(contacts, list) and len(contacts) == len(set(contacts))
                    and all((name + '_1' in contacts) == state['gripper_contact']
                            for name, state in states.items()), 'measured gripper contacts')
            touches.update(contacts)
        condition = states[target]['released_in_basket'] and (
            states[other]['released_in_basket'] if result['call'] >= 2 else not states[other]['in_basket'])
        stable = condition and states[target]['stable_in_basket'] and (
            result['call'] == 1 or states[other]['stable_in_basket'])
        streak = streak + 1 if stable else 0
        require(sample['target_condition'] == condition and sample['target_stable_steps'] == streak,
                f'target criterion at step {step}')
        if streak >= 5 and success_step is None:
            success_step = step
    require(metrics['success_step'] == success_step and metrics['success'] == (streak >= 5)
            and report['target_success'] == metrics['success'] == result['target_success'],
            'independent target outcome')
    require(result['both_in_basket'] == all(s['in_basket'] for s in states.values())
            and result['native_success'] == report['success'], 'two-object outcome')
    contacts = set(samples[-1]['contacts']) if phase_d else set()
    return stable_steps, contacts, touches


def sdk_check(record, calls, initial):
    sdk = record['sdk']
    require(bool(sdk['thread_id']), 'SDK thread id')
    timeline = [item for item in sdk['timeline'] if 'tool' in item]
    events = sdk['events']
    tools = [item['tool'] for item in timeline]
    expected = (['inspect_scene'] if initial else []) + ['execute_vla'] * len(calls) + ['finish']
    # A rejected finish may be corrected by the model. Report it separately and
    # never allow another scene inspection, movement, or a second accepted finish.
    corrected = tools == expected + ['finish']
    if corrected:
        require(len(events) == len(timeline) and events[-2]['status'] == 'failed'
                and events[-1]['status'] == 'completed', 'duplicate or unconfirmed finish')
    else:
        require(tools == expected, f'SDK tool sequence {tools}')
    require(len(events) in (len(timeline) - 1, len(timeline)), 'SDK completion count')
    images = ([initial['image_sha256']] if initial else []) + [
        r['after']['image_sha256'] for r in calls]
    for index, completed in enumerate(events):
        started = timeline[index]
        require(completed['tool'] == started['tool'] and completed['id'] == started['id']
                and completed['arguments'] == started['args'] and
                (completed['status'] == 'completed' or started['tool'] == 'finish'),
                'SDK start/completion identity')
        require(started['started_ms'] <= completed['completed_at_ms'], 'SDK completion time')
        if index + 1 < len(timeline):
            require(completed['completed_at_ms'] <= timeline[index + 1]['started_ms'],
                    'SDK tools overlap')
        if index < len(images):
            require(completed['image_sha256'] == [images[index]], 'SDK image receipt')
        else:
            require(not completed['image_sha256'], 'finish image')
    if initial:
        require(timeline[0]['args'] == {}, 'inspect arguments')
    for index, result in enumerate(calls, start=1):
        args = timeline[index]['args']
        if 'recovery_enabled' in record:
            visible = {'target_visible', 'basket_visible'}
            require(set(args) <= {'instruction'} | visible
                    and args.get('instruction') == result['instruction']
                    and all(type(args[key]) is bool for key in visible & args.keys())
                    and (index < 3 or all(args.get(key) is True for key in visible)),
                    'SDK execute_vla arguments and visibility')
        else:
            require(args == {'instruction': result['instruction']}, 'SDK execute_vla arguments')
    finish = timeline[-1]['args']
    finish_status = (events[-1]['status'] if len(events) == len(timeline) else 'started_only')
    require(sdk['finish_started_ms'] == timeline[-1]['started_ms'], 'SDK finish start time')
    if record['model_finish']:
        require(finish.get('summary') == record['model_finish']['summary'] and
                finish.get('status') == record['model_finish']['status'], 'SDK finish arguments')
    else:
        require(finish_status != 'completed' and '待核实' in record['reply'],
                'missing finish receipt must have an uncertain user reply')
    verified = verified_outcome(record, calls)
    require(record['verified_all'] == verified, 'planner outcome')
    require((finish.get('status') == 'success') == verified or
            record['reply'] != finish.get('summary'), 'unqualified planner claim')
    return 'corrected_after_rejection' if corrected else finish_status


def verified_outcome(record, calls):
    if 'recovery_enabled' in record:
        return bool(calls and calls[-1]['native_success']
                    and all(n >= 5 for n in calls[-1]['stable_steps'].values()))
    return bool(calls and len(calls) == 2 and calls[-1]['native_success']
                and calls[-1]['both_in_basket'] and calls[-1]['target_success'])


def verify(root):
    record = load(root / 'episode.json')
    calls = record['calls']
    phase_d = 'recovery_enabled' in record or 'interrupt_second' in record
    if phase_d:
        require(record['backend'] in ('smolwam', 'smolvla') and type(record['recovery_enabled']) is bool
                and type(record['interrupt_second']) is bool, 'recovery configuration')
    recovery = record['recovery_enabled'] if phase_d else False
    require(record['episode_id'] == root.name and len(calls) <= (3 if recovery else 2),
            'episode identity/count')
    require(record['mode'] in ('fixed_script', 'rpent'), 'episode mode')
    scene = load(root / 'scene.json') if (root / 'scene.json').exists() else None
    initial = scene['initial'] if scene else None
    if scene:
        require(scene['episode_id'] == root.name and initial['global_step'] == 0, 'scene identity')
        image(root / 'initial.png', initial['image_sha256'])
        require(set(initial['objects']) == OBJECTS and all(not v['in_basket'] and not
                v['gripper_contact'] for v in initial['objects'].values()), 'initial objects')
    previous = initial
    global_step = 0
    targets = set()
    for number, result in enumerate(calls, start=1):
        cmd = load(root / f'command-{number}.json')
        report = load(root / f'call-{number}/B/00/report.json')
        require(load(root / f'result-{number}.json') == result, 'independent result')
        require(all(cmd[k] == result[k] == report[k] for k in ('episode_id', 'call'))
                and result['call'] == number, 'call identity')
        if number == 3:
            require(recovery and calls[1]['can_continue'] and cmd['visibility_confirmed'] is True
                    and cmd['target'] == result['target']
                    and {result['target']} == {name for name, state in previous['objects'].items()
                                              if not state['in_basket']},
                    'confirmed recovery target')
        else:
            require(cmd['target'] == result['target'] and result['target'] in OBJECTS - targets,
                    'distinct single-object targets')
        targets.add(result['target'])
        require(cmd['instruction'] == result['instruction'] == report['task'], 'instruction identity')
        match = re.fullmatch(r'pick up the ([a-z -]+?) and (?:place|put) it (?:in|into) the basket[.]?',
                             cmd['instruction'].strip().lower())
        require(match and match[1].removesuffix(' box').replace('-', ' ').replace(' ', '_') ==
                result['target'], 'instruction/object binding')
        language = report['language_blocks']
        events = report['events']
        require(bool(language) and len(language) == len(events), 'measured language blocks')
        require(report.get('backend', 'smolvla') == record.get('backend', 'smolvla'),
                'requested backend differs from the policy that ran')
        if report.get('backend') == 'smolwam':
            require(record['backend'] == 'smolwam' and report['chunk_size'] == report['horizon'] == 16,
                    'SmolWAM action window')
            require(all(block['text'] == cmd['instruction'] and block['tokens'] > 0
                        and block['step'] == event['request_step'] and len(block['embedding_sha256']) == 64
                        for block, event in zip(language, events)), 'measured SmolWAM language')
            require(len({b['embedding_sha256'] for b in language}) == 1, 'instruction changed within call')
        else:
            require(all(block['text'] == cmd['instruction'] + '\n' and block['ids']
                        and block['step'] == event['request_step'] and len(block['noise_sha256']) == 64
                        for block, event in zip(language, events)), 'measured language and inference sequence')
        require(result['before'] == previous == report['before_policy'], 'continuous scene boundary')
        before, after = result['before'], result['after']
        require(before['pid'] == after['pid'] and before['pid'] == initial['pid'], 'simulator process')
        require(cmd['image_sha256'] == before['image_sha256'], 'command frame')
        image(root / f'before-{number}.png', before['image_sha256'])
        image(root / f'after-{number}.png', after['image_sha256'])
        require(report['initial_sha256'] == scene['initial_sha256'] and
                report['settled_sha256'] == before['state_sha256']
                and report['observations']['observation.images.image'][-1] == before['rgb_sha256']
                and report['observations']['observation.images.image2'][-1] == before['wrist_sha256'],
                'report starting state and camera digests')
        steps = result['steps']
        require(result['budget'] == report['budget'] == min(cmd['budget'], 280, scene['total_budget'] - global_step)
                and 1 <= cmd['budget'] <= 280 and 0 < steps <= result['budget'], 'step budget')
        if phase_d and number == 2 and record['interrupt_second']:
            require(cmd['budget'] == 5 and result['budget'] == min(5, scene['total_budget'] - global_step),
                    'injected second-call budget')
        if number == 3:
            require(result['budget'] == min(280, scene['total_budget'] - global_step),
                    'recovery step budget')
        require(before['global_step'] == report['global_start'] == global_step
                and steps == report['steps'] == len(report['dispatch_s']), 'step count')
        global_step += steps
        require(after['global_step'] == result['global_step'] == global_step, 'global step')
        require(report['frequency'] == 20 and close(report['initial_sim_s'], before['sim_time_s'])
                and close(after['sim_time_s'] - before['sim_time_s'], steps / 20)
                and close(report['simulation_s'], steps / 20), 'physical clock')
        require(result['queue_after'] == result['pending'] == report['queue_after_stop'] ==
                report['pending_after_stop'] == 0 and result['epoch'] == number and
                all(event['epoch'] == number and 0 <= event['activation_step'] < steps for event in events)
                and events[0]['request_step'] == events[0]['activation_step'] == 0, 'queue and epoch')
        stable_steps, contacts, touches = physical(result, report, phase_d)
        require(result['terminated'] == report['terminated'] and result['truncated'] == report['truncated'],
                'termination flags')
        allowed = (number == 1 and result['target_success'] and not result['native_success']
                   and not result['both_in_basket'] and not result['terminated'] and
                   not result['truncated'] and global_step < scene['total_budget'])
        if result['both_in_basket'] or result['native_success']:
            expected_stop = ('both_in_one_call' if number == 1 else 'both_in_basket') if (
                result['both_in_basket'] and result['native_success']) else 'conflicting_evidence'
        elif report['status'] == 'exhausted':
            expected_stop = 'total_budget' if global_step == scene['total_budget'] else 'call_budget'
        else:
            expected_stop = report['status']
        require(result['stop'] == expected_stop, 'recorded stop cause')
        if phase_d:
            require(result['stable_steps'] == stable_steps
                    and type(result['gripper_empty']) is bool
                    and result['gripper_empty'] == (not contacts)
                    and result['contacts'] == sorted(contacts)
                    and result['touches'] == sorted(touches),
                    'independent recovery physical evidence')
            require(type(result['order_allowed']) is bool
                    and (recovery or result['order_allowed']), 'recovery order allowance')
            require(result['remaining_steps'] == scene['total_budget'] - global_step,
                    'remaining step budget')
            require(close(result['moved_m'], dist(before['robot_state'][:3], after['robot_state'][:3])),
                    'measured robot movement')
            require(type(result['recovery_left']) is int
                    and result['recovery_left'] == int(recovery and number < 3), 'recovery allowance')
            outside = {name for name, state in after['objects'].items() if not state['in_basket']}
            safe = (number == 2 and expected_stop == 'call_budget'
                    and steps == result['budget'] and not result['native_success']
                    and not result['terminated'] and not result['truncated']
                    and global_step < scene['total_budget'] and not contacts
                    and outside == {result['target']}
                    and stable_steps[calls[0]['target']] >= 5)
            interrupted = bool(record['interrupt_second'] and safe and not touches
                               and dist(before['robot_state'][:3], after['robot_state'][:3]) > 0.001)
            require(type(result['interrupted']) is bool and result['interrupted'] == interrupted,
                    'independent interruption evidence')
            if number == 2:
                allowed = bool(recovery and safe and result['order_allowed']
                               and (not record['interrupt_second'] or interrupted))
        require(result['can_continue'] == allowed, 'continuation decision')
        if not allowed:
            require(number == len(calls), 'motion after stop')
        previous = after
    require({p.name for p in root.glob('command-*.json')} ==
            {f'command-{i}.json' for i in range(1, len(calls) + 1)}, 'unexpected commands')
    require({p.name for p in root.glob('result-*.json')} ==
            {f'result-{i}.json' for i in range(1, len(calls) + 1)}, 'unexpected results')
    if calls:
        frames = subprocess.check_output(['ffprobe', '-v', 'error', '-count_frames', '-select_streams',
                                          'v:0', '-show_entries', 'stream=nb_read_frames',
                                          '-of', 'default=noprint_wrappers=1:nokey=1',
                                          str(root / 'episode.mp4')], text=True).strip()
        require(int(frames) == global_step + 1, 'single video frame count')
    if phase_d and 'verified_all' in record:
        require(record['verified_all'] == verified_outcome(record, calls), 'episode outcome')
    sdk_finish = None
    if record['mode'] == 'rpent':
        planner = load(root / 'planner.json')
        require(all(record[k] == v for k, v in planner.items()), 'planner and episode record')
        sdk_finish = sdk_check(record, calls, initial)
    audit = 'WARN' if sdk_finish == 'corrected_after_rejection' else 'PASS'
    print(f'{audit} {root.name} mode={record["mode"]} calls={len(calls)} steps={global_step} '
          f'stops={[r["stop"] for r in calls]} sdk_finish={sdk_finish} '
          f'objects={ {k: v["stable_in_basket"] for k, v in previous["objects"].items()} if previous else {}} '
          'evidence consistency only')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episodes', nargs='+', type=Path)
    args = parser.parse_args()
    failed = False
    for root in args.episodes:
        try:
            verify(root)
        except (ValueError, KeyError, OSError, IndexError, TypeError, subprocess.CalledProcessError) as exc:
            print(f'FAIL {root}: {exc}')
            failed = True
    raise SystemExit(int(failed))


if __name__ == '__main__':
    main()

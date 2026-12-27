"""Compare phase06 episodes and aggregate inference, scheduling and timing metrics."""

import argparse
import json
from pathlib import Path

import numpy as np


TOLERANCE = 1e-5
SHARED = ('task', 'model_sha256', 'revision', 'control_mode', 'budget',
          'horizon', 'chunk_size', 'frequency', 'wall_frequency')
INITIAL = ('initial_state_id', 'seed', 'initial_sha256', 'settled_sha256')
OBSERVATIONS = ('observation.images.image', 'observation.images.image2', 'observation.state')
TENSORS = ('normalized_chunk', 'observation.state', 'observation.images.camera1',
           'observation.images.camera2', 'observation.language.tokens',
           'observation.language.attention_mask')


def latency_stats(values):
    return {'count': len(values), 'median_s': float(np.median(values)) if values else None,
            'p95_s': float(np.percentile(values, 95)) if values else None}


def summarize(reports):
    records = list(reports.values())
    latencies = [value for report in records for value in report['latencies_s']]
    cold = records[0]['latencies_s'][:1] if records else []
    stable = latencies[len(cold):]
    steps = sum(report['steps'] for report in records)
    wall = sum(report['wall_s'] for report in records)
    waits = [value for report in records for value in report['waits_s']]
    # Never count model loads or resets between two different episodes as step gaps.
    intervals = [float(dt) for r in records for dt in np.diff(r['dispatch_s'])]
    return {
        'success': sum(report['success'] is True for report in records),
        'total': len(records),
        'steps': steps,
        'simulation_s': sum(report['simulation_s'] for report in records),
        'wall_s': wall,
        'wall_s_per_step': wall / steps if steps else None,
        'load_s': records[0]['load_s'] if records else None,
        'latencies_s': latency_stats(latencies),
        'cold_inference_s': cold[0] if cold else None,
        'stable_latencies_s': latency_stats(stable),
        'wait_count': len(waits),
        'wait_s': sum(waits),
        'pacing_sleep_s': sum(r['pacing_sleep_s'] for r in records),
        'dispatch_intervals': {**latency_stats(intervals), 'min_s': min(intervals, default=None)},
        'episodes': {f'{index:02d}': {key: report[key] for key in
                     SHARED + INITIAL + ('observations', 'success', 'status', 'steps', 'simulation_s', 'wall_s', 'load_s',
                      'latencies_s', 'waits_s', 'pacing_sleep_s', 'dispatch_s')} for index, report in reports.items()},
    }


def valid_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and np.isfinite(value) and value >= 0


def load_episode(directory, group, index, mismatches):
    label = f'{group}/{index:02d}'
    try:
        report = json.loads((directory / 'report.json').read_text())
        for key in SHARED + INITIAL:
            if report[key] is None or report[key] == '':
                raise ValueError(f'missing {key}')
        if report['group'] != group or report['initial_state_id'] != index:
            raise ValueError('group or initial_state_id does not match directory')
        if type(report['seed']) is not int:
            raise ValueError('seed must be an integer')
        for key in ('budget', 'horizon', 'chunk_size', 'frequency'):
            if type(report[key]) is not int or report[key] <= 0:
                raise ValueError(f'invalid {key}')
        if report['horizon'] > report['chunk_size']:
            raise ValueError('horizon exceeds chunk_size')
        for key in OBSERVATIONS:
            observation = report['observations'][key]
            if len(observation) != 5 or not isinstance(observation[-1], str) or not observation[-1]:
                raise ValueError(f'invalid observation metadata for {key}')
        if type(report['success']) is not bool:
            raise ValueError('invalid success flag')
        status = report['status']
        if status not in ('success', 'terminated', 'exhausted') or report['success'] != (status == 'success'):
            mismatches.append(f'{label}: inconsistent or incomplete status {status!r}')
        for key in ('steps', 'simulation_s', 'wall_s', 'load_s', 'pacing_sleep_s'):
            if not valid_number(report[key]):
                raise ValueError(f'invalid {key}')
        if type(report['steps']) is not int or report['steps'] > report['budget']:
            raise ValueError('invalid step count')
        if report['wall_frequency'] != 20 or report['frequency'] != 20:
            raise ValueError('expected 20 Hz in both simulation and wall time')
        stamps = report['dispatch_s']
        if (not isinstance(stamps, list) or len(stamps) != report['steps']
                or not all(valid_number(t) and t <= report['wall_s'] for t in stamps)):
            raise ValueError('invalid dispatch timestamps')
        if np.any(np.diff(stamps) < 1 / report['wall_frequency'] - 1e-9):
            mismatches.append(f'{label}: dispatch interval below 50 ms')
        if not np.isclose(report['simulation_s'], report['steps'] / report['frequency'], atol=1e-7, rtol=0):
            mismatches.append(f'{label}: simulation time differs from actual steps')
        if group != 'A' and 'events' in report:
            end = 0
            for event in report['events']:
                request, activation = event['request_step'], event['activation_step']
                if not (request <= event['return_step'] <= activation <= end
                        and event['first_index'] == activation - request
                        and event['old_remaining'] == end - activation
                        and event['request_queue'] == end - request
                        and event['length'] == report['horizon']
                        and (group != 'B' or request == end)):
                    mismatches.append(f'{label}: bad alignment at step {activation}')
                end = activation + event['length']
            if not report['events'] or end < report['steps']:
                mismatches.append(f'{label}: no window for final step')
        for key in ('latencies_s', 'waits_s'):
            if not isinstance(report[key], list) or not all(map(valid_number, report[key])):
                raise ValueError(f'invalid {key}')
    except (OSError, ValueError, TypeError, KeyError) as error:
        mismatches.append(f'{label}: invalid report: {error}')
        return None, None, None

    tensors = None
    executed = None
    try:
        with np.load(directory / 'first.npz', allow_pickle=False) as data:
            tensors = {key: data[key] for key in data.files}
        if set(TENSORS) - tensors.keys():
            raise ValueError(f'missing tensors {sorted(set(TENSORS) - tensors.keys())}')
        for key, array in tensors.items():
            if not array.size or not np.isfinite(array).all():
                raise ValueError(f'{key} is empty or nonfinite')
        if tensors['normalized_chunk'].shape != (1, report['chunk_size'], 7):
            raise ValueError('normalized_chunk shape does not match configured chunk_size')
    except (OSError, ValueError, TypeError, KeyError) as error:
        mismatches.append(f'{label}: invalid first.npz: {error}')
        tensors = None
    try:
        executed = np.load(directory / 'executed.npy', allow_pickle=False)
        if executed.shape != (report['steps'], 7) or not executed.size or not np.isfinite(executed).all():
            raise ValueError('expected nonempty finite steps×7 array matching report')
    except (OSError, ValueError, TypeError, KeyError) as error:
        mismatches.append(f'{label}: invalid executed.npy: {error}')
        executed = None
    return report, tensors, executed


def compare_array(left, right, label, mismatches):
    result = {'left_shape': list(left.shape), 'right_shape': list(right.shape), 'max_abs_diff': None}
    if left.shape != right.shape:
        mismatches.append(f'{label}: shape mismatch {left.shape} vs {right.shape}')
    elif not left.size:
        mismatches.append(f'{label}: empty array')
    else:
        difference = float(np.max(np.abs(left.astype(np.float64) - right.astype(np.float64))))
        if np.isfinite(difference):
            result['max_abs_diff'] = difference
        if not np.isfinite(difference) or difference > TOLERANCE:
            mismatches.append(f'{label}: max_abs_diff {difference} exceeds {TOLERANCE}')
    return result


def compare(root, groups, ids):
    mismatches = []
    episodes = {}
    for group in groups:
        episodes[group] = {
            index: load_episode(root / group / f'{index:02d}', group, index, mismatches)
            for index in ids
        }

    reports = {group: {index: entry[0] for index, entry in entries.items() if entry[0] is not None}
               for group, entries in episodes.items()}
    baseline = next((report for entries in reports.values() for report in entries.values()), None)
    for group, entries in reports.items():
        if len({report['initial_sha256'] for report in entries.values()}) != len(entries):
            mismatches.append(f'{group}: initial states are not distinct')
        for index, report in entries.items():
            for key in (*SHARED, 'config_sha256', 'delay_ms', 'suite', 'task_id', 'controller',
                        'versions', 'device', 'render'):
                if key in baseline and report.get(key) != baseline[key]:
                    mismatches.append(f'{group}/{index:02d}: {key} differs from baseline')

    pairs = {}
    for i, left_group in enumerate(groups):
        for right_group in groups[i+1:]:
            pair = {}
            for index in ids:
                left, left_tensors, left_actions = episodes[left_group][index]
                right, right_tensors, right_actions = episodes[right_group][index]
                label = f'{left_group}/{right_group}/{index:02d}'
                result = {}
                pair[f'{index:02d}'] = result
                if left is None or right is None:
                    continue
                for key in INITIAL:
                    if left[key] != right[key]:
                        mismatches.append(f'{label}: {key} mismatch')
                for key in OBSERVATIONS:
                    if left['observations'][key] != right['observations'][key]:
                        mismatches.append(f'{label}: {key} observation metadata/hash mismatch')
                if left_tensors is not None and right_tensors is not None:
                    if left_tensors.keys() != right_tensors.keys():
                        mismatches.append(f'{label}: first.npz tensor keys mismatch')
                    result['first'] = {key: compare_array(left_tensors[key], right_tensors[key],
                                                         f'{label}/{key}', mismatches)
                                       for key in sorted(left_tensors.keys() & right_tensors.keys())}
                if {left_group, right_group} == {'A', 'B'} and left_actions is not None and right_actions is not None:
                    result['full_run_equal'] = np.array_equal(left_actions, right_actions)
                    result['executed_prefix'] = compare_array(
                        left_actions[:left['horizon']], right_actions[:right['horizon']],
                        f'{label}/executed_prefix', mismatches)
            pairs[f'{left_group}/{right_group}'] = pair

    summaries = {group: summarize(entries) for group, entries in reports.items()}
    for summary in summaries.values():
        summary['total'] = len(ids)
    bc = {group: {key: summaries[group][key] for key in ('wall_s', 'wall_s_per_step')}
          for group in ('B', 'C') if group in summaries}
    return {'groups': summaries, 'ids': ids, 'tolerance': TOLERANCE, 'pairs': pairs,
            'B_C_timing': bc, 'matched': not mismatches, 'mismatches': mismatches}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--groups', nargs='+', choices=('A', 'B', 'C'), default=['A', 'B', 'C'])
    parser.add_argument('--ids', nargs='+', type=int, default=list(range(10)))
    args = parser.parse_args()
    if len(set(args.groups)) != len(args.groups) or len(set(args.ids)) != len(args.ids) or min(args.ids) < 0:
        parser.error('groups and ids must be unique, ids nonnegative')
    result = compare(args.root, args.groups, args.ids)
    args.root.mkdir(parents=True, exist_ok=True)
    (args.root / 'comparison.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    print('Group Success Steps Sim(s) Wall(s) Wall/step(s) Load(s) Cold(s) Stable P50/P95(s) Waits/seconds Sleep(s) GapMin/Median(s)')
    def fmt(value):
        return '-' if value is None else f'{value:.4f}'
    for group, summary in result['groups'].items():
        lat = summary['stable_latencies_s']
        gaps = summary['dispatch_intervals']
        print(group, f"{summary['success']}/{summary['total']}", summary['steps'],
              fmt(summary['simulation_s']), fmt(summary['wall_s']), fmt(summary['wall_s_per_step']),
              fmt(summary['load_s']), fmt(summary['cold_inference_s']),
              f"{fmt(lat['median_s'])}/{fmt(lat['p95_s'])}",
              f"{summary['wait_count']}/{fmt(summary['wait_s'])}", fmt(summary['pacing_sleep_s']),
              f"{fmt(gaps['min_s'])}/{fmt(gaps['median_s'])}")
    for mismatch in result['mismatches']:
        print('MISMATCH', mismatch)
    print('MATCHED' if result['matched'] else 'FAILED', args.root / 'comparison.json')
    return 0 if result['matched'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

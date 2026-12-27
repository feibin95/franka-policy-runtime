"""Read-only diagnosis of the effective chunk handoffs in a LIBERO OSC report."""

import argparse
import json
from pathlib import Path

import numpy as np


# The native robosuite osc_pose preset recorded by phase11.record_original.
NATIVE_LIMITS = dict(input_min=-1, input_max=1, output_min=-0.05, output_max=0.05)


def xyz_scale(limits):
    def xyz(key):
        return np.broadcast_to(np.asarray(limits[key], dtype=float).ravel()[:3], (3,))

    low, high = xyz('input_min'), xyz('input_max')
    out_low, out_high = xyz('output_min'), xyz('output_max')

    def to_mm(actions):
        clipped = np.clip(actions[..., :3], low, high)
        return ((clipped - low) * (out_high - out_low) / (high - low) + out_low) * 1000

    return to_mm


def norm(vector):
    return float(np.linalg.norm(vector))


def overlap_rows(step, old, new):
    old_total, new_total = np.cumsum(old[:, :3], axis=0), np.cumsum(new[:, :3], axis=0)
    rows = []
    for offset, (left, right) in enumerate(zip(old, new)):
        a, b = left[:3], right[:3]
        product = norm(a) * norm(b)
        cosine = float(np.clip(a @ b / product, -1, 1)) if product else None
        rows.append(dict(
            step=step + offset, old_xyz_mm=a.tolist(), new_xyz_mm=b.tolist(),
            direction_cosine=cosine, difference_mm=norm(b - a),
            old_cumulative_xyz_mm=old_total[offset].tolist(),
            new_cumulative_xyz_mm=new_total[offset].tolist(),
            cumulative_difference_mm=norm(new_total[offset] - old_total[offset]),
            old_gripper_command=float(left[-1]), new_gripper_command=float(right[-1]),
        ))
    return rows


def diagnose(path):
    path = Path(path)
    report = json.loads(path.read_text())
    if report['controller'] != 'OSC_POSE':
        raise ValueError(f'{path}: expected the native OSC_POSE controller')
    original = report.get('original_path')
    limits = original['limits'] if original else NATIVE_LIMITS
    if original and (not original['relative'] or limits['position_limits'] is not None):
        raise ValueError(f'{path}: expected relative OSC with no position-goal limits')
    convert = xyz_scale(limits)
    trace = report['block_trace']
    frames = report['motion']
    steps = report['steps']
    actions = np.load(path.with_name('executed.npy'), allow_pickle=False)
    if actions.shape != (steps, 7) or len(frames) != steps + 1:
        raise ValueError(f'{path}: actions, post-step frames and step count disagree')
    dispatch = np.asarray(report['dispatch_s'])
    times = np.asarray([frame['sim_time_s'] for frame in frames])
    np.testing.assert_allclose(np.diff(times), 1 / report['frequency'], rtol=0, atol=1e-7)
    velocity = np.asarray([frame['eef_velocity'] for frame in frames]) * 1000
    commands = convert(actions.astype(float))
    if original:
        observed = np.asarray([row['scaled_delta'][:3] for row in original['steps']]) * 1000
        np.testing.assert_allclose(commands, observed, rtol=1e-6, atol=1e-5)
        commands = observed

    active = []
    for index, request in enumerate(trace['requests']):
        if request.get('rejection') or 'activation_step' not in request:
            continue
        prediction = trace['predictions'][request.get('prediction_id', index)]
        raw = np.asarray(prediction['osc'], dtype=actions.dtype)
        activation = request['activation_step']
        skip, retained = request['skipped'], request['retained']
        if (skip != activation - request['observation_step']
                or skip < 0 or not 0 < retained <= len(raw) - skip):
            raise ValueError(f'{path}: invalid retained plan at step {activation}')
        active.append((activation, request, raw[skip:skip + retained]))

    def sample(step):
        after = frames[step + 1]
        row = dict(
            step=step, sim_start_s=float(times[step]), sim_end_s=float(times[step + 1]),
            command_xyz_mm=commands[step].tolist(),
            eef_velocity_mm_s=velocity[step + 1].tolist(),
            eef_speed_mm_s=norm(velocity[step + 1]), gripper=after['gripper'],
            gripper_command=float(actions[step, -1]), contact=after['contact'],
            free=after['free'], grasped=after['grasped'],
            bowl_minus_plate_mm=(np.asarray(after['bowl_minus_plate_m']) * 1000).tolist(),
        )
        if original:
            after_pose = original['steps'][step]['after']
            before_pose = original['steps'][step - 1]['after'] if step else original['initial']
            eef = np.asarray(after_pose['eef_world_m'])
            row.update(
                eef_step_displacement_mm=((eef - before_pose['eef_world_m']) * 1000).tolist(),
                eef_minus_bowl_mm=((eef - after_pose['bowl_world_m']) * 1000).tolist(),
            )
        return row

    def edge(step):
        return dict(
            from_step=step - 1, to_step=step,
            command_jump_mm=norm(commands[step] - commands[step - 1]),
            velocity_jump_mm_s=norm(velocity[step + 1] - velocity[step]),
            speed_change_mm_s=norm(velocity[step + 1]) - norm(velocity[step]),
        )

    seams = []
    if steps and (not active or active[0][0] != 0):
        raise ValueError(f'{path}: first dispatch has no source plan')
    for index, (step, request, plan) in enumerate(active):
        end = active[index + 1][0] if index + 1 < len(active) else steps
        if not 0 < end - step <= len(plan):
            raise ValueError(f'{path}: invalid consumed plan length at step {step}')
        np.testing.assert_array_equal(actions[step:end], plan[:end - step])
        if index == 0:
            continue

        old_step, old_request, old_plan = active[index - 1]
        old_future = old_plan[step - old_step:]
        if len(old_future) != request['remaining']:
            discarded = any(q.get('retired_at_step') == step and q.get('remaining') == len(old_future)
                            and q.get('rejection') in ('gripper_conflict', 'prefix_diverged')
                            for q in trace['requests'])
            if request['remaining'] or not discarded:
                raise ValueError(f'{path}: old queue length mismatch at step {step}')
            old_future = old_future[:0]
        common = min(len(old_future), len(plan))
        count = min(common, 2)
        overlap = []
        if count:
            common_plans = []
            for raw in (old_future[:count], plan[:count]):
                common_plans.append(np.column_stack((convert(raw.astype(float)), raw[:, -1])))
            overlap = overlap_rows(step, *common_plans)

        transition = edge(step)
        neighbors = []
        if step - old_step >= 2:
            neighbors.append(edge(step - 1))
        if end - step >= 2:
            neighbors.append(edge(step + 1))

        def elevated(key):
            if not neighbors:
                return None
            return transition[key] > max(item[key] for item in neighbors)

        command_elevated = elevated('command_jump_mm')
        velocity_elevated = elevated('velocity_jump_mm_s')
        system0_review = velocity_elevated is True and command_elevated is False
        reasons = []
        if not count:
            reasons.append('no_shared_future_steps')
        else:
            if not (command_elevated and velocity_elevated):
                reasons.append('no_jointly_elevated_command_and_velocity_jump')
            state = frames[step]
            if not state['free'] or any(state['contact'][key] for key in
                                         ('arm_environment', 'arm_self', 'gripper_bowl')):
                reasons.append('not_free_or_in_contact')
            if state['grasped']:
                reasons.append('carrying')
            grip = np.sign(actions[max(old_step, step - 2):min(end, step + 2), -1])
            predicted_grip = [np.sign(row[f'{side}_gripper_command'])
                              for row in overlap for side in ('old', 'new')]
            if not grip[0] or any(sign != grip[0] for sign in [*grip, *predicted_grip]):
                reasons.append('gripper_transition_or_unknown')
            if any(row['direction_cosine'] is None or row['direction_cosine'] <= 0
                   for row in overlap):
                reasons.append('translation_direction_conflict_or_unknown')
            if not reasons:
                reasons.append('repeatability_not_established_by_single_handoff')

        observed = trace['observation_s'][step] - trace['dispatch_origin_s']
        seams.append(dict(
            activation_step=step, old_request_id=old_request['request_id'],
            new_request_id=request['request_id'], **transition,
            window=[sample(i) for i in range(max(0, step - 2), min(steps, step + 2))],
            within_block=neighbors, command_elevated=command_elevated,
            velocity_elevated=velocity_elevated, system0_review=system0_review,
            dispatch_interval_s=float(dispatch[step] - dispatch[step - 1]),
            wall_gap_s=float(dispatch[step] - observed), inference_wait_s=request.get('wait_s', 0.0),
            overlap_steps=common, overlap=overlap, skip_reasons=reasons,
            disposition='no_shared_steps' if not count else 'diagnostic_only',
        ))

    return dict(
        step_index_base=0, controller=report['controller'], success=report['success'],
        status=report['status'], fused_steps=0, execution_steps=steps,
        osc_xyz_scale=dict(frame='world', limits=limits,
                           source='recorded_controller' if original else 'native_osc_pose_preset'),
        comparison='Transition must exceed each available adjacent within-block transition.',
        outcome='本次无需融合' if not any(seam['overlap_steps'] for seam in seams)
        else '仅完成离线诊断',
        seams=seams,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reports', nargs='+', type=Path)
    for report in parser.parse_args().reports:
        result = diagnose(report)
        output = report.with_name('seams.json')
        output.write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
        print(f'{output}: {len(result["seams"])} handoffs, '
              f'{sum(bool(seam["overlap_steps"]) for seam in result["seams"])} with shared steps')


if __name__ == '__main__':
    main()

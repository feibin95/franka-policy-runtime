"""Check recorded outcomes using the same criteria for both implementations."""
import re
import statistics


def summarize(report, path):
    scenario = report['scenario']
    if scenario == 'contract':
        cases = report['cases']
        if len(cases) != 12 or not all(c['passed'] for c in cases):
            raise ValueError('guard contract failed')
        return {'cases': [c['name'] for c in cases]}
    steps, rounds = report['executed_steps'], report['rounds']
    if not report['success'] or steps != report['simulator_steps']:
        raise ValueError('simulator did not confirm the reported result')
    result = {'steps': steps, 'chunks_executed': len(rounds),
              'success': True, 'rollout_elapsed_s': report['rollout_elapsed_s']}
    if scenario == 'episode':
        log = path.with_suffix('.policy.log').read_text()
        inference = [float(v) for v in re.findall(r'POLICY_RESULT .*?inference_s=([\d.]+)', log)]
        if len(inference) != len(rounds) or sum(len(r['step_s']) for r in rounds) != steps:
            raise ValueError('inference, round or step counts disagree')
        result.update(
            inference_median_s=statistics.median(inference),
            observation_to_command_median_s=statistics.median(r['acquired_to_command_s'] for r in rounds),
            step_median_s=statistics.median(s for r in rounds for s in r['step_s']),
            cycle_median_s=statistics.median(r['to_next_observation_acquired_s'] for r in rounds
                                             if r['to_next_observation_acquired_s'] is not None),
            steps_per_wall_second=steps / report['rollout_elapsed_s'],
        )
        return result
    fault = next(e for e in report['events'] if e['event'] in ('mid_chunk_loss', 'fault_check'))
    if (not fault['stationary'] or fault['sim_time_before'] != fault['sim_time_after']
            or fault['sim_steps_before'] != fault['sim_steps_after']
            or fault['state_before'] != fault['state_after']):
        raise ValueError('stationary evidence differs between samples')
    result['stationary'] = True
    guard_log = path.with_suffix('.guard.log').read_text()
    if scenario == 'timeout':
        if not (fault['old_commands'] == 0 and fault['sim_steps_before'] == 0
                and 'reason=RESPONSE_TIMEOUT' in guard_log
                and 'reason=OLD_OR_UNKNOWN_GENERATION' in guard_log):
            raise ValueError('missing timeout or old-command rejection evidence')
        result['old_commands'] = fault['old_commands']
    else:
        restart, = report['restarts']
        if not (restart['exit_code'] == -9 and restart['old_pid'] != restart['new_pid']
                and fault['generation'] < fault['reset_generation'] == fault['new_observation_generation']
                and 0 < fault['observed_steps'] < fault['planned'] and steps > fault['observed_steps']):
            raise ValueError('missing interruption or new-generation recovery evidence')
        result.update(applied_before_stop=fault['observed_steps'], discarded=fault['dropped'],
                      stop_observed_s=fault['detection_s'])
    return result

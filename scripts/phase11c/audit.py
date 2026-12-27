"""Check management evidence in a recorded SmolWAM execution (no ROS imports)."""


def check_manager(report, mode):
    execution = report['execution']
    manager = execution['manager']
    start, end = manager['activation'], manager['release']
    assert execution['backend'] == 'ManagedSession' and not execution['unknown']
    assert start['accepted'] and start['request'] == start['mode'] == manager['mode'] == mode
    # Archived position-only JTC reports predate the profile field.
    claims = {'osc': 12, 'crisp': 7, 'kdl-jtc': 14 if 'jtc_profile' in manager else 7}
    assert start['active_count'] == 1 and start['claimed_interfaces'] == claims[mode]
    assert end['accepted'] and end['request'] == end['mode'] == 'off'
    assert end['active_count'] == end['claimed_interfaces'] == 0
    steps = report['steps']
    assert execution['completed'] == execution['calls'] == steps
    assert end['tick'] - start['tick'] == manager['ticks'] == 25 * steps
    assert end['accepted_total'] - start['accepted_total'] == manager['targets'] == steps
    if mode == 'crisp':
        assert end['osc_updates'] == 25 * steps
    return manager

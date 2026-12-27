"""Only the fixed two-object experiment. These checks never select a policy action."""
from math import dist
import re

from scripts.phase09b.metrics import BasketMetrics, OBJECTS, STABLE_STEPS


INTERRUPT_STEPS = 5


def requested_goals(request):
    """Only bind explicit names for an extra attempt in this two-item experiment."""
    text = request.lower()
    if not re.search(r'篮|\bbasket\b', text):
        return set()
    names = {'butter': r'黄油|\bbutter\b', 'cream_cheese': r'奶酪盒|\bcream[ -]cheese\b'}
    return {name for name, pattern in names.items() if re.search(pattern, text)}


class ContactMetrics(BasketMetrics):
    """Include distractors and the basket when checking for an empty gripper."""

    def update(self, step):
        reached = super().update(step)
        self.samples[-1]['contacts'] = sorted(
            name for name, obj in self.domain.objects_dict.items()
            if self.domain.check_contact(self.gripper, obj))
        return reached


def observe_stop(result, metrics, inject):
    steps = metrics['steps'][1:]
    touches = sorted({name for s in steps for name in s['contacts']})
    contacts = steps[-1]['contacts']
    counts = {k: v['stable_steps'] for k, v in metrics['objects'].items()}
    before, after = result['before'], result['after']
    moved = dist(before['robot_state'][:3], after['robot_state'][:3])
    target = result['target']
    first, = OBJECTS.keys() - {target}
    interrupted = (inject and result['call'] == 2 and result['stop'] == 'call_budget'
                   and not result['terminated'] and not result['truncated']
                   and result['steps'] == INTERRUPT_STEPS and moved > 0.001 and not touches
                   and counts[first] >= STABLE_STEPS and not after['objects'][target]['in_basket'])
    return dict(gripper_empty=not contacts, contacts=contacts, touches=touches, stable_steps=counts,
                interrupted=interrupted, moved_m=moved)


def progress(result):
    """Re-evaluate *both* goals. In without a stable release is inconclusive."""
    states = {}
    for key in OBJECTS:
        obj = result['after']['objects'][key]
        if obj['stable_in_basket'] and result['stable_steps'][key] >= STABLE_STEPS:
            states[key] = 'completed'
        elif not obj['in_basket'] and not obj['gripper_contact']:
            states[key] = 'pending'
        else:
            states[key] = 'unknown'
    return states


def remaining(result):
    states = progress(result)
    if set(states.values()) == {'completed', 'pending'}:
        return next(k for k, state in states.items() if state == 'pending')
    return None


def can_recover(result, inject):
    """Physical eligibility only. The planner still has to see and request a target."""
    end = result.get('dispatch_end')
    if result.get('execution_uncertain') or result.get('stop_evidence'):
        return False
    if end is not None and (not end['confirmed'] or end['pending'] is not None
                            or end['inference_draining'] or end['execution_id'] != result['execution_id']):
        return False
    return (result['call'] == 2 and result['recovery_left'] == 1
            and result['stop'] == 'call_budget' and result['remaining_steps'] > 0
            and not (result['terminated'] or result['truncated'] or result['native_success']
                     or result['both_in_basket']
                     or result['queue_after'] or result['pending'] or result.get('cancelled'))
            and result['gripper_empty'] and result['order_allowed']
            and (not inject or result['interrupted']) and remaining(result) is not None)


def authorize(result, target, *, inject, visible, goals, credit):
    """A failed/unknown delivery never refunds the request's one recovery credit."""
    if credit != 1 or not can_recover(result, inject):
        raise ValueError('没有可恢复的现场或额度。')
    if visible is not True or target not in goals or target != remaining(result):
        raise ValueError('目标或篮子不可确认，或指令与原请求和现场不匹配。')
    return credit - 1

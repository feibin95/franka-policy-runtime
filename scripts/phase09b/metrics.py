"""Read-only physical metrics for the LIBERO-10 two-object basket task."""

from copy import deepcopy
from math import dist

TASK = 'LIVING_ROOM_SCENE2_put_both_the_cream_cheese_box_and_the_butter_in_the_basket'
OBJECTS = {'butter': 'butter_1', 'cream_cheese': 'cream_cheese_1'}
BASKET = 'basket_1'
REGION = 'basket_1_contain_region'
LIFT_M = 0.03
MAX_LINEAR_M_S = 0.03
MAX_ANGULAR_RAD_S = 0.5
STABLE_STEPS = 5


def vector(values):
    return [float(value) for value in values]


class BasketMetrics:
    """Observe the original task without changing its state or success predicate."""

    def __init__(self, env, target=None, *, previous=None):
        if target is not None and target not in OBJECTS:
            raise ValueError(f'Unknown experiment target: {target}')
        if previous is not None and (previous not in OBJECTS or target is None or previous == target):
            raise ValueError(f'Invalid previous object: {previous}')
        self.domain = env._env.env
        self.sim = self.domain.sim
        self.target = target
        self.previous = previous
        self.other = next((name for name in OBJECTS if name != target), None) if target else None

        expected = {('in', name, REGION) for name in OBJECTS.values()}
        goals = tuple(self.domain.parsed_problem['goal_state'])
        if len(goals) != len(expected) or {tuple(goal) for goal in goals} != expected:
            raise ValueError(f'Unexpected original goal predicates: {goals}')
        self.goals = {goal[1]: goal for goal in goals}
        self.gripper = self.domain.robots[0].gripper
        self.models = {name: self.domain.get_object(body) for name, body in OBJECTS.items()}
        self.initial = self._snapshot(0)
        self.initial_valid = all(
            state['stable_in_basket'] if name == self.previous
            else not state['in_basket'] and not state['gripper_contact']
            for name, state in self.initial['objects'].items()
        )
        self.samples = [self.initial]
        self.events = {}
        for name in OBJECTS:
            self.events[name] = {
                'first_grasp_step': None,
                'first_in_basket_step': None,
                'first_release_step': None,
                'first_released_in_basket_step': None,
                'first_stable_in_basket_step': None,
                'first_stable_in_basket_start_step': None,
                'stable_steps': 0,
            }
        self.first_grasp = None
        self.first_target_condition_step = None
        self.success_step = None
        self.success_start_step = None
        self.target_stable_steps = 0

    def _snapshot(self, step):
        objects = {}
        for name, body in OBJECTS.items():
            model = self.models[name]
            position = vector(self.sim.data.body_xpos[self.domain.obj_body_id[body]])
            linear_speed = dist(self.sim.data.get_body_xvelp(model.root_body), (0, 0, 0))
            angular_speed = dist(self.sim.data.get_body_xvelr(model.root_body), (0, 0, 0))
            in_basket = bool(self.domain._eval_predicate(self.goals[body]))
            contact = bool(self.domain.check_contact(self.gripper, model))
            two_finger_contact = bool(self.domain._check_grasp(self.gripper, model))
            objects[name] = {
                'position_m': position,
                'in_basket': in_basket,
                'gripper_contact': contact,
                'two_finger_contact': two_finger_contact,
                'linear_speed_m_s': linear_speed,
                'angular_speed_rad_s': angular_speed,
                'released_in_basket': in_basket and not contact,
                'stable_in_basket': (
                    in_basket and not contact
                    and linear_speed <= MAX_LINEAR_M_S
                    and angular_speed <= MAX_ANGULAR_RAD_S
                ),
            }
        basket = vector(self.sim.data.body_xpos[self.domain.obj_body_id[BASKET]])
        return {'step': step, 'basket_position_m': basket, 'objects': objects}

    def update(self, step):
        """Record one executed simulation step and return the current stop condition."""
        previous = self.samples[-1]
        if step != previous['step'] + 1:
            raise ValueError('Basket metrics require consecutive simulation steps starting at 1')
        sample = self._snapshot(step)
        grasped = []
        for name, state in sample['objects'].items():
            initial = self.initial['objects'][name]
            events = self.events[name]
            lift = state['position_m'][2] - initial['position_m'][2]
            state['lift_from_initial_m'] = lift
            state['clear_grasp'] = state['two_finger_contact'] and lift >= LIFT_M
            if state['clear_grasp'] and events['first_grasp_step'] is None:
                events['first_grasp_step'] = step
                grasped.append(name)
            if state['in_basket'] and events['first_in_basket_step'] is None:
                events['first_in_basket_step'] = step
            if (previous['objects'][name]['gripper_contact'] and not state['gripper_contact']
                    and events['first_release_step'] is None):
                events['first_release_step'] = step
            if state['released_in_basket'] and events['first_released_in_basket_step'] is None:
                events['first_released_in_basket_step'] = step

            events['stable_steps'] = events['stable_steps'] + 1 if state['stable_in_basket'] else 0
            if events['stable_steps'] == STABLE_STEPS and events['first_stable_in_basket_step'] is None:
                events['first_stable_in_basket_step'] = step
                events['first_stable_in_basket_start_step'] = step - STABLE_STEPS + 1

        if grasped and self.first_grasp is None:
            self.first_grasp = {'object': grasped[0] if len(grasped) == 1 else None,
                                'step': step, 'candidates': grasped}

        current = sample['objects']
        target_condition = self.initial_valid and self.target is not None and (
            current[self.target]['released_in_basket'] and (
                current[self.previous]['released_in_basket'] if self.previous is not None
                else not current[self.other]['in_basket']
            )
        )
        if target_condition and self.first_target_condition_step is None:
            self.first_target_condition_step = step
        stable = target_condition and current[self.target]['stable_in_basket'] and (
            self.previous is None or current[self.previous]['stable_in_basket']
        )
        self.target_stable_steps = self.target_stable_steps + 1 if stable else 0
        success = self.target_stable_steps >= STABLE_STEPS
        if success and self.success_step is None:
            self.success_step = step
            self.success_start_step = step - STABLE_STEPS + 1
        sample['target_condition'] = bool(target_condition)
        sample['target_stable_steps'] = self.target_stable_steps
        self.samples.append(sample)
        return success

    def report(self):
        """Return independent JSON-ready initial, final, event and step evidence."""
        return deepcopy({
            'target': self.target,
            'other': self.other,
            'initial_valid': self.initial_valid,
            'initial': self.initial,
            'final': self.samples[-1],
            'original_goal_predicates': list(self.goals.values()),
            'thresholds': {
                'lift_m': LIFT_M,
                'max_linear_m_s': MAX_LINEAR_M_S,
                'max_angular_rad_s': MAX_ANGULAR_RAD_S,
                'stable_steps': STABLE_STEPS,
            },
            'first_grasp': self.first_grasp,
            'objects': self.events,
            'first_target_condition_step': self.first_target_condition_step,
            'success_step': self.success_step,
            'success_start_step': self.success_start_step,
            'success': self.target_stable_steps >= STABLE_STEPS,
            'steps': self.samples,
        })

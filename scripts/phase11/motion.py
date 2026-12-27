"""Read-only OSC end-effector and target bowl measurements for spatial task 0."""

from copy import deepcopy

import mujoco
import numpy as np


BOWL = 'akita_black_bowl_1'
PLATE = 'plate_1'
CLEARANCE_M = 0.03
LIFT_M = 0.03
MOVING_M_S = 0.01
SETTLED_LINEAR_M_S = 0.03
SETTLED_ANGULAR_RAD_S = 0.5


class MotionProbe:
    """Sample the prepared state once, then once after each real env.step."""

    def __init__(self, env):
        self.domain = env._env.env
        self.sim = self.domain.sim
        (self.goal,) = self.domain.parsed_problem['goal_state']
        if tuple(self.goal) != ('on', BOWL, PLATE):
            raise ValueError(f'Unexpected spatial goal: {self.goal}')

        (robot,) = self.domain.robots
        self.robot = robot
        self.gripper = robot.gripper
        self.eef_site = robot.controller.eef_name
        self.bowl = self.domain.get_object(BOWL)
        self.plate = self.domain.get_object(PLATE)
        self.bowl_id = self.domain.obj_body_id[BOWL]
        self.plate_id = self.domain.obj_body_id[PLATE]

        model = self.sim.model._model
        root = self.sim.model.body_name2id(robot.robot_model.root_body)
        arm_bodies = {root}
        moving_bodies = set()
        for body, parent in enumerate(model.body_parentid):
            if parent in arm_bodies:
                arm_bodies.add(body)
                if model.body_dofnum[body] or parent in moving_bodies:
                    moving_bodies.add(body)
        # Stationary pedestal/table proximity is present even during free motion.
        self.robot_geoms = frozenset(i for i, body in enumerate(model.geom_bodyid) if body in arm_bodies)
        self.arm_geoms = frozenset(i for i, body in enumerate(model.geom_bodyid) if body in moving_bodies)
        pairs = [
            (arm, other)
            for arm in sorted(self.arm_geoms)
            for other in range(model.ngeom)
            if other not in self.robot_geoms
            and (
                (model.geom_contype[arm] & model.geom_conaffinity[other])
                or (model.geom_contype[other] & model.geom_conaffinity[arm])
            )
        ]
        self.arm, self.other = np.asarray(pairs, dtype=int).reshape(-1, 2).T
        self.radii = model.geom_rbound[self.arm] + model.geom_rbound[self.other]
        # Planes are infinite and cannot be culled by a bounding sphere.
        self.planes = model.geom_type[self.other] == mujoco.mjtGeom.mjGEOM_PLANE
        self.initial_z = None
        self.latest = None
        self.first_close_step = None
        self.first_open = None
        self.first_grasp_step = None
        self.first_release_step = None
        self.first_placed_step = None

    def _near_environment(self):
        data = self.sim.data._data
        model = self.sim.model._model
        delta = data.geom_xpos[self.arm] - data.geom_xpos[self.other]
        candidates = self.planes | (np.linalg.norm(delta, axis=1) < self.radii + CLEARANCE_M)
        return any(
            mujoco.mj_geomDistance(model, data, int(a), int(b), CLEARANCE_M, None) < CLEARANCE_M
            for a, b in zip(self.arm[candidates], self.other[candidates])
        )

    def sample(self, action=None):
        data = self.sim.data
        time = float(data.time)
        previous = self.latest
        if previous is None:
            if action is not None:
                raise ValueError('Read the initial state before sampling actions')
        elif action is None or time <= previous['sim_time_s']:
            raise ValueError('Expected an action and an advanced simulation clock')
        step = previous['step'] + 1 if previous else 0

        velocity = data.get_site_xvelp(self.eef_site)
        speed = float(np.linalg.norm(velocity))
        bowl_pos = data.body_xpos[self.bowl_id]
        offset = bowl_pos - data.body_xpos[self.plate_id]
        if self.initial_z is None:
            self.initial_z = float(bowl_pos[2])
        lift = float(bowl_pos[2] - self.initial_z)
        gripper_contact = bool(self.domain.check_contact(self.gripper, self.bowl))
        two_finger_contact = bool(self.domain._check_grasp(self.gripper, self.bowl))
        bowl_plate_contact = bool(self.domain.check_contact(self.bowl, self.plate))
        arm_contact = arm_self_contact = False
        for contact in data.contact[: data.ncon]:
            a, b = int(contact.geom1), int(contact.geom2)
            if a in self.arm_geoms or b in self.arm_geoms:
                if a in self.robot_geoms and b in self.robot_geoms:
                    arm_self_contact = True
                else:
                    arm_contact = True
        near_environment = arm_contact or self._near_environment()
        on_plate = bool(self.domain._eval_predicate(self.goal))
        grasped = two_finger_contact and lift >= LIFT_M
        released_on_plate = on_plate and bowl_plate_contact and not gripper_contact
        settled_on_plate = (
            released_on_plate
            and np.linalg.norm(data.get_body_xvelp(self.bowl.root_body)) <= SETTLED_LINEAR_M_S
            and np.linalg.norm(data.get_body_xvelr(self.bowl.root_body)) <= SETTLED_ANGULAR_RAD_S
        )
        command = None if action is None else float(action[-1])
        sample = {
            'step': step,
            'sim_time_s': time,
            'eef_velocity': velocity.tolist(),
            'eef_velocity_delta': (velocity - previous['eef_velocity']).tolist() if previous else None,
            'free': not near_environment and not arm_self_contact and speed >= MOVING_M_S,
            'gripper': {
                'command': command,
                'finger_gap_m': float(
                    abs(np.diff(data.qpos[self.robot._ref_gripper_joint_pos_indexes])[0])
                ),
            },
            'contact': {
                'arm_environment': arm_contact,
                'arm_self': arm_self_contact,
                'arm_within_clearance': near_environment,
                'gripper_bowl': gripper_contact,
                'two_finger_bowl': two_finger_contact,
                'bowl_plate': bowl_plate_contact,
            },
            'bowl_minus_plate_m': offset.tolist(),
            'bowl_plate_xy_m': float(np.linalg.norm(offset[:2])),
            'bowl_lift_m': lift,
            'grasped': grasped,
            'on_plate': on_plate,
            'released_on_plate': released_on_plate,
            'settled_on_plate': bool(settled_on_plate),
        }
        if command is not None:
            if command > 0 and self.first_close_step is None:
                self.first_close_step = step
            if command < 0 and self.first_close_step is not None and self.first_open is None:
                self.first_open = deepcopy(sample)
        if grasped and self.first_grasp_step is None:
            self.first_grasp_step = step
        if self.first_grasp_step is not None and not gripper_contact and self.first_release_step is None:
            self.first_release_step = step
        if settled_on_plate and self.first_placed_step is None:
            self.first_placed_step = step
        self.latest = sample
        return deepcopy(sample)

    def summary(self):
        return deepcopy(
            {
                'target': BOWL,
                'plate': PLATE,
                'clearance_m': CLEARANCE_M,
                'moving_m_s': MOVING_M_S,
                'grasp_lift_m': LIFT_M,
                'settled_linear_m_s': SETTLED_LINEAR_M_S,
                'settled_angular_rad_s': SETTLED_ANGULAR_RAD_S,
                'first_close_step': self.first_close_step,
                'first_open_after_close': self.first_open,
                'first_grasp_step': self.first_grasp_step,
                'first_release_step': self.first_release_step,
                'first_placed_step': self.first_placed_step,
                'final': self.latest,
            }
        )

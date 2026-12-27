"""A separate seven-item LIBERO fixture. The stock two-item benchmark stays intact."""

from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.phase06 import run
from scripts.phase09b.metrics import TASK, REGION, MAX_LINEAR_M_S, MAX_ANGULAR_RAD_S

# World XY at reset, grasp-site Z, and basket-relative XY in metres.
# The insertion order is independent of the order chosen from the camera image.
ITEMS = {
    'alphabet_soup': ((-.106, -.15), .485, (.026, .046)),
    'butter': ((.090, 0), .4465, (.110, -.046)),
    'cream_cheese': ((.096, -.285), .4465, (.110, .046)),
    'ketchup': ((-.244, -.188), .559, (-.118, -.046)),
    'milk': ((.087, -.14), .542, (-.048, .046)),
    'orange_juice': ((-.105, -.29), .542, (-.048, -.046)),
    'tomato_sauce': ((-.095, -.004), .485, (.026, -.046)),
}
PARK = np.array([-.195, -.18, .71])
SIZE = (960, 640)


def prepare():
    from libero.libero.envs.base_object import OBJECTS_DICT
    from libero.libero.envs.objects.google_scanned_objects import Basket

    class WideBasket(Basket):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            scale = np.array([1.8, 2.62, 1.0])
            for mesh in self.asset.iter('mesh'):
                mesh.set('scale', ' '.join(map(str, scale)))
            # The five collision boxes have different local axes. Keep the vertical
            # dimension and scale the corresponding horizontal axes of each box.
            for node in self._obj:
                if node.tag not in ('site', 'geom') or 'size' not in node.attrib:
                    continue
                pos = np.fromstring(node.get('pos', '0 0 0'), sep=' ') * scale
                node.set('pos', ' '.join(map(str, pos)))
                size = np.fromstring(node.get('size'), sep=' ')
                if len(size) == 3:
                    quat = np.fromstring(node.get('quat', '1 0 0 0'), sep=' ')
                    axes = Rotation.from_quat(np.roll(quat, -1)).as_matrix()
                    size *= scale[np.argmax(abs(axes), axis=0)]
                    node.set('size', ' '.join(map(str, size)))

    with patch.dict(OBJECTS_DICT, basket=WideBasket):
        env, canonical = run.environment('libero_10', TASK, size=64)
        env._ensure_env()
        domain = env._env.env
        # Author an initial layout on a copy before the only reset. No pose writes in the loop.
        state = np.array(env._init_states[0], copy=True)
        for name, (xy, _, _) in ITEMS.items():
            joint = domain.get_object(name + '_1').joints[0]
            start = 1 + domain.sim.model.get_joint_qpos_addr(joint)[0]  # time precedes qpos
            state[start:start + 2] = xy
        env._init_states = [state]
        _, meta = run.prepare_scene(env, canonical, 0, 42)
    return Scene(env, meta)


class Scene:
    def __init__(self, env, meta):
        self.env, self.meta = env, meta
        self.domain = domain = env._env.env
        self.sim = domain.sim
        self.arm = domain.robots[0]
        self.camera = self.sim.model.camera_name2id('frontview')
        domain.horizon = 2200
        self.streak = dict.fromkeys(ITEMS, 0)
        self.parked = 0
        # Match LIBERO's precompiled predicate metadata to the actual enlarged site.
        model = self.sim.model
        domain.object_sites_dict[REGION].size = model.site_size[model.site_name2id(REGION)].copy()
        domain.parsed_problem['goal_state'] = [('in', name + '_1', REGION) for name in ITEMS]
        self.all_inside = domain._check_success
        # This task also requires a released, settled load and the hand out of the way.
        domain._check_success = self.success
        model.cam_fovy[self.camera] = 33
        self.set_camera(0)
        self.sim.forward()

    def pos(self, name):
        return self.sim.data.body_xpos[self.domain.obj_body_id[name + '_1']].copy()

    def tool(self):
        return self.sim.data.site_xpos[self.arm.eef_site_id].copy()

    def success(self):
        return bool(self.parked >= 24 and self.all_inside() and min(self.streak.values()) >= 5)

    def inspect(self):
        states = {}
        for name in ITEMS:
            obj = self.domain.get_object(name + '_1')
            data = self.sim.data
            speed = float(np.linalg.norm(data.get_body_xvelp(obj.root_body)))
            spin = float(np.linalg.norm(data.get_body_xvelr(obj.root_body)))
            inside = bool(self.domain._eval_predicate(('in', name + '_1', REGION)))
            released = not self.domain.check_contact(self.arm.gripper, obj)
            stable = inside and released and speed < MAX_LINEAR_M_S and spin < MAX_ANGULAR_RAD_S
            self.streak[name] = self.streak[name] + 1 if stable else 0
            states[name] = dict(inside=inside, released=released, stable_steps=self.streak[name],
                                position=self.pos(name).tolist(), speed=speed, spin=spin)
        self.parked = self.parked + 1 if np.linalg.norm(self.tool() - PARK) < .005 else 0
        return states

    def set_camera(self, progress):
        # Move only the recording camera continuously during the final withdrawal.
        u = progress * progress * (3 - 2 * progress)
        eye = np.array([.83, -.10, 1.42]) * (1-u) + np.array([-.19, .178, 1.52]) * u
        center = np.array([-.024, .041, .48]) * (1-u) + np.array([0, .176, .48]) * u
        z = eye - center
        z /= np.linalg.norm(z)
        x = np.cross([0, 0, 1], z) * (1-u) + np.array([0., 1., 0.]) * u
        x -= z * (x @ z)
        x /= np.linalg.norm(x)
        rotation = Rotation.from_matrix(np.column_stack([x, np.cross(z, x), z]))
        self.sim.model.cam_pos[self.camera] = eye
        self.sim.model.cam_quat[self.camera] = np.roll(rotation.as_quat(), 1)

    def frame(self):
        return np.ascontiguousarray(self.sim.render(width=SIZE[0], height=SIZE[1],
                                                     camera_name='frontview')[::-1])

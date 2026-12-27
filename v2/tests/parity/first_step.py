"""Export first controller substep for debugging native/Python parity."""
import json
import sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "python"))
from runtime_worker import Sim
p = ROOT / 'artifacts/native-parity'
t = np.load(p / 'trajectory.npz')
s = Sim()
try:
    robot = s.env.robots[0]
    controller = robot.controller
    original = controller.run_controller
    captured = []
    def wrapped():
        torque = original()
        if not captured:
            fields = ['ee_pos', 'ee_ori_mat', 'J_full', 'mass_matrix', 'joint_vel',
                      'torque_compensation', 'goal_pos', 'goal_ori', 'torques']
            result = {key: np.asarray(getattr(controller, key)).tolist() for key in fields}
            result['gripper_current_action'] = np.asarray(robot.gripper.current_action).tolist()
            result['ctrl'] = s.env.sim.data.ctrl.tolist()
            captured.append(result)
        return torque
    controller.run_controller = wrapped
    s.step({'action': t['actions'][0]})
    (p / 'first-substep.json').write_text(json.dumps(captured[0], indent=2) + '\n')
finally:
    s.close()

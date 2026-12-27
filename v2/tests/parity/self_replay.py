import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2] / 'python'))
from runtime_worker import Sim
p=Path(__file__).resolve().parents[2]/'artifacts/native-parity'
t=np.load(p/'trajectory.npz'); sim=Sim()
state=scene=wrist=0.; mismatches=0
try:
 for i in range(len(t['actions'])+1):
  o=sim.observe({}); state=max(state,float(np.max(np.abs(np.array(o['state'])-t['states'][i]))))
  scene=max(scene,float(np.max(np.abs(np.frombuffer(o['scene'],np.uint8).astype(int)-t['scenes'][i].astype(int)))))
  wrist=max(wrist,float(np.max(np.abs(np.frombuffer(o['wrist'],np.uint8).astype(int)-t['wrists'][i].astype(int)))))
  if i<len(t['actions']): mismatches+=sim.step({'action':t['actions'][i]})['success'] != bool(t['successes'][i])
finally: sim.close()
result={'max_state_abs':state,'max_scene_pixel_abs':scene,'max_wrist_pixel_abs':wrist,'success_mismatches':mismatches}
(p/'self-replay.json').write_text(json.dumps(result,indent=2)); print(result)

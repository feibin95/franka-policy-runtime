"""Run both hardware plugins through the same resource lab and V2 trajectory tests."""
import json
import math
from pathlib import Path
import subprocess
import sys

from ros2_control_backend import CONTROLLERS, PLANTS

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'artifacts' / 'modes'


def first_window(result):
    # With 400 ms inference, no replacement can arrive before the 0.5 s trajectory ends.
    raw = result['raw']
    first = raw['chunks'][0]['chunk_id']
    window = [f for f in raw['feedback'] if f['chunk_id'] == first][:50]
    if len(window) != 50 or any(abs(f['trajectory_time_s'] - i * .01) > 1e-9
                                for i, f in enumerate(window, 1)):
        raise RuntimeError('未取得完整的首批 50 个控制周期')
    return window


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    report = {'passed': False, 'modes': {}, 'runs': [], 'first_50_ticks_max_abs_delta': {}}
    output = OUT / 'acceptance.json'
    try:
        for plant in PLANTS:
            subprocess.run([sys.executable, 'scripts/verify_modes.py', '--plant', plant],
                           cwd=ROOT, check=True)
            modes = json.loads((OUT / f'{plant}.json').read_text())
            report['modes'][plant] = len(modes['checks'])
        for controller in CONTROLLERS:
            windows = {}
            for plant in PLANTS:
                for delay in (100, 400):
                    path = OUT / f'{plant}-{controller}-{delay}.json'
                    print(f'运行 {path.name}', flush=True)
                    subprocess.run([
                        sys.executable, 'scripts/verify_integrated_robot.py', '--system0', 'ros2_control',
                        '--plant', plant, '--controller', controller, '--delay', str(delay),
                        '--output', str(path),
                    ], cwd=ROOT, check=True, stdout=subprocess.DEVNULL)
                    result = json.loads(path.read_text())
                    report['runs'].append({'file': path.name, 'status': result['status'],
                                           'plugin': result['hardware_components'][0]['plugin_name'],
                                           'interfaces': result['axis_controller'][0]['claimed_interfaces']})
                    if delay == 400:
                        windows[plant] = first_window(result)
            delta = {field: max(abs(a[field] - b[field])
                                for a, b in zip(windows['simple'], windows['mujoco']))
                     for field in ('position', 'velocity', 'force')}
            report['first_50_ticks_max_abs_delta'][controller] = delta
            if not all(math.isfinite(v) and v < 1e-9 for v in delta.values()):
                raise RuntimeError(f'{controller} 的本体结果不一致 {delta}')
        report['passed'] = True
    finally:
        output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
        print(f'验收汇总 {output}', flush=True)


if __name__ == '__main__':
    main()

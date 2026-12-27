"""Repeat the original tool call, with a scripted planner and real scene/policy."""
from argparse import ArgumentParser, Namespace
from contextlib import closing
import json
from pathlib import Path
from tempfile import mkdtemp

from scripts.phase11c.audit import check_manager
from scripts.phase11.regression import (
    ROOT, NullDashboardEventSink, Scene, SceneTools, init_output_dir, invoke, turn,
)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--arm-backend', choices=['osc', 'kdl-jtc', 'crisp'], default='osc')
    parser.add_argument('--preview', action='store_true', help='Check preview isolation before the live call')
    options = parser.parse_args()
    controller = options.arm_backend
    source = ROOT / 'artifacts/phase09e/live-qio4__ye/command-1.json'
    instruction = json.loads(source.read_text())['instruction']
    out = Path(mkdtemp(prefix='tool-', dir=ROOT / 'artifacts/phase11b'))
    print('OUTPUT', out, flush=True)
    args = Namespace(arm_backend=controller, pair=False, interrupt_second=False, recover_once=False,
                     first_steps=280, instruction=instruction, backend='smolwam')
    record = dict(arm_backend=controller, mode='scripted_tool_live_simulation', remote_planner=False,
                  sdk_receipts='simulated_from_real_tool_images', turns=[], checks={})
    init_output_dir(out / 'tool-log')
    with closing(Scene(out, args)) as scene:
        scene.start()
        initial = scene.state()
        try:
            with closing(SceneTools(scene, NullDashboardEventSink())) as tools:
                if options.preview:
                    turn(tools, record, 'preview', instruction)
                    invoke(tools, record, 'observe_scene')
                    result = invoke(tools, record, 'preview_wam', dict(
                        instruction=instruction, evidence='脚本对照预览同一回合。'))
                    view = json.loads((out / f'view-{scene.read_id}.json').read_text())
                    assert scene.state() == initial and view['before'] == view['after']
                    assert view['queue_before'] == view['queue_after'] == 0 and len(result.images) == 2
                    print('READ_ONLY', initial, 'prediction_steps', view['forecast']['prediction_steps'])
                turn(tools, record, 'execute', instruction)
                invoke(tools, record, 'observe_scene')
                assert scene.state() == initial
                result = invoke(tools, record, 'execute_wam', dict(
                    instruction=instruction, evidence='复用 09E 黑碗场景和工具实参的脚本对照。'))
                report = json.loads((out / 'call-1/B/00/report.json').read_text())
                ex = report['execution']
                print('TOOL', result.data, 'inferences', len(report['events']), ex)
                check_manager(report, controller)
                assert ex['calls'] == ex['completed'] == report['steps'] == result.data['steps']
                assert result.data['success'] and report['success'] and not ex['unknown']
        finally:
            scene.save(record)


if __name__ == '__main__':
    main()

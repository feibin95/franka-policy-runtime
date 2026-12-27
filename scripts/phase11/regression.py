"""Run the 09E / 09C-D scripted control against live LIBERO and SmolWAM."""

from argparse import ArgumentParser, Namespace
from base64 import b64encode
from contextlib import closing
import json
from pathlib import Path
from tempfile import mkdtemp

from rpent.dashboard.events import NullDashboardEventSink
from rpent.utils.logging import init_output_dir

from scripts.phase11c.audit import check_manager
from scripts.phase09a.decide import receipt
from scripts.phase09b.metrics import STABLE_STEPS
from scripts.phase09d.recovery import INTERRUPT_STEPS, progress
from scripts.phase09e.planner import SceneTools
from scripts.phase09e.run import ROOT, Scene

REQUEST = '先把奶油奶酪盒放进篮子里，再把黄油放进篮子里。'
CHEESE = 'pick up the cream cheese box and place it in the basket'
BUTTER = 'pick up the butter and place it in the basket'


def check(record, name, condition):
    record['checks'][name] = bool(condition)
    if not condition:
        raise RuntimeError(f'回归检查失败：{name}')


def turn(tools, record, scope, request):
    stream = tools.scene.out / f"scripted-receipts-{len(record['turns']) + 1}.jsonl"
    stream.touch()
    tools.begin(scope, stream)
    record['turns'].append(
        dict(request=request, scripted_scope=scope, calls=tools.calls, receipts=stream.name)
    )


def invoke(tools, record, name, arguments=None, *, admitted=True):
    arguments = arguments or {}
    result = tools.execute_tool(name, arguments)
    call = tools.calls[-1]
    if call['admitted'] != admitted or result.is_error == admitted:
        raise RuntimeError(f'{name}: {result.data}')
    # Consume actual Toolkit images using the event shape expected by 09E.
    # This receipt and its order come from the script, not a remote SDK thread.
    item = dict(
        type='mcpToolCall',
        server='rpent',
        tool=name,
        arguments=arguments,
        id=f"{tools.stream.stem}-{len(tools.calls)}",
        status='completed',
        result=dict(
            content=[dict(type='image', data=b64encode(image).decode()) for image in result.images or []]
        ),
    )
    with tools.stream.open('a') as stream:
        stream.write(json.dumps(dict(method='item/completed', payload=dict(item=item))) + '\n')
    event = receipt(tools.stream)['events'][-1]
    record['turns'][-1].setdefault('receipt_summary', []).append(event)
    if admitted:
        check(record, f"{item['id']}_image_receipt", event['image_sha256'] == call['images'])
    return result


def run(tools, record):
    scene = tools.scene
    initial = scene.state()
    check(record, 'started_at_policy_step_zero', initial['step'] == 0)
    cheese = dict(instruction=CHEESE, evidence='脚本对照中，奶酪盒和篮子都可见。')
    butter = dict(instruction=BUTTER, evidence='脚本对照中，黄油和篮子都可见。')
    turn(tools, record, 'observe', '桌面上有什么？')
    invoke(tools, record, 'observe_scene')
    invoke(tools, record, 'execute_wam', cheese, admitted=False)
    check(record, 'observation_has_zero_actions', scene.state() == initial)

    turn(tools, record, 'preview', '预测把奶油奶酪盒放进篮子。')
    invoke(tools, record, 'observe_scene')
    preview = invoke(tools, record, 'preview_wam', cheese)
    view = json.loads((scene.out / f'view-{scene.read_id}.json').read_text())
    check(
        record,
        'preview_has_zero_actions',
        scene.state() == initial
        and view['before'] == view['after']
        and view['queue_before'] == view['queue_after'] == 0
        and not view['worker_created']
        and view['forecast']['instruction'] == CHEESE
        and len(preview.images) == 2
        and view['forecast']['prediction_steps'] == 16,
    )

    turn(tools, record, 'execute', REQUEST)
    invoke(tools, record, 'execute_wam', cheese, admitted=False)
    invoke(tools, record, 'observe_scene')
    first_reply = invoke(tools, record, 'execute_wam', cheese).data
    first = scene.results[-1]
    check(
        record,
        'cheese_completed_first',
        first['target'] == 'cream_cheese'
        and first['target_success']
        and not first['native_success']
        and first_reply['can_continue']
        and progress(first) == dict(cream_cheese='completed', butter='pending'),
    )

    second_reply = invoke(tools, record, 'execute_wam', butter).data
    second = scene.results[-1]
    if record['interrupt_second']:
        check(
            record,
            'butter_interrupted_after_five_actions',
            second['steps'] == second['budget'] == INTERRUPT_STEPS
            and second['interrupted']
            and second['stop'] == 'call_budget'
            and second['gripper_empty']
            and second_reply['can_continue']
            and second['recovery_left'] == 1
            and not second['native_success']
            and second_reply['progress'] == progress(first),
        )

        recovery = dict(
            butter,
            target_visible=True,
            basket_visible=True,
            evidence='脚本对照复核中断返回的现场，奶酪盒已入篮，黄油仍在篮外。',
        )
        third_reply = invoke(tools, record, 'execute_wam', recovery).data
        third = scene.results[-1]
        check(
            record,
            'one_recovery_only_for_butter',
            [r['instruction'] for r in scene.results] == [CHEESE, BUTTER, BUTTER]
            and scene.credit == third['recovery_left'] == 0
            and not third['can_continue'],
        )

    else:
        check(
            record,
            'two_calls_without_recovery',
            [r['instruction'] for r in scene.results] == [CHEESE, BUTTER]
            and not second['interrupted']
            and scene.credit == 1
            and not second['can_continue'],
        )
    final, reply = scene.results[-1], third_reply if record['interrupt_second'] else second_reply
    record['completion'] = dict(
        native_success=final['native_success'],
        both_in_basket=final['both_in_basket'],
        stable_steps=final['stable_steps'],
        required_stable_steps=STABLE_STEPS,
        verified_all=reply['verified_all'],
        progress=reply['progress'],
        stop=final['stop'],
    )
    boundary = scene.initial['initial']
    total = scene.initial['total_budget']
    managers = []
    for result in scene.results:
        number = result['call']
        report = json.loads((scene.out / f'call-{number}/B/00/report.json').read_text())
        manager = check_manager(report, 'osc')
        managers.append(manager['manager_pid'])
        check(record, f'call_{number}_same_manager',
              managers[-1] == managers[0] and manager['activation']['tick'] == 25 * boundary['global_step'])
        check(
            record,
            f'call_{number}_episode_and_budget',
            result['before'] == boundary
            and result['after']['pid'] == boundary['pid']
            and result['after']['global_step'] - boundary['global_step'] == result['steps']
            and 0 < result['steps'] <= result['budget'] <= total - boundary['global_step']
            and result['remaining_steps'] == total - result['after']['global_step'],
        )
        check(
            record,
            f'call_{number}_epoch_and_queue',
            result['epoch'] == number
            and report['events']
            and all(event['epoch'] == result['epoch'] for event in report['events'])
            and report['events'][0]['request_queue'] == 0
            and result['queue_after'] == result['pending'] == 0
            and report['task'] == result['instruction'],
        )
        boundary = result['after']
    check(
        record,
        'native_success_and_stability_reported_separately',
        reply['environment_success'] == final['native_success']
        and reply['verified_all']
        == (
            final['native_success']
            and final['both_in_basket']
            and all(state == 'completed' for state in progress(final).values())
        ),
    )


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument(
        '--normal', action='store_true', help='Run 09C without interrupting the second target'
    )
    interrupt = not parser.parse_args().normal
    base = ROOT / 'artifacts/phase11'
    base.mkdir(parents=True, exist_ok=True)
    out = Path(mkdtemp(prefix='regression-', dir=base))
    print('OUTPUT', out, flush=True)
    args = Namespace(
        pair=True,
        interrupt_second=interrupt,
        recover_once=True,
        first_steps=280,
        instruction=REQUEST,
        backend='smolwam',
    )
    record = dict(
        episode_id=out.name,
        mode='scripted_control_live_simulation',
        authorization='scripted',
        sdk_receipts='simulated_from_real_tool_images',
        remote_planner=False,
        interrupt_second=interrupt,
        turns=[],
        checks={},
        passed=False,
    )
    init_output_dir(out / 'tool-log')
    with closing(Scene(out, args)) as scene:
        try:
            scene.start()
            record['scene'] = scene.initial
            with closing(SceneTools(scene, NullDashboardEventSink())) as tools:
                run(tools, record)
            record['passed'] = True
        except Exception as exc:
            record['error'] = str(exc)
            raise
        finally:
            scene.save(record)
    print('PASS', record['completion'], flush=True)


if __name__ == '__main__':
    main()

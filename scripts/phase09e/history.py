"""Read-only audit of the historical 09A–09D real experiment records."""

from contextlib import redirect_stdout
import json
from pathlib import Path
import sys

from scripts.phase09a.review import inspection, no_motion
from scripts.phase09a.verify_decisions import CASES
from scripts.phase09a.verify_live import check as check_black_bowl
from scripts.phase09b.review import executed
from scripts.phase09c.verify import load, require, verify
from scripts.phase09d.compare import compare

ROOT = Path(__file__).resolve().parents[2] / 'artifacts'
REVISIONS = {
    'smolvla': '1611e7bf8e0769ca05e39c7604fdee32a96dd82d',
    'smolwam': 'c269c6e3a9c113b2b04187daf977c09486e2eadc',
}


def identity(report, backend):
    # Old SmolVLA reports predate the backend field. Their revision identifies them.
    require(report['revision'] == REVISIONS[backend]
            and report.get('backend', 'smolvla') == backend,
            'historical policy identity')
    return {**{k: report[k] for k in ('revision', 'model_sha256', 'config_sha256')},
            'backend': backend}


def decision_case(path, request, expected):
    path = path.resolve()
    image = path / 'initial.png'
    record = inspection(path, request, image if image.exists() else None, set())
    live = load(path / 'live.json')
    require(record['model'] == 'gpt-6.2-sol' and record['decision'] == expected
            and not record['error'] and live['request'] == request
            and live['vla_calls'] == int(expected == 'execute'), 'decision and execution count')
    result = dict(episode_id=path.name, planner=record['model'], decision=expected,
                  vla_calls=live['vla_calls'], steps=0, policy=None)
    if expected != 'execute':
        no_motion(path)
        require(live['status'] == expected, 'decision status')
    return path, live, result


def black_bowl(path):
    check_black_bowl(path)
    report = load(path / 'B/00/report.json')
    require(report['steps'] == 78 and report['success'], 'black bowl outcome')
    return dict(policy=identity(report, 'smolvla'), steps=report['steps'], native_success=True)


def multi_case(path, expected_steps, expected_native):
    record = load(path / 'episode.json')
    require(record['backend'] == 'smolwam' and record['model'] == 'gpt-6.2-sol'
            and not record['verified_all'], 'WAM episode outcome')
    calls = record['calls']
    require([c['steps'] for c in calls] == expected_steps
            and calls[-1]['native_success'] == expected_native, 'historical call outcomes')
    details = []
    for number, call in enumerate(calls, 1):
        report = load(path / f'call-{number}/B/00/report.json')
        details.append({**{k: call[k] for k in ('target', 'steps', 'stop', 'target_success',
                                                'native_success', 'both_in_basket')},
                        'policy': identity(report, 'smolwam')})
    return dict(episode_id=path.name, planner=record['model'], backend=record['backend'],
                steps=sum(expected_steps), verified_all=record['verified_all'], calls=details,
                final_objects={k: {field: v[field] for field in ('in_basket', 'stable_in_basket')}
                               for k, v in calls[-1]['after']['objects'].items()})


def audit():
    phase_a = ROOT / 'phase09a/accept-6upigw39'
    phase_b = ROOT / 'phase09b'
    results_a, results_b = {}, {}
    for name, request, expected in CASES:
        path, _, row = decision_case(phase_a / name, request, expected)
        if expected == 'execute':
            row.update(black_bowl(path))
        results_a[name] = row
    for name, episode, request, decision in (
        ('black_bowl', 'live-06lqlk5d', CASES[0][1], 'execute'),
        ('missing', 'live-ndl4a12c', CASES[1][1], 'missing'),
        ('butter', 'live-_ghqqs0r', CASES[1][1], 'execute'),
        ('cream_cheese', 'live-j57dse8w', '把奶油奶酪盒放进篮子。', 'execute'),
    ):
        path, live, row = decision_case(phase_b / episode, request, decision)
        if name == 'black_bowl':
            row.update(black_bowl(path))
        elif decision == 'execute':
            report, detail = executed(path, load(path / 'scene.json'), live)
            expected = (280, False) if name == 'butter' else (141, True)
            require((detail['steps'], detail['target_success']) == expected
                    and detail['target'] == name and not detail['native_success'], '09B pair outcome')
            row.update(policy=identity(report, 'smolvla'), **{k: detail[k] for k in (
                'steps', 'target', 'target_success', 'native_success', 'first_grasp')},
                in_basket={k: v['in_basket'] for k, v in detail['objects'].items()})
        results_b[name] = row
    c = ROOT / 'wam/live-es5k5zor'
    verify(c)
    off, on = (ROOT / 'phase09d' / name for name in ('live-6zve7jkw', 'live-cp7u1b45'))
    pair = compare(off, on)
    require(pair['step'] == 147 and pair['continued'] and pair['recovery_target'] == 'butter',
            'historical recovery pair')
    return {'09A': results_a, '09B': results_b, '09C': multi_case(c, [142, 114], True),
            '09D': {'off': multi_case(off, [142, 5], False),
                    'on': multi_case(on, [142, 5, 103], True), 'pair': pair}}


if __name__ == '__main__':
    with redirect_stdout(sys.stderr):
        result = audit()
    print(json.dumps(result, ensure_ascii=False, indent=2))

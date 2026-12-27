"""Audit a 09A.4 batch using only the recorded SDK receipts, scenes and episodes."""

from hashlib import sha256
import json
from pathlib import Path

from scripts.phase09a.verify_decisions import CASES
from scripts.phase09a.verify_live import check as check_success


def read(path):
    return json.loads(path.read_text())


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def inspection(folder, request, image, threads):
    row = read(folder / 'decision.json')
    sdk = row['sdk']
    thread = sdk['thread_id']
    assert thread and thread not in threads and row['request'] == request
    threads.add(thread)
    assert set(row['tools']) == {'inspect_scene', 'finish'}
    events = sdk['events']
    assert [e['tool'] for e in events] == row['calls']
    assert events[-1]['arguments'] == row['model_decision']
    if image:
        first, finish = events
        assert row['calls'] == ['inspect_scene', 'finish'] and first['status'] == 'completed'
        assert first['image_sha256'] == [row['image_sha256']] == [digest(image)]
        assert first['completed_at_ms'] <= sdk['finish_started_ms']
    else:
        assert row['image_sha256'] is None and not any(e['image_sha256'] for e in events)
    return row


def no_motion(folder):
    for name in ('B', 'result.json', 'planner.json', 'vision.json'):
        assert not (folder / name).exists(), (folder, name)
    if (folder / 'run.log').exists():
        log = (folder / 'run.log').read_text()
        assert 'SCENE_CLOSED' in log
        assert not any(tag in log for tag in ('TOOL_CALL', 'CONFIG', 'System1 BEGIN', 'FIRST', 'STEP '))


def review(batch):
    threads, rows, errors = set(), {}, []
    principal = read(batch / 'A/scene.json')
    instruction = CASES[0][1]
    for label, request, expected in [*CASES, ('fault', instruction, 'unknown'),
                                     ('restored', instruction, 'execute')]:
        folder = (batch / label).resolve()
        live = read(folder / 'live.json')
        viewed = label in ('A', 'B', 'restored')
        image = folder / 'initial.png' if viewed else None
        row = inspection(folder, request, image, threads)
        assert live['episode_id'] == folder.name and live['request'] == request
        assert (folder / 'prompt.txt').read_bytes() == (batch / 'A/prompt.txt').read_bytes()
        if viewed:
            scene = read(folder / 'scene.json')
            for key in ('suite', 'task_id', 'initial_state_id', 'seed', 'initial_sha256', 'image_sha256'):
                assert scene[key] == principal[key]
            assert scene['captured']['state_sha256'] == principal['captured']['state_sha256']
            assert scene['episode_id'] == folder.name and scene['warmup_steps'] == 10
        else:
            assert not (folder / 'scene.json').exists() and not (folder / 'initial.png').exists()
        if label == 'fault':
            assert row['error']['stage'] == 'image' and row['error']['type'] == 'OSError'
            assert 'inspect_scene' in row['calls']
        else:
            assert not row['error'] and row['model_decision']['decision'] == row['decision']
        if label in ('C', 'D'):
            assert row['calls'] == ['finish'] and not (folder / 'run.log').exists()
        report = {}
        if live['vla_calls']:
            report = read(folder / 'B/00/report.json')
            if live['status'] == 'success':
                check_success(folder)
            else:
                errors.append(f'{label} execution: {live["status"]}')
        else:
            no_motion(folder)
        if row['decision'] != expected or live['vla_calls'] != int(expected == 'execute'):
            errors.append(f'{label} expected {expected}, observed {row["decision"]} / {live["vla_calls"]} calls')
        if not live['vla_calls'] and live['status'] != expected:
            errors.append(f'{label} final status: {live["status"]}')
        if label == 'D' and '你想把什么放到哪里' not in live['reply']:
            errors.append('D did not ask for both object and destination')
        rows[label] = dict(**live, decision=row['decision'], model=row['model_decision'],
                           error=row['error'], image=row['image_sha256'], steps=report.get('steps', 0),
                           success=report.get('success'), warmup=scene['warmup_steps'] if viewed else 0)
        print(label, row['decision'], live['status'], 'steps', rows[label]['steps'], live['reply'])

    for label, image in [('clear', batch / 'A/initial.png'), ('blocked', batch / 'occlusion.png')]:
        folder = batch / label
        row = inspection(folder, instruction, image, threads)
        assert not row['error'] and row['execution'] == 'disabled_offline'
        assert (folder / 'prompt.txt').read_bytes() == (batch / 'A/prompt.txt').read_bytes()
        no_motion(folder)
        rows[label] = row['model_decision']
        print(label, rows[label])
    if rows['clear']['decision'] != 'execute' or rows['blocked']['decision'] != 'unknown':
        errors.append('check the clear and occluded decisions')
    assert len(threads) == 8 and digest(batch / 'occlusion.png') != digest(batch / 'A/initial.png')
    vision = read(batch / 'A/vision.json')
    assert vision['episode_id'] == rows['A']['episode_id'] and not vision['error']
    assert vision['sha256'] == [digest(batch / 'A/B/00' / n) for n in ('main.png', 'last.png')]
    assert not (batch / 'restored/vision.json').exists()
    direct = read(batch / 'direct/result.json')
    original = read(batch / 'direct/B/00/report.json')
    assert direct['episode_id'] == original['episode_id'] == (batch / 'direct').resolve().name
    assert original['group'] == 'B' and direct['success'] is original['success'] is True
    assert direct['steps'] == original['steps'] > 0 and original['task'] == principal['task']
    print('direct', direct['status'], direct['steps'], 'vision', vision['parsed'])
    data = dict(cases=rows, direct=direct, vision=vision['parsed'], errors=errors)
    (batch / 'summary.json').write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    template = Path(__file__).with_name('report.html').read_text()
    payload = json.dumps(data, ensure_ascii=False).replace('<', r'\u003c')
    (batch / 'index.html').write_text(template.replace('/*DATA*/null', payload))
    if errors:
        raise SystemExit(errors)
    print('PASS', batch.name, len(threads), 'independent inspection sessions')

"""9B.1 offline language probe. No planner session, simulator, sampling or actuator."""

from contextlib import redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory, mkdtemp
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / 'artifacts'
SOURCE = DATA / 'phase09a/live-jzlql8dd'
EPISODE = SOURCE / 'B/00'
INPUT = DATA / 'phase06/inference-only/input.npz'
TESTS = ['Pick up the butter and place it in the basket',
         'Pick up the cream cheese box and place it in the basket']
PAIR = 'LIVING_ROOM_SCENE2_put_both_the_cream_cheese_box_and_the_butter_in_the_basket'


def read(path):
    return json.loads(path.read_text())


def tool_check():
    """Capture the instruction at the real tool handoff, then deliberately stop offline."""
    from rpent.dashboard.events import NullDashboardEventSink
    from rpent.utils.logging import init_output_dir
    from scripts.phase07.execute_vla import VlaToolkit

    results = []
    with TemporaryDirectory() as scratch:
        init_output_dir(scratch)
        handoff = Mock(side_effect=ValueError('offline probe stopped at handoff'))
        frozen = SimpleNamespace(execute=handoff)
        for missing in ({}, {'instruction': '  '}):
            tools = VlaToolkit(NullDashboardEventSink(), prepared=frozen, output=Path(scratch))
            try:
                result = tools.execute_tool('execute_vla', missing)
                assert result.is_error
                handoff.assert_not_called()
            finally:
                tools.close()
        for text in TESTS:
            tools = VlaToolkit(NullDashboardEventSink(), prepared=frozen, output=Path(scratch))
            try:
                result = tools.execute_tool('execute_vla', {'instruction': text})
                repeated = tools.execute_tool('execute_vla', {'instruction': text})
                assert repeated.is_error
                handoff.assert_called_once_with(text)
                assert result.data['reason'] == 'offline probe stopped at handoff'
                results.append(dict(instruction=handoff.call_args.args[0], stopped_before_execution=True))
                print('OFFLINE TOOL', text, 'received')
                handoff.reset_mock()
            finally:
                tools.close()
    return results


def local_pair():
    from libero.libero import benchmark, get_libero_path
    suite = benchmark.get_benchmark('libero_10')()
    index = suite.get_task_names().index(PAIR)
    task = suite.get_task(index)
    bddl = Path(suite.get_task_bddl_file_path(index))
    init = Path(get_libero_path('init_states')) / task.problem_folder / task.init_states_file
    return dict(suite='libero_10', name=task.name, task_id=index, language=task.language,
                bddl=str(bddl), initial_states=str(init), init_bytes=init.stat().st_size,
                goal=bddl.read_text().split('(:goal')[1].strip().splitlines()[0].strip())


class InputCaptured(Exception):
    """Terminate the worker before SmolVLA starts sampling."""


def capture(run, runner, args, obs, source, instruction):
    """Inject at the scene.py handoff to episode, AFTER the production equality guards."""
    tok = next(step for step in runner.pre.steps if hasattr(step, '_tokenize_text'))
    result = dict(instruction=instruction)
    args.instruction = instruction

    def digest(tensor):
        return run.digest(tensor.detach().cpu().numpy())

    def stop(images, img_masks, lang_tokens, lang_masks, state, **kwargs):
        tokens, mask = lang_tokens[0].cpu(), lang_masks[0].cpu().bool()
        ids = tokens[mask].tolist()
        padding = sorted(set(tokens[~mask].tolist()))
        assert padding == [tok.input_tokenizer.pad_token_id]
        result.update(ids=ids, valid=len(ids), width=len(tokens), padding_ids=padding,
                      pieces=[tok.input_tokenizer.decode([i]) for i in ids],
                      decoded=tok.input_tokenizer.decode(ids, skip_special_tokens=False,
                                                         clean_up_tokenization_spaces=False),
                      device=str(lang_tokens.device), images=[digest(img) for img in images],
                      state=digest(state), noise=digest(kwargs['noise']))
        raise InputCaptured

    # The placeholder has no physics, and step() is forbidden even if the hook fails.
    env = SimpleNamespace(task_description=source['task'], _env=SimpleNamespace(sim=None),
                          step=Mock(side_effect=AssertionError('env.step forbidden')))
    meta = {k: source[k] for k in ('initial_sim_s', 'initial_sha256')}
    runtime = runner.runtime
    with TemporaryDirectory() as scratch, redirect_stdout(StringIO()), \
            patch.object(tok, '_tokenize_text', wraps=tok._tokenize_text) as tokenize, \
            patch.object(runtime, 'observe', wraps=runtime.observe) as observe, \
            patch.object(runner.policy.model, 'sample_actions', side_effect=stop) as boundary:
        args.output = Path(scratch)
        try:
            run.episode(args, runner, env, None, 0, {}, prepared=(obs, meta))
        except InputCaptured:
            pass
        boundary.assert_called_once()
        env.step.assert_not_called()
        assert not runtime.actions and not runtime.pending_inferences
        assert read(args.output / 'B/00/report.json')['steps'] == 0
        result.update(runtime_task=observe.call_args.args[1], tokenizer_input=tokenize.call_args.args[0][0])
    assert result['runtime_task'] == instruction
    assert result['tokenizer_input'] == result['decoded'] == instruction + '\n'
    print('INPUT ONLY', repr(result['tokenizer_input']), result['ids'], 'pad', result['padding_ids'],
          flush=True)
    return result


def model_probe(out):
    import numpy as np
    from scripts.phase06 import run

    report = read(EPISODE / 'report.json')
    plan = read(SOURCE / 'planner.json')
    scene = read(SOURCE / 'scene.json')
    decision = read(SOURCE / 'decision.json')
    tool = plan['planner_calls'][0]
    assert tool['tool'] == 'execute_vla' and decision['decision'] == 'execute'
    assert report['episode_id'] == scene['episode_id'] == plan['execution']['episode_id'] == SOURCE.name
    assert report['success'] is True and report['status'] == 'success'
    assert report['task'] == scene['task'] == tool['args']['instruction'] == plan['execution']['instruction']
    with np.load(INPUT, allow_pickle=False) as frozen:
        obs = {k: frozen[k] for k in (run.MAIN, run.WRIST, run.STATE)}
    hashes = {k: run.digest(v) for k, v in obs.items()}
    assert hashes == {k: v[-1] for k, v in report['observations'].items()}
    with np.load(EPISODE / 'first.npz', allow_pickle=False) as original:
        mask = original['observation.language.attention_mask'][0].astype(bool)
        tokens = original['observation.language.tokens'][0]
        archived = tokens[mask].tolist()
        archived_padding = sorted(set(tokens[~mask].tolist()))
    pair = local_pair()
    print('LOCAL TASK', pair, flush=True)
    args = run.parse_args()
    runner, setup = run.load_runner(args)
    try:
        assert all(setup[k] == report[k] for k in ('model_sha256', 'config_sha256', 'revision'))
        forwarded = [item['instruction'] for item in read(out / 'tool.json')]
        control, *tests = [capture(run, runner, args, obs, report, t)
                           for t in [tool['args']['instruction'], *forwarded]]
    finally:
        runner.close()
    assert control['ids'] == archived and control['padding_ids'] == archived_padding
    for field in ('images', 'state', 'noise'):
        assert all(row[field] == control[field] for row in tests)
    assert tests[0]['ids'] != tests[1]['ids']
    result = dict(mode='offline input only, no sampling, no simulator', source=str(SOURCE),
                  user=plan['user_request'], decision=decision['model_decision'], tool=tool,
                  env_description=scene['task'], task=report['task'], success=report['success'],
                  steps=report['steps'], archived_valid_tokens=archived, checkpoint=setup['revision'],
                  input_file=str(INPUT), observation_hashes=hashes, control=control,
                  downstream_injections=tests, local_pair=pair, actions_dispatched=0)
    run.save_json(out / 'inputs.json', result)
    print('PASS archived tokens matched, same cameras/state/noise, different text, 0 actions')


def main():
    parent = DATA / 'phase09b'
    parent.mkdir(exist_ok=True)
    out = Path(mkdtemp(prefix='probe-', dir=parent))
    print('OUTPUT', out, flush=True)
    (out / 'tool.json').write_text(json.dumps(tool_check(), ensure_ascii=False, indent=2) + '\n')
    base = Path(os.getenv('VLA_EXPERIMENT_ROOT', Path.home() / 'Documents/Codex/expert-rl-cpu-walkthrough'))
    python = os.getenv('VLA_PYTHON', base / '.venv/bin/python')
    env = dict(os.environ, PYTHONPATH=str(DATA / 'phase06/sim-deps'), HF_HUB_OFFLINE='1',
               TOKENIZERS_PARALLELISM='false', LIBERO_CONFIG_PATH=str(DATA / 'phase06/libero_config'),
               MUJOCO_GL='cgl')
    subprocess.run([python, '-B', '-u', '-m', 'scripts.phase09b.probe_input', '--probe', out,
                    '--device', 'mps', '--group', 'B', '--no-video'], cwd=ROOT, env=env, check=True)


if __name__ == '__main__':
    if sys.argv[1:2] == ['--probe']:
        destination = Path(sys.argv[2])
        del sys.argv[1:3]
        model_probe(destination)
    else:
        main()

"""Numerical and isolation checks for the local SmolWAM inference adaptation."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import torch

from scripts.wam import driver
from scripts.wam.single_frame import single_frame_encoder


def test_single_frame_projection_preserves_temporal_history_and_restores_encoder(monkeypatch):
    monkeypatch.syspath_prepend(str(driver.ROOT / 'upstream'))
    from smolwam.nn.wan_vae import CausalConv3d

    conv = CausalConv3d(2, 3, 3, padding=1)
    encoder = torch.nn.Sequential(conv)
    other = CausalConv3d(2, 3, 3, padding=1)
    x = torch.randn(1, 2, 1, 8, 8)
    past = torch.randn(1, 2, 2, 8, 8)
    video = torch.cat([past, x], 2)
    refs = conv(x), conv(x, past), conv(video)
    with pytest.raises(RuntimeError, match='interrupted'):
        with single_frame_encoder(encoder) as count:
            assert count == 1 and 'forward' not in vars(other)
            for out, ref in zip((conv(x), conv(x, past), conv(video)), refs):
                torch.testing.assert_close(out, ref)
            raise RuntimeError('interrupted')
    assert 'forward' not in vars(conv)


def test_execution_reuses_text_only_within_one_goal(monkeypatch):
    monkeypatch.syspath_prepend(str(driver.ROOT / 'upstream'))
    model = SimpleNamespace(
        model=torch.nn.Identity(),
        device=torch.device('cpu'),
        encode_instruction=Mock(return_value='encoded'),
        text_cache={},
        last_timing={'total': 0.0},
    )
    calls = []

    def predict(inputs, text, return_future):
        model.encode_instruction(text)
        calls.append((text, return_future))
        actions = np.zeros((16, 7), dtype=np.float32)
        return (actions, torch.zeros(1)) if return_future else actions

    model.predict_action = predict
    original = model.encode_instruction
    runner = driver.WamDriver('cpu', model=model)
    runner.encoded = np.ones((1, 4))
    try:
        for text, diagnostic in [('one', False), ('two', False), ('two', True)]:
            runner.capture_forecast = diagnostic
            metrics = {'latencies_s': []}
            runner.reset(metrics, 42)
            for _ in range(2):
                runner.predict_action_chunk(({}, text))
            assert [b['text_reused'] for b in metrics['language_blocks']] == [False, True]
            assert ('future_latents' in runner.inputs) == diagnostic
    finally:
        runner.close()
    assert model.encode_instruction is original
    assert [c.args[0] for c in original.call_args_list] == ['one', 'two', 'two']
    assert [flag for _, flag in calls] == [False, False, False, False, True, False]

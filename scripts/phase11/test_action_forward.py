"""Exercise execution reductions on small real SmolWAM blocks. No GPU or weights."""

from types import SimpleNamespace

import pytest
import torch
from torch.nn.functional import pad

from scripts.wam import driver
from scripts.wam.action_forward import ActionForward


@torch.no_grad()
def test_action_rows_match_full_forward_and_restore_preview(monkeypatch):
    monkeypatch.syspath_prepend(str(driver.ROOT / 'upstream'))
    from smolwam.nn.dit import Block

    # Four conditioning slots followed by action and future slots. The action rows
    # straddle a 64-row boundary. Each side has a single timestep, just as in SmolWAM.
    torch.manual_seed(42)
    sizes = [40, 0, 40, 40, 28, 0, 40, 40, 0]
    groups = torch.repeat_interleave(torch.arange(len(sizes)), torch.tensor(sizes))
    time_ids = (torch.arange(len(sizes)) >= 4).long()
    emb = torch.randn(1, 2, 8)[:, time_ids]
    lora = torch.randn(1, 2, 24)[:, time_ids]
    blocks = [Block(8, 4, 2, 2, 4).eval() for _ in range(2)]
    net = SimpleNamespace(
        slot_ntok=lambda: sizes, trunk=SimpleNamespace(blocks=blocks), cfg=SimpleNamespace(max_text_tokens=3)
    )

    def predict(x, text, return_future):
        if text is None:
            raise RuntimeError('interrupted')
        for layer in blocks:
            x = layer(x, pad(text, (0, 0, 0, 13)), None, emb, lora, groups)
        return x if return_future else x[:, 120:148]

    fast = ActionForward(SimpleNamespace(model=net, predict_action=predict))
    for _ in range(2):
        obs = torch.randn(1, len(groups), 8)
        text = torch.randn(1, 3, 4)
        before = predict(obs, text, True)
        torch.testing.assert_close(fast(obs, text), before[:, 120:148])
        with pytest.raises(RuntimeError, match='interrupted'):
            fast(obs, None)
        assert all(name not in vars(layer) for layer, name, _ in fast.changes)
        torch.testing.assert_close(predict(obs, text, True), before, rtol=0, atol=0)

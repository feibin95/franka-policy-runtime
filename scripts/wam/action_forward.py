"""Execution-only reductions for the frozen, single-sample SmolWAM 1.0 network on MPS."""

from functools import partial

import torch
from torch.nn.functional import pad


def _project(linear, keep, x):
    # K and V have no bias. Restore the zero keys BEFORE softmax (attention sinks).
    return pad(linear(x[:, :keep]), (0, 0, 0, x.size(1) - keep))


def _action_rows(forward, start, stop, x, *args):
    # After the last self-attention no other row can affect the action queries.
    return pad(forward(x[:, start:stop], *args), (0, 0, start, x.size(1) - stop))


def _fixed_modulation(original, split):
    # SmolWAM's one forward pass uses just two times: 0 for inputs, t_gen for outputs.
    # Cache two rows per coefficient, never observations, instructions or model outputs.
    rows = None

    def modulation(emb, lora, groups, dtype):
        nonlocal rows
        if rows is None:
            representatives = torch.cat((groups[:1], groups[split : split + 1]))
            rows = original(emb, lora, representatives, dtype)
        tail = groups.numel() - split
        return [
            tuple(
                torch.cat((w[:, :1].expand(-1, split, -1), w[:, 1:].expand(-1, tail, -1)), 1) for w in group
            )
            for group in rows
        ]

    return modulation


class ActionForward:
    """Used only inside the existing serial inference worker. Preview always uses the full network."""

    def __init__(self, policy):
        from smolwam.layout import ACTION_SLOT

        net = policy.model
        self.policy = policy
        sizes = net.slot_ntok()
        split = sum(sizes[i] for i in range(ACTION_SLOT))
        # Keep whole 64-row GPU tiles. Cropping to just 28 queries changed MPS rounding.
        start = split // 64 * 64
        stop = (split + sizes[ACTION_SLOT] + 63) // 64 * 64
        self.changes = []
        for block in net.trunk.blocks:
            mod = _fixed_modulation(block.modulation, split)
            self.changes.append((block, 'modulation', mod))
            for projection in (block.cross_attn.k_proj, block.cross_attn.v_proj):
                if projection.bias is None:
                    project = partial(_project, projection.forward, net.cfg.max_text_tokens)
                    self.changes.append((projection, 'forward', project))
        last = net.trunk.blocks[-1]
        for layer in (last.cross_attn, last.mlp):
            cropped = partial(_action_rows, layer.forward, start, stop)
            self.changes.append((layer, 'forward', cropped))

    def __call__(self, obs, instruction):
        # Never expose cropped image features to the forecast API. Restore instance methods
        # even on cancellation or exceptions. The shared class and checkpoint stay untouched.
        try:
            for layer, name, implementation in self.changes:
                setattr(layer, name, implementation)
            return self.policy.predict_action(obs, instruction, return_future=False)
        finally:
            for layer, name, _ in self.changes:
                delattr(layer, name)

#!/usr/bin/env python3
"""Train LeRobot ACT on synthetic single-axis demonstrations and evaluate in closed loop."""

import argparse
import json
import os
from pathlib import Path
from time import perf_counter

os.environ.setdefault('HF_HUB_OFFLINE', '1')
os.environ.setdefault('TRANSFORMERS_OFFLINE', '1')

import torch
from lerobot.configs.types import FeatureType, NormalizationMode, PolicyFeature
from lerobot.policies.factory import get_policy_class, make_policy_config, make_pre_post_processors

ROOT = Path(__file__).resolve().parents[1]
STATE = 'observation.state'
ENV = 'observation.environment_state'
ACTION = 'action'
CHUNK = 50
DT = 0.05
RAIL = 10.0
DEMO_MAX_DELTA = 0.0095


def make_config():
    return make_policy_config(
        'act', device='cpu', chunk_size=CHUNK, n_action_steps=CHUNK,
        dim_model=32, n_heads=4, dim_feedforward=64, n_encoder_layers=1,
        n_decoder_layers=1, dropout=0.0, use_vae=False,
        input_features={
            STATE: PolicyFeature(FeatureType.STATE, (1,)),
            ENV: PolicyFeature(FeatureType.ENV, (1,)),
        },
        output_features={ACTION: PolicyFeature(FeatureType.ACTION, (1,))},
        normalization_mapping=dict.fromkeys(('STATE', 'ENV', 'ACTION'), NormalizationMode.MEAN_STD),
    )


def observations(count, generator):
    """Sample arbitrary long moves, short moves, approaches and stationary examples."""
    center = torch.rand(count, 1, generator=generator)
    direction = torch.sign(torch.rand(count, 1, generator=generator) - 0.5)
    examples = torch.rand(count, 1, generator=generator)
    distance = torch.where(examples < 0.5, 0.65 * center, RAIL * center)
    distance = torch.where(examples < 0.18, 0.06 * center, distance)
    distance = torch.where(examples < 0.04, 0.0, distance)
    lower = torch.rand(count, 1, generator=generator) * (RAIL - distance)
    upper = lower + distance
    return torch.where(direction > 0, lower, upper), torch.where(direction > 0, upper, lower)


def demonstrations(position, target):
    """Generate smooth deceleration in the training data from each sampled state."""
    error = target - position
    actions = []
    for _ in range(CHUNK):
        movement = DEMO_MAX_DELTA * torch.tanh(error / 0.035)
        actions.append(movement)
        error = error - movement
    return torch.stack(actions, dim=1)


def fit(policy, preprocess, args):
    generator = torch.Generator().manual_seed(args.seed + 1)
    optimizer = torch.optim.AdamW(policy.parameters(), lr=0.002, fused=False)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, args.steps, eta_min=0.00008)
    start = perf_counter()
    pad = torch.zeros(args.batch, CHUNK, dtype=torch.bool)
    losses = []
    for step in range(args.steps):
        position, target = observations(args.batch, generator)
        batch = preprocess({
            STATE: position, ENV: target, ACTION: demonstrations(position, target),
        })
        batch['action_is_pad'] = pad
        loss, _ = policy(batch)
        optimizer.zero_grad()
        loss.backward()
        torch.nn.utils.clip_grad_norm_(policy.parameters(), 10.0)
        optimizer.step()
        schedule.step()
        if step == 0 or (step + 1) % 100 == 0 or step + 1 == args.steps:
            record = {'step': step + 1, 'normalized_l1': loss.item()}
            losses.append(record)
            print(record, f'elapsed={perf_counter() - start:.1f}s', flush=True)
    return losses, perf_counter() - start


@torch.inference_mode()
def evaluate(policy, preprocess, postprocess, seed):
    generator = torch.Generator().manual_seed(seed)
    position, goal = observations(256, generator)
    independent_pairs = torch.rand(2, 256, 1, generator=generator) * RAIL
    examples = [(0., 1.), (1., 2.5), (2.5, 4.), (4., 0.), (0., 10.), (10., 0.),
                (0., 0.), (10., 10.), (0.01, 0.), (9.99, 10.), (5.137, 5.137),
                (1.7, 8.3), (8.3, 2.7)]
    fixed = torch.tensor(examples).unsqueeze(-1)
    position = torch.cat((position, independent_pairs[0], fixed[:, 0]))
    goal = torch.cat((goal, independent_pairs[1], fixed[:, 1]))
    initial_position = position.clone()

    def predict(state):
        return postprocess(policy.predict_action_chunk(preprocess({STATE: state, ENV: goal})))

    actions = predict(position)
    mean_error = (actions - demonstrations(position, goal)).abs().mean().item()
    peak_action = 0.
    settled = torch.zeros(len(position), 1, dtype=torch.bool)
    max_rail_excursion = 0.
    bounded = torch.zeros_like(settled, dtype=torch.int64)
    for _ in range(240):
        if settled.all():
            break
        actions = predict(position)
        peak_action = max(peak_action, actions.abs().max().item())
        for action in actions[:, :5].unbind(dim=1):
            position += torch.where(settled, 0, action)
            max_rail_excursion = max(
                max_rail_excursion, (-position).max().item(), (position - RAIL).max().item()
            )
            arrived = ((position - goal).abs() <= 0.01) & (action.abs() / DT <= 0.01)
            bounded = torch.where(arrived & ~settled, bounded + 1, torch.zeros_like(bounded))
            settled |= bounded >= 10
    return {
        'seed': seed, 'source': 'reloaded local checkpoint', 'episode_count': len(position), 'settled_count': settled.sum().item(),
        'settling_position_tolerance_m': 0.01, 'settling_velocity_tolerance_mps': 0.01,
        'settling_seconds': 0.50, 'replan_every_actions': 5, 'max_actions_per_episode': 1200,
        'held_out_action_chunk_shape': list(actions.shape),
        'held_out_action_chunk_mean_absolute_error_m': mean_error,
        'peak_predicted_action_m': peak_action, 'peak_rail_excursion_m': max_rail_excursion,
        'max_final_error_m': (position - goal).abs().max().item(),
        'failed_cases': [
            dict(start_m=start, goal_m=target, ended_m=end)
            for start, target, end, success in zip(
                initial_position.flatten().tolist(), goal.flatten().tolist(),
                position.flatten().tolist(), settled.flatten().tolist(),
            )
            if not success
        ],
        'fixed_cases': [
            dict(start_m=start, goal_m=target, ended_m=end, settled=success)
            for (start, target), end, success in zip(
                examples, position[-len(examples):].flatten().tolist(),
                settled[-len(examples):].flatten().tolist(),
            )
        ],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'src/robot_policy_demo/models/axis-act')
    parser.add_argument('--report', type=Path, default=ROOT / 'artifacts/system1-act/learning.json')
    parser.add_argument('--seed', type=int, default=318)
    parser.add_argument('--steps', type=int, default=1800)
    parser.add_argument('--batch', type=int, default=48)
    parser.add_argument('--threads', type=int, default=2)
    args = parser.parse_args()

    torch.set_num_threads(args.threads)
    torch.set_num_interop_threads(1)
    torch.manual_seed(args.seed)
    config = make_config()
    policy_class = get_policy_class('act')
    policy = policy_class(config)
    stats = {
        STATE: {'mean': torch.tensor([RAIL / 2]), 'std': torch.tensor([RAIL / 2])},
        ENV: {'mean': torch.tensor([RAIL / 2]), 'std': torch.tensor([RAIL / 2])},
        ACTION: {'mean': torch.tensor([0.]), 'std': torch.tensor([0.01])},
    }
    pre, post = make_pre_post_processors(config, dataset_stats=stats)
    losses, elapsed = fit(policy, pre, args)
    policy.save_pretrained(args.output)
    for pipeline in (pre, post):
        pipeline.save_pretrained(args.output)
    saved_policy = policy_class.from_pretrained(args.output, config=config, strict=True)
    pre, post = make_pre_post_processors(config, pretrained_path=args.output)
    evaluation = evaluate(saved_policy.eval(), pre, post, args.seed + 2)
    report = {
        'training': {
            'seed': args.seed, 'training_data_seed': args.seed + 1, 'device': 'cpu',
            'torch_version': torch.__version__, 'torch_threads': torch.get_num_threads(),
            'batch_size': args.batch, 'steps': args.steps, 'seconds': elapsed,
            'parameter_count': sum(p.numel() for p in policy.parameters()),
            'data': 'online synthetic demonstrations sampled on the 0–10 m rail',
            'demonstration_max_displacement_m': DEMO_MAX_DELTA,
            'action_period_s': DT, 'loss': losses,
        },
        'evaluation': evaluation,
    }
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(f"Settled {evaluation['settled_count']}/{evaluation['episode_count']} episodes.", flush=True)


if __name__ == '__main__':
    main()

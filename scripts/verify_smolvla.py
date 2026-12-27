#!/usr/bin/env python3
"""Compare an asynchronous SmolVLA prediction with the v2 reference on local ROS 2."""

import argparse
from importlib.metadata import version
import json
import os
from pathlib import Path
import time


ROOT = Path(__file__).resolve().parents[1]
CACHE = Path.home() / '.cache/robot-vla-m1'
BENCHMARK = ROOT / 'v2' / 'artifacts' / 'benchmark'
SHAPE = (1, 50, 7)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device', choices=('cpu', 'mps'), default='cpu')
    parser.add_argument('--model', type=Path, default=os.environ.get(
        'VLA_MODEL_DIR', CACHE / 'smolvla-libero-1611e7bf8e0769ca05e39c7604fdee32a96dd82d'
    ))
    parser.add_argument('--vlm', type=Path, default=os.environ.get(
        'VLA_VLM_DIR', CACHE / 'smolvlm2-4cde9d208e19519c36917aa170fffc7e381aa0ad'
    ))
    parser.add_argument('--input', type=Path, default=ROOT / 'v2/tests/fixtures/black-bowl.npz')
    parser.add_argument('--reference', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--atol', type=float, default=1e-4)
    args = parser.parse_args()

    os.environ['HF_HUB_OFFLINE'] = '1'
    os.environ['TRANSFORMERS_OFFLINE'] = '1'
    import numpy as np
    import torch

    from robot_policy_demo.lerobot_policy import LeRobotPolicy

    if args.device == 'mps' and not torch.backends.mps.is_available():
        parser.error('MPS is unavailable')
    if not np.isfinite(args.atol) or args.atol < 0:
        parser.error('--atol must be finite and nonnegative')
    reference_path = args.reference or BENCHMARK / 'reference' / f'{args.device}_actions.npy'
    output_path = args.output or ROOT / 'artifacts/system1-lerobot' / f'smolvla-{args.device}.json'

    torch.set_num_threads(6)
    reference = np.load(reference_path, allow_pickle=False)
    if reference.shape != SHAPE or not np.isfinite(reference).all():
        raise ValueError(f'{reference_path} must contain finite actions shaped {SHAPE}')

    with np.load(args.input, allow_pickle=False) as data:
        batch = {
            'observation.state': torch.from_numpy(data['state']),
            'observation.images.image': torch.from_numpy(data['scene']).permute(2, 0, 1).float() / 255,
            'observation.images.image2': torch.from_numpy(data['wrist']).permute(2, 0, 1).float() / 255,
            'task': str(data['task']),
        }
        noise = torch.from_numpy(data['noise'])

    policy = LeRobotPolicy.from_pretrained(args.model, device=args.device, vlm=args.vlm)
    actions, ros_result = predict_with_ros(policy, batch, noise)
    result_shape = tuple(actions.shape)
    actions = actions.numpy()
    finite = bool(np.isfinite(actions).all())
    delta = np.abs(reference - actions) if result_shape == SHAPE and finite else None
    max_abs_error = float(delta.max()) if delta is not None else None
    report = {
        'device': args.device,
        'checkpoint': str(args.model),
        'vlm': str(args.vlm),
        'lerobot': version('lerobot'),
        'torch': torch.__version__,
        'fixture': str(args.input),
        'reference': str(reference_path),
        'shape': result_shape,
        'finite': finite,
        'atol': args.atol,
        'max_abs_error': max_abs_error,
        'mean_abs_error': float(delta.mean()) if delta is not None else None,
        **ros_result,
    }
    report['passed'] = (
        max_abs_error is not None and max_abs_error <= args.atol
        and ros_result['callbacks_while_inference_pending'] > 0
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps(report, indent=2))
    print(f'Report saved to {output_path}')
    return 0 if report['passed'] else 1


def predict_with_ros(policy, batch, noise):
    """Run the real worker while a private TimedTrajectory topic loops back a fixed probe."""
    import rclpy
    from robot_policy_interfaces.msg import TimedTrajectory

    from robot_policy_demo.inference_worker import InferenceWorker

    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    node = None
    worker = None
    try:
        node = rclpy.create_node(f'verify_smolvla_{os.getpid()}')
        topic = '~/trajectory_probe'
        publisher = node.create_publisher(TimedTrajectory, topic, 10)
        probe = TimedTrajectory(times=[0.05], positions=[0.0], request_id=1)
        future = None
        received = 0
        received_pending = 0

        def receive(message):
            nonlocal received, received_pending
            if message == probe:
                received += 1
                if future is not None and not future.done():
                    received_pending += 1

        subscription = node.create_subscription(TimedTrajectory, topic, receive, 10)
        node.create_timer(0.01, lambda: publisher.publish(probe))
        deadline = time.monotonic() + 3
        while received == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not received:
            raise RuntimeError('No local TimedTrajectory loopback before inference')

        worker = InferenceWorker(policy)
        start = time.monotonic()
        future = worker.submit(batch, generation=1, noise=noise)
        while not future.done():
            rclpy.spin_once(node, timeout_sec=0.01)
        actions = future.result()
        return actions, {
            'inference_seconds': time.monotonic() - start,
            'topic': subscription.topic_name,
            'callbacks_while_inference_pending': received_pending,
        }
    finally:
        if worker is not None:
            worker.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

"""Unit tests for the LeRobot observation and action-chunk adapter."""

from importlib.util import find_spec
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

from robot_policy_demo.lerobot_policy import LeRobotPolicy


@unittest.skipUnless(find_spec('torch'), 'requires the optional LeRobot runtime')
class TestLeRobotPolicy(unittest.TestCase):
    def test_runs_processors_and_preserves_all_action_dimensions(self):
        import torch

        raw = {'observation.state': torch.tensor([1.0]), 'task': 'reach'}
        processed = {'observation.state': torch.tensor([[2.0]]), 'task': ['reach']}
        noise = torch.zeros(1, 2, 32)
        prediction = torch.arange(14.0).reshape(1, 2, 7)
        model = Mock()
        pre = Mock(return_value=processed)
        post = Mock(return_value=prediction + 1)

        def predict(batch, *, noise):
            self.assertTrue(torch.is_inference_mode_enabled())
            self.assertEqual(batch, processed)
            self.assertEqual(noise.shape, (1, 2, 32))
            return prediction

        model.predict_action_chunk.side_effect = predict
        adapter = LeRobotPolicy(model, pre, post, 'cpu')
        actions = adapter.predict_action_chunk(raw, noise=noise)

        pre.assert_called_once_with(raw)
        self.assertIsNot(pre.call_args.args[0], raw)
        post.assert_called_once_with(prediction)
        self.assertEqual(actions.device.type, 'cpu')
        torch.testing.assert_close(actions, prediction + 1)

        adapter.reset()
        model.reset.assert_called_once_with()
        pre.reset.assert_called_once_with()
        post.reset.assert_called_once_with()

    def test_rejects_action_chunk_with_more_than_one_observation(self):
        import torch

        model = Mock()
        model.predict_action_chunk.return_value = torch.zeros(2, 3, 7)
        adapter = LeRobotPolicy(model, lambda batch: batch, lambda action: action, 'cpu')

        with self.assertRaisesRegex(ValueError, r'\[1, T, D\]'):
            adapter.predict_action_chunk({})

    @unittest.skipUnless(find_spec('lerobot'), 'requires the optional LeRobot runtime')
    def test_loads_local_act_checkpoint(self):
        import torch
        from lerobot.configs.types import FeatureType, NormalizationMode, PolicyFeature
        from lerobot.policies.factory import (
            get_policy_class, make_policy_config, make_pre_post_processors,
        )

        config = make_policy_config(
            'act',
            device='cpu',
            chunk_size=50,
            n_action_steps=50,
            dim_model=16,
            n_heads=2,
            dim_feedforward=32,
            n_encoder_layers=1,
            use_vae=False,
            input_features={
                'observation.state': PolicyFeature(FeatureType.STATE, (1,)),
                'observation.environment_state': PolicyFeature(FeatureType.ENV, (1,)),
            },
            output_features={'action': PolicyFeature(FeatureType.ACTION, (1,))},
            normalization_mapping={
                'ACTION': NormalizationMode.IDENTITY,
                'STATE': NormalizationMode.IDENTITY,
            },
        )
        with TemporaryDirectory() as model:
            get_policy_class('act')(config).save_pretrained(model)
            for processor in make_pre_post_processors(config):
                processor.save_pretrained(model)
            adapter = LeRobotPolicy.from_pretrained(model)
            actions = adapter.predict_action_chunk({
                'observation.state': torch.tensor([0.0]),
                'observation.environment_state': torch.tensor([1.0]),
            })

        self.assertEqual(adapter.config.type, 'act')
        self.assertEqual(actions.shape, (1, 50, 1))
        self.assertTrue(torch.isfinite(actions).all())

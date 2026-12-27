"""Load a local LeRobot checkpoint and predict postprocessed action chunks."""

import json
from pathlib import Path


class LeRobotPolicy:
    """Predict from one unbatched LeRobot observation and return CPU [1, T, D] actions."""

    def __init__(self, policy, preprocessor, postprocessor, device):
        self._policy = policy
        self._preprocessor = preprocessor
        self._postprocessor = postprocessor
        self._device = device

    @property
    def config(self):
        """Expose the checkpoint's declared observation and action features."""
        return self._policy.config

    @classmethod
    def from_pretrained(cls, model, device='cpu', vlm=None):
        """Load a complete local checkpoint, optionally with a local SmolVLM directory."""
        return cls(*load_policy_components(model, device, vlm), device)

    def reset(self):
        """Clear state in the model and both processor pipelines."""
        self._policy.reset()
        self._preprocessor.reset()
        self._postprocessor.reset()

    def predict_action_chunk(self, batch, **kwargs):
        """Run the checkpoint's processors around LeRobot chunk inference."""
        import torch

        with torch.inference_mode():
            processed = self._preprocessor(dict(batch))
            processed = {
                key: value.to(self._device) if torch.is_tensor(value) else value
                for key, value in processed.items()
            }
            kwargs = {
                key: value.to(self._device) if torch.is_tensor(value) else value
                for key, value in kwargs.items()
            }
            actions = self._postprocessor(
                self._policy.predict_action_chunk(processed, **kwargs)
            ).cpu()
        if actions.ndim != 3 or actions.shape[0] != 1:
            raise ValueError(f'Expected [1, T, D] actions, got {tuple(actions.shape)}')
        return actions


def load_policy_components(model, device, vlm=None, *, preprocess_on_device=False):
    """Load the model and processor pair shared by native and offline inference."""
    import draccus
    import torch
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors

    model = Path(model).expanduser()
    device = torch.device(device)
    raw = json.loads((model / 'config.json').read_text())
    policy_class = get_policy_class(raw['type'])
    # draccus.parse in LeRobot 0.7.1 fails on Python 3.14. Decode the
    # registered config directly and stage checkpoint loading on the CPU.
    config = draccus.decode(
        PreTrainedConfig, dict(raw, device='cpu', trust_remote_code=False)
    )
    config.pretrained_path = model
    config.use_amp = False
    pre_overrides = _device_processor_override(
        model / 'policy_preprocessor.json', device if preprocess_on_device else 'cpu'
    )
    post_overrides = _device_processor_override(model / 'policy_postprocessor.json', 'cpu')
    if config.type == 'smolvla':
        config.load_vlm_weights = False  # This checkpoint contains the full VLM weights.
        config.compile_model = False
        if vlm is not None:
            config.vlm_model_name = str(Path(vlm).expanduser())
            pre_overrides['tokenizer_processor'] = {'tokenizer_name': config.vlm_model_name}
    elif vlm is not None:
        raise ValueError('A separate VLM directory is only supported for SmolVLA')

    policy = policy_class.from_pretrained(model, config=config, strict=True).eval()
    if config.type == 'smolvla':
        policy.float()
    pre, post = make_pre_post_processors(
        config,
        pretrained_path=model,
        preprocessor_overrides=pre_overrides,
        postprocessor_overrides=post_overrides,
    )
    policy.to(device)
    config.device = str(device)
    return policy, pre, post


def _device_processor_override(path, device):
    """Override an existing saved device step."""
    if path.is_file():
        steps = json.loads(path.read_text())['steps']
        if any(step.get('registry_name') == 'device_processor' for step in steps):
            return {'device_processor': {'device': str(device)}}
    return {}

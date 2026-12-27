"""Skip temporal zero padding in the frozen Wan encoder for one-frame LIBERO inputs."""

from contextlib import contextmanager
from types import MethodType

from torch.nn.functional import conv3d, pad


def _one_frame(layer, x, cache_x=None):
    if x.shape[2] != 1 or cache_x is not None:
        return type(layer).forward(layer, x, cache_x)
    # The first two planes of this causal 3-frame convolution see only zeros.
    # Keep the original spatial pad, MPS Conv3d, dtype, bias and final weight plane.
    return conv3d(
        pad(x, layer._padding[:4]),
        layer.weight[:, :, -1:],
        layer.bias,
        layer.stride,
        0,
        layer.dilation,
        layer.groups,
    )


@contextmanager
def single_frame_encoder(encoder):
    """Specialize this encoder instance only, leaving the decoder and checkpoint untouched."""
    from smolwam.nn.wan_vae import CausalConv3d

    layers = [
        m
        for m in encoder.modules()
        if isinstance(m, CausalConv3d)
        and 'forward' not in vars(m)
        and m.kernel_size[0] == 3
        and m.dilation[0] == 1
        and m._padding[4:] == (2, 0)
    ]
    try:
        for layer in layers:
            layer.forward = MethodType(_one_frame, layer)
        yield len(layers)
    finally:
        for layer in layers:
            del layer.forward

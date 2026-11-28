import numpy as np
import pytest

from wobble.mlp import INPUT_SCALE, Mlp, train
from wobble.quant import quantize, quantize_multiplier


@pytest.mark.parametrize("real", [1e-6, 0.003, 0.5, 0.75, 0.9999, 1.0, 3.7])
def test_quantize_multiplier(real):
    mult, shift = quantize_multiplier(real)
    assert 2 ** 30 <= mult < 2 ** 31
    assert abs(mult / 2 ** shift - real) / real < 1e-8


@pytest.fixture(scope="module")
def linear_task():
    """Learn a linear controller, like the PID without saturation."""
    rng = np.random.default_rng(0)
    raw = rng.uniform([-0.24, -2.4, -99.0], [0.24, 2.4, 99.0], size=(4000, 3))  # inside INPUT_SCALE
    k = np.array([3.0, 0.5, 0.003])
    y = np.clip(raw @ k, -1.0, 1.0)
    net = Mlp.init(np.random.default_rng(1))
    train(net, raw * INPUT_SCALE, y, epochs=120, rng=np.random.default_rng(2))
    return raw, y, net


def test_weight_count_in_range(linear_task):
    _, _, net = linear_task
    assert 100 <= net.n_weights() <= 1000


def test_float_net_learns(linear_task):
    raw, y, net = linear_task
    assert np.mean((net.forward(raw * INPUT_SCALE) - y) ** 2) < 1e-3


def test_quantized_close_to_float(linear_task):
    raw, y, net = linear_task
    q = quantize(net, raw * INPUT_SCALE)
    u_f = np.clip(net.forward(raw[:300] * INPUT_SCALE), -1, 1)
    u_q = np.array([q(*r) for r in raw[:300]])
    # int8 weights, int16 activations: much finer than int8 activations.
    assert np.max(np.abs(u_f - u_q)) < 0.03
    assert np.mean(np.abs(u_f - u_q)) < 0.005


def test_input_rounding_is_half_away_from_zero(linear_task):
    raw, _, net = linear_task
    q = quantize(net, raw * INPUT_SCALE)
    # theta = 0.5 / in_scale[0] lies exactly between two steps
    half = 0.5 / q.in_scale[0]
    assert q.quantize_input(half, 0.0, 0.0)[0] == 1
    assert q.quantize_input(-half, 0.0, 0.0)[0] == -1

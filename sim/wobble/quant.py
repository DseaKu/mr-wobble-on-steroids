"""int8 quantization of the MLP, bit-exact with `firmware/src/control/mlp_int8.c`.

Scheme (symmetric, zero point 0):
  - weights: int8, one scale per layer, s_w = max|W| / 127
  - activations: int8, one scale per layer, from calibration data
  - bias: int32 at scale s_w * s_in
  - accumulator: int32
  - requantize: y = clamp((acc * mult + (1 << (shift - 1))) >> shift)
    with mult in [2^30, 2^31) and shift >= 1, so that mult / 2^shift = s_w*s_in/s_out
  - ReLU on hidden layers: clamp to [0, 127]; output layer: clamp to [-127, 127]

All integer operations use Python ints (arbitrary size) or int64, and the C
code uses int64 for acc * mult. The `>>` is an arithmetic shift on both sides.
"""

from dataclasses import dataclass

import numpy as np

from .mlp import INPUT_SCALE, Mlp


@dataclass
class QLayer:
    w: np.ndarray  # int8 (n_out, n_in)
    b: np.ndarray  # int32 (n_out,)
    mult: int
    shift: int
    relu: bool


@dataclass
class QMlp:
    layers: list[QLayer]
    in_scale: np.ndarray  # float: q_in = round(x_raw * in_scale) per input
    out_scale: float  # float: u = q_out * out_scale

    def n_weights(self) -> int:
        return sum(L.w.size + L.b.size for L in self.layers)

    def forward_q(self, q_in: np.ndarray) -> int:
        """Integer inference. q_in: int8 array (3,). Returns int8 output."""
        h = [int(v) for v in q_in]
        for L in self.layers:
            out = []
            for r in range(L.w.shape[0]):
                acc = int(L.b[r]) + sum(int(L.w[r, c]) * h[c] for c in range(L.w.shape[1]))
                y = (acc * L.mult + (1 << (L.shift - 1))) >> L.shift
                lo = 0 if L.relu else -127
                out.append(max(lo, min(127, y)))
            h = out
        return h[0]

    def quantize_input(self, theta: float, gyro: float, wheel_speed: float) -> np.ndarray:
        # float32 and round half away from zero, like roundf() in mlp_int8.c.
        x = np.array([theta, gyro, wheel_speed], dtype=np.float32) * self.in_scale.astype(np.float32)
        r = np.sign(x) * np.floor(np.abs(x) + np.float32(0.5))
        return np.clip(r, -127, 127).astype(np.int8)

    def __call__(self, theta: float, gyro: float, wheel_speed: float, dt: float = 0.0) -> float:
        q = self.forward_q(self.quantize_input(theta, gyro, wheel_speed))
        return float(np.clip(q * self.out_scale, -1.0, 1.0))


def quantize_multiplier(real: float) -> tuple[int, int]:
    """Return (mult, shift) so that mult / 2^shift ~= real, mult in [2^30, 2^31)."""
    assert 0.0 < real < 2.0 ** 30, real
    shift = 0
    while real >= 1.0:
        real /= 2.0
        shift -= 1
    while real < 0.5:
        real *= 2.0
        shift += 1
    mult = int(round(real * (1 << 31)))
    shift += 31
    if mult == (1 << 31):
        mult //= 2
        shift -= 1
    assert 1 <= shift <= 62, shift
    return mult, shift


def quantize(net: Mlp, X_calib: np.ndarray, out_range: float = 1.0) -> QMlp:
    """X_calib: normalized inputs (n, 3) for activation ranges."""
    _, acts = net.forward(X_calib, cache=True)
    # Activation scales. Input: fixed so that |x_norm| <= 1 maps to 127.
    s_act = [1.0 / 127.0]
    for a in acts[1:-1]:
        s_act.append(max(float(np.percentile(np.abs(a), 99.9)), 1e-6) / 127.0)
    s_act.append(out_range / 127.0)

    layers = []
    for i, (W, b) in enumerate(zip(net.W, net.b)):
        s_w = max(float(np.max(np.abs(W))), 1e-8) / 127.0
        s_in, s_out = s_act[i], s_act[i + 1]
        wq = np.clip(np.round(W / s_w), -127, 127).astype(np.int8)
        bq = np.round(b / (s_w * s_in)).astype(np.int64)
        assert np.all(np.abs(bq) < 2 ** 31)
        mult, shift = quantize_multiplier(s_w * s_in / s_out)
        layers.append(QLayer(wq, bq.astype(np.int32), mult, shift, relu=i < len(net.W) - 1))

    in_scale = INPUT_SCALE / s_act[0]
    return QMlp(layers, in_scale, s_act[-1])

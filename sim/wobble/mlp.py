"""Small MLP in NumPy: 3 -> 16 -> 16 -> 1, ReLU hidden layers, linear output.

Weights: 3*16 + 16 + 16*16 + 16 + 16*1 + 1 = 353.

Inputs are normalized with fixed scales (INPUT_SCALE) so the network sees
values of about [-1, 1]. The firmware uses the same scales.
"""

from dataclasses import dataclass, field

import numpy as np

LAYERS = (3, 16, 16, 1)
# theta [rad], gyro [rad/s], wheel_speed [rad/s] -> about [-1, 1]
INPUT_SCALE = np.array([1.0 / 0.25, 1.0 / 2.5, 1.0 / 100.0])


@dataclass
class Mlp:
    W: list[np.ndarray] = field(default_factory=list)
    b: list[np.ndarray] = field(default_factory=list)

    @staticmethod
    def init(rng: np.random.Generator, layers=LAYERS) -> "Mlp":
        W, b = [], []
        for n_in, n_out in zip(layers[:-1], layers[1:]):
            W.append(rng.normal(0.0, np.sqrt(2.0 / n_in), (n_out, n_in)))
            b.append(np.zeros(n_out))
        return Mlp(W, b)

    def n_weights(self) -> int:
        return sum(w.size + bb.size for w, bb in zip(self.W, self.b))

    def forward(self, x: np.ndarray, cache: bool = False):
        """x: (n, 3) normalized inputs. Returns (n,) outputs (and activations)."""
        acts = [x]
        h = x
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            h = h @ W.T + b
            if i < len(self.W) - 1:
                h = np.maximum(h, 0.0)
            acts.append(h)
        out = h[:, 0]
        return (out, acts) if cache else out

    def __call__(self, theta: float, gyro: float, wheel_speed: float, dt: float = 0.0) -> float:
        x = np.array([[theta, gyro, wheel_speed]]) * INPUT_SCALE
        return float(np.clip(self.forward(x)[0], -1.0, 1.0))


def train(net: Mlp, X: np.ndarray, y: np.ndarray, epochs: int = 300, batch: int = 256,
          lr: float = 3e-3, rng: np.random.Generator | None = None, verbose: bool = False) -> list[float]:
    """Adam on mean squared error. X is normalized, y is the teacher output."""
    rng = rng or np.random.default_rng(0)
    params = net.W + net.b
    m = [np.zeros_like(q) for q in params]
    v = [np.zeros_like(q) for q in params]
    b1, b2, eps = 0.9, 0.999, 1e-8
    t = 0
    losses = []
    n = len(X)
    nl = len(net.W)
    for ep in range(epochs):
        idx = rng.permutation(n)
        for s in range(0, n, batch):
            j = idx[s:s + batch]
            out, acts = net.forward(X[j], cache=True)
            err = (out - y[j])[:, None]  # (B, 1)
            grad_W, grad_b = [None] * nl, [None] * nl
            d = 2.0 * err / len(j)
            for i in reversed(range(nl)):
                grad_W[i] = d.T @ acts[i]
                grad_b[i] = d.sum(axis=0)
                if i > 0:
                    d = (d @ net.W[i]) * (acts[i] > 0)
            grads = grad_W + grad_b
            t += 1
            for k, (q, g) in enumerate(zip(params, grads)):
                m[k] = b1 * m[k] + (1 - b1) * g
                v[k] = b2 * v[k] + (1 - b2) * g * g
                q -= lr * (m[k] / (1 - b1 ** t)) / (np.sqrt(v[k] / (1 - b2 ** t)) + eps)
        if ep % 50 == 0 or ep == epochs - 1:
            loss = float(np.mean((net.forward(X) - y) ** 2))
            losses.append(loss)
            if verbose:
                print(f"epoch {ep:4d}  mse {loss:.2e}")
    return losses

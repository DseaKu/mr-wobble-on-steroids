"""Train the small network to copy the PID controller, quantize it, export C.

Usage (from sim/):
  .venv/bin/python train.py            # train, evaluate, write C files
  .venv/bin/python train.py --quick    # smaller run for a fast check

Output:
  firmware/src/control/nn_model.c        int8 weights and PID gains
  firmware/tests/control/src/nn_vectors.h  test vectors for the C inference
"""

import argparse
from pathlib import Path

import numpy as np

from wobble.closed_loop import DT, run
from wobble.export_c import write_model, write_vectors
from wobble.mlp import INPUT_SCALE, Mlp, train
from wobble.observer import ObserverParams, WheelObserver
from wobble.pid import Pid, design_gains
from wobble.plant import wobble_man_params
from wobble.quant import quantize
from wobble.sensors import ImuModel

PLANT = wobble_man_params()


def observer_params(p=PLANT) -> ObserverParams:
    """The firmware observer uses the nominal model."""
    return ObserverParams(tau_stall=p.tau_stall, w_noload=p.w_noload, I_w=p.I_w, b_w=p.b_w)


def mismatched_observer(rng) -> WheelObserver:
    """Observer with up to +-30 % error in torque and inertia (robustness)."""
    o = observer_params()
    o.tau_stall *= rng.uniform(0.7, 1.3)
    o.I_w *= rng.uniform(0.7, 1.3)
    return WheelObserver(o)

ROOT = Path(__file__).resolve().parent.parent
MODEL_C = ROOT / "firmware/src/control/nn_model.c"
VECTORS_H = ROOT / "firmware/tests/control/src/nn_vectors.h"


def random_x0(rng):
    return [rng.uniform(-0.12, 0.12), rng.uniform(-0.5, 0.5), rng.uniform(-20.0, 20.0)]


def random_push(rng):
    """A short push plus a constant offset (center of mass not exactly above the axle)."""
    t0, amp = rng.uniform(0.5, 3.0), rng.uniform(-0.002, 0.002)
    offset = PLANT.m * PLANT.g * PLANT.l * np.sin(np.deg2rad(rng.uniform(-2.0, 2.0)))
    return lambda t: offset + (amp if t0 <= t < t0 + 0.05 else 0.0)


def random_imu(rng, seed):
    """Residual gyro bias after the startup calibration."""
    return ImuModel(gyro_bias=rng.normal(0, 0.005), rng=np.random.default_rng(seed))


def collect(gains, episodes: int, rng) -> tuple[np.ndarray, np.ndarray]:
    """Run the PID with action noise. Label = clean PID output (teacher)."""
    X, y = [], []
    for ep in range(episodes):
        pid = Pid(gains)
        tr = run(pid.update, random_x0(rng), seconds=3.0, p=PLANT, imu=random_imu(rng, ep),
                 dist=random_push(rng), u_noise=0.2, rng=np.random.default_rng(10_000 + ep),
                 observer=mismatched_observer(rng))
        X.append(tr.obs)
        y.append(tr.u)
    return np.concatenate(X), np.concatenate(y)


def evaluate(controller_factory, trials: int, seed: int) -> float:
    """Share of trials that stay up for 5 s from a random start with a push."""
    rng = np.random.default_rng(seed)
    ok = 0
    for k in range(trials):
        tr = run(controller_factory(), random_x0(rng), seconds=5.0, p=PLANT,
                 imu=random_imu(rng, 50_000 + k), dist=random_push(rng),
                 observer=mismatched_observer(rng))
        ok += not tr.fell
    return ok / trials


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--no-export", action="store_true")
    args = ap.parse_args()

    episodes, epochs, trials = (40, 60, 20) if args.quick else (300, 300, 100)
    rng = np.random.default_rng(42)
    gains = design_gains(PLANT, DT)
    print(f"PID gains: kp={gains.kp:.3f} ki={gains.ki:.3f} kd={gains.kd:.3f} kw={gains.kw:.4f}")

    obs, u = collect(gains, episodes, rng)
    X = obs * INPUT_SCALE
    print(f"dataset: {len(X)} samples")

    net = Mlp.init(np.random.default_rng(0))
    train(net, X, u, epochs=epochs, rng=np.random.default_rng(1), verbose=True)
    q = quantize(net, X)
    print(f"weights: {net.n_weights()}")

    for name, factory in [("PID", lambda: Pid(gains).update), ("NN float", lambda: net),
                          ("NN int8", lambda: q)]:
        print(f"{name:9s} success: {evaluate(factory, trials, seed=7):.0%}")

    if not args.no_export:
        write_model(q, gains, observer_params(), MODEL_C)
        idx = np.random.default_rng(3).choice(len(obs), 64, replace=False)
        q_in = np.array([q.quantize_input(*obs[i]) for i in idx])
        A = 32767
        edge = np.array([[0, 0, 0], [A, A, A], [-A, -A, -A], [A, -A, 0], [-A, A, 0]], dtype=np.int16)
        write_vectors(q, np.concatenate([edge, q_in]), VECTORS_H)
        print(f"wrote {MODEL_C.relative_to(ROOT)} and {VECTORS_H.relative_to(ROOT)}")


if __name__ == "__main__":
    main()

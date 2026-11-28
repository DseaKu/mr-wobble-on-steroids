"""Closed-loop simulation at the firmware rate (200 Hz)."""

from dataclasses import dataclass
from typing import Callable

import numpy as np

from .plant import PlantParams, step
from .sensors import CompFilter, ImuModel

DT = 0.005  # 200 Hz, same as PERIOD_US in firmware/src/main.c
FALL_ANGLE = np.deg2rad(30.0)

# controller(theta_est, gyro, wheel_speed, dt) -> u
Controller = Callable[[float, float, float, float], float]


@dataclass
class Trace:
    t: np.ndarray
    x: np.ndarray  # true state, shape (n, 3)
    obs: np.ndarray  # controller inputs [theta_est, gyro, wheel_speed], shape (n, 3)
    u: np.ndarray
    fell: bool


def run(controller: Controller, x0, seconds: float = 5.0, p: PlantParams | None = None,
        imu: ImuModel | None = None, dist: Callable[[float], float] | None = None,
        u_noise: float = 0.0, rng: np.random.Generator | None = None) -> Trace:
    p = p or PlantParams()
    imu = imu or ImuModel()
    rng = rng or np.random.default_rng(1)
    filt = CompFilter()
    x = np.array(x0, dtype=float)
    n = int(round(seconds / DT))
    ts, xs, obs, us = [], [], [], []
    fell = False
    for i in range(n):
        t = i * DT
        ay, az, gyro = imu.read(x[0], x[1])
        theta_est = filt.update(ay, az, gyro, DT)
        u = controller(theta_est, gyro, float(x[2]), DT)
        u_applied = float(np.clip(u + rng.normal(0.0, u_noise), -1.0, 1.0)) if u_noise else u
        ts.append(t)
        xs.append(x.copy())
        obs.append((theta_est, gyro, float(x[2])))
        us.append(u)
        x = step(p, x, u_applied, DT, dist(t) if dist else 0.0)
        if abs(x[0]) > FALL_ANGLE:
            fell = True
            break
    return Trace(np.array(ts), np.array(xs), np.array(obs), np.array(us), fell)

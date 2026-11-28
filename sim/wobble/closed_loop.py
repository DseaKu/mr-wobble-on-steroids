"""Closed-loop simulation at the firmware rate (200 Hz)."""

from dataclasses import dataclass
from typing import Callable

import numpy as np

from .observer import WheelObserver
from .plant import PlantParams, step
from .sensors import CompFilter, ImuModel

DT = 0.005  # 200 Hz, same as PERIOD_US in firmware/src/main.c
FALL_ANGLE = np.deg2rad(30.0)
HALL_PULSES_PER_TURN = 1
HALL_TIMEOUT = 0.25  # s without a pulse: speed below the measurable range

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
        u_noise: float = 0.0, rng: np.random.Generator | None = None,
        observer: WheelObserver | None = None, hall: bool = False) -> Trace:
    """observer=None: the controller gets the true wheel speed (encoder).
    observer given: the controller gets the observer estimate, optionally
    corrected by a Hall sensor with HALL_PULSES_PER_TURN pulses per turn."""
    p = p or PlantParams()
    imu = imu or ImuModel()
    rng = rng or np.random.default_rng(1)
    filt = CompFilter()
    x = np.array(x0, dtype=float)
    if observer is not None:
        observer.reset(0.0)
        observer.w_abs = x[1] + x[2]
    n = int(round(seconds / DT))
    ts, xs, obs, us = [], [], [], []
    fell = False
    wheel_angle = 0.0
    last_pulse_t = None
    step_angle = 2 * np.pi / HALL_PULSES_PER_TURN
    for i in range(n):
        t = i * DT
        ay, az, gyro = imu.read(x[0], x[1])
        theta_est = filt.update(ay, az, gyro, DT)
        if observer is None:
            wheel = float(x[2])
        else:
            wheel = observer.wheel_speed(gyro)
        u = controller(theta_est, gyro, wheel, DT)
        u_applied = float(np.clip(u + rng.normal(0.0, u_noise), -1.0, 1.0)) if u_noise else u
        ts.append(t)
        xs.append(x.copy())
        obs.append((theta_est, gyro, wheel))
        us.append(u)
        x_next = step(p, x, u_applied, DT, dist(t) if dist else 0.0)
        if observer is not None:
            # The next gyro sample is not known yet; use the current one.
            observer.update(u_applied, True, gyro, DT)
            if hall:
                prev = wheel_angle
                wheel_angle += 0.5 * (x[2] + x_next[2]) * DT
                if np.floor(wheel_angle / step_angle) != np.floor(prev / step_angle):
                    if last_pulse_t is not None:
                        observer.hall_correct(step_angle / max(t + DT - last_pulse_t, 1e-4), gyro)
                    last_pulse_t = t + DT
                elif last_pulse_t is not None and t - last_pulse_t > HALL_TIMEOUT:
                    last_pulse_t = None
        x = x_next
        if abs(x[0]) > FALL_ANGLE:
            fell = True
            break
    return Trace(np.array(ts), np.array(xs), np.array(obs), np.array(us), fell)

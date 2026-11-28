"""Reaction-wheel inverted pendulum model.

State x = [theta, theta_dot, wheel_speed]
  theta        body angle from upright [rad], positive = falls to + side
  theta_dot    body angular speed [rad/s] (the gyro measures this)
  wheel_speed  wheel speed relative to the body [rad/s] (the encoder measures this)

Input u in [-1, 1]: normalized motor voltage (PWM duty with sign).

The motor torque acts on the wheel. The reaction torque acts on the body:
  I_b * theta_ddot          = m*g*l*sin(theta) - tau - b_b*theta_dot
  I_w * (theta_ddot + w_dot) = tau - b_w*wheel_speed
  tau = tau_stall * (u - wheel_speed / w_noload)     (DC motor with back-EMF)

The parameters are estimates. Replace them with measured values when the
hardware exists.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class PlantParams:
    m: float = 0.5  # body mass incl. wheel [kg]
    l: float = 0.10  # pivot to center of mass [m]
    g: float = 9.81
    I_b: float = 0.006  # body inertia about the pivot, without wheel spin [kg m^2]
    I_w: float = 0.0005  # wheel inertia about its axle [kg m^2]
    tau_stall: float = 0.25  # motor stall torque at u = 1 [N m]
    w_noload: float = 300.0  # motor no-load speed at u = 1 [rad/s]
    b_b: float = 0.001  # body friction [N m s]
    b_w: float = 0.00005  # wheel friction [N m s]


def motor_torque(p: PlantParams, u: float, wheel_speed: float) -> float:
    u = float(np.clip(u, -1.0, 1.0))
    return p.tau_stall * (u - wheel_speed / p.w_noload)


def deriv(p: PlantParams, x: np.ndarray, u: float, tau_dist: float = 0.0) -> np.ndarray:
    theta, theta_dot, w = x
    tau = motor_torque(p, u, w)
    theta_ddot = (p.m * p.g * p.l * np.sin(theta) - tau - p.b_b * theta_dot + tau_dist) / p.I_b
    w_dot = (tau - p.b_w * w) / p.I_w - theta_ddot
    return np.array([theta_dot, theta_ddot, w_dot])


def step(p: PlantParams, x: np.ndarray, u: float, dt: float, tau_dist: float = 0.0,
         substeps: int = 4) -> np.ndarray:
    """RK4 integration over dt with a constant input (zero-order hold)."""
    h = dt / substeps
    for _ in range(substeps):
        k1 = deriv(p, x, u, tau_dist)
        k2 = deriv(p, x + 0.5 * h * k1, u, tau_dist)
        k3 = deriv(p, x + 0.5 * h * k2, u, tau_dist)
        k4 = deriv(p, x + h * k3, u, tau_dist)
        x = x + (h / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
    return x


def linearize(p: PlantParams) -> tuple[np.ndarray, np.ndarray]:
    """Continuous-time A, B around the upright point x = 0, u = 0."""
    k = p.tau_stall / p.w_noload
    a_tt = p.m * p.g * p.l / p.I_b
    # theta_ddot = a_tt*theta - b_b/I_b*theta_dot + k/I_b*w - tau_stall/I_b*u
    row1 = np.array([a_tt, -p.b_b / p.I_b, k / p.I_b])
    b1 = -p.tau_stall / p.I_b
    # w_dot = (tau - b_w w)/I_w - theta_ddot
    row2 = np.array([0.0, 0.0, (-k - p.b_w) / p.I_w]) - row1
    b2 = p.tau_stall / p.I_w - b1
    A = np.array([[0.0, 1.0, 0.0], row1, row2])
    B = np.array([[0.0], [b1], [b2]])
    return A, B

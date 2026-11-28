"""Balance controller: PID on the angle plus wheel-speed feedback.

The same algorithm is in `firmware/src/control/pid.c`.

  u = kp*theta + ki*integral(theta) + kd*theta_dot + kw*wheel_speed

The wheel-speed term stops the wheel from spinning up without limit.
The output is clamped to [-1, 1]. The integrator stops when the output
saturates (anti-windup).
"""

from dataclasses import dataclass

import numpy as np

from .plant import PlantParams, linearize


@dataclass
class PidGains:
    kp: float
    ki: float
    kd: float
    kw: float
    i_limit: float = 0.5  # max |ki * integral|


@dataclass
class Pid:
    gains: PidGains
    integral: float = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def update(self, theta: float, theta_dot: float, wheel_speed: float, dt: float) -> float:
        g = self.gains
        u_pd = g.kp * theta + g.kd * theta_dot + g.kw * wheel_speed
        new_integral = self.integral + theta * dt
        i_term = g.ki * new_integral
        if g.ki != 0.0:
            i_term = float(np.clip(i_term, -g.i_limit, g.i_limit))
            new_integral = i_term / g.ki
        u = u_pd + i_term
        if -1.0 < u < 1.0:
            self.integral = new_integral  # anti-windup: only integrate when not saturated
        return float(np.clip(u, -1.0, 1.0))


def dlqr(A: np.ndarray, B: np.ndarray, Q: np.ndarray, R: np.ndarray, iters: int = 5000) -> np.ndarray:
    P = Q.copy()
    for _ in range(iters):
        K = np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)
        P_next = Q + A.T @ P @ (A - B @ K)
        if np.max(np.abs(P_next - P)) < 1e-10:
            P = P_next
            break
        P = P_next
    return np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)


def design_gains(p: PlantParams, dt: float) -> PidGains:
    """Start values for kp, kd, kw from a discrete LQR on the linear model.

    u = -K x, so kp = -K[0], kd = -K[1], kw = -K[2]. ki starts small.
    """
    A, B = linearize(p)
    Ad = np.eye(3) + A * dt  # forward Euler is good enough at 200 Hz for this
    Bd = B * dt
    Q = np.diag([100.0, 1.0, 0.001])
    R = np.array([[1.0]])
    K = dlqr(Ad, Bd, Q, R)[0]
    return PidGains(kp=float(-K[0]), ki=0.0, kd=float(-K[1]), kw=float(-K[2]))

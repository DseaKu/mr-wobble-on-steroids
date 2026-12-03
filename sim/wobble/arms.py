"""Arm balancer: upright body on a rounded foot, balanced by swinging arms.

Side view, one axis:

        shoulder shaft (height H)  -- arms (mass m_a, CoM r_a from the shaft)
            |
          body (mass m_b, CoM height h_b, N20 gear motor + ballast low)
            |
        rounded foot, radius R, rolls on the floor without slip

The motor sits low in the body and drives the shoulder shaft with a belt.
The AS5600 measures the arm angle relative to the body.

State x = [theta, theta_dot, phi, phi_dot]
  theta  body tilt from upright [rad], positive = top moves to +x
  phi    arm angle relative to the body [rad], 0 = arms hang down
Input u in [-1, 1]: normalized motor voltage.

The equations come from Lagrange with q = [theta, alpha], alpha = theta + phi
(absolute arm angle). Each mass is a point mass plus an inertia about its own
center of mass:  M(q) qdd = Q - sum(m J^T Jdot qd) - G(q).

Stability without control: the body rights itself when the total center of
mass is lower than R (tumbler). Above R, it falls over and the arms must
balance it.
"""

from dataclasses import dataclass, replace

import numpy as np


@dataclass(frozen=True)
class ArmParams:
    R: float = 0.020  # foot radius [m]
    m_b: float = 0.090  # body without arms [kg]
    h_b: float = 0.030  # body CoM height above the floor when upright [m]
    I_b: float = 1.2e-4  # body inertia about its own CoM [kg m^2]
    H: float = 0.120  # shoulder shaft height [m]
    m_a: float = 0.016  # both arms [kg]
    r_a: float = 0.045  # shaft to arm CoM [m]
    I_a: float = 1.0e-5  # both arms about their own CoM [kg m^2]
    I_m: float = 1.0e-6  # motor rotor seen at the shaft (I_rotor * N^2) [kg m^2]
    tau_stall: float = 0.050  # torque at the shaft at u = 1, stalled [N m]
    w_noload: float = 40.0  # shaft speed at u = 1, no load [rad/s]
    b_r: float = 1.0e-4  # rolling friction [N m s]
    b_a: float = 2.0e-4  # gearbox friction at the shaft [N m s]
    g: float = 9.81

    def com_height(self, phi: float = 0.0) -> float:
        """Height of the total center of mass, body upright."""
        arm = self.H - self.r_a * np.cos(phi)
        return (self.m_b * self.h_b + self.m_a * arm) / (self.m_b + self.m_a)

    def self_righting(self) -> bool:
        return self.com_height() < self.R


def arm_balancer_params(**kw) -> ArmParams:
    """Estimates from the printed design in `hardware/arms/` (measure and replace).

    body   PLA parts from the STL volumes at about 70 % fill: body 25 g,
           foot (R 20) 13 g, bracket 3.5 g; ballast 40 g in the foot;
           N20 10 g; on the shaft axis: M4 rod, 6 nuts, pulley, cap 16 g.
           Total 113 g, CoM 41 mm above the floor, I about 1.9e-4 kg m^2.
    arms   2 x (3.3 g PLA + M8 nut 5 g), CoM 42 mm from the shaft
    motor  N20 1:50 at 5 V, belt 1:1: about 50 mNm stall, 40 rad/s no load
    """
    base = ArmParams(m_b=0.113, h_b=0.041, I_b=1.9e-4, H=0.110, m_a=0.0166,
                     r_a=0.042, I_a=6e-6)
    return replace(base, **kw)


def motor_torque(p: ArmParams, u: float, phi_dot: float) -> float:
    u = float(np.clip(u, -1.0, 1.0))
    return p.tau_stall * (u - phi_dot / p.w_noload)


def _terms(p: ArmParams, theta: float, alpha: float, td: float, ad: float):
    """Mass matrix M and bias vector (Coriolis + gravity) for q = [theta, alpha]."""
    db, ds = p.h_b - p.R, p.H - p.R
    s, c = np.sin(theta), np.cos(theta)
    sa, ca = np.sin(alpha), np.cos(alpha)
    # Body CoM: (R*theta + db*sin, R + db*cos)
    Jb = np.array([[p.R + db * c, 0.0], [-db * s, 0.0]])
    ab = np.array([-db * s * td * td, -db * c * td * td])
    # Arm CoM: shoulder + r_a*(sin alpha, -cos alpha)
    Ja = np.array([[p.R + ds * c, p.r_a * ca], [-ds * s, p.r_a * sa]])
    aa = np.array([-ds * s * td * td - p.r_a * sa * ad * ad,
                   -ds * c * td * td + p.r_a * ca * ad * ad])
    e = np.array([-1.0, 1.0])  # d(phi)/dq
    M = (p.m_b * Jb.T @ Jb + p.m_a * Ja.T @ Ja
         + np.diag([p.I_b, p.I_a]) + p.I_m * np.outer(e, e))
    bias = p.m_b * Jb.T @ ab + p.m_a * Ja.T @ aa + p.g * (p.m_b * Jb[1] + p.m_a * Ja[1])
    return M, bias, e


def deriv(p: ArmParams, x: np.ndarray, u: float, tau_dist: float = 0.0) -> np.ndarray:
    """tau_dist: external torque on the body (a push) [N m]."""
    theta, td, phi, pd = x
    M, bias, e = _terms(p, theta, theta + phi, td, td + pd)
    tau = motor_torque(p, u, pd)
    Q = (tau - p.b_a * pd) * e + np.array([tau_dist - p.b_r * td, 0.0])
    tdd, add = np.linalg.solve(M, Q - bias)
    return np.array([td, tdd, pd, add - tdd])


def step(p: ArmParams, x: np.ndarray, u: float, dt: float, tau_dist: float = 0.0,
         substeps: int = 4) -> np.ndarray:
    """RK4 over dt with a constant input."""
    h = dt / substeps
    for _ in range(substeps):
        k1 = deriv(p, x, u, tau_dist)
        k2 = deriv(p, x + 0.5 * h * k1, u, tau_dist)
        k3 = deriv(p, x + 0.5 * h * k2, u, tau_dist)
        k4 = deriv(p, x + h * k3, u, tau_dist)
        x = x + (h / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
    return x


def linearize(p: ArmParams, eps: float = 1e-6) -> tuple[np.ndarray, np.ndarray]:
    """Continuous A, B around x = 0, u = 0 (central differences)."""
    x0 = np.zeros(4)
    A = np.zeros((4, 4))
    for i in range(4):
        d = np.zeros(4)
        d[i] = eps
        A[:, i] = (deriv(p, x0 + d, 0.0) - deriv(p, x0 - d, 0.0)) / (2 * eps)
    B = ((deriv(p, x0, eps) - deriv(p, x0, -eps)) / (2 * eps))[:, None]
    return A, B


def design_lqr(p: ArmParams, dt: float, q=(100.0, 1.0, 1.0, 0.01), r: float = 1.0) -> np.ndarray:
    """Discrete LQR gain K (u = -K x) on the zero-order-hold model."""
    from .pid import dlqr

    A, B = linearize(p)
    n = 4
    # Exact zero-order hold via the matrix exponential of [[A, B], [0, 0]].
    Z = np.zeros((n + 1, n + 1))
    Z[:n, :n], Z[:n, n:] = A * dt, B * dt
    E = _expm(Z)
    Ad, Bd = E[:n, :n], E[:n, n:]
    return dlqr(Ad, Bd, np.diag(q), np.array([[r]]))[0]


def _expm(M: np.ndarray, terms: int = 30) -> np.ndarray:
    """Matrix exponential by scaling and squaring with a Taylor series."""
    k = max(0, int(np.ceil(np.log2(max(np.linalg.norm(M, 1), 1e-12)))) + 1)
    S = M / (2 ** k)
    E, T = np.eye(len(M)), np.eye(len(M))
    for i in range(1, terms):
        T = T @ S / i
        E = E + T
    for _ in range(k):
        E = E @ E
    return E

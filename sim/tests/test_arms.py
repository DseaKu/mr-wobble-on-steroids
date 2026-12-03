import numpy as np
from dataclasses import replace

from wobble.arms import _terms, arm_balancer_params, design_lqr, linearize, step

DT = 0.005


def _energy(p, x):
    th, td, ph, pd = x
    al, ad = th + ph, td + pd
    M, _, _ = _terms(p, th, al, td, ad)
    q = np.array([td, ad])
    db, ds = p.h_b - p.R, p.H - p.R
    V = p.g * (p.m_b * (p.R + db * np.cos(th)) + p.m_a * (p.R + ds * np.cos(th) - p.r_a * np.cos(al)))
    return 0.5 * q @ M @ q + V


def test_energy_is_conserved_without_friction_and_motor():
    p = replace(arm_balancer_params(), b_r=0.0, b_a=0.0, tau_stall=0.0)
    x = np.array([0.3, 0.0, 0.5, 0.0])
    e0 = _energy(p, x)
    for _ in range(1000):
        x = step(p, x, 0.0, DT)
    assert abs(_energy(p, x) - e0) < 1e-6 * abs(e0)


def test_small_foot_is_unstable_large_foot_is_stable():
    assert np.linalg.eigvals(linearize(arm_balancer_params(R=0.020))[0]).real.max() > 1.0
    assert np.linalg.eigvals(linearize(arm_balancer_params(R=0.080))[0]).real.max() < 0.0


def test_lqr_recovers_from_8_degrees_on_small_foot():
    p = arm_balancer_params(R=0.020)
    K = design_lqr(p, DT)
    x = np.array([np.deg2rad(8.0), 0.0, 0.0, 0.0])
    for _ in range(int(4.0 / DT)):
        x = step(p, x, float(np.clip(-K @ x, -1.0, 1.0)), DT)
    assert abs(x[0]) < np.deg2rad(0.5)
    assert abs(x[2]) < np.deg2rad(5.0)


def test_constant_offset_is_held_by_moving_the_arms():
    p = arm_balancer_params(R=0.020)
    K = design_lqr(p, DT)
    x = np.zeros(4)
    for _ in range(int(4.0 / DT)):
        x = step(p, x, float(np.clip(-K @ x, -1.0, 1.0)), DT, tau_dist=0.002)
    assert abs(x[0]) < np.deg2rad(5.0)
    assert abs(x[1]) < 0.01 and abs(x[2]) > 0.05  # at rest, arms moved out

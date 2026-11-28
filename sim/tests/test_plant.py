import numpy as np

from wobble.plant import PlantParams, deriv, linearize, step


def test_upright_is_equilibrium():
    assert np.allclose(deriv(PlantParams(), np.zeros(3), 0.0), 0.0)


def test_falls_without_control():
    x = np.array([0.01, 0.0, 0.0])
    for _ in range(200):
        x = step(PlantParams(), x, 0.0, 0.005)
    assert x[0] > 0.1


def test_positive_u_pushes_body_back():
    assert deriv(PlantParams(), np.zeros(3), 1.0)[1] < 0.0


def test_linearization_matches_nonlinear_model():
    p = PlantParams()
    A, B = linearize(p)
    x = np.array([1e-4, 2e-4, 0.5])
    u = 1e-3
    assert np.allclose(deriv(p, x, u), A @ x + B[:, 0] * u, rtol=1e-3, atol=1e-6)

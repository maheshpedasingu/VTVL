"""Self-checks of the Python reference itself, before it is trusted to check the C++."""

import numpy as np

from vtvl import quaternion_ref as qr


def test_rodrigues_90_deg_about_z_maps_x_to_y():
    q = np.array([np.cos(np.pi / 4), 0.0, 0.0, np.sin(np.pi / 4)])
    assert np.allclose(qr.rotation_matrix(q) @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-15)


def test_rotation_matrices_are_proper_orthonormal():
    rng = np.random.default_rng(7)
    for _ in range(500):
        r = qr.rotation_matrix(rng.normal(size=4))
        assert np.allclose(r.T @ r, np.eye(3), atol=1e-14)
        assert abs(np.linalg.det(r) - 1.0) < 1e-14


def test_q_and_minus_q_give_the_same_matrix():
    rng = np.random.default_rng(8)
    for _ in range(500):
        q = rng.normal(size=4)
        assert np.allclose(qr.rotation_matrix(q), qr.rotation_matrix(-q), atol=1e-14)

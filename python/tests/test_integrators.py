"""The integrators must show their theoretical convergence order on exact problems."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import compare_integrators as ci  # noqa: E402

from vtvl.integrators import observed_order


def test_rk4_is_fourth_order_on_oscillator():
    orders = observed_order(ci.oscillator_errors()["rk4"])
    assert all(3.9 < p < 4.1 for p in orders), orders


def test_euler_methods_are_first_order_asymptotically():
    errs = ci.oscillator_errors()
    for k in ("explicit_euler", "semi_implicit_euler"):
        assert 0.9 < observed_order(errs[k])[-1] < 1.2, k


def test_rk4_is_exact_for_free_fall():
    # A quadratic solution is integrated exactly by RK4; only round-off remains.
    assert max(ci.free_fall_errors()["rk4"]) < 1e-10


def test_energy_behaviour_ranks_the_methods():
    d = ci.energy_drift()
    assert d["explicit_euler"] > 1.0  # energy blows up
    assert abs(d["semi_implicit_euler"]) < 0.05  # bounded (symplectic)
    assert abs(d["rk4"]) < 1e-5  # tiny dissipation


def test_dop853_meets_its_tolerance():
    for rtol, err, _ in ci.dop853_errors():
        assert err < 10 * rtol, (rtol, err)

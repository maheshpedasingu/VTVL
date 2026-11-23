"""Phase 12: the orbital module against SciPy and textbook formulas (ORB-V10)."""
from __future__ import annotations

import math

import numpy as np
import pytest

from vtvl import orbit
from conftest import find_exe

LEO = orbit.Elements(orbit.R_EARTH + 400e3, 0.0005, math.radians(51.6), 0.3, 0.2, 0.0)
GTO = orbit.Elements(24_396e3, 0.7306, math.radians(28.5), 1.0, 3.0, 0.5)
HYP = orbit.Elements(-30_000e3, 1.4, math.radians(10), 2.0, 1.0, -1.0)


@pytest.fixture(scope="module")
def orbit_exe():
    exe = find_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    if exe is None:
        pytest.skip("vtvl_orbit not built")
    return exe


def test_python_kepler_matches_numerical_two_body():
    for el, dt in [(LEO, 5 * 5553.6), (GTO, 37_800.0), (HYP, 40_000.0)]:
        r, v = orbit.elements_to_state(el)
        rk, vk = orbit.kepler(r, v, dt)
        num = orbit.propagate(r, v, 0.0, [dt], j2=False)[0]
        assert np.linalg.norm(num["r"] - rk) < 0.5
        assert np.linalg.norm(num["v"] - vk) < 5e-4


def test_cpp_matches_scipy_dop853_step_for_step(orbit_exe):
    # Same equations, same tolerances, same step control: the same number of function
    # evaluations, and agreement far inside the integration tolerance.
    for el in (LEO, GTO):
        r, v = orbit.elements_to_state(el)
        times = [1000.0, 20_000.0, 86_400.0]
        for model, j2 in (("pointmass", False), ("j2", True)):
            cpp = orbit.run_cpp(orbit_exe, "propagate", model, 1e-12, 1e-9, *r, *v, 0.0, *times)
            assert cpp["ok"]
            py = orbit.propagate(r, v, 0.0, times, j2=j2)
            for c, p in zip(cpp["samples"], py):
                assert c["t"] == p["t"]
                # One DOP853 step is 12 evaluations. A step whose error estimate sits within
                # round-off of the acceptance limit can go either way, so allow one step.
                assert abs(c["evaluations"] - p["evaluations"]) <= 12
                assert np.linalg.norm(np.array(c["r"]) - p["r"]) < 1e-3
                assert np.linalg.norm(np.array(c["v"]) - p["v"]) < 1e-6


def test_cpp_kepler_matches_python_kepler(orbit_exe):
    # Two different methods: universal variable (C++) and eccentric/hyperbolic anomaly (Python).
    for el, dt in [(LEO, 3000.0), (GTO, 50_000.0), (HYP, 20_000.0), (GTO, -12_345.0)]:
        r, v = orbit.elements_to_state(el)
        cpp = orbit.run_cpp(orbit_exe, "kepler", *r, *v, dt)
        rk, vk = orbit.kepler(r, v, dt)
        assert np.linalg.norm(np.array(cpp["r"]) - rk) < 1e-4
        assert np.linalg.norm(np.array(cpp["v"]) - vk) < 1e-7


def test_cpp_elements_match_python(orbit_exe):
    for el in (LEO, GTO, HYP):
        r, v = orbit.elements_to_state(el)
        cpp = orbit.run_cpp(orbit_exe, "elements", *r, *v)
        py = orbit.state_to_elements(r, v)
        assert cpp["a"] == pytest.approx(py.a, rel=1e-12)
        assert cpp["e"] == pytest.approx(py.e, abs=1e-12)
        for k in ("i", "raan", "argp"):
            d = (cpp[k] - getattr(py, k) + math.pi) % (2 * math.pi) - math.pi
            assert abs(d) < 1e-10, k


def test_j2_secular_rates_known_values():
    # Sun-synchronous: 700 km at 98.19 deg drifts eastward about 360 deg per year.
    dr, _ = orbit.j2_secular_rates(orbit.R_EARTH + 700e3, 0.0, math.radians(98.19))
    assert math.degrees(dr) * 86400 * 365.2422 == pytest.approx(360.0, rel=5e-3)
    # Critical inclination 63.43 deg: no apsidal rotation.
    _, dw = orbit.j2_secular_rates(orbit.R_EARTH + 700e3, 0.01, math.acos(math.sqrt(1 / 5)))
    assert abs(dw) < 1e-15


def test_cpp_rejects_bad_arguments(orbit_exe):
    import subprocess
    done = subprocess.run([str(orbit_exe), "propagate", "j3"], capture_output=True, text=True)
    assert done.returncode == 2
    done = subprocess.run([str(orbit_exe), "kepler", "1", "2", "x", "4", "5", "6", "7"],
                          capture_output=True, text=True)
    assert done.returncode == 1 and "not a number" in done.stderr

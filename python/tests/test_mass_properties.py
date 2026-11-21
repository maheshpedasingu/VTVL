"""V-09: C++ mass properties (model M-7) against the independent Python calculation.

The C++ values come from `vtvl_sim <scenario> --mass-properties`; the reference is
python/vtvl/vehicle_h1.py, which reads h1.toml with tomllib and was written
separately (Phase 0). The C++ derivatives are exact formulas; here they are
checked against numerical differentiation of the Python model.
"""

import io
import subprocess

import numpy as np
import pytest

from vtvl import vehicle_h1


@pytest.fixture(scope="module")
def cpp_table(sim_exe, repo_root):
    scenario = repo_root / "config" / "scenarios" / "hop_open_loop.toml"
    out = subprocess.run([str(sim_exe), str(scenario), "--mass-properties"], check=True, capture_output=True,
                         text=True).stdout
    return np.genfromtxt(io.StringIO(out), delimiter=",", names=True)


def test_values_match_python_within_1e_9(cpp_table):
    cfg = vehicle_h1.load()
    worst = 0.0
    for row in cpp_table:
        ref = vehicle_h1.mass_properties(cfg, float(row["propellant_kg"]))
        for cpp, py in ((row["mass_kg"], ref.mass_kg), (row["x_cm_m"], ref.x_cm_m), (row["j_roll"], ref.j_roll),
                        (row["j_transverse"], ref.j_transverse)):
            worst = max(worst, abs(cpp / py - 1.0))
    assert worst < 1e-9, worst
    assert len(cpp_table) == 11


def test_full_and_empty_rows_exist(cpp_table):
    cfg = vehicle_h1.load()
    assert cpp_table["propellant_kg"][0] == 0.0
    assert cpp_table["propellant_kg"][-1] == cfg["propellant"]["total_kg"]


def test_exact_derivatives_match_numerical_derivatives_of_python_model(cpp_table):
    cfg = vehicle_h1.load()
    h = 1e-3
    for row in cpp_table:
        mp = float(row["propellant_kg"])
        if mp == 0.0:
            # The Python model skips empty tanks, so use a one-sided difference.
            a, b, span, tol = vehicle_h1.mass_properties(cfg, 0.0), vehicle_h1.mass_properties(cfg, h), h, 1e-4
        else:
            a, b, span, tol = vehicle_h1.mass_properties(cfg, mp - h), vehicle_h1.mass_properties(cfg, mp + h), 2 * h, 1e-6
        for cpp, num in ((row["dx_cm_dm"], (b.x_cm_m - a.x_cm_m) / span),
                         (row["dj_roll_dm"], (b.j_roll - a.j_roll) / span),
                         (row["dj_transverse_dm"], (b.j_transverse - a.j_transverse) / span)):
            assert abs(cpp - num) <= tol * max(1.0, abs(num)), (mp, cpp, num)

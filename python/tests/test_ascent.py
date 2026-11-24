"""Phase 18: ascent of the sized vehicle (decisions E3, S-06, S-07, P17-01, P18).

The Python reference (vtvl/ascent.py) is written separately from the C++ (src/orbit/ascent.cpp)
and never calls it. These tests check the reference on its own, then compare the two. A missing
or stale vtvl_orbit program FAILS the cross-checks (conftest.require_exe); it is not skipped.
Drag is a LABELLED PLACEHOLDER (S-07).
"""
from __future__ import annotations

import csv
import math
import subprocess
import tomllib
from dataclasses import replace

import numpy as np
import pytest

from conftest import require_exe
from vtvl import ascent as A

G0 = 9.80665


@pytest.fixture(scope="module")
def exe():
    return require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")


@pytest.fixture(scope="module")
def veh():
    return A.vehicle_from_file()


@pytest.fixture(scope="module")
def cpp_solution(exe, veh):
    c = A.run_cpp(exe, veh)
    assert c["ok"] and c["solved"], c["error"]
    return c


# --- The reference on its own -----------------------------------------------------------------

def test_atmosphere_reproduces_the_standards_layer_pressures():
    # USSA-1976 Table 4 base pressures (Pa); the reference computes them from the layer equations.
    published = [101325.0, 22632.06, 5474.889, 868.0187, 110.9063, 66.93887, 3.956420]
    for p, ref in zip(A._P_BASE, published):
        assert p == pytest.approx(ref, rel=2e-6)
    p0, rho0, a0 = A.atmosphere(0.0)
    assert (p0, rho0) == (101325.0, pytest.approx(1.225, abs=1e-4))
    assert a0 == pytest.approx(340.294, abs=1e-3)
    assert A.atmosphere(86001.0) == (0.0, 0.0, 0.0)


def test_isp_falls_linearly_with_pressure():
    assert A.isp_at_pressure(311.0, 340.0, 0.0) == 340.0
    assert A.isp_at_pressure(311.0, 340.0, 101325.0) == pytest.approx(311.0, abs=1e-12)
    assert A.isp_at_pressure(311.0, 340.0, 101325.0 / 2) == pytest.approx(325.5, abs=1e-12)


def test_vehicle_is_the_sized_one(veh):
    d = tomllib.loads(A.VEHICLE_FILE.read_text(encoding="utf-8"))
    assert veh.liftoff_mass == pytest.approx(d["stack"]["liftoff_kg"], abs=1e-6)
    assert veh.ship.isp_sl == d["assumptions"]["ship_isp_sl"]
    assert (veh.booster_tw, veh.ship_tw, veh.max_accel_g) == (1.4, 0.9, 4.0)   # S-06
    assert (veh.diameter, veh.cd_mach) == (9.0, ((0.0, 0.5),))                  # S-07 placeholder


def test_reference_losses_add_up_and_launch_azimuth_is_for_the_inclination(veh, cpp_solution):
    m = A.Mission()
    st = cpp_solution["steering"]
    b = A.fly_booster(veh, m, st["kick_deg"])
    yc = A.fly_ship(veh, b.t_staged, b.y_staged, st["a"], st["b"], st["psi"], st["t_cut"]).y[:, -1]
    r0, *_ = A.pad(m)
    v0 = A.OMEGA_EARTH * math.hypot(r0[0], r0[1])   # the pad's speed
    assert yc[7] - yc[8] - yc[9] - yc[10] == pytest.approx(np.linalg.norm(yc[3:6]) - v0, abs=1e-4)
    # Azimuth: slightly north of east (ascending pass); the inertial azimuth for 28.5 deg from
    # the pad's geocentric latitude, corrected for the Earth's rotation.
    az = math.degrees(A.launch_azimuth(m))
    assert 80.0 < az < 90.0


# --- C++ against Python -----------------------------------------------------------------------

def test_cpp_and_python_fly_the_same_trajectory(exe, veh, cpp_solution):
    """Same vehicle and steering, two codes: the phase events, the states at burnout and cutoff,
    the losses and the margin agree."""
    st = cpp_solution["steering"]
    steering = [st["kick_deg"], st["a"], st["b"], st["psi"], st["t_cut"]]
    c = A.run_cpp(exe, veh, steering)
    m = A.Mission()
    b = A.fly_booster(veh, m, steering[0])
    ship = A.fly_ship(veh, b.t_staged, b.y_staged, *steering[1:], dense=True)
    yc = ship.y[:, -1]
    for key, py in (("t_vertical", b.t_vertical), ("t_pitchover", b.t_pitchover), ("t_burnout", b.t_burnout)):
        assert c[key] == pytest.approx(py, abs=1e-6), key
    for name, y_py in (("y_burnout", b.y_burnout), ("y_cutoff", yc)):
        y = np.array(c[name])
        assert np.linalg.norm(y[0:3] - y_py[0:3]) < 1.0, name           # m (measured 0.03 m at cutoff)
        assert np.linalg.norm(y[3:6] - y_py[3:6]) < 1e-3, name          # m/s
        assert y[6] == pytest.approx(y_py[6], abs=1e-3), name           # kg
        assert np.max(np.abs(y[7:11] - y_py[7:11])) < 1e-3, name        # m/s of losses
    assert c["margin_kg"] == pytest.approx(A.margin(veh, yc), abs=1.0)
    # Max-q: both refine their sampled peak (C++ golden section on re-integration, Python Brent on
    # the dense solution).
    q, tq, mach = A.max_q(b, ship, veh)
    assert c["max_q"] == pytest.approx(q, rel=1e-5)
    assert c["max_q_time"] == pytest.approx(tq, abs=0.01)
    assert c["max_q_mach"] == pytest.approx(mach, rel=1e-5)
    assert c["max_accel_g"] == pytest.approx(4.0, abs=1e-9)


def test_python_confirms_the_cpp_guidance_solution(exe, veh, cpp_solution):
    """The reference flies the C++ steering into the target orbit, and its own Newton solution
    at the same kick angle, from a different first guess, finds the same steering."""
    m = A.Mission()
    st = cpp_solution["steering"]
    b = A.fly_booster(veh, m, st["kick_deg"])
    yc = A.fly_ship(veh, b.t_staged, b.y_staged, st["a"], st["b"], st["psi"], st["t_cut"]).y[:, -1]
    err = A.orbit_errors(yc, m)
    assert abs(err[0]) < 1e-3 and abs(err[1]) < 1e-5 and abs(err[2]) < 1e-2 and abs(err[3]) < 1e-6
    x, _ = A.solve_ship(veh, m, b.t_staged, b.y_staged, guess=(0.45, -1.5e-3, 0.0, 300.0))
    assert x[0] == pytest.approx(st["a"], abs=1e-4)
    assert x[1] == pytest.approx(st["b"], abs=1e-7)
    assert x[2] == pytest.approx(st["psi"], abs=1e-6)
    assert x[3] == pytest.approx(st["t_cut"], abs=1e-2)
    # Exit gate AV-2: the sized vehicle reaches orbit with more than its reserve left.
    assert cpp_solution["margin_kg"] > 0.0
    assert A.margin(veh, yc) == pytest.approx(cpp_solution["margin_kg"], abs=1.0)


@pytest.mark.slow
def test_python_finds_the_same_kick_angle_independently(veh, cpp_solution):
    """The reference's own search (scan from 6 deg down, then Brent) against the C++ (grid from 1
    deg up, then golden section): the margin is flat at the optimum, so the angles agree to a
    few thousandths of a degree and the margins to under a kilogram."""
    sol = A.solve(veh)
    assert sol.kick_deg == pytest.approx(cpp_solution["steering"]["kick_deg"], abs=0.01)
    assert sol.margin == pytest.approx(cpp_solution["margin_kg"], abs=1.0)


# --- The program --------------------------------------------------------------------------------

def test_cli_needs_the_vehicle_and_writes_telemetry(exe, veh, cpp_solution, tmp_path):
    r = subprocess.run([str(exe), "ascent", "--payload", "100000"], capture_output=True, text=True)
    assert r.returncode != 0
    assert "--booster" in r.stderr
    st = cpp_solution["steering"]
    log = tmp_path / "ascent.csv"
    c = A.run_cpp(exe, veh, [st["kick_deg"], st["a"], st["b"], st["psi"], st["t_cut"]], log=log)
    assert c["ok"]
    rows = list(csv.DictReader(log.open()))
    assert list(rows[0]) == ["t_s", "phase", "altitude_m", "speed_mps", "air_speed_mps", "fpa_deg", "mass_kg",
                             "throttle", "thrust_n", "accel_g", "q_pa", "mach", "isp_s"]
    times = [float(x["t_s"]) for x in rows]
    assert all(b >= a for a, b in zip(times, times[1:]))
    phases = [x["phase"] for x in rows]
    order = ["vertical", "pitch-over", "gravity-turn", "coast", "spacecraft"]
    assert [p for i, p in enumerate(phases) if i == 0 or p != phases[i - 1]] == order
    assert float(rows[0]["isp_s"]) == pytest.approx(311.0)
    assert float(rows[-1]["mass_kg"]) == pytest.approx(c["y_cutoff"][6], abs=1e-3)
    # Reproducible: the same command gives the same output.
    assert A.run_cpp(exe, veh, [st["kick_deg"], st["a"], st["b"], st["psi"], st["t_cut"]]) == c


def test_drag_placeholder_sensitivity(exe, veh):
    """S-07 is a placeholder, so its effect is measured: more drag, more drag loss and less
    propellant left; the sized vehicle still reaches orbit at Cd 0.8."""
    lo = A.run_cpp(exe, replace(veh, cd_mach=((0.0, 0.3),)))
    hi = A.run_cpp(exe, replace(veh, cd_mach=((0.0, 0.8),)))
    assert lo["solved"] and hi["solved"]
    assert hi["losses"]["drag"] > lo["losses"]["drag"]
    assert hi["margin_kg"] < lo["margin_kg"]
    assert hi["margin_kg"] > 0.0

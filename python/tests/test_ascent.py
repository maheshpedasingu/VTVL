"""Phase 18 (revised 18b): ascent of the sized vehicle (decisions E3, S-06, S-07, P17-01, P18).

The Python reference (vtvl/ascent.py) is written separately from the C++ (src/orbit/ascent.cpp)
and never calls it. These tests check the reference on its own, then compare the two. A missing
or stale vtvl_orbit program FAILS the cross-checks (conftest.require_exe); it is not skipped.
Drag is a LABELLED PLACEHOLDER (S-07); minimum throttle, separation and ignition values are
UNRESOLVED placeholders (P18-04, P18-08). Exit gates AV-1 to AV-3: MATHEMATICAL_MODEL section 36.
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
def mission():
    return A.mission_from_file()


@pytest.fixture(scope="module")
def cpp_solution(exe, veh, mission):
    c = A.run_cpp(exe, veh, mission=mission, losses_assumed=A.sizing_losses())
    assert c["ok"] and c["solved"], c["error"]
    return c


def _steer(c):
    st = c["steering"]
    return [st["kick_deg"], st["a"], st["b"], st["psi"], st["t_cut"]]


# --- The reference and its inputs on their own --------------------------------------------------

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


def test_inputs_come_from_the_sizing_and_scenario_files(veh, mission):
    d = tomllib.loads(A.VEHICLE_FILE.read_text(encoding="utf-8"))
    assert veh.liftoff_mass == pytest.approx(d["stack"]["liftoff_kg"], abs=1e-6)
    assert veh.ship.isp_sl == d["assumptions"]["ship_isp_sl"]
    # The scenario file holds the documented values (P18-11: the dataclasses have no defaults).
    assert (veh.booster_tw, veh.ship_tw, veh.max_accel_g) == (1.4, 0.9, 4.0)     # S-06
    assert (veh.throttle_min, veh.throttle_max, veh.q_limit) == (0.40, 1.0, math.inf)  # P18-04
    assert (veh.diameter, veh.cd_mach) == (9.0, ((0.0, 0.5),))                     # S-07 placeholder
    assert veh.ground_ref_offset == 0.0                                            # P18-10 placeholder
    assert (mission.separation_dv, mission.min_clearance, mission.ignition_max_q) == (1.0, 2.0, 1000.0)  # P18-08
    assert A.sizing_losses() == 1600.0                                             # S-04, for AV-3


def test_cli_echoes_the_scenario_it_was_given(cpp_solution, mission):
    got = cpp_solution["mission"]
    assert got == {"pitchover_speed": mission.pitchover_speed, "separation_delay": mission.separation_delay,
                   "separation_dv": mission.separation_dv, "staging_coast": mission.staging_coast,
                   "min_clearance": mission.min_clearance, "ignition_max_q": mission.ignition_max_q,
                   "max_ignition_wait": mission.max_ignition_wait}
    assert cpp_solution["limits"]["throttle_min"] == 0.40


def test_reference_losses_add_up_and_launch_azimuth_is_for_the_inclination(veh, mission, cpp_solution):
    st = cpp_solution["steering"]
    b = A.fly_booster(veh, mission, st["kick_deg"])
    yc = A.fly_ship(veh, b.t_staged, b.y_staged, st["a"], st["b"], st["psi"], st["t_cut"]).y[:, -1]
    r0, *_ = A.pad(mission)
    v0 = A.OMEGA_EARTH * math.hypot(r0[0], r0[1])   # the pad's speed
    assert yc[7] - yc[8] - yc[9] - yc[10] == pytest.approx(np.linalg.norm(yc[3:6]) - v0, abs=1e-4)
    az = math.degrees(A.launch_azimuth(mission))
    assert 80.0 < az < 90.0


# --- C++ against Python: the same flight --------------------------------------------------------

def test_cpp_and_python_fly_the_same_trajectory(exe, veh, mission, cpp_solution):
    """Same vehicle, scenario and steering, two codes: the phase events (MECO, separation,
    ignition), the states of both stages, the losses, the margin and the flight extremes agree."""
    steering = _steer(cpp_solution)
    c = A.run_cpp(exe, veh, steering=steering, mission=mission, losses_assumed=A.sizing_losses())
    b = A.fly_booster(veh, mission, steering[0])
    assert not b.error
    ship = A.fly_ship(veh, b.t_staged, b.y_staged, *steering[1:], dense=True)
    yc = ship.y[:, -1]
    for key, py in (("t_vertical", b.t_vertical), ("t_pitchover", b.t_pitchover), ("t_burnout", b.t_burnout),
                    ("t_separation", b.t_separation), ("t_planned_ignition", b.t_planned), ("t_ignition", b.t_staged)):
        assert c[key] == pytest.approx(py, abs=1e-6), key
    assert c["clearance_at_ignition"] == pytest.approx(b.clearance, abs=1e-6)        # measured 4e-8 m
    assert c["q_at_ignition"] == pytest.approx(b.q_ignition, rel=1e-5)
    for name, y_py in (("y_burnout", b.y_burnout), ("y_separation", b.y_separation),
                       ("y_booster_separation", b.y_booster_separation), ("y_ignition", b.y_staged),
                       ("y_booster_ignition", b.y_booster_ignition), ("y_cutoff", yc)):
        y = np.array(c[name])
        assert np.linalg.norm(y[0:3] - y_py[0:3]) < 1.0, name           # m (measured 0.02 m at cutoff)
        assert np.linalg.norm(y[3:6] - y_py[3:6]) < 1e-3, name          # m/s
        assert y[6] == pytest.approx(y_py[6], abs=1e-3), name           # kg
        assert np.max(np.abs(y[7:11] - y_py[7:11])) < 1e-3, name        # m/s of losses
    assert c["margin_kg"] == pytest.approx(A.margin(veh, yc), abs=1.0)
    q, tq, mach, acc, thr = A.flight_extremes(b, ship, veh)
    assert c["max_q"] == pytest.approx(q, rel=1e-5)
    assert c["max_q_time"] == pytest.approx(tq, abs=0.01)
    assert c["max_q_mach"] == pytest.approx(mach, rel=1e-5)
    assert c["max_accel_g"] == pytest.approx(acc, abs=1e-9) == pytest.approx(4.0, abs=1e-9)
    assert c["min_throttle"] == pytest.approx(thr, abs=1e-6)
    assert c["violations"] == [] == A.violations(veh, (q, tq, mach, acc, thr))


def test_separation_conserves_momentum_in_both_codes(cpp_solution, veh):
    ms, mb = veh.ship_stack, veh.booster_empty
    v0, vs, vb = (np.array(cpp_solution[k][3:6]) for k in ("y_burnout", "y_separation", "y_booster_separation"))
    assert np.linalg.norm(ms * (vs - v0) + mb * (vb - v0)) < 1e-6
    assert np.linalg.norm(vs - vb) == pytest.approx(1.0, abs=1e-9)
    assert cpp_solution["clearance_at_ignition"] >= 2.0
    assert cpp_solution["q_at_ignition"] <= 1000.0


@pytest.mark.parametrize("change,check", [
    ({"min_clearance": 5.0}, "clearance_at_ignition"),
    ({"ignition_max_q": 100.0}, "q_at_ignition"),
])
def test_ignition_waits_for_its_conditions_in_both_codes(exe, veh, mission, cpp_solution, change, check):
    m = replace(mission, **change)
    steering = _steer(cpp_solution)
    c = A.run_cpp(exe, veh, steering=steering, mission=m)
    b = A.fly_booster(veh, m, steering[0])
    assert c["ok"] and not b.error
    assert c["t_ignition"] > c["t_planned_ignition"] + 1.0
    assert c["t_ignition"] == pytest.approx(b.t_staged, abs=1e-5)
    target = next(iter(change.values()))
    assert c[check] == pytest.approx(target, rel=1e-6)
    assert (b.clearance if check == "clearance_at_ignition" else b.q_ignition) == pytest.approx(target, rel=1e-6)
    # Never forced: a clearance that 10 s cannot give fails in both codes.
    far = replace(mission, min_clearance=1000.0)
    c2 = A.run_cpp(exe, veh, steering=steering, mission=far)
    assert not c2["ok"] and "ignition conditions not met" in c2["error"]
    assert "ignition conditions not met" in A.fly_booster(veh, far, steering[0]).error


# --- Constraints, infeasibility and gates ---------------------------------------------------------

def test_throttle_shortfall_is_reported_by_both_codes(exe, veh, mission, cpp_solution):
    """Minimum throttle 0.9: the booster cannot throttle down to 0.79, so 4 g is exceeded. Both
    codes say so, and gate AV-2 fails in both."""
    v = replace(veh, throttle_min=0.9)
    c = A.run_cpp(exe, v, mission=mission, losses_assumed=A.sizing_losses(), kick=cpp_solution["steering"]["kick_deg"])
    assert c["exit_code"] == 1
    assert any("thrust acceleration" in x for x in c["violations"])
    assert c["gates"]["AV-1"]["pass"] and not c["gates"]["AV-2"]["pass"]
    sol = A.solve_kick(v, mission, cpp_solution["steering"]["kick_deg"])
    assert any("thrust acceleration" in x for x in sol.violations)
    g = A.gates(v, mission, sol, A.sizing_losses())
    assert g["AV-1"][0] and not g["AV-2"][0]


def test_infeasible_searches_are_reported_not_hidden(exe, veh, mission):
    """A 20 kPa dynamic-pressure limit, which this vehicle cannot meet without a throttle bucket:
    no trajectory is offered, every candidate has its reason, and the program exits with 1."""
    v = replace(veh, q_limit=20e3)
    m = replace(mission, kick_min=2.0, kick_max=3.5, kick_step=0.5)
    c = A.run_cpp(exe, v, mission=m, losses_assumed=A.sizing_losses())
    assert c["exit_code"] == 1 and not c["ok"] and not c["solved"]
    assert "no feasible trajectory" in c["error"]
    assert c["candidates"] and all(not x["feasible"] and x["reason"] for x in c["candidates"])
    assert any("dynamic pressure" in x["reason"] for x in c["candidates"] if x["converged"])
    assert not any(g["pass"] for g in c["gates"].values())
    with pytest.raises(RuntimeError, match="no feasible trajectory"):
        A.solve(v, m)


def test_gates_agree_between_the_codes(exe, veh, mission, cpp_solution):
    """The gates are evaluated separately by each code from its own flight: they agree and pass for
    the nominal case. With an assumed allowance of only 1400 m/s, both report EXCEEDS as a finding,
    and AV-3 still passes in both (P18-06 as approved: the allowance is compared, not enforced)."""
    kick = cpp_solution["steering"]["kick_deg"]
    sol = A.solve_kick(veh, mission, kick)
    for assumed, status in ((A.sizing_losses(), "WITHIN"), (1400.0, "EXCEEDS")):
        c = A.run_cpp(exe, veh, mission=mission, losses_assumed=assumed, kick=kick)
        py = A.gates(veh, mission, sol, assumed)
        assert {k: v["pass"] for k, v in c["gates"].items()} == {k: py[k][0] for k in ("AV-1", "AV-2", "AV-3")}
        assert all(v["pass"] for v in c["gates"].values())
        assert c["allowance"]["status"] == py["allowance"][0] == status
        assert c["allowance"]["ratio"] == pytest.approx(py["allowance"][1], rel=1e-6)
    assert all(g["pass"] for g in cpp_solution["gates"].values())
    assert cpp_solution["exit_code"] == 0


def test_python_confirms_the_cpp_guidance_solution(exe, veh, mission, cpp_solution):
    """The reference flies the C++ steering into the target orbit, and its own Newton solution
    at the same kick angle, from a different first guess, finds the same steering."""
    st = cpp_solution["steering"]
    b = A.fly_booster(veh, mission, st["kick_deg"])
    yc = A.fly_ship(veh, b.t_staged, b.y_staged, st["a"], st["b"], st["psi"], st["t_cut"]).y[:, -1]
    err = A.orbit_errors(yc, mission)
    assert abs(err[0]) < 1e-3 and abs(err[1]) < 1e-5 and abs(err[2]) < 1e-2 and abs(err[3]) < 1e-6
    x, _ = A.solve_ship(veh, mission, b.t_staged, b.y_staged, guess=(0.45, -1.5e-3, 0.0, 300.0))
    assert x[0] == pytest.approx(st["a"], abs=1e-4)
    assert x[1] == pytest.approx(st["b"], abs=1e-7)
    assert x[2] == pytest.approx(st["psi"], abs=1e-6)
    assert x[3] == pytest.approx(st["t_cut"], abs=1e-2)
    assert A.margin(veh, yc) == pytest.approx(cpp_solution["margin_kg"], abs=1.0)


@pytest.mark.full  # the reference's own kick search: ~40 solved ascents
def test_python_finds_the_same_kick_angle_independently(veh, mission, cpp_solution):
    """The reference's own search (scan from kick_max down, then Brent) against the C++ (grid up,
    continuation, then golden section): the margin is flat at the optimum, so the angles agree to
    a few thousandths of a degree and the margins to under a kilogram."""
    sol = A.solve(veh, mission)
    assert sol.kick_deg == pytest.approx(cpp_solution["steering"]["kick_deg"], abs=0.01)
    assert sol.margin == pytest.approx(cpp_solution["margin_kg"], abs=1.0)
    assert any(not ok for _, ok, _, _ in sol.candidates)          # infeasible kicks are recorded too


@pytest.mark.full  # sensitivity sweep: 4 solved ascents and their Python re-solutions
@pytest.mark.parametrize("change", [{"pitchover_speed": 30.0}, {"pitchover_speed": 80.0},
                                    {"staging_coast": 1.0}, {"staging_coast": 6.0}])
def test_pitchover_and_coast_sensitivity_in_both_codes(exe, veh, mission, cpp_solution, change):
    """P18-02: off-nominal trigger and coast, re-solved by the C++; the Python re-solves the
    spacecraft at the C++ kick and finds the same margin. A longer coast leaves less."""
    m = replace(mission, **change)
    c = A.run_cpp(exe, veh, mission=m, losses_assumed=A.sizing_losses())
    assert c["solved"], c["error"]
    sol = A.solve_kick(veh, m, c["steering"]["kick_deg"])
    assert sol.margin == pytest.approx(c["margin_kg"], abs=1.0)
    if "staging_coast" in change:
        longer = change["staging_coast"] > mission.staging_coast
        assert (c["margin_kg"] < cpp_solution["margin_kg"]) == longer


# --- The program --------------------------------------------------------------------------------

def test_cli_needs_the_vehicle_and_writes_telemetry(exe, veh, mission, cpp_solution, tmp_path):
    r = subprocess.run([str(exe), "ascent", "--payload", "100000"], capture_output=True, text=True)
    assert r.returncode != 0
    assert "--booster" in r.stderr
    log = tmp_path / "ascent.csv"
    c = A.run_cpp(exe, veh, steering=_steer(cpp_solution), log=log, mission=mission)
    assert c["ok"]
    rows = list(csv.DictReader(log.open()))
    assert list(rows[0]) == ["t_s", "phase", "altitude_m", "speed_mps", "air_speed_mps", "fpa_deg", "mass_kg",
                             "throttle", "thrust_n", "accel_g", "q_pa", "mach", "isp_s"]
    times = [float(x["t_s"]) for x in rows]
    assert all(b >= a for a, b in zip(times, times[1:]))
    phases = [x["phase"] for x in rows]
    assert [p for i, p in enumerate(phases) if i == 0 or p != phases[i - 1]] == \
        ["vertical", "pitch-over", "gravity-turn", "coast", "spacecraft"]
    assert float(rows[0]["isp_s"]) == pytest.approx(311.0)
    assert float(rows[-1]["mass_kg"]) == pytest.approx(c["y_cutoff"][6], abs=1e-3)
    assert min(float(x["throttle"]) for x in rows if float(x["thrust_n"]) > 0) >= veh.throttle_min
    # Reproducible: the same command gives the same output.
    assert A.run_cpp(exe, veh, steering=_steer(cpp_solution), mission=mission) == c


@pytest.mark.full  # sensitivity sweep: 2 solved ascents
def test_drag_placeholder_sensitivity(exe, veh, mission):
    """S-07 is a placeholder, so its effect is measured: more drag, more drag loss and less
    propellant left; the sized vehicle still reaches orbit at Cd 0.8."""
    lo = A.run_cpp(exe, replace(veh, cd_mach=((0.0, 0.3),)), mission=mission)
    hi = A.run_cpp(exe, replace(veh, cd_mach=((0.0, 0.8),)), mission=mission)
    assert lo["solved"] and hi["solved"]
    assert hi["losses"]["drag"] > lo["losses"]["drag"]
    assert hi["margin_kg"] < lo["margin_kg"]
    assert hi["margin_kg"] > 0.0

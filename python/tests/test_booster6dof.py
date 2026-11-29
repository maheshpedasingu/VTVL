"""Phase RB, increment RB-a (docs/specs/RB_6DOF_BOOSTER_RECOVERY.md, RB-02, RB-03, RB-08):
the booster as a rigid body.

- Mass properties and the aerodynamic load against closed forms (Python reference).
- Rigid-body closed forms (RB-08(c)): torque-free axisymmetric precession; the small-angle
  weathervane frequency of a statically stable body.
- RB-08(a): the C++ 6-DoF model in ideal mode (attitude = command, zero angle of attack) replays the
  C++ 3-DoF command record and reproduces the 3-DoF flight.
- RB-08(b): the C++ 6-DoF replay against the independent Python reference, ideal and free modes.
- FULL (RB-08(d)): the mission-scale return replayed at two steps; RK4 fourth-order convergence.
All body and aerodynamic values are UNRESOLVED placeholders (config/recovery/booster_6dof.toml).
"""
from __future__ import annotations

import csv
import json
import math
import subprocess

import numpy as np
import pytest

from conftest import require_exe
from vtvl import booster6dof as b6
from vtvl import recovery as rc


@pytest.fixture(scope="module")
def exe():
    return require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")


@pytest.fixture(scope="module")
def booster():
    return rc.booster_from_files()


@pytest.fixture(scope="module")
def body():
    return b6.body_from_file()


def body_args(body: b6.Body) -> list[str]:
    assert len(body.ca.mach) == 1, "the command line takes constant-in-Mach values (RB-a)"
    return ["--body6", repr(body.length), repr(body.x_cg_dry), repr(body.propellant_density),
            "--aero6", repr(body.ca.value[0]), repr(body.cn_alpha.value[0]), repr(body.x_cp.value[0])]


# --- Python reference against closed forms -------------------------------------------------------

def test_config_matches_the_cpp_defaults(body):
    # The C++ Body defaults (booster6dof.hpp) are the placeholder file's values.
    assert (body.length, body.x_cg_dry, body.propellant_density) == (70.0, 28.0, 830.0)
    assert (body.ca.value, body.cn_alpha.value, body.x_cp.value) == ((1.0,), (2.0,), (38.5,))


def test_mass_properties_dry_and_full(booster, body):
    R = booster.diameter / 2
    dry = b6.mass_properties(booster, body, booster.dry)
    assert dry.x_cg == pytest.approx(body.x_cg_dry)
    assert dry.i_axial == pytest.approx(booster.dry * R * R)                                # thin shell
    assert dry.i_trans == pytest.approx(booster.dry * (R * R / 2 + body.length ** 2 / 12))
    m = booster.dry + 100e3
    full = b6.mass_properties(booster, body, m)
    h = 100e3 / (body.propellant_density * math.pi * R * R)
    assert full.x_cg == pytest.approx((booster.dry * body.x_cg_dry + 100e3 * h / 2) / m)  # propellant low
    assert full.x_cg < dry.x_cg


def test_aero_at_zero_alpha_is_the_3dof_drag(booster, body):
    mp = b6.mass_properties(booster, body, booster.dry)
    f, mom, alpha, _ = b6.aero_load(booster, body, mp, [-300.0, 0, 0], 0.5, 300.0)
    assert alpha == 0.0 and np.allclose(mom, 0.0)
    assert f == pytest.approx([0.5 * 0.5 * 300.0 ** 2 * booster.area * body.ca.at(1.0), 0, 0])  # opposes the motion


def test_engines_first_flight_is_statically_stable(booster, body):
    # Tail-first flow (w_x < 0) with a small crossflow: the moment turns the axis back into the flow.
    mp = b6.mass_properties(booster, body, booster.dry + 50e3)
    _, mom, alpha, _ = b6.aero_load(booster, body, mp, [-300.0, 0.0, 10.0], 0.4, 300.0)
    assert alpha > 0 and mom[1] > 0   # +y moment rotates +x toward -z, i.e. the nose away from the crossflow


def _integrate_rot(mp, w0, q0, moment_fn, t_end, h):
    q, w = np.array(q0, float), np.array(w0, float)
    I = np.array([mp.i_axial, mp.i_trans, mp.i_trans])

    def f(q, w):
        return 0.5 * b6.q_mul(q, np.r_[0.0, w]), (moment_fn(q) - np.cross(w, I * w)) / I

    for _ in range(int(round(t_end / h))):
        k1 = f(q, w)
        k2 = f(q + h / 2 * k1[0], w + h / 2 * k1[1])
        k3 = f(q + h / 2 * k2[0], w + h / 2 * k2[1])
        k4 = f(q + h * k3[0], w + h * k3[1])
        q = q + h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        w = w + h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        q /= np.linalg.norm(q)
    return q, w


def test_torque_free_axisymmetric_precession(booster, body):
    # RB-08(c): w_x constant; (w_y, w_z) turns at lambda = (I_a - I_t)/I_t w_x (body frame).
    mp = b6.mass_properties(booster, body, booster.dry + 30e3)
    w0 = np.array([0.2, 0.05, 0.0])
    lam = (mp.i_axial - mp.i_trans) / mp.i_trans * w0[0]
    T = 7.3
    _, w = _integrate_rot(mp, w0, [1, 0, 0, 0], lambda q: np.zeros(3), T, 1e-3)
    assert w[0] == pytest.approx(w0[0], abs=1e-12)
    assert w[1:] == pytest.approx(0.05 * np.array([math.cos(lam * T), math.sin(lam * T)]), abs=1e-9)


def test_weathervane_frequency(booster, body):
    # RB-08(c): small-angle pitching in a uniform flow: omega_n^2 = qbar S CNa (x_cp - x_cg) / I_t.
    mp = b6.mass_properties(booster, body, booster.dry + 50e3)
    rho, V, a_s = 0.3, 250.0, 300.0
    flow_eci = np.array([-V, 0.0, 0.0])          # the air velocity seen by the vehicle (tail-first)
    k = 0.5 * rho * V * V * booster.area * body.cn_alpha.at(V / a_s) * (body.x_cp.at(V / a_s) - mp.x_cg)
    wn = math.sqrt(k / mp.i_trans)
    th0 = 0.01
    q0 = np.array([math.cos(th0 / 2), 0.0, math.sin(th0 / 2), 0.0])   # pitched 0.01 rad about +y

    def moment(q):
        w_b = b6.q_rot(q * [1, -1, -1, -1], flow_eci)
        return b6.aero_load(booster, body, mp, w_b, rho, a_s)[1]

    T = 2 * math.pi / wn
    q, _ = _integrate_rot(mp, [0, 0, 0], q0, moment, T, T / 4000)
    th = 2 * math.atan2(q[2], q[0])
    assert th == pytest.approx(th0, rel=2e-3)    # one full small-angle period returns to the start


# --- C++ against the 3-DoF model and the Python reference ------------------------------------------

def _run(exe, booster, body, t0, y0, extra, tmp_path, mode="ideal", dt=0.05):
    site, tol = rc.site_from_file(), rc.tolerance_from_file()
    cmd_f, csv_f = tmp_path / f"cmd_{mode}.csv", tmp_path / f"r6_{mode}.csv"
    args = rc.cpp_args(booster, site, tol, t0, y0, commands=cmd_f, **extra) + body_args(body) + [
        "--replay6", repr(dt), "--replay6-mode", mode, "--replay6-csv", str(csv_f)]
    r = subprocess.run([str(exe), *args], capture_output=True, text=True)
    out = json.loads(r.stdout)["recovery"]
    with open(csv_f, newline="") as fh:
        rows = [[float(v) for v in row.values()] for row in csv.DictReader(fh)]
    return out, rc.read_commands(cmd_f), np.array(rows)


@pytest.fixture(scope="module")
def descent(exe, booster, body, tmp_path_factory):
    site = rc.site_from_file()
    y0 = rc.descent_test_state(site, booster)
    return _run(exe, booster, body, 0.0, y0, {"start_phase": "descent"}, tmp_path_factory.mktemp("r6")), y0


def test_ideal_mode_reproduces_the_3dof_flight(descent):
    # RB-08(a): same physics, different integrator (RK4 fixed step against DOP853 rtol 1e-9).
    (out, _, _), _ = descent
    r6 = out["replay6"]
    assert r6["mode"] == "ideal" and r6["integrator"] == "RK4 fixed step"
    assert r6["end_position_difference_m"] < 0.05
    assert r6["end_velocity_difference_mps"] < 1e-3
    assert abs(r6["end_mass_difference_kg"]) < 1e-3


def test_cpp_replay_matches_the_python_reference_ideal(descent, booster, body):
    # RB-08(b): the same RK4 steps in two languages: agreement to rounding.
    (out, commands, rows), y0 = descent
    py = b6.replay(booster, body, 0.0, y0, commands, 0.05, "ideal")
    assert len(py) == len(rows)
    for (t, x), row in zip(py, rows):
        assert t == pytest.approx(row[0], abs=1e-9)
        assert np.linalg.norm(x[:3] - row[1:4]) < 1e-4            # m
        assert np.linalg.norm(x[3:6] - row[4:7]) < 1e-7           # m/s
        assert abs(x[13] - row[14]) < 1e-6                         # kg


def test_cpp_free_mode_matches_the_python_reference(exe, booster, body, descent, tmp_path):
    # RB-08(b), free rigid body (no control yet: the attitude evolves under the aerodynamic moment).
    _, y0 = descent
    out, commands, rows = _run(exe, booster, body, 0.0, y0, {"start_phase": "descent"}, tmp_path, mode="free")
    assert out["replay6"]["mode"] == "free"
    py = b6.replay(booster, body, 0.0, y0, commands, 0.05, "free")
    for (t, x), row in zip(py, rows):
        assert np.linalg.norm(x[:3] - row[1:4]) < 1e-3
        assert abs(abs(float(np.dot(x[6:10], row[7:11]))) - 1.0) < 1e-9   # same attitude (q or -q)
        assert np.linalg.norm(x[10:13] - row[11:14]) < 1e-8


def test_replay_rejects_bad_body_values(exe, booster, body):
    site, tol = rc.site_from_file(), rc.tolerance_from_file()
    y0 = rc.descent_test_state(site, booster)
    bad = b6.Body(length=5.0)   # shorter than the 9 m diameter
    args = rc.cpp_args(booster, site, tol, 0.0, y0, start_phase="descent") + body_args(bad) + ["--replay6", "0.05"]
    out = json.loads(subprocess.run([str(exe), *args], capture_output=True, text=True).stdout)["recovery"]
    assert out["outcome"] == "INVALID_INPUT"


@pytest.mark.full
def test_mission_return_rk4_converges_at_fourth_order(exe, booster, body):
    # RB-08(d): against a tight 3-DoF reference, halving the step divides the end error by ~16.
    t0, y0 = rc.separation_state(exe)
    site, tol = rc.site_from_file(), rc.tolerance_from_file()
    errs = []
    for dt in (0.1, 0.05):
        args = rc.cpp_args(booster, site, tol, t0, y0, no_abort=True,
                           overrides={("numerics", "rtol"): 1e-12, ("numerics", "atol"): 1e-9}) + body_args(body) + [
            "--replay6", repr(dt)]
        out = json.loads(subprocess.run([str(exe), *args], capture_output=True, text=True).stdout)["recovery"]
        errs.append(out["replay6"]["end_position_difference_m"])
    assert errs[0] < 0.05
    assert 10.0 < errs[0] / errs[1] < 24.0


# --- RB-b: actuators and the attitude controller ---------------------------------------------------

def act_args(act: b6.Actuation) -> list[str]:
    return ["--control6", repr(act.control_period), repr(act.wn), repr(act.zeta), repr(act.rcs_torque_max),
            "--gimbal6", repr(act.gimbal_limit_deg), repr(act.gimbal_rate_deg_s), repr(act.gimbal_tau),
            "--fins6", repr(act.fin_area), repr(act.fin_cn_delta), repr(act.fin_x), repr(act.fin_limit_deg),
            repr(act.fin_rate_deg_s), repr(act.fin_tau), repr(act.fin_hinge_arm)]


def test_actuator_law_lag_rate_and_limit():
    deg = math.pi / 180
    # a small step: the exact first-order lag
    assert b6._actuate(0.0, 0.01, 0.1, 1.0, 1.0, 0.02) == pytest.approx(0.01 * (1 - math.exp(-0.2)))
    # a large step: the rate limit
    assert b6._actuate(0.0, 1.0, 0.1, 30 * deg, 1.0, 0.02) == pytest.approx(30 * deg * 0.02)
    # the deflection limit
    assert b6._actuate(24.9 * deg, 90 * deg, 0.1, 30 * deg, 25 * deg, 0.02) == pytest.approx(25 * deg)


@pytest.fixture(scope="module")
def controlled_descent(exe, booster, body, tmp_path_factory):
    site, tol = rc.site_from_file(), rc.tolerance_from_file()
    y0 = rc.descent_test_state(site, booster)
    d = tmp_path_factory.mktemp("rbb")
    cmd_f, csv_f = d / "cmd.csv", d / "r6.csv"
    act = b6.actuation_from_file()
    args = rc.cpp_args(booster, site, tol, 0.0, y0, commands=cmd_f, start_phase="descent") + body_args(body) + act_args(act) + [
        "--replay6", "0.02", "--replay6-mode", "controlled", "--replay6-csv", str(csv_f)]
    out = json.loads(subprocess.run([str(exe), *args], capture_output=True, text=True).stdout)["recovery"]
    with open(csv_f, newline="") as fh:
        rows = np.array([[float(v) for v in row.values()] for row in csv.DictReader(fh)])
    return out, rc.read_commands(cmd_f), rows, y0, act


def test_controller_tracks_the_descent(controlled_descent):
    out, _, _, _, _ = controlled_descent
    c = out["control"]
    assert out["replay6"]["mode"] == "controlled"
    assert c["max_error_deg"] < 1.0                      # placeholder actuators are enough here
    assert c["gimbal_saturated_s"] == 0 and c["fin_saturated_s"] == 0 and c["rcs_saturated_s"] == 0
    assert out["replay6"]["end_position_difference_m"] < 2.0   # close to the 3-DoF flight it tracks


def test_cpp_controller_matches_the_python_reference(controlled_descent, booster, body):
    out, commands, rows, y0, act = controlled_descent
    py, st = b6.replay_controlled(booster, body, act, 0.0, y0, commands)
    assert len(py) == len(rows)
    for (t, x), row in zip(py, rows):
        assert np.linalg.norm(x[:3] - row[1:4]) < 1e-4
        assert abs(abs(float(np.dot(x[6:10], row[7:11]))) - 1.0) < 1e-10
        assert np.linalg.norm(x[10:13] - row[11:14]) < 1e-9
    c = out["control"]
    for k in ("max_error_deg", "rms_error_deg", "max_gimbal_deg", "max_fin_deg"):
        assert st[k] == pytest.approx(c[k], rel=1e-6, abs=1e-9)


@pytest.mark.full
def test_mission_controlled_replay_is_reported(exe, booster, body):
    # The mission return tracked by the controller: reported, not judged (RB-c judges with guidance).
    t0, y0 = rc.separation_state(exe)
    site, tol = rc.site_from_file(), rc.tolerance_from_file()
    act = b6.actuation_from_file()
    args = rc.cpp_args(booster, site, tol, t0, y0, no_abort=True) + body_args(body) + act_args(act) + [
        "--replay6", "0.02", "--replay6-mode", "controlled"]
    out = json.loads(subprocess.run([str(exe), *args], capture_output=True, text=True).stdout)["recovery"]
    c = out["control"]
    assert c["control_steps"] > 14000
    assert c["max_gimbal_deg"] <= act.gimbal_limit_deg + 1e-9 and c["max_fin_deg"] <= act.fin_limit_deg + 1e-9
    assert c["max_rcs_nm"] <= act.rcs_torque_max + 1e-6
    assert c["max_error_deg"] > 10.0        # the recorded finding: the 10 deg/s flip outruns the placeholder RCS


# --- RB-c: the guided 6-DoF return with the glide ------------------------------------------------

def test_glide_attitude_puts_the_normal_force_along_the_chosen_direction(booster, body):
    # booster6dof_guided.cpp glide_axis: x_B = -(cos a v + sin a n) gives a normal force along +n.
    v = np.array([0.3, -0.2, -1.0]) / np.linalg.norm([0.3, -0.2, -1.0]) * 400.0
    n = np.cross(v, [0.0, 0.0, 1.0])
    n /= np.linalg.norm(n)
    a = math.radians(4.0)
    xb = -(math.cos(a) * v / np.linalg.norm(v) + math.sin(a) * n)
    q = b6.q_along(xb)
    mp = b6.mass_properties(booster, body, booster.dry + 30e3)
    w_b = b6.q_rot(q * [1, -1, -1, -1], v)
    f_b, _, alpha, _ = b6.aero_load(booster, body, mp, w_b, 0.5, 300.0)
    f = b6.q_rot(q, f_b)
    assert alpha == pytest.approx(a, rel=1e-9)
    lift = f - (f @ v) / (v @ v) * v
    assert lift @ n > 0 and np.linalg.norm(np.cross(lift, n)) < 1e-6 * np.linalg.norm(lift)


def test_guided_and_replay_are_exclusive(exe, booster, body):
    site, tol = rc.site_from_file(), rc.tolerance_from_file()
    y0 = rc.descent_test_state(site, booster)
    args = rc.cpp_args(booster, site, tol, 0.0, y0) + body_args(body) + ["--guided6", "--replay6", "0.05"]
    out = json.loads(subprocess.run([str(exe), *args], capture_output=True, text=True).stdout)["recovery"]
    assert out["outcome"] == "INVALID_INPUT"


@pytest.mark.full
def test_guided_baseline_downrange_is_reported_honestly(exe, body):
    # The baseline vehicle cannot reach the downrange gate (energy, Phase A): the guided 6-DoF flight
    # must say so, with its reason, the reserve protected and the limits reported.
    b = rc.booster_from_files(rc.DOWNRANGE_FILE)
    t0, y0 = rc.separation_state(exe)
    act = b6.actuation_from_file()
    args = rc.cpp_args(b, rc.site_from_file(rc.DOWNRANGE_FILE), rc.tolerance_from_file(rc.DOWNRANGE_FILE), t0, y0,
                       config=rc.DOWNRANGE_FILE) + body_args(body) + act_args(act) + ["--guided6"]
    out = json.loads(subprocess.run([str(exe), *args], capture_output=True, text=True).stdout)["recovery"]
    assert out["guided6"] and out["site"] == "downrange"
    assert out["feasible"] is False and out["reason"]
    assert out["entry_status"] == "INFEASIBLE"
    assert out["propellant"]["left_kg"] > 15e3            # the landing reserve was not burned in the entry
    assert out["glide"]["max_alpha_cmd_deg"] <= out["glide"]["alpha_cap_min_deg"] + 1e-9 <= 10.0 + 1e-9
    assert out["control"]["max_fin_deg"] <= act.fin_limit_deg + 1e-9

"""DC-1 increment 1 (docs/specs/DC1_TOWER_CAPTURE.md, DC1-01 to DC1-04, DC1-12): the tower, its two arms
and capture contact, against closed forms and an independent Python reference. Placeholders throughout (E3).
"""
from __future__ import annotations

import csv
import math
from dataclasses import replace

import numpy as np
import pytest

from conftest import require_exe
from vtvl import booster6dof as b6
from vtvl import recovery as rc
from vtvl import tower as T


@pytest.fixture(scope="module")
def exe():
    return require_exe("vtvl_tower", "VTVL_TOWER_EXE")


@pytest.fixture(scope="module")
def tw():
    return T.tower_from_file()


@pytest.fixture(scope="module")
def booster():
    return T.interface_from_file(T.BOOSTER_FILE)


@pytest.fixture(scope="module")
def ship():
    return T.interface_from_file(T.SPACECRAFT_FILE)


def rows(path):
    with open(path, newline="") as fh:
        return [{k: float(x) for k, x in r.items()} for r in csv.DictReader(fh)]


# --- files and geometry -------------------------------------------------------------------------

def test_booster_interface_agrees_with_the_rb_a_mass_model(booster):
    b = rc.booster_from_files()
    mp = b6.mass_properties(b, b6.body_from_file(), b.dry + 15000.0)
    assert booster.mass == pytest.approx(mp.mass, rel=1e-12)
    assert (booster.x_cg, booster.i_axial, booster.i_trans) == pytest.approx((mp.x_cg, mp.i_axial, mp.i_trans), rel=1e-12)


def test_the_two_vehicles_differ_and_the_arms_fit_under_each_vehicles_pins(tw, booster, ship):
    # DC1-03: nothing shared by assumption; at the gap angle the arm axis lies under each pin.
    assert (booster.mass, booster.length, booster.hardpoints[0].station) != (ship.mass, ship.length, ship.hardpoints[0].station)
    for v in (booster, ship):
        for i in range(2):
            a0, a1 = T.arm_seg(tw, i, T.gap_angle(tw, i, v), 0.0)
            f = (tw.catch_x - a0[0]) / (a1[0] - a0[0])
            y = abs((a0 + f * (a1 - a0))[1])
            R, h = v.diameter / 2, v.hardpoints[i]
            assert y == pytest.approx(R + v.clearance + tw.arms[i].radius)
            assert R < y - tw.arms[i].radius and y < R + h.protrusion      # clear of the body, under the pin


def test_cpp_gap_angles_match_the_reference(exe, tw, booster):
    import json
    import subprocess
    out = json.loads(subprocess.run([str(exe), "gap", *T.cli_args(tw, booster), "--clearance", repr(booster.clearance)],
                                    capture_output=True, text=True).stdout)
    assert out["gap_angle_rad"] == pytest.approx([T.gap_angle(tw, 0, booster), T.gap_angle(tw, 1, booster)], abs=1e-15)


# --- closed forms (DC1-12) ----------------------------------------------------------------------

@pytest.mark.parametrize("which", ["booster", "ship"])
def test_static_hang_carries_the_weight_and_each_arm_deflects_mg_over_2k(exe, tw, which, booster, ship):
    v = booster if which == "booster" else ship
    s = T.resting_state(tw, v, 0.05)
    o = T.run_cpp(exe, tw, v, s[:19], (s[13], s[16]), 20.0)
    e = o["state_end"]
    assert np.linalg.norm(e[3:6]) < 1e-6 and np.linalg.norm(e[10:13]) < 1e-6          # at rest
    k = tw.arms[0].spring
    for z in (e[14], e[17]):
        assert z == pytest.approx(-v.mass * tw.gravity / (2 * k), rel=1e-9)          # each arm takes half
    assert o["first_strike_s"] < 0                                                      # no structural contact
    assert o["first_contact_s"] == pytest.approx(math.sqrt(2 * 0.05 / tw.gravity), abs=2e-3)   # free fall to contact


def test_energy_is_conserved_without_losses_and_balanced_with_them(exe, tw, booster):
    # Lossless: seated on the arms and set oscillating without leaving them (contact never breaks), the
    # energy is conserved and the error falls at RK4's order (x32 per halving, here at least x16).
    s = T.resting_state(tw, booster, 0.01)
    seat = T.run_cpp(exe, tw, booster, s[:19], (s[13], s[16]), 20.0)["state_end"]
    lossless = replace(tw, damping=0.0, friction=0.0, arms=[replace(a, damper=0.0) for a in tw.arms])
    x = list(seat[:19])
    x[5] = 0.05
    kinetic = 0.5 * booster.mass * 0.05 ** 2
    e = [T.run_cpp(exe, lossless, booster, x, (x[13], x[16]), 5.0, dt=dt) for dt in (tw.dt, tw.dt / 2)]
    d = [abs(o["energy_end_j"] - o["energy_start_j"]) for o in e]
    assert d[0] < 1e-3 * kinetic and d[0] / d[1] > 16
    # With every loss: a 0.3 m drop is mostly dissipated and the books balance.
    s = T.resting_state(tw, booster, 0.3)
    o = T.run_cpp(exe, tw, booster, s[:19], (s[13], s[16]), 10.0)
    drop_energy = booster.mass * tw.gravity * 0.3
    assert sum(o["losses_j"].values()) > 0.5 * drop_energy
    assert abs(o["energy_balance_j"]) < 1e-3 * drop_energy


def test_arm_actuator_follows_the_rate_limit_then_the_lag(exe, tw, booster, tmp_path):
    # Phase 6 law: th' = clamp((cmd - th)/tau, +-rate); no vehicle near the arms.
    s = T.resting_state(tw, booster, 50.0, angles=(math.radians(-20), math.radians(-20)))
    cmd = (math.radians(20), math.radians(10))
    T.run_cpp(exe, tw, booster, s[:19], cmd, 2.0, csv=tmp_path / "a.csv")
    r = {round(x["t"], 3): x for x in rows(tmp_path / "a.csv")}
    rate = math.radians(tw.arms[0].rate_deg_s)
    assert r[1.0]["th0"] == pytest.approx(math.radians(-20) + rate * 1.0, abs=1e-9)    # rate-limited
    # once inside rate*tau of the command the lag takes over: (cmd - th) decays as exp(-t/tau)
    a = tw.arms[1]
    th = s[16]
    t_switch = (cmd[1] - math.radians(a.rate_deg_s) * a.tau_s - th) / math.radians(a.rate_deg_s)
    t = 2.0
    expected = cmd[1] - math.radians(a.rate_deg_s) * a.tau_s * math.exp(-(t - t_switch) / a.tau_s)
    if t > t_switch:
        assert r[2.0]["th1"] == pytest.approx(expected, abs=2e-6)


def test_regularised_friction_creep_and_sliding_follow_the_law(exe, tw, booster):
    # Pins at the centre-of-mass height (so a push at the CoM does not swing the hanging vehicle) and a
    # horizontal push F along x: below mu N the hold is the regularised law's creep
    # u = v_eps (F/mu N) / sqrt(1 - (F/mu N)^2); above it the vehicle slides at (F - mu N)/m.
    v = replace(booster, x_cg=30.0, hardpoints=[replace(h, station=30.0) for h in booster.hardpoints])
    W = v.mass * tw.gravity
    s = T.resting_state(tw, v, 0.01)
    seat = T.run_cpp(exe, tw, v, s[:19], (s[13], s[16]), 20.0)["state_end"]
    F = 0.5 * tw.friction * W
    o = T.run_cpp(exe, tw, v, seat[:19], (seat[13], seat[16]), 2.0, thrust=(F, 0, 0))
    assert o["state_end"][3] == pytest.approx(tw.friction_velocity * 0.5 / math.sqrt(1 - 0.25), rel=0.05)
    F = 2.0 * tw.friction * W
    o = T.run_cpp(exe, tw, v, seat[:19], (seat[13], seat[16]), 0.5, thrust=(F, 0, 0))
    assert o["state_end"][3] / 0.5 == pytest.approx((F - tw.friction * W) / v.mass, rel=0.05)


def test_closing_the_arms_onto_the_body_is_a_structural_strike(exe, tw, booster):
    s = T.resting_state(tw, booster, 0.0)
    s[2] -= 2.0                                     # the pins below the arms: the arms close on the body
    o = T.run_cpp(exe, tw, booster, s[:19], (math.radians(35), math.radians(35)), 4.0)
    assert o["first_strike_s"] > 0


def test_one_arm_late_leaves_one_pin_unsupported(exe, tw, booster):
    # DC1-02: the arms are independent. Arm 1 stays open: the booster lands on arm 0 only and tips.
    s = T.resting_state(tw, booster, 0.05, angles=(T.gap_angle(tw, 0, booster), math.radians(-20)))
    o = T.run_cpp(exe, tw, booster, s[:19], (s[13], math.radians(-20)), 3.0)
    assert o["max_arm_load_n"][0] > 0 and o["max_arm_load_n"][1] == 0
    assert np.linalg.norm(o["state_end"][10:13]) > 0.01      # it rotates off


def test_step_size_convergence(exe, tw, booster):
    s = T.resting_state(tw, booster, 0.2)
    a = T.run_cpp(exe, tw, booster, s[:19], (s[13], s[16]), 2.0, dt=tw.dt)["state_end"]
    b = T.run_cpp(exe, tw, booster, s[:19], (s[13], s[16]), 2.0, dt=tw.dt / 2)["state_end"]
    assert abs(a[2] - b[2]) < 1e-5 and abs(a[14] - b[14]) < 1e-5


def test_invalid_values_are_refused(exe, tw, booster):
    bad = replace(booster, x_cg=80.0)
    o = T.run_cpp(exe, tw, bad, T.resting_state(tw, booster)[:19], (0, 0), 1.0)
    assert o["ok"] is False and "interface" in o["reason"]


# --- the independent Python reference (DC1-12) ----------------------------------------------------

def test_cpp_matches_the_python_reference(exe, tw, booster, tmp_path):
    # A drop with a slight offset and tilt (both arms, friction, dampers): 1.5 s compared every 0.01 s.
    s = T.resting_state(tw, booster, 0.1)
    s[0] += 0.08
    s[4] = 0.05
    tilt = np.array([math.cos(0.005), math.sin(0.005), 0.0, 0.0])
    s[6:10] = T.q_mul(s[6:10], tilt)
    cmd = (s[13], s[16])
    T.run_cpp(exe, tw, booster, s[:19], cmd, 1.5, csv=tmp_path / "c.csv")
    ref = rows(tmp_path / "c.csv")
    x = s.copy()
    k = 0
    for r in ref[1:]:
        while k * tw.dt < r["t"] - 1e-9:
            x = T.step(tw, booster, cmd, (0, 0, 0), x, tw.dt)
            k += 1
        assert np.linalg.norm(x[0:3] - [r["x"], r["y"], r["z"]]) < 1e-7
        assert abs(x[14] - r["z0"]) < 1e-8 and abs(x[17] - r["z1"]) < 1e-8
        assert abs(abs(float(x[6:10] @ [r["qw"], r["qx"], r["qy"], r["qz"]])) - 1) < 1e-12

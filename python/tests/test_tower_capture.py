"""DC-1 increment 2 (docs/specs/DC1_TOWER_CAPTURE.md, DC1-05 to DC1-08, DC1-11; decision DC1-D1): relative
sensing, the vehicle-specific approach guidance and the arm closing timing. Placeholders throughout (E3).
Increment 3 adds the capture criteria CAP-1..CAP-8 (DC1-09) and their outcomes: captured, capture_failed,
aborted, tower_strike; DC1-D3 (the booster's thrusters damp its hanging swing).
"""
from __future__ import annotations

import dataclasses
import math

import pytest

from conftest import require_exe
from vtvl import recovery as rc
from vtvl import tower as T


@pytest.fixture(scope="module")
def exe():
    return require_exe("vtvl_tower", "VTVL_TOWER_EXE")


@pytest.fixture(scope="module")
def tw():
    return T.tower_from_file()


VEHICLES = {"booster": T.BOOSTER_FILE, "spacecraft": T.SPACECRAFT_FILE}


@pytest.fixture(scope="module")
def setups():
    return {k: (T.interface_from_file(f), T.capture_from_file(f)) for k, f in VEHICLES.items()}


@pytest.fixture(scope="module")
def nominal(exe, tw, setups):
    out = {}
    for k, (v, cs) in setups.items():
        out[k] = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 75.0)
    return out


def test_booster_catch_thrust_is_the_landing_subset_and_dc1_d1_throttle():
    b = rc.booster_from_files()
    cs = T.capture_from_file(T.BOOSTER_FILE)
    assert cs.approach["max_thrust"] == pytest.approx(b.landing_fraction * b.liftoff_rated_thrust, rel=1e-9)
    assert cs.approach["throttle_min"] == 0.30          # DC1-D1 (the catch only)
    assert b.throttle_min == 0.40                       # S-08 unchanged everywhere else


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_hover_margin_is_weight_over_minimum_thrust(nominal, setups, tw, name):
    v, cs = setups[name]
    w = v.mass * tw.gravity
    assert nominal[name]["hover_margin"] == pytest.approx(w / (cs.approach["throttle_min"] * cs.approach["max_thrust"]), rel=1e-12)
    assert nominal[name]["hover_margin"] > 1.0          # the vehicle can hover at its catch minimum


def test_booster_cannot_hover_at_the_s08_minimum_throttle(exe, tw, setups):
    v, cs = setups["booster"]
    r = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 30.0, approach={"throttle_min": 0.40})
    assert r["hover_margin"] == pytest.approx(1 / 1.0786, rel=1e-3)   # minimum thrust 1.08 x the catch weight
    assert r["outcome"] == "capture_failed" and r["reasons"] == ["no contact"]   # it climbs away: why DC1-D1 exists
    assert r["state_end"][5] > 10.0


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_nominal_capture_sequence(nominal, setups, name):
    v, cs = setups[name]
    r = nominal[name]
    assert r["ok"] and r["outcome"] == "captured" and all(r["cap"]) and r["reasons"] == []
    assert r["first_strike_s"] < 0 and r["abort_s"] < 0
    # both arms closed to the gap before the hardpoints arrive (DC1-08)
    assert 0 < r["arm_command_s"][0] < r["arms_closed_s"][0] < r["first_contact_s"]
    assert 0 < r["arm_command_s"][1] < r["arms_closed_s"][1] < r["first_contact_s"]
    # contact at the vehicle's own descent speed, inside its corridor
    assert -r["vertical_speed_at_contact_m_s"] == pytest.approx(cs.approach["v_descent"], rel=0.1)
    assert r["lateral_error_at_contact_m"] < cs.approach["corridor_x"] + cs.approach["corridor"]
    assert r["max_abs_ey_closing_m"] < cs.arms["clearance"]
    # engine cut on the tower's message, then the vehicle hangs on both arms and settles (CAP-7, CAP-8)
    assert r["first_contact_s"] < r["cutoff_s"] < r["first_contact_s"] + 3.0
    assert r["support_lost_s"] < 0 and 0 <= r["swing_ratio"] <= cs.criteria["swing_decay_max"]
    s = r["state_end"]
    assert math.hypot(*s[3:6]) < cs.criteria["rest_speed"]
    assert max(r["max_arm_load_n"]) < 3.0e6             # below the arm rated load (placeholder)


def test_booster_and_spacecraft_fly_different_corridors(nominal, setups):
    b, s = setups["booster"][1], setups["spacecraft"][1]
    assert b.approach["v_descent"] != s.approach["v_descent"]
    assert b.approach["max_thrust"] != s.approach["max_thrust"]
    assert nominal["booster"]["seat_height_m"] != nominal["spacecraft"]["seat_height_m"]


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_sensing_statistics(nominal, name):
    r = nominal[name]
    assert r["meas_pos_err_rms_m"] == pytest.approx(T.SENSING_DEFAULT["pos_sigma"], rel=0.1)
    assert r["filt_pos_err_rms_m"] < 0.5 * r["meas_pos_err_rms_m"]


def test_determinism_and_seed(exe, tw, setups):
    v, cs = setups["spacecraft"]
    a = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 20.0)
    b = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 20.0)
    c = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 20.0, sensing={"seed": 7})
    assert a == b
    assert a["state_end"] != c["state_end"]


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_ranging_bias_beyond_the_clearance_is_not_caught_as_an_abort_in_time(exe, tw, setups, name):
    """A bias the filter cannot see: the guidance centres the wrong point. Reported, not hidden: the arms
    close on the body (a strike) and the abort comes only afterwards."""
    v, cs = setups[name]
    r = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 60.0, sensing={"bias_y": cs.arms["clearance"] + 0.05})
    assert r["outcome"] == "tower_strike" and r["first_strike_s"] > 0
    assert r["max_abs_ey_closing_m"] > cs.arms["clearance"]


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_abort_on_lateral_error_below_the_abort_height(exe, tw, setups, name):
    """Final descent started, then the corridor is lost (a tight abort limit makes the noise do it): full thrust up,
    no contact."""
    v, cs = setups[name]
    r = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 60.0, approach={"abort_lateral": 0.005, "abort_height": 5.9})
    assert r["outcome"] == "aborted" and r["first_contact_s"] < 0
    assert r["state_end"][5] > 5.0


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_one_arm_late_strikes_and_one_arm_failed_never_cuts_off(exe, tw, setups, name):
    v, cs = setups[name]
    late = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 60.0, arms={"delay1": 5.0})
    assert late["arm_command_s"][1] == pytest.approx(late["arm_command_s"][0] + 5.0, abs=0.01)
    assert late["outcome"] == "tower_strike"            # the late arm closes on the body
    dead = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 60.0, arms={"enabled1": 0.0})
    assert dead["arm_command_s"][1] < 0 and dead["cutoff_s"] < 0   # never both supported: the engine keeps running
    assert dead["outcome"] == "capture_failed" and not dead["cap"][6] and not dead["cap"][7]


def test_unknown_capture_value_is_refused(exe, tw, setups):
    v, cs = setups["booster"]
    r = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 1.0, approach={"no_such_value": 1.0})
    assert r["ok"] is False and "unknown approach value" in r["reason"]


# --- increment 3: the capture criteria (DC1-09) ------------------------------------------------------------

@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_criteria_recomputed_independently_from_the_trace(exe, tw, setups, name, tmp_path):
    v, cs = setups[name]
    for kw in ({}, {"approach": {"v_descent": 1.5}}, {"arms": {"clearance": 1.0}}, {"arms": {"enabled1": 0.0}}):
        r = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 75.0, csv=tmp_path / "t.csv", **kw)
        assert T.cap_from_trace(tmp_path / "t.csv", r, cs, tw) == r["cap"], kw


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_every_measured_criterion_trips_when_its_limit_is_below_the_measurement(exe, tw, setups, name):
    v, cs = setups[name]
    g = T.gate_state(tw, v, cs)
    r0 = T.run_capture(exe, tw, v, cs, g, 75.0)
    cases = {0: {"cap1_lateral": 0.5 * r0["lateral_error_at_contact_m"]},
             1: {"cap2_vz": 0.5 * abs(r0["vertical_speed_at_contact_m_s"])},
             2: {"cap3_vh": 0.5 * r0["lateral_speed_at_contact_m_s"]},
             3: {"cap4_tilt_deg": 0.5 * r0["tilt_at_contact_deg"]},
             6: {"rest_speed": 0.5 * r0["rest_max_speed_m_s"]},
             7: {"swing_decay_max": 0.5 * r0["swing_ratio"], "swing_floor_deg_s": 0.0}}   # CAP-8-A1's floor off
    for i, crit in cases.items():
        r = T.run_capture(exe, tw, v, cs, g, 75.0, criteria=crit)
        assert r["outcome"] == "capture_failed" and not r["cap"][i] and r["cap"].count(False) == 1, (i, r["reasons"])
        assert r["reasons"][0].startswith(f"CAP-{i + 1}:")


def test_rated_load_criterion(exe, setups):
    from dataclasses import replace
    tw = T.tower_from_file()
    v, cs = setups["booster"]
    weak = replace(tw, arms=[replace(a, rated_load=0.5e6) for a in tw.arms])
    r = T.run_capture(exe, weak, v, cs, T.gate_state(weak, v, cs), 75.0)
    assert not r["cap"][4] and r["outcome"] == "capture_failed"


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_overspeed_at_contact_fails_cap2_and_overloads_the_arms(exe, tw, setups, name):
    v, cs = setups[name]
    r = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 75.0, approach={"v_descent": 1.5})
    assert not r["cap"][1] and not r["cap"][4]
    assert r["outcome"] in ("capture_failed", "tower_strike")


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_hardpoint_slip_when_the_arms_close_to_the_wrong_gap(exe, tw, setups, name):
    v, cs = setups[name]
    r = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 75.0, arms={"clearance": 1.0})
    assert r["support_lost_s"] > r["cutoff_s"] > 0       # a pin rolls off its arm after the catch
    assert not r["cap"][7] and r["outcome"] == "tower_strike"   # and the body falls against the arm


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_attitude_navigation_bias_never_lines_up(exe, tw, setups, name):
    """The 'excessive tilt' scenario as found: a 2.5 deg attitude bias tilts the vehicle, its lateral loop holds a
    steady offset outside the corridor, and it never starts the final descent. No case reached contact with excessive
    tilt; CAP-4 itself is checked by its limit above."""
    v, cs = setups[name]
    r = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 75.0, sensing={"att_bias_y_deg": 2.5})
    assert r["first_contact_s"] < 0 and r["arm_command_s"] == [-1, -1]
    assert r["outcome"] == "capture_failed" and r["reasons"] == ["no contact"]


def test_dc1_d3_the_booster_needs_its_swing_damping(exe, tw, setups):
    v, cs = setups["booster"]
    r = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 75.0, approach={"hang_damping": 0.0, "hang_torque_max": 0.0})
    assert r["outcome"] == "capture_failed" and not r["cap"][6] and not r["cap"][7] and all(r["cap"][:6])
    for name in ("booster", "spacecraft"):
        a = setups[name][1].approach
        assert 0 < a["hang_torque_max"] < a["torque_max"]


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_dc1_d3_as_amended_captures_every_sensing_seed(exe, tw, setups, name):
    """DC1-D3 as amended: 40 of 40 seeds in the study; 10 here (the fast suite)."""
    v, cs = setups[name]
    g = T.gate_state(tw, v, cs)
    for seed in range(1, 11):
        r = T.run_capture(exe, tw, v, cs, g, 75.0, sensing={"seed": seed})
        assert r["outcome"] == "captured", (seed, r["reasons"])


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_cap8_floor_passes_a_negligible_late_swing_only(exe, tw, setups, name, tmp_path):
    """CAP-8-A1 (2026-12-05): CAP-8 passes when the late swing is at most half the early one OR at most the floor
    (0.02 deg/s in both files). With the ratio test made to fail, a floor below the late swing still fails CAP-8 and a
    floor above it passes; the independent recomputation from the trace agrees each time."""
    v, cs = setups[name]
    assert cs.criteria["swing_floor_deg_s"] == 0.02
    g = T.gate_state(tw, v, cs)
    r0 = T.run_capture(exe, tw, v, cs, g, 75.0)
    late = r0["swing_late_deg_s"]
    assert late > 0.0
    strict = {"swing_decay_max": 0.5 * r0["swing_ratio"]}
    for floor, passes in ((0.0, False), (0.5 * late, False), (2.0 * late, True)):
        csv = tmp_path / f"t{floor}.csv"
        crit = {**strict, "swing_floor_deg_s": floor}
        r = T.run_capture(exe, tw, v, cs, g, 75.0, criteria=crit, csv=csv)
        assert r["cap"][7] is passes, (floor, r["reasons"])
        assert T.cap_from_trace(csv, r, dataclasses.replace(cs, criteria={**cs.criteria, **crit}), tw) == r["cap"]

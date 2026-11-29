"""DC-1 increment 2 (docs/specs/DC1_TOWER_CAPTURE.md, DC1-05 to DC1-08, DC1-11; decision DC1-D1): relative
sensing, the vehicle-specific approach guidance and the arm closing timing. Placeholders throughout (E3).
Outcome labels here are increment 2's ("contact" / "aborted" / "no_contact"); the CAP-1..CAP-8 success
criteria are increment 3's, so these tests check behaviour, not acceptance.
"""
from __future__ import annotations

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
        out[k] = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 60.0)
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
    assert r["outcome"] == "no_contact"                 # it climbs away from the gate: why DC1-D1 exists
    assert r["state_end"][5] > 10.0


@pytest.mark.parametrize("name", ["booster", "spacecraft"])
def test_nominal_capture_sequence(nominal, setups, name):
    v, cs = setups[name]
    r = nominal[name]
    assert r["ok"] and r["outcome"] == "contact"
    assert r["first_strike_s"] < 0 and r["abort_s"] < 0
    # both arms closed to the gap before the hardpoints arrive (DC1-08)
    assert 0 < r["arm_command_s"][0] < r["arms_closed_s"][0] < r["first_contact_s"]
    assert 0 < r["arm_command_s"][1] < r["arms_closed_s"][1] < r["first_contact_s"]
    # contact at the vehicle's own descent speed, inside its corridor
    assert -r["vertical_speed_at_contact_m_s"] == pytest.approx(cs.approach["v_descent"], rel=0.1)
    assert r["lateral_error_at_contact_m"] < cs.approach["corridor_x"] + cs.approach["corridor"]
    assert r["max_abs_ey_closing_m"] < cs.arms["clearance"]
    # engine cut on the tower's message, then the vehicle hangs on both arms: vertically at rest; it still swings
    # about the pin axis (a lightly damped pendulum, reported in DC1_INC2; settling is increment 3's CAP check)
    assert r["first_contact_s"] < r["cutoff_s"] < r["first_contact_s"] + 3.0
    s = r["state_end"]
    assert abs(s[5]) < 0.01 and abs(s[4]) < 0.01
    assert abs(s[0] - T.tower_from_file().catch_x) < 0.3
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
    assert r["first_strike_s"] > 0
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
    assert late["first_strike_s"] > 0                   # the late arm closes on the body
    dead = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 60.0, arms={"enabled1": 0.0})
    assert dead["arm_command_s"][1] < 0 and dead["cutoff_s"] < 0   # never both supported: the engine keeps running


def test_unknown_capture_value_is_refused(exe, tw, setups):
    v, cs = setups["booster"]
    r = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs), 1.0, approach={"no_such_value": 1.0})
    assert r["ok"] is False and "unknown approach value" in r["reason"]

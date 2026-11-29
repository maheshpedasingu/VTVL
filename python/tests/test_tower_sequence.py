"""DC-1 increment 3 (docs/specs/DC1_TOWER_CAPTURE.md, DC1-10, DC1-11): the tower state machine and the reset
between the booster's and the spacecraft's catches. Placeholders throughout (E3, config/tower/sequence.toml).
"""
from __future__ import annotations

import pytest

from conftest import require_exe
from vtvl import tower as T

ORDER = ["ready", "arms_closing", "contact", "secured", "safed", "reset", "ready", "arms_closing", "contact", "secured"]


@pytest.fixture(scope="module")
def exe():
    return require_exe("vtvl_tower", "VTVL_TOWER_EXE")


@pytest.fixture(scope="module")
def tw():
    return T.tower_from_file()


@pytest.fixture(scope="module")
def pair():
    b = (T.interface_from_file(T.BOOSTER_FILE), T.capture_from_file(T.BOOSTER_FILE))
    s = (T.interface_from_file(T.SPACECRAFT_FILE), T.capture_from_file(T.SPACECRAFT_FILE))
    return b, s


@pytest.fixture(scope="module")
def nominal(exe, tw, pair):
    return T.run_sequence(exe, tw, *pair)


def test_booster_caught_tower_reset_ready_for_the_spacecraft(nominal):
    """The DC1-10 test: booster caught, tower reset, ready, spacecraft caught."""
    r = nominal
    assert r["ok"] and r["summary"] == "both_captured"
    assert r["first_outcome"] == "captured" and r["second_outcome"] == "captured" and r["second_flown"]
    assert [e for e, _ in r["events"]] == ORDER
    times = [t for _, t in r["events"]]
    assert times == sorted(times)
    assert all(r["first"]["cap"]) and all(r["second"]["cap"])


def test_reset_checks_hold_when_ready(nominal):
    q = T.sequence_from_file()
    assert max(nominal["reset_angle_err_deg"]) <= q["angle_tol_deg"]
    assert max(nominal["reset_stroke_m"]) <= q["stroke_tol"]


def test_ready_time_is_the_timeline(nominal, pair):
    """ready = run end + lowering + release + arm opening + raising (the kinematic parts checked by hand)."""
    q = T.sequence_from_file()
    ev = dict((e, t) for e, t in nominal["events"][:7] if e in ("safed",))
    first = nominal["first"]
    assert ev["safed"] > first["t_end"] + q["release"]
    open_and_raise = nominal["ready_again_s"] - ev["safed"]
    travel = (ev["safed"] - first["t_end"] - q["release"]) * q["lower_rate"]
    assert open_and_raise >= travel / q["raise_rate"]
    assert open_and_raise - travel / q["raise_rate"] < 30.0     # the arms open within the time limit
    assert travel > 30.0                                         # the booster's base is well above the mount


def test_second_vehicle_while_not_reset_is_refused(exe, tw, pair, nominal):
    early = nominal["ready_again_s"] - 10.0
    r = T.run_sequence(exe, tw, *pair, seq={"arrival": early})
    assert r["first_outcome"] == "captured" and r["second_outcome"] == "refused" and not r["second_flown"]
    assert r["second"] is None and "before the tower was ready" in r["summary"]
    late = T.run_sequence(exe, tw, *pair, seq={"arrival": nominal["ready_again_s"] + 10.0})
    assert late["second_outcome"] == "captured"


def test_failed_first_catch_leaves_the_tower_not_ready(exe, tw, pair):
    r = T.run_sequence(exe, tw, *pair, first_kw={"arms": {"delay1": 5.0}})
    assert r["first_outcome"] == "tower_strike" and r["second_outcome"] == "refused"
    assert [e for e, _ in r["events"]][-1] == "not_ready" and r["ready_again_s"] == -1


def test_reset_that_cannot_finish_refuses_the_next_vehicle(exe, tw, pair):
    r = T.run_sequence(exe, tw, *pair, seq={"reset_timeout": 1.0})   # the arms need more than 1 s to open
    assert r["first_outcome"] == "captured" and r["second_outcome"] == "refused"
    assert "reset checks never held" in r["summary"]


def test_invalid_sequence_values_are_refused(exe, tw, pair):
    for bad in ({"lower_rate": 0.0}, {"raise_rate": -1.0}, {"angle_tol_deg": 0.0}, {"arrival": -5.0}):
        r = T.run_sequence(exe, tw, *pair, seq=bad)
        assert r["ok"] is False and "sequence values" in r["reason"], bad

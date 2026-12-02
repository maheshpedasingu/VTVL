"""DC-6b: entry guidance to the tower (vtvl_orbit guided-state; python/vtvl/dc6b_entry.py; spec DC6-04, DC6-07)."""
import json
import math
import subprocess

import pytest

from conftest import require_exe
from vtvl import dc6b_entry as b

R_EARTH = 6_378_137.0


def _run(exe, *args):
    p = subprocess.run([str(exe), *map(str, args)], capture_output=True, text=True)
    return p.returncode, json.loads(p.stdout)


def _equatorial(speed, fpa_deg, theta):
    """The `guided` mode's entry (120 km over longitude 0, heading east, flight-path angle fpa), rotated by theta about
    the polar axis: the same ground geometry when the Earth's rotation angle is theta instead of 0."""
    g = math.radians(fpa_deg)
    r = (R_EARTH + 120e3, 0.0, 0.0)
    v = (speed * math.sin(g), speed * math.cos(g), 0.0)
    c, s = math.cos(theta), math.sin(theta)
    rot = lambda x: (c * x[0] - s * x[1], s * x[0] + c * x[1], x[2])
    return rot(r) + rot(v)


def test_guided_state_reproduces_the_phase16_guided_mode_at_any_epoch():
    """`guided 11000 -6 3000` flies from longitude 0 at Earth rotation angle 0 to the point 3,000 km east on the
    equator. The same entry rotated to the Earth's orientation at a DC-6 epoch, aimed at the same geodetic point, must
    give the same flight: theta0 is applied consistently and nothing else differs."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    _, ref = _run(exe, "guided", 11000, -6.0, 3000)
    tdb = 2.5e7                                       # 2000-01-01 12:00 TDB + 2.5e7 s, any epoch will do
    _, probe = _run(exe, "guided-state", tdb, "--state", *_equatorial(11000, -6.0, 0.0), "--target", 0, 30)
    theta = probe["theta0"]
    assert 0.0 <= theta < 2 * math.pi and abs(theta) > 0.1   # a real rotation, not the trivial case
    lon = math.degrees(3000e3 / R_EARTH)
    _, got = _run(exe, "guided-state", tdb, "--state", *_equatorial(11000, -6.0, theta), "--target", 0.0, lon)
    g, r = got["guided"], ref["guided"]
    assert g["reached"] and g["outcome"] == r["outcome"]
    for k in ("miss_m", "downrange_miss_m", "crossrange_miss_m"):
        assert g[k] == pytest.approx(r[k], abs=1.0)    # metres, against a 1-2 km miss
    for k in ("peak_g", "peak_heat_flux", "heat_load", "duration"):
        assert g[k] == pytest.approx(r[k], rel=1e-6)
    assert g["reversals"] == r["reversals"]
    assert got["max_g_limit"] == pytest.approx(9.5) and got["max_heat_flux_limit"] == pytest.approx(4e6)


def test_guided_state_refuses_incomplete_input():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    p = subprocess.run([str(exe), "guided-state", "0", "--state", "1", "2", "3"], capture_output=True, text=True)
    assert p.returncode != 0


def _row(**kw):
    r = {"reached": True, "miss_m": 1500.0, "peak_g": 8.4, "peak_heat_flux": 3.3e6, "g_limit": 9.5,
         "heat_flux_limit": 4e6}
    r.update(kw)
    return r


def test_criteria_are_not_weakened():
    assert b.criteria(_row()) == []
    assert b.criteria(_row(peak_g=9.5)) == []                       # at the limit passes ...
    assert b.criteria(_row(peak_g=9.5000001)) == ["deceleration over the limit"]   # ... above it does not
    assert b.criteria(_row(peak_heat_flux=4.0001e6)) == ["heat flux over the limit"]
    assert b.criteria(_row(miss_m=5000.0)) == [] and b.criteria(_row(miss_m=5000.1)) == ["miss over 5 km"]
    assert b.criteria(_row(reached=False)) == ["did not reach 25 km"]
    assert b.criteria(_row(miss_m=math.nan)) == ["miss over 5 km"]   # NaN never passes
    assert b.MISS_MAX == 5e3 and b.TOWER_LAT == 28.5
    assert "UNRESOLVED" in b.LABEL and "placeholder" in b.LABEL and "E3" in b.LABEL


def test_stats():
    s = b.stats([1.0, 2.0, 3.0])
    assert s["mean"] == 2.0 and s["p50"] == 2.0 and s["max"] == 3.0


def test_guided_state_settings_are_applied_and_reported():
    """DC6-04-A2: --bank-rate changes the flown guidance (and is reported); without options the settings are Phase 16's."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    tdb = 2.5e7
    st = _equatorial(11000, -6.0, 0.0)
    _, probe = _run(exe, "guided-state", tdb, "--state", *st, "--target", 0, 30)
    st = _equatorial(11000, -6.0, probe["theta0"])
    lon = math.degrees(3000e3 / R_EARTH)
    _, p16 = _run(exe, "guided-state", tdb, "--state", *st, "--target", 0.0, lon)
    _, fast = _run(exe, "guided-state", tdb, "--state", *st, "--target", 0.0, lon, "--bank-rate", 45)
    assert p16["settings_changed"] is False and p16["bank_rate_deg"] == 15.0
    assert fast["settings_changed"] is True and fast["bank_rate_deg"] == 45.0
    assert fast["guided"]["reached"]
    assert fast["guided"]["miss_m"] != p16["guided"]["miss_m"]   # the setting reaches the flight
    p = subprocess.run([str(exe), "guided-state", str(tdb), "--state", *map(str, st), "--target", "0", "30", "--bank-rate", "0"],
                       capture_output=True, text=True)
    assert p.returncode != 0

"""DC-6c: the terminal descent (src/orbit/descent.hpp; python/vtvl/descent_ref.py, dc6c_descent.py; spec DC6-05, DC6-08)."""
import json
import math
import subprocess

import numpy as np
import pytest

from conftest import require_exe
from vtvl import dc6c_descent as d
from vtvl import descent_ref as ref
from vtvl.orbit import OMEGA_EARTH
from vtvl.recovery import enu_axes, to_ecef

TDB = 8.5496e8   # 2027-01-29, a DC-6 epoch


def _handover(theta0, lat_deg=28.5, lon_deg=0.0):
    """ECI state at 25 km over (lat, lon): ground speed 550 m/s heading east, 30 deg down, 65 t (independent)."""
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    r = to_ecef(lat, lon, 25e3)
    e, _, u = enu_axes(lat, lon)
    w = 550.0 * (math.cos(math.radians(30)) * e - math.sin(math.radians(30)) * u)
    c, s = math.cos(theta0), math.sin(theta0)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    ri = rot @ r
    vi = rot @ w + np.cross([0.0, 0.0, OMEGA_EARTH], ri)
    return np.concatenate([ri, vi, [65_000.0, 0.0]])


def _cpp(exe, y, lat, lon, *extra):
    p = subprocess.run([str(exe), "descent", repr(TDB), "--state", *map(repr, map(float, y[:6])), "--mass", repr(float(y[6])),
                        "--site", repr(lat), repr(lon), *extra], capture_output=True, text=True)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)


def _theta0(exe):
    return _cpp(exe, _handover(0.0), 28.5, 0.0, "--fall-only")["theta0"]


def test_fall_matches_the_independent_integration():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    th = _theta0(exe)
    y0 = _handover(th)
    o = _cpp(exe, y0, 28.5, 0.0, "--fall-only")
    t, y = ref.fall(y0)
    p, w = ref.tower_point(y, t, th, 28.5, 0.0)
    assert o["fall_time"] == pytest.approx(t, abs=1e-3)
    assert np.allclose(o["flip_start"]["pos"], p, atol=0.05)    # metres
    assert np.allclose(o["flip_start"]["vel"], w, atol=1e-3)    # m/s
    assert o["mass_end"] == 65_000.0


def test_flip_and_burn_replay_and_reach_the_gate(tmp_path):
    """The tower under the end of the fall: the gate is reached, and the C++ segments re-flown in Python end at the
    same state (the flip's minimum throttle and the ZEM/ZEV burn's throttle law, mass equation and drag area)."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    th = _theta0(exe)
    y0 = _handover(th)
    f = _cpp(exe, y0, 28.5, 0.0, "--fall-only")
    lat, lon = d.offset_to_latlon(28.5, 0.0, *f["flip_start"]["pos"][:2])
    seg = tmp_path / "seg.csv"
    o = _cpp(exe, y0, lat, lon, "--segments", str(seg))
    assert o["outcome"] == "gate_reached" and all(g["pass"] for g in o["gate"])
    assert o["max_turn_deg_per_step"] <= 2.0 + 1e-9            # 20 deg/s at the 0.1 s step
    assert o["propellant_left"] > 0.0
    segs = ref.read_segments(seg)
    assert {s["phase"] for s in segs} == {"fall", "flip", "burn"}
    assert all(not s["engines"] for s in segs if s["phase"] == "fall")
    assert all(s["engines"] and s["accel"] == 0.0 for s in segs if s["phase"] == "flip")   # minimum throttle
    t, y = ref.replay(y0, segs)
    assert t == pytest.approx(o["end"]["t"], abs=1e-9)
    ye = np.array(o["y_end"])
    assert np.linalg.norm(y[:3] - ye[:3]) < 0.05
    assert np.linalg.norm(y[3:6] - ye[3:6]) < 1e-3
    assert y[6] == pytest.approx(ye[6], abs=0.01)
    assert y[7] == pytest.approx(ye[7], abs=1e-4)


def test_offset_to_latlon_round_trip():
    lat, lon = d.offset_to_latlon(28.5, 330.0, -6000.0, 1500.0)
    p, _ = ref.tower_point(np.concatenate([to_ecef(math.radians(lat), math.radians(lon), 0.0), np.zeros(3)]), 0.0, 0.0, 28.5, 330.0)
    assert p[0] == pytest.approx(-6000.0, abs=3.0) and p[1] == pytest.approx(1500.0, abs=3.0)   # ellipsoid vs tangent plane


def _row(**kw):
    r = {"reached": True, "miss_m": 900.0, "peak_g": 8.4, "peak_heat_flux": 3.3e6, "g_limit": 9.5, "heat_flux_limit": 4e6,
         "aim_converged": True, "outcome": "gate_reached", "propellant_left": 4000.0}
    r.update(kw)
    return r


def test_criteria_name_every_failure():
    assert d.criteria(_row()) == []
    assert d.criteria(_row(outcome="gate_missed")) == ["gate not reached (gate_missed)"]
    assert d.criteria(_row(propellant_left=-1.0)) == ["propellant below 0 at the gate"]
    assert d.criteria(_row(miss_m=5000.1)) == ["miss over 5 km"]
    assert d.criteria(_row(peak_g=9.51)) == ["deceleration over the limit"]
    assert d.criteria(_row(reached=False)) == ["did not reach 25 km"]
    assert "UNRESOLVED" in d.LABEL and "E3" in d.LABEL and "DC6-04-A1" in d.LABEL


def test_official_settings_are_the_amended_ones():
    assert d.GUIDANCE_SETTINGS == ("--bank-rate", "45")      # DC6-04-A2
    assert d.GUIDANCE_SENSITIVITY == ()
    assert "45 deg/s" in d.LABEL and "DC6-04-A1, A2" in d.LABEL

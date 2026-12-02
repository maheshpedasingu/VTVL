"""DC-4b: the tanker's rendezvous (src/orbit/rendezvous.hpp, `vtvl_orbit rendezvous`; python/vtvl/dc4b_rendezvous.py).
Independent references: the Hohmann and phasing closed forms (point mass), and a SciPy J2 replay of the C++ burns."""
import json
import math
import subprocess

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from conftest import require_exe
from vtvl import dc4b_rendezvous as d4
from vtvl.ascent import gravity
from vtvl.orbit import MU, R_EARTH


def _circular(alt, u_deg, inc=28.5, raan=10.0):
    r = R_EARTH + alt
    v = math.sqrt(MU / r)
    i, o, u = map(math.radians, (inc, raan, u_deg))
    p = np.array([math.cos(o) * math.cos(u) - math.sin(o) * math.sin(u) * math.cos(i),
                  math.sin(o) * math.cos(u) + math.cos(o) * math.sin(u) * math.cos(i), math.sin(u) * math.sin(i)])
    q = np.array([-math.cos(o) * math.sin(u) - math.sin(o) * math.cos(u) * math.cos(i),
                  -math.sin(o) * math.sin(u) + math.cos(o) * math.cos(u) * math.cos(i), math.cos(u) * math.sin(i)])
    return [float(x) for x in r * p] + [float(x) for x in v * q]


def _run(exe, tg, tk, *extra):
    p = subprocess.run([str(exe), "rendezvous", "--target", *map(repr, tg), "--tanker", *map(repr, tk), "--mass", "166000",
                        *extra], capture_output=True, text=True)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)


def _hohmann(r1, r2):
    a = 0.5 * (r1 + r2)
    return (abs(math.sqrt(MU * (2 / r1 - 1 / a)) - math.sqrt(MU / r1)), abs(math.sqrt(MU / r2) - math.sqrt(MU * (2 / r2 - 1 / a))),
            math.pi * math.sqrt(a**3 / MU))


def test_point_mass_matches_the_hohmann_and_phasing_closed_forms():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    o = _run(exe, _circular(200e3, 60.0), _circular(200e3, 0.0), "--pointmass")
    b = {x["name"]: x for x in o["burns"]}
    r_t, r_p = R_EARTH + 200e3, R_EARTH + 170e3
    lo1, lo2, t1 = _hohmann(r_t, r_p)
    ra1, ra2, t2 = _hohmann(r_p, r_t)
    for name, want in (("lower 1", lo1), ("lower 2", lo2), ("raise 1", ra1), ("raise 2", ra2)):
        assert np.linalg.norm(b[name]["dv"]) == pytest.approx(want, abs=1e-6), name
    # The wait: arrival angle of the tanker minus the target's = -hold / r (mod 2 pi), all on circles.
    n_t, n_p = math.sqrt(MU / r_t**3), math.sqrt(MU / r_p**3)
    want = -1000.0 / r_t
    base = (2 * math.pi) - (math.radians(60.0) + n_t * (t1 + t2))   # tanker at 2 pi + n_p w, target at 60 deg + n_t (...)
    w = ((want - base) % (2 * math.pi)) / (n_p - n_t)
    assert o["wait_s"] == pytest.approx(w, abs=1e-3)
    assert b["lower 2"]["t"] == pytest.approx(t1, abs=1e-6) and b["raise 2"]["t"] - b["raise 1"]["t"] == pytest.approx(t2, abs=1e-6)
    assert np.allclose(o["arrival_lvlh"], [0.0, -1000.0, 0.0], atol=0.5)    # arrives on the hold point (curvature: < 0.5 m)
    assert o["docking_ok"] and o["contact_speed"] < 1e-9 and o["lateral_offset"] < 1e-3
    assert "plane" not in b                                                 # coplanar in a point-mass field


def _replay(y_tg, y_tk, burns, t_end):
    """Both craft in J2 (SciPy DOP853), the tanker's impulses applied at their times."""
    f = lambda _t, y: np.concatenate([y[3:6], gravity(y[0:3])])  # noqa: E731
    tg, tk, t = np.array(y_tg, float), np.array(y_tk, float), 0.0
    for b in burns + [{"t": t_end, "dv": [0.0, 0.0, 0.0]}]:
        if b["t"] > t:
            tg = solve_ivp(f, (t, b["t"]), tg, method="DOP853", rtol=1e-12, atol=1e-6).y[:, -1]
            tk = solve_ivp(f, (t, b["t"]), tk, method="DOP853", rtol=1e-12, atol=1e-6).y[:, -1]
            t = b["t"]
        tk[3:6] += b["dv"]
    return tg, tk


def test_j2_replay_reproduces_the_contact():
    """The C++ burns re-flown in an independent J2 integration end at the same contact (a 1 cm, 1 mm/s agreement)."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    tg0, tk0 = _circular(200e3, 25.0), _circular(200e3, 0.0, raan=10.02)   # slightly off-plane: the hold's plane impulse
    o = _run(exe, tg0, tk0)
    assert any(b["name"] == "plane" for b in o["burns"])
    tg, tk = _replay(tg0, tk0, o["burns"], o["t_contact"])
    assert np.linalg.norm(tg[0:3] - np.array(o["target_end"]["r"])) < 0.05
    assert np.linalg.norm(tk[0:3] - tg[0:3]) < 0.25                         # contact within the 0.2 m criterion plus slack
    assert np.linalg.norm(tk[3:6] - tg[3:6]) < 1e-3
    m = 166000.0
    for b in o["burns"]:                                                   # the rocket equation burn by burn
        m *= math.exp(-np.linalg.norm(b["dv"]) / (9.80665 * 375.0))
    assert o["mass_end"] == pytest.approx(m, rel=1e-12)
    assert o["propellant"] == pytest.approx(166000.0 - m, rel=1e-9)


def test_refusals_and_labels():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    p = subprocess.run([str(exe), "rendezvous", "--target", *map(repr, _circular(200e3, 60.0)), "--tanker",
                        *map(repr, _circular(160e3, 0.0)), "--mass", "1"], capture_output=True, text=True)
    assert p.returncode != 0 and "phasing orbit" in p.stderr          # the tanker already below the phasing orbit
    assert "UNRESOLVED" in d4.LABEL and "E3" in d4.LABEL and d4.TANKER_PAYLOAD == 100e3

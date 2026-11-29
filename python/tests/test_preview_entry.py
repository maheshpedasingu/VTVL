"""The preview's re-entry scene: the Phase 16 guided entry's log (vtvl_orbit guided --log, now with position, velocity
and the heat-flux indicator) and the track the page draws from it. Computed motion; illustrative plasma and attitude."""
from __future__ import annotations

import csv
import json
import math
import subprocess
from pathlib import Path

import pytest

from conftest import require_exe
from vtvl import preview_earth_moon as P

R_EQ_KM = 6378.137


@pytest.fixture(scope="module")
def orbit_exe():
    return Path(require_exe("vtvl_orbit", "VTVL_ORBIT_EXE"))


def test_log_heat_flux_is_the_reported_peak_and_positions_match_altitude(orbit_exe, tmp_path):
    log = tmp_path / "e.csv"
    out = subprocess.run([str(orbit_exe), "guided", "11000", "-6.5", "2500", "--log", str(log)], capture_output=True, text=True)
    res = json.loads(out.stdout)["guided"]
    rows = list(csv.DictReader(open(log, newline="")))
    assert max(float(r["heat_flux_w_m2"]) for r in rows) == pytest.approx(res["peak_heat_flux"], rel=1e-9)
    r0 = rows[0]
    assert math.hypot(float(r0["x_m"]), float(r0["y_m"]), float(r0["z_m"])) == pytest.approx(R_EQ_KM * 1e3 + 120e3, rel=1e-9)
    for r in rows[::50]:                       # the geodetic altitude is within the ellipsoid's flattening of |r| - R_eq
        rad = math.hypot(float(r["x_m"]), float(r["y_m"]), float(r["z_m"]))
        assert abs(rad - R_EQ_KM * 1e3 - float(r["altitude_m"])) < 25e3


def test_preview_entry_track(orbit_exe):
    fr = {"entry": {"speed": 11000.0, "fpa_deg": -6.5}}
    e = P.entry_track(orbit_exe, fr)
    tr = e["track"]
    assert e["reached"] and tr[0][0] == 0.0 and tr[-1][9] == pytest.approx(25.0, abs=1.0)    # ends at 25 km
    assert max(r[11] for r in tr) == pytest.approx(e["peak_heat_flux"], rel=0.05)              # sampled every 2 s
    assert all(t1[0] > t0[0] for t0, t1 in zip(tr, tr[1:]))


def test_page_has_the_entry_scene():
    html = P.PAGE.read_text(encoding="utf-8")
    for s in ('id="tab-entry"', "function drawEntry()", "function plasmaParticles(", "const ENTRY_AOA", "DC-6 and are not modelled yet"):
        assert s in html

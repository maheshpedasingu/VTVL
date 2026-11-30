"""DC-6a: the site-targeted return (python/vtvl/dc6a_sweep.py, dc6a_campaign.py; spec DC6-02, DC6-03, DC6-08)."""
import datetime as dt
import json
import math

import pytest

from conftest import require_exe
from vtvl import dc5a_timing as t5
from vtvl import dc6a_campaign as k
from vtvl import dc6a_sweep as s


def _entry_at(utc, lat_deg, lon_deg, az_deg, speed=11000.0):
    """An ECI entry state at 120 km over (lat, lon) with a ground-relative heading az (independent construction)."""
    th = t5.era_rad(utc)
    la, lo, az = map(math.radians, (lat_deg, lon_deg, az_deg))
    up = [math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)]
    east = [-math.sin(lo), math.cos(lo), 0.0]
    north = t5.cross(up, east)
    r = [6_498_137.0 * x for x in up]
    vg = [speed * (math.cos(az) * n + math.sin(az) * e) for n, e in zip(north, east)]
    w = 7.2921159e-5
    vi = [vg[0] - w * r[1], vg[1] + w * r[0], vg[2]]   # ground-relative + Earth rotation (ECEF axes)
    return t5.rot_z(th, r), t5.rot_z(th, vi), t5.tdb_s(utc)


def test_crossing_of_a_northbound_track():
    """Due north from the equator at longitude 30: the track meets 28.5 deg after 28.5 deg of arc, at longitude 30."""
    r, v, tdb = _entry_at(dt.datetime(2027, 1, 29, 12), 0.0, 30.0, 0.0)
    km, lon = s.crossing(r, v, tdb)
    assert km == pytest.approx(6378.137 * math.radians(28.5), abs=10.0)
    assert lon == pytest.approx(30.0, abs=1e-6)


def test_no_crossing_when_the_track_stays_south():
    r, v, tdb = _entry_at(dt.datetime(2027, 1, 29, 12), 0.0, 0.0, 90.0)   # due east along the equator
    assert s.crossing(r, v, tdb) is None


def test_sweep_constants_and_labels():
    assert s.LONGITUDES == tuple(float(x) for x in range(0, 360, 15)) and len(s.LONGITUDES) == 24
    assert s.DOWNRANGE_KM == 3000.0 and s.REACH_KM == (1500.0, 5000.0) and s.TOWER_LAT == 28.5
    assert "UNRESOLVED" in s.LABEL and "placeholder" in s.LABEL and "E3" in s.LABEL
    assert k.LONS == (0.0, 330.0, 225.0) and "UNRESOLVED" in k.LABEL and "DC6-03-A1" in k.LABEL


def test_one_longitude_from_launch_to_the_site():
    """Launch 28 January 2027, node b, revolution 12: site-targeted for the tower at 15 deg E it converges inside the
    corridor with the tower 3,000 km down the entry track (measured 3,177.23 m/s, perilune 213 km)."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    ins = t5.insertion(exe)
    c = s.candidate(exe, ins, dt.date(2027, 1, 28), 12)
    assert c["crossing"] is not None
    tr = s.targeted(exe, c, 15.0)
    assert tr["ok"] and tr["converged"]
    assert tr["site"]["along_m"] == pytest.approx(3_000e3, abs=10.0)
    assert abs(tr["site"]["cross_m"]) < 10.0
    assert tr["entry_fpa_deg"] == pytest.approx(-6.5, abs=1e-4)
    assert tr["perilune_altitude_m"] >= s.PERILUNE_MIN and tr["perilune_energy"] > 0.0

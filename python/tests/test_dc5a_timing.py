"""DC-5a: launch, coast and the TLI redesign in G3 (python/vtvl/dc5a_timing.py; spec DC5-02, DC5-08)."""
import datetime as dt
import json
import math
import subprocess

import pytest

from conftest import require_exe
from vtvl import dc4_budget as b4
from vtvl import dc5a_timing as t


@pytest.mark.parametrize("when", [dt.datetime(2027, 1, 12, 12), dt.datetime(2026, 12, 1, 3, 17, 41),
                                  dt.datetime(2027, 6, 1, 23, 59, 59)])
def test_time_and_earth_angle_agree_with_the_cpp(when):
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    o = json.loads(subprocess.run([str(exe), "time", *map(str, (when.year, when.month, when.day, when.hour, when.minute,
                                                                when.second))], capture_output=True, text=True).stdout)
    assert t.tdb_s(when) == pytest.approx(o["tdb_s"], abs=1e-6)
    assert t.era_rad(when) == pytest.approx(o["era_rad"], abs=1e-12)


def test_time_outside_the_leap_second_range_is_refused():
    with pytest.raises(ValueError):
        t.tdb_s(dt.datetime(2016, 12, 31))
    with pytest.raises(ValueError):
        t.tdb_s(dt.datetime(2027, 7, 1))


def test_node_and_lead_geometry():
    for inc, node in ((28.5, 10.0), (28.5, 353.98), (51.6, 200.0)):
        n = b4.orbit_normal(inc, node)
        # a position and velocity in that plane
        x = [math.cos(math.radians(node)), math.sin(math.radians(node)), 0.0]
        y = t.cross(n, x)
        got_node, got_inc = t.node_inc_deg([7e6 * c for c in x], [7.5e3 * c for c in y])
        assert got_node == pytest.approx(node, abs=1e-9) and got_inc == pytest.approx(inc, abs=1e-9)
    # lead: the Moon direction 170 deg ahead in the direction of motion
    r, v = [7e6, 0, 0], [0, 7.5e3, 0]
    m = [math.cos(math.radians(170)), math.sin(math.radians(170)), 0.3]
    assert t.lead_deg(r, v, m) == pytest.approx(170.0, abs=1e-9)
    assert t.wrap180(359.0) == pytest.approx(-1.0) and t.wrap180(-181.0) == pytest.approx(179.0)


def test_g3_propagation_needs_its_tables_and_is_deterministic():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    base = ["propagate"]
    tail = [f"g3:{t.tdb_s(dt.datetime(2027, 1, 12)):.17g}", "1e-12", "1e-6", "6578137", "0", "0", "0", "7784.26", "0",
            "0", "5400"]
    r = subprocess.run([str(exe), *base, *tail], capture_output=True, text=True)
    assert r.returncode != 0
    a = t.propagate_g3(exe, [6578137, 0, 0], [0, 7784.26, 0], t.tdb_s(dt.datetime(2027, 1, 12)), [5400])
    b = t.propagate_g3(exe, [6578137, 0, 0], [0, 7784.26, 0], t.tdb_s(dt.datetime(2027, 1, 12)), [5400])
    assert a == b
    j2 = json.loads(subprocess.run([str(exe), "propagate", "j2", "1e-12", "1e-6", "6578137", "0", "0", "0", "7784.26",
                                    "0", "0", "5400"], capture_output=True, text=True).stdout)["samples"][0]
    d = math.dist(a[0]["r"], j2["r"])
    assert 0.0 < d < 10.0          # the Moon's and Sun's tides over 1.5 h in LEO: under 10 m (measured 0.6 m)


def test_one_revolution_from_launch_to_the_g3_design():
    """Revolution 3 on 2027-01-11: the launch time puts the node within 1e-6 deg; the G3 design from the propagated
    state converges inside the corridor near the DC-4a G2 value (measured 3,153.0006 m/s at lead 170)."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    ins = t.insertion(exe)
    L = t.launch_for(exe, ins, 3, dt.date(2027, 1, 11))
    assert abs(L["node_error_deg"]) < t.NODE_TOL_DEG
    assert L["inc_deg"] == pytest.approx(28.5, abs=0.05)
    p = L["tli"]
    assert t.lead_deg(p["r"], p["v"], p["moon_dir"]) == pytest.approx(t.LEAD_REF, abs=1e-6)
    d = t.design(exe, p)
    assert d["converged"] and d["accepted"] and d["gravity"] == "G3"
    assert d["dv_mag"] == pytest.approx(3153.0006231758694, rel=1e-6)
    assert abs(d["dv_mag"] - t.DC4A_G2_DV) < 5.0
    assert d["perilune"]["energy"] > 0.0          # unbound: a flyby


def test_labels():
    assert "E3" in t.LABEL and "G3" in t.LABEL and "impulsive" in t.LABEL and "precession" in t.LABEL
    assert t.REVS == tuple(range(1, 17)) and 170.0 in t.LEADS

"""DC-4a: the lunar-mission budget (python/vtvl/dc4_budget.py; spec DC4-02, DC4-03, DC4-07)."""
import json
import math
import subprocess

import pytest

from conftest import require_exe
from vtvl import ascent as A
from vtvl import dc4_budget as b

G0 = 9.80665


def test_rocket_equation_budget_matches_a_hand_calculation():
    dry, reserve = 53_814.672629, 3_324.682364
    need = b.propellant_before_tli(3158.7, dry, reserve, payload=0.0, mcc_dv=50.0, isp_vac=375.0)
    assert need == pytest.approx((dry + reserve) * (math.exp(3208.7 / (375 * G0)) - 1), rel=1e-14)
    # Splitting the burn gives the same total (the rocket equation composes).
    m = dry + reserve
    m1 = m * b.mass_ratio(50.0, 375.0)
    assert need == pytest.approx(m1 * b.mass_ratio(3158.7, 375.0) - m, rel=1e-12)
    with pytest.raises(ValueError):
        b.mass_ratio(-1.0, 375.0)


def test_tanker_delivery_and_count():
    assert b.tanker_delivery(9_274.18) == pytest.approx(90e3 + 9_274.18)
    assert b.tankers_needed(80e3, 98e3, 99e3) == 0
    assert b.tankers_needed(214e3, 0.0, 99.3e3) == 3
    assert b.tankers_needed(198.6e3, 0.0, 99.3e3) == 2
    with pytest.raises(ValueError):
        b.tankers_needed(1.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        b.tanker_delivery(0.0, fraction=1.0)


def test_same_engines_keeps_the_absolute_thrusts():
    v = A.vehicle_from_file()
    for p in (0.0, 50e3, 100e3):
        w = b.same_engines(v, p)
        assert w.payload == p
        assert w.booster_tw * w.liftoff_mass == pytest.approx(v.booster_tw * v.liftoff_mass, rel=1e-14)
        assert w.ship_tw * w.ship_stack == pytest.approx(v.ship_tw * v.ship_stack, rel=1e-14)


@pytest.mark.parametrize("m", [(0.3, -0.8, 0.35), (0.0, 1.0, 0.0), (-0.9, 0.1, -0.4)])
def test_python_node_reference_puts_the_direction_in_the_plane(m):
    n = math.sqrt(sum(x * x for x in m))
    u = [x / n for x in m]
    nodes = b.raans_containing(28.5, u)
    assert len(nodes) == 2
    for o in nodes:
        h = b.orbit_normal(28.5, o)
        assert abs(sum(p * q for p, q in zip(h, u))) < 1e-14
    assert b.raans_containing(10.0, [0.0, 0.2, 0.98]) == []


def test_labels():
    assert "UNRESOLVED" in b.LABEL and "E3" in b.LABEL and "not yet included" in b.LABEL
    assert b.PAYLOAD == 0.0 and b.INCLINATION_DEG == 28.5 and b.MCC_DV == 200.0 and b.TANK_FRACTION == 0.10


def test_cpp_park_orbit_matches_the_python_geometry():
    """The C++ design from the 28.5 deg orbit: its parking state is circular at 200 km in the plane of the
    Python normal for the node it reports, and that node is one of the nodes it found."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    r = subprocess.run([str(exe), "freereturn", "2027", "1", "10", "0", "0", "0", "--park-orbit", "28.5", "a", "175"],
                       capture_output=True, text=True)
    o = json.loads(r.stdout)
    p = o["park"]
    assert p["given"] is True and p["inclination_deg"] == 28.5 and p["tli_lead_deg"] == 175
    assert p["raan_deg"] == p["nodes_containing_moon_deg"][0]
    h = b.orbit_normal(28.5, p["raan_deg"])
    rr, vv = p["r"], p["v"]
    assert abs(sum(x * y for x, y in zip(h, rr))) < 1e-6 * 6.6e6
    assert abs(sum(x * y for x, y in zip(h, vv))) < 1e-6 * 7.8e3
    assert math.sqrt(sum(x * x for x in rr)) == pytest.approx(6_378_137.0 + 200e3, rel=1e-12)
    assert o["converged"] and o["accepted"]

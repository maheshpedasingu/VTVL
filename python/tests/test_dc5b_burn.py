"""DC-5b: the finite TLI burn (python/vtvl/dc5b_burn.py; spec DC5-03, DC5-07, DC5-08)."""
import datetime as dt
import math

import numpy as np
import pytest

from conftest import require_exe
from vtvl import dc5a_timing as t5
from vtvl import dc5b_burn as b
from vtvl import orbit as ob

G0 = 9.80665


def test_throttle_law_holds_the_limit_and_is_clamped():
    e = b.ENGINE
    m_hold = e["thrust_n"] / (4 * G0)
    assert b.throttle_of_mass(2 * m_hold) == 1.0
    assert b.throttle_of_mass(0.7 * m_hold) == pytest.approx(0.7)
    assert b.throttle_of_mass(0.1 * m_hold) == e["throttle_min"]


def test_mass_ode_follows_the_rocket_equation():
    r = b.burn_mass_ode(155_526.0844283146, 3152.0)
    assert r["m_end"] == pytest.approx(155_526.0844283146 * math.exp(-3152.0 / (375 * G0)), rel=1e-10)
    assert 75.0 < r["t_burn"] < 90.0


def test_propellant_budget():
    p = b.propellant_budget(65_994.81, dry=53_814.672629, reserve=3_324.682364, mcc=50.0)
    assert p["at_entry_no_mcc_kg"] == pytest.approx(65_994.81 - 53_814.672629)
    assert p["above_reserve_after_allowance_kg"] == pytest.approx(65_994.81 * math.exp(-50 / (375 * G0)) - 53_814.672629
                                                                  - 3_324.682364)


def test_labels():
    assert "E3" in b.LABEL and "G3" in b.LABEL and "UNRESOLVED" in b.LABEL and "no execution" in b.LABEL


def test_finite_burn_against_the_independent_scipy_reflight():
    """The DC-5a design (revolution 16, lead 171) rebuilt from launch, flown as a finite burn by the C++, and
    re-flown by SciPy: the burn with the mass as a state and the cutoff as an event, then the G3 free return.
    Tolerances as the Phase 14 re-flight (test_orbit.py)."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    ins = t5.insertion(exe)
    L = t5.launch_for(exe, ins, 16, dt.date(2027, 1, 11))
    p = t5.tli_point(exe, ins, L["launch"], 16, 171.0)
    c = b.run_cpp(exe, p["epoch"], p["r"], p["v"], ins["mass_kg"])
    f = c["finite"]
    assert c["impulsive"]["converged"]
    assert f["burn"]["ok"] and f["accepted"]
    assert f["perilune"]["altitude_m"] == pytest.approx(250e3, abs=1.0)
    assert f["entry"]["fpa_deg"] == pytest.approx(-6.5, abs=1e-6)
    assert 0.0 < f["finite_loss"] < 5.0                        # measured 1.199 m/s
    assert f["perilune"]["energy"] > 0.0                       # a flyby
    # The burn: closed form (C++) against the integrated mass (Python), no gravity.
    ode = b.burn_mass_ode(ins["mass_kg"], f["dv"])
    assert f["burn"]["t_burn"] == pytest.approx(ode["t_burn"], abs=1e-6)
    assert f["burn"]["m_end"] == pytest.approx(ode["m_end"], abs=1e-3)
    # The burn in G3 and the free return, by SciPy.
    moon, sun = ob.HorizonsTable(ob.MOON_TABLE), ob.HorizonsTable(ob.SUN_TABLE)
    tli_tdb = t5.tdb_s(p["epoch"])
    tc, rc, vc, mc = b.fly_burn_g3(np.array(f["burn"]["start"]["r"]), np.array(f["burn"]["start"]["v"]),
                                   f["burn"]["t_ignition"], tli_tdb, f["w"], ins["mass_kg"], moon, sun)
    assert tc == pytest.approx(f["burn"]["t_cutoff"], abs=1e-6)
    assert np.linalg.norm(rc - np.array(f["burn"]["end"]["r"])) < 1e-3          # measured 0.5 um
    assert np.linalg.norm(vc - np.array(f["burn"]["end"]["v"])) < 1e-6          # measured 1.4e-8 m/s
    peri, tp, fpa, spd, te = ob.fly_free_return_g3(rc, vc, tli_tdb + tc, moon, sun)
    assert peri == pytest.approx(250e3, abs=1.0)
    assert tp == pytest.approx(f["perilune"]["t_s"], abs=0.01)
    assert fpa == pytest.approx(-6.5, abs=1e-4)
    assert te == pytest.approx(f["entry"]["t_s"], abs=0.01)
    # Propellant at entry: above the reserve even after the full mid-course allowance (measured 5.36 t with the 200 m/s allowance of DC4-06-A1; 7.96 t with 50 m/s).
    assert b.propellant_budget(f["burn"]["m_end"])["above_reserve_after_allowance_kg"] > 0.0

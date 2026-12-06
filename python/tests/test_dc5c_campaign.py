"""DC-5c: errors, corrections and the campaign (python/vtvl/dc5c_campaign.py; spec DC5-04 to DC5-08)."""
import datetime as dt
import math

import numpy as np
import pytest

from conftest import require_exe
from vtvl import dc5a_timing as t5
from vtvl import dc5b_burn as b5
from vtvl import dc5c_campaign as c


def test_draws_are_deterministic_and_run_zero_is_error_free():
    a, b = c.draws(7), c.draws(7)
    for k in a:
        assert np.array_equal(np.asarray(a[k]), np.asarray(b[k]))
    assert not np.array_equal(np.asarray(c.draws(8)["nav"]), np.asarray(a["nav"]))
    z = c.draws(0)
    assert z["tli_mag"] == 0.0 and not np.any(z["nav"]) and not np.any(z["exec_point"])


def test_drawn_errors_have_the_specified_statistics():
    """DC5-08: 4,000 runs; means within 4 standard errors of zero, sigmas within 5 %."""
    n = 4000
    d = [c.draws(i) for i in range(1, n + 1)]
    checks = [
        (np.array([x["tli_mag"] for x in d]), c.TLI_MAG_SIGMA),
        (np.array([x["tli_point"] for x in d]).ravel(), math.radians(c.POINT_SIGMA_DEG)),
        (np.array([x["nav"][:, :3] for x in d]).ravel(), c.NAV_POS_SIGMA),
        (np.array([x["nav"][:, 3:] for x in d]).ravel(), c.NAV_VEL_SIGMA),
        (np.array([x["exec_mag"] for x in d]).ravel(), c.TLI_MAG_SIGMA),
    ]
    for xs, s in checks:
        assert abs(xs.mean()) < 4 * s / math.sqrt(len(xs))
        assert xs.std() == pytest.approx(s, rel=0.05)


def test_execution_errors_scale_and_turn_the_burn():
    dv = np.array([3.0, -4.0, 12.0])
    assert np.allclose(c.executed(dv, 0.0, [0.0, 0.0]), dv)
    e = c.executed(dv, 0.01, [0.0, 0.0])
    assert np.linalg.norm(e) == pytest.approx(13.0 * 1.01)
    a = math.radians(0.3)
    t = c.executed(dv, 0.0, [a, 0.0])
    assert math.acos(t @ dv / (np.linalg.norm(t) * 13.0)) == pytest.approx(a, rel=1e-9)
    assert np.allclose(c.executed(np.zeros(3), 0.1, [a, a]), 0.0)
    p1, p2 = c.transverse(dv)
    assert abs(p1 @ dv) < 1e-12 and abs(p2 @ dv) < 1e-12 and abs(p1 @ p2) < 1e-12


def test_criteria_name_every_failure():
    ok = {"entry_reached": True, "accepted": True, "perilune_energy": 5e5, "perilune_altitude_m": 250e3,
          "mcc_total": 10.0, "propellant_at_entry_kg": 12e3}
    assert c.criteria(ok) == []
    assert c.criteria({**ok, "accepted": False}) == ["entry outside its corridor"]
    assert c.criteria({**ok, "entry_reached": False, "accepted": False}) == ["no entry"]
    assert c.criteria({**ok, "perilune_energy": -1.0}) == ["lunar pass not unbound"]
    assert c.criteria({**ok, "perilune_altitude_m": 49e3}) == ["perilune below 50 km"]
    assert c.criteria({**ok, "mcc_total": 200.01}) == ["corrections over the 200 m/s allowance"]
    assert c.criteria({**ok, "mcc_total": 200.0}) == []
    assert c.criteria({**ok, "propellant_at_entry_kg": 3000.0}) == ["propellant at entry below the reserve"]


def test_labels():
    assert "E3" in c.LABEL and "not a filter" in c.LABEL and "UNRESOLVED" in c.LABEL
    assert (c.TLI_MAG_SIGMA, c.POINT_SIGMA_DEG, c.NAV_POS_SIGMA, c.NAV_VEL_SIGMA, c.MCC_SKIP, c.PERILUNE_MIN,
            c.MCC_ALLOWANCE, c.RUNS, c.MCC1_HOURS) == (1e-3, 0.1, 1000.0, 0.1, 0.1, 50e3, 200.0, 200, 6.0)


@pytest.fixture(scope="module")
def chain():
    """The DC-5a and DC-5b chain rebuilt from launch (revolution 16, lead 171)."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    ins = t5.insertion(exe)
    L = t5.launch_for(exe, ins, 16, dt.date(2027, 1, 11))
    p = t5.tli_point(exe, ins, L["launch"], 16, 171.0)
    cpp = b5.run_cpp(exe, p["epoch"], p["r"], p["v"], ins["mass_kg"])
    d5b = {"tli_epoch": p["epoch"].isoformat(), "mass_at_ignition_kg": ins["mass_kg"], "cpp": cpp,
           "tli_state": {"r": p["r"], "v": p["v"]}}
    return exe, d5b


def test_error_free_run_needs_no_correction(chain):
    exe, d5b = chain
    r = c.one_run(exe, 0, c.nominal(d5b, exe), d5b["tli_state"])
    assert all(m["skipped"] for m in r["mccs"]) and r["mcc_total"] == 0.0
    assert r["entry_fpa_deg"] == pytest.approx(-6.5, abs=1e-4) and r["accepted"] and r["failed"] == []
    assert r["propellant_at_entry_kg"] == pytest.approx(d5b["cpp"]["finite"]["burn"]["m_end"] - b5.DRY_KG)


def test_a_dispersed_run_is_corrected_and_deterministic(chain):
    exe, d5b = chain
    nom = c.nominal(d5b, exe)
    a = c.one_run(exe, 1, nom, d5b["tli_state"])
    b = c.one_run(exe, 1, nom, d5b["tli_state"])
    assert a == b
    assert a["mccs"][0]["executed"] > c.MCC_SKIP      # the TLI errors need a first correction
    assert a["entry_reached"] and a["failed"] == []
    assert a["mccs"][0]["t_s"] == 6 * 3600.0          # DC5-04 as amended: MCC-1 at cutoff + 6 h


def test_burn_trace_is_the_flown_burn(chain, tmp_path):
    """SEP-05 (docs/specs/DC4_DRAG_AND_TLI_SEPARATION.md): `tliburn --fly ... --fly-trace` writes the flown burn every
    1 s from the ignition. The traced flight ends where the untraced one does (1 mm, 1 mm/s; it is integrated in pieces),
    the rows start at 0 and end at the burn's length, and the last row's mass is the burn's end mass."""
    import csv
    exe, d5b = chain
    nom = c.nominal(d5b, exe)
    a = c.fly_tli(exe, nom["epoch"], d5b["tli_state"]["r"], d5b["tli_state"]["v"], nom["m0"], nom["w"])
    b = c.fly_tli(exe, nom["epoch"], d5b["tli_state"]["r"], d5b["tli_state"]["v"], nom["m0"], nom["w"], tmp_path / "t.csv")
    rows = [{k: float(x) for k, x in r.items()} for r in csv.DictReader(open(tmp_path / "t.csv", newline=""))]
    assert math.dist(a["end"]["r"], b["end"]["r"]) < 1e-3 and math.dist(a["end"]["v"], b["end"]["v"]) < 1e-3
    assert rows[0]["t_s"] == 0.0 and rows[-1]["t_s"] == pytest.approx(b["t_cutoff"] - b["t_ignition"], abs=1e-6)
    assert all(y["t_s"] > x["t_s"] for x, y in zip(rows, rows[1:])) and max(y["t_s"] - x["t_s"] for x, y in zip(rows, rows[1:])) <= 1.0 + 1e-9
    assert math.dist([rows[-1]["x_m"], rows[-1]["y_m"], rows[-1]["z_m"]], b["end"]["r"]) < 1e-6
    assert rows[-1]["mass_kg"] == pytest.approx(b["m_end"], rel=1e-12)

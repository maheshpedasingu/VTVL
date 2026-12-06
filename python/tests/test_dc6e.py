"""DC-6e: the mission at the refuelled mass (python/vtvl/dc6e_campaign.py). What is new is checked here: the entry's
ballistic coefficient (`guided-state --beta`, flown and predicted), its scaling with the entry mass, and that the
official DC-6c settings are unchanged when it is not set."""
import json
import subprocess

import pytest

from conftest import require_exe
from vtvl import dc6c_descent as d6
from vtvl import dc6e_campaign as e6

# DC-6's error-free 0 deg entry (dc6a_campaign, run 0)
TDB = 854955659.3556403
STATE = [4654642.411740142, 4032077.5559635013, 2067406.2748634282, -8495.375990548575, 5724.708869273943, 4044.395867932079]


def _guided(exe, *extra):
    p = subprocess.run([str(exe), "guided-state", repr(TDB), "--state", *map(repr, STATE), "--target", "28.5", "0",
                        "--bank-rate", "45", *extra], capture_output=True, text=True)
    return p.returncode, p.stdout, p.stderr


def test_beta_option_is_flown_and_reported():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    _, base, _ = _guided(exe)
    _, same, _ = _guided(exe, "--beta", "300")
    _, heavy, _ = _guided(exe, "--beta", "391")
    b, s, h = json.loads(base), json.loads(same), json.loads(heavy)
    assert b["ballistic_coefficient"] == 300.0 and h["ballistic_coefficient"] == 391.0
    assert b["guided"] == s["guided"]                      # 300 is Phase 16's value: identical flight
    assert h["guided"]["duration"] != b["guided"]["duration"]
    # a heavier vehicle decelerates lower in the atmosphere: more heating, less deceleration
    assert h["guided"]["peak_heat_flux"] > b["guided"]["peak_heat_flux"] and h["guided"]["peak_g"] < b["guided"]["peak_g"]
    assert b["settings_changed"] == h["settings_changed"]   # beta is the vehicle's, not a guidance setting
    for bad in ("0", "-5"):
        code, out, err = _guided(exe, "--beta", bad)
        assert code != 0 and not out.startswith("{")


def test_beta_scales_with_mass_only_when_set():
    assert d6.BETA_REF_KG is None and d6.beta_for(85_000.0) is None   # DC-6b to DC-6d: 300 for every mass
    try:
        d6.BETA_REF_KG = e6.BETA_REF_KG
        assert abs(d6.beta_for(e6.BETA_REF_KG) - 300.0) < 1e-12
        assert abs(d6.beta_for(85_738.3043) - 300.0 * 85_738.3043 / 65_701.98261997015) < 1e-9
    finally:
        d6.BETA_REF_KG = None


def test_settle_segment_replays_and_ends_upright_at_rest(tmp_path):
    """DC6-06-A2/A3: with `--settle 30 2 --settle-tol 0.5 0.5 0.2 0.3 1 --settle-tgo-floor 1` (DC-6e's settings) the C++
    descent ends at rest at the gate, upright
    within 1 deg, and its segments (fall, flip, burn, settle) re-flown by the independent Python reference end at the
    same state."""
    import numpy as np
    import pytest
    from test_dc6c import _cpp, _handover, _theta0
    from vtvl import dc6c_descent as d
    from vtvl import descent_ref as ref
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    th = _theta0(exe)
    y0 = _handover(th)
    f = _cpp(exe, y0, 28.5, 0.0, "--fall-only")
    lat, lon = d.offset_to_latlon(28.5, 0.0, *f["flip_start"]["pos"][:2])
    seg = tmp_path / "seg.csv"
    o = _cpp(exe, y0, lat, lon, "--segments", str(seg), "--settle", *map(str, e6.SETTLE), "--settle-tol", *map(str, e6.SETTLE_TOL),
             "--settle-tgo-floor", str(e6.SETTLE_TGO_FLOOR_S))
    assert o["settle_tgo_floor_s"] == e6.SETTLE_TGO_FLOOR_S == 1.0 and o["burn_tgo_floor_s"] == 0.0
    assert o["outcome"] == "gate_reached" and all(g["pass"] for g in o["gate"])
    assert o["settle_feasible"] > 0 and o["settle_propellant"] > 0.0
    assert abs(o["burn_end"]["pos"][2] - (200.0 + 30.0)) <= 5.0 and abs(o["end"]["pos"][2] - 200.0) <= 0.5
    assert np.hypot(*o["end"]["vel"][:2]) <= 0.2 and abs(o["end"]["vel"][2]) <= 0.3
    assert np.degrees(np.arccos(min(1.0, o["axis_end"][2]))) <= 1.0
    segs = ref.read_segments(seg)
    assert {s["phase"] for s in segs} == {"fall", "flip", "burn", "settle"}
    t, y = ref.replay(y0, segs)
    ye = np.array(o["y_end"])
    assert t == pytest.approx(o["end"]["t"], abs=1e-9)
    assert np.linalg.norm(y[:3] - ye[:3]) < 0.05 and np.linalg.norm(y[3:6] - ye[3:6]) < 1e-3
    assert y[6] == pytest.approx(ye[6], abs=0.01)
    # off by default: the official DC-6c/6d drivers do not settle
    assert d.SETTLE is None and d.SETTLE_TOL is None and d.SETTLE_TGO_FLOOR_S == 0.0 and d.BURN_TGO_FLOOR_S == 0.0
    assert not d.SETTLE_TERMINAL_VERTICAL and not d.BURN_TERMINAL_VERTICAL


def test_terminal_vertical_laws_replay_and_end_upright(tmp_path):
    """DC6-06-A4 (DC-6e's laws since 2026-12-05): with `--burn-terminal-vertical --settle-terminal-vertical` the C++
    descent ends at rest at the gate within 0.5 deg of upright; its segments re-flown by the independent Python reference
    end at the same state; the settle's last command points along the local vertical within 0.5 deg (the law's end
    condition: no horizontal acceleration left)."""
    import numpy as np
    import pytest
    from test_dc6c import _cpp, _handover, _theta0
    from vtvl import dc6c_descent as d
    from vtvl import descent_ref as ref
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    assert e6.SETTLE_TERMINAL_VERTICAL and e6.BURN_TERMINAL_VERTICAL
    th = _theta0(exe)
    y0 = _handover(th)
    f = _cpp(exe, y0, 28.5, 0.0, "--fall-only")
    lat, lon = d.offset_to_latlon(28.5, 0.0, *f["flip_start"]["pos"][:2])
    seg = tmp_path / "seg.csv"
    o = _cpp(exe, y0, lat, lon, "--segments", str(seg), "--settle", *map(str, e6.SETTLE), "--settle-tol", *map(str, e6.SETTLE_TOL),
             "--settle-tgo-floor", str(e6.SETTLE_TGO_FLOOR_S), "--burn-terminal-vertical", "--settle-terminal-vertical")
    assert o["burn_terminal_vertical"] and o["settle_terminal_vertical"]
    assert o["outcome"] == "gate_reached" and all(g["pass"] for g in o["gate"])
    assert np.hypot(*o["end"]["vel"][:2]) <= 0.2 and abs(o["end"]["vel"][2]) <= 0.3
    assert np.degrees(np.arccos(min(1.0, o["axis_end"][2]))) <= 0.5
    segs = ref.read_segments(seg)
    t, y = ref.replay(y0, segs)
    ye = np.array(o["y_end"])
    assert t == pytest.approx(o["end"]["t"], abs=1e-9)
    assert np.linalg.norm(y[:3] - ye[:3]) < 0.05 and np.linalg.norm(y[3:6] - ye[3:6]) < 1e-3
    up = ye[:3] / np.linalg.norm(ye[:3])
    last = [s for s in segs if s["phase"] == "settle"][-1]
    assert np.degrees(np.arccos(min(1.0, float(np.dot(np.asarray(last["b"]) / np.linalg.norm(last["b"]), up))))) <= 0.5


def test_first_correction_keeps_dc5c_target():
    """DC6-03-A2: DC-6e's returns aim at the tower from the second correction on (the first keeps DC-5c's target)."""
    import inspect
    assert e6.SITE_FROM == 1
    assert "SITE_FROM, True)" in inspect.getsource(e6.returns)


@pytest.mark.full
def test_late_branch_of_the_first_correction():
    """DC6-03-A2's reason, re-measured: run 8 at 0 deg (a +0.058 % TLI over-burn). Aimed at the tower (cross-track,
    the nominal perilune) the first correction costs about 156 m/s and arrives hours late; on DC-5c's target it costs
    under 20 m/s and arrives within half an hour of the error-free run."""
    from pathlib import Path
    import numpy as np
    from vtvl import dc5c_campaign as c
    from vtvl import dc6a_campaign as a6
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    dc4c = Path(__import__("os").environ.get("VTVL_DC4C_DIR", "/tmp/dc4c"))
    if not (dc4c / "dc4c_campaign.json").exists():
        pytest.skip("needs DC-4c's plan (python -m vtvl.dc4c_campaign ...; VTVL_DC4C_DIR)")
    p = e6.plan(dc4c, 0.0)
    d5b, site = a6.nominal_for(exe, {**p["row"], "lon": 0.0}, p["m0"])
    nom = c.nominal(d5b, exe)
    e = c.draws(8, c.SEED)
    f = c.fly_tli(exe, nom["epoch"], d5b["tli_state"]["r"], d5b["tli_state"]["v"], nom["m0"], c.executed(nom["w"], e["tli_mag"], e["tli_point"]))
    t0 = f["tli_tdb_s"] + f["t_cutoff"]
    r, v = c.coast(exe, f["end"]["r"], f["end"]["v"], t0, nom["t_mcc"][0])
    er = [float(x) for x in np.asarray(r) + e["nav"][0, :3]]
    ev = [float(x) for x in np.asarray(v) + e["nav"][0, 3:]]
    t = t0 + nom["t_mcc"][0]
    site_dv = np.linalg.norm(c.solve(exe, t, er, ev, True, nom["aims"][0], site, True, nom["perilune_m"])["dv"])
    dc5c_dv = np.linalg.norm(c.solve(exe, t, er, ev, True, nom["aims"][0])["dv"])
    assert site_dv > 100.0 and dc5c_dv < 20.0, (site_dv, dc5c_dv)

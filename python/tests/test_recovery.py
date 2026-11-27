"""Phase 19: booster return, 3-DoF (decisions H1, H2, S-08, P19-01 to P19-10).

- The scenario file: every key required, unknown keys refused, ranges checked.
- Frames and the Earth's rotation (Python, independent of the C++).
- Engines: thrust from the liftoff-rated thrust, the landing thrust-to-weight computed.
- The predictor (L4: a short drop) and the gate criteria.
- C++/Python cross-checks: the C++ segments replayed with the Python dynamics, the gate criteria
  re-evaluated from the replayed state, invalid input.
- FULL: the mission-scale return from the ascent's separation state, reported honestly, and its
  replay; the sweeps.
A missing or stale vtvl_orbit FAILS these tests (conftest.require_exe).
Reaching the approach gate is NOT tower capture; all geometry is hypothetical (S-08).
"""
from __future__ import annotations

import copy
import math
import subprocess
import tomllib

import numpy as np
import pytest

from conftest import require_exe
from vtvl import recovery as rc
from vtvl import recovery_sweeps as sw


@pytest.fixture(scope="module")
def exe():
    return require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")


@pytest.fixture(scope="module")
def site():
    return rc.site_from_file()


@pytest.fixture(scope="module")
def tol():
    return rc.tolerance_from_file()


@pytest.fixture(scope="module")
def booster():
    return rc.booster_from_files()


# --- Scenario file -----------------------------------------------------------------------------

def _write(tmp_path, d):
    lines = []
    for table, keys in d.items():
        lines.append(f"[{table}]")
        lines += [f"{k} = {v!r}" for k, v in keys.items()]
    p = tmp_path / "r.toml"
    p.write_text("\n".join(lines) + "\n")
    return p


def test_config_every_key_required_and_checked(tmp_path):
    base = tomllib.loads(rc.RECOVERY_FILE.read_text())
    rc.load_config(_write(tmp_path, base))
    d = copy.deepcopy(base)
    del d["gate"]["horizontal_speed_mps"]
    with pytest.raises(rc.RecoveryConfigError, match="missing key gate.horizontal_speed_mps"):
        rc.load_config(_write(tmp_path, d))
    d = copy.deepcopy(base)
    d["site"]["tower_height_m"] = 1.0
    with pytest.raises(rc.RecoveryConfigError, match="unknown key"):
        rc.load_config(_write(tmp_path, d))
    d = copy.deepcopy(base)
    d["engines"]["landing_fraction"] = 0.0
    with pytest.raises(rc.RecoveryConfigError, match="landing_fraction"):
        rc.load_config(_write(tmp_path, d))
    d = copy.deepcopy(base)
    d["site"]["gate_height_m"] = 50.0
    with pytest.raises(rc.RecoveryConfigError, match="above"):
        rc.load_config(_write(tmp_path, d))


def test_config_holds_the_approved_values():
    c = rc.load_config()
    assert (c["engines"]["boostback_fraction"], c["engines"]["landing_fraction"]) == (0.30, 0.10)  # P19-13 superseded 0.03
    assert (c["engines"]["throttle_min"], c["engines"]["turn_rate_deg_s"]) == (0.40, 10.0)
    s = c["site"]
    assert (s["tower_e_m"], s["tower_n_m"], s["catch_height_m"], s["gate_height_m"]) == (0.0, 500.0, 100.0, 200.0)
    assert (s["zone_e_m"], s["zone_n_m"], s["zone_radius_m"], s["keepout_radius_m"]) == (5000.0, 0.0, 1000.0, 2000.0)
    g = c["gate"]
    assert (g["horizontal_position_m"], g["vertical_position_m"], g["horizontal_speed_mps"], g["vertical_speed_mps"]) == \
        (5.0, 5.0, 2.0, 5.0)
    assert (c["aero"]["cd"], c["limits"]["q_limit_pa"], c["limits"]["heat_limit_w_m2"]) == (1.0, 60e3, 1e6)


# --- Frames ------------------------------------------------------------------------------------

def test_frames_where_the_site_says(site):
    f = rc.make_frames(site)
    lat, lon, h = rc.geodetic(f.pad)
    assert math.degrees(lat) == pytest.approx(28.5, abs=1e-12) and abs(lon) < 1e-15 and abs(h) < 1e-6
    tower = rc.pad_enu(f, f.tower)
    assert tower[0] == pytest.approx(0.0, abs=1e-6) and tower[1] == pytest.approx(500.0, abs=1e-3)
    assert rc.height(f.gate) == pytest.approx(200.0, abs=1e-6)
    assert np.linalg.norm(f.gate - f.tower) == pytest.approx(200.0, abs=1e-6)
    zone = rc.pad_enu(f, f.zone)
    assert zone[0] == pytest.approx(5000.0, abs=1e-2) and zone[1] == pytest.approx(0.0, abs=1e-2)
    for a, b, c in ((f.e, f.n, f.u), (f.te, f.tn, f.tu)):
        assert np.allclose(np.cross(a, b), c, atol=1e-14)


def test_earth_rotation(site):
    r = np.array([6.0e6, 1.0e6, 2.0e6])
    day = 2 * math.pi / rc.OMEGA_EARTH
    assert np.allclose(rc.eci_to_ecef(r, day), r, atol=1e-6)
    assert np.allclose(rc.ecef_to_eci(rc.eci_to_ecef(r, 1234.5), 1234.5), r, atol=1e-8)
    # At rest on the Earth at any time: zero ground velocity.
    f = rc.make_frames(site)
    for t in (0.0, 600.0):
        y = rc.state_above(f.pad, 0.0, 0.0, 0.0, 0.0, 1.0, t=t)
        assert np.linalg.norm(rc.ground_velocity_ecef(y, t)) < 1e-9
        assert np.allclose(rc.eci_to_ecef(y[:3], t), f.pad, atol=1e-6)


# --- Engines -----------------------------------------------------------------------------------

def test_thrust_and_landing_thrust_to_weight_are_computed(booster):
    from vtvl import ascent
    veh = ascent.vehicle_from_file()
    assert booster.liftoff_rated_thrust == pytest.approx(veh.booster_tw * veh.liftoff_mass * rc.G0, rel=1e-15)
    assert booster.mdot(0.3) * rc.G0 * booster.isp_sl == pytest.approx(0.3 * booster.liftoff_rated_thrust, rel=1e-12)
    g = rc.MU / rc.R_EARTH**2
    tw = 0.03 * booster.liftoff_rated_thrust / (booster.dry * g)
    assert 0.85 < tw < 0.95  # S-08 finding: the approved landing thrust cannot hover the dry booster
    # Throttle law: the floor and the 4 g cap.
    m = booster.dry
    f_av = booster.mdot(0.03) * rc.G0 * booster.isp_sl
    assert rc.thrust(booster, 0.03, 0.0, m, 101325.0) == pytest.approx(0.4 * f_av)
    assert rc.thrust(booster, 0.30, math.inf, 1e5, 0.0) == pytest.approx(4 * rc.G0 * 1e5)


# --- Predictor and gate ------------------------------------------------------------------------

def test_predictor_short_drop(booster, site):
    b = rc.replace(booster, cd=0.0)
    f = rc.make_frames(site)
    y = rc.state_above(f.pad, 1000.0, 0.0, 0.0, 0.0, 2e5)
    imp = rc.predict_impact(b, site, 0.0, y)
    assert imp.found
    assert imp.t == pytest.approx(math.sqrt(2000.0 / 9.7914), rel=1e-3)
    assert math.hypot(imp.pad_e, imp.pad_n) < 1.0
    assert imp.tower_distance == pytest.approx(500.0, abs=1.0)


def test_gate_criteria_at_the_gate(site, tol):
    f = rc.make_frames(site)
    y = rc.state_above(f.tower, site.gate_height, 0.0, 0.0, 0.0, 1.0)
    rows = rc.gate_checks(site, tol, 0.0, y)
    assert [r["pass"] for r in rows] == [True] * 4
    assert all(abs(r["value"]) < 1e-6 for r in rows)
    y = rc.state_above(f.tower, site.gate_height + 6.0, 0.0, 0.0, -5.5, 1.0)
    rows = {r["name"]: r for r in rc.gate_checks(site, tol, 0.0, y)}
    assert not rows["vertical position error [m]"]["pass"]
    assert rows["vertical position error [m]"]["margin"] == pytest.approx(-1.0, abs=1e-6)
    assert not rows["vertical speed [m/s]"]["pass"]


# --- C++/Python cross-checks -------------------------------------------------------------------

def _replayed(exe, tmp_path, b, site, tol, t0, y0, **kw):
    cmd = tmp_path / "cmd.csv"
    out = rc.run_cpp(exe, b, site, tol, t0, y0, commands=cmd, **kw)
    t, y = rc.replay(b, t0, y0, rc.read_commands(cmd))
    return out, t, y


def test_landing_reaches_the_gate_and_replays(exe, tmp_path, booster, site, tol):
    b = booster  # the approved 10 % (P19-13); the state is hypothetical
    assert b.landing_fraction == 0.10
    y0 = rc.descent_test_state(site, b)
    out, t, y = _replayed(exe, tmp_path, b, site, tol, 0.0, y0, start_phase="descent")
    assert out["outcome"] == "GATE_REACHED" and out["exit_code"] == 0
    assert out["labels"]["gate"].startswith("approach gate only - NOT tower capture")
    assert t == out["t_end"]
    assert np.linalg.norm(y[:3] - out["y_end"][:3]) < 1e-4
    assert np.linalg.norm(y[3:6] - out["y_end"][3:6]) < 1e-6
    assert abs(y[6] - out["y_end"][6]) < 1e-4
    py = rc.gate_checks(site, tol, t, y)
    for c, p in zip(out["gate"], py):
        assert c["name"] == p["name"] and c["pass"] == p["pass"] and c["pass"]
        assert c["value"] == pytest.approx(p["value"], abs=1e-4)
        assert c["margin"] > 0
    assert out["propellant"]["used_kg"] == pytest.approx(out["burns"][0]["propellant_kg"], abs=1e-6)


@pytest.mark.parametrize("config", [rc.RECOVERY_FILE, rc.DOWNRANGE_FILE])
def test_output_reports_the_effective_solver_settings(exe, booster, site, tol, config):
    """E4-A1-G1: every run reports the solver settings it used, equal to what it was given."""
    numerics = tomllib.loads(config.read_text())["numerics"]
    y0 = rc.descent_test_state(site, booster)
    for overrides in (None, {("numerics", "rtol"): 1e-10, ("numerics", "atol"): 1e-7}):
        out = rc.run_cpp(exe, booster, site, tol, 0.0, y0, config=config, start_phase="descent",
                         overrides=overrides)
        want = dict(numerics, **{k: v for (_, k), v in (overrides or {}).items()})
        n = out["numerical"]
        assert n["integrator"] == "DOP853"
        assert n["rtol"] == want["rtol"] and n["atol"] == want["atol"]
        assert n["max_steps_per_second"] == want["max_steps_per_second"]
        assert n["event_location"] == "bisection on re-integration"
        assert n["event_location_tolerance_s"] == 1e-9  # MATHEMATICAL_MODEL 38; E4-A1


def test_three_percent_landing_thrust_aborts_and_replays(exe, tmp_path, booster, site, tol):
    b = rc.replace(booster, landing_fraction=0.03)  # the former S-08 value (superseded by P19-13)
    y0 = rc.descent_test_state(site, b)
    out, t, y = _replayed(exe, tmp_path, b, site, tol, 0.0, y0, start_phase="descent")
    assert out["outcome"] in ("ABORT_IN_ZONE", "ABORT_FAILED") and out["exit_code"] == 1
    assert out["abort"]["aborted"]
    assert out["predicted"]["outcome"] == "GATE_MISSED"
    assert "thrust / weight" in out["predicted"]["reason"]
    assert out["thrust"]["landing_tw_at_dry_mass_sl"] < 1.0
    assert np.linalg.norm(y[:3] - out["y_end"][:3]) < 1e-4
    assert abs(rc.height(y[:3])) < 1e-3  # replayed to the ground
    f = rc.make_frames(site)
    assert rc.zone_distance(f, rc.eci_to_ecef(y[:3], t)) == pytest.approx(out["impact"]["zone_distance"], abs=1e-2)


def test_invalid_input(exe, booster, site, tol):
    args = rc.cpp_args(booster, site, tol, 0.0, rc.descent_test_state(site, booster))
    i = args.index("--gate-tol")
    r = subprocess.run([str(exe), *args[:i], *args[i + 5:]], capture_output=True, text=True)
    assert r.returncode == 1 and '"INVALID_INPUT"' in r.stdout and "--gate-tol" in r.stdout
    bad = list(args)
    bad[bad.index("--fractions") + 2] = "0"
    r = subprocess.run([str(exe), *bad], capture_output=True, text=True)
    assert r.returncode == 1 and '"INVALID_INPUT"' in r.stdout


# --- FULL: the mission-scale return and the sweeps --------------------------------------------

@pytest.fixture(scope="module")
def separation(exe):
    return rc.separation_state(exe)


@pytest.mark.full
def test_full_mission_return_is_reported_honestly(exe, tmp_path, booster, site, tol, separation):
    t0, y0 = separation
    out, t, y = _replayed(exe, tmp_path, booster, site, tol, t0, y0)
    # Not fabricated: with the 99.3 t reserve the boostback runs dry; the phase gate at separation
    # (P19-01) predicts it and aborts; the zone is out of reach too.
    assert out["outcome"] != "GATE_REACHED"
    assert out["abort"]["aborted"] and out["abort"]["phase"] == "flip"
    assert out["predicted"]["outcome"] == "PROPELLANT_DEPLETED"
    assert out["propellant"]["start_kg"] == pytest.approx(y0[6] - booster.dry, abs=1e-6)
    assert out["propellant"]["left_kg"] == pytest.approx(0.0, abs=1e-3)
    assert out["outcome"] == "ABORT_FAILED"
    assert out["impact"]["zone_distance"] > 100e3
    assert np.linalg.norm(y[:3] - out["y_end"][:3]) < 1e-2


@pytest.mark.full
def test_full_boostback_prediction_agrees(exe, tmp_path, booster, site, tol, separation):
    t0, y0 = separation
    out = rc.run_cpp(exe, booster, site, tol, t0, y0, commands=tmp_path / "c.csv", no_abort=True)
    assert out["labels"]["analysis_only"]
    burn = out["burns"][0]
    cmds = [c for c in rc.read_commands(tmp_path / "c.csv") if c["t_end"] <= burn["t_end"] + 1e-9]
    t, y = rc.replay(booster, t0, y0, cmds)
    assert t == pytest.approx(burn["t_end"], abs=1e-9)
    imp = rc.predict_impact(booster, site, t, y)
    bp = out["boostback_prediction"]
    assert imp.found and bp["found"]
    assert imp.pad_e == pytest.approx(bp["pad_e"], abs=1.0) and imp.pad_n == pytest.approx(bp["pad_n"], abs=1.0)
    assert imp.peak_q == pytest.approx(bp["peak_q"], rel=1e-2)


@pytest.mark.full
def test_full_descent_sweeps(exe):
    rows = [sw.run_descent(exe, c) for c in sw.descent_cases()]
    by = {}
    for r in rows:
        by.setdefault(r["study"], []).append(r)
    land = {r["value"]: r for r in by["landing_fraction"]}
    assert land[0.03]["outcome"] != "GATE_REACHED"      # the former S-08 value: cannot hover
    assert land[0.10]["outcome"] == "GATE_REACHED"
    # Every GATE_REACHED has every margin positive; nothing else is called a success.
    for r in rows:
        if r["outcome"] == "GATE_REACHED":
            assert all(m > 0 for _, m in r["gate"].values())
    # The tower position only moves the geometry (the test state is placed relative to it).
    towers = by["tower_e_n (landing 0.10)"]
    assert len({r["outcome"] for r in towers}) == 1


@pytest.mark.full
def test_full_zone_sweep(exe):
    rows = [sw.run_zone(exe, c) for c in sw.zone_cases()]
    for r in rows:
        assert r["aborted"]
        if r["outcome"] == "ABORT_IN_ZONE":
            assert r["impact_zone_distance"] <= r["value"][2]
            assert r["abort_min_tower_distance"] >= 2000.0
    assert rows[0]["outcome"] == "ABORT_IN_ZONE"
    assert any(r["outcome"] == "ABORT_FAILED" for r in rows)

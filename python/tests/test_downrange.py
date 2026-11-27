"""Phase 20: downrange booster recovery, 3-DoF (P20-01 to P20-05). HYPOTHETICAL, UNRESOLVED.

- Scenario and dispersion files: every key required and checked.
- Dispersion sampling: reproducible for a seed, bounded and positive, zero dispersion = nominal,
  the wind convention.
- The downrange site (Python, independent): the natural impact lands on itself.
- C++/Python cross-checks: the C++ site against the Python site; a flight in a dispersed
  atmosphere (wind, density) replayed by the Python dynamics.
- FULL: the mission-scale downrange flight (the entry never uses the landing reserve; reported
  infeasible, not successful); a 3-case dispersion smoke run with every case recorded.
The natural impact is a simulation target, not a real-world landing site.
"""
from __future__ import annotations

import copy
import math
import tomllib

import numpy as np
import pytest

from conftest import require_exe
from vtvl import recovery as rc
from vtvl import recovery_dispersions as rd

CFG = rc.DOWNRANGE_FILE


@pytest.fixture(scope="module")
def exe():
    return require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")


@pytest.fixture(scope="module")
def parts():
    return rc.booster_from_files(CFG), rc.site_from_file(CFG), rc.tolerance_from_file(CFG)


def synthetic(b, site, ve=800.0, vu=-400.0, prop=30000.0):
    f = rc.make_frames(site)
    return rc.state_above(f.pad + 100e3 * f.e, 70e3, 0.0, ve, vu, b.dry + prop)


# --- Files -------------------------------------------------------------------------------------

def test_downrange_scenario_holds_the_approved_values():
    c = rc.load_config(CFG)
    assert c["downrange"]["uprange_m"] == 5000.0 and c["downrange"]["burned_site"] == 1  # P21-01
    assert (c["entry_steering"]["tilt_max_deg"], c["entry_steering"]["miss_tolerance_m"],
            c["entry_steering"]["reserve_update_s"]) == (15.0, 50.0, 1.0)
    assert (c["site"]["zone_radius_m"], c["site"]["keepout_radius_m"]) == (1000.0, 2000.0)
    assert (c["site"]["catch_height_m"], c["site"]["gate_height_m"]) == (100.0, 200.0)
    assert c["environment"]["density_scale"] == 1.0 and c["environment"]["wind_east_mps"] == 0.0
    # The launch-site file keeps the P19-02 burn and launch-site mode.
    r = rc.load_config(rc.RECOVERY_FILE)
    assert r["entry_steering"]["tilt_max_deg"] == 0.0 and r["downrange"]["uprange_m"] == 0.0


def test_dispersion_file_is_checked(tmp_path):
    d = rd.load()
    assert d["sampling"]["cases"] == 100 and d["separation"]["position_sigma_m"] == 100.0
    assert d["atmosphere"]["wind_speed_mps"] == 10.0 and d["atmosphere"]["wind_ceiling_m"] == 20000.0
    bad = copy.deepcopy(tomllib.loads(rc.DISPERSION_FILE.read_text()))
    bad["atmosphere"]["density_sigma_rel"] = 0.5
    p = tmp_path / "d.toml"
    p.write_text("\n".join(f"[{t}]\n" + "\n".join(f"{k} = {v!r}" for k, v in kv.items()) for t, kv in bad.items()))
    with pytest.raises(ValueError, match="density_sigma_rel"):
        rd.load(p)


# --- Sampling ----------------------------------------------------------------------------------

def test_sampling_is_reproducible_bounded_and_positive():
    cfg = rd.load()
    a, b = rd.sample(cfg), rd.sample(cfg)
    assert a == b and len(a) == 100
    other = copy.deepcopy(cfg)
    other["sampling"]["seed"] += 1
    assert rd.sample(other) != a
    clip = cfg["sampling"]["clip_sigma"]
    for c in a:
        assert 0 < c.density_scale and abs(c.density_scale - 1) <= 0.10 * clip + 1e-15
        assert 0 < c.cd_scale and abs(c.cd_scale - 1) <= 0.10 * clip + 1e-15
        assert math.hypot(c.wind_east, c.wind_north) == pytest.approx(10.0, rel=1e-12)
        assert 0 <= c.wind_from_deg < 360
    # The moderate set is not degenerate.
    assert np.std([c.d_position[0] for c in a]) == pytest.approx(100.0, rel=0.3)


def test_zero_dispersion_is_the_nominal_case():
    cfg = rd.load()
    z = copy.deepcopy(cfg)
    for t, k in (("separation", "position_sigma_m"), ("separation", "velocity_sigma_mps"),
                 ("atmosphere", "density_sigma_rel"), ("atmosphere", "cd_sigma_rel"), ("atmosphere", "wind_speed_mps")):
        z[t][k] = 0.0
    for c in rd.sample(z, 5):
        assert c.d_position == (0.0, 0.0, 0.0) and c.d_velocity == (0.0, 0.0, 0.0)
        assert c.density_scale == 1.0 and c.cd_scale == 1.0 and c.wind_east == 0.0 and c.wind_north == 0.0


def test_wind_from_convention():
    cfg = copy.deepcopy(rd.load())
    rng_cases = rd.sample(cfg, 50)
    for c in rng_cases:
        # FROM azimuth: a wind from the north (0 deg) moves the air south.
        assert c.wind_east == pytest.approx(-10 * math.sin(math.radians(c.wind_from_deg)))
        assert c.wind_north == pytest.approx(-10 * math.cos(math.radians(c.wind_from_deg)))


# --- The site and the environment (Python) ----------------------------------------------------

def test_site_is_the_natural_impact(parts):
    b, base, _ = parts
    y = synthetic(b, base)
    d = rc.downrange_site(b, base, 5000.0, 0.0, y)
    imp = rc.predict_impact(b, d.site, 0.0, y)
    assert imp.found and imp.tower_distance < 1e-2
    assert math.hypot(d.site.zone_e, d.site.zone_n) == pytest.approx(5000.0)
    assert d.site.zone_e < -4900  # uprange of an eastward track
    assert imp.zone_distance == pytest.approx(5000.0, abs=1.0)


def test_wind_carries_the_fall(parts):
    b, base, _ = parts
    f = rc.make_frames(base)
    y = rc.state_above(f.pad, 3000.0, 0.0, 0.0, 0.0, b.dry)
    calm = rc.predict_impact(b, base, 0.0, y)
    windy = rc.predict_impact(b, base, 0.0, y, env=rc.Environment(wind_east=10.0))
    assert 50 < windy.pad_e - calm.pad_e < 10 * windy.t


# --- C++/Python cross-checks -------------------------------------------------------------------

def test_cpp_site_matches_python(exe, parts):
    # The P20-01 natural-impact definition (kept as the comparison baseline), against the Python site.
    b, base, tol = parts
    y = synthetic(b, base)
    out = rc.run_cpp(exe, b, base, tol, 0.0, y, config=CFG, start_phase="descent", no_abort=True,
                     overrides={("downrange", "burned_site"): 0})
    d = out["downrange"]
    py = rc.downrange_site(b, base, 5000.0, 0.0, y)
    assert d["label"].startswith("HYPOTHETICAL")
    assert d["site_lat_deg"] == pytest.approx(py.site.site_lat_deg, abs=1e-7)
    assert d["site_lon_deg"] == pytest.approx(py.site.site_lon_deg, abs=1e-7)
    assert d["zone_site_e"] == pytest.approx(py.site.zone_e, abs=1e-3)
    assert d["zone_site_n"] == pytest.approx(py.site.zone_n, abs=1e-3)
    assert d["track_azimuth_deg"] == pytest.approx(py.track_azimuth_deg, abs=1e-6)


def test_burned_site_is_where_the_replayed_burn_falls(exe, parts, tmp_path):
    # P21-01: the C++ nominal burned flight replayed with the Python dynamics, then the Python
    # predictor: it falls on the C++ site.
    b, base, tol = parts
    y = synthetic(b, base, prop=60000.0)
    site, dr = rc.cpp_site(exe, b, base, tol, 0.0, y, config=CFG, commands=tmp_path / "c.csv")
    assert dr["definition"].startswith("P21-01") and "NOT a validated safe landing location" in dr["definition"]
    bs = dr["burned"]
    assert bs["entry_status"] in ("COMPLETE", "DEPLETED", "NOT_NEEDED", "INFEASIBLE", "GROUND")
    assert bs["limits_met"] == (bs["entry_status"] in ("COMPLETE", "NOT_NEEDED"))
    assert bs["from_natural_m"] > 0
    cmds = rc.read_commands(tmp_path / "c.csv")
    assert rc.check_burned_site(b, site, 0.0, y, cmds) < 0.1


def test_dispersed_atmosphere_replays(exe, tmp_path):
    # The Phase 19 synthetic descent with wind and denser air: the C++ segments flown again here.
    b = rc.booster_from_files()
    site, tol = rc.site_from_file(), rc.tolerance_from_file()
    env = rc.Environment(1.1, 6.0, -8.0, 20000.0)
    y0 = rc.descent_test_state(site, b)
    cmd = tmp_path / "c.csv"
    out = rc.run_cpp(exe, b, site, tol, 0.0, y0, start_phase="descent", commands=cmd, env=env)
    assert out["environment"] == {"density_scale": 1.1, "wind_east": 6.0, "wind_north": -8.0, "wind_ceiling": 20000.0}
    t, y = rc.replay(b, 0.0, y0, rc.read_commands(cmd), env=env)
    assert np.linalg.norm(y[:3] - out["y_end"][:3]) < 1e-4
    assert np.linalg.norm(y[3:6] - out["y_end"][3:6]) < 1e-6
    # And the wind changed the flight (the replay with calm air does not reproduce it).
    _, y_calm = rc.replay(b, 0.0, y0, rc.read_commands(cmd))
    assert np.linalg.norm(y_calm[:3] - out["y_end"][:3]) > 1.0


# --- FULL --------------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def separation(exe):
    return rc.separation_state(exe)


@pytest.mark.full
def test_full_nominal_downrange_never_uses_the_landing_reserve(exe, parts, separation):
    b, base, tol = parts
    t0, y0 = separation
    out = rc.run_cpp(exe, b, base, tol, t0, y0, config=CFG, no_abort=True)
    d = out["downrange"]
    bs = d["burned"]
    # Regression references only (not stored coordinates): the natural impact about 874 km E, 38 km N;
    # the P21-01 burned site about 844 km E, 37 km N (30.6 km uprange); the nominal burn runs dry.
    assert bs["natural_pad_e"] == pytest.approx(874e3, abs=2e3) and bs["natural_pad_n"] == pytest.approx(37.6e3, abs=2e3)
    assert d["site_pad_e"] == pytest.approx(844e3, abs=3e3) and bs["from_natural_m"] == pytest.approx(30.6e3, abs=2e3)
    assert bs["entry_status"] == "DEPLETED" and not bs["limits_met"]
    py = rc.downrange_site(b, base, 5000.0, t0, y0)
    assert bs["natural_pad_e"] == pytest.approx(py.pad_e, abs=1.0)
    e = out["entry"]
    assert out["outcome"] != "GATE_REACHED"
    assert e["status"] == "INFEASIBLE" and "landing reserve" in e["reason"]
    assert e["landing_feasible_end"] and e["reserve_end_kg"] > 0
    assert out["propellant"]["left_kg"] == pytest.approx(e["reserve_end_kg"], abs=1.0)  # stopped AT the reserve
    assert e["max_tilt_cmd_deg"] <= 15.0 + 1e-9
    assert e["peak_q_end"] > 60e3 or e["miss_end"] > 50.0  # an objective unmet: why it is infeasible


@pytest.mark.full
def test_full_dispersion_smoke_records_every_case(exe, separation):
    t0, y0 = separation
    cfg = rd.load()
    site, _ = rd.nominal_site(exe, t0, y0)
    cases = rd.sample(cfg, 3)
    rows = [rd.fly_case(exe, site, t0, y0, c, cfg["atmosphere"]["wind_ceiling_m"]) for c in cases]
    s = rd.summarise(rows)
    assert s["cases"] == 3 and sum(s["outcomes"].values()) == 3
    assert s["gate_reached"] + sum(v for k, v in s["outcomes"].items() if k != "GATE_REACHED") == 3
    for r, c in zip(rows, cases):
        assert r["case"]["index"] == c.index and r["outcome"]

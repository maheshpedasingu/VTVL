"""Phase 12: the orbital module against SciPy and textbook formulas (ORB-V10)."""
from __future__ import annotations

import math

import numpy as np
import pytest

from vtvl import orbit
from conftest import require_exe

LEO = orbit.Elements(orbit.R_EARTH + 400e3, 0.0005, math.radians(51.6), 0.3, 0.2, 0.0)
GTO = orbit.Elements(24_396e3, 0.7306, math.radians(28.5), 1.0, 3.0, 0.5)
HYP = orbit.Elements(-30_000e3, 1.4, math.radians(10), 2.0, 1.0, -1.0)


@pytest.fixture(scope="module")
def orbit_exe():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    return exe


def test_python_kepler_matches_numerical_two_body():
    for el, dt in [(LEO, 5 * 5553.6), (GTO, 37_800.0), (HYP, 40_000.0)]:
        r, v = orbit.elements_to_state(el)
        rk, vk = orbit.kepler(r, v, dt)
        num = orbit.propagate(r, v, 0.0, [dt], j2=False)[0]
        assert np.linalg.norm(num["r"] - rk) < 0.5
        assert np.linalg.norm(num["v"] - vk) < 5e-4


def test_cpp_matches_scipy_dop853_step_for_step(orbit_exe):
    # Same equations, same tolerances, same step control: the same number of function
    # evaluations, and agreement far inside the integration tolerance.
    for el in (LEO, GTO):
        r, v = orbit.elements_to_state(el)
        times = [1000.0, 20_000.0, 86_400.0]
        for model, j2 in (("pointmass", False), ("j2", True)):
            cpp = orbit.run_cpp(orbit_exe, "propagate", model, 1e-12, 1e-9, *r, *v, 0.0, *times)
            assert cpp["ok"]
            py = orbit.propagate(r, v, 0.0, times, j2=j2)
            for c, p in zip(cpp["samples"], py):
                assert c["t"] == p["t"]
                # One DOP853 step is 12 evaluations. A step whose error estimate sits within
                # round-off of the acceptance limit can go either way, so allow one step.
                assert abs(c["evaluations"] - p["evaluations"]) <= 12
                assert np.linalg.norm(np.array(c["r"]) - p["r"]) < 1e-3
                assert np.linalg.norm(np.array(c["v"]) - p["v"]) < 1e-6


def test_cpp_kepler_matches_python_kepler(orbit_exe):
    # Two different methods: universal variable (C++) and eccentric/hyperbolic anomaly (Python).
    for el, dt in [(LEO, 3000.0), (GTO, 50_000.0), (HYP, 20_000.0), (GTO, -12_345.0)]:
        r, v = orbit.elements_to_state(el)
        cpp = orbit.run_cpp(orbit_exe, "kepler", *r, *v, dt)
        rk, vk = orbit.kepler(r, v, dt)
        assert np.linalg.norm(np.array(cpp["r"]) - rk) < 1e-4
        assert np.linalg.norm(np.array(cpp["v"]) - vk) < 1e-7


def test_cpp_elements_match_python(orbit_exe):
    for el in (LEO, GTO, HYP):
        r, v = orbit.elements_to_state(el)
        cpp = orbit.run_cpp(orbit_exe, "elements", *r, *v)
        py = orbit.state_to_elements(r, v)
        assert cpp["a"] == pytest.approx(py.a, rel=1e-12)
        assert cpp["e"] == pytest.approx(py.e, abs=1e-12)
        for k in ("i", "raan", "argp"):
            d = (cpp[k] - getattr(py, k) + math.pi) % (2 * math.pi) - math.pi
            assert abs(d) < 1e-10, k


def test_j2_secular_rates_known_values():
    # Sun-synchronous: 700 km at 98.19 deg drifts eastward about 360 deg per year.
    dr, _ = orbit.j2_secular_rates(orbit.R_EARTH + 700e3, 0.0, math.radians(98.19))
    assert math.degrees(dr) * 86400 * 365.2422 == pytest.approx(360.0, rel=5e-3)
    # Critical inclination 63.43 deg: no apsidal rotation.
    _, dw = orbit.j2_secular_rates(orbit.R_EARTH + 700e3, 0.01, math.acos(math.sqrt(1 / 5)))
    assert abs(dw) < 1e-15


def test_cpp_rejects_bad_arguments(orbit_exe):
    import subprocess
    done = subprocess.run([str(orbit_exe), "propagate", "j3"], capture_output=True, text=True)
    assert done.returncode == 2
    done = subprocess.run([str(orbit_exe), "kepler", "1", "2", "x", "4", "5", "6", "7"],
                          capture_output=True, text=True)
    assert done.returncode == 1 and "not a number" in done.stderr


# --- Phase 12b (F10: Python references for the transfer and three-body routines) ----------

def test_cpp_hohmann_matches_vis_viva(orbit_exe):
    for r1, r2 in [(orbit.R_EARTH + 400e3, 42_164e3), (42_164e3, orbit.R_EARTH + 300e3)]:
        cpp = orbit.run_cpp(orbit_exe, "hohmann", r1, r2)
        dv1, dv2, t = orbit.hohmann(r1, r2)
        assert cpp["dv1"] == pytest.approx(dv1, rel=1e-12)
        assert cpp["dv2"] == pytest.approx(dv2, rel=1e-12)
        assert cpp["time_s"] == pytest.approx(t, rel=1e-14)


def test_cpp_lambert_matches_shooting(orbit_exe):
    # The C++ universal-variable bisection against Python shooting through the numerical
    # two-body arc, started 3 % (and 50 m/s out of plane) away from the C++ answer (shooting has a
    # narrow basin: from 10 % the 120 deg case nears escape speed and fsolve stalls).
    r1 = np.array([orbit.R_EARTH + 400e3, 0.0, 0.0])
    for ang, tof, z in [(120.0, 5 * 3600.0, 0.05), (60.0, 1500.0, 0.0), (250.0, 9000.0, -0.1)]:
        a = math.radians(ang)
        r2 = 20_000e3 * np.array([math.cos(a), math.sin(a), z])
        cpp = orbit.run_cpp(orbit_exe, "lambert", *r1, *r2, tof)
        guess = 1.03 * np.array(cpp["v1"]) + np.array([0.0, 0.0, 50.0])
        v1, v2 = orbit.lambert_shoot(r1, r2, tof, guess)
        # Shooting accepts any arc that arrives, including one going the other way round, so the
        # requested sense of motion (prograde: +z angular momentum) is checked separately.
        assert np.cross(r1, cpp["v1"])[2] > 0
        assert np.linalg.norm(np.array(cpp["v1"]) - v1) < 1e-5
        assert np.linalg.norm(np.array(cpp["v2"]) - v2) < 1e-5


def test_cpp_lagrange_points_match_the_quintics(orbit_exe):
    for mu in (orbit.EARTH_MOON_MU, 1e-6, 0.1, 0.5):
        cpp = orbit.run_cpp(orbit_exe, "lagrange", mu)
        l1, l2, l3 = orbit.lagrange_points(mu)
        assert cpp["l1"] == pytest.approx(l1, abs=1e-12)
        assert cpp["l2"] == pytest.approx(l2, abs=1e-12)
        assert cpp["l3"] == pytest.approx(l3, abs=1e-12)


def test_cpp_cr3bp_matches_scipy_step_for_step(orbit_exe):
    for s0, t1 in [([0.5, 0, 0, 0, 0.5, 0], 6.28), ([-0.3, 0.2, 0.1, 0.4, -1.1, 0.2], 10.0)]:
        cpp = orbit.run_cpp(orbit_exe, "cr3bp", orbit.EARTH_MOON_MU, 1e-12, 1e-12, *s0, t1)
        assert cpp["ok"]
        py, nfev = orbit.cr3bp_propagate(s0, t1, atol=1e-12)
        assert abs(cpp["evaluations"] - nfev) <= 12
        assert np.max(np.abs(np.array(cpp["s"]) - py)) < 1e-8
        assert cpp["jacobi"] == pytest.approx(orbit.cr3bp_jacobi(s0), rel=1e-10)  # ORB-V9


# --- Phase 12c (F3, F4, G2) -------------------------------------------------------------

def test_cpp_time_matches_python_calendar(orbit_exe):
    import random
    rng = random.Random(12)
    cases = [(2000, 1, 1, 11, 58, 55.816), (2016, 12, 31, 23, 59, 60.5), (2017, 1, 1, 0, 0, 0.0),
             (1972, 6, 30, 23, 59, 59.0), (2026, 11, 23, 17, 30, 0.0)]
    for _ in range(40):
        cases.append((rng.randint(1972, 2026), rng.randint(1, 12), rng.randint(1, 28), rng.randint(0, 23),
                      rng.randint(0, 59), round(rng.uniform(0, 59.999), 3)))
    for c in cases:
        cpp = orbit.run_cpp(orbit_exe, "time", *[str(x) for x in c])
        assert cpp["tt_s"] == pytest.approx(orbit.tt_from_utc(*c), abs=1e-6), c


def test_cpp_moon_matches_python(orbit_exe):
    for t in (0.0, 1.0e8, 8.48727e8, -3.0e8):
        cpp = orbit.run_cpp(orbit_exe, "moon", t)
        assert "ANALYTIC" in cpp["model"]
        r, v = orbit.moon_state(t)
        assert np.linalg.norm(np.array(cpp["r"]) - r) < 1e-3          # 1 mm of 384,000 km
        assert np.linalg.norm(np.array(cpp["v"]) - v) < 1e-5


def test_cpp_g2_matches_scipy(orbit_exe):
    # A GEO satellite for two days from 2026-11-23 00:00 UTC under J2 and the analytic Moon.
    epoch = orbit.tt_from_utc(2026, 11, 23)
    r0, v0 = orbit.elements_to_state(orbit.Elements(42_164e3, 0.001, math.radians(0.5), 1.0, 0.5, 0.0))
    cpp = orbit.run_cpp(orbit_exe, "propagate", f"earthmoon:{epoch!r}", 1e-12, 1e-9, *r0, *v0, 0.0, 172_800.0)
    assert cpp["ok"] and "ANALYTIC" in cpp["moon"]
    r, v, nfev = orbit.propagate_g2(r0, v0, epoch, 172_800.0)
    s = cpp["samples"][0]
    assert np.linalg.norm(np.array(s["r"]) - r) < 1e-2
    assert np.linalg.norm(np.array(s["v"]) - v) < 1e-6
    assert abs(s["evaluations"] - nfev) <= 24


# --- Phase 13: P3 free return (TRF-V1, F10) ------------------------------------------------

def test_cpp_free_return_reflown_by_scipy(orbit_exe):
    # The C++ design, flown again by SciPy with its own event location: same perilune and entry.
    cpp = orbit.run_cpp(orbit_exe, "freereturn", "2027", "1", "10", "0", "0", "0")
    assert cpp["converged"] and "ANALYTIC" in cpp["moon"]
    r0 = np.array(cpp["park"]["r"])
    v0 = np.array(cpp["park"]["v"]) + np.array(cpp["dv"])
    assert cpp["tli_tdb_s"] == pytest.approx(orbit.tt_from_utc(2027, 1, 10), abs=1e-6)
    peri_alt, tp, fpa, speed, te = orbit.fly_free_return(r0, v0, cpp["tli_tdb_s"])
    # Measured: 0.1 mm, 1e-7 s, 1.5e-6 deg, 1e-7 m/s, 8e-5 s.
    assert peri_alt == pytest.approx(250e3, abs=1.0)
    assert tp == pytest.approx(cpp["perilune"]["t_s"], abs=0.01)
    assert fpa is not None
    assert fpa == pytest.approx(-6.5, abs=1e-4)
    assert speed == pytest.approx(cpp["entry"]["speed"], abs=1e-3)
    assert te == pytest.approx(cpp["entry"]["t_s"], abs=0.01)
    assert cpp["perilune"]["energy"] > 0 and cpp["perilune"]["bound"] is False


def test_free_return_csv_and_plot(orbit_exe, tmp_path):
    import json
    import subprocess
    csv, js, png = tmp_path / "fr.csv", tmp_path / "fr.json", tmp_path / "fr.png"
    done = subprocess.run([str(orbit_exe), "freereturn", "2027", "1", "10", "0", "0", "0", "--csv", str(csv)],
                          capture_output=True, text=True, timeout=300, check=True)
    js.write_text(done.stdout)
    d = np.genfromtxt(csv, delimiter=",", names=True)
    summary = json.loads(done.stdout)
    assert d["t_s"][0] == 0.0
    assert d["t_s"][-1] == pytest.approx(summary["entry"]["t_s"], abs=1e-3)
    r_end = np.array([d["x_m"][-1], d["y_m"][-1], d["z_m"][-1]])
    assert orbit.geodetic_altitude(r_end) == pytest.approx(120e3, abs=100.0)
    from vtvl import freereturn_plot
    freereturn_plot.main(str(csv), str(js), str(png))
    assert png.stat().st_size > 10_000


# --- Phase 14: JPL ephemeris and G3 (F3, F10) -------------------------------------------------

def test_vendored_ephemeris_hashes_match():
    # F3: the vendored tables are exactly the files recorded in SHA256SUMS.
    result = orbit.sha256_ok()
    assert set(result) == {orbit.MOON_TABLE.name, orbit.SUN_TABLE.name}
    assert all(result.values()), result


def test_cpp_ephemeris_matches_scipy_spline(orbit_exe):
    import random
    rng = random.Random(14)
    for path in (orbit.MOON_TABLE, orbit.SUN_TABLE):
        table = orbit.HorizonsTable(path)
        assert table.source == "DE441"
        for _ in range(8):
            t = rng.uniform(table.t[0], table.t[-1])
            cpp = orbit.run_cpp(orbit_exe, "ephemeris", str(path), t)
            r, v = table.state(t)
            assert cpp["source"] == "DE441" and cpp["gm"] == pytest.approx(table.gm, rel=1e-15)
            # Python times from the Julian dates (rounded to the ms), C++ times from the calendar
            # column; measured agreement 7e-8 m over 50 Moon samples.
            assert np.linalg.norm(np.array(cpp["r"]) - r) < 1e-3
            assert np.linalg.norm(np.array(cpp["v"]) - v) < 1e-8


def test_cpp_g3_free_return_reflown_by_scipy(orbit_exe):
    moon, sun = orbit.HorizonsTable(orbit.MOON_TABLE), orbit.HorizonsTable(orbit.SUN_TABLE)
    cpp = orbit.run_cpp(orbit_exe, "freereturn", "2027", "1", "10", "0", "0", "0",
                        "--g3", str(orbit.MOON_TABLE), str(orbit.SUN_TABLE))
    assert cpp["converged"] and cpp["gravity"] == "G3" and "DE441" in cpp["moon"]
    r0 = np.array(cpp["park"]["r"])
    v0 = np.array(cpp["park"]["v"]) + np.array(cpp["dv"])
    peri_alt, tp, fpa, speed, te = orbit.fly_free_return_g3(r0, v0, cpp["tli_tdb_s"], moon, sun)
    # Measured: 0.06 mm, 3e-7 s, 1.4e-6 deg, 8e-5 s.
    assert peri_alt == pytest.approx(250e3, abs=1.0)
    assert tp == pytest.approx(cpp["perilune"]["t_s"], abs=0.01)
    assert fpa == pytest.approx(-6.5, abs=1e-4)
    assert te == pytest.approx(cpp["entry"]["t_s"], abs=0.01)


# --- Phase 15: entry and corridor (ENT-01, ENT-V1, F10) ----------------------------------------

@pytest.mark.parametrize("fpa,bank", [(-6.0, 0.0), (-7.0, 0.0), (-5.5, 180.0), (-6.5, 60.0)])
def test_cpp_entry_matches_scipy(orbit_exe, fpa, bank):
    cpp = orbit.run_cpp(orbit_exe, "entry", 11000.0, fpa, bank)["result"]
    py = orbit.fly_entry(11000.0, fpa, bank)
    assert cpp["outcome"] == py["outcome"]
    # C++ samples loads every 0.5 s (parabolic peak refinement) and stops at the first sample
    # below the capture altitude; SciPy uses a 0.01 s grid and stops exactly there. A sharp peak
    # just before capture (the -5.5 deg lift-down dive, 41 g) differs by 2e-4.
    assert cpp["peak_g"] == pytest.approx(py["peak_g"], rel=1e-3)
    assert cpp["peak_heat_flux"] == pytest.approx(py["peak_heat_flux"], rel=1e-4)
    assert cpp["heat_load"] == pytest.approx(py["heat_load"], rel=2e-3)  # trapezoid at 0.5 s vs 0.01 s


def test_cpp_corridor_matches_scipy_root_finding(orbit_exe):
    cpp = orbit.run_cpp(orbit_exe, "corridor", 11000.0)["corridor"]
    steep, shallow = orbit.corridor_edges(11000.0)
    assert cpp["ok"] and cpp["has_skip_boundary"]
    assert cpp["steep_deg"] == pytest.approx(steep, abs=1e-3)
    assert cpp["shallow_deg"] == pytest.approx(shallow, abs=1e-3)
    assert "PLACEHOLDER" in orbit.run_cpp(orbit_exe, "corridor", 11000.0)["vehicle"]["label"]


def test_free_return_output_carries_the_ent01_check(orbit_exe):
    ok = orbit.run_cpp(orbit_exe, "freereturn", "2027", "1", "10", "0", "0", "0")
    assert ok["accepted"] is True and ok["corridor"]["steep_deg"] < -6.5 < ok["corridor"]["shallow_deg"]
    import subprocess
    done = subprocess.run([str(orbit_exe), "freereturn", "2027", "1", "10", "0", "0", "0", "250000", "-4.0"],
                          capture_output=True, text=True, timeout=300)
    import json
    shallow = json.loads(done.stdout)
    assert shallow["converged"] and shallow["accepted"] is False


# --- Phase 16: entry guidance (ENT-02, ENT-V2, F10) ---------------------------------------------

@pytest.mark.parametrize("density", [1.0, 0.88])
def test_guided_entry_replayed_by_scipy(orbit_exe, tmp_path, density):
    # The C++ guided entry's logged bank angles, re-flown by SciPy with the same (dispersed) truth:
    # the trajectory and loads follow the physics for the bank that was flown.
    import json
    import subprocess
    log = tmp_path / "guided.csv"
    done = subprocess.run([str(orbit_exe), "guided", "11000", "-6.5", "2500", "--density", repr(density),
                           "--log", str(log)], capture_output=True, text=True, timeout=300, check=True)
    cpp = json.loads(done.stdout)["guided"]
    assert cpp["reached"] and cpp["miss_m"] < 5e3 and cpp["peak_g"] < 10.0
    d = np.genfromtxt(log, delimiter=",", names=True)
    r, v, peak = orbit.replay_bank_profile(11000.0, -6.5, d["t_s"], d["bank_rad"], density_scale=density)
    # Measured: 2 cm and 3e-5 m/s after 425 s of entry.
    assert np.linalg.norm(r - np.array(cpp["final"]["r"])) < 0.2
    assert np.linalg.norm(v - np.array(cpp["final"]["v"])) < 2e-4
    assert peak == pytest.approx(cpp["peak_g"], rel=1e-6)
    # The flown bank respects the 15 deg/s rate limit, held over 0.5 s steps.
    assert np.max(np.abs(np.diff(d["bank_rad"]))) <= math.radians(7.5) + 1e-12


@pytest.mark.full  # ENT-V2 campaign through the CLI
def test_entry_campaign_command(orbit_exe):
    import json
    import subprocess
    done = subprocess.run([str(orbit_exe), "entry-campaign", "6", "7"], capture_output=True, text=True,
                          timeout=600, check=True)
    runs = json.loads(done.stdout)["runs"]
    assert len(runs) == 6
    assert all(r["reached"] and r["miss_m"] < 10e3 and r["peak_g"] < 10.0 for r in runs)
    assert len({round(r["fpa_deg"], 9) for r in runs}) == 6  # dispersed

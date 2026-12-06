"""DC-4b: the tanker's rendezvous (src/orbit/rendezvous.hpp, `vtvl_orbit rendezvous`; python/vtvl/dc4b_rendezvous.py).
Independent references: the Hohmann and phasing closed forms (point mass), and a SciPy J2 replay of the C++ burns."""
import json
import math
import subprocess

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from conftest import require_exe
from vtvl import dc4b_rendezvous as d4
from vtvl.ascent import gravity
from vtvl.orbit import MU, R_EARTH


def _circular(alt, u_deg, inc=28.5, raan=10.0):
    r = R_EARTH + alt
    v = math.sqrt(MU / r)
    i, o, u = map(math.radians, (inc, raan, u_deg))
    p = np.array([math.cos(o) * math.cos(u) - math.sin(o) * math.sin(u) * math.cos(i),
                  math.sin(o) * math.cos(u) + math.cos(o) * math.sin(u) * math.cos(i), math.sin(u) * math.sin(i)])
    q = np.array([-math.cos(o) * math.sin(u) - math.sin(o) * math.cos(u) * math.cos(i),
                  -math.sin(o) * math.sin(u) + math.cos(o) * math.cos(u) * math.cos(i), math.cos(u) * math.sin(i)])
    return [float(x) for x in r * p] + [float(x) for x in v * q]


def _run(exe, tg, tk, *extra):
    p = subprocess.run([str(exe), "rendezvous", "--target", *map(repr, tg), "--tanker", *map(repr, tk), "--mass", "166000",
                        *extra], capture_output=True, text=True)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)


def _hohmann(r1, r2):
    a = 0.5 * (r1 + r2)
    return (abs(math.sqrt(MU * (2 / r1 - 1 / a)) - math.sqrt(MU / r1)), abs(math.sqrt(MU / r2) - math.sqrt(MU * (2 / r2 - 1 / a))),
            math.pi * math.sqrt(a**3 / MU))


def test_point_mass_matches_the_hohmann_and_phasing_closed_forms():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    o = _run(exe, _circular(200e3, 60.0), _circular(200e3, 0.0), "--pointmass")
    b = {x["name"]: x for x in o["burns"]}
    r_t, r_p = R_EARTH + 200e3, R_EARTH + 170e3
    lo1, lo2, t1 = _hohmann(r_t, r_p)
    ra1, ra2, t2 = _hohmann(r_p, r_t)
    for name, want in (("lower 1", lo1), ("lower 2", lo2), ("raise 1", ra1), ("raise 2", ra2)):
        assert np.linalg.norm(b[name]["dv"]) == pytest.approx(want, abs=1e-6), name
    # The wait: arrival angle of the tanker minus the target's = -hold / r (mod 2 pi), all on circles.
    n_t, n_p = math.sqrt(MU / r_t**3), math.sqrt(MU / r_p**3)
    want = -1000.0 / r_t
    base = (2 * math.pi) - (math.radians(60.0) + n_t * (t1 + t2))   # tanker at 2 pi + n_p w, target at 60 deg + n_t (...)
    w = ((want - base) % (2 * math.pi)) / (n_p - n_t)
    assert o["wait_s"] == pytest.approx(w, abs=1e-3)
    assert b["lower 2"]["t"] == pytest.approx(t1, abs=1e-6) and b["raise 2"]["t"] - b["raise 1"]["t"] == pytest.approx(t2, abs=1e-6)
    assert np.allclose(o["arrival_lvlh"], [0.0, -1000.0, 0.0], atol=0.5)    # arrives on the hold point (curvature: < 0.5 m)
    assert o["docking_ok"] and o["contact_speed"] < 1e-9 and o["lateral_offset"] < 1e-3
    assert "plane" not in b                                                 # coplanar in a point-mass field


def _replay(y_tg, y_tk, burns, t_end):
    """Both craft in J2 (SciPy DOP853), the tanker's impulses applied at their times."""
    f = lambda _t, y: np.concatenate([y[3:6], gravity(y[0:3])])  # noqa: E731
    tg, tk, t = np.array(y_tg, float), np.array(y_tk, float), 0.0
    for b in burns + [{"t": t_end, "dv": [0.0, 0.0, 0.0]}]:
        if b["t"] > t:
            tg = solve_ivp(f, (t, b["t"]), tg, method="DOP853", rtol=1e-12, atol=1e-6).y[:, -1]
            tk = solve_ivp(f, (t, b["t"]), tk, method="DOP853", rtol=1e-12, atol=1e-6).y[:, -1]
            t = b["t"]
        tk[3:6] += b["dv"]
    return tg, tk


def test_j2_replay_reproduces_the_contact():
    """The C++ burns re-flown in an independent J2 integration end at the same contact (a 1 cm, 1 mm/s agreement)."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    tg0, tk0 = _circular(200e3, 25.0), _circular(200e3, 0.0, raan=10.02)   # slightly off-plane: the hold's plane impulse
    o = _run(exe, tg0, tk0)
    assert any(b["name"] == "plane" for b in o["burns"])
    tg, tk = _replay(tg0, tk0, o["burns"], o["t_contact"])
    assert np.linalg.norm(tg[0:3] - np.array(o["target_end"]["r"])) < 0.05
    assert np.linalg.norm(tk[0:3] - tg[0:3]) < 0.25                         # contact within the 0.2 m criterion plus slack
    assert np.linalg.norm(tk[3:6] - tg[3:6]) < 1e-3
    m = 166000.0
    for b in o["burns"]:                                                   # the rocket equation burn by burn
        m *= math.exp(-np.linalg.norm(b["dv"]) / (9.80665 * 375.0))
    assert o["mass_end"] == pytest.approx(m, rel=1e-12)
    assert o["propellant"] == pytest.approx(166000.0 - m, rel=1e-9)


def test_refusals_and_labels():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    p = subprocess.run([str(exe), "rendezvous", "--target", *map(repr, _circular(200e3, 60.0)), "--tanker",
                        *map(repr, _circular(160e3, 0.0)), "--mass", "1"], capture_output=True, text=True)
    assert p.returncode != 0 and "phasing orbit" in p.stderr          # the tanker already below the phasing orbit
    assert "UNRESOLVED" in d4.LABEL and "E3" in d4.LABEL and d4.TANKER_PAYLOAD == 100e3


def test_final_approach_j2_replay_reaches_contact_at_its_speed():
    """docs/specs/DC4B_FINAL_APPROACH.md FA-06 (b): with the final approach, the C++ burns re-flown in the independent
    J2 integration reach contact at the approach speed (0.05 m/s, not braked) and on the line."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    tg0, tk0 = _circular(200e3, 25.0), _circular(200e3, 0.0, raan=10.02)
    o = _run(exe, tg0, tk0, "--final-approach", "20", "0.05", "10")
    assert o["final_approach"] and o["docking_ok"] and o["approach_pulses"] == 40
    assert o["contact_speed"] == pytest.approx(0.05, abs=1e-3) and o["lateral_offset"] < 1e-3
    tg, tk = _replay(tg0, tk0, o["burns"], o["t_contact"])
    assert np.linalg.norm(tk[0:3] - tg[0:3]) < 0.05                        # contact (DC-4b's replay agrees to cm)
    assert np.linalg.norm(tk[3:6] - tg[3:6]) == pytest.approx(0.05, abs=2e-3)
    base = _run(exe, tg0, tk0)
    assert o["t_contact"] - base["t_contact"] == pytest.approx(400.0, abs=1e-6)


def test_targeted_raise_j2_replay_and_saving():
    """docs/specs/DC4B_TARGETED_RAISE.md TR-05 (b): with the targeted raise the C++ burns re-flown in the independent J2
    integration reach the same contact, the tanker arrives on the hold point, and the rendezvous costs less."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    tg0, tk0 = _circular(200e3, 25.0), _circular(200e3, 0.0, raan=10.02)
    o = _run(exe, tg0, tk0, "--targeted-raise")
    base = _run(exe, tg0, tk0)
    assert o["targeted_raise"] and o["docking_ok"]
    assert np.hypot(o["arrival_lvlh"][0], o["arrival_lvlh"][1] + 1000.0) <= 1.0
    assert o["dv_total"] < base["dv_total"]
    tg, tk = _replay(tg0, tk0, o["burns"], o["t_contact"])
    assert np.linalg.norm(tk[0:3] - tg[0:3]) < 0.25 and np.linalg.norm(tk[3:6] - tg[3:6]) < 1e-3


def _replay_g3(y_tg, y_tk, burns, t_end, epoch):
    """Both craft in the independent Python G3 (orbit.HorizonsTable splines, J2, Moon and Sun), the impulses applied."""
    from vtvl import orbit
    moon, sun = orbit.HorizonsTable(orbit.MOON_TABLE), orbit.HorizonsTable(orbit.SUN_TABLE)

    def third(gm, r, rb):
        d = r - rb
        return -gm * (d / np.linalg.norm(d) ** 3 + rb / np.linalg.norm(rb) ** 3)

    def f(t, y):
        rm, _ = moon.state(epoch + t)
        rs, _ = sun.state(epoch + t)
        return np.concatenate([y[3:6], orbit.acceleration(y[0:3], True) + third(moon.gm, y[0:3], rm) + third(sun.gm, y[0:3], rs)])

    tg, tk, t = np.array(y_tg, float), np.array(y_tk, float), 0.0
    for b in burns + [{"t": t_end, "dv": [0.0, 0.0, 0.0]}]:
        if b["t"] > t:
            tg = solve_ivp(f, (t, b["t"]), tg, method="DOP853", rtol=1e-12, atol=1e-6).y[:, -1]
            tk = solve_ivp(f, (t, b["t"]), tk, method="DOP853", rtol=1e-12, atol=1e-6).y[:, -1]
            t = b["t"]
        tk[3:6] += b["dv"]
    return tg, tk


@pytest.mark.full  # a G3 rendezvous and an independent G3 re-flight
def test_g3_rendezvous_reaches_the_g3_spacecraft():
    """docs/specs/DC4B_G3_RENDEZVOUS.md G3R-05 (a, b): flown in G3, the rendezvous's spacecraft at contact is the G3
    spacecraft (a separate `propagate g3`), and the burns re-flown in the independent Python G3 reach the same contact."""
    import datetime as dt
    from vtvl import dc5a_timing as t5
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    epoch = t5.tdb_s(dt.datetime(2027, 1, 25, 22, 47, 44))
    tg0, tk0 = _circular(200e3, 25.0), _circular(200e3, 0.0, raan=10.02)
    o = _run(exe, tg0, tk0, "--g3", str(t5.MOON_FILE), str(t5.SUN_FILE), "--epoch", repr(epoch), "--targeted-raise",
             "--final-approach", "20", "0.05", "10")
    assert o["gravity"] == "G3" and o["docking_ok"]
    s = t5.propagate_g3(exe, tg0[0:3], tg0[3:6], epoch, [o["t_contact"]])[-1]
    assert np.linalg.norm(np.array(o["target_end"]["r"]) - np.array(s["r"])) < 0.01
    tg, tk = _replay_g3(tg0, tk0, o["burns"], o["t_contact"], epoch)
    assert np.linalg.norm(tg[0:3] - np.array(o["target_end"]["r"])) < 0.01         # measured 0.4 mm
    assert np.linalg.norm(tk[0:3] - tg[0:3]) < 0.01 and np.linalg.norm(tk[3:6] - tg[3:6]) == pytest.approx(0.05, abs=1e-3)


def test_g3_option_refusals():
    """G3R-05 (e): --g3 without --epoch, --epoch without --g3, and --g3 with --pointmass are refused."""
    from vtvl import dc5a_timing as t5
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    base = [str(exe), "rendezvous", "--target", *map(repr, _circular(200e3, 25.0)), "--tanker", *map(repr, _circular(200e3, 0.0)),
            "--mass", "166000"]
    for extra in (["--g3", str(t5.MOON_FILE), str(t5.SUN_FILE)], ["--epoch", "8.5e8"],
                  ["--g3", str(t5.MOON_FILE), str(t5.SUN_FILE), "--epoch", "8.5e8", "--pointmass"]):
        p = subprocess.run(base + extra, capture_output=True, text=True)
        assert p.returncode != 0 and "rendezvous" in p.stderr


def _replay_drag(y_tg, y_tk, burns, t_end, rho_ref, h_ref, scale, bc, bc_tg=None):
    """Both craft point-mass plus an independent exponential drag in co-rotating air (SciPy DOP853), the tanker's
    impulses applied at their times (docs/specs/DC4_REFUELLING_LEFTOVERS.md DRAG-01, VER)."""
    w = np.array([0.0, 0.0, 7.292115e-5])

    def make(b):
        def f(_t, y):
            r, v = y[0:3], y[3:6]
            rn = np.linalg.norm(r)
            va = v - np.cross(w, r)
            rho = rho_ref * math.exp(-(rn - R_EARTH - h_ref) / scale)
            return np.concatenate([v, -MU * r / rn**3 - 0.5 * rho * np.linalg.norm(va) * va / b])
        return f
    f, f_tg = make(bc), make(bc_tg or bc)

    tg, tk, t = np.array(y_tg, float), np.array(y_tk, float), 0.0
    for b in burns + [{"t": t_end, "dv": [0.0, 0.0, 0.0]}]:
        if b["t"] > t:
            tg = solve_ivp(f_tg, (t, b["t"]), tg, method="DOP853", rtol=1e-12, atol=1e-6).y[:, -1]
            tk = solve_ivp(f, (t, b["t"]), tk, method="DOP853", rtol=1e-12, atol=1e-6).y[:, -1]
            t = b["t"]
        tk[3:6] += b["dv"]
    return tg, tk


def test_drag_replay_reproduces_the_contact_and_off_is_unchanged():
    """DRAG-01/02 (a sensitivity): the C++ burns re-flown with an independent drag integration end at the same
    contact; the ballistic coefficient is the --mass over Cd A; without --drag the result is the drag-free one."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    tg0, tk0 = _circular(200e3, 25.0), _circular(200e3, 0.0)
    rho_ref, h_ref, scale, cd, area = d4.DRAG
    o = _run(exe, tg0, tk0, "--pointmass", "--drag", *map(repr, d4.DRAG))
    bc = 166000.0 / (cd * area)
    assert o["drag_bc"] == pytest.approx(bc, rel=1e-12) and o["docking_ok"]
    tg, tk = _replay_drag(tg0, tk0, o["burns"], o["t_contact"], rho_ref, h_ref, scale, bc)
    assert np.linalg.norm(tg[0:3] - np.array(o["target_end"]["r"])) < 0.05
    assert np.linalg.norm(tk[0:3] - tg[0:3]) < 0.25
    assert np.linalg.norm(tk[3:6] - tg[3:6]) < 1e-3
    free = _run(exe, tg0, tk0, "--pointmass")
    assert "drag_bc" not in free or free["drag_bc"] == 0.0
    assert abs(o["dv_total"] - free["dv_total"]) > 0.01          # the drag changes the plan
    p = subprocess.run([str(exe), "rendezvous", "--target", *map(repr, tg0), "--tanker", *map(repr, tk0), "--mass", "166000",
                        "--drag", "-1", "150000", "23800", "2.2", "63.6"], capture_output=True, text=True)
    assert p.returncode != 0                                     # an invalid density is refused


def test_each_craft_has_its_own_ballistic_coefficient():
    """DRAG-04 (docs/specs/DC4_DRAG_AND_TLI_SEPARATION.md): with --drag-target-mass the target coasts with its own
    coefficient (that mass over Cd A); the independent SciPy coast of the target alone reaches the same end, and the
    tanker's burns re-flown with its own coefficient dock with it; a non-positive mass, or the option without --drag,
    is refused."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    tg0, tk0 = _circular(200e3, 25.0), _circular(200e3, 0.0)
    rho_ref, h_ref, scale, cd, area = d4.DRAG
    o = _run(exe, tg0, tk0, "--pointmass", "--drag", *map(repr, d4.DRAG), "--drag-target-mass", "120000")
    bc, bc_tg = 166000.0 / (cd * area), 120000.0 / (cd * area)
    assert o["drag_bc"] == pytest.approx(bc, rel=1e-12) and o["drag_bc_target"] == pytest.approx(bc_tg, rel=1e-12)
    assert o["docking_ok"]
    tg, tk = _replay_drag(tg0, tk0, o["burns"], o["t_contact"], rho_ref, h_ref, scale, bc, bc_tg)
    assert np.linalg.norm(tg[0:3] - np.array(o["target_end"]["r"])) < 0.05
    assert np.linalg.norm(tk[0:3] - tg[0:3]) < 0.25
    same = _run(exe, tg0, tk0, "--pointmass", "--drag", *map(repr, d4.DRAG))
    assert math.dist(same["target_end"]["r"], o["target_end"]["r"]) > 1.0        # its own coefficient changes its coast
    for extra in (("--drag", *map(repr, d4.DRAG), "--drag-target-mass", "-5"), ("--drag-target-mass", "120000")):
        p = subprocess.run([str(exe), "rendezvous", "--target", *map(repr, tg0), "--tanker", *map(repr, tk0), "--mass", "166000",
                            "--pointmass", *extra], capture_output=True, text=True)
        assert p.returncode != 0


def test_propagate_with_drag_matches_an_independent_integration():
    """DRAG-05: `propagate --drag RHO_REF H_REF SCALE BC` (point mass) against SciPy with the same exponential air in
    co-rotating air, over a day at 200 km (5 cm); invalid values are refused."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    y0 = _circular(200e3, 0.0)
    rho_ref, h_ref, scale, _, _ = d4.DRAG
    bc = 1400.0
    p = subprocess.run([str(exe), "propagate", "pointmass", "1e-12", "1e-6", *map(repr, y0), "0", "86400",
                        "--drag", repr(rho_ref), repr(h_ref), repr(scale), repr(bc)], capture_output=True, text=True)
    o = json.loads(p.stdout)
    assert o["ok"]
    tg, _ = _replay_drag(y0, y0, [], 86400.0, rho_ref, h_ref, scale, bc)
    assert np.linalg.norm(tg[0:3] - np.array(o["samples"][-1]["r"])) < 0.05
    free = json.loads(subprocess.run([str(exe), "propagate", "pointmass", "1e-12", "1e-6", *map(repr, y0), "0", "86400"],
                                     capture_output=True, text=True).stdout)
    assert math.dist(free["samples"][-1]["r"], o["samples"][-1]["r"]) > 1e3        # a day of drag at 200 km: kilometres
    bad = subprocess.run([str(exe), "propagate", "pointmass", "1e-12", "1e-6", *map(repr, y0), "0", "60",
                          "--drag", repr(rho_ref), repr(h_ref), repr(scale), "-1"], capture_output=True, text=True)
    assert bad.returncode != 0


def test_many_output_times_go_through_a_file_with_the_same_result():
    """Windows limits a command line to 32767 characters (WinError 206 in DC-4c's SEP-05 check, about 7000 times):
    above TIMES_ON_COMMAND_LINE the times go through `propagate --times-file`, and the samples are bit-identical."""
    from vtvl import dc5a_timing as t5
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    r, v = [6778137.0, 0.0, 0.0], [0.0, 7668.6, 0.0]
    times = [10.0 * k for k in range(1, 61)]
    direct = t5.propagate_g3(exe, r, v, 8.6e8, times)
    old = t5.TIMES_ON_COMMAND_LINE
    try:
        t5.TIMES_ON_COMMAND_LINE = 10
        via_file = t5.propagate_g3(exe, r, v, 8.6e8, times)
    finally:
        t5.TIMES_ON_COMMAND_LINE = old
    assert len(via_file) == len(direct) == 60
    assert all(a["r"] == b["r"] and a["v"] == b["v"] and a["t"] == b["t"] for a, b in zip(direct, via_file))

"""DC-3a stage 1 (docs/specs/DC3A_OPTIMISED_LANDING_GUIDANCE.md, DC3a-07): the collocation planner checked against
an independent one-dimensional reference, its infeasibility verdict, and determinism. The booster cases and the
mesh study run in `python -m vtvl.landing_opt` (they need the C++ program and take hours)."""
import math

import numpy as np
import pytest
from scipy.optimize import brentq

from vtvl import landing_opt as L

G, ISP, FMAX, M0, DRY = 9.81, 300.0, 3.0e5, 1.0e4, 7.0e3
C = 9.80665 * ISP           # the planner's g0 x Isp


def phase(h, v, m, thrust, t):
    """Height, vertical speed, mass after t seconds at constant thrust (closed form, rocket equation)."""
    q = thrust / C
    mt = m - q * t
    if q == 0.0:
        return h + v * t - 0.5 * G * t * t, v - G * t, m
    v1 = v - G * t + C * math.log(m / mt)
    h1 = h + v * t - 0.5 * G * t * t + C * (t + mt / q * math.log(mt / m))
    return h1, v1, mt


def reference(h0, v0, tmin):
    """The fuel-optimal vertical landing with the engine lit throughout: minimum thrust, then full thrust
    (one switch). Returns (t_switch, t_total, propellant)."""
    fmin = tmin * FMAX

    def end(t1):            # full thrust from the switch until the speed is zero; height left at that moment
        h1, v1, m1 = phase(h0, v0, M0, fmin, t1)
        t2 = brentq(lambda t: phase(h1, v1, m1, FMAX, t)[1], 0.0, (m1 - 1.0) * C / FMAX * 0.999)
        h2, _, m2 = phase(h1, v1, m1, FMAX, t2)
        return h2, t1 + t2, M0 - m2

    t1 = brentq(lambda t: end(t)[0], 0.0, 30.0)
    _, T, prop = end(t1)
    return t1, T, prop


def start(h0, v0):
    return np.array([0.0, 0.0, h0, 0.0, 0.0, v0, M0])


def test_reference_is_consistent():
    t1, T, prop = reference(1500.0, -150.0, 0.4)
    assert 0.0 < t1 < T and 0.0 < prop < M0 - DRY


def test_vertical_landing_matches_the_min_then_max_burn():
    h0, v0, tmin = 1500.0, -150.0, 0.4
    t1, T, prop = reference(h0, v0, tmin)
    md = L.flat_model(G, FMAX, ISP, tmin, DRY)
    p = L.plan_burn(md, 0.0, start(h0, v0), nodes=40, t_guesses=(T * 0.8, T, T * 1.2))
    assert p.ok, p.message
    used = M0 - p.x[-1, 6]
    assert abs(used - prop) / prop < 1e-3, (used, prop)
    assert abs(p.T - T) / T < 5e-3, (p.T, T)
    tau = np.linalg.norm(p.F, axis=1) / FMAX
    ts = p.t()
    at_min = ts[tau < tmin + 1e-3]
    assert abs(at_min.max() - t1) <= 2 * p.T / p.nodes, (at_min.max(), t1)     # the switch, within two intervals


@pytest.mark.full  # three solves, up to 80 intervals
def test_mesh_refinement_changes_the_propellant_by_under_half_a_percent():
    h0, v0, tmin = 1500.0, -150.0, 0.4
    md = L.flat_model(G, FMAX, ISP, tmin, DRY)
    _, T, _ = reference(h0, v0, tmin)
    p = L.plan_burn(md, 0.0, start(h0, v0), nodes=20, t_guesses=(T,))
    q = L.refine(md, p, 40)
    r = L.refine(md, q, 80)
    assert p.ok and q.ok and r.ok
    u = [M0 - x.x[-1, 6] for x in (p, q, r)]
    assert abs(u[1] - u[2]) / u[2] < 5e-3 and abs(u[0] - u[2]) / u[2] < 5e-3, u


@pytest.mark.full  # three solves that run to their iteration limit
def test_too_little_propellant_is_infeasible_from_every_guess():
    h0, v0, tmin = 1500.0, -150.0, 0.4
    _, T, prop = reference(h0, v0, tmin)
    md = L.flat_model(G, FMAX, ISP, tmin, M0 - 0.8 * prop)        # 80 % of what the optimum needs
    c = L.Collocation(md, 0.0, start(h0, v0), 30)
    plans = [c.solve(c.guess(T * k)) for k in (0.8, 1.0, 1.2)]
    assert not any(p.ok for p in plans)


def test_deterministic():
    h0, v0, tmin = 1500.0, -150.0, 0.4
    md = L.flat_model(G, FMAX, ISP, tmin, DRY)
    a = L.plan_burn(md, 0.0, start(h0, v0), nodes=20, t_guesses=(15.0,))
    b = L.plan_burn(md, 0.0, start(h0, v0), nodes=20, t_guesses=(15.0,))
    assert np.array_equal(a.x, b.x) and np.array_equal(a.F, b.F) and a.T == b.T


def test_planner_aerodynamics_match_the_6dof_reference():
    """S2b-05 (a): the planner's force equals booster6dof.aero_load with the body axis along the thrust."""
    from dataclasses import replace

    from vtvl import booster6dof as b6
    from vtvl import recovery as rc
    from vtvl.ascent import atmosphere
    b = replace(rc.booster_from_files(), landing_fraction=2 / 9, throttle_min=0.30)
    body = b6.body_from_file()
    f = L.aero6(b, body)
    rng = np.random.default_rng(3)
    r = np.array([6378137.0 + 2500.0, 0.0, 0.0])
    m = b.dry + 15000.0
    for _ in range(6):
        v = np.cross(rc.OMEGA, r) + rng.normal(0.0, 150.0, 3) + np.array([-250.0, 0.0, 0.0])
        u = np.array([1.0, 0.0, 0.0]) + rng.normal(0.0, 0.3, 3)
        u /= np.linalg.norm(u)
        acc, alpha, q = f(0.0, r, v, m, u)
        y = np.cross(u, [0.0, 0.0, 1.0])
        y /= np.linalg.norm(y)
        z = np.cross(u, y)
        va = rc.v_air(rc.NOMINAL, np.concatenate([r, v]))
        _, rho, a_s = atmosphere(rc.height(r))
        fb, _, al, _ = b6.aero_load(b, body, b6.mass_properties(b, body, m), [va @ u, va @ y, va @ z], rho, a_s)
        ref = fb[0] * u + fb[1] * y + fb[2] * z
        assert np.linalg.norm(acc * m - ref) <= 1e-9 * np.linalg.norm(ref)
        assert abs(alpha - al) < 1e-12


def test_glide_original_is_off_by_default_and_reaches_every_guided_flight(monkeypatch):
    """G-A1/G-A2 are the C++ defaults (2026-12-06); --glide-original appends GLIDE_ORIGINAL to the stage-2 flights (and
    the track) and is off by default; the process-pool work item carries it (a spawned worker does not inherit main's
    global)."""
    from pathlib import Path
    from vtvl import rb_guided_study as G
    assert L.EXTRA_GUIDED == ()
    assert L.GLIDE_ORIGINAL == ("--glide6-original",)
    vehicle = (0.0, [6.4e6, 0.0, 0.0, 0.0, 7.5e3, 0.0, 200e3], None)
    c = next(x for x in L.CASES if x["case"] == "N2_t0.30_cut")
    monkeypatch.setattr(L, "case_booster", lambda v, cc: None)        # the vehicle's own arguments are not under test
    monkeypatch.setattr(L.rc, "cpp_args", lambda *a, **k: [])
    monkeypatch.setattr(G, "body_act_args", lambda *a, **k: [])
    args = L.stage2_args(Path("exe"), vehicle, c, Path("plan.csv"))
    assert "--glide6-original" not in args
    monkeypatch.setattr(L, "EXTRA_GUIDED", L.GLIDE_ORIGINAL)
    args = L.stage2_args(Path("exe"), vehicle, c, Path("plan.csv"))
    assert "--glide6-original" in args


def test_the_site_and_the_flights_share_the_case_overrides(monkeypatch):
    """DC-3 glide study: the site was computed without the case's overrides (160 m from the flown site for
    N2_t0.30_cut, whose entry stop test is 0.02 s). The site call now gets exactly the flights' overrides."""
    cut = next(x for x in L.CASES if x["case"] == "N2_t0.30_cut")
    assert L.case_overrides(cut) == {("limits", "q_limit_pa"): 60e3, ("guidance", "dt_s"): 0.02}
    plain = next(x for x in L.CASES if x["case"] == "N2_t0.30")
    assert L.case_overrides(plain) == {("limits", "q_limit_pa"): 60e3}
    seen = {}

    def fake_site(exe, b, base, tol, t0, y0, config=None, overrides=None):
        seen["overrides"] = overrides
        return base, {}

    monkeypatch.setattr(L.rc, "cpp_site", fake_site)
    L.case_site(None, (0.0, None, None), cut, b=object())
    assert seen["overrides"] == L.case_overrides(cut)


def test_arms_case_ends_the_burn_where_dc1_needs_alignment():
    """DC-3 capture study: N2_t0.30_arms is N2_t0.30_cut with the gate lowered to where DC-1's booster capture must be
    aligned (the hardpoints h_clear above the seat); everything else, the overrides included, is the same."""
    from vtvl import booster6dof as b6
    from vtvl import tower as T
    cut = next(x for x in L.CASES if x["case"] == "N2_t0.30_cut")
    arms = next(x for x in L.CASES if x["case"] == "N2_t0.30_arms")
    assert {k: v for k, v in arms.items() if k not in ("case", "gate_height_m")} == \
        {k: v for k, v in cut.items() if k != "case"}
    assert L.case_overrides(arms) == L.case_overrides(cut)
    tw, v, cs = T.tower_from_file(), T.interface_from_file(T.BOOSTER_FILE), T.capture_from_file(T.BOOSTER_FILE)
    b = L.rc.Booster(dry=139103.599799, isp_sl=311.0, isp_vac=340.0, liftoff_rated_thrust=45530622.6826,
                     boostback_fraction=0.3, landing_fraction=2 / 9, entry_fraction=0.3, throttle_min=0.3,
                     throttle_max=1.0, max_accel_g=4.0, turn_rate_deg=10.0, cd=1.0, diameter=9.0, nose_radius=4.5)
    x_cg = b6.mass_properties(b, b6.body_from_file(), b.dry + 5344.0).x_cg
    expect = T.seat_height(tw, v) + cs.approach["h_clear"] - (v.hardpoints[0].station - x_cg)
    assert L.ARMS_GATE_HEIGHT_M == pytest.approx(expect, abs=0.01)
    assert L.base_site(arms).gate_height == L.ARMS_GATE_HEIGHT_M
    assert L.base_site(cut).gate_height == 200.0

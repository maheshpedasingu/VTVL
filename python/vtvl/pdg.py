"""Fuel-optimal powered-descent guidance by convex optimisation (Phase 8d research prototype).

OFFLINE EVALUATION TOOL. Not flight software: nothing here runs in the C++ flight
computer. It answers two questions for the research note
(docs/research/TRAJECTORY_OPTIMIZATION_AND_MPC.md):

1. How much propellant would a fuel-optimal landing use from the same state as the
   current landing guidance (decision P7-0x profile + feedback)?
2. Is a receding-horizon (MPC) form of it robust and fast enough to be worth building?

Formulation (lossless convexification; Acikmese and Ploen 2007, JGCD 30(5); Carson,
Acikmese and Blackmore 2011, ACC; 3 degrees of freedom: a point mass, flat ground,
uniform gravity, no aerodynamics in the model):

    states   r, v (local axes, z up), z = ln m
    controls u = T/m (thrust acceleration), sigma (slack, >= |u|)
    r'' = u + g,  z' = -sigma/c - p A_e/(c m),   c = Isp g0
      (the engine's mass flow is (T + p A_e)/c, model M-5: thrust T = eta mdot_max c - p A_e)
    |u| <= sigma                      (relaxed; tight at the optimum: lossless)
    u_z >= cos(theta_max) sigma       (thrust within theta_max of vertical)
    rho1 e^-z0 (1 - (z - z0)) <= sigma <= rho2 e^-z0 (1 - (z - z0))
                                      (thrust bounds T_min <= T <= T_max, linearised
                                       about a reference mass z0 = ln m_ref; iterated)
    r_z >= r_f,z;  r(tf) = r_f, v(tf) = v_f;  m(tf) >= m_min
    minimise -z(tf)                   (= maximise final mass = minimise propellant)

Transcription: N intervals of length tf/N, u and sigma constant over each, exact
integration of the double integrator. Solved as a LINEAR programme with SciPy's HiGHS
(no second-order-cone solver is available offline): |u| <= sigma is replaced by
d_k . u <= sigma for a set of unit directions d_k covering the thrust cone, an OUTER
approximation; the true |u|/sigma is checked afterwards (max_cone_excess, < 0.2 % by
construction). The final time is found by golden-section search.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linprog

G0 = 9.80665  # standard gravity (defined constant)


@dataclass
class Engine:
    """Engine model M-5: T = eta mdot_max c - p A_e, mass flow eta mdot_max."""

    isp_s: float
    mdot_max: float
    exit_area: float
    eta_min: float
    eta_max: float
    pressure: float = 101325.0  # ambient pressure, held constant over a hop (<= 1.5 % change at 500 m... see note)

    @property
    def c(self) -> float:
        return self.isp_s * G0

    @property
    def t_min(self) -> float:
        return self.eta_min * self.mdot_max * self.c - self.pressure * self.exit_area

    @property
    def t_max(self) -> float:
        return self.eta_max * self.mdot_max * self.c - self.pressure * self.exit_area

    def mass_flow(self, thrust: float | np.ndarray) -> float | np.ndarray:
        return (thrust + self.pressure * self.exit_area) / self.c


@dataclass
class Problem:
    r0: np.ndarray
    v0: np.ndarray
    m0: float
    engine: Engine
    r_f: np.ndarray
    v_f: np.ndarray
    m_min: float                       # dry mass + residual + any reserve to keep
    max_tilt_rad: float = math.radians(15.0)
    g: float = G0
    thrust_rate_max: float | None = None  # N/s (the engine's throttle slew x mdot_max c); None: unlimited
    thrust_initial: float | None = None   # N: thrust now; the first interval is within the rate limit of it
    # Soft terminal condition (minimum-landing-error form, Blackmore, Acikmese and Scharf
    # 2010, JGCD 33(4)): instead of r(tf) = r_f, v(tf) = v_f, add w * (|r(tf) - r_f|_1 +
    # |v(tf) - v_f|_1) to the cost, so the problem is always feasible. None: hard.
    soft_terminal_weight: float | None = None


@dataclass
class Solution:
    tf: float
    t: np.ndarray            # N+1 node times
    r: np.ndarray            # (N+1, 3)
    v: np.ndarray
    m: np.ndarray            # N+1
    u: np.ndarray            # (N, 3) thrust acceleration per interval
    sigma: np.ndarray        # N
    fuel_kg: float
    max_cone_excess: float   # max(|u|/sigma) - 1 over intervals with thrust
    max_slack_gap: float     # max (sigma - |u|)/sigma: > 0 means the relaxation was not tight
    thrust_min_excess: float  # max (T_min - T)/T_min over intervals, from the linearised bound
    solve_time_s: float
    lp_time_s: float = 0.0   # time inside the LP solver (last iteration), excluding Python set-up
    iterations: int = 0
    tf_evaluations: list[tuple[float, float]] = field(default_factory=list)


def cone_directions(max_tilt_rad: float, spacing_rad: float = math.radians(3.0)) -> np.ndarray:
    """Unit vectors covering the cap of directions within max_tilt + spacing of +z, rings
    `spacing` apart, points on each ring at most `spacing` apart. Any direction in the
    cap is within about spacing/sqrt(2) of one of them."""
    dirs = [np.array([0.0, 0.0, 1.0])]
    phi = spacing_rad
    while phi <= max_tilt_rad + spacing_rad + 1e-12:
        n = max(3, math.ceil(2.0 * math.pi * math.sin(phi) / spacing_rad))
        for k in range(n):
            psi = 2.0 * math.pi * k / n
            dirs.append(np.array([math.sin(phi) * math.cos(psi), math.sin(phi) * math.sin(psi), math.cos(phi)]))
        phi += spacing_rad
    return np.array(dirs)


def solve_fixed_tf(p: Problem, tf: float, n: int = 40, iterations: int = 3,
                   m_ref: np.ndarray | None = None) -> Solution | None:
    """Minimum-propellant trajectory for a given final time; None if infeasible."""
    e = p.engine
    dt = tf / n
    c = e.c
    pa = e.pressure * e.exit_area
    dirs = cone_directions(p.max_tilt_rad)
    g = np.array([0.0, 0.0, -p.g])
    if m_ref is None:
        # Reference mass: burning at the average of the thrust bounds.
        mdot = e.mass_flow(0.5 * (e.t_min + e.t_max))
        m_ref = np.maximum(p.m0 - mdot * dt * np.arange(n + 1), p.m_min)
    t0 = time.perf_counter()
    sol = None
    for it in range(iterations):
        sol = _solve_lp(p, tf, n, dt, c, pa, dirs, g, m_ref)
        if sol is None:
            return None
        sol.iterations = it + 1
        if np.max(np.abs(sol.m - m_ref)) < 1e-3 * p.m0:
            break
        m_ref = sol.m.copy()
    assert sol is not None
    sol.solve_time_s = time.perf_counter() - t0
    return sol


def _solve_lp(p: Problem, tf: float, n: int, dt: float, c: float, pa: float, dirs: np.ndarray,
              g: np.ndarray, m_ref: np.ndarray) -> Solution | None:
    e = p.engine
    # Variable layout: for k in 0..n: r(3) v(3) z(1); then for k in 0..n-1: u(3) sigma(1).
    ns, nu = 7, 4
    nx = ns * (n + 1)
    soft = p.soft_terminal_weight is not None
    i_slack = nx + nu * n            # 6 positive and 6 negative terminal slacks when soft
    nvar = nx + nu * n + (12 if soft else 0)
    k = np.arange(n)
    ir = ns * k            # r_k
    iv = ns * k + 3        # v_k
    iz = ns * k + 6        # z_k
    iu = nx + nu * k       # u_k
    isg = nx + nu * k + 3  # sigma_k
    rows, cols, vals = [], [], []
    b_eq = []
    row = 0

    def add(r_idx, c_idx, v):
        rows.append(np.broadcast_to(r_idx, np.shape(c_idx)).ravel())
        cols.append(np.asarray(c_idx).ravel())
        vals.append(np.broadcast_to(v, np.shape(c_idx)).ravel().astype(float))

    # Dynamics (vectorised over k, one block per axis j).
    for j in range(3):
        rr = row + np.arange(n)          # r_{k+1} = r_k + v_k dt + 0.5 (u_k + g) dt^2
        add(rr, ir + ns + j, 1.0)
        add(rr, ir + j, -1.0)
        add(rr, iv + j, -dt)
        add(rr, iu + j, -0.5 * dt * dt)
        b_eq.append(np.full(n, 0.5 * g[j] * dt * dt))
        row += n
        rv = row + np.arange(n)          # v_{k+1} = v_k + (u_k + g) dt
        add(rv, iv + ns + j, 1.0)
        add(rv, iv + j, -1.0)
        add(rv, iu + j, -dt)
        b_eq.append(np.full(n, g[j] * dt))
        row += n
    rz = row + np.arange(n)              # z_{k+1} = z_k - (sigma_k / c + pA / (c m_ref)) dt
    add(rz, iz + ns, 1.0)
    add(rz, iz, -1.0)
    add(rz, isg, dt / c)
    b_eq.append(-pa / (c * 0.5 * (m_ref[:-1] + m_ref[1:])) * dt)
    row += n
    # Initial state and final position/velocity.
    fixed = [(j, p.r0[j]) for j in range(3)] + [(3 + j, p.v0[j]) for j in range(3)] + [(6, math.log(p.m0))]
    for col, val in fixed:
        add(np.array([row]), np.array([col]), 1.0)
        b_eq.append(np.array([val]))
        row += 1
    target = [(ns * n + j, p.r_f[j]) for j in range(3)] + [(ns * n + 3 + j, p.v_f[j]) for j in range(3)]
    for i, (col, val) in enumerate(target):
        add(np.array([row]), np.array([col]), 1.0)
        if soft:  # x_N - e+ + e- = target
            add(np.array([row]), np.array([i_slack + i]), -1.0)
            add(np.array([row]), np.array([i_slack + 6 + i]), 1.0)
        b_eq.append(np.array([val]))
        row += 1
    from scipy.sparse import coo_matrix
    a_eq = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(row, nvar)).tocsr()
    b_eq = np.concatenate(b_eq)

    rows, cols, vals, b_ub = [], [], [], []
    row = 0
    nd = len(dirs)
    # Cone facets: d . u_k - sigma_k <= 0, for every direction and interval.
    kk = np.repeat(k, nd)
    dd = np.tile(np.arange(nd), n)
    rf = row + np.arange(n * nd)
    for j in range(3):
        add(rf, iu[kk] + j, dirs[dd, j])
    add(rf, isg[kk], -1.0)
    b_ub.append(np.zeros(n * nd))
    row += n * nd
    rp = row + k                          # pointing: cos(theta) sigma - u_z <= 0
    add(rp, isg, math.cos(p.max_tilt_rad))
    add(rp, iu + 2, -1.0)
    b_ub.append(np.zeros(n))
    row += n
    zr = np.log(0.5 * (m_ref[:-1] + m_ref[1:]))
    ez = np.exp(-zr)
    rl = row + k                          # rho1 e^-z0 (1 - (z - z0)) - sigma <= 0, z mid-interval
    add(rl, isg, -1.0)
    add(rl, iz, -0.5 * e.t_min * ez)
    add(rl, iz + ns, -0.5 * e.t_min * ez)
    b_ub.append(-e.t_min * ez * (1.0 + zr))
    row += n
    rh = row + k                          # sigma - rho2 e^-z0 (1 - (z - z0)) <= 0
    add(rh, isg, 1.0)
    add(rh, iz, 0.5 * e.t_max * ez)
    add(rh, iz + ns, 0.5 * e.t_max * ez)
    b_ub.append(e.t_max * ez * (1.0 + zr))
    row += n
    if p.thrust_rate_max is not None and n > 1:
        # |T_{k+1} - T_k| <= Tdot_max dt, with T = sigma m_ref (mid-interval reference mass).
        mm = 0.5 * (m_ref[:-1] + m_ref[1:])
        kk2 = np.arange(n - 1)
        for sign in (1.0, -1.0):
            rr2 = row + kk2
            add(rr2, isg[kk2 + 1], sign * mm[kk2 + 1])
            add(rr2, isg[kk2], -sign * mm[kk2])
            b_ub.append(np.full(n - 1, p.thrust_rate_max * dt))
            row += n - 1
    if p.thrust_rate_max is not None and p.thrust_initial is not None:
        # |T_0 - T_now| <= Tdot_max dt (the engine cannot jump to the plan's first value).
        mm0 = 0.5 * (m_ref[0] + m_ref[1])
        for sign in (1.0, -1.0):
            add(np.array([row]), np.array([isg[0]]), sign * mm0)
            b_ub.append(np.array([p.thrust_rate_max * dt + sign * p.thrust_initial]))
            row += 1
    a_ub = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(row, nvar)).tocsr()
    b_ub = np.concatenate(b_ub)

    lo = np.full(nvar, -np.inf)
    hi = np.full(nvar, np.inf)
    lo[ns * np.arange(n + 1) + 2] = p.r_f[2]      # stay above the landing height
    lo[ns * np.arange(n + 1) + 6] = math.log(p.m_min)
    hi[ns * np.arange(n + 1) + 6] = math.log(p.m0)
    lo[isg] = 0.0
    cost = np.zeros(nvar)
    cost[ns * n + 6] = -1.0
    if soft:
        lo[i_slack:i_slack + 12] = 0.0
        cost[i_slack:i_slack + 12] = p.soft_terminal_weight
    t_lp = time.perf_counter()
    res = linprog(cost, A_ub=a_ub, b_ub=b_ub, A_eq=a_eq, b_eq=b_eq, bounds=np.column_stack([lo, hi]), method="highs")
    t_lp = time.perf_counter() - t_lp
    if res.status != 0:
        return None
    x = res.x
    r = x[:nx].reshape(n + 1, ns)[:, 0:3]
    v = x[:nx].reshape(n + 1, ns)[:, 3:6]
    m = np.exp(x[:nx].reshape(n + 1, ns)[:, 6])
    uu = x[nx:nx + nu * n].reshape(n, nu)
    u, sg = uu[:, :3], uu[:, 3]
    un = np.linalg.norm(u, axis=1)
    on = sg > 1e-9
    thrust = un * 0.5 * (m[:-1] + m[1:])
    return Solution(
        tf=tf, t=np.linspace(0.0, tf, n + 1), r=r.copy(), v=v.copy(), m=m, u=u.copy(), sigma=sg.copy(),
        fuel_kg=float(m[0] - m[-1]),
        max_cone_excess=float(np.max(un[on] / sg[on]) - 1.0) if on.any() else 0.0,
        max_slack_gap=float(np.max((sg[on] - un[on]) / sg[on])) if on.any() else 0.0,
        thrust_min_excess=float(np.max((e.t_min - thrust) / e.t_min)),
        solve_time_s=0.0, lp_time_s=t_lp)


def solve(p: Problem, n: int = 40, tf_lo: float | None = None, tf_hi: float | None = None,
          tol_s: float = 0.05) -> Solution | None:
    """Minimum propellant over the final time (golden-section search; the propellant is
    unimodal in tf for this problem in every case tried). None if nothing is feasible."""
    e = p.engine
    speed = float(np.linalg.norm(p.v0))
    height = float(p.r0[2] - p.r_f[2])
    if tf_lo is None:
        # A lower bound: stopping the speed at full thrust against gravity.
        a_max = e.t_max / p.m0 - p.g
        tf_lo = max(0.5, (speed + math.sqrt(max(0.0, 2.0 * a_max * height))) / (a_max + p.g) * 0.5)
    if tf_hi is None:
        tf_hi = (p.m0 - p.m_min) / e.mass_flow(e.t_min) * 0.999  # hover at minimum thrust until empty
    evaluations: list[tuple[float, float]] = []
    cache: dict[float, Solution | None] = {}
    t_start = time.perf_counter()

    def fuel(tf: float) -> float:
        if tf not in cache:
            cache[tf] = solve_fixed_tf(p, tf, n)
            evaluations.append((tf, cache[tf].fuel_kg if cache[tf] else math.inf))
        s = cache[tf]
        return s.fuel_kg if s is not None else math.inf

    # Coarse scan for a feasible bracket, then golden-section refinement.
    grid = np.linspace(tf_lo, tf_hi, 12)
    vals = [fuel(float(t)) for t in grid]
    if not np.isfinite(vals).any():
        return None
    i = int(np.argmin(vals))
    a = float(grid[max(i - 1, 0)])
    b = float(grid[min(i + 1, len(grid) - 1)])
    phi = (math.sqrt(5.0) - 1.0) / 2.0
    x1, x2 = b - phi * (b - a), a + phi * (b - a)
    f1, f2 = fuel(x1), fuel(x2)
    while b - a > tol_s:
        if f1 <= f2:
            b, x2, f2 = x2, x1, f1
            x1 = b - phi * (b - a)
            f1 = fuel(x1)
        else:
            a, x1, f1 = x1, x2, f2
            x2 = a + phi * (b - a)
            f2 = fuel(x2)
    best = min((s for s in cache.values() if s is not None), key=lambda s: s.fuel_kg)
    best.tf_evaluations = sorted(evaluations)
    best.solve_time_s = time.perf_counter() - t_start
    return best


def replay(p: Problem, s: Solution, h: float = 1e-3, drag=None, thrust_scale: float = 1.0) -> dict:
    """Fly the planned thrust-acceleration profile open loop on a point mass (RK4, step h),
    optionally with drag(r, v) -> force (N) and a thrust error (thrust_scale). The
    commanded thrust is u_k m(t); the engine delivers thrust_scale times it; the mass flow
    follows the delivered thrust (M-5)."""
    e = p.engine
    g = np.array([0.0, 0.0, -p.g])

    def deriv(t, y):
        k = min(int(t / (s.tf / len(s.u))), len(s.u) - 1)
        r, v, m = y[:3], y[3:6], y[6]
        thrust = thrust_scale * s.u[k] * m
        f = thrust + (drag(r, v) if drag else 0.0)
        return np.concatenate([v, f / m + g, [-e.mass_flow(np.linalg.norm(thrust))]])

    y = np.concatenate([p.r0, p.v0, [p.m0]])
    t = 0.0
    steps = int(round(s.tf / h))
    for _ in range(steps):
        k1 = deriv(t, y)
        k2 = deriv(t + h / 2, y + h / 2 * k1)
        k3 = deriv(t + h / 2, y + h / 2 * k2)
        k4 = deriv(t + h, y + h * k3)
        y = y + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        t += h
    return {"r": y[:3], "v": y[3:6], "m": y[6], "fuel_kg": p.m0 - y[6]}


def vertical_bang_bang(h0: float, v0: float, m0: float, e: Engine, g: float = G0) -> dict:
    """Reference solution for checking the optimiser (1-D, vertical, engine always on):
    the minimum-propellant soft landing is minimum thrust for t1, then maximum thrust
    for t2 (one switch; Pontryagin's principle, as for the lunar soft-landing problem of
    Meditch, IEEE TAC 1964). t1, t2 found so that h = 0 and v = 0 together, with the
    rocket equation integrated by SciPy's DOP853 at tight tolerance."""
    from scipy.integrate import solve_ivp
    from scipy.optimize import fsolve

    def fly(t1: float, t2: float) -> np.ndarray:
        def phase(y0, thrust, dur):
            mdot = e.mass_flow(thrust)
            f = lambda t, y: [y[1], thrust / y[2] - g, -mdot]
            return solve_ivp(f, (0.0, dur), y0, method="DOP853", rtol=1e-12, atol=1e-10).y[:, -1]
        y = phase([h0, v0, m0], e.t_min, max(t1, 0.0))
        return phase(y, e.t_max, max(t2, 0.0))

    def resid(x):
        y = fly(*x)
        return [y[0], y[1]]

    # Initial guess: stop with full thrust from the start.
    a = e.t_max / m0 - g
    t2g = -v0 / a
    t1, t2 = fsolve(resid, [max(0.1, (h0 - v0 * v0 / (2 * a)) / max(1.0, -v0)), t2g], xtol=1e-12)
    y = fly(t1, t2)
    return {"t1": float(t1), "t2": float(t2), "tf": float(t1 + t2), "fuel_kg": float(m0 - y[2]),
            "residual": (float(y[0]), float(y[1]))}

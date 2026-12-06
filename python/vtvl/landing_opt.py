"""DC-3a stage 1: the booster's landing burn planned by optimisation (docs/specs/DC3A_OPTIMISED_LANDING_GUIDANCE.md,
approved 2026-12-03). ANALYSIS, HYPOTHETICAL VEHICLES (E3); the thrust cone, glide-slope cone, planning margin and
node count are UNRESOLVED placeholders. A burn found here is "a burn exists", not success (DC3a-06): success needs
the 6-DoF flight of stage 2. Reaching the approach gate is not capture.

The problem (DC3a-03), from a state on the flown 6-DoF glide, ignition at that state:
    maximise the mass at the end, free burn time T,
    point-mass dynamics in ECI: J2 gravity, USSA-1976 drag on the air-relative velocity (recovery.py's model),
    thrust F with throttle |F| / F_avail(p) in [throttle_min, throttle_max] and |F| / m <= max_accel_g g0,
    mass flow |F| / (g0 Isp(p)), the direction within `cone_deg` of the gate's local up,
    the direction turning at most turn_rate per second (from the body axis at ignition), staying above the
    glide-slope cone toward the gate, the mass at the end >= dry, and ending inside the gate box shrunk by
    `margin` (S-08 box, tower frame, ground-relative velocity).
The method (DC3a-04): trapezoidal direct collocation on N intervals, solved by SciPy (SLSQP; trust-constr as the
cross-check), from several first guesses; every plan is replayed by an independent DOP853 integration of the
planned throttle and direction (recovery.rhs's physics), which must end inside the full gate box.

    python -m vtvl.landing_opt --exe PATH --out DIR --rbc DIR [--jobs N] [--cases ...] [--nodes 40]
        [--cone-sensitivity CASE ...]
    --rbc: the folder holding the RB-c candidate folders (R1800_S750, R2200_S500_run1: vehicle.toml, separation.json)

Writes DIR/tracks/*.csv (the 6-DoF glides), DIR/cases/*.json and DIR/dc3a_stage1.json / .md (generated: archive
outside the repository). A rerun skips finished cases. About 3 hours on two cores.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import subprocess
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Callable

import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import minimize

from vtvl import recovery as rc
from vtvl.ascent import G0, atmosphere, gravity, isp_at_pressure

LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLES (E3): DC-3a stage 1, optimised landing burn planned offline from the "
         "flown 6-DoF glide; cone, glide slope, margin and node count are UNRESOLVED placeholders; a planned burn is "
         "not success (stage 2 flies it in 6-DoF); reaching the approach gate is not capture")
CONE_DEG = 30.0           # DC3a-03 placeholder (UNRESOLVED)
GLIDE_SLOPE_DEG = 5.0     # DC3a-03 placeholder (UNRESOLVED)
MARGIN = 0.5              # planning box = this fraction of the S-08 box (UNRESOLVED placeholder)
NODES = 40                # DC3a-04 placeholder (UNRESOLVED); checked at 2N and 4N


# --- The model the planner sees ------------------------------------------------------------------

@dataclass
class Model:
    """Everything the collocation needs; `ext(t, r, v, m)` is the acceleration without thrust (ECI)."""
    ext: Callable
    f_avail: Callable          # r -> full thrust available [N]
    isp: Callable              # r -> Isp [s]
    frame: Callable            # t -> (up, east, north) at the gate (ECI unit vectors)
    gate_eci: Callable         # t -> the gate point (ECI)
    final: Callable            # (t, x) -> (horizontal pos, vertical pos, horizontal speed, vertical speed)
    box: tuple                 # the four limits of `final` (|.| <=), the planning box
    margin_fraction: float     # planning box / S-08 box
    slope: Callable | None     # (t, r) -> height above the gate - tan(slope) x horizontal distance (>= 0)
    throttle_min: float
    throttle_max: float
    accel_max: float           # thrust acceleration limit [m/s^2]
    dry: float
    cone_deg: float
    turn_rate_deg: float
    axis0: np.ndarray          # the body axis at ignition (ECI unit vector)
    aero: Callable | None = None       # S2b-01: (t, r, v, m, u) -> (acceleration, alpha [rad], q [Pa]); ext has no drag
    alpha_max_deg: float = 10.0        # S2b-02 (with aero): the limit while q >= q_limit
    q_limit_pa: float = 2000.0         # S2b-02 (UNRESOLVED)


def aero6(b: rc.Booster, body, env: rc.Environment = rc.NOMINAL):
    """S2b-01: the RB-a 6-DoF aerodynamic force with the body axis along the thrust direction u: q S CA along the
    body axis, q S CN_alpha alpha against the air velocity's component across the body. Returns a function
    (t, r, v, m, u) -> (acceleration [m/s^2], alpha [rad], q [Pa])."""
    S = b.area

    def f(t, r, v, m, u):
        p, rho, a_s = atmosphere(max(rc.height(r), -1e3))
        rho *= env.density_scale
        va = rc.v_air(env, np.concatenate([r, v]))
        V = float(np.linalg.norm(va))
        if rho <= 0.0 or V <= 0.0:
            return np.zeros(3), 0.0, 0.0
        q = 0.5 * rho * V * V
        mach = V / a_s
        wx = float(va @ u)                       # the body-frame air velocity: along the axis, and across it
        perp = va - wx * u
        wp = float(np.linalg.norm(perp))
        alpha = math.atan2(wp, abs(wx))
        force = -q * S * body.ca.at(mach) * np.sign(wx) * u
        if wp > 0.0:
            force = force - q * S * body.cn_alpha.at(mach) * alpha * perp / wp
        return force / m, alpha, q

    return f


def booster_model(b: rc.Booster, site: rc.Site, tol: rc.GateTolerance, axis0, margin: float = MARGIN,
                  cone_deg: float = CONE_DEG, slope_deg: float | None = GLIDE_SLOPE_DEG,
                  env: rc.Environment = rc.NOMINAL, body=None) -> Model:
    """`body` (a booster6dof.Body): plan with the 6-DoF aerodynamics and the angle-of-attack limit (S2b-01/02);
    None: drag along the air velocity (stage 1)."""
    f = rc.make_frames(site)
    mfull = b.mdot(b.landing_fraction)

    def ext(t, r, v, m):
        h = rc.height(r)
        _, rho, _ = atmosphere(max(h, -1e3))
        rho *= env.density_scale
        a = gravity(r)
        if rho > 0.0 and body is None:
            vr = rc.v_air(env, np.concatenate([r, v]))
            a = a - 0.5 * rho * np.linalg.norm(vr) * b.cd * b.area / m * vr
        return a

    def press(r):
        return atmosphere(max(rc.height(r), -1e3))[0]

    def frame(t):
        return rc.ecef_to_eci(f.tu, t), rc.ecef_to_eci(f.te, t), rc.ecef_to_eci(f.tn, t)

    def gate_eci(t):
        return rc.ecef_to_eci(f.gate, t)

    def final(t, x):
        d = rc.eci_to_ecef(x[:3], t) - f.gate
        w = rc.ground_velocity_ecef(x, t)
        return np.array([math.hypot(d @ f.te, d @ f.tn), d @ f.tu, math.hypot(w @ f.te, w @ f.tn), w @ f.tu])

    slope = None
    if slope_deg is not None:
        ts = math.tan(math.radians(slope_deg))

        def slope(t, r):          # apex at the bottom of the gate box (the box allows that much below the gate)
            d = rc.eci_to_ecef(r, t) - f.gate
            return d @ f.tu + tol.vertical_position - ts * math.hypot(d @ f.te, d @ f.tn)

    box = tuple(margin * x for x in (tol.horizontal_position, tol.vertical_position, tol.horizontal_speed,
                                     tol.vertical_speed))
    return Model(ext, lambda r: mfull * G0 * isp_at_pressure(b.isp_sl, b.isp_vac, press(r)),
                 lambda r: isp_at_pressure(b.isp_sl, b.isp_vac, press(r)), frame, gate_eci, final, box, margin, slope,
                 b.throttle_min,
                 b.throttle_max, b.max_accel_g * G0, b.dry, cone_deg, b.turn_rate_deg, np.asarray(axis0, float),
                 aero6(b, body, env) if body is not None else None)


def flat_model(g: float, f_max: float, isp: float, throttle_min: float, dry: float, box: float = 1e-3,
               accel_max: float = 1e3, cone_deg: float = 30.0, turn_rate_deg: float = 1e3) -> Model:
    """DC3a-07(a) test model: flat ground at the origin, up = +z, constant gravity, no drag, constant Isp; the
    target is the origin at rest (box `box` on every criterion)."""
    up, e, n = np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0])
    return Model(lambda t, r, v, m: np.array([0.0, 0.0, -g]), lambda r: f_max, lambda r: isp,
                 lambda t: (up, e, n), lambda t: np.zeros(3),
                 lambda t, x: np.array([math.hypot(x[0], x[1]), x[2], math.hypot(x[3], x[4]), x[5]]),
                 (box,) * 4, 1.0, None, throttle_min, 1.0, accel_max, dry, cone_deg, turn_rate_deg, up)


# --- Collocation -----------------------------------------------------------------------------------

SX = np.array([1e3, 1e3, 1e3, 1e2, 1e2, 1e2, 1e4])     # state scales (position relative to the start)
ST = 10.0                                              # burn-time scale [s]


@dataclass
class Plan:
    ok: bool
    message: str
    t0: float
    T: float = math.nan
    nodes: int = 0
    x: np.ndarray | None = None          # (N+1, 7) ECI r, v, m
    F: np.ndarray | None = None          # (N+1, 3) thrust [N]
    violation: float = math.inf
    binding: list = field(default_factory=list)
    solver: str = ""

    def t(self) -> np.ndarray:
        return self.t0 + np.linspace(0.0, self.T, self.nodes + 1)


def alpha_room(md: Model, alpha: float, q: float) -> float:
    """S2b-02: the limit minus the angle of attack [rad]; the limit grows by 80 deg as q falls from q_limit to 0."""
    lim = math.radians(md.alpha_max_deg + 80.0 * max(0.0, 1.0 - q / md.q_limit_pa))
    return lim - alpha


class Collocation:
    """Trapezoidal collocation. Controls per node: throttle (a simple bound) and the tilt of the thrust from the
    gate's local up as two angles toward east and north [rad] (the cone is |tilt| <= cone)."""

    def __init__(self, model: Model, t0: float, x0, nodes: int = NODES):
        self.m, self.t0, self.x0, self.N = model, float(t0), np.asarray(x0, float), int(nodes)
        self.r0 = self.x0[:3].copy()
        self.nx = 7 * self.N + 3 * (self.N + 1) + 1
        self.objective = "mass"

    # z = [states of nodes 1..N (7 each, scaled), (throttle, tilt east, tilt north) of nodes 0..N, T scaled]
    def unpack(self, z):
        N = self.N
        X = np.empty((N + 1, 7))
        X[0] = self.x0
        Xs = z[: 7 * N].reshape(N, 7) * SX
        X[1:, :3] = self.r0 + Xs[:, :3]
        X[1:, 3:6] = Xs[:, 3:6]
        X[1:, 6] = self.x0[6] + Xs[:, 6]
        C = z[7 * N: 7 * N + 3 * (N + 1)].reshape(N + 1, 3)
        return X, C, z[-1] * ST

    def pack(self, X, C, T):
        Xs = np.array(X[1:], float)
        Xs[:, :3] -= self.r0
        Xs[:, 6] -= self.x0[6]
        return np.concatenate([(Xs / SX).ravel(), np.asarray(C, float).ravel(), [T / ST]])

    def direction(self, t, c):
        up, e, n = self.m.frame(t)
        a = math.hypot(c[1], c[2])
        return math.cos(a) * up + np.sinc(a / math.pi) * (c[1] * e + c[2] * n)

    def thrust(self, t, x, c):
        return c[0] * self.m.f_avail(x[:3]) * self.direction(t, c)

    def f(self, t, x, c):
        r, v, m = x[:3], x[3:6], x[6]
        F = self.thrust(t, x, c)
        a = self.m.ext(t, r, v, m) + F / m
        if self.m.aero is not None:
            a = a + self.m.aero(t, r, v, m, self.direction(t, c))[0]
        return np.concatenate([v, a, [-c[0] * self.m.f_avail(r) / (G0 * self.m.isp(r))]])

    def cons(self, z):
        """(equalities, inequalities >= 0), scaled."""
        X, C, T = self.unpack(z)
        md, N = self.m, self.N
        h = T / N
        ts = self.t0 + h * np.arange(N + 1)
        fs = [self.f(ts[k], X[k], C[k]) for k in range(N + 1)]
        eq = [((X[k + 1] - X[k] - 0.5 * h * (fs[k] + fs[k + 1])) / SX) for k in range(N)]
        ineq = []
        cone = math.radians(md.cone_deg)
        turn = math.radians(md.turn_rate_deg) * h
        for k in range(N + 1):
            fa = md.f_avail(X[k, :3])
            ineq += [(md.accel_max - C[k, 0] * fa / X[k, 6]) / G0, (cone**2 - C[k, 1]**2 - C[k, 2]**2) * 10.0]
            prev = md.axis0 if k == 0 else self.direction(ts[k - 1], C[k - 1])
            ineq.append((self.direction(ts[k], C[k]) @ prev - math.cos(min(turn, math.pi))) * 1e3)
            if md.slope is not None and 1 <= k < N:
                ineq.append(md.slope(ts[k], X[k, :3]) / 100.0)
            if md.aero is not None:
                _, al, q = md.aero(ts[k], X[k, :3], X[k, 3:6], X[k, 6], self.direction(ts[k], C[k]))
                ineq.append(alpha_room(md, al, q) * 10.0)
        ineq.append((X[-1, 6] - md.dry) / 1e4)
        fin = md.final(ts[-1], X[-1])
        for val, lim in zip(fin, md.box):
            ineq += [(lim - val) / lim, (lim + val) / lim]
        return np.concatenate(eq), np.array(ineq)

    def row_nodes(self) -> tuple[list, list]:
        """For each equality and inequality row, the nodes it depends on (besides T), in cons() order."""
        N = self.N
        eq = [(k, k + 1) for k in range(N) for _ in range(7)]
        iq = []
        for k in range(N + 1):
            iq += [(k,)] * 2 + [(k,) if k == 0 else (k - 1, k)]
            if self.m.slope is not None and 1 <= k < N:
                iq.append((k,))
            if self.m.aero is not None:
                iq.append((k,))
        iq += [(N,)] * 9
        return eq, iq

    def var(self, n: int, s: int) -> int | None:
        """Index in z of node n's slot s (0-6 state, 7-9 controls); None for node 0's fixed state."""
        if s < 7:
            return None if n == 0 else 7 * (n - 1) + s
        return 7 * self.N + 3 * n + (s - 7)

    def jac(self, z, base=None, eps: float = 1e-7):
        """Forward-difference Jacobians of (eq, ineq), grouped: nodes three apart are perturbed together (each row
        depends on at most two consecutive nodes and T), so 31 evaluations instead of one per variable."""
        e0, i0 = base if base is not None else self.cons(z)
        Je, Ji = np.zeros((len(e0), self.nx)), np.zeros((len(i0), self.nx))
        if not hasattr(self, "_rows"):
            self._rows = self.row_nodes()
        rn_e, rn_i = self._rows
        for colour in range(3):
            for s in range(10):
                zz = z.copy()
                cols = {}
                for n in range(colour, self.N + 1, 3):
                    j = self.var(n, s)
                    if j is not None:
                        zz[j] += eps
                        cols[n] = j
                if not cols:
                    continue
                e1, i1 = self.cons(zz)
                de, di = (e1 - e0) / eps, (i1 - i0) / eps
                for J, d, rn in ((Je, de, rn_e), (Ji, di, rn_i)):
                    for r, nodes in enumerate(rn):
                        for n in nodes:
                            if n in cols:
                                J[r, cols[n]] = d[r]
        zz = z.copy()
        zz[-1] += eps
        e1, i1 = self.cons(zz)
        Je[:, -1], Ji[:, -1] = (e1 - e0) / eps, (i1 - i0) / eps
        return Je, Ji

    def bounds(self):
        md = self.m
        lo = [-np.inf] * (7 * self.N)
        hi = [np.inf] * (7 * self.N)
        for _ in range(self.N + 1):
            lo += [md.throttle_min, -np.inf, -np.inf]
            hi += [md.throttle_max, np.inf, np.inf]
        return np.array(lo + [0.2]), np.array(hi + [20.0])     # burn time 2 to 200 s

    def simulate(self, T: float, law) -> np.ndarray:
        """A dynamically consistent first guess: fly `law(t, x) -> controls` with RK4 on the node grid
        (two substeps per interval) and pack the result."""
        N = self.N
        h = T / N
        X = np.empty((N + 1, 7))
        C = np.empty((N + 1, 3))
        X[0] = self.x0
        for k in range(N + 1):
            C[k] = law(self.t0 + k * h, X[k])
            if k == N:
                break
            x, t = X[k].copy(), self.t0 + k * h
            for _ in range(2):
                hh = h / 2
                k1 = self.f(t, x, C[k])
                k2 = self.f(t + hh / 2, x + hh / 2 * k1, C[k])
                k3 = self.f(t + hh / 2, x + hh / 2 * k2, C[k])
                k4 = self.f(t + hh, x + hh * k3, C[k])
                x = x + hh / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
                t += hh
            X[k + 1] = x
        return self.pack(X, C, T)

    def guess(self, T: float) -> np.ndarray:
        """ZEM/ZEV-style law toward the gate at rest at t0 + T, throttle and tilt clipped to their limits."""
        md = self.m
        cone = math.radians(md.cone_deg)

        def law(t, x):
            tgo = max(self.t0 + T - t, 0.5)
            up, e, n = md.frame(t)
            d = x[:3] - md.gate_eci(t)
            w = x[3:6] - np.cross(rc.OMEGA, x[:3])
            g = md.ext(t, x[:3], x[3:6], x[6])
            acc = -6 * d / tgo**2 - 4 * w / tgo - g
            fa = md.f_avail(x[:3])
            tau = min(max(np.linalg.norm(acc) * x[6] / fa, md.throttle_min), md.throttle_max,
                      md.accel_max * x[6] / fa)
            ah = np.array([acc @ e, acc @ n]) / max(acc @ up, 1e-3)
            tilt = np.arctan(ah)
            if math.hypot(*tilt) > cone:
                tilt *= cone / math.hypot(*tilt)
            return np.array([tau, tilt[0], tilt[1]])

        return self.simulate(T, law)

    def solve(self, z0, method: str = "SLSQP", maxiter: int = 300) -> Plan:
        cache, jcache = {}, {}

        def cc(z):
            key = z.tobytes()
            if key not in cache:
                cache.clear()
                cache[key] = self.cons(z)
            return cache[key]

        def jj(z):
            key = z.tobytes()
            if key not in jcache:
                jcache.clear()
                jcache[key] = self.jac(z, cc(z))
            return jcache[key]

        im = 7 * (self.N - 1) + 6
        if self.objective == "miss":      # diagnostic: the smallest horizontal miss (the box's own limit relaxed)
            idx = list(range(7 * (self.N - 1), 7 * self.N)) + [self.nx - 1]

            def obj(z):
                X, _, T = self.unpack(z)
                return self.m.final(self.t0 + T, X[-1])[0] / 100.0

            def gfun(z):
                g = np.zeros(self.nx)
                f0 = obj(z)
                for j in idx:
                    zz = z.copy()
                    zz[j] += 1e-7
                    g[j] = (obj(zz) - f0) / 1e-7
                return g
        else:
            obj = lambda z: -z[im]                                  # maximise the end mass  # noqa: E731
            g0 = np.zeros(self.nx)
            g0[im] = -1.0
            gfun = lambda z: g0                                     # noqa: E731
        lo, hi = self.bounds()
        z0 = np.clip(z0, lo, hi)
        if method == "SLSQP":
            res = minimize(obj, z0, jac=gfun, method="SLSQP", bounds=list(zip(
                [None if not np.isfinite(a) else a for a in lo], [None if not np.isfinite(a) else a for a in hi])),
                           constraints=[{"type": "eq", "fun": lambda z: cc(z)[0], "jac": lambda z: jj(z)[0]},
                                        {"type": "ineq", "fun": lambda z: cc(z)[1], "jac": lambda z: jj(z)[1]}],
                           options={"maxiter": maxiter, "ftol": 1e-9})
        else:
            from scipy.optimize import Bounds, NonlinearConstraint
            ne, ni = len(cc(z0)[0]), len(cc(z0)[1])
            res = minimize(obj, z0, jac=gfun, method="trust-constr", bounds=Bounds(lo, hi),
                           constraints=[NonlinearConstraint(lambda z: cc(z)[0], np.zeros(ne), np.zeros(ne),
                                                            jac=lambda z: jj(z)[0]),
                                        NonlinearConstraint(lambda z: cc(z)[1], np.zeros(ni), np.full(ni, np.inf),
                                                            jac=lambda z: jj(z)[1])],
                           options={"maxiter": maxiter * 5, "gtol": 1e-8, "xtol": 1e-10})
        z = np.clip(res.x, lo, hi)
        X, C, T = self.unpack(z)
        eq, iq = self.cons(z)
        viol = max(float(np.max(np.abs(eq))), float(-min(0.0, np.min(iq))))
        ts = self.t0 + np.linspace(0.0, T, self.N + 1)
        F = np.array([self.thrust(t, x, c) for t, x, c in zip(ts, X, C)])
        return Plan(bool(viol < 1e-6), str(res.message), self.t0, T, self.N, X, F, viol, self.binding(z, C), method)

    def binding(self, z, C) -> list[str]:
        """The limits at or past their bound at the solution (for the report)."""
        _, iq = self.cons(z)
        md = self.m
        names = []
        if np.any(C[:, 0] <= md.throttle_min + 1e-6):
            names.append("throttle min")
        if np.any(C[:, 0] >= md.throttle_max - 1e-6):
            names.append("throttle max")
        k = 0
        for n in range(self.N + 1):
            slope = md.slope is not None and 1 <= n < self.N
            row = ["4 g", "thrust cone", "turn rate"] + (["glide slope"] if slope else []) + (
                ["angle of attack"] if md.aero is not None else [])
            for nm in row:
                if iq[k] < 1e-6 and nm not in names:
                    names.append(nm)
                k += 1
        if iq[k] < 1e-6:
            names.append("dry mass")
        k += 1
        for nm in ("gate horizontal position", "gate vertical position", "gate horizontal speed",
                   "gate vertical speed"):
            if min(iq[k], iq[k + 1]) < 1e-6:
                names.append(nm)
            k += 2
        return names


def plan_burn(model: Model, t0: float, x0, nodes: int = NODES, method: str = "SLSQP",
              t_guesses: tuple | None = None) -> Plan:
    """Best plan over several first guesses (DC3a-04); `ok` only if a guess converged to a feasible point."""
    c = Collocation(model, t0, x0, nodes)
    if t_guesses is None:
        d = np.linalg.norm(model.gate_eci(t0) - x0[:3])
        v = max(np.linalg.norm(x0[3:6] - np.cross(rc.OMEGA, x0[:3])), 1.0)
        base = 2.0 * d / v
        t_guesses = tuple(min(max(base * k, 3.0), 150.0) for k in (0.6, 1.0, 1.6))
    best = None
    for T in t_guesses:
        p = c.solve(c.guess(T), method)
        if best is None or (p.ok and (not best.ok or p.x[-1, 6] > best.x[-1, 6])) or (
                not best.ok and not p.ok and p.violation < best.violation):
            best = p
    return best


def refine(model: Model, plan: Plan, nodes: int, method: str = "SLSQP") -> Plan:
    """Re-solve on `nodes` intervals, started from `plan` interpolated onto the new grid (mesh study, DC3a-07b,
    and the trust-constr cross-check)."""
    c = Collocation(model, plan.t0, plan.x[0], nodes)
    s_old = np.linspace(0.0, 1.0, plan.nodes + 1)
    s_new = np.linspace(0.0, 1.0, nodes + 1)
    X = np.column_stack([np.interp(s_new, s_old, plan.x[:, j]) for j in range(7)])
    ts = plan.t()
    old = Collocation(model, plan.t0, plan.x[0], plan.nodes)
    C_old = np.array([controls_of(old, t, x, F) for t, x, F in zip(ts, plan.x, plan.F)])
    C = np.column_stack([np.interp(s_new, s_old, C_old[:, j]) for j in range(3)])
    return c.solve(c.pack(X, C, plan.T), method)


def controls_of(c: Collocation, t, x, F) -> np.ndarray:
    """(throttle, tilt east, tilt north) that give thrust F at (t, x)."""
    up, e, n = c.m.frame(t)
    nf = np.linalg.norm(F)
    u = F / nf
    a = math.acos(min(1.0, max(-1.0, u @ up)))
    h = np.array([u @ e, u @ n])
    hn = np.linalg.norm(h)
    tilt = h / hn * a if hn > 1e-12 else np.zeros(2)
    return np.array([nf / c.m.f_avail(x[:3]), tilt[0], tilt[1]])


# --- Bounds that prove a start infeasible (DC3a-07d) ---------------------------------------------

def vertical_bounds(model: Model, t0: float, x0, dt: float = 0.01) -> dict:
    """Two one-dimensional bounds on the vertical motion, each giving the burn every advantage it could have:
    TOO LOW: full upward thrust at the 4 g / full-throttle limit, all of the drag upward, from t0: if the
    vertical speed is still downward when the height reaches the bottom of the gate box, no burn can stop in time.
    TOO HIGH: the least upward thrust (minimum throttle, tilted to the cone) and the least drag (from the vertical
    speed alone; the true air speed is at least that): if the booster stops
    above the top of the gate box, no burn reaches it (it cannot hover: it then climbs).
    Heights are above the gate, along its local up; the gate's horizontal offset is ignored (it only adds)."""
    up = model.frame(t0)[0]
    g0 = model.gate_eci(t0)
    h = float((x0[:3] - g0) @ up)
    w = x0[3:6] - np.cross(rc.OMEGA, x0[:3])
    v = float(w @ up)
    out = {"height_above_gate_m": h, "v_up_mps": v}
    cos_c = math.cos(math.radians(model.cone_deg))
    lo_box, hi_box = model.box[1] / model.margin_fraction, model.box[1] / model.margin_fraction
    for kind in ("too_low", "too_high"):
        hh, vv, m, t = h, v, float(x0[6]), t0
        r = x0[:3].copy()
        stopped_at = None
        for _ in range(int(200 / dt)):
            r = g0 + up * hh
            fa = model.f_avail(r)
            g = float(model.ext(t, r, np.zeros(3) + np.cross(rc.OMEGA, r), m) @ up)    # gravity, no drag
            if kind == "too_low":
                f = min(model.throttle_max * fa, model.accel_max * m)
                still = np.cross(rc.OMEGA, r)                    # at rest over the ground: no drag
                vel = still + (w - up * v) + up * vv              # the start's horizontal speed, this vertical one
                if model.aero is None:
                    drag = float(np.linalg.norm(model.ext(t, r, vel, m) - model.ext(t, r, still, m)))
                else:   # the largest aerodynamic force the S2b-02 limit allows, all of it upward
                    drag = aero_bound(model, t, r, vel, m)
                a = f / m + drag + g
                mdot = f / (G0 * model.isp(r))
            else:
                f = model.throttle_min * fa
                still = np.cross(rc.OMEGA, r)                    # drag from the vertical speed alone (a lower bound)
                drag = float(np.linalg.norm(model.ext(t, r, still + up * vv, m) - model.ext(t, r, still, m)))
                a = f * cos_c / m + drag + g
                mdot = f / (G0 * model.isp(r))
            vv += a * dt
            hh += vv * dt
            m -= mdot * dt
            t += dt
            if vv >= 0.0:
                stopped_at = hh
                break
            if hh < -lo_box - 50.0:
                break
        if kind == "too_low":
            out["too_low"] = stopped_at is None or stopped_at < -lo_box
            out["max_effort_stop_height_m"] = stopped_at
        else:
            # With the 6-DoF aerodynamics the normal force can push down on a tilted body: no lower bound is
            # used, so "too high" is never claimed (S2b; the solver decides).
            out["too_high"] = model.aero is None and stopped_at is not None and stopped_at > hi_box
            out["min_effort_stop_height_m"] = stopped_at
    return out


def aero_bound(model: Model, t, r, v, m) -> float:
    """The largest aerodynamic acceleration any body direction can give within the angle-of-attack limit."""
    va = rc.v_air(rc.NOMINAL, np.concatenate([r, v]))
    V = float(np.linalg.norm(va))
    if V <= 0.0:
        return 0.0
    e = -va / V
    _, _, q = model.aero(t, r, v, m, e)
    al = min(math.pi / 2, alpha_room(model, 0.0, q))
    p = np.cross(e, [0.0, 0.0, 1.0])
    p /= np.linalg.norm(p)
    return float(np.linalg.norm(model.aero(t, r, v, m, math.cos(al) * e + math.sin(al) * p)[0]))



def closest_miss(model: Model, t0: float, x0, nodes: int = 20, t_guesses=None) -> Plan:
    """S2b diagnostic: every limit kept except the gate's horizontal position, the horizontal miss at the end
    minimised. Tells how far short the burn falls when no burn reaches the gate (not a success criterion)."""
    md = replace(model, box=(1e6,) + tuple(model.box[1:]), slope=None)   # the slope is about the gate itself
    c = Collocation(md, t0, x0, nodes)
    c.objective = "miss"
    if t_guesses is None:
        d = np.linalg.norm(model.gate_eci(t0) - x0[:3])
        v = max(np.linalg.norm(x0[3:6] - np.cross(rc.OMEGA, x0[:3])), 1.0)
        t_guesses = tuple(min(max(2.0 * d / v * k, 3.0), 150.0) for k in (0.6, 1.0, 1.6))
    best = None
    for T in t_guesses:
        p = c.solve(c.guess(T))
        miss = md.final(p.t()[-1], p.x[-1])[0]
        if best is None or (p.ok and (not best[0].ok or miss < best[1])):
            best = (p, miss)
    return best[0]

# --- Independent replay --------------------------------------------------------------------------

def replay(b: rc.Booster, plan: Plan, env: rc.Environment = rc.NOMINAL, body=None):
    """Fly the plan's throttle (linear between nodes) and direction (normalised linear) with recovery.rhs-equivalent
    physics: thrust = throttle x F_avail(p) at the flown pressure, J2, drag. With `body`, the 6-DoF aerodynamics
    with the body axis along the thrust (S2b-05 c) instead of the drag. Returns (t, y)."""
    aero = aero6(b, body, env) if body is not None else None
    ts = plan.t()
    fa = np.array([b.mdot(b.landing_fraction) * G0 * isp_at_pressure(b.isp_sl, b.isp_vac,
                                                                    atmosphere(max(rc.height(x[:3]), -1e3))[0])
                   for x in plan.x])
    tau = np.linalg.norm(plan.F, axis=1) / fa
    U = plan.F / np.linalg.norm(plan.F, axis=1)[:, None]

    def rhs(t, y):
        k = min(max(int(np.searchsorted(ts, t) - 1), 0), len(ts) - 2)
        s = (t - ts[k]) / (ts[k + 1] - ts[k])
        u = (1 - s) * U[k] + s * U[k + 1]
        u /= np.linalg.norm(u)
        th = (1 - s) * tau[k] + s * tau[k + 1]
        r, v, m = y[:3], y[3:6], y[6]
        p, rho, _ = atmosphere(max(rc.height(r), -1e3))
        rho *= env.density_scale
        isp = isp_at_pressure(b.isp_sl, b.isp_vac, p)
        f = th * b.mdot(b.landing_fraction) * G0 * isp
        a = gravity(r) + u * f / m
        if aero is not None:
            a = a + aero(t, r, v, m, u)[0]
        elif rho > 0.0:
            vr = rc.v_air(env, y)
            a = a - 0.5 * rho * np.linalg.norm(vr) * b.cd * b.area / m * vr
        return np.concatenate([v, a, [-f / (G0 * isp)]])

    sol = solve_ivp(rhs, (ts[0], ts[-1]), plan.x[0], method="DOP853", rtol=1e-10, atol=1e-7, t_eval=ts)
    if not sol.success:
        raise RuntimeError(sol.message)
    return sol.t[-1], sol.y[:, -1], sol.y.T


def trim_report(plan: Plan, model: Model, b: rc.Booster, body) -> dict:
    """S2b-03: the angle of attack along the plan, and the gimbal angle that would hold the aerodynamic moment
    (engine at the base: lever x_cg), against the 8 deg limit."""
    from vtvl import booster6dof as b6
    ts = plan.t()
    worst = {"max_alpha_deg": 0.0, "max_alpha_above_q_limit_deg": 0.0, "max_gimbal_needed_deg": 0.0}
    for t, x, F in zip(ts, plan.x, plan.F):
        u = F / np.linalg.norm(F)
        _, al, q = model.aero(t, x[:3], x[3:6], x[6], u)
        worst["max_alpha_deg"] = max(worst["max_alpha_deg"], math.degrees(al))
        if q >= model.q_limit_pa:
            worst["max_alpha_above_q_limit_deg"] = max(worst["max_alpha_above_q_limit_deg"], math.degrees(al))
        if q > 0.0:
            a_s = atmosphere(max(rc.height(x[:3]), -1e3))[2]
            mach = float(np.linalg.norm(rc.v_air(rc.NOMINAL, x[:6]))) / a_s
            mp = b6.mass_properties(b, body, x[6])
            moment = q * b.area * body.cn_alpha.at(mach) * al * (body.x_cp.at(mach) - mp.x_cg)
            s_ = moment / (mp.x_cg * np.linalg.norm(F))
            worst["max_gimbal_needed_deg"] = max(worst["max_gimbal_needed_deg"],
                                                 90.0 if abs(s_) >= 1 else math.degrees(math.asin(abs(s_))))
    return worst


def describe(plan: Plan, model: Model, b: rc.Booster, site: rc.Site, tol: rc.GateTolerance, body=None) -> dict:
    ts = plan.t()
    fa = np.array([model.f_avail(x[:3]) for x in plan.x])
    nf = np.linalg.norm(plan.F, axis=1)
    tau = nf / fa
    U = plan.F / nf[:, None]
    tilt = [math.degrees(math.acos(min(1.0, u @ model.frame(t)[0]))) for u, t in zip(U, ts)]
    turn = [math.degrees(math.acos(min(1.0, U[k] @ U[k + 1]))) / (ts[k + 1] - ts[k]) for k in range(len(ts) - 1)]
    h = plan.T / plan.nodes
    at_min = h * float(np.sum(0.5 * ((tau[:-1] < b.throttle_min + 1e-3).astype(float) +
                                     (tau[1:] < b.throttle_min + 1e-3).astype(float))))
    t_end, y_end, _ = replay(b, plan, body=body if model.aero is not None else None)
    gate = rc.gate_checks(site, tol, t_end, y_end)
    return {
        "ignition_t": plan.t0, "ignition_height_m": rc.height(rc.eci_to_ecef(plan.x[0, :3], plan.t0)),
        "ignition_above_gate_m": float(model.final(plan.t0, plan.x[0])[1]),
        "burn_time_s": plan.T, "propellant_used_kg": plan.x[0, 6] - plan.x[-1, 6],
        "propellant_left_kg": plan.x[-1, 6] - b.dry, "throttle_min_s": at_min,
        "throttle_range": [float(tau.min()), float(tau.max())],
        "peak_thrust_accel_g": float(np.max(nf / plan.x[:, 6]) / G0),
        "peak_tilt_deg": max(tilt), "peak_turn_rate_deg_s": max(turn),
        "planned_end": dict(zip(("horizontal position", "vertical position", "horizontal speed", "vertical speed"),
                                map(float, model.final(ts[-1], plan.x[-1])))),
        "replay_gate": gate, "replay_in_box": all(g["pass"] for g in gate),
        "replay_propellant_left_kg": float(y_end[6] - b.dry),
        "binding": plan.binding, "solver": plan.solver, "violation": plan.violation,
        **({"trim": trim_report(plan, model, b, body)} if model.aero is not None and body is not None else {}),
    }


# --- The cases (DC3a-05) -----------------------------------------------------------------------------

H2_CELLS = [{"case": f"N{n}_t{t:.2f}", "design": "R2200_S500_run1", "site": "downrange", "q_limit": 60e3,
             "landing_fraction": n / 9, "throttle_min": t, "counts": True}
            for n in (2, 3) for t in (0.40, 0.30, 0.20)]
DIAGNOSTICS = [{"case": "diag_R1800_S750_q100", "design": "R1800_S750", "site": "downrange", "q_limit": 100e3,
                "landing_fraction": 0.10, "throttle_min": 0.40, "counts": False},
               {"case": "diag_R2200_S500_q80", "design": "R2200_S500_run1", "site": "downrange", "q_limit": 80e3,
                "landing_fraction": 0.10, "throttle_min": 0.40, "counts": False}]
STAGE2D = [{"case": "N2_t0.30_cut", "design": "R2200_S500_run1", "site": "downrange", "q_limit": 60e3,
            "landing_fraction": 2 / 9, "throttle_min": 0.30, "counts": True, "guidance_dt_s": 0.02}]
# DC-3 capture study (owner's "End the burn at the arms (Recommended)", 2026-12-06): the landing burn ends where DC-1's
# booster capture must be aligned before the body's lower end passes the arms: the hardpoints h_clear (69.5 m) above
# the seat (100.9 m), i.e. the centre of mass 35.03 m lower (station 62 m, x_cg 26.97 m at this booster's gate mass):
# 135.37 m above the ground on the catch axis, instead of S-08's 200 m. The S-08 box is unchanged. A STUDY case.
ARMS_GATE_HEIGHT_M = 100.9 + 69.5 - (62.0 - 26.96598092806803)
STAGE2D.append({**STAGE2D[0], "case": "N2_t0.30_arms", "gate_height_m": ARMS_GATE_HEIGHT_M})
CASES = H2_CELLS + DIAGNOSTICS + STAGE2D       # STAGE2D only on request (--cases)
FOUR_N_CASES = ("N2_t0.40",)  # 4N costs about half an hour per case here: run on one case (see the report)
# Options appended to every guided 6-DoF flight of this module (the glide track and the stage-2 flights). G-A1/G-A2
# are the C++ defaults since 2026-12-06 (docs/reports/DC3_GLIDE_PREDICTOR_STUDY.md); --glide-original appends
# GLIDE_ORIGINAL to fly RB-c's glide, as DC-3a stages 1 to 2d did.
GLIDE_ORIGINAL = ("--glide6-original",)
EXTRA_GUIDED: tuple = ()
MAX_HEIGHT_M = 8000.0           # glide samples above this are not tried (far above any stopping height here)
SCREEN_STRIDE = 4               # every 4th glide sample (2 s apart) is screened; the window's edges at 0.5 s


def case_booster(vehicle: tuple, c: dict) -> rc.Booster:
    from vtvl import rb_guided_study as G
    from vtvl.resize_restage import booster_for
    return replace(booster_for(vehicle[2], G.SITES[c["site"]]), landing_fraction=c["landing_fraction"],
                   throttle_min=c["throttle_min"])


def case_overrides(c: dict) -> dict:
    """The config overrides of a case, the same for its flights and for its site: the downrange site is where the
    3-DoF burned return lands, which depends on the entry's stop test (DC-3 glide study: the planner's site was
    computed without them, 160 m from the flown site for N2_t0.30_cut)."""
    ov = {("limits", "q_limit_pa"): c["q_limit"]}
    if "guidance_dt_s" in c:                   # DC-3a stage 2d: the entry's stop test every guidance_dt_s
        ov[("guidance", "dt_s")] = c["guidance_dt_s"]
    return ov


def base_site(c: dict) -> rc.Site:
    """The site file's values, with the case's gate height if it has one (N2_t0.30_arms)."""
    from vtvl import rb_guided_study as G
    s = rc.site_from_file(G.SITES[c["site"]])
    return replace(s, gate_height=c["gate_height_m"]) if "gate_height_m" in c else s


def case_site(exe: Path, vehicle: tuple, c: dict, b: rc.Booster | None = None):
    """The case's site as the C++ computes it, with the case's overrides and gate height."""
    from vtvl import rb_guided_study as G
    cfg = G.SITES[c["site"]]
    tol = rc.tolerance_from_file(cfg)
    b = b if b is not None else case_booster(vehicle, c)
    site, _ = rc.cpp_site(exe, b, base_site(c), tol, vehicle[0], vehicle[1], config=cfg, overrides=case_overrides(c))
    return site


def fly_track(exe: Path, vehicle: tuple, c: dict, csv_path: Path, extra: tuple = ()) -> dict:
    """The RB-c guided 6-DoF return (unchanged), with its samples written to `csv_path`; `extra` options appended
    (DC-3a stage 2c: ("--entry-aim",))."""
    from vtvl import booster6dof as b6
    from vtvl import rb_guided_study as G
    t0, y0, _ = vehicle
    cfg = G.SITES[c["site"]]
    b = case_booster(vehicle, c)
    args = rc.cpp_args(b, base_site(c), rc.tolerance_from_file(cfg), t0, y0, config=cfg,
                       overrides=case_overrides(c))
    args += G.body_act_args(b6.body_from_file(), b6.actuation_from_file()) + ["--guided6", "--guided6-csv",
                                                                              str(csv_path)] + list(EXTRA_GUIDED) + list(extra)
    r = subprocess.run([str(exe), *args], capture_output=True, text=True)
    return json.loads(r.stdout)["recovery"]


def read_track(path: Path) -> list[dict]:
    out = []
    with open(path, newline="") as fh:
        for r in csv.DictReader(fh):
            q = [float(r[k]) for k in ("qw", "qx", "qy", "qz")]
            w, x, y, z = q
            y_ = np.array([float(r[k]) for k in ("x", "y", "z", "vx", "vy", "vz", "m")])
            out.append({"t": float(r["t"]), "y": y_,
                        "axis": np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])})
    return out


def jsonable(x):
    if isinstance(x, dict):
        return {k: jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [jsonable(v) for v in x]
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    if isinstance(x, np.bool_):
        return bool(x)
    if isinstance(x, np.ndarray):
        return x.tolist()
    return x


def _try(s: dict, b, site, tol, row: dict, screen_nodes: int, best, c: dict, body=None):
    """Bound, then (if not proven out) screen one glide sample; appends its record to row["samples"]."""
    md = booster_model(b, site, tol, s["axis"], body=body)
    vb = vertical_bounds(md, s["t"], s["y"])
    if vb["height_above_gate_m"] > MAX_HEIGHT_M or vb["height_above_gate_m"] < -tol.vertical_position:
        return best
    rec = {"t": s["t"], "height_above_gate_m": vb["height_above_gate_m"], "v_up_mps": vb["v_up_mps"],
           "propellant_kg": float(s["y"][6] - b.dry)}
    if vb["too_low"] or vb["too_high"]:
        rec["verdict"] = "TOO_LOW (bound)" if vb["too_low"] else "TOO_HIGH (bound)"
    else:
        p = plan_burn(md, s["t"], s["y"], nodes=screen_nodes)
        rec["verdict"] = "BURN FOUND" if p.ok else "NOT FOUND (solver)"
        rec["solver_message"] = p.message
        rec["violation"] = p.violation
        if p.ok:
            rec["propellant_left_kg"] = float(p.x[-1, 6] - b.dry)
            if best is None or p.x[-1, 6] > best[0].x[-1, 6]:
                best = (p, md, s)
        else:
            rec["closest_binding"] = p.binding
    row["samples"].append(rec)
    print(f"{c['case']} t={s['t']:.1f} h={rec['height_above_gate_m']:.0f}: {rec['verdict']}", flush=True)
    return best


def run_case(exe: Path, vehicle: tuple, c: dict, out: Path, nodes: int = NODES, screen_nodes: int = 20,
             mesh_factors: tuple = (1, 2), stride: int = SCREEN_STRIDE, body=None) -> dict:
    """DC3a-02 stage 1 for one case: every glide sample is bounded (vertical_bounds); those not proven out are
    screened at `screen_nodes`; the best burn found is solved at `nodes` x each of `mesh_factors`, cross-checked
    with trust-constr at `nodes`, and replayed."""
    from vtvl import rb_guided_study as G
    tracks = out / "tracks"
    tracks.mkdir(parents=True, exist_ok=True)
    csv_path = tracks / f"{c['case']}.csv"
    flown_path = tracks / f"{c['case']}.json"
    if csv_path.exists() and flown_path.exists():
        flown = json.loads(flown_path.read_text())
    else:
        flown = fly_track(exe, vehicle, c, csv_path)
        flown_path.write_text(json.dumps(flown, indent=1))
    b = case_booster(vehicle, c)
    cfg = G.SITES[c["site"]]
    tol = rc.tolerance_from_file(cfg)
    site = case_site(exe, vehicle, c, b)
    glide = flown.get("glide") or {}
    t_lo = glide.get("start", 0.0)
    t_hi = glide.get("landing_ignition") or math.inf       # a diagnostic's own ignition: no glide flown after it
    every = [s for s in read_track(csv_path) if t_lo <= s["t"] <= t_hi]
    samples = every[::stride]
    row = {**c, "flown": {k: flown.get(k) for k in ("outcome", "reason", "entry_status", "propellant", "flown",
                                                      "glide")},
           "site": {"lat_deg": site.site_lat_deg, "lon_deg": site.site_lon_deg}, "samples": []}
    best = None
    for s in samples:
        best = _try(s, b, site, tol, row, screen_nodes, best, c, body)
    if not any(r["verdict"] == "BURN FOUND" for r in row["samples"]):
        # No burn at the screened samples: every sample between the last one proven too high and the first one
        # proven too low is tried too, so that "no burn" does not rest on the screening's spacing.
        hi = [r["t"] for r in row["samples"] if r["verdict"] == "TOO_HIGH (bound)"]
        lo = [r["t"] for r in row["samples"] if r["verdict"] == "TOO_LOW (bound)"]
        t_a = max(hi) if hi else -math.inf
        t_b = min(lo) if lo else math.inf
        done = {r["t"] for r in row["samples"]}
        for s in every:
            if t_a < s["t"] < t_b and s["t"] not in done:
                best = _try(s, b, site, tol, row, screen_nodes, best, c, body)
        row["samples"].sort(key=lambda r: r["t"])
    return finish(row, every, b, site, tol, out, nodes, mesh_factors, screen_nodes, body)


def finish(row: dict, every: list, b, site, tol, out: Path, nodes: int, mesh_factors: tuple, screen_nodes: int,
           body=None) -> dict:
    """The window, then the best screened burn solved at `nodes` x `mesh_factors`, cross-checked and replayed. When
    the solve at `nodes` does not converge to a feasible point, it is retried from fresh first guesses, then the
    next-best screened sample is used (recorded in `row["best_attempts"]`)."""
    found = [r for r in row["samples"] if r["verdict"] == "BURN FOUND"]
    row["burn_exists"] = bool(found)
    row.pop("best", None)
    if not found:
        return jsonable(row)
    row["window"] = {"first_t": found[0]["t"], "last_t": found[-1]["t"],
                     "highest_m": found[0]["height_above_gate_m"], "lowest_m": found[-1]["height_above_gate_m"]}
    by_t = {s["t"]: s for s in every}
    attempts = []
    for rec in sorted(found, key=lambda r: -r["propellant_left_kg"]):
        s = by_t[rec["t"]]
        md = booster_model(b, site, tol, s["axis"], body=body)
        p = plan_burn(md, s["t"], s["y"], nodes=screen_nodes)
        main_plan = refine(md, p, nodes) if p.ok else p
        how = "warm start from the screening plan"
        if not main_plan.ok:
            main_plan = plan_burn(md, s["t"], s["y"], nodes=nodes)
            how = "fresh first guesses"
        attempts.append({"t": s["t"], "ok": main_plan.ok, "how": how, "message": main_plan.message})
        if main_plan.ok:
            break
    row["best_attempts"] = attempts
    if not main_plan.ok:
        row["best"] = {"ok": False, "message": "no screened burn converged at the reporting mesh"}
        return jsonable(row)
    mesh = {nodes: main_plan}
    cur = main_plan
    for k in mesh_factors[1:]:
        cur = refine(md, cur, nodes * k)
        mesh[nodes * k] = cur
    row["best"] = describe(main_plan, md, b, site, tol, body)
    row["mesh"] = {str(n): {"ok": q.ok, "propellant_used_kg": float(q.x[0, 6] - q.x[-1, 6]), "burn_time_s": q.T,
                            "message": q.message} for n, q in mesh.items()}
    tc = refine(md, main_plan, nodes, "trust-constr")
    row["cross_check"] = {"solver": "trust-constr", "ok": tc.ok, "message": tc.message,
                          "propellant_used_kg": float(tc.x[0, 6] - tc.x[-1, 6]), "burn_time_s": tc.T,
                          "violation": tc.violation}
    np.savez(out / "cases" / f"{row['case']}_plan.npz", t=main_plan.t(), x=main_plan.x, F=main_plan.F)
    return jsonable(row)


def edges(exe: Path, vehicle: tuple, c: dict, out: Path, nodes: int = NODES, screen_nodes: int = 20,
          body=None) -> dict:
    """Post-pass on a screened case: every glide sample next to a change of verdict (the window's edges at the
    screening spacing) is tried, so the window is resolved to the track's 0.5 s; the best burn is re-finished if
    the edges found a better one or the first finish failed."""
    from vtvl import rb_guided_study as G
    row = json.loads((out / "cases" / f"{c['case']}.json").read_text())
    flown = json.loads((out / "tracks" / f"{c['case']}.json").read_text())
    b = case_booster(vehicle, c)
    cfg = G.SITES[c["site"]]
    tol = rc.tolerance_from_file(cfg)
    site = case_site(exe, vehicle, c, b)
    glide = flown.get("glide") or {}
    every = [s for s in read_track(out / "tracks" / f"{c['case']}.csv")
             if glide.get("start", 0.0) <= s["t"] <= (glide.get("landing_ignition") or math.inf)]
    screened = sorted(row["samples"], key=lambda r: r["t"])
    done = {r["t"] for r in screened}
    before = max((r.get("propellant_left_kg", -1.0) for r in screened), default=-1.0)
    for r0, r1 in zip(screened, screened[1:]):
        if r0["verdict"] != r1["verdict"]:
            for s in every:
                if r0["t"] < s["t"] < r1["t"] and s["t"] not in done:
                    _try(s, b, site, tol, row, screen_nodes, None, c, body)
    row["samples"].sort(key=lambda r: r["t"])
    row["edges_resolved"] = True
    after = max((r.get("propellant_left_kg", -1.0) for r in row["samples"]), default=-1.0)
    if after > before or not (row.get("best") or {}).get("replay_in_box", False) or not row.get("burn_exists"):
        return finish(row, every, b, site, tol, out, nodes,
                      (1, 2, 4) if c["case"] in FOUR_N_CASES else (1, 2), screen_nodes, body)
    found = [r for r in row["samples"] if r["verdict"] == "BURN FOUND"]
    row["window"] = {"first_t": found[0]["t"], "last_t": found[-1]["t"],
                     "highest_m": found[0]["height_above_gate_m"], "lowest_m": found[-1]["height_above_gate_m"]}
    return jsonable(row)




CONE_SENSITIVITY = (20.0, 15.0)         # DC3a-03: the thrust cone's placeholder bound every plan found (UNRESOLVED)


def cone_sensitivity(exe: Path, vehicle: tuple, c: dict, out: Path, cones=CONE_SENSITIVITY,
                     screen_nodes: int = 20) -> dict:
    """Is there still a burn with a narrower thrust cone? Every sample of the case's window (plus one on each side)
    is screened again with each cone; reported at the screening mesh only (a sensitivity, not a result)."""
    from vtvl import rb_guided_study as G
    row = json.loads((out / "cases" / f"{c['case']}.json").read_text())
    b = case_booster(vehicle, c)
    cfg = G.SITES[c["site"]]
    tol = rc.tolerance_from_file(cfg)
    site = case_site(exe, vehicle, c, b)
    track = read_track(out / "tracks" / f"{c['case']}.csv")
    w = row.get("window")
    if not w:
        return {"case": c["case"], "note": "no burn at the placeholder cone"}
    ts = [s["t"] for s in track]
    i0, i1 = ts.index(w["first_t"]), ts.index(w["last_t"])
    res = {"case": c["case"], "cones": {}}
    for cone in cones:
        found = []
        for s in track[max(i0 - 1, 0): i1 + 2]:
            md = booster_model(b, site, tol, s["axis"], cone_deg=cone)
            vb = vertical_bounds(md, s["t"], s["y"])
            if vb["too_low"] or vb["too_high"]:
                continue
            p = plan_burn(md, s["t"], s["y"], nodes=screen_nodes)
            print(f"cone {cone} {c['case']} h={vb['height_above_gate_m']:.0f}: {p.ok}", flush=True)
            if p.ok:
                found.append({"t": s["t"], "height_above_gate_m": vb["height_above_gate_m"],
                              "propellant_left_kg": float(p.x[-1, 6] - b.dry), "binding": p.binding})
        res["cones"][str(cone)] = {"burn_exists": bool(found), "found": found}
    return jsonable(res)


# --- DC-3a stage 2 (docs/specs/DC3A_STAGE2_PLAN_TRACKING.md) -----------------------------------------------

MARGIN_LIMITS = {"cone_deg": 25.0, "turn_rate_deg": 6.0, "max_accel_g": 3.6, "throttle_min": 0.35,
                 "throttle_max": 0.95}                          # S2-03 planning limits (UNRESOLVED)
STAGE2_CASE = "N2_t0.30"                                        # DC3a-A2 (stage 2d: "N2_t0.30_cut")
GAINS = (0.5, 0.8)                                              # S2-02 wp [rad/s], zeta (UNRESOLVED)


def write_plan(plan: Plan, path: Path) -> None:
    """The plan as `vtvl_orbit recover --landing-plan` reads it (S2-01)."""
    with open(path, "w", newline="") as fh:
        fh.write("t,x,y,z,vx,vy,vz,m,Fx,Fy,Fz\n")
        for t, x, F in zip(plan.t(), plan.x, plan.F):
            fh.write(",".join(repr(float(v)) for v in (t, *x, *F)) + "\n")


def margin_model(b: rc.Booster, site: rc.Site, tol: rc.GateTolerance, axis0, body=None) -> Model:
    """S2-03 (b): the planning model with limits held back for the feedback; the flown limits are unchanged."""
    ml = MARGIN_LIMITS
    bp = replace(b, throttle_min=ml["throttle_min"], throttle_max=ml["throttle_max"], max_accel_g=ml["max_accel_g"],
                 turn_rate_deg=ml["turn_rate_deg"])
    return booster_model(bp, site, tol, axis0, cone_deg=ml["cone_deg"], body=body)


def stage2_args(exe: Path, vehicle: tuple, c: dict, plan_csv: Path, gains=GAINS, ideal: bool = False) -> list[str]:
    from vtvl import booster6dof as b6
    from vtvl import rb_guided_study as G
    t0, y0, _ = vehicle
    cfg = G.SITES[c["site"]]
    b = case_booster(vehicle, c)
    args = rc.cpp_args(b, base_site(c), rc.tolerance_from_file(cfg), t0, y0, config=cfg,
                       overrides=case_overrides(c))
    args += G.body_act_args(b6.body_from_file(), b6.actuation_from_file())
    args += ["--guided6", "--landing-plan", str(plan_csv), "--landing-plan-gains", repr(gains[0]), repr(gains[1])]
    return [str(exe), *args] + list(EXTRA_GUIDED) + (["--landing-plan-ideal"] if ideal else [])


def stage2(exe: Path, vehicle: tuple, stage1: Path, out: Path, case: str = STAGE2_CASE, body=None) -> dict:  # noqa: C901
    """S2-04: the best ignition of the case's window and its two ends, each with the stage-1 plan (a) and the margin
    plan (b), flown by the guided 6-DoF return with --landing-plan."""
    from vtvl import rb_guided_study as G
    c = next(x for x in CASES if x["case"] == case)
    row1 = json.loads((stage1 / "cases" / f"{case}.json").read_text())
    track = {s["t"]: s for s in read_track(stage1 / "tracks" / f"{case}.csv")}
    b = case_booster(vehicle, c)
    cfg = G.SITES[c["site"]]
    tol = rc.tolerance_from_file(cfg)
    site = case_site(exe, vehicle, c, b)
    w = row1["window"]
    picks = {"best": row1["best"]["ignition_t"], "highest": w["first_t"], "lowest": w["last_t"]}
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for which, t_ig in picks.items():
        s = track[t_ig]
        for kind, md in (("a_stage1", booster_model(b, site, tol, s["axis"], body=body)),
                         ("b_margin", margin_model(b, site, tol, s["axis"], body=body))):
            rec = {"case": case, "ignition": which, "t": t_ig, "plan": kind}
            p = plan_burn(md, s["t"], s["y"], nodes=20)
            if p.ok:
                p = refine(md, p, NODES)
            if not p.ok:
                p = plan_burn(md, s["t"], s["y"], nodes=NODES)
            rec["plan_found"] = p.ok
            if p.ok:
                rec["planned"] = {"burn_time_s": p.T, "propellant_left_kg": float(p.x[-1, 6] - b.dry),
                                  "binding": p.binding}
                f = out / f"{case}_{which}_{kind}.csv"
                write_plan(p, f)
                r = subprocess.run(stage2_args(exe, vehicle, c, f), capture_output=True, text=True)
                o = json.loads(r.stdout)["recovery"]
                rec["flown"] = {k: o.get(k) for k in ("outcome", "reason", "feasible", "entry_status", "propellant",
                                                     "flown", "gate", "control", "landing_plan")}
            print(f"stage 2 {case} {which} {kind}: plan {rec['plan_found']}; "
                  f"{(rec.get('flown') or {}).get('outcome')}", flush=True)
            rows.append(jsonable(rec))
            (out / "stage2.json").write_text(json.dumps({"label": LABEL, "rows": rows}, indent=1))
    return {"label": LABEL, "rows": rows}

def _sens(item):
    exe, vehicle, c, out = item
    f = out / "cases" / f"{c['case']}_cones.json"
    if f.exists():
        return json.loads(f.read_text())
    r = cone_sensitivity(exe, vehicle, c, out)
    f.write_text(json.dumps(r, indent=1))
    return r


def _work(item):
    exe, vehicle, c, out, nodes, do_edges, aero, extra = item
    global EXTRA_GUIDED
    EXTRA_GUIDED = tuple(extra)          # passed explicitly: a spawned worker (Windows) does not inherit main's setting
    body = None
    if aero:
        from vtvl import booster6dof as b6
        body = b6.body_from_file()
    f = out / "cases" / f"{c['case']}.json"
    if f.exists():
        row = json.loads(f.read_text())
        if do_edges and not row.get("edges_resolved"):
            row = edges(exe, vehicle, c, out, nodes, body=body)
            f.write_text(json.dumps(row, indent=1))
        return row
    row = run_case(exe, vehicle, c, out, nodes, mesh_factors=(1, 2, 4) if c["case"] in FOUR_N_CASES else (1, 2),
                   body=body)
    f.write_text(json.dumps(row, indent=1))
    if do_edges:
        row = edges(exe, vehicle, c, out, nodes, body=body)
        f.write_text(json.dumps(row, indent=1))
    return row


def main(argv=None) -> int:
    from vtvl import rb_guided_study as G
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--rbc", type=Path, required=True, help="folder holding the RB-c candidate folders")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2)))
    ap.add_argument("--cases", nargs="*", default=None)
    ap.add_argument("--nodes", type=int, default=NODES)
    ap.add_argument("--cone-sensitivity", nargs="*", default=None, help="cases to re-screen with narrower cones")
    ap.add_argument("--stage2", type=Path, default=None, help="DC-3a stage 2: fly the plans; --out is stage 1's folder")
    ap.add_argument("--aero", action="store_true", help="DC-3a stage 2b: plan with the 6-DoF aerodynamics (S2b-01/02)")
    ap.add_argument("--stage2-case", default=STAGE2_CASE, help="the case flown by --stage2")
    ap.add_argument("--glide-original", action="store_true",
                    help="fly RB-c's glide (before G-A1/G-A2), as DC-3a stages 1 to 2d did")
    a = ap.parse_args(argv)
    if a.glide_original:
        global EXTRA_GUIDED
        EXTRA_GUIDED = GLIDE_ORIGINAL
    if a.stage2 is not None:
        c = next(x for x in CASES if x["case"] == a.stage2_case)
        vs = G.vehicles(a.exe, [a.rbc / c["design"]])
        from vtvl import booster6dof as b6
        stage2(a.exe, vs[c["design"]], a.out, a.stage2, a.stage2_case, body=b6.body_from_file() if a.aero else None)
        return 0
    (a.out / "cases").mkdir(parents=True, exist_ok=True)
    designs = sorted({c["design"] for c in CASES})
    vs = G.vehicles(a.exe, [a.rbc / d for d in designs])
    todo = [c for c in CASES if (a.cases is None and c not in STAGE2D) or (a.cases is not None and c["case"] in a.cases)]

    with ProcessPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(_work, [(a.exe, vs[c["design"]], c, a.out, a.nodes, True, a.aero, EXTRA_GUIDED)
                                     for c in todo]))
    sens = []
    if a.cone_sensitivity:
        sc = [c for c in CASES if c["case"] in a.cone_sensitivity]
        with ProcessPoolExecutor(a.jobs) as pool:
            sens = list(pool.map(_sens, [(a.exe, vs[c["design"]], c, a.out) for c in sc]))
    (a.out / "dc3a_stage1.json").write_text(json.dumps({"label": LABEL, "rows": rows, "cone_sensitivity": sens},
                                                       indent=1))
    (a.out / "dc3a_stage1.md").write_text(markdown(rows))
    return 0


def markdown(rows: list[dict]) -> str:
    L = [f"# DC-3a stage 1 (generated)\n\n{LABEL}\n",
         "| case | counts | burn exists | window (height above gate, m) | ignition above gate m | burn s | propellant used t | "
         "left t | at min throttle s | peak tilt deg | peak turn deg/s | replay in box | mesh 2N / 4N used t | "
         "trust-constr used t |", "|" + " --- |" * 14]
    for r in rows:
        if not r.get("burn_exists"):
            verdicts = sorted({s["verdict"] for s in r["samples"]})
            L.append(f"| {r['case']} | {'yes' if r['counts'] else 'diagnostic'} | no ({', '.join(verdicts)}) |"
                     + " |" * 11)
            continue
        bst, w, mesh, tc = r["best"], r["window"], r["mesh"], r["cross_check"]
        ig = bst.get("ignition_above_gate_m")
        if ig is None:                  # rows written before the field existed: the screened sample's value
            ig = next((x["height_above_gate_m"] for x in r["samples"] if x["t"] == bst.get("ignition_t")), math.nan)
        ks = sorted(mesh, key=int)
        m4 = f"{mesh[ks[2]]['propellant_used_kg'] / 1e3:.3f}" if len(ks) > 2 else "not run"
        L.append(f"| {r['case']} | {'yes' if r['counts'] else 'diagnostic'} | yes | {w['lowest_m']:.0f} to "
                 f"{w['highest_m']:.0f} | {ig:.0f} | "
                 f"{bst.get('burn_time_s', float('nan')):.2f} | {bst.get('propellant_used_kg', float('nan')) / 1e3:.2f} | "
                 f"{bst.get('propellant_left_kg', float('nan')) / 1e3:.2f} | {bst.get('throttle_min_s', float('nan')):.1f} | "
                 f"{bst.get('peak_tilt_deg', float('nan')):.1f} | {bst.get('peak_turn_rate_deg_s', float('nan')):.2f} | "
                 f"{bst.get('replay_in_box')} | {mesh[ks[1]]['propellant_used_kg'] / 1e3:.3f} / "
                 f"{m4} | {tc['propellant_used_kg'] / 1e3:.3f} ({tc['ok']}) |")
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    raise SystemExit(main())

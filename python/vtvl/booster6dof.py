"""Phase RB-a, RB-08(b): independent Python reference of the 6-DoF booster model
(src/orbit/booster6dof.hpp; docs/specs/RB_6DOF_BOOSTER_RECOVERY.md, approved 2026-11-28).

Written from the equations in the C++ header comment, not from the C++ code. Gravity, atmosphere,
geodetic height, throttle law and air velocity come from the Python 3-DoF reference (vtvl.recovery),
which is itself independent of the C++. All body and aerodynamic values are UNRESOLVED placeholders
(config/recovery/booster_6dof.toml).
"""
from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from vtvl import recovery as rc
from vtvl.ascent import G0, atmosphere, isp_at_pressure

CONFIG = rc.ROOT / "config" / "recovery" / "booster_6dof.toml"


@dataclass(frozen=True)
class Table:
    mach: tuple
    value: tuple

    def at(self, m: float) -> float:
        return float(np.interp(m, self.mach, self.value))


@dataclass(frozen=True)
class Body:
    length: float = 70.0
    x_cg_dry: float = 28.0
    propellant_density: float = 830.0
    ca: Table = field(default_factory=lambda: Table((0.0,), (1.0,)))
    cn_alpha: Table = field(default_factory=lambda: Table((0.0,), (2.0,)))
    x_cp: Table = field(default_factory=lambda: Table((0.0,), (38.5,)))


def body_from_file(path: Path = CONFIG) -> Body:
    d = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    bd, ae = d["body"], d["aero"]
    tab = lambda k: Table(tuple(ae["mach"]), tuple(ae[k]))  # noqa: E731
    return Body(bd["length_m"], bd["x_cg_dry_m"], bd["propellant_density_kg_m3"], tab("ca"), tab("cn_alpha_per_rad"), tab("x_cp_m"))


@dataclass(frozen=True)
class MassProperties:
    mass: float
    x_cg: float
    i_axial: float
    i_trans: float


def mass_properties(b: rc.Booster, body: Body, mass: float) -> MassProperties:
    R = b.diameter / 2
    mp = max(mass - b.dry, 0.0)
    h = min(mp / (body.propellant_density * math.pi * R * R), body.length)
    xp = h / 2
    m = b.dry + mp
    xcg = (b.dry * body.x_cg_dry + mp * xp) / m
    i_axial = b.dry * R * R + 0.5 * mp * R * R
    i_trans = (b.dry * (R * R / 2 + body.length ** 2 / 12) + b.dry * (body.x_cg_dry - xcg) ** 2
               + mp * (R * R / 4 + h * h / 12) + mp * (xp - xcg) ** 2)
    return MassProperties(m, xcg, i_axial, i_trans)


def aero_load(b: rc.Booster, body: Body, mp: MassProperties, w_b, rho: float, a_sound: float):
    """(force_b, moment_b, alpha, mach) for the body-frame air velocity w_b."""
    w_b = np.asarray(w_b, float)
    V = float(np.linalg.norm(w_b))
    if V <= 0 or rho <= 0:
        return np.zeros(3), np.zeros(3), 0.0, 0.0
    mach, qbar, S = V / a_sound, 0.5 * rho * V * V, b.area
    perp = np.array([0.0, w_b[1], w_b[2]])
    wp = float(np.linalg.norm(perp))
    alpha = math.atan2(wp, abs(w_b[0]))
    force = np.array([-qbar * S * body.ca.at(mach) * np.sign(w_b[0]), 0.0, 0.0])
    normal = -qbar * S * body.cn_alpha.at(mach) * alpha * perp / wp if wp > 0 else np.zeros(3)
    moment = np.cross([body.x_cp.at(mach) - mp.x_cg, 0.0, 0.0], normal)
    return force + normal, moment, alpha, mach


# --- quaternions (w, x, y, z), body -> ECI ---------------------------------------------------------

def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw])


def q_rot(q, v):
    """Body vector v in the ECI frame."""
    return q_mul(q_mul(q, np.r_[0.0, v]), q * [1, -1, -1, -1])[1:]


def q_along(u):
    u = np.asarray(u, float) / np.linalg.norm(u)
    c, ax = u[0], np.cross([1.0, 0, 0], u)
    s = float(np.linalg.norm(ax))
    if s < 1e-12:
        return np.array([1.0, 0, 0, 0]) if c > 0 else np.array([0.0, 0, 0, 1])
    th = math.atan2(s, c)
    return np.r_[math.cos(th / 2), math.sin(th / 2) * ax / s]


def rhs(b: rc.Booster, body: Body, env: rc.Environment, u, fraction: float, accel: float, mode: str, x):
    r, v, q, w, m = x[:3], x[3:6], x[6:10], x[10:13], x[13]
    lat, lon, h = rc.geodetic(r)
    p, rho, a_s = atmosphere(max(h, -1e3))
    rho *= env.density_scale
    f = rc.thrust(b, fraction, accel, m, p)
    isp = isp_at_pressure(b.isp_sl, b.isp_vac, p)
    va = rc.v_air(env, x)
    mp = mass_properties(b, body, m)
    acc = rc.gravity(r)
    qd, wd = np.zeros(4), np.zeros(3)
    if mode == "ideal":
        uu = np.asarray(u, float)
        acc = acc + f / m * uu / np.linalg.norm(uu)
        V = float(np.linalg.norm(va))
        if rho > 0 and V > 0:
            acc = acc - 0.5 * rho * V * body.ca.at(V / a_s) * b.area / m * va
    else:
        w_b = q_rot(q * [1, -1, -1, -1], va)
        fb, mb, _, _ = aero_load(b, body, mp, w_b, rho, a_s)
        acc = acc + q_rot(q, np.array([f, 0, 0]) + fb) / m
        qd = 0.5 * q_mul(q, np.r_[0.0, w])
        I = np.array([mp.i_axial, mp.i_trans, mp.i_trans])
        wd = (mb - np.cross(w, I * w)) / I
    return np.concatenate([v, acc, qd, wd, [-f / (G0 * isp) if f > 0 else 0.0, f / m]])


def rk4(b, body, env, u, fraction, accel, mode, x, h):
    k1 = rhs(b, body, env, u, fraction, accel, mode, x)
    k2 = rhs(b, body, env, u, fraction, accel, mode, x + 0.5 * h * k1)
    k3 = rhs(b, body, env, u, fraction, accel, mode, x + 0.5 * h * k2)
    k4 = rhs(b, body, env, u, fraction, accel, mode, x + h * k3)
    o = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    o[6:10] /= np.linalg.norm(o[6:10])
    return o


def replay(b: rc.Booster, body: Body, t0: float, y0, commands: list[dict], dt: float, mode: str = "ideal",
           env: rc.Environment = rc.NOMINAL):
    """Samples (t, x) at every segment end, as the C++ replay (each segment in equal steps <= dt)."""
    y0 = np.asarray(y0, float)
    x = np.concatenate([y0[:6], q_along(commands[0]["u"]), np.zeros(3), y0[6:8] if len(y0) > 7 else [y0[6], 0.0]])
    out = [(t0, x.copy())]
    for c in commands:
        if mode == "ideal":
            x[6:10] = q_along(c["u"])
        span = c["t_end"] - c["t"]
        n = max(1, math.ceil(span / dt - 1e-9))
        for _ in range(n):
            x = rk4(b, body, env, c["u"], c["fraction"], c["accel"], mode, x, span / n)
        out.append((c["t_end"], x.copy()))
    return out

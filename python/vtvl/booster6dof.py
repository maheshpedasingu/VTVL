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


# --- RB-b: actuators and the attitude controller (independent reference of booster6dof.hpp) ------

@dataclass(frozen=True)
class Actuation:
    control_period: float = 0.02
    gimbal_limit_deg: float = 8.0
    gimbal_rate_deg_s: float = 15.0
    gimbal_tau: float = 0.05
    fin_area: float = 4.0
    fin_cn_delta: float = 2.0
    fin_x: float = 66.0
    fin_limit_deg: float = 25.0
    fin_rate_deg_s: float = 30.0
    fin_tau: float = 0.1
    fin_hinge_arm: float = 0.3
    rcs_torque_max: float = 8.0e6
    wn: float = 1.5
    zeta: float = 0.8


def actuation_from_file(path: Path = CONFIG) -> Actuation:
    d = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    c, g, f = d["control"], d["gimbal"], d["fins"]
    return Actuation(c["period_s"], g["limit_deg"], g["rate_deg_s"], g["tau_s"], f["area_m2"], f["cn_delta_per_rad"], f["x_m"],
                     f["limit_deg"], f["rate_deg_s"], f["tau_s"], f["hinge_arm_m"], c["rcs_torque_max_nm"], c["wn_rad_s"], c["zeta"])


def rhs_inputs(b, body: Body, act: Actuation, env, u, fraction, accel, inputs, x):
    """Free rigid body with held inputs (gimbal_y, gimbal_z, fin_y, fin_z, rcs[3])."""
    gy, gz, fy, fz, rcs = inputs
    r, v, q, w, m = x[:3], x[3:6], x[6:10], x[10:13], x[13]
    lat, lon, h = rc.geodetic(r)
    p, rho, a_s = atmosphere(max(h, -1e3))
    rho *= env.density_scale
    f = rc.thrust(b, fraction, accel, m, p)
    isp = isp_at_pressure(b.isp_sl, b.isp_vac, p)
    mp = mass_properties(b, body, m)
    w_b = q_rot(q * [1, -1, -1, -1], rc.v_air(env, x))
    fb, mb, _, _ = aero_load(b, body, mp, w_b, rho, a_s)
    sy, sz = math.sin(gy), math.sin(gz)
    d = np.array([math.sqrt(max(0.0, 1 - sy * sy - sz * sz)), sy, sz])
    kf = 0.5 * rho * float(w_b @ w_b) * act.fin_area * act.fin_cn_delta
    fin = np.array([0.0, kf * fy, kf * fz])
    torque = mb + np.cross([-mp.x_cg, 0, 0], f * d) + np.cross([act.fin_x - mp.x_cg, 0, 0], fin) + np.asarray(rcs)
    acc = rc.gravity(r) + q_rot(q, f * d + fb + fin) / m
    I = np.array([mp.i_axial, mp.i_trans, mp.i_trans])
    return np.concatenate([v, acc, 0.5 * q_mul(q, np.r_[0.0, w]), (torque - np.cross(w, I * w)) / I,
                           [-f / (G0 * isp) if f > 0 else 0.0, f / m]])


def _actuate(eta, target, tau, rate, limit, h):
    lag = target + (eta - target) * math.exp(-h / tau)
    return min(max(eta + min(max(lag - eta, -rate * h), rate * h), -limit), limit)


def replay_controlled(b, body: Body, act: Actuation, t0, y0, commands, env=rc.NOMINAL, settle_s: float = 3.0):
    """(samples, stats) as booster6dof.cpp replay_controlled: same controller, allocation and actuator law."""
    deg = math.pi / 180
    y0 = np.asarray(y0, float)
    x = np.concatenate([y0[:6], q_along(commands[0]["u"]), np.zeros(3), y0[6:8] if len(y0) > 7 else [y0[6], 0.0]])
    out, t = [(t0, x.copy())], t0
    gy = gz = fy = fz = 0.0
    rcs = np.zeros(3)
    g_lim, f_lim = act.gimbal_limit_deg * deg, act.fin_limit_deg * deg
    st = dict(max_error_deg=0.0, max_error_after_settle_deg=0.0, max_gimbal_deg=0.0, max_fin_deg=0.0, max_rcs_nm=0.0)
    sq, nsteps = 0.0, 0
    settle_until, u_prev, ph_prev = t0 + settle_s, None, commands[0]["phase"]
    for c in commands:
        u = np.asarray(c["u"], float) / np.linalg.norm(c["u"])
        if u_prev is not None and (c["phase"] != ph_prev or math.acos(min(1.0, max(-1.0, float(u @ u_prev)))) > 5 * deg):
            settle_until = c["t"] + settle_s
        u_prev, ph_prev = u, c["phase"]
        span = c["t_end"] - c["t"]
        n = max(1, math.ceil(span / act.control_period - 1e-9))
        h = span / n
        for k in range(n):
            q, w = x[6:10], x[10:13]
            mp = mass_properties(b, body, x[13])
            ub = q_rot(q * [1, -1, -1, -1], u)
            ax = np.cross([1.0, 0, 0], ub)
            sn = float(np.linalg.norm(ax))
            ang = math.atan2(sn, ub[0])
            e = ang / sn * ax if sn > 1e-15 else np.zeros(3)
            err = ang / deg
            st["max_error_deg"] = max(st["max_error_deg"], err)
            if t + k * h >= settle_until:
                st["max_error_after_settle_deg"] = max(st["max_error_after_settle_deg"], err)
            sq += err * err
            nsteps += 1
            tau = np.array([-mp.i_axial * 2 * act.zeta * act.wn * w[0],
                            mp.i_trans * (act.wn ** 2 * e[1] - 2 * act.zeta * act.wn * w[1]),
                            mp.i_trans * (act.wn ** 2 * e[2] - 2 * act.zeta * act.wn * w[2])])
            lat, lon, hgt = rc.geodetic(x[:3])
            p, rho, _ = atmosphere(max(hgt, -1e3))
            f = rc.thrust(b, c["fraction"], c["accel"], x[13], p)
            wb = q_rot(q * [1, -1, -1, -1], rc.v_air(env, x))
            qbar = 0.5 * rho * env.density_scale * float(wb @ wb)
            ry, rz = tau[1], tau[2]
            tgy = tgz = tfy = tfz = 0.0
            if f > 0 and mp.x_cg > 0:
                s_l = math.sin(g_lim)
                tgz = math.asin(min(max(ry / (mp.x_cg * f), -s_l), s_l))
                tgy = math.asin(min(max(-rz / (mp.x_cg * f), -s_l), s_l))
                ry -= mp.x_cg * f * math.sin(tgz)
                rz += mp.x_cg * f * math.sin(tgy)
            arm, kf = act.fin_x - mp.x_cg, qbar * act.fin_area * act.fin_cn_delta
            if kf > 0 and abs(arm) > 1e-9:
                tfz = min(max(-ry / (arm * kf), -f_lim), f_lim)
                tfy = min(max(rz / (arm * kf), -f_lim), f_lim)
                ry += arm * kf * tfz
                rz -= arm * kf * tfy
            rl = act.rcs_torque_max
            rcs = np.clip([tau[0], ry, rz], -rl, rl)
            gy = _actuate(gy, tgy, act.gimbal_tau, act.gimbal_rate_deg_s * deg, g_lim, h)
            gz = _actuate(gz, tgz, act.gimbal_tau, act.gimbal_rate_deg_s * deg, g_lim, h)
            fy = _actuate(fy, tfy, act.fin_tau, act.fin_rate_deg_s * deg, f_lim, h)
            fz = _actuate(fz, tfz, act.fin_tau, act.fin_rate_deg_s * deg, f_lim, h)
            st["max_gimbal_deg"] = max(st["max_gimbal_deg"], max(abs(gy), abs(gz)) / deg)
            st["max_fin_deg"] = max(st["max_fin_deg"], max(abs(fy), abs(fz)) / deg)
            st["max_rcs_nm"] = max(st["max_rcs_nm"], float(np.max(np.abs(rcs))))
            inputs = (gy, gz, fy, fz, rcs)
            args = (b, body, act, env, c["u"], c["fraction"], c["accel"], inputs)
            k1 = rhs_inputs(*args, x)
            k2 = rhs_inputs(*args, x + 0.5 * h * k1)
            k3 = rhs_inputs(*args, x + 0.5 * h * k2)
            k4 = rhs_inputs(*args, x + h * k3)
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            x[6:10] /= np.linalg.norm(x[6:10])
        t = c["t_end"]
        out.append((t, x.copy()))
    st["rms_error_deg"] = math.sqrt(sq / nsteps) if nsteps else 0.0
    return out, st

"""DC-6c independent reference for the terminal descent (src/orbit/descent.hpp; spec DC6-08).

The same equations written again in Python and integrated with SciPy (no C++ code is shared):
  r'' = g_J2 + (F/m) b - rho |v_rel| v_rel Cd A(alpha) / (2 m),  A = L D |sin alpha| + (pi D^2 / 4) |cos alpha|
  m'  = -F / (g0 Isp(p)),  F = clamp(a_cmd m / F_av, tau_min, tau_max) F_av,  F_av = F_max Isp(p) / Isp_SL
Uses: the belly-first fall to the flip height integrated on its own (event at the flip height), and a replay of the
C++ segments (`vtvl_orbit descent --segments FILE`), each with its fixed body axis and throttle command.
ANALYSIS, HYPOTHETICAL VEHICLE (E3): every value an UNRESOLVED placeholder, typed here from DC6-05 / DC-1.
"""
from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

from vtvl.ascent import G0, atmosphere, gravity, isp_at_pressure
from vtvl.orbit import OMEGA_EARTH
from vtvl.recovery import enu_axes, height, to_ecef

RTOL = 1e-11
ATOL = 1e-8
OMEGA = np.array([0.0, 0.0, OMEGA_EARTH])


@dataclass(frozen=True)
class Vehicle:
    dry: float = 53_814.672629
    isp_sl: float = 330.0
    isp_vac: float = 375.0
    max_thrust: float = 1.4e6
    throttle_min: float = 0.35
    throttle_max: float = 1.0
    length: float = 52.0
    diameter: float = 9.0
    cd: float = 1.0
    turn_rate_deg: float = 20.0

    def area(self, sin_a: float, cos_a: float) -> float:
        return self.length * self.diameter * abs(sin_a) + math.pi * self.diameter**2 / 4 * abs(cos_a)


V = Vehicle()


def rhs(y, b, belly: bool, engines: bool, accel: float, v: Vehicle = V):
    r, vel, m = y[:3], y[3:6], y[6]
    p, rho, _ = atmosphere(max(height(r), 0.0))
    isp = isp_at_pressure(v.isp_sl, v.isp_vac, p)
    f = 0.0
    if engines:
        f_av = v.max_thrust * isp / v.isp_sl
        f = min(max(accel * m / f_av, v.throttle_min), v.throttle_max) * f_av
    a = gravity(r) + np.asarray(b) * (f / m)
    vr = vel - np.cross(OMEGA, r)
    s = np.linalg.norm(vr)
    if rho > 0.0 and s > 0.0:
        if belly:
            area = v.area(1.0, 0.0)
        else:
            ca = abs(float(np.dot(b, vr))) / s
            area = v.area(math.sqrt(max(0.0, 1.0 - ca * ca)), ca)
        a = a - 0.5 * rho * s * v.cd * area / m * vr
    mdot = -f / (G0 * isp) if f > 0.0 else 0.0
    return np.concatenate([vel, a, [mdot, f / m]])


def fall(y0, flip_height: float = 1500.0, horizon: float = 2000.0):
    """Belly-first fall from (t = 0, y0) to the flip height: (t, y)."""
    y = np.zeros(8)
    y[: len(y0)] = y0

    def ev(_t, yy):
        return height(yy[:3]) - flip_height
    ev.terminal = True
    ev.direction = -1
    sol = solve_ivp(lambda _t, yy: rhs(yy, (1.0, 0.0, 0.0), True, False, 0.0), (0.0, horizon), y, method="DOP853",
                    rtol=RTOL, atol=ATOL, events=ev)
    if not sol.t_events[0].size:
        raise RuntimeError("the fall did not reach the flip height")
    return float(sol.t_events[0][0]), sol.y_events[0][0]


def read_segments(path: Path) -> list[dict]:
    with open(path, newline="") as f:
        return [{"t": float(r["t"]), "t_end": float(r["t_end"]), "phase": r["phase"], "belly": r["belly"] == "1",
                 "b": (float(r["bx"]), float(r["by"]), float(r["bz"])), "engines": r["engines"] == "1",
                 "accel": float(r["accel"])} for r in csv.DictReader(f)]


def replay(y0, segments: list[dict]):
    """Fly the C++ segments with this module's dynamics; returns (t, y) at the end."""
    y = np.zeros(8)
    y[: len(y0)] = y0
    t = 0.0
    for s in segments:
        if abs(s["t"] - t) > 1e-9:
            raise ValueError(f"segments are not contiguous at t = {t} (next starts {s['t']})")
        if s["t_end"] > s["t"]:
            sol = solve_ivp(lambda _t, yy, s=s: rhs(yy, s["b"], s["belly"], s["engines"], s["accel"]), (s["t"], s["t_end"]), y,
                            method="DOP853", rtol=RTOL, atol=ATOL)
            if not sol.success:
                raise RuntimeError(sol.message)
            y = sol.y[:, -1]
        t = s["t_end"]
    return t, y


def tower_point(y, t: float, theta0: float, lat_deg: float, lon_deg: float):
    """Position (tower frame E, N, U from the base on the ellipsoid) and ground-relative velocity of an ECI state."""
    th = theta0 + OMEGA_EARTH * t
    c, s = math.cos(-th), math.sin(-th)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    r = rot @ np.asarray(y[:3])
    w = rot @ (np.asarray(y[3:6]) - np.cross(OMEGA, y[:3]))
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    e, n, u = enu_axes(lat, lon)
    d = r - to_ecef(lat, lon, 0.0)
    return np.array([d @ e, d @ n, d @ u]), np.array([w @ e, w @ n, w @ u])

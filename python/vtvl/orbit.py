"""Orbital mechanics reference (Phase 12, ORB-V10; decisions E4, F1).

An independent Python implementation of the coast propagator in src/orbit/: the same
equations of motion (two-body, optionally with J2), integrated with SciPy's DOP853
(scipy.integrate.solve_ivp). The C++ integrator mirrors SciPy's step-size control, so with
equal tolerances the two should take the same steps and agree to round-off; the cross-check
in tests/test_orbit.py runs the C++ program `vtvl_orbit` and compares.

Also: classical elements, the exact Kepler solution by the universal variable, and the J2
secular rates, all written from the textbook formulas without reference to the C++ code.

    python -m vtvl.orbit            # prints a LEO and a GTO example
"""
from __future__ import annotations

import json
import math
import pathlib
import subprocess
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

MU = 3.986004418e14          # m^3/s^2, EGM96/WGS 84 value
R_EARTH = 6378137.0          # m, WGS 84 equatorial radius
J2 = 1.0826267e-3            # EGM96 / WGS 84 (C20 normalised converted)
OMEGA_EARTH = 7.292115e-5    # rad/s
FLATTENING = 1 / 298.257223563


@dataclass(frozen=True)
class Elements:
    a: float
    e: float
    i: float
    raan: float
    argp: float
    nu: float


def acceleration(r: np.ndarray, j2: bool = True, mu: float = MU) -> np.ndarray:
    rn = float(np.linalg.norm(r))
    a = -mu * r / rn**3
    if j2:
        z2 = (r[2] / rn) ** 2
        k = -1.5 * J2 * mu * R_EARTH**2 / rn**5
        a = a + k * np.array([r[0] * (1 - 5 * z2), r[1] * (1 - 5 * z2), r[2] * (3 - 5 * z2)])
    return a


def propagate(r0, v0, t0: float, times, j2: bool = True, rtol: float = 1e-12, atol: float = 1e-9):
    """Integrate from t0 to each time in turn (restarting at each, as the C++ propagate_to
    does), returning a list of dicts with t, r, v, steps (nfev / 12 counts the stages)."""
    y = np.concatenate([np.asarray(r0, float), np.asarray(v0, float)])
    t = t0
    out = []
    for tk in times:
        if tk == t:
            out.append({"t": tk, "r": y[:3].copy(), "v": y[3:].copy(), "evaluations": 0})
            continue
        sol = solve_ivp(lambda _t, s: np.concatenate([s[3:], acceleration(s[:3], j2)]),
                        (t, tk), y, method="DOP853", rtol=rtol, atol=atol)
        if not sol.success:
            raise RuntimeError(sol.message)
        y = sol.y[:, -1]
        t = tk
        out.append({"t": sol.t[-1], "r": y[:3].copy(), "v": y[3:].copy(), "evaluations": int(sol.nfev)})
    return out


def elements_to_state(el: Elements, mu: float = MU):
    p = el.a * (1 - el.e**2)
    r_pf = p / (1 + el.e * math.cos(el.nu)) * np.array([math.cos(el.nu), math.sin(el.nu), 0.0])
    v_pf = math.sqrt(mu / p) * np.array([-math.sin(el.nu), el.e + math.cos(el.nu), 0.0])

    def rz(t):
        c, s = math.cos(t), math.sin(t)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

    def rx(t):
        c, s = math.cos(t), math.sin(t)
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

    q = rz(el.raan) @ rx(el.i) @ rz(el.argp)
    return q @ r_pf, q @ v_pf


def state_to_elements(r, v, mu: float = MU) -> Elements:
    """General (non-singular) case only: the reference for well-conditioned orbits."""
    r = np.asarray(r, float)
    v = np.asarray(v, float)
    h = np.cross(r, v)
    n = np.cross([0.0, 0.0, 1.0], h)
    rn = np.linalg.norm(r)
    ev = ((v @ v - mu / rn) * r - (r @ v) * v) / mu
    e = float(np.linalg.norm(ev))
    energy = v @ v / 2 - mu / rn
    a = -mu / (2 * energy)
    i = math.acos(h[2] / np.linalg.norm(h))
    raan = math.atan2(n[1], n[0])
    argp = math.acos(np.clip(n @ ev / (np.linalg.norm(n) * e), -1, 1))
    if ev[2] < 0:
        argp = 2 * math.pi - argp
    nu = math.acos(np.clip(ev @ r / (e * rn), -1, 1))
    if r @ v < 0:
        nu = 2 * math.pi - nu
    return Elements(float(a), e, i, raan % (2 * math.pi), argp, nu)


def kepler(r0, v0, dt: float, mu: float = MU):
    """Exact two-body solution: Kepler's equation by Newton's method on the eccentric (or
    hyperbolic) anomaly, a different route from the C++ universal-variable solver."""
    el = state_to_elements(r0, v0, mu)
    e = el.e
    if e < 1:
        ea = 2 * math.atan(math.sqrt((1 - e) / (1 + e)) * math.tan(el.nu / 2))
        m = ea - e * math.sin(ea) + math.sqrt(mu / el.a**3) * dt
        x = m
        for _ in range(100):
            x -= (x - e * math.sin(x) - m) / (1 - e * math.cos(x))
        nu = 2 * math.atan(math.sqrt((1 + e) / (1 - e)) * math.tan(x / 2))
    else:
        f = 2 * math.atanh(math.sqrt((e - 1) / (e + 1)) * math.tan(el.nu / 2))
        m = e * math.sinh(f) - f + math.sqrt(mu / (-el.a) ** 3) * dt
        x = math.asinh(m / e)
        for _ in range(100):
            x -= (e * math.sinh(x) - x - m) / (e * math.cosh(x) - 1)
        nu = 2 * math.atan(math.sqrt((e + 1) / (e - 1)) * math.tanh(x / 2))
    return elements_to_state(Elements(el.a, e, el.i, el.raan, el.argp, nu), mu)


def j2_secular_rates(a: float, e: float, i: float):
    """(dRAAN/dt, dargp/dt) in rad/s from first-order secular J2 theory."""
    n = math.sqrt(MU / a**3)
    k = n * J2 * (R_EARTH / (a * (1 - e * e))) ** 2
    return -1.5 * k * math.cos(i), 0.75 * k * (5 * math.cos(i) ** 2 - 1)


def hohmann(r1: float, r2: float, mu: float = MU):
    """(dv1, dv2, time) by vis-viva at the two apsides of the transfer ellipse."""
    a = (r1 + r2) / 2
    dv1 = math.sqrt(mu * (2 / r1 - 1 / a)) - math.sqrt(mu / r1)
    dv2 = math.sqrt(mu / r2) - math.sqrt(mu * (2 / r2 - 1 / a))
    return dv1, dv2, math.pi * math.sqrt(a**3 / mu)


def lambert_shoot(r1, r2, tof: float, v_guess, mu: float = MU):
    """Lambert's problem by shooting: find v1 such that the numerically integrated two-body arc
    (DOP853) from r1 reaches r2 after tof (scipy fsolve). A different method from the C++
    universal-variable bisection; it needs a starting guess near the answer."""
    from scipy.optimize import fsolve
    r1 = np.asarray(r1, float)
    r2 = np.asarray(r2, float)
    scale = float(np.linalg.norm(r2))

    def arc(v):
        return propagate(r1, v, 0.0, [tof], j2=False, rtol=1e-13, atol=1e-6)[0]

    def miss(v):
        return (arc(v)["r"] - r2) / scale

    # The integrated arc carries noise of about 1e-11 relative, so fsolve can stop short of
    # its tolerance with "not making good progress"; the miss distance decides instead.
    v1, _, _, msg = fsolve(miss, np.asarray(v_guess, float), xtol=1e-12, full_output=True)
    if np.linalg.norm(miss(v1)) * scale > 1e-2:
        raise RuntimeError(msg)
    return v1, arc(v1)["v"]


EARTH_MOON_MU = 4.9028e12 / (MU + 4.9028e12)


def cr3bp_rhs(_t, s, mu: float = EARTH_MOON_MU):
    x, y, z, vx, vy, vz = s
    d1 = math.sqrt((x + mu) ** 2 + y * y + z * z)
    d2 = math.sqrt((x - 1 + mu) ** 2 + y * y + z * z)
    k1, k2 = (1 - mu) / d1**3, mu / d2**3
    return [vx, vy, vz, x - k1 * (x + mu) - k2 * (x - 1 + mu) + 2 * vy, y - k1 * y - k2 * y - 2 * vx,
            -k1 * z - k2 * z]


def cr3bp_jacobi(s, mu: float = EARTH_MOON_MU) -> float:
    x, y, z, vx, vy, vz = s
    d1 = math.sqrt((x + mu) ** 2 + y * y + z * z)
    d2 = math.sqrt((x - 1 + mu) ** 2 + y * y + z * z)
    return x * x + y * y + 2 * (1 - mu) / d1 + 2 * mu / d2 - (vx * vx + vy * vy + vz * vz)


def cr3bp_propagate(s0, t1: float, mu: float = EARTH_MOON_MU, rtol: float = 1e-12, atol: float = 1e-9):
    sol = solve_ivp(cr3bp_rhs, (0.0, t1), list(s0), method="DOP853", rtol=rtol, atol=atol, args=(mu,))
    if not sol.success:
        raise RuntimeError(sol.message)
    return sol.y[:, -1], int(sol.nfev)


def lagrange_points(mu: float = EARTH_MOON_MU):
    """x of L1, L2, L3 from the classical quintics in the distance gamma to the nearer
    primary (L1, L2: from the Moon; L3: from the Earth), roots by numpy (companion matrix)."""
    def root(c):
        r = np.roots(c)
        r = r[np.abs(r.imag) < 1e-12].real
        return float(r[r > 0][0])
    g1 = root([1, -(3 - mu), 3 - 2 * mu, -mu, 2 * mu, -mu])
    g2 = root([1, 3 - mu, 3 - 2 * mu, -mu, -2 * mu, -mu])
    g3 = root([1, 2 + mu, 1 + 2 * mu, -(1 - mu), -2 * (1 - mu), -(1 - mu)])
    return 1 - mu - g1, 1 - mu + g2, -mu - g3


# --- Phase 12c: time scales (F4), analytic Moon (F3), gravity level G2 (F2) ------------------

# IANA leap-seconds.list (IERS Bulletin C), expires 2027-06-28: (first UTC date, TAI - UTC).
LEAP_SECONDS = [
    ((1972, 1, 1), 10), ((1972, 7, 1), 11), ((1973, 1, 1), 12), ((1974, 1, 1), 13), ((1975, 1, 1), 14),
    ((1976, 1, 1), 15), ((1977, 1, 1), 16), ((1978, 1, 1), 17), ((1979, 1, 1), 18), ((1980, 1, 1), 19),
    ((1981, 7, 1), 20), ((1982, 7, 1), 21), ((1983, 7, 1), 22), ((1985, 7, 1), 23), ((1988, 1, 1), 24),
    ((1990, 1, 1), 25), ((1991, 1, 1), 26), ((1992, 7, 1), 27), ((1993, 7, 1), 28), ((1994, 7, 1), 29),
    ((1996, 1, 1), 30), ((1997, 7, 1), 31), ((1999, 1, 1), 32), ((2006, 1, 1), 33), ((2009, 1, 1), 34),
    ((2012, 7, 1), 35), ((2015, 7, 1), 36), ((2017, 1, 1), 37),
]


def tt_from_utc(year, month, day, hour=0, minute=0, second=0.0) -> float:
    """TT seconds since J2000.0, with the standard library's calendar (datetime) doing the
    day counting: independent of the C++ days-from-civil routine."""
    import bisect
    import datetime as dt
    d = dt.date(year, month, day)
    if d < dt.date(1972, 1, 1) or d >= dt.date(2027, 6, 28):
        raise ValueError("outside the leap-second table")
    k = bisect.bisect_right([dt.date(*x[0]) for x in LEAP_SECONDS], d) - 1
    days = (d - dt.date(2000, 1, 1)).days
    return days * 86400.0 - 43200.0 + hour * 3600 + minute * 60 + second + LEAP_SECONDS[k][1] + 32.184


MOON_GM = 4.9028e12
OBLIQUITY_J2000 = math.radians(84381.406 / 3600)


def moon_state(tdb_s: float):
    """The analytic Moon (JPL mean ecliptic elements, DE405/LE405 fit, epoch J2000 TDB), written
    with rotation matrices and a numerical derivative: independent of the C++ formulas."""
    year, day = 365.25 * 86400, 86400.0
    w_node = -2 * math.pi / (18.600 * year)
    w_argp = 2 * math.pi / (5.997 * year)
    w_m = 2 * math.pi / (27.322 * day) - w_node - w_argp

    def pos(t):
        m = math.radians(135.27) + w_m * t
        e = 0.0554
        big_e = m
        for _ in range(30):
            big_e -= (big_e - e * math.sin(big_e) - m) / (1 - e * math.cos(big_e))
        a = 384_400e3
        p_orb = np.array([a * (math.cos(big_e) - e), a * math.sqrt(1 - e * e) * math.sin(big_e), 0.0])

        def rz(x):
            c, s = math.cos(x), math.sin(x)
            return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

        def rx(x):
            c, s = math.cos(x), math.sin(x)
            return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

        q = rx(OBLIQUITY_J2000) @ rz(math.radians(125.08) + w_node * t) @ rx(math.radians(5.16)) \
            @ rz(math.radians(318.15) + w_argp * t)
        return q @ p_orb

    h = 20.0
    return pos(tdb_s), (pos(tdb_s + h) - pos(tdb_s - h)) / (2 * h)


def propagate_g2(r0, v0, epoch_tdb_s: float, t1: float, rtol: float = 1e-12, atol: float = 1e-9):
    """G2 (Earth with J2, plus the analytic Moon) with SciPy's DOP853."""
    def rhs(t, s):
        r = s[:3]
        rm, _ = moon_state(epoch_tdb_s + t)
        d = r - rm
        am = -MOON_GM * (d / np.linalg.norm(d) ** 3 + rm / np.linalg.norm(rm) ** 3)
        return np.concatenate([s[3:], acceleration(r, True) + am])

    sol = solve_ivp(rhs, (0.0, t1), np.concatenate([r0, v0]), method="DOP853", rtol=rtol, atol=atol)
    if not sol.success:
        raise RuntimeError(sol.message)
    return sol.y[:3, -1], sol.y[3:, -1], int(sol.nfev)


MOON_RADIUS = 1737.4e3  # IAU WGCCRE lunar reference sphere (Archinal et al. 2018)


def geodetic_altitude(r) -> float:
    """WGS 84 height by Bowring's closed-form latitude followed by one refinement (independent of
    the C++ fixed-point iteration)."""
    x, y, z = r
    a = R_EARTH
    f = FLATTENING
    b = a * (1 - f)
    e2 = f * (2 - f)
    ep2 = e2 / (1 - e2)
    p = math.hypot(x, y)
    th = math.atan2(z * a, p * b)
    lat = math.atan2(z + ep2 * b * math.sin(th) ** 3, p - e2 * a * math.cos(th) ** 3)
    for _ in range(3):
        n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
        lat = math.atan2(z + e2 * n * math.sin(lat), p)
    n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    return p / math.cos(lat) - n if abs(math.cos(lat)) > 0.5 else z / math.sin(lat) - n * (1 - e2)


def fly_free_return(r0, v0, tli_tdb_s: float, entry_altitude: float = 120e3, days: float = 12.0):
    """Fly a TLI state under G2 with SciPy (DOP853, rtol 1e-12) and locate, with solve_ivp's own
    event finder, the closest approach to the Moon and the first downward crossing of the entry
    altitude after it. Returns (perilune altitude, perilune time, entry fpa deg, entry speed, entry time)."""
    def rhs(t, s):
        r = s[:3]
        rm, _ = moon_state(tli_tdb_s + t)
        d = r - rm
        am = -MOON_GM * (d / np.linalg.norm(d) ** 3 + rm / np.linalg.norm(rm) ** 3)
        return np.concatenate([s[3:], acceleration(r, True) + am])

    def moon_rr(t, s):
        rm, vm = moon_state(tli_tdb_s + t)
        return float((s[:3] - rm) @ (s[3:] - vm))
    moon_rr.direction = 1.0

    def entry(t, s):
        return geodetic_altitude(s[:3]) - entry_altitude
    entry.direction = -1.0
    entry.terminal = True

    sol = solve_ivp(rhs, (0.0, days * 86400), np.concatenate([r0, v0]), method="DOP853", rtol=1e-12,
                    atol=1e-9, events=[moon_rr, entry])
    tp = sol.t_events[0][0]
    sp = sol.y_events[0][0]
    rm, _ = moon_state(tli_tdb_s + tp)
    peri_alt = np.linalg.norm(sp[:3] - rm) - MOON_RADIUS
    entries = [(t, s) for t, s in zip(sol.t_events[1], sol.y_events[1]) if t > tp]
    if not entries:
        return peri_alt, tp, None, None, None
    te, se = entries[0]
    fpa = math.degrees(math.asin(se[:3] @ se[3:] / (np.linalg.norm(se[:3]) * np.linalg.norm(se[3:]))))
    return peri_alt, tp, fpa, float(np.linalg.norm(se[3:])), te


# --- Phase 14: JPL ephemeris tables (F3) and gravity level G3 --------------------------------

EPHEMERIS_DIR = pathlib.Path(__file__).resolve().parents[2] / "data" / "ephemeris"
MOON_TABLE = EPHEMERIS_DIR / "horizons_moon_geocentric_2026-11_2027-12_2h.txt"
SUN_TABLE = EPHEMERIS_DIR / "horizons_sun_geocentric_2026-11_2027-12_12h.txt"


def sha256_ok(directory: pathlib.Path = EPHEMERIS_DIR) -> dict:
    """Check every file listed in SHA256SUMS; returns {name: True/False}."""
    import hashlib
    out = {}
    for line in (directory / "SHA256SUMS").read_text().splitlines():
        digest, name = line.split()
        out[name] = hashlib.sha256((directory / name).read_bytes()).hexdigest() == digest
    return out


class HorizonsTable:
    """Independent reader for a Horizons CSV vector table: times from the Julian-date column
    (a different route from the C++ reader, which uses the calendar column), states in SI, and a
    SciPy CubicHermiteSpline through positions and velocities."""

    def __init__(self, path):
        import re
        from scipy.interpolate import CubicHermiteSpline
        text = pathlib.Path(path).read_text()
        head, body = text.split("$$SOE", 1)
        body = body.split("$$EOE", 1)[0]
        gm = re.search(r"GM, km\^3/s\^2\s*=\s*([0-9.]+)", head)
        self.gm = float(gm.group(1)) * 1e9
        self.source = re.search(r"\{source: (DE\d+)\}", head).group(1)
        rows = [line.split(",") for line in body.strip().splitlines()]
        jd = np.array([float(r[0]) for r in rows])
        self.t = np.round((jd - 2451545.0) * 86400.0 * 1e3) / 1e3  # to the ms the 9 decimals allow
        xv = np.array([[float(x) for x in r[2:8]] for r in rows]) * 1e3
        self.r, self.v = xv[:, :3], xv[:, 3:]
        self._spline = CubicHermiteSpline(self.t, self.r, self.v, axis=0)

    def state(self, tdb_s: float):
        if not self.t[0] <= tdb_s <= self.t[-1]:
            raise ValueError("outside the table")
        return self._spline(tdb_s), self._spline(tdb_s, 1)


def fly_free_return_g3(r0, v0, tli_tdb_s: float, moon: "HorizonsTable", sun: "HorizonsTable",
                       entry_altitude: float = 120e3, days: float = 12.0):
    """G3 re-flight with SciPy: Earth J2, Moon and Sun from HorizonsTable splines, events by
    solve_ivp. Returns (perilune altitude, perilune time, entry fpa deg, entry speed, entry time)."""
    def third(gm, r, rb):
        d = r - rb
        return -gm * (d / np.linalg.norm(d) ** 3 + rb / np.linalg.norm(rb) ** 3)

    def rhs(t, s):
        r = s[:3]
        rm, _ = moon.state(tli_tdb_s + t)
        rs, _ = sun.state(tli_tdb_s + t)
        return np.concatenate([s[3:], acceleration(r, True) + third(moon.gm, r, rm) + third(sun.gm, r, rs)])

    def moon_rr(t, s):
        rm, vm = moon.state(tli_tdb_s + t)
        return float((s[:3] - rm) @ (s[3:] - vm))
    moon_rr.direction = 1.0

    def entry(t, s):
        return geodetic_altitude(s[:3]) - entry_altitude
    entry.direction = -1.0
    entry.terminal = True

    sol = solve_ivp(rhs, (0.0, days * 86400), np.concatenate([r0, v0]), method="DOP853", rtol=1e-12,
                    atol=1e-9, events=[moon_rr, entry])
    tp, sp = sol.t_events[0][0], sol.y_events[0][0]
    rm, _ = moon.state(tli_tdb_s + tp)
    peri_alt = np.linalg.norm(sp[:3] - rm) - MOON_RADIUS
    entries = [(t, s) for t, s in zip(sol.t_events[1], sol.y_events[1]) if t > tp]
    if not entries:
        return peri_alt, tp, None, None, None
    te, se = entries[0]
    fpa = math.degrees(math.asin(se[:3] @ se[3:] / (np.linalg.norm(se[:3]) * np.linalg.norm(se[3:]))))
    return peri_alt, tp, fpa, float(np.linalg.norm(se[3:])), te


# --- Phase 15: atmospheric entry (H2, H7, P15-01 to P15-03) ----------------------------------

SUTTON_GRAVES = 0.1112 / (2 * math.sqrt(101325.0))  # from K = 0.1112 (NASA TR R-376, Table II)


def entry_density(z: float, upper_air: str = "isothermal") -> float:
    """USSA-1976 from the independent Python implementation (reference_6dof.ussa1976) to 86 km;
    above it vacuum or the isothermal continuation with the scale height at 86 km."""
    from vtvl.reference_6dof import _H_TOP, ussa1976
    r0 = 6356766.0
    z_top = r0 * _H_TOP / (r0 - _H_TOP)  # the geometric altitude of the model's top (86 km)
    if z < z_top:
        return ussa1976(max(z, 0.0), r0)[1]
    if upper_air == "vacuum":
        return 0.0
    p, rho, _ = ussa1976(z_top * (1 - 1e-15), r0)
    t = p * 0.0289644 / (8.31432 * rho)
    g = 9.80665 * (r0 / (r0 + 86000.0)) ** 2
    return rho * math.exp(-(z - 86000.0) / (8.31432 * t / (0.0289644 * g)))


def _cross(a, b):
    """3-vector cross product written out: np.cross costs about 50 us per call on short vectors,
    which dominated the entry reference's run time."""
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def fly_entry(speed: float, fpa_deg: float, bank_deg: float, lift_to_drag: float = 0.3, beta: float = 300.0,
              nose_radius: float = 1.0, upper_air: str = "isothermal", interface: float = 120e3,
              capture: float = 25e3):
    """Constant-bank entry from an equatorial eastward interface state, with SciPy (DOP853) and
    solve_ivp events for capture and skip-out. The heat load is integrated as a seventh state
    component; the peak deceleration and heat flux are found on a 0.5 s grid of the dense output
    and refined by a bounded scalar optimiser. Returns a dict like the C++ `vtvl_orbit entry`."""
    from scipy.optimize import minimize_scalar
    w = OMEGA_EARTH
    g = math.radians(fpa_deg)
    sigma = math.radians(bank_deg)
    cs, ss = math.cos(sigma), math.sin(sigma)
    r0 = np.array([R_EARTH + interface, 0.0, 0.0])
    v0 = speed * np.array([math.sin(g), math.cos(g), 0.0])

    def aero(s):
        r, v = s[:3], s[3:6]
        rho = entry_density(geodetic_altitude(r), upper_air)
        vr = np.array([v[0] + w * r[1], v[1] - w * r[0], v[2]])  # v - omega z x r
        vn = math.sqrt(vr @ vr)
        if rho <= 0.0:
            return np.zeros(3), rho, vn
        vh = vr / vn
        up = r / math.sqrt(r @ r)
        l0 = up - (up @ vh) * vh
        l0 /= math.sqrt(l0 @ l0)
        lift = cs * l0 + ss * _cross(vh, l0)
        return 0.5 * rho * vn * vn / beta * (-vh + lift_to_drag * lift), rho, vn

    def heat(rho, vn):
        return SUTTON_GRAVES * math.sqrt(rho / nose_radius) * vn ** 3 if rho > 0 else 0.0

    def rhs(t, s):
        a, rho, vn = aero(s)
        return np.concatenate([s[3:6], acceleration(s[:3], True) + a, [heat(rho, vn)]])

    def captured(t, s):
        return geodetic_altitude(s[:3]) - capture
    captured.terminal, captured.direction = True, -1.0

    def skipped(t, s):
        return geodetic_altitude(s[:3]) - interface if t > 1.0 else -1.0
    skipped.terminal, skipped.direction = True, 1.0

    sol = solve_ivp(rhs, (0.0, 3600.0), np.concatenate([r0, v0, [0.0]]), method="DOP853", rtol=1e-10,
                    atol=1e-6, events=[captured, skipped], dense_output=True)
    outcome = "captured" if sol.t_events[0].size else "skipped out" if sol.t_events[1].size else "time limit"
    t_end = float(sol.t[-1])

    def g_load(t):
        return float(np.linalg.norm(aero(sol.sol(t))[0])) / 9.80665

    def q_flux(t):
        _, rho, vn = aero(sol.sol(t))
        return heat(rho, vn)

    def peak(f):
        grid = np.append(np.arange(0.0, t_end, 0.5), t_end)
        vals = [f(t) for t in grid]
        k = int(np.argmax(vals))
        lo, hi = grid[max(k - 1, 0)], grid[min(k + 1, grid.size - 1)]
        if hi <= lo:
            return vals[k], float(grid[k])
        res = minimize_scalar(lambda t: -f(t), bounds=(lo, hi), method="bounded", options={"xatol": 1e-4})
        return (-res.fun, float(res.x)) if -res.fun > vals[k] else (vals[k], float(grid[k]))

    pg, pg_t = peak(g_load)
    pq, _ = peak(q_flux)
    return {"outcome": outcome, "peak_g": pg, "peak_g_time": pg_t, "peak_heat_flux": pq,
            "heat_load": float(sol.y[6, -1]), "duration": t_end}


def replay_bank_profile(speed: float, fpa_deg: float, times, banks, step: float = 0.5, lift_to_drag: float = 0.3,
                        beta: float = 300.0, nose_radius: float = 1.0, density_scale: float = 1.0):
    """Re-fly a guided entry from its logged bank angles (held over each 0.5 s step), with the
    independent SciPy dynamics and USSA-1976 of this module: the check that the C++ guided
    trajectory follows the physics for the bank it flew. Returns (final r, final v, peak g)."""
    w = OMEGA_EARTH
    g = math.radians(fpa_deg)
    y = np.concatenate([[R_EARTH + 120e3, 0.0, 0.0], speed * np.array([math.sin(g), math.cos(g), 0.0])])
    peak = 0.0

    def aero(s, cs, ss):
        r, v = s[:3], s[3:6]
        rho = density_scale * entry_density(geodetic_altitude(r))
        vr = np.array([v[0] + w * r[1], v[1] - w * r[0], v[2]])
        vn = math.sqrt(vr @ vr)
        if rho <= 0.0:
            return np.zeros(3)
        vh = vr / vn
        up = r / math.sqrt(r @ r)
        l0 = up - (up @ vh) * vh
        l0 /= math.sqrt(l0 @ l0)
        return 0.5 * rho * vn * vn / beta * (-vh + lift_to_drag * (cs * l0 + ss * _cross(vh, l0)))

    for t0, bank in zip(times, banks):
        cs, ss = math.cos(bank), math.sin(bank)
        sol = solve_ivp(lambda t, s: np.concatenate([s[3:6], acceleration(s[:3], True) + aero(s, cs, ss)]),
                        (t0, t0 + step), y, method="DOP853", rtol=1e-10, atol=1e-6)
        y = sol.y[:, -1]
        peak = max(peak, float(np.linalg.norm(aero(y, cs, ss))) / 9.80665)
    return y[:3], y[3:6], peak


def corridor_edges(speed: float, **kw):
    """Corridor edges by brentq on the SciPy entry: (steep edge, shallow edge) in degrees."""
    from scipy.optimize import brentq
    steep = brentq(lambda f: fly_entry(speed, f, 0.0, **kw)["peak_g"] - 10.0, -12.0, -5.5, xtol=1e-6)
    shallow = brentq(lambda f: 1.0 if fly_entry(speed, f, 180.0, **kw)["outcome"] == "skipped out" else -1.0,
                     -6.0, -3.0, xtol=1e-5)
    return steep, shallow


def run_cpp(exe: Path, mode: str, *args) -> dict:
    """Run the C++ `vtvl_orbit` program; numbers pass as repr so nothing is rounded."""
    cmd = [str(exe), mode] + [a if isinstance(a, str) else repr(float(a)) for a in args]
    done = subprocess.run(cmd, capture_output=True, text=True, timeout=120, check=True)
    return json.loads(done.stdout)


if __name__ == "__main__":
    for name, el in [("LEO 400 km, 51.6 deg", Elements(R_EARTH + 400e3, 0.0005, math.radians(51.6), 0.3, 0.2, 0.0)),
                     ("GTO", Elements(24_396e3, 0.7306, math.radians(28.5), 1.0, 3.0, 0.5))]:
        r, v = elements_to_state(el)
        period = 2 * math.pi * math.sqrt(el.a**3 / MU)
        res = propagate(r, v, 0.0, [period])[0]
        dr, dw = j2_secular_rates(el.a, el.e, el.i)
        print(f"{name}: period {period:.1f} s, after one orbit with J2 |dr| = "
              f"{np.linalg.norm(res['r'] - r):.1f} m, RAAN drift {math.degrees(dr) * 86400:.3f} deg/day, "
              f"apsidal {math.degrees(dw) * 86400:.3f} deg/day")

"""Booster return to the launch site, 3-DoF: independent Python reference (Phase 19; decisions
H1, H2, S-08, P19-01 to P19-10; MATHEMATICAL_MODEL section 38).

What this module does independently of the C++ (`src/orbit/recovery.cpp`):
  * the frames: WGS 84 geodetic <-> ECEF (Bowring + refinement, not the C++ iteration), the pad
    ENU, tower and zone frames, ECI <-> ECEF with the Earth's rotation;
  * the equations of motion (point mass, J2, USSA-1976, drag on the air-relative velocity,
    pressure-dependent Isp, the throttle law and the 4 g cap), integrated with SciPy;
  * the impact predictor (ballistic, to geodetic height 0) with its peak q and heating;
  * the approach-gate criteria and their margins;
  * REPLAY: the C++ program writes every integrated segment (time span, thrust direction, engine
    fraction, commanded acceleration); flying the same segments here must give the same end state.
    The guidance DECISIONS (where to point, when to cut off) are the C++'s; replay checks that the
    flight they produce is the physics both codes agree on, and the criteria are re-evaluated
    here from the replayed state.

Reaching the approach gate is NOT tower capture (S-08). All geometry is hypothetical test
geometry (UNRESOLVED).
"""
from __future__ import annotations

import csv
import json
import math
import subprocess
import tomllib
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

from vtvl import ascent
from vtvl.ascent import G0, atmosphere, gravity, isp_at_pressure
from vtvl.orbit import FLATTENING, MU, OMEGA_EARTH, R_EARTH

ROOT = Path(__file__).resolve().parents[2]
RECOVERY_FILE = ROOT / "config" / "recovery" / "expansion_recovery.toml"
OMEGA = np.array([0.0, 0.0, OMEGA_EARTH])
SUTTON_GRAVES = 0.1112 / (2 * math.sqrt(101325.0))  # NASA TR R-376 Table II, as entry.hpp
RTOL = 1e-11
ATOL = 1e-8


# --- Frames ------------------------------------------------------------------------------------

E2 = FLATTENING * (2 - FLATTENING)


def to_ecef(lat: float, lon: float, h: float) -> np.ndarray:
    n = R_EARTH / math.sqrt(1 - E2 * math.sin(lat) ** 2)
    return np.array([(n + h) * math.cos(lat) * math.cos(lon), (n + h) * math.cos(lat) * math.sin(lon),
                     (n * (1 - E2) + h) * math.sin(lat)])


def geodetic(r) -> tuple[float, float, float]:
    """(lat, lon, h) by Bowring's formula and three refinements (independent of the C++)."""
    x, y, z = r
    b = R_EARTH * (1 - FLATTENING)
    ep2 = E2 / (1 - E2)
    p = math.hypot(x, y)
    th = math.atan2(z * R_EARTH, p * b)
    lat = math.atan2(z + ep2 * b * math.sin(th) ** 3, p - E2 * R_EARTH * math.cos(th) ** 3)
    for _ in range(3):
        n = R_EARTH / math.sqrt(1 - E2 * math.sin(lat) ** 2)
        lat = math.atan2(z + E2 * n * math.sin(lat), p)
    n = R_EARTH / math.sqrt(1 - E2 * math.sin(lat) ** 2)
    h = p / math.cos(lat) - n if abs(math.cos(lat)) > 0.5 else z / math.sin(lat) - n * (1 - E2)
    return lat, math.atan2(y, x), h


def height(r) -> float:
    return geodetic(r)[2]


def enu_axes(lat: float, lon: float):
    e = np.array([-math.sin(lon), math.cos(lon), 0.0])
    n = np.array([-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat)])
    u = np.array([math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat)])
    return e, n, u


def rot_z(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def eci_to_ecef(r, t: float) -> np.ndarray:
    return rot_z(-OMEGA_EARTH * t) @ np.asarray(r)


def ecef_to_eci(r, t: float) -> np.ndarray:
    return rot_z(OMEGA_EARTH * t) @ np.asarray(r)


def ground_velocity_ecef(y, t: float) -> np.ndarray:
    r, v = np.asarray(y[:3]), np.asarray(y[3:6])
    return eci_to_ecef(v - np.cross(OMEGA, r), t)


@dataclass(frozen=True)
class Site:
    pad_latitude_deg: float
    tower_e: float
    tower_n: float
    catch_height: float
    gate_height: float
    zone_e: float
    zone_n: float
    zone_radius: float
    keepout_radius: float
    # P20-01 (downrange): the site as a geodetic ground point; zone_e / zone_n are then offsets in
    # the SITE's local ENU. None: launch-site mode (pad ENU tower_e, tower_n).
    site_lat_deg: float | None = None
    site_lon_deg: float | None = None

    @property
    def downrange(self) -> bool:
        return self.site_lat_deg is not None and self.site_lon_deg is not None


@dataclass(frozen=True)
class Frames:
    pad: np.ndarray
    e: np.ndarray
    n: np.ndarray
    u: np.ndarray
    tower: np.ndarray
    te: np.ndarray
    tn: np.ndarray
    tu: np.ndarray
    gate: np.ndarray
    zone: np.ndarray
    ze: np.ndarray
    zn: np.ndarray


def make_frames(s: Site) -> Frames:
    lat = math.radians(s.pad_latitude_deg)
    pad = to_ecef(lat, 0.0, 0.0)
    e, n, u = enu_axes(lat, 0.0)

    def below(de, dn):
        la, lo, _ = geodetic(pad + de * e + dn * n)
        return la, lo

    if s.downrange:
        tla, tlo = math.radians(s.site_lat_deg), math.radians(s.site_lon_deg)
    else:
        tla, tlo = below(s.tower_e, s.tower_n)
    te, tn, tu = enu_axes(tla, tlo)
    if s.downrange:
        zla, zlo, _ = geodetic(to_ecef(tla, tlo, 0.0) + s.zone_e * te + s.zone_n * tn)
    else:
        zla, zlo = below(s.zone_e, s.zone_n)
    ze, zn, _ = enu_axes(zla, zlo)
    return Frames(pad, e, n, u, to_ecef(tla, tlo, 0.0), te, tn, tu, to_ecef(tla, tlo, s.gate_height),
                  to_ecef(zla, zlo, 0.0), ze, zn)


def pad_enu(f: Frames, r_ecef) -> np.ndarray:
    d = np.asarray(r_ecef) - f.pad
    return np.array([d @ f.e, d @ f.n, d @ f.u])


def tower_axis_distance(f: Frames, r_ecef) -> float:
    d = np.asarray(r_ecef) - f.tower
    return math.hypot(d @ f.te, d @ f.tn)


def zone_distance(f: Frames, r_ecef) -> float:
    d = np.asarray(r_ecef) - f.zone
    return math.hypot(d @ f.ze, d @ f.zn)


# --- Configuration -----------------------------------------------------------------------------

class RecoveryConfigError(ValueError):
    pass


_P = (lambda x: x > 0, "> 0")
_F = (lambda x: 0 < x <= 1, "in (0, 1]")
_ANY = (lambda x: True, "a number")
SCHEMA = {
    "engines": {"boostback_fraction": _F, "landing_fraction": _F, "entry_fraction": _F,
                "throttle_min": (lambda x: 0 <= x <= 1, "in [0, 1]"), "throttle_max": _F, "max_accel_g": _P,
                "turn_rate_deg_s": _P},
    "aero": {"cd": (lambda x: x >= 0, ">= 0"), "diameter_m": _P, "nose_radius_m": _P},
    "site": {"pad_latitude_deg": (lambda x: -90 < x < 90, "in (-90, 90)"), "tower_e_m": _ANY, "tower_n_m": _ANY,
             "catch_height_m": _P, "gate_height_m": _P, "zone_e_m": _ANY, "zone_n_m": _ANY, "zone_radius_m": _P,
             "keepout_radius_m": _P},
    "gate": {"horizontal_position_m": _P, "vertical_position_m": _P, "horizontal_speed_mps": _P,
             "vertical_speed_mps": _P},
    "limits": {"q_limit_pa": _P, "heat_limit_w_m2": _P, "entry_interface_m": _P},
    "guidance": {"flip_tolerance_deg": _P, "boostback_tolerance_m": _P, "landing_plan_throttle": _F,
                 "ignition_grid_s": _P, "abort_margin": _F, "dt_s": _P,
                 "boostback_vertical": (lambda x: x in (0, 1), "0 or 1")},
    "entry_steering": {"tilt_max_deg": (lambda x: 0 <= x < 90, "in [0, 90)"), "miss_tolerance_m": _P,
                       "reserve_update_s": _P},
    "environment": {"density_scale": _P, "wind_east_mps": _ANY, "wind_north_mps": _ANY,
                    "wind_ceiling_m": (lambda x: x >= 0, ">= 0")},
    "downrange": {"uprange_m": (lambda x: x >= 0, ">= 0 (0: launch-site mode)"),
                  "burned_site": (lambda x: x in (0, 1), "0 (P20-01 natural impact) or 1 (P21-01 burned trajectory)")},
    "numerics": {"rtol": _P, "atol": _P, "max_steps_per_second": (lambda x: x >= 1, ">= 1")},
}
DOWNRANGE_FILE = ROOT / "config" / "recovery" / "expansion_downrange.toml"
DISPERSION_FILE = ROOT / "config" / "recovery" / "downrange_dispersions.toml"


@dataclass(frozen=True)
class Environment:
    """P20-04: the atmosphere as flown. Wind: local east/north components [m/s] below the ceiling."""
    density_scale: float = 1.0
    wind_east: float = 0.0
    wind_north: float = 0.0
    wind_ceiling: float = 20000.0


NOMINAL = Environment()


def environment_from_file(config: Path = RECOVERY_FILE) -> Environment:
    e = load_config(config)["environment"]
    return Environment(e["density_scale"], e["wind_east_mps"], e["wind_north_mps"], e["wind_ceiling_m"])


def load_config(path: Path = RECOVERY_FILE) -> dict:
    """Every key required; unknown tables or keys refused; ranges checked."""
    d = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    for table in d:
        if table not in SCHEMA:
            raise RecoveryConfigError(f"unknown table [{table}]")
    for table, keys in SCHEMA.items():
        if table not in d:
            raise RecoveryConfigError(f"missing table [{table}]")
        for k in d[table]:
            if k not in keys:
                raise RecoveryConfigError(f"unknown key {table}.{k}")
        for k, (ok, what) in keys.items():
            if k not in d[table]:
                raise RecoveryConfigError(f"missing key {table}.{k}")
            x = d[table][k]
            if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or not ok(x):
                raise RecoveryConfigError(f"{table}.{k} = {x!r}: must be {what}")
    if d["engines"]["throttle_min"] > d["engines"]["throttle_max"]:
        raise RecoveryConfigError("engines.throttle_min > engines.throttle_max")
    if d["site"]["gate_height_m"] <= d["site"]["catch_height_m"]:
        raise RecoveryConfigError("site.gate_height_m must be above site.catch_height_m")
    return d


@dataclass(frozen=True)
class Booster:
    dry: float
    isp_sl: float
    isp_vac: float
    liftoff_rated_thrust: float
    boostback_fraction: float
    landing_fraction: float
    entry_fraction: float
    throttle_min: float
    throttle_max: float
    max_accel_g: float
    turn_rate_deg: float
    cd: float
    diameter: float
    nose_radius: float

    @property
    def area(self) -> float:
        return math.pi * self.diameter**2 / 4

    def mdot(self, fraction: float) -> float:
        return fraction * self.liftoff_rated_thrust / (G0 * self.isp_sl)


def booster_from_files(config: Path = RECOVERY_FILE, **kw) -> Booster:
    """Dry mass and Isp from the sizing; liftoff-rated thrust = booster_tw x liftoff mass x g0
    (the ascent's S-06 definition), computed, never typed in."""
    veh = ascent.vehicle_from_file()
    c = load_config(config)
    en, ae = c["engines"], c["aero"]
    values = dict(dry=veh.booster.dry, isp_sl=veh.booster.isp_sl, isp_vac=veh.booster.isp_vac,
                  liftoff_rated_thrust=veh.booster_tw * veh.liftoff_mass * G0,
                  boostback_fraction=en["boostback_fraction"], landing_fraction=en["landing_fraction"],
                  entry_fraction=en["entry_fraction"], throttle_min=en["throttle_min"],
                  throttle_max=en["throttle_max"], max_accel_g=en["max_accel_g"], turn_rate_deg=en["turn_rate_deg_s"],
                  cd=ae["cd"], diameter=ae["diameter_m"], nose_radius=ae["nose_radius_m"])
    values.update(kw)
    return Booster(**values)


def site_from_file(config: Path = RECOVERY_FILE, **kw) -> Site:
    s = load_config(config)["site"]
    values = dict(pad_latitude_deg=s["pad_latitude_deg"], tower_e=s["tower_e_m"], tower_n=s["tower_n_m"],
                  catch_height=s["catch_height_m"], gate_height=s["gate_height_m"], zone_e=s["zone_e_m"],
                  zone_n=s["zone_n_m"], zone_radius=s["zone_radius_m"], keepout_radius=s["keepout_radius_m"])
    values.update(kw)
    return Site(**values)


@dataclass(frozen=True)
class GateTolerance:
    horizontal_position: float
    vertical_position: float
    horizontal_speed: float
    vertical_speed: float


def tolerance_from_file(config: Path = RECOVERY_FILE, **kw) -> GateTolerance:
    g = load_config(config)["gate"]
    values = dict(horizontal_position=g["horizontal_position_m"], vertical_position=g["vertical_position_m"],
                  horizontal_speed=g["horizontal_speed_mps"], vertical_speed=g["vertical_speed_mps"])
    values.update(kw)
    return GateTolerance(**values)


# --- Equations of motion -----------------------------------------------------------------------

def thrust(b: Booster, fraction: float, accel: float, m: float, p: float) -> float:
    """Thrust [N]: throttle = clamp(accel m / F_avail, min, max); never above max_accel_g."""
    if fraction <= 0.0:
        return 0.0
    f_av = b.mdot(fraction) * G0 * isp_at_pressure(b.isp_sl, b.isp_vac, p)
    want = min(accel, b.max_accel_g * G0) * m
    tau = min(max(want / f_av, b.throttle_min), b.throttle_max)
    return min(tau * f_av, b.max_accel_g * G0 * m)


def v_air(env: Environment, y) -> np.ndarray:
    """Air-relative velocity (ECI): v - omega x r - wind (local east/north at the vehicle's
    ECI longitude, which is the same direction; zero above the ceiling)."""
    r, v = np.asarray(y[:3]), np.asarray(y[3:6])
    w = v - np.cross(OMEGA, r)
    if env.wind_east or env.wind_north:
        lat, lon, h = geodetic(r)
        if h < env.wind_ceiling:
            e, n, _ = enu_axes(lat, lon)
            w = w - env.wind_east * e - env.wind_north * n
    return w


def rhs(b: Booster, u, fraction: float, accel: float, y, env: Environment = NOMINAL):
    r, v, m = y[:3], y[3:6], y[6]
    p, rho, _ = atmosphere(max(height(r), -1e3))
    rho *= env.density_scale
    f = thrust(b, fraction, accel, m, p)
    a = gravity(r) + np.asarray(u) * (f / m)
    vr = v_air(env, y)
    if rho > 0.0:
        a = a - 0.5 * rho * np.linalg.norm(vr) * b.cd * b.area / m * vr
    isp = isp_at_pressure(b.isp_sl, b.isp_vac, p)
    mdot = -f / (G0 * isp) if f > 0 else 0.0
    return np.concatenate([v, a, [mdot, f / m]])


def heat(b: Booster, rho: float, vr: float) -> float:
    return SUTTON_GRAVES * math.sqrt(rho / b.nose_radius) * vr**3


@dataclass
class Impact:
    found: bool
    t: float = 0.0
    ecef: np.ndarray | None = None
    pad_e: float = 0.0
    pad_n: float = 0.0
    zone_distance: float = 0.0
    tower_distance: float = 0.0
    peak_q: float = 0.0
    peak_heat: float = 0.0
    min_tower_distance: float = math.inf


def predict_impact(b: Booster, site: Site, t: float, y, horizon: float = 2000.0, env: Environment = NOMINAL) -> Impact:
    """Ballistic (no thrust) to geodetic height 0 (P19-10), with the peaks along the way."""
    f = make_frames(site)
    y8 = np.zeros(8)
    y8[: len(y)] = y
    ev = lambda _t, yy: height(yy[:3])  # noqa: E731
    ev.terminal, ev.direction = True, -1
    sol = solve_ivp(lambda _t, yy: rhs(b, (1, 0, 0), 0.0, 0.0, yy, env), (t, t + horizon), y8,
                    method="DOP853", rtol=RTOL, atol=ATOL, events=ev, dense_output=True)
    if not sol.t_events[0].size:
        return Impact(False)
    ti = sol.t_events[0][0]
    yi = sol.y_events[0][0]
    imp = Impact(True, ti)
    imp.ecef = eci_to_ecef(yi[:3], ti)
    enu = pad_enu(f, imp.ecef)
    imp.pad_e, imp.pad_n = enu[0], enu[1]
    imp.zone_distance = zone_distance(f, imp.ecef)
    imp.tower_distance = tower_axis_distance(f, imp.ecef)
    for tt in np.arange(t, ti, 0.25):
        yy = sol.sol(tt)
        _, rho, _ = atmosphere(max(height(yy[:3]), 0.0))
        rho *= env.density_scale
        vr = np.linalg.norm(v_air(env, yy))
        imp.peak_q = max(imp.peak_q, 0.5 * rho * vr * vr)
        imp.peak_heat = max(imp.peak_heat, heat(b, rho, vr))
        imp.min_tower_distance = min(imp.min_tower_distance, tower_axis_distance(f, eci_to_ecef(yy[:3], tt)))
    return imp


def gate_checks(site: Site, tol: GateTolerance, t: float, y) -> list[dict]:
    """The four S-08 criteria in the tower frame, ground-relative velocity; margin = limit - |value|."""
    f = make_frames(site)
    d = eci_to_ecef(y[:3], t) - f.gate
    w = ground_velocity_ecef(y, t)
    rows = [("horizontal position error [m]", math.hypot(d @ f.te, d @ f.tn), tol.horizontal_position),
            ("vertical position error [m]", d @ f.tu, tol.vertical_position),
            ("horizontal speed [m/s]", math.hypot(w @ f.te, w @ f.tn), tol.horizontal_speed),
            ("vertical speed [m/s]", w @ f.tu, tol.vertical_speed)]
    return [{"name": n, "value": v, "limit": lim, "margin": lim - abs(v), "pass": abs(v) <= lim} for n, v, lim in rows]


# --- Replay of the C++ segments ----------------------------------------------------------------

def read_commands(path: Path) -> list[dict]:
    with open(path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    out = []
    for r in rows:
        acc = float(r["accel_cmd"])
        out.append({"t": float(r["t"]), "t_end": float(r["t_end"]), "phase": r["phase"],
                    "u": np.array([float(r["ux"]), float(r["uy"]), float(r["uz"])]), "fraction": float(r["fraction"]),
                    "accel": math.inf if acc < 0 else acc})
    return out


def replay(b: Booster, t0: float, y0, commands: list[dict], env: Environment = NOMINAL):
    """Fly the C++ segments with this module's dynamics; returns (t, y) at the end."""
    y = np.zeros(8)
    y[: len(y0)] = y0
    t = t0
    for c in commands:
        if abs(c["t"] - t) > 1e-9:
            raise ValueError(f"segments are not contiguous at t = {t} (next starts {c['t']})")
        if c["t_end"] > c["t"]:
            sol = solve_ivp(lambda _t, yy, c=c: rhs(b, c["u"], c["fraction"], c["accel"], yy, env), (c["t"], c["t_end"]), y,
                            method="DOP853", rtol=RTOL, atol=ATOL)
            if not sol.success:
                raise RuntimeError(sol.message)
            y = sol.y[:, -1]
        t = c["t_end"]
    return t, y


# --- The C++ program ---------------------------------------------------------------------------

def cpp_args(b: Booster, site: Site, tol: GateTolerance, t0: float, y0, config: Path = RECOVERY_FILE,
             commands: Path | None = None, no_abort: bool = False, start_phase: str | None = None,
             overrides: dict | None = None, env: Environment | None = None) -> list[str]:
    c = load_config(config)
    for (table, key), value in (overrides or {}).items():
        c[table][key] = value
    li, gu, nu, es = c["limits"], c["guidance"], c["numerics"], c["entry_steering"]
    if env is None:
        e = c["environment"]
        env = Environment(e["density_scale"], e["wind_east_mps"], e["wind_north_mps"], e["wind_ceiling_m"])
    args = ["recover", "--t0", repr(t0), "--state", *map(repr, map(float, y0[:7])),
            "--booster", repr(b.dry), repr(b.isp_sl), repr(b.isp_vac), "--liftoff-thrust", repr(b.liftoff_rated_thrust),
            "--fractions", repr(b.boostback_fraction), repr(b.landing_fraction), repr(b.entry_fraction),
            "--throttle", repr(b.throttle_min), repr(b.throttle_max), "--gmax", repr(b.max_accel_g),
            "--turn-rate", repr(b.turn_rate_deg), "--aero", repr(b.cd), repr(b.diameter), repr(b.nose_radius),
            "--site", *map(repr, (site.pad_latitude_deg, site.tower_e, site.tower_n, site.catch_height, site.gate_height)),
            "--zone", repr(site.zone_e), repr(site.zone_n), repr(site.zone_radius), "--keepout", repr(site.keepout_radius),
            "--gate-tol", *map(repr, (tol.horizontal_position, tol.vertical_position, tol.horizontal_speed,
                                      tol.vertical_speed)),
            "--limits", repr(li["q_limit_pa"]), repr(li["heat_limit_w_m2"]), repr(li["entry_interface_m"]),
            "--guidance", *map(repr, (gu["flip_tolerance_deg"], gu["boostback_tolerance_m"], gu["landing_plan_throttle"],
                                      gu["ignition_grid_s"], gu["abort_margin"], gu["dt_s"])),
            "--rtol", repr(nu["rtol"]), "--atol", repr(nu["atol"]),
            "--max-steps-per-second", repr(float(nu["max_steps_per_second"])),
            "--boostback-vertical", str(int(gu["boostback_vertical"])),
            "--entry-steering", repr(es["tilt_max_deg"]), repr(es["miss_tolerance_m"]), repr(es["reserve_update_s"]),
            "--environment", repr(env.density_scale), repr(env.wind_east), repr(env.wind_north), repr(env.wind_ceiling)]
    if site.downrange:  # a given site (the dispersion cases fly to the NOMINAL site)
        args += ["--downrange-site", repr(site.site_lat_deg), repr(site.site_lon_deg), repr(site.zone_e), repr(site.zone_n)]
    elif c["downrange"]["uprange_m"] > 0:
        flag = "--downrange-burned" if c["downrange"]["burned_site"] else "--downrange"
        args += [flag, repr(c["downrange"]["uprange_m"])]
    if commands is not None:
        args += ["--commands", str(commands)]
    if no_abort:
        args.append("--no-abort")
    if start_phase is not None:
        args += ["--start-phase", start_phase]
    return args


def run_cpp(exe: Path, *args, **kw) -> dict:
    r = subprocess.run([str(exe), *cpp_args(*args, **kw)], capture_output=True, text=True)
    if not r.stdout.strip():
        raise RuntimeError(f"vtvl_orbit recover printed no result (exit {r.returncode}): {r.stderr.strip()}")
    out = json.loads(r.stdout)["recovery"]
    out["exit_code"] = r.returncode
    return out


def separation_state(orbit_exe: Path) -> tuple[float, np.ndarray]:
    """The booster just after separation, from the nominal ascent (C++, kick search)."""
    veh, m = ascent.vehicle_from_file(), ascent.mission_from_file()
    out = ascent.run_cpp(orbit_exe, veh, m)
    y = np.array(out["y_booster_separation"][:7])
    return out["t_separation"], y


def with_mass(y, mass: float) -> np.ndarray:
    y = np.array(y, float)
    y[6] = mass
    return y


__all__ = [n for n in dir() if not n.startswith("_")] + ["replace"]


# --- P20-01: the downrange site (independent of the C++) ---------------------------------------

@dataclass(frozen=True)
class DownrangeSite:
    site: Site
    impact_t: float
    impact_ecef: np.ndarray
    pad_e: float
    pad_n: float
    track_azimuth_deg: float


def downrange_site(b: Booster, base: Site, uprange: float, t: float, y) -> DownrangeSite:
    """The natural (no-burn) impact of (t, y) in the NOMINAL atmosphere becomes the site; the
    abort zone centre is `uprange` metres opposite the horizontal ground velocity at impact."""
    if not uprange > 0:
        raise ValueError("uprange must be > 0")
    y8 = np.zeros(8)
    y8[: len(y)] = y
    ev = lambda _t, yy: height(yy[:3])  # noqa: E731
    ev.terminal, ev.direction = True, -1
    sol = solve_ivp(lambda _t, yy: rhs(b, (1, 0, 0), 0.0, 0.0, yy), (t, t + 2000.0), y8, method="DOP853",
                    rtol=RTOL, atol=ATOL, events=ev)
    if not sol.t_events[0].size:
        raise ValueError("no natural impact within 2000 s")
    ti, yi = sol.t_events[0][0], sol.y_events[0][0]
    r_ecef = eci_to_ecef(yi[:3], ti)
    lat, lon, _ = geodetic(r_ecef)
    e, n, _ = enu_axes(lat, lon)
    w = ground_velocity_ecef(yi, ti)
    we, wn = w @ e, w @ n
    wh = math.hypot(we, wn)
    site = replace(base, site_lat_deg=math.degrees(lat), site_lon_deg=math.degrees(lon),
                   zone_e=float(-uprange * we / wh), zone_n=float(-uprange * wn / wh))
    enu = pad_enu(make_frames(base), r_ecef)
    return DownrangeSite(site, float(ti), r_ecef, float(enu[0]), float(enu[1]), math.degrees(math.atan2(we, wn)))


def cpp_site(exe: Path, b: Booster, base: Site, tol: GateTolerance, t0: float, y0, config: Path = DOWNRANGE_FILE,
             commands: Path | None = None, overrides: dict | None = None) -> tuple[Site, dict]:
    """The site as the C++ computes it from the config's definition (P20-01 natural or P21-01
    burned), without flying the return (`--site-only`). Returns (Site, the JSON downrange block).
    `overrides` as in cpp_args (Phase 22: {("downrange", "burned_site"): 0} for the P20-01 site)."""
    args = cpp_args(b, base, tol, t0, y0, config=config, commands=commands, overrides=overrides) + ["--site-only"]
    r = subprocess.run([str(exe), *args], capture_output=True, text=True)
    if not r.stdout.strip():
        raise RuntimeError(f"vtvl_orbit recover --site-only printed nothing (exit {r.returncode}): {r.stderr.strip()}")
    d = json.loads(r.stdout)["recovery"]
    if "downrange" not in d:
        raise RuntimeError(f"no site: {d.get('reason')}")
    dr = d["downrange"]
    site = replace(base, site_lat_deg=dr["site_lat_deg"], site_lon_deg=dr["site_lon_deg"], zone_e=dr["zone_site_e"],
                   zone_n=dr["zone_site_n"])
    return site, dr


def check_burned_site(b: Booster, site: Site, t0: float, y0, commands: list[dict]) -> float:
    """Independent check of a P21-01 site: replay the C++ segments of the nominal burned flight with
    this module's dynamics, then predict the fall with this module's predictor. Returns the distance
    [m] from that impact to the site (horizontal, in the site's plane)."""
    t, y = replay(b, t0, y0, commands)
    imp = predict_impact(b, site, t, y)
    if not imp.found:
        raise ValueError("no impact after the replayed entry burn")
    return imp.tower_distance


# --- Hypothetical test states ------------------------------------------------------------------

def state_above(base_ecef, height_m: float, east_offset: float, v_east: float, v_up: float, mass: float,
                t: float = 0.0) -> np.ndarray:
    """A HYPOTHETICAL test state at time t: height_m above the ellipsoid point below base_ecef,
    east_offset along its local east, with the given ground velocity (local east, up). ECI."""
    lat, lon, _ = geodetic(base_ecef)
    e, _, u = enu_axes(lat, lon)
    r = to_ecef(lat, lon, height_m) + east_offset * e
    v = v_east * e + v_up * u + np.cross(OMEGA, r)
    return np.concatenate([ecef_to_eci(r, t), ecef_to_eci(v, t), [mass]])


def descent_test_state(site: Site, b: Booster, height_m: float = 6000.0, east_offset: float = 300.0,
                       v_east: float = -20.0, v_up: float = -220.0, propellant: float = 25000.0) -> np.ndarray:
    """The synthetic descent used by the tests and sweeps (start phase `descent`): above the tower.
    NOT a state the mission reaches; it exercises the landing burn and the gate criteria."""
    return state_above(make_frames(site).tower, height_m, east_offset, v_east, v_up, b.dry + propellant)

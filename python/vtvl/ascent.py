"""Ascent to orbit: independent Python reference (Phase 18; decision E3 vehicle, S-06, S-07, P18).

Written from the equations in docs/MATHEMATICAL_MODEL.md section 35, not from the C++ code in
src/orbit/ascent.cpp, and it never calls that code. The two are compared in
tests/test_ascent.py.

Point mass (3 degrees of freedom) in the Earth-centred inertial (ECI) frame, with the Earth
rotating at OMEGA_EARTH about z (ECI = ECEF at t = 0), J2 gravity, the U.S. Standard Atmosphere
1976 to 86 km (vacuum above), and drag along the air-relative velocity:

    r'' = g_J2(r) + (F / m) u - (rho |v_rel| v_rel Cd(M) A) / (2 m),   v_rel = v - omega x r
    m'  = -throttle mdot_max
    F   = throttle mdot_max g0 Isp(p),   Isp(p) = Isp_vac - (Isp_vac - Isp_sl) p / 101325

The throttle is 1 unless the thrust acceleration F / m would exceed the limit (4 g0): then it is
cut so that F / m equals the limit.

Guidance:
1. Vertical rise along the pad's geodetic vertical until |v_rel| = 50 m/s.
2. Pitch-over: thrust held at the kick angle from the pad vertical, towards the launch azimuth,
   until v_rel is that far from the pad vertical.
3. Gravity turn: thrust along v_rel until the booster has used its ascent propellant.
4. Staging: the booster (dry mass and its return reserve) separates; coast 3 s.
5. Spacecraft: linear-tangent pitch, tan(theta) = a + b tau, above the local horizontal of the
   instantaneous orbit plane, and a constant yaw psi out of that plane; cutoff at tau = t_cut.
   (a, b, psi, t_cut) are solved by Newton so that the cutoff state is a circular orbit of the
   target radius and inclination. The kick angle is chosen to leave the most propellant.

Losses are integrated with the trajectory, along the inertial velocity unit vector v_hat:
    gravity  int -g.v_hat dt,   drag  int -a_drag.v_hat dt,   steering  int (F/m)(1 - u.v_hat) dt
so that  int F/m dt - (gravity + drag + steering) = |v_final| - |v_initial|  exactly.

    python -m vtvl.ascent                 # fly the sized vehicle (config/vehicles/expansion_sized.toml)
"""
from __future__ import annotations

import json
import math
import subprocess
import tomllib
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

from vtvl.orbit import FLATTENING, J2, MU, OMEGA_EARTH, R_EARTH, geodetic_altitude

G0 = 9.80665
P_SL = 101325.0
ROOT = Path(__file__).resolve().parents[2]
VEHICLE_FILE = ROOT / "config" / "vehicles" / "expansion_sized.toml"

# --- U.S. Standard Atmosphere 1976, 0 to 86 km (written again here from the standard) ---------
# The layer base pressures are computed from the layer equations rather than copied from the
# standard's table; test_ascent.py checks them against the published values.
_R_STAR = 8.31432
_M0 = 0.0289644
_GAMMA = 1.4
_R0 = 6356766.0
# (base geopotential height m', base temperature K, lapse K/m')
_LAYERS = [(0.0, 288.15, -6.5e-3), (11000.0, 216.65, 0.0), (20000.0, 216.65, 1.0e-3),
           (32000.0, 228.65, 2.8e-3), (47000.0, 270.65, 0.0), (51000.0, 270.65, -2.8e-3),
           (71000.0, 214.65, -2.0e-3), (84852.0, 186.946, 0.0)]


def _base_pressures():
    p = [P_SL]
    for (h0, t0, lap), (h1, _, _) in zip(_LAYERS[:-1], _LAYERS[1:]):
        if lap == 0.0:
            p.append(p[-1] * math.exp(-G0 * _M0 * (h1 - h0) / (_R_STAR * t0)))
        else:
            p.append(p[-1] * ((t0 + lap * (h1 - h0)) / t0) ** (-G0 * _M0 / (_R_STAR * lap)))
    return p


_P_BASE = _base_pressures()


def atmosphere(z: float):
    """(pressure Pa, density kg/m^3, speed of sound m/s) at geometric altitude z; vacuum above 86 km."""
    if z > 86000.0:
        return 0.0, 0.0, 0.0
    h = _R0 * z / (_R0 + z)
    k = max(i for i, layer in enumerate(_LAYERS) if layer[0] <= h) if h >= 0 else 0
    h0, t0, lap = _LAYERS[k]
    t = t0 + lap * (h - h0)
    if lap == 0.0:
        p = _P_BASE[k] * math.exp(-G0 * _M0 * (h - h0) / (_R_STAR * t0))
    else:
        p = _P_BASE[k] * (t / t0) ** (-G0 * _M0 / (_R_STAR * lap))
    return p, p * _M0 / (_R_STAR * t), math.sqrt(_GAMMA * _R_STAR * t / _M0)


def isp_at_pressure(isp_sl: float, isp_vac: float, p: float) -> float:
    return isp_vac - (isp_vac - isp_sl) * p / P_SL


def gravity(r: np.ndarray) -> np.ndarray:
    x, y, z = r
    rr = math.sqrt(x * x + y * y + z * z)
    c = 1.5 * J2 * (R_EARTH / rr) ** 2
    s = 5.0 * (z / rr) ** 2
    f = -MU / rr**3
    return np.array([f * x * (1 + c * (1 - s)), f * y * (1 + c * (1 - s)), f * z * (1 + c * (3 - s))])


# --- Vehicle -----------------------------------------------------------------------------------

@dataclass(frozen=True)
class StageSpec:
    dry: float
    propellant: float
    reserve: float
    isp_sl: float
    isp_vac: float


@dataclass(frozen=True)
class AscentVehicle:
    payload: float
    booster: StageSpec
    ship: StageSpec
    booster_tw: float = 1.4         # S-06: liftoff thrust / weight (sea-level thrust)
    ship_tw: float = 0.9            # S-06: ignition thrust / weight (vacuum thrust)
    max_accel_g: float = 4.0        # S-06: thrust-acceleration limit, by throttling
    diameter: float = 9.0           # S-07 PLACEHOLDER: drag reference diameter [m]
    cd_mach: tuple = ((0.0, 0.5),)  # S-07 PLACEHOLDER: constant Cd 0.5 until a sourced table

    @property
    def liftoff_mass(self) -> float:
        return self.payload + self.ship.dry + self.ship.propellant + self.booster.dry + self.booster.propellant

    @property
    def ship_stack(self) -> float:
        return self.payload + self.ship.dry + self.ship.propellant

    @property
    def area(self) -> float:
        return math.pi * self.diameter**2 / 4

    def cd(self, mach: float) -> float:
        pts = self.cd_mach
        if mach <= pts[0][0]:
            return pts[0][1]
        for (m0, c0), (m1, c1) in zip(pts[:-1], pts[1:]):
            if mach <= m1:
                return c0 + (c1 - c0) * (mach - m0) / (m1 - m0)
        return pts[-1][1]


def vehicle_from_file(path: Path = VEHICLE_FILE, **kw) -> AscentVehicle:
    d = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    a, b, s = d["assumptions"], d["booster"], d["spacecraft"]
    return AscentVehicle(
        payload=a["payload"],
        booster=StageSpec(b["dry_kg"], b["propellant_kg"], b["reserve_kg"], a["booster_isp_sl"], a["booster_isp_vac"]),
        ship=StageSpec(s["dry_kg"], s["propellant_kg"], s["reserve_kg"], a["ship_isp_sl"], a["ship_isp_vac"]),
        **kw)


# --- Launch site and target ------------------------------------------------------------------

@dataclass(frozen=True)
class Mission:
    latitude_deg: float = 28.5        # geodetic, S-01
    target_radius: float = R_EARTH + 200e3   # as in the sizing (S-01)
    inclination_deg: float = 28.5
    vertical_speed: float = 50.0      # P18-02: end of vertical rise, |v_rel| [m/s]
    staging_coast: float = 3.0        # P18-02 [s]


def pad(m: Mission):
    lat = math.radians(m.latitude_deg)
    e2 = FLATTENING * (2 - FLATTENING)
    n = R_EARTH / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    r = np.array([n * math.cos(lat), 0.0, n * (1 - e2) * math.sin(lat)])
    up = np.array([math.cos(lat), 0.0, math.sin(lat)])
    east = np.array([0.0, 1.0, 0.0])
    north = np.cross(up, east)
    return r, up, east, north


def launch_azimuth(m: Mission) -> float:
    """Azimuth from north (rad), relative to the rotating Earth, of the pitch-over: the inertial
    azimuth for the target inclination at the pad's geocentric latitude, corrected for the
    Earth's rotation at the target orbital speed (northbound, ascending pass)."""
    r, *_ = pad(m)
    phi_c = math.asin(r[2] / np.linalg.norm(r))
    s = math.cos(math.radians(m.inclination_deg)) / math.cos(phi_c)
    az_i = math.asin(min(1.0, s))
    v_orb = math.sqrt(MU / m.target_radius)
    v_eq = OMEGA_EARTH * math.hypot(r[0], r[1])
    return math.atan2(v_orb * math.sin(az_i) - v_eq, v_orb * math.cos(az_i))


def rot_z(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


OMEGA = np.array([0.0, 0.0, OMEGA_EARTH])


# --- Equations of motion -----------------------------------------------------------------------

def _forces(t, y, veh: AscentVehicle, stage: StageSpec, mdot_max: float, direction, coasting=False):
    r, v, m = y[0:3], y[3:6], y[6]
    z = geodetic_altitude(r)
    p, rho, a_snd = atmosphere(z)
    v_rel = v - np.cross(OMEGA, r)
    vr = float(np.linalg.norm(v_rel))
    if coasting:
        f, thr, isp, u = 0.0, 0.0, 0.0, np.zeros(3)
    else:
        isp = isp_at_pressure(stage.isp_sl, stage.isp_vac, p)
        f_full = mdot_max * G0 * isp
        thr = min(1.0, veh.max_accel_g * G0 * m / f_full)
        f = thr * f_full
        u = direction(t, r, v, v_rel)
    mach = vr / a_snd if a_snd > 0 else 0.0
    a_drag = -0.5 * rho * vr * v_rel * veh.cd(mach) * veh.area / m if rho > 0 else np.zeros(3)
    g = gravity(r)
    return dict(r=r, v=v, m=m, z=z, p=p, rho=rho, v_rel=v_rel, vr=vr, mach=mach, thr=thr, f=f, isp=isp,
                u=u, a_drag=a_drag, g=g, q=0.5 * rho * vr * vr)


def _rhs(t, y, veh, stage, mdot_max, direction, coasting=False):
    k = _forces(t, y, veh, stage, mdot_max, direction, coasting)
    v, m = k["v"], k["m"]
    a_t = k["f"] / m
    acc = k["g"] + a_t * k["u"] + k["a_drag"]
    vh = v / np.linalg.norm(v)
    out = np.empty(11)
    out[0:3] = v
    out[3:6] = acc
    out[6] = -k["thr"] * mdot_max
    out[7] = a_t
    out[8] = -float(k["g"] @ vh)
    out[9] = -float(k["a_drag"] @ vh)
    out[10] = a_t * (1.0 - float(k["u"] @ vh))
    return out


RTOL = 1e-10
ATOL = 1e-6


def _unit(x):
    return x / np.linalg.norm(x)


@dataclass
class BoosterResult:
    t_vertical: float
    t_pitchover: float
    t_burnout: float
    y_burnout: np.ndarray
    y_staged: np.ndarray        # after the coast, booster removed
    t_staged: float
    sol: list = field(default_factory=list)


def fly_booster(veh: AscentVehicle, m: Mission, kick_deg: float) -> BoosterResult:
    r0, up, east, north = pad(m)
    az = launch_azimuth(m)
    kick = math.radians(kick_deg)
    tilt = math.cos(kick) * up + math.sin(kick) * (math.sin(az) * east + math.cos(az) * north)  # ECEF
    mdot = veh.booster_tw * veh.liftoff_mass / veh.booster.isp_sl
    y = np.concatenate([r0, np.cross(OMEGA, r0), [veh.liftoff_mass, 0, 0, 0, 0]])
    m_burnout = veh.booster.dry + veh.booster.reserve + veh.ship_stack
    sols = []

    def run(t0, y0, direction, event, t_max=1000.0):
        event.terminal = True
        s = solve_ivp(_rhs, (t0, t_max), y0, method="DOP853", rtol=RTOL, atol=ATOL, events=event,
                      args=(veh, veh.booster, mdot, direction), dense_output=True)
        if s.status != 1:
            raise RuntimeError(f"ascent phase did not end: {s.message}")
        sols.append(s)
        return float(s.t_events[0][0]), s.y_events[0][0]

    up_eci = lambda t: rot_z(OMEGA_EARTH * t) @ up      # noqa: E731
    tilt_eci = lambda t: rot_z(OMEGA_EARTH * t) @ tilt  # noqa: E731
    t1, y1 = run(0.0, y, lambda t, r, v, vr: up_eci(t),
                 lambda t, y, *a: np.linalg.norm(y[3:6] - np.cross(OMEGA, y[0:3])) - m.vertical_speed)
    t2, y2 = run(t1, y1, lambda t, r, v, vr: tilt_eci(t),
                 lambda t, y, *a: math.cos(kick) - float(_unit(y[3:6] - np.cross(OMEGA, y[0:3])) @ up_eci(t)))
    t3, y3 = run(t2, y2, lambda t, r, v, vr: _unit(vr), lambda t, y, *a: y[6] - m_burnout)
    y4 = y3.copy()
    y4[6] = veh.ship_stack
    s = solve_ivp(_rhs, (t3, t3 + m.staging_coast), y4, method="DOP853", rtol=RTOL, atol=ATOL,
                  args=(veh, veh.ship, 0.0, None, True), dense_output=True)
    sols.append(s)
    return BoosterResult(t1, t2, t3, y3, s.y[:, -1], float(s.t[-1]), sols)


def ship_direction(a: float, b: float, psi: float, t_ign: float):
    def u(t, r, v, vr):
        rh = _unit(r)
        nh = _unit(np.cross(r, v))
        eh = np.cross(nh, rh)
        th = math.atan(a + b * (t - t_ign))
        return math.cos(th) * (math.cos(psi) * eh + math.sin(psi) * nh) + math.sin(th) * rh
    return u


def fly_ship(veh: AscentVehicle, t_ign: float, y_ign: np.ndarray, a, b, psi, t_cut, dense=False):
    mdot = veh.ship_tw * veh.ship_stack / veh.ship.isp_vac
    empty = veh.payload + veh.ship.dry
    # Longest possible burn: all the propellant at the lowest flow (acceleration limit, empty).
    t_max = veh.ship.propellant / min(mdot, veh.max_accel_g * empty / veh.ship.isp_vac)
    if not 0.0 < t_cut <= t_max:
        raise RuntimeError(f"spacecraft cutoff time {t_cut} s outside (0, {t_max:.1f}]")

    def depleted(t, y, *args):
        return y[6] - empty
    depleted.terminal = True
    s = solve_ivp(_rhs, (t_ign, t_ign + t_cut), y_ign, method="DOP853", rtol=RTOL, atol=ATOL, events=depleted,
                  args=(veh, veh.ship, mdot, ship_direction(a, b, psi, t_ign)), dense_output=dense)
    if s.status == 1:
        raise RuntimeError("spacecraft ran out of propellant before cutoff")
    if s.status != 0:
        raise RuntimeError(s.message)
    return s


def orbit_errors(y, m: Mission):
    r, v = y[0:3], y[3:6]
    rn, vn = np.linalg.norm(r), np.linalg.norm(v)
    h = np.cross(r, v)
    return np.array([
        (rn - m.target_radius) / 1e3,                          # km
        math.degrees(math.asin(float(r @ v) / (rn * vn))),     # flight-path angle, deg
        vn - math.sqrt(MU / m.target_radius),                  # m/s
        math.degrees(math.acos(h[2] / np.linalg.norm(h))) - m.inclination_deg,  # deg
    ])


def solve_ship(veh, m: Mission, t_ign, y_ign, guess=None):
    """Newton (finite-difference Jacobian, damped) on (a, b, psi, t_cut)."""
    x = np.array(default_guess(veh) if guess is None else guess, dtype=float)
    steps = np.array([1e-5, 1e-7, 1e-6, 1e-3])
    for _ in range(40):
        f = orbit_errors(fly_ship(veh, t_ign, y_ign, *x).y[:, -1], m)
        if np.all(np.abs(f) < np.array([1e-4, 1e-6, 1e-4, 1e-6])):
            return x, f
        jac = np.empty((4, 4))
        for j in range(4):
            xp = x.copy()
            xp[j] += steps[j]
            jac[:, j] = (orbit_errors(fly_ship(veh, t_ign, y_ign, *xp).y[:, -1], m) - f) / steps[j]
        try:
            dx = np.linalg.solve(jac, -f)
        except np.linalg.LinAlgError as e:
            raise RuntimeError(f"singular guidance Jacobian: {e}") from e
        lam = 1.0
        while lam > 1e-3:
            try:
                fn = orbit_errors(fly_ship(veh, t_ign, y_ign, *(x + lam * dx)).y[:, -1], m)
                if np.linalg.norm(fn) < np.linalg.norm(f) or lam < 0.1:
                    break
            except RuntimeError:
                pass
            lam *= 0.5
        x = x + lam * dx
    raise RuntimeError(f"ship guidance did not converge: errors {f}")


def margin(veh, y_cut) -> float:
    """Spacecraft propellant left at cutoff minus its reserve [kg]."""
    return y_cut[6] - veh.payload - veh.ship.dry - veh.ship.reserve


def max_q(booster: BoosterResult, ship_sol, veh: AscentVehicle, step: float = 0.05):
    """Largest dynamic pressure on the flown trajectory: the dense solutions sampled every `step`
    s, the largest sample then refined by SciPy's bounded Brent search on its neighbours.
    Returns (q, time, Mach)."""
    from scipy.optimize import minimize_scalar

    def q_of(sol, t):
        y = sol.sol(t)
        _, rho, a = atmosphere(geodetic_altitude(y[0:3]))
        vr = np.linalg.norm(y[3:6] - np.cross(OMEGA, y[0:3]))
        return 0.5 * rho * vr * vr, (vr / a if a > 0 else 0.0)

    best = (0.0, 0.0, 0.0)
    for sol in [*booster.sol, ship_sol]:
        ts = np.arange(sol.t[0], sol.t[-1], step)
        qs = [q_of(sol, t)[0] for t in ts]
        k = int(np.argmax(qs))
        if qs[k] <= 0.0:
            continue
        lo, hi = ts[max(k - 1, 0)], ts[min(k + 1, len(ts) - 1)]
        res = minimize_scalar(lambda t: -q_of(sol, t)[0], bounds=(lo, hi), method="bounded", options={"xatol": 1e-7})
        q, mach = q_of(sol, res.x)
        if q > best[0]:
            best = (q, float(res.x), mach)
    return best


@dataclass
class Solution:
    kick_deg: float
    steering: np.ndarray        # a, b, psi, t_cut
    errors: np.ndarray
    margin: float
    booster: BoosterResult
    y_cutoff: np.ndarray


def default_guess(veh: AscentVehicle):
    """(a, b, psi, t_cut): a 24 deg pitch falling slowly, no yaw, and a burn of 95 % of the
    ascent propellant at full flow."""
    mdot = veh.ship_tw * veh.ship_stack / veh.ship.isp_vac
    return (0.45, -1.5e-3, 0.0, 0.95 * (veh.ship.propellant - veh.ship.reserve) / mdot)


def solve_kick(veh, m: Mission, kick_deg: float, guess=None) -> Solution:
    guess = default_guess(veh) if guess is None else guess
    b = fly_booster(veh, m, kick_deg)
    x, f = solve_ship(veh, m, b.t_staged, b.y_staged, guess)
    yc = fly_ship(veh, b.t_staged, b.y_staged, *x).y[:, -1]
    return Solution(kick_deg, x, f, margin(veh, yc), b, yc)


def solve(veh, m: Mission = Mission()) -> Solution:
    """Kick angle with the most propellant left (independent of the C++ search: scanned from 6
    deg down in 0.5 deg steps, warm-starting the Newton solution, then SciPy's bounded Brent
    search on the best interval)."""
    from scipy.optimize import minimize_scalar
    guess = default_guess(veh)
    scan = {}
    for k in np.arange(6.0, 0.99, -0.5):
        try:
            sol = solve_kick(veh, m, float(k), guess)
            guess = tuple(sol.steering)
            scan[float(k)] = sol
        except RuntimeError:
            continue
    if not scan:
        raise RuntimeError("no kick angle from 1 to 6 deg reached orbit")
    k0 = max(scan, key=lambda k: scan[k].margin)
    cache = {}

    def neg(k):
        g = tuple(scan[k0].steering)
        try:
            cache[k] = solve_kick(veh, m, k, g)
            return -cache[k].margin
        except RuntimeError:
            return math.inf

    res = minimize_scalar(neg, bounds=(k0 - 0.5, k0 + 0.5), method="bounded", options={"xatol": 1e-4})
    return cache.get(res.x) or solve_kick(veh, m, float(res.x), tuple(scan[k0].steering))


# --- The C++ program -------------------------------------------------------------------------

def cpp_args(veh: AscentVehicle, steering=None, log=None) -> list[str]:
    """Command-line arguments for `vtvl_orbit ascent` for this vehicle (masses from the sizing
    tool's file; the C++ program has no built-in vehicle)."""
    b, s = veh.booster, veh.ship
    args = ["ascent", "--payload", repr(veh.payload),
            "--booster", *map(repr, (b.dry, b.propellant, b.reserve, b.isp_sl, b.isp_vac)),
            "--ship", *map(repr, (s.dry, s.propellant, s.reserve, s.isp_sl, s.isp_vac)),
            "--booster-tw", repr(veh.booster_tw), "--ship-tw", repr(veh.ship_tw),
            "--gmax", repr(veh.max_accel_g), "--diameter", repr(veh.diameter),
            "--cd-table", ",".join(f"{mach!r}:{cd!r}" for mach, cd in veh.cd_mach)]
    if steering is not None:
        args += ["--steer", *map(repr, steering)]
    if log is not None:
        args += ["--log", str(log)]
    return args


def run_cpp(exe: Path, veh: AscentVehicle, steering=None, log=None) -> dict:
    r = subprocess.run([str(exe), *cpp_args(veh, steering, log)], capture_output=True, text=True)
    if r.returncode not in (0, 1):
        raise RuntimeError(f"vtvl_orbit ascent failed ({r.returncode}): {r.stderr}")
    return json.loads(r.stdout)["ascent"]


def report(sol: Solution, veh: AscentVehicle) -> str:
    yc = sol.y_cutoff
    loss = yc[8] + yc[9] + yc[10]
    return "\n".join([
        "Ascent of the sized vehicle (Python reference). Drag is a PLACEHOLDER (S-07).",
        f"kick {sol.kick_deg:.4f} deg; spacecraft a {sol.steering[0]:.6f}, b {sol.steering[1]:.6e} 1/s, "
        f"yaw {math.degrees(sol.steering[2]):.4f} deg, burn {sol.steering[3]:.3f} s",
        f"booster burnout at {sol.booster.t_burnout:.2f} s, altitude {geodetic_altitude(sol.booster.y_burnout[:3]) / 1e3:.1f} km",
        f"orbit errors: radius {sol.errors[0] * 1e3:.3f} m, fpa {sol.errors[1]:.2e} deg, "
        f"speed {sol.errors[2]:.2e} m/s, inclination {sol.errors[3]:.2e} deg",
        f"spacecraft propellant beyond its reserve: {sol.margin / 1e3:.2f} t",
        f"losses: gravity {yc[8]:.1f}, drag {yc[9]:.1f}, steering {yc[10]:.1f}, total {loss:.1f} m/s "
        f"(sizing assumed {1600:.0f} m/s, S-04)",
    ])


if __name__ == "__main__":
    vehicle = vehicle_from_file()
    print(report(solve(vehicle), vehicle))

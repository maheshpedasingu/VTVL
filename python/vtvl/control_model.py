"""Linearised attitude-control model of VTVL-H1 (Phase 6b, CTL-01/CTL-02, decision P6-07).

Independent of the C++ code: it reads only the vehicle file and re-derives what it needs
(thrust, mass properties, aerodynamic stiffness). Used by
python/scripts/control_margins.py and python/tests/test_control.py.

Single transverse axis, loop broken at the gimbal command:

    L(s) = kappa (Kd s + Kp) e^(-s tau) / [(tau_g s + 1)(s^2 + d s - a)]

    Kp = wn^2, Kd = 2 zeta wn          controller, angular-acceleration units
    kappa = (T x_cm / J)_true / (T_hat x_cm_hat / J_hat)
                                       allocation gain error; 1 if the flight software
                                       knew everything. T_hat = m f_x includes drag:
                                       kappa = T / (T - D) nose-first, T / (T + D) tail-first.
    tau                                computation and sampling delay (see DELAY_S)
    tau_g                              gimbal actuator lag (small-signal; rate limit ignored)
    a = +-q S C_Na (x_cp - x_cm) / J   aerodynamic stiffness, + (destabilising) nose-first,
                                       - (stabilising) tail-first, for x_cp ahead of x_cm
    d = D_jet / J                      jet damping, D_jet = mdot (|r_e|^2 + R_e^2/4)

Neglected (stated, not hidden): the lateral thrust component moving the CoM (it changes
the angle of attack only slowly), gimbal inertia ("tail-wags-dog"), aerodynamic damping
(also absent in the simulation), propellant slosh, structural bending, and coupling
between axes (the vehicle is axisymmetric and the rates are small).

Roll axis: RCS on-off thrusters, pulse-width modulated. Treated as a linear actuator
(average moment over a cycle) with no lag; the minimum on-time gives a dead band, which is
reported separately (it is a limit-cycle bound, not a margin).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from vtvl import vehicle_h1

G0 = 9.80665  # standard gravity [m/s^2]

# Effective delay between a motion and the actuator command that responds to it [s]:
#   IMU transport delay 0.002 (vehicle file) + half the IMU integration window 0.005
#   (the rate is the mean over the last 10 ms) + half the zero-order hold of the
#   command 0.005 (held for one 10 ms flight-software cycle). The computation itself
#   is taken as instantaneous in the simulation. Total 0.012 s.
DELAY_S = 0.012


@dataclass(frozen=True)
class Condition:
    name: str
    usable_propellant_kg: float
    throttle: float
    dynamic_pressure_pa: float
    tail_first: bool  # descending engine-first (landing burn)
    altitude_m: float = 0.0


@dataclass(frozen=True)
class AxisModel:
    kp: float
    kd: float
    b: float  # control effectiveness T x_cm / J [1/s^2 per rad of gimbal]
    kappa: float
    a: float  # aerodynamic stiffness [1/s^2]
    d: float  # jet damping [1/s]
    tau_g: float
    tau: float


@dataclass(frozen=True)
class Margins:
    crossover_rad_s: float
    phase_margin_deg: float
    gain_margin_db: float  # upper (gain increase) margin
    lower_gain_margin_db: float  # gain reduction margin; +inf if the plant is stable
    delay_margin_s: float
    closed_loop_stable: bool


def pressure_pa(z: float) -> float:
    """USSA-1976 troposphere (0-11 km); enough for this hop."""
    t0, l, p0 = 288.15, 0.0065, 101325.0
    return p0 * (1.0 - l * z / t0) ** (G0 * 0.0289644 / (8.31432 * l))


def thrust_n(cfg: dict, throttle: float, z: float) -> float:
    e = cfg["engine"]
    mdot = throttle * e["mass_flow_max_kg_s"]
    return mdot * e["isp_vacuum_s"] * G0 - pressure_pa(z) * e["nozzle_exit_area_m2"]


def axis_model(cfg: dict, c: Condition) -> AxisModel:
    ctl, e, aero = cfg["control"], cfg["engine"], cfg["aero"]
    mp = vehicle_h1.mass_properties(cfg, c.usable_propellant_kg + cfg["propellant"]["residual_kg"])
    wn, zeta = ctl["pitch_yaw_natural_freq_rad_s"], ctl["pitch_yaw_damping"]
    t = thrust_n(cfg, c.throttle, c.altitude_m)
    s_ref = math.pi * cfg["geometry"]["outer_radius_m"] ** 2
    # Drag at low Mach (the first entry of the C_A table: the hop stays below Mach 0.4).
    drag = c.dynamic_pressure_pa * s_ref * aero["cd"][0]
    kappa = t / (t + drag) if c.tail_first else t / (t - drag)
    arm = aero["center_of_pressure_x_m"] - mp.x_cm_m
    a = (-1.0 if c.tail_first else 1.0) * c.dynamic_pressure_pa * s_ref * aero["normal_force_slope_per_rad"] * arm
    a /= mp.j_transverse
    mdot = c.throttle * e["mass_flow_max_kg_s"]
    r_e = mp.x_cm_m - e["nozzle_exit_x_m"]  # pivot -> exit distance plus pivot -> CoM
    d = mdot * (r_e**2 + e["nozzle_exit_area_m2"] / math.pi / 4.0) / mp.j_transverse
    b = t * mp.x_cm_m / mp.j_transverse
    return AxisModel(wn * wn, 2.0 * zeta * wn, b, kappa, a, d, e["gimbal_time_constant_s"], DELAY_S)


def loop(m: AxisModel, w: np.ndarray) -> np.ndarray:
    s = 1j * w
    return m.kappa * (m.kd * s + m.kp) * np.exp(-s * m.tau) / ((m.tau_g * s + 1.0) * (s * s + m.d * s - m.a))


def closed_loop_poles(m: AxisModel, gain: float = 1.0, pade_order: int = 3) -> np.ndarray:
    """Roots of 1 + gain L(s) = 0 with the delay replaced by a Pade approximant."""
    # [n/n] Pade approximant: e^(-s tau) ~ P(s)/Q(s), P(s) = sum c_k (-s tau)^k,
    # Q(s) = sum c_k (s tau)^k, c_k = (2n-k)! n! / ((2n)! k! (n-k)!).
    n = pade_order
    c = [math.factorial(2 * n - k) * math.factorial(n) / (math.factorial(2 * n) * math.factorial(k) *
                                                          math.factorial(n - k)) for k in range(n + 1)]
    p = np.array([c[k] * (-m.tau) ** k for k in range(n, -1, -1)])  # highest power first
    q = np.array([c[k] * m.tau**k for k in range(n, -1, -1)])
    num = np.polymul([gain * m.kappa * m.kd, gain * m.kappa * m.kp], p)
    den = np.polymul(np.polymul([m.tau_g, 1.0], [1.0, m.d, -m.a]), q)
    return np.roots(np.polyadd(den, num))


def margins(m: AxisModel) -> Margins:
    w = np.logspace(-3, 3, 200_001)
    lw = loop(m, w)
    mag = np.abs(lw)
    phase = np.unwrap(np.angle(lw))
    # Gain crossover: the highest frequency where |L| passes down through 1.
    idx = np.where((mag[:-1] >= 1.0) & (mag[1:] < 1.0))[0]
    i = idx[-1]
    wc = w[i]
    pm = math.degrees(phase[i]) + 180.0
    pm = (pm + 180.0) % 360.0 - 180.0
    # Phase crossovers above wc: phase = -180 - 360 k.
    shifted = (np.degrees(phase) + 180.0) / 360.0
    cross = np.where((np.floor(shifted[:-1]) != np.floor(shifted[1:])) & (w[:-1] > wc))[0]
    gm = 20.0 * math.log10(1.0 / mag[cross[0]]) if cross.size else math.inf
    lgm = 20.0 * math.log10(m.kappa * m.kp / m.a) if m.a > 0.0 else math.inf
    poles = closed_loop_poles(m)
    return Margins(wc, pm, gm, lgm, math.radians(pm) / wc, bool(np.all(poles.real < 0.0)))


def roll_margins(cfg: dict) -> Margins:
    ctl = cfg["control"]
    wn, zeta = ctl["roll_natural_freq_rad_s"], ctl["roll_damping"]
    return margins(AxisModel(wn * wn, 2.0 * zeta * wn, 1.0, 1.0, 0.0, 0.0, 0.0, DELAY_S))


def roll_dead_band_rad(cfg: dict, usable_propellant_kg: float) -> float:
    """Roll error below which the commanded on-time is under the valve's minimum."""
    ctl, rcs = cfg["control"], cfg["rcs"]
    mp = vehicle_h1.mass_properties(cfg, usable_propellant_kg + cfg["propellant"]["residual_kg"])
    m_full = 2.0 * rcs["thruster_force_n"] * rcs["moment_arm_m"]
    period = 0.01  # flight-software period [s]
    alpha_min = m_full * rcs["min_on_time_s"] / period / mp.j_roll
    return alpha_min / ctl["roll_natural_freq_rad_s"] ** 2


# Five flight conditions spanning the envelope of the hop and of a landing burn.
CONDITIONS = (
    Condition("liftoff, full tank", 2400.0, 1.0, 0.0, False),
    Condition("max-q ascent (burnout of the reference hop)", 2030.0, 1.0, 3350.0, False, 615.0),
    Condition("minimum throttle, full tank", 2400.0, 0.4, 0.0, False),
    Condition("landing burn start, tail-first, low propellant", 300.0, 1.0, 9000.0, True, 500.0),
    Condition("landing, minimum throttle, near-empty", 100.0, 0.4, 50.0, True),
)


def stepped_response(cfg: dict, c: Condition, step_rad: float, t_end: float = 2.0) -> tuple[np.ndarray, np.ndarray]:
    """Time-domain check of the same loop at the flight-software rate: plant at 1 ms,
    controller every 10 ms on the true state (ideal sensor), zero-order hold, gimbal
    lag and rate limit, rate-limited allocation. Returns (t, theta)."""
    m = axis_model(cfg, c)
    e = cfg["engine"]
    lim, rate = math.radians(e["gimbal_limit_deg"]), math.radians(e["gimbal_rate_limit_deg_s"])
    h, period = 1e-3, 0.01
    n = int(round(t_end / h))
    th, om, delta, cmd = 0.0, 0.0, 0.0, 0.0
    ts, out = np.empty(n), np.empty(n)
    for k in range(n):
        if k % 10 == 0:
            alpha = -m.kp * (th - step_rad) - m.kd * om  # desired angular acceleration
            b_est = m.b / m.kappa  # what the flight software believes
            target = math.asin(float(np.clip(-alpha / b_est, -math.sin(lim), math.sin(lim))))
            cmd += float(np.clip(target - cmd, -rate * period * (1 - 1e-9), rate * period * (1 - 1e-9)))
        # gimbal lag with rate limit, then the plant (semi-implicit Euler at 1 ms)
        delta += h * float(np.clip((cmd - delta) / m.tau_g, -rate, rate))
        acc = -m.b * math.sin(delta) + m.a * th - m.d * om
        om += h * acc
        th += h * om
        ts[k], out[k] = (k + 1) * h, th
    return ts, out

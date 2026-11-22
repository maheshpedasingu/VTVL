"""Independent reference for the 6-DOF simulation (validation, QA-02), Phase 4.

Written from the equations in docs/MATHEMATICAL_MODEL.md, not from the C++:
  * configuration read with Python's standard `tomllib` (not the C++ parser);
  * the U.S. Standard Atmosphere 1976 implemented here from its defining
    equations, with the layer base pressures chained up from 101 325 Pa (the
    C++ stores the published base pressures instead; they agree to 2e-6);
  * mass properties from python/vtvl/vehicle_h1.py (model M-7, written in
    Phase 0); dJ/dt from a NUMERICAL derivative of that model (the C++ uses
    exact formulas);
  * rotation matrices from Rodrigues' formula (python/vtvl/quaternion_ref.py),
    not from the quaternion polynomial; the quaternion is integrated without
    renormalisation;
  * integration with SciPy's adaptive DOP853 at tight tolerances (not fixed RK4);
  * discrete behaviour modelled from its specification, not copied:
      - flight-software commands change only at FSW cycles (first cycle >= the
        requested time), including the gimbal pulse;
      - engine ignition happens `ignition_delay_s` after the start command;
      - the pad releases the vehicle, and the shutdown completes, at the first
        physics tick at or after the instant the condition becomes true
        (net upward force > 0; throttle <= shutdown_complete_throttle).

State y = [r(3), v(3), q(4), w(3), m, eta, delta_p, delta_y], q = q_LB = [w, x, y, z]:
    dr/dt = v                                  (all four zero while held on the pad)
    dv/dt = R(q) (F_T + F_A) / m - g(z) z_hat
    dq/dt = 1/2 q (x) [0, w]
    J dw/dt = M - w x J w - (dJ/dt) w - D w
    dm/dt = -eta mdot_max,  deta/dt = clamp((eta_target - eta)/tau, -slew, +slew)
    d(delta)/dt = clamp((delta_cmd - delta)/tau_g, -rate_g, +rate_g)   (first_order; instant: delta = cmd)
The flight program ramps delta_cmd toward its target by at most rate_g x T_fsw per
flight-software cycle (Phase 6). No RCS firing occurs in the validation scenarios.
with F_T = T d, d = (cos dy cos dp, sin dy cos dp, -sin dp), T = max(0, mdot c - p A_e),
F_A = -1/2 rho |v_B| S (C_A(M) u, C_Na v, C_Na w) - 1/2 rho C_dc A_p V_c (0, v, w),  V_c = |(v, w)|
      (cross-flow drag, Phase 8a; A_p = 2 R L),
M = (-x_cm e1) x F_T + ((x_cp - x_cm) e1) x F_A,
D = mdot (|r_e|^2 I - r_e r_e^T + R_e^2/4 (I + e1 e1^T)), r_e = -x_cm e1 + x_e d.
"""

from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np
from scipy.integrate import solve_ivp

from vtvl import quaternion_ref, vehicle_h1

G0 = 9.80665  # defined constant
# USSA-1976 defining constants
R_STAR = 8.31432  # J/(mol K)
M0 = 0.0289644  # kg/mol
GAMMA = 1.40
# Layers below 86 km: (base geopotential altitude [m], lapse rate [K/m])
_LAYERS = [(0.0, -0.0065), (11000.0, 0.0), (20000.0, 0.0010), (32000.0, 0.0028),
           (47000.0, 0.0), (51000.0, -0.0028), (71000.0, -0.0020)]
_H_TOP = 84852.0  # geopotential altitude of 86 km geometric


def _layer_bases() -> list[tuple[float, float, float, float]]:
    """(H_b, T_b, L_b, P_b) with T_b and P_b chained from sea level."""
    out = []
    t_b, p_b = 288.15, 101325.0
    for i, (h_b, lapse) in enumerate(_LAYERS):
        out.append((h_b, t_b, lapse, p_b))
        if i + 1 < len(_LAYERS):
            dh = _LAYERS[i + 1][0] - h_b
            t_next = t_b + lapse * dh
            if lapse == 0.0:
                p_b = p_b * math.exp(-G0 * M0 * dh / (R_STAR * t_b))
            else:
                p_b = p_b * (t_b / t_next) ** (G0 * M0 / (R_STAR * lapse))
            t_b = t_next
    return out


_BASES = _layer_bases()


def ussa1976(z: float, r0: float) -> tuple[float, float, float]:
    """(pressure Pa, density kg/m^3, speed of sound m/s) at geometric altitude z."""
    h = r0 * z / (r0 + z)
    if h > _H_TOP:
        return 0.0, 0.0, 0.0
    h = max(h, 0.0)  # below sea level: hold sea-level values (not expected to matter)
    h_b, t_b, lapse, p_b = next(b for b in reversed(_BASES) if h >= b[0])
    t = t_b + lapse * (h - h_b)
    if lapse == 0.0:
        p = p_b * math.exp(-G0 * M0 * (h - h_b) / (R_STAR * t_b))
    else:
        p = p_b * (t_b / t) ** (G0 * M0 / (R_STAR * lapse))
    rho = p * M0 / (R_STAR * t)
    a = math.sqrt(GAMMA * R_STAR * t / M0)
    return p, rho, a


@dataclass
class ReferenceResult:
    t_end: float
    sample: Callable[[float], np.ndarray]  # sample(t) -> [r(3), v(3), q(4, unit), w(3), m, eta, dp, dy]
    events: dict[str, float] = field(default_factory=dict)


def _load(scenario_path: Path) -> tuple[dict, dict]:
    sc = tomllib.loads(scenario_path.read_text())
    veh = tomllib.loads((scenario_path.parent / sc["vehicle_file"]).read_text())
    return sc, veh


def _qmul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product, scalar first."""
    aw, av = a[0], a[1:]
    bw, bv = b[0], b[1:]
    return np.concatenate([[aw * bw - av @ bv], aw * bv + bw * av + np.cross(av, bv)])


def simulate(scenario_path: str | Path) -> ReferenceResult:
    sc, veh = _load(Path(scenario_path))
    sim, env, init, prog = sc["simulation"], sc["environment"], sc["initial_state"], sc["flight_program"]
    eng, aero = veh["engine"], veh["aero"]
    dynamics = sc["engine_model"]["dynamics"]
    atm_model = env["atmosphere_model"]
    r0 = env["earth_radius_m"]

    m_dry = vehicle_h1.mass_properties(veh, 0.0).mass_kg
    m_empty = m_dry + veh["propellant"]["residual_kg"]
    c_vac = eng["isp_vacuum_s"] * G0
    mdot_max = eng["mass_flow_max_kg_s"]
    a_exit = eng["nozzle_exit_area_m2"]
    re2 = a_exit / math.pi
    x_e = eng["nozzle_exit_x_m"]
    tau, slew = eng["throttle_time_constant_s"], eng["throttle_slew_rate_per_s"]
    eta_off = eng["shutdown_complete_throttle"]
    area = math.pi * veh["geometry"]["outer_radius_m"] ** 2
    cd_mach, cd_tab = aero["cd_mach"], aero["cd"]
    cn_alpha, x_cp = aero["normal_force_slope_per_rad"], aero["center_of_pressure_x_m"]
    cdc = aero["crossflow_drag_coefficient"]
    planform = 2.0 * veh["geometry"]["outer_radius_m"] * veh["geometry"]["length_m"]
    e1 = np.array([1.0, 0.0, 0.0])
    tau_g = eng["gimbal_time_constant_s"]
    rate_g = math.radians(eng["gimbal_rate_limit_deg_s"])

    tick = sim["tick_us"] / 1e6
    fsw_dt = sim["fsw_period_ticks"] * tick
    t_max = sim["max_time_s"]

    def on_cycle(t: float, period: float) -> float:  # first multiple of `period` >= t
        return math.ceil(round(t / period, 9)) * period

    def next_tick(t: float) -> float:  # first tick time >= t
        return math.ceil(t / tick - 1e-9) * tick

    def gravity(z: float) -> float:
        model = env["gravity_model"]
        if model == "none":
            return 0.0
        if model == "constant":
            return G0
        return G0 * (r0 / (r0 + z)) ** 2

    def air(z: float) -> tuple[float, float, float]:
        return ussa1976(z, r0) if atm_model == "ussa1976" else (0.0, 0.0, 0.0)

    def mass_props(m: float):
        """(x_cm, J diag, dJ/dm_p diag). The derivative is numerical (central, 1e-3 kg)."""
        mp = m - m_dry
        p = vehicle_h1.mass_properties(veh, mp)
        h = 1e-3
        a, b = vehicle_h1.mass_properties(veh, mp - h), vehicle_h1.mass_properties(veh, mp + h)
        j = np.array([p.j_roll, p.j_transverse, p.j_transverse])
        dj = np.array([(b.j_roll - a.j_roll), (b.j_transverse - a.j_transverse), (b.j_transverse - a.j_transverse)]) / (2 * h)
        return p.x_cm_m, j, dj

    st = {"on_pad": bool(init["on_pad"]), "fuel": True, "target": 0.0, "mode": "off", "dp": 0.0, "dy": 0.0}

    def loads(y: np.ndarray):
        """Body-axis force [N], moment about the CoM [N m], mass flow [kg/s], x_cm, J, dJ/dm."""
        q = y[6:10]
        rot = quaternion_ref.rotation_matrix(q)
        p, rho, a = air(y[2])
        eta = min(max(y[14], 0.0), 1.0) if st["fuel"] else 0.0
        mdot = eta * mdot_max
        thrust = max(0.0, mdot * c_vac - p * a_exit)
        dp, dy = y[15], y[16]  # ACTUAL gimbal angles
        d = np.array([math.cos(dy) * math.cos(dp), math.sin(dy) * math.cos(dp), -math.sin(dp)])
        f_t = thrust * d
        v_b = rot.T @ y[3:6]
        speed = float(np.linalg.norm(v_b))
        f_a = np.zeros(3)
        if rho > 0.0 and speed > 0.0:
            ca = float(np.interp(speed / a, cd_mach, cd_tab))
            f_a = -0.5 * rho * speed * area * np.array([ca * v_b[0], cn_alpha * v_b[1], cn_alpha * v_b[2]])
            f_a -= 0.5 * rho * cdc * planform * math.hypot(v_b[1], v_b[2]) * np.array([0.0, v_b[1], v_b[2]])
        x_cm, j, dj = mass_props(y[13])
        moment = np.cross(-x_cm * e1, f_t) + np.cross((x_cp - x_cm) * e1, f_a)
        return f_t + f_a, moment, mdot, x_cm, j, dj, rot, d

    def net_up(t: float, y: np.ndarray) -> float:
        f, _, _, _, _, _, rot, _ = loads(y)
        return (rot @ f)[2] - y[13] * gravity(y[2])

    def rhs(t: float, y: np.ndarray) -> np.ndarray:
        f, moment, mdot, x_cm, j, dj, rot, d = loads(y)
        eta_dot = 0.0
        if dynamics == "first_order":
            eta_dot = min(max((st["target"] - y[14]) / tau, -slew), slew)
        out = np.zeros(17)
        out[13], out[14] = -mdot, eta_dot
        if dynamics == "first_order":
            out[15] = min(max((st["dp"] - y[15]) / tau_g, -rate_g), rate_g)
            out[16] = min(max((st["dy"] - y[16]) / tau_g, -rate_g), rate_g)
        if st["on_pad"]:
            return out
        w = y[10:13]
        out[0:3] = y[3:6]
        out[3:6] = rot @ f / y[13] + np.array([0.0, 0.0, -gravity(y[2])])
        out[6:10] = 0.5 * _qmul(y[6:10], np.concatenate([[0.0], w]))
        jdot = dj * (-mdot)
        r_e = -x_cm * e1 + x_e * d
        damping = mdot * ((r_e @ r_e) * np.eye(3) - np.outer(r_e, r_e) + re2 / 4.0 * (np.eye(3) + np.outer(e1, e1)))
        out[10:13] = (moment - np.cross(w, j * w) - jdot * w - damping @ w) / j
        return out

    # Scheduled actions (time, name), quantised per the specification.
    t_ign_req, t_cut_req = prog["ignition_time_s"], prog["ignition_time_s"] + prog["burn_duration_s"]
    t_cmd = on_cycle(t_ign_req, fsw_dt)
    t_cut = on_cycle(t_cut_req, fsw_dt)
    schedule = [(t_cmd, "command_on"), (t_cut, "command_off")]
    if dynamics == "first_order":
        schedule.append((t_cmd + eng["ignition_delay_s"], "ignition"))
    # Gimbal program: target set at FSW cycles inside the window; the command ramps
    # toward the target by step = rate_g x T_fsw each cycle (as the flight software does).
    step = rate_g * fsw_dt
    st["target_p"] = st["target_y"] = 0.0
    if "gimbal_pitch_deg" in prog:
        g_on = on_cycle(max(prog["gimbal_start_s"], t_ign_req), fsw_dt)
        g_off = on_cycle(min(prog["gimbal_end_s"], t_cut_req), fsw_dt)
        if g_off > g_on:
            schedule += [(g_on, "gimbal_on"), (g_off, "gimbal_off")]
            big = max(abs(math.radians(prog["gimbal_pitch_deg"])), abs(math.radians(prog["gimbal_yaw_deg"])))
            n_ramp = int(math.ceil(big / step)) + 1
            for k in range(n_ramp + 1):
                schedule += [(g_on + k * fsw_dt, "gimbal_cycle"), (g_off + k * fsw_dt, "gimbal_cycle")]

    q0 = init.get("attitude_q_LB", [math.sqrt(0.5), 0.0, -math.sqrt(0.5), 0.0])
    w0 = init.get("body_rates_rad_s", [0.0, 0.0, 0.0])
    y = np.array([*init["position_m"], *init["velocity_m_s"], *q0, *w0, m_dry + init["propellant_kg"], 0.0, 0.0, 0.0],
                 dtype=float)
    # P7-01: z = 0 is the pad surface; a vehicle on the pad stands on its feet.
    legs = veh["legs"]
    if st["on_pad"]:
        y[2] = vehicle_h1.mass_properties(veh, init["propellant_kg"]).x_cm_m - legs["foot_x_m"]
    foot_angles = [math.pi / 4 + 2 * math.pi * i / legs["count"] for i in range(int(legs["count"]))]
    t = 0.0
    segments: list[tuple[float, float, Callable]] = []
    events: dict[str, float] = {}

    def apply(name: str, y: np.ndarray) -> None:
        if name in ("gimbal_on", "gimbal_off", "gimbal_cycle"):
            if name == "gimbal_on":
                st["target_p"] = math.radians(prog["gimbal_pitch_deg"])
                st["target_y"] = math.radians(prog["gimbal_yaw_deg"])
            elif name == "gimbal_off":
                st["target_p"] = st["target_y"] = 0.0
            if name == "gimbal_cycle":
                st["dp"] += min(max(st["target_p"] - st["dp"], -step), step)
                st["dy"] += min(max(st["target_y"] - st["dy"], -step), step)
                if dynamics == "instant":
                    y[15], y[16] = st["dp"], st["dy"]
            return
        elif name == "liftoff":
            st["on_pad"] = False
        elif st["fuel"]:
            thr = prog["throttle"]
            if dynamics == "instant":
                if name == "command_on":
                    y[14], st["mode"] = thr, "running"
                elif name == "command_off":
                    y[14], st["mode"] = 0.0, "off"
            elif name == "command_on":
                st["mode"] = "starting"
            elif name == "ignition" and st["mode"] == "starting":
                st["mode"], st["target"] = "running", thr
            elif name == "command_off":
                if st["mode"] == "running":
                    st["mode"], st["target"] = "shutting_down", 0.0
                elif st["mode"] == "starting":
                    st["mode"] = "off"
            elif name == "engine_off":
                st["mode"], y[14] = "off", 0.0
        events.setdefault(name, t)

    col = veh["collision"]
    rims = [(x, r) for xa, ra, xb, rb in zip(col["segment_x_start_m"], col["segment_radius_start_m"],
                                             col["segment_x_end_m"], col["segment_radius_end_m"])
            for x, r in ((xa, ra), (xb, rb))]

    def ground(tt, yy):
        """Height of the lowest point of the collision geometry: feet, and the rims of
        the structure frusta (M-15, C4.1). The run ends at z = 0."""
        x_cm = vehicle_h1.mass_properties(veh, yy[13] - m_dry).x_cm_m
        rot = quaternion_ref.rotation_matrix(yy[6:10] / np.linalg.norm(yy[6:10]))
        r = legs["footprint_radius_m"]
        feet = min((rot @ np.array([legs["foot_x_m"] - x_cm, r * math.cos(a), r * math.sin(a)]))[2]
                   for a in foot_angles)
        ez = rot[2, 0]
        s = math.sqrt(max(0.0, 1.0 - ez * ez))
        structure = min((x - x_cm) * ez - rr * s for x, rr in rims)
        return yy[2] + min(feet, structure)

    ground.terminal, ground.direction = True, -1

    def empty(tt, yy):
        return yy[13] - m_empty

    empty.terminal, empty.direction = True, -1

    def lift(tt, yy):
        return net_up(tt, yy)

    lift.terminal, lift.direction = True, 1

    def off(tt, yy):
        return yy[14] - eta_off

    off.terminal, off.direction = True, -1

    while t < t_max:
        # Same-time actions in a fixed order: set the gimbal target, then ramp the command.
        order = {"gimbal_on": 0, "gimbal_off": 0, "gimbal_cycle": 1}
        for s in sorted((s for s in schedule if abs(s[0] - t) < 1e-12), key=lambda a: order.get(a[1], 2)):
            apply(s[1], y)
            schedule.remove(s)
        pending = sorted(s for s in schedule if s[0] > t + 1e-12)
        stop = min(pending[0][0], t_max) if pending else t_max

        ev, names = [], []
        if not st["on_pad"]:
            ev.append(ground), names.append("ground")
        if st["fuel"]:
            ev.append(empty), names.append("empty")
        if st["on_pad"] and not any(s[1] == "liftoff" for s in schedule):
            ev.append(lift), names.append("lift")
        if st["mode"] == "shutting_down" and not any(s[1] == "engine_off" for s in schedule):
            ev.append(off), names.append("off")

        sol = solve_ivp(rhs, (t, stop), y, method="DOP853", rtol=1e-13, atol=1e-12, dense_output=True, max_step=0.01,
                        events=ev or None)
        segments.append((t, sol.t[-1], sol.sol))
        t, y = float(sol.t[-1]), sol.y[:, -1].copy()
        if sol.status != 1:
            continue
        hit = next(n for n, te in zip(names, sol.t_events) if len(te) > 0)
        if hit == "ground":
            events["ground_contact"] = t
            break
        if hit == "empty":
            y[13], y[14] = m_empty, 0.0
            st["fuel"], st["target"], st["mode"] = False, 0.0, "off"
            events["flameout"] = t
        elif hit == "lift":
            schedule.append((next_tick(t), "liftoff"))
        elif hit == "off":
            schedule.append((next_tick(t), "engine_off"))

    def sample(tt: float) -> np.ndarray:
        # Later segments win at shared boundaries (state after the discrete action).
        for a, b, fn in reversed(segments):
            if a - 1e-12 <= tt <= b + 1e-12:
                out = np.asarray(fn(min(max(tt, a), b)), dtype=float)
                out[6:10] /= np.linalg.norm(out[6:10])
                return out
        raise ValueError(f"time {tt} outside simulated span")

    return ReferenceResult(t_end=t, sample=sample, events=events)

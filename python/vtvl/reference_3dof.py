"""Independent reference for the 3-DOF simulation (validation, QA-02), Phase 3.

Written from the equations in docs/MATHEMATICAL_MODEL.md, not from the C++:
  * configuration read with Python's standard `tomllib` (not the C++ parser);
  * the U.S. Standard Atmosphere 1976 implemented here from its defining
    equations, with the layer base pressures chained up from 101 325 Pa (the
    C++ stores the published base pressures instead; they agree to 2e-6);
  * integration with SciPy's adaptive DOP853 at tight tolerances (not fixed RK4);
  * discrete behaviour modelled from its specification, not copied:
      - flight-software commands change only at FSW cycles (first cycle >= the
        requested time);
      - engine ignition happens `ignition_delay_s` after the start command;
      - the pad releases the vehicle, and the shutdown completes, at the first
        physics tick at or after the instant the condition becomes true
        (net upward force > 0; throttle <= shutdown_complete_throttle).

State y = [x, y, z, vx, vy, vz, m, eta]:
    dr/dt   = v                                   (zero while held on the pad)
    dv/dt   = (T d + D) / m + g(z) (-z_hat)       (zero while held on the pad)
    dm/dt   = -eta mdot_max
    deta/dt = clamp((eta_target - eta)/tau, -slew, +slew)   (first_order engine)
    T = max(0, eta mdot_max c_vac - p_a(z) A_e),  D = -1/2 rho |v| v C_D(M) S
"""

from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np
from scipy.integrate import solve_ivp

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
    sample: Callable[[float], np.ndarray]  # sample(t) -> [x, y, z, vx, vy, vz, m, eta]
    events: dict[str, float] = field(default_factory=dict)


def _load(scenario_path: Path) -> tuple[dict, dict]:
    sc = tomllib.loads(scenario_path.read_text())
    veh = tomllib.loads((scenario_path.parent / sc["vehicle_file"]).read_text())
    return sc, veh


def simulate(scenario_path: str | Path) -> ReferenceResult:
    sc, veh = _load(Path(scenario_path))
    sim, env, init, prog = sc["simulation"], sc["environment"], sc["initial_state"], sc["flight_program"]
    eng = veh["engine"]
    dynamics = sc.get("engine_model", {}).get("dynamics", "instant")
    atm_model = env.get("atmosphere_model", "none")
    r0 = env["earth_radius_m"]

    m_dry = sum(veh["mass"][k] for k in ("dry_structure_kg", "engine_kg", "legs_kg", "rcs_gas_kg"))
    m_empty = m_dry + veh["propellant"]["residual_kg"]
    c_vac = eng["isp_vacuum_s"] * G0
    mdot_max = eng["mass_flow_max_kg_s"]
    a_exit = eng["nozzle_exit_area_m2"]
    tau, slew = eng["throttle_time_constant_s"], eng["throttle_slew_rate_per_s"]
    eta_off = eng["shutdown_complete_throttle"]
    area = math.pi * veh["geometry"]["outer_radius_m"] ** 2
    cd_mach, cd_tab = veh["aero"]["cd_mach"], veh["aero"]["cd"]
    d_hat = np.array(prog["thrust_direction"], dtype=float)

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

    # Mutable discrete state, changed only between integration segments.
    st = {"on_pad": bool(init["on_pad"]), "fuel": True, "target": 0.0, "mode": "off"}

    def forces(y: np.ndarray) -> tuple[np.ndarray, float]:
        """(thrust + drag force vector [N], mass flow [kg/s])"""
        p, rho, a = air(y[2])
        eta = min(max(y[7], 0.0), 1.0) if st["fuel"] else 0.0
        mdot = eta * mdot_max
        thrust = max(0.0, mdot * c_vac - p * a_exit)
        f = thrust * d_hat
        v = y[3:6]
        speed = float(np.linalg.norm(v))
        if rho > 0.0 and speed > 0.0:
            cd = float(np.interp(speed / a, cd_mach, cd_tab))
            f = f - 0.5 * rho * speed * cd * area * v
        return f, mdot

    def net_up(t: float, y: np.ndarray) -> float:
        f, _ = forces(y)
        return f[2] - y[6] * gravity(y[2])

    def rhs(t: float, y: np.ndarray) -> np.ndarray:
        f, mdot = forces(y)
        eta_dot = 0.0
        if dynamics == "first_order":
            eta_dot = min(max((st["target"] - y[7]) / tau, -slew), slew)
        if st["on_pad"]:
            return np.array([0, 0, 0, 0, 0, 0, -mdot, eta_dot], dtype=float)
        acc = f / y[6] + np.array([0.0, 0.0, -gravity(y[2])])
        return np.concatenate([y[3:6], acc, [-mdot, eta_dot]])

    # Scheduled actions (time, name). Times are quantised per the specification.
    t_cmd = on_cycle(prog["ignition_time_s"], fsw_dt)
    t_cut = on_cycle(prog["ignition_time_s"] + prog["burn_duration_s"], fsw_dt)
    schedule = [(t_cmd, "command_on"), (t_cut, "command_off")]
    if dynamics == "first_order":
        schedule.append((t_cmd + eng["ignition_delay_s"], "ignition"))

    y = np.array([*init["position_m"], *init["velocity_m_s"], m_dry + init["propellant_kg"], 0.0], dtype=float)
    t = 0.0
    segments: list[tuple[float, float, Callable]] = []
    events: dict[str, float] = {}

    def apply(name: str, y: np.ndarray) -> None:
        if not st["fuel"]:
            return
        thr = prog["throttle"]
        if dynamics == "instant":
            if name == "command_on":
                y[7], st["mode"] = thr, "running"
            elif name == "command_off":
                y[7], st["mode"] = 0.0, "off"
        else:
            if name == "command_on":
                st["mode"] = "starting"
            elif name == "ignition" and st["mode"] == "starting":
                st["mode"], st["target"] = "running", thr
            elif name == "command_off":
                if st["mode"] == "running":
                    st["mode"], st["target"] = "shutting_down", 0.0
                elif st["mode"] == "starting":
                    st["mode"] = "off"
            elif name == "engine_off":
                st["mode"], y[7] = "off", 0.0
        if name == "liftoff":
            st["on_pad"] = False
        events.setdefault(name, t)

    while t < t_max:
        pending = sorted(s for s in schedule if s[0] > t - 1e-12)
        for s in [s for s in pending if abs(s[0] - t) < 1e-12]:
            apply(s[1], y)
            schedule.remove(s)
        pending = sorted(s for s in schedule if s[0] > t + 1e-12)
        stop = min(pending[0][0], t_max) if pending else t_max

        # Continuous events for this segment
        ev, names = [], []

        def ground(tt, yy):
            return yy[2]

        ground.terminal, ground.direction = True, -1

        def empty(tt, yy):
            return yy[6] - m_empty

        empty.terminal, empty.direction = True, -1

        def lift(tt, yy):
            return net_up(tt, yy)

        lift.terminal, lift.direction = True, 1

        def off(tt, yy):
            return yy[7] - eta_off

        off.terminal, off.direction = True, -1

        if not st["on_pad"]:
            ev.append(ground), names.append("ground")
        if st["fuel"]:
            ev.append(empty), names.append("empty")
        if st["on_pad"] and not any(s[1] == "liftoff" for s in schedule):
            ev.append(lift), names.append("lift")
        if st["mode"] == "shutting_down" and not any(s[1] == "engine_off" for s in schedule):
            ev.append(off), names.append("off")

        sol = solve_ivp(rhs, (t, stop), y, method="DOP853", rtol=1e-12, atol=1e-10, dense_output=True, max_step=0.05,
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
            y[6], y[7] = m_empty, 0.0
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
                out = np.asarray(fn(tt), dtype=float)
                if abs(tt - a) < 1e-12:
                    out = np.asarray(fn(a), dtype=float)
                return out
        raise ValueError(f"time {tt} outside simulated span")

    return ReferenceResult(t_end=t, sample=sample, events=events)

"""Independent reference for the Phase 2 3-DOF simulation (validation, QA-02).

Written from the equations in docs/MATHEMATICAL_MODEL.md, not from the C++:
  * configuration read with Python's standard `tomllib` (not the C++ parser);
  * integration with SciPy's adaptive DOP853 at tight tolerances (not fixed RK4);
  * the flight program's timing modelled from its specification: commands
    change only at flight-software cycles, i.e. at the first cycle time >= the
    requested time.

Equations (flat Earth, vertical-only thrust allowed in any unit direction d):
    dr/dt = v
    dv/dt = (mdot * c / m) d + g(z) (-z_hat),  g(z) = g0 (r0 / (r0 + z))^2
    dm/dt = -mdot
"""

from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

G0 = 9.80665  # defined constant


@dataclass
class ReferenceResult:
    t_end: float
    sample: callable  # sample(t) -> state [x, y, z, vx, vy, vz, m]


def _load(scenario_path: Path) -> tuple[dict, dict]:
    sc = tomllib.loads(scenario_path.read_text())
    veh = tomllib.loads((scenario_path.parent / sc["vehicle_file"]).read_text())
    return sc, veh


def _gravity(sc: dict, z: float) -> float:
    model = sc["environment"]["gravity_model"]
    if model == "none":
        return 0.0
    if model == "constant":
        return G0
    r0 = sc["environment"]["earth_radius_m"]
    return G0 * (r0 / (r0 + z)) ** 2


def simulate(scenario_path: str | Path) -> ReferenceResult:
    sc, veh = _load(Path(scenario_path))
    sim, init, prog = sc["simulation"], sc["initial_state"], sc["flight_program"]
    m_dry = sum(veh["mass"][k] for k in ("dry_structure_kg", "engine_kg", "legs_kg", "rcs_gas_kg"))
    m_empty = m_dry + veh["propellant"]["residual_kg"]
    c = veh["engine"]["isp_vacuum_s"] * G0
    mdot = prog["throttle"] * veh["engine"]["mass_flow_max_kg_s"]
    d = np.array(prog["thrust_direction"], dtype=float)

    fsw_dt = sim["fsw_period_ticks"] * sim["tick_us"] / 1e6
    t_ign = math.ceil(round(prog["ignition_time_s"] / fsw_dt, 9)) * fsw_dt
    t_cut = math.ceil(round((prog["ignition_time_s"] + prog["burn_duration_s"]) / fsw_dt, 9)) * fsw_dt
    t_max = sim["max_time_s"]

    y0 = np.array([*init["position_m"], *init["velocity_m_s"], m_dry + init["propellant_kg"]], dtype=float)

    def rhs(burning: bool):
        def f(t, y):
            m = y[6]
            a = np.array([0.0, 0.0, -_gravity(sc, y[2])])
            if burning:
                a = a + (mdot * c / m) * d
            return np.concatenate([y[3:6], a, [-mdot if burning else 0.0]])

        return f

    def ground(t, y):
        return y[2]

    ground.terminal = True
    ground.direction = -1

    def empty(t, y):
        return y[6] - m_empty

    empty.terminal = True
    empty.direction = -1

    # Ordered flight segments: (start, stop, engine burning?)
    plan: list[tuple[float, float, bool]] = []
    if init["on_pad"]:
        # On the pad nothing moves until ignition (the scenario's T/W > 1 is checked below).
        weight = (m_dry + init["propellant_kg"]) * _gravity(sc, 0.0)
        assert mdot * c > weight, "reference assumes liftoff at ignition"
    else:
        plan.append((0.0, t_ign, False))
    plan += [(t_ign, t_cut, True), (t_cut, t_max, False)]

    segments = []  # (t_start, t_end, function t -> state)
    if init["on_pad"]:
        segments.append((0.0, min(t_ign, t_max), lambda tt, y=y0.copy(): y))
    t, y = (min(t_ign, t_max) if init["on_pad"] else 0.0), y0
    for start, stop, burning in plan:
        stop = min(stop, t_max)
        if stop <= t:
            continue
        sol = solve_ivp(rhs(burning), (t, stop), y, method="DOP853", rtol=1e-12, atol=1e-10, dense_output=True,
                        events=[ground] + ([empty] if burning else []))
        segments.append((t, sol.t[-1], sol.sol))
        t, y = sol.t[-1], sol.y[:, -1]
        if sol.status == 1 and len(sol.t_events[0]) > 0:
            break  # ground contact ends the flight
        if burning and sol.status == 1:
            # Flameout before the commanded cutoff: rest of this segment unpowered.
            sol2 = solve_ivp(rhs(False), (t, stop), y, method="DOP853", rtol=1e-12, atol=1e-10, dense_output=True,
                             events=[ground])
            segments.append((t, sol2.t[-1], sol2.sol))
            t, y = sol2.t[-1], sol2.y[:, -1]
            if sol2.status == 1:
                break

    def sample(tt: float) -> np.ndarray:
        for a, b, fn in segments:
            if a - 1e-12 <= tt <= b + 1e-12:
                return np.asarray(fn(tt), dtype=float)
        raise ValueError(f"time {tt} outside simulated span")

    return ReferenceResult(t_end=t, sample=sample)

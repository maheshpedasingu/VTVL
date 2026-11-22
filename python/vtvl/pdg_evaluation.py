"""Phase 8d evaluation: the convex fuel-optimal landing (vtvl.pdg) against the current
landing guidance, and a receding-horizon (MPC) form of it. Offline research tool.

    python -m vtvl.pdg_evaluation <run_dir> [<run_dir> ...]   # fuel from each run's apogee

The runs are guided_landing flights from vtvl_sim (realistic sensors). The comparison
uses each run's own apogee state (truth, from telemetry) and propellant at touchdown.
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from vtvl import vehicle_h1
from vtvl.pdg import G0, Engine, Problem, Solution, solve
from vtvl.telemetry import load_run

DESCENT, LANDING_BURN, TERMINAL = 7, 9, 10


def engine_from_vehicle(veh: dict | None = None) -> Engine:
    e = (veh or vehicle_h1.load())["engine"]
    return Engine(e["isp_vacuum_s"], e["mass_flow_max_kg_s"], e["nozzle_exit_area_m2"], e["throttle_min"],
                  e["throttle_max"])


def thrust_rate_max(veh: dict | None = None) -> float:
    e = (veh or vehicle_h1.load())["engine"]
    return e["throttle_slew_rate_per_s"] * e["mass_flow_max_kg_s"] * e["isp_vacuum_s"] * G0


def touchdown_height(m_kg: float, veh: dict | None = None) -> float:
    """CoM height when the (uncompressed) feet touch, at total mass m."""
    veh = veh or vehicle_h1.load()
    dry = vehicle_h1.mass_properties(veh, 0.0).mass_kg
    return vehicle_h1.mass_properties(veh, m_kg - dry).x_cm_m - veh["legs"]["foot_x_m"]


@dataclass
class RunLanding:
    t_apogee: float
    r: np.ndarray
    v: np.ndarray
    m: float
    fuel_apogee_to_touchdown: float
    fuel_terminal: float
    m_touchdown: float


def landing_from_run(run_dir: str | Path) -> RunLanding:
    _, d = load_run(run_dir)
    ph = d["phase"].astype(int)
    a = int(np.flatnonzero(ph == DESCENT)[0])
    te = int(np.flatnonzero(ph == TERMINAL)[0])
    td = int(np.flatnonzero((np.arange(len(ph)) > a) & (d["legs_in_contact"] > 0))[0])
    u = d["usable_propellant_kg"]
    return RunLanding(float(d["t_s"][a]), np.array([d["x_m"][a], d["y_m"][a], d["z_m"][a]]),
                      np.array([d["vx_m_s"][a], d["vy_m_s"][a], d["vz_m_s"][a]]), float(d["mass_kg"][a]),
                      float(u[a] - u[td]), float(u[te] - u[td]), float(d["mass_kg"][td]))


def optimal_from_apogee(run: RunLanding, v_f: float = -0.8, gate_height: float = 0.0, n: int = 30,
                        coast: np.ndarray | None = None, rate_limited: bool = True,
                        eta_max: float | None = None, max_tilt_rad: float = math.radians(15.0),
                        eta_min: float | None = None) -> tuple[float, Solution]:
    """Minimum propellant from the apogee state: coast for t_c (ballistic, no drag), then
    the convex optimum to the touchdown point (or to a gate `gate_height` m above it) at
    v_f. Returns (best t_c, solution)."""
    veh = vehicle_h1.load()
    eng = engine_from_vehicle(veh)
    if eta_max is not None:
        eng.eta_max = eta_max
    if eta_min is not None:
        eng.eta_min = eta_min
    g = np.array([0.0, 0.0, -G0])
    h_td = touchdown_height(run.m_touchdown, veh)
    m_min = vehicle_h1.mass_properties(veh, veh["propellant"]["residual_kg"]).mass_kg
    if coast is None:
        coast = np.arange(0.0, 9.01, 0.5)
    best: tuple[float, Solution] | None = None
    for tc in coast:
        r = run.r + run.v * tc + 0.5 * g * tc * tc
        v = run.v + g * tc
        if r[2] <= h_td + gate_height + 1.0:
            break
        p = Problem(r, v, run.m, eng, np.array([0.0, 0.0, h_td + gate_height]), np.array([0.0, 0.0, v_f]), m_min,
                    max_tilt_rad=max_tilt_rad,
                    thrust_rate_max=thrust_rate_max(veh) if rate_limited else None,
                    thrust_initial=eng.t_min if rate_limited else None)  # the burn starts at minimum thrust
        s = solve(p, n=n, tol_s=0.05)
        if s is not None and (best is None or s.fuel_kg < best[1].fuel_kg):
            best = (float(tc), s)
    if best is None:
        raise RuntimeError("no feasible landing from this state")
    return best


def terminal_descent_fuel(m_kg: float, height: float, speed: float) -> float:
    """Propellant for a constant-speed vertical descent (thrust = weight, model M-5)."""
    eng = engine_from_vehicle()
    t = height / speed
    # mass decreases slowly: integrate dm/dt = -(m g + pA)/c in closed form
    c, pa = eng.c, eng.pressure * eng.exit_area
    k = G0 / c
    m_end = (m_kg + pa / (c * k)) * math.exp(-k * t) - pa / (c * k)
    return m_kg - m_end


def main(dirs: list[str]) -> None:
    for d in dirs:
        run = landing_from_run(d)
        tc, s = optimal_from_apogee(run)
        tc5, s5 = optimal_from_apogee(run, gate_height=5.0)
        term = terminal_descent_fuel(run.m - s5.fuel_kg, 5.0, 0.8)
        print(f"{d}: sim {run.fuel_apogee_to_touchdown:.1f} kg (terminal {run.fuel_terminal:.1f}); optimal "
              f"{s.fuel_kg:.1f} kg (coast {tc:.1f} s, burn {s.tf:.1f} s); optimal to the 5 m gate {s5.fuel_kg:.1f} + "
              f"terminal {term:.1f} = {s5.fuel_kg + term:.1f} kg")


if __name__ == "__main__":
    main(sys.argv[1:])


# ---- Robustness comparison (3-DoF closed loop, vtvl.landing_3dof) -------------------
CASES_3DOF = {
    "nominal": dict(),
    "engine 90 % (unknown)": dict(thrust_scale=0.9),
    "engine 80 % (unknown)": dict(thrust_scale=0.8),
    "wind 6 m/s": dict(wind=(0.0, 6.0)),
    "wind 9 m/s": dict(wind=(0.0, 9.0)),
    "drag x1.5": dict(drag_scale=1.5),
    "falling 5 m/s faster at apogee": dict(dv0=(0.0, 0.0, -5.0)),
    "20 m farther downrange at apogee": dict(dr0=(20.0, 0.0, 0.0)),
}


def robustness(run_dir: str | Path, plan_coast: float, plan_tf: float) -> list:
    """Both laws through every case from the same apogee state; returns Result pairs."""
    from vtvl.landing_3dof import CurrentLaw, Disturbance, MpcLaw, Plant, fly
    veh = vehicle_h1.load()
    e = veh["engine"]
    lead = e["ignition_delay_s"] + e["throttle_min"] / e["throttle_slew_rate_per_s"]
    run = landing_from_run(run_dir)
    out = []
    for name, kw in CASES_3DOF.items():
        d = Disturbance(**kw)
        cur = fly(CurrentLaw(veh), Plant(run.r, run.v, run.m, d, veh))
        mpc = fly(MpcLaw(veh, plan_coast - lead, plan_tf), Plant(run.r, run.v, run.m, d, veh))
        out.append((name, cur, mpc))
    return out

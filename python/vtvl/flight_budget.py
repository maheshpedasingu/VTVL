"""Engine and propellant checks on one flight's telemetry (Phase 8, conditions C2.2-C2.7).

Everything here is recomputed from the logged columns, independently of the C++ mass
bookkeeping:

* propellant from the thrust and the ambient pressure: the engine model M-5 gives
  T = mdot Isp g0 - p A_e, so mdot = (T + p A_e) / (Isp g0); integrated (trapezoid at the
  telemetry rate) and compared with the logged mass change.
* the throttle floor while the engine is kept lit (C2.2);
* the vertical thrust during the lit coast and descent (throttle settled on its
  command) against the minimum-throttle thrust at the same ambient pressure (C2.6);
* proxies for the (unmodelled) thermal load (C2.5): total burn time and time at minimum
  throttle.

These are SOFTWARE checks of the simulation's internal consistency. They do not validate
the engine model against a real engine (none exists; the parameters are placeholders).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from vtvl import vehicle_h1
from vtvl.telemetry import load_run

G0 = 9.80665  # standard gravity, defined constant (3rd CGPM, 1901)

# FlightPhase values (src/interfaces/packets.hpp)
COAST, DESCENT, LANDING_BURN, TERMINAL, LANDED = 2, 7, 9, 10, 11


@dataclass
class Budget:
    termination: str
    t_end_s: float
    propellant_used_kg: float          # logged mass change
    propellant_from_thrust_kg: float   # integral of (T + p A_e) / (Isp g0)
    usable_at_cutoff_kg: float         # ascent cutoff (guidance enters Coast)
    usable_at_landing_burn_kg: float
    usable_at_touchdown_kg: float      # the landing reserve actually left
    min_throttle_lit: float            # liftoff to the Landed phase (nan if never lit)
    vertical_thrust_ratio_min: float   # lit Coast/Descent: T_z / T_min(p)
    vertical_thrust_ratio_max: float
    burn_time_s: float                 # engine producing thrust
    time_at_min_throttle_s: float      # throttle_actual within 0.01 of the minimum


def _body_axis_z(d: np.ndarray) -> np.ndarray:
    """Vertical component of body x in local axes: R_LB[2, 0] = 2 (qx qz - qw qy)."""
    return 2.0 * (d["qx"] * d["qz"] - d["qw"] * d["qy"])


def analyse(run_dir: str | Path, vehicle: dict | None = None) -> Budget:
    meta, d = load_run(run_dir)
    veh = vehicle or vehicle_h1.load()
    eng = veh["engine"]
    isp, mdot_max, a_e, eta_min = (eng["isp_vacuum_s"], eng["mass_flow_max_kg_s"], eng["nozzle_exit_area_m2"],
                                   eng["throttle_min"])
    t, phase = d["t_s"], d["phase"].astype(int)
    thrust, p = d["thrust_n"], d["pressure_pa"]
    on = thrust > 0.0
    mdot = np.where(on, (thrust + p * a_e) / (isp * G0), 0.0)
    from_thrust = float(np.trapezoid(mdot, t))
    used = float(d["mass_kg"][0] - d["mass_kg"][-1])

    def usable_at(mask: np.ndarray) -> float:
        idx = np.flatnonzero(mask)
        return float(d["usable_propellant_kg"][idx[0]]) if idx.size else float("nan")

    # Airborne: no leg touching (contact runs stand on their legs before liftoff).
    air = np.flatnonzero(d["legs_in_contact"] == 0)
    liftoff = air[:1]
    after = np.arange(len(t)) > (air[0] if air.size else len(t))
    landed = np.flatnonzero(phase == LANDED)
    end = landed[0] if landed.size else len(t)
    eta = d["throttle_actual"]
    window = slice(liftoff[0] if liftoff.size else len(t), end)
    lit = eta[window] > 0.0
    min_lit = float(eta[window][lit].min()) if lit.any() else float("nan")

    # Lit coast and descent, with the throttle settled on its command (this leaves out
    # the 1.2 s slew from full to minimum throttle right after the ascent cutoff).
    settled = np.abs(d["throttle_actual"] - d["throttle_target"]) < 0.005
    coast = ((phase == COAST) | (phase == DESCENT)) & on & settled
    if coast.any():
        t_min = eta_min * mdot_max * isp * G0 - p[coast] * a_e
        ratio = thrust[coast] * _body_axis_z(d)[coast] / t_min
        r_lo, r_hi = float(ratio.min()), float(ratio.max())
    else:
        r_lo = r_hi = float("nan")
    dt = np.diff(t, append=t[-1])
    return Budget(
        termination=meta["termination"],
        t_end_s=float(t[-1]),
        propellant_used_kg=used,
        propellant_from_thrust_kg=from_thrust,
        usable_at_cutoff_kg=usable_at(phase == COAST),
        usable_at_landing_burn_kg=usable_at(phase == LANDING_BURN),
        usable_at_touchdown_kg=usable_at(after & (d["legs_in_contact"] > 0)),
        min_throttle_lit=min_lit,
        vertical_thrust_ratio_min=r_lo,
        vertical_thrust_ratio_max=r_hi,
        burn_time_s=float(np.sum(dt[on])),
        time_at_min_throttle_s=float(np.sum(dt[on & (np.abs(eta - eta_min) < 0.01)])),
    )

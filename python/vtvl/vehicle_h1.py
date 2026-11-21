"""Derives every VTVL-H1 value quoted in the Vehicle Definition from config/vehicles/h1.toml.

Run:  python -m vtvl.vehicle_h1        (from the python/ directory)

No derived number in any document is typed by hand; it comes from here.
Mass-property model (model M-7): thin-shell structure, point-like engine/legs/gas,
two solid propellant cylinders that drain from the top, parallel-axis theorem.
"""

from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass
from pathlib import Path

CONFIG = Path(__file__).resolve().parents[2] / "config" / "vehicles" / "h1.toml"


@dataclass(frozen=True)
class MassProperties:
    mass_kg: float
    x_cm_m: float  # centre of mass along the axis, structural frame S [m]
    j_roll: float  # about the vehicle axis [kg m^2]
    j_transverse: float  # about a transverse axis through the CoM [kg m^2]


def load(path: Path = CONFIG) -> dict:
    with path.open("rb") as f:
        return tomllib.load(f)


def mass_properties(cfg: dict, propellant_kg: float) -> MassProperties:
    m, p = cfg["mass"], cfg["propellant"]
    r = cfg["geometry"]["outer_radius_m"]
    # (mass, x, own roll inertia, own transverse inertia about own centroid)
    parts: list[tuple[float, float, float, float]] = []

    shell_len = m["dry_structure_x_end_m"] - m["dry_structure_x_start_m"]
    ms = m["dry_structure_kg"]
    parts.append((ms, m["dry_structure_x_start_m"] + shell_len / 2, ms * r**2, ms * (r**2 / 2 + shell_len**2 / 12)))
    # Engine and gas tank: solid cylinders. Legs (stowed): thin shell at the outer radius.
    me, re, le = m["engine_kg"], m["engine_radius_m"], m["engine_length_m"]
    parts.append((me, m["engine_x_m"], me * re**2 / 2, me * (3 * re**2 + le**2) / 12))
    ml, ll = m["legs_kg"], m["legs_length_m"]
    parts.append((ml, m["legs_x_m"], ml * r**2, ml * (r**2 / 2 + ll**2 / 12)))
    mg, rg, lg = m["rcs_gas_kg"], m["rcs_tank_radius_m"], m["rcs_tank_length_m"]
    parts.append((mg, m["rcs_gas_x_m"], mg * rg**2 / 2, mg * (3 * rg**2 + lg**2) / 12))

    frac = propellant_kg / p["total_kg"]
    of = p["oxidiser_to_fuel_ratio"]
    rt = p["tank_inner_radius_m"]
    area = math.pi * rt**2
    for share, rho, bottom in (
        (of / (1 + of), p["oxidiser_density_kg_m3"], p["oxidiser_tank_bottom_x_m"]),
        (1 / (1 + of), p["fuel_density_kg_m3"], p["fuel_tank_bottom_x_m"]),
    ):
        mp = p["total_kg"] * share * frac
        if mp > 0:
            h = mp / rho / area  # liquid height: tanks drain from the top
            parts.append((mp, bottom + h / 2, mp * rt**2 / 2, mp * (3 * rt**2 + h**2) / 12))

    mass = sum(a[0] for a in parts)
    x_cm = sum(a[0] * a[1] for a in parts) / mass
    j_roll = sum(a[2] for a in parts)
    j_t = sum(a[3] + a[0] * (a[1] - x_cm) ** 2 for a in parts)
    return MassProperties(mass, x_cm, j_roll, j_t)


def derived(cfg: dict) -> dict[str, float]:
    g0 = cfg["environment"]["standard_gravity_m_s2"]
    pa = cfg["environment"]["sea_level_pressure_pa"]
    e, p, rcs, legs = cfg["engine"], cfg["propellant"], cfg["rcs"], cfg["legs"]

    full = mass_properties(cfg, p["total_kg"])
    land = mass_properties(cfg, p["residual_kg"])
    c_vac = e["isp_vacuum_s"] * g0
    t_vac_max = e["mass_flow_max_kg_s"] * c_vac
    t_sl_max = t_vac_max - pa * e["nozzle_exit_area_m2"]
    t_sl_min = e["throttle_min"] * t_vac_max - pa * e["nozzle_exit_area_m2"]
    gimbal = math.radians(e["gimbal_limit_deg"])
    roll_moment = rcs["thrusters_per_roll_direction"] * rcs["thruster_force_n"] * rcs["moment_arm_m"]
    h_cg = land.x_cm_m - legs["foot_x_m"]
    r_between_legs = legs["footprint_radius_m"] * math.cos(math.pi / legs["count"])

    return {
        "liftoff_mass_kg": full.mass_kg,
        "landing_mass_kg": land.mass_kg,
        "x_cm_liftoff_m": full.x_cm_m,
        "x_cm_landing_m": land.x_cm_m,
        "j_roll_liftoff": full.j_roll,
        "j_roll_landing": land.j_roll,
        "j_transverse_liftoff": full.j_transverse,
        "j_transverse_landing": land.j_transverse,
        "c_vac_m_s": c_vac,
        "thrust_sl_max_n": t_sl_max,
        "isp_sl_s": t_sl_max / (e["mass_flow_max_kg_s"] * g0),
        "tw_liftoff_full": t_sl_max / (full.mass_kg * g0),
        "tw_landing_min": t_sl_min / (land.mass_kg * g0),
        "dv_vacuum_ideal_m_s": c_vac * math.log(full.mass_kg / land.mass_kg),
        "burn_time_full_s": p["usable_kg"] / e["mass_flow_max_kg_s"],
        "pitch_accel_liftoff_deg_s2": math.degrees(t_sl_max * math.sin(gimbal) * full.x_cm_m / full.j_transverse),
        "roll_accel_landing_deg_s2": math.degrees(roll_moment / land.j_roll),
        "jet_damping_liftoff": e["mass_flow_max_kg_s"] * (full.x_cm_m - e["nozzle_exit_x_m"]) ** 2,
        "jet_damping_landing": e["mass_flow_max_kg_s"] * (land.x_cm_m - e["nozzle_exit_x_m"]) ** 2,
        "cg_height_landing_m": h_cg,
        "static_tip_deg_between_legs": math.degrees(math.atan(r_between_legs / h_cg)),
        "touchdown_vz_two_legs_m_s": math.sqrt(2 * 2 * g0 * legs["stroke_m"]),
    }


def main() -> None:
    cfg = load()
    print(f"{cfg['name']} derived values (inputs: {CONFIG.name})")
    for key, value in derived(cfg).items():
        print(f"  {key:32s} {value:14.4f}")


if __name__ == "__main__":
    main()

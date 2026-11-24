"""Two-stage reusable vehicle sizing (Phase 17; decision E3, assumptions S-01 to S-04).

Sizes the booster and the spacecraft (second stage) by the rocket equation from the mission
requirement and the stated assumptions, choosing the split of ideal velocity between the stages
that minimises the liftoff mass. No real vehicle's numbers are used: every input is a labelled
assumption in `Assumptions`, and `sensitivities()` shows what each one does to the result.

Model (per stage, structural fraction eps = dry / (dry + all propellant of the stage)):

    f = eps / (1 - eps)                         dry mass per unit of propellant
    k_a = exp(dv_ascent / (Isp_a g0)) - 1       ascent propellant per unit of mass at burnout
    k_r = exp(dv_reserve / (Isp_r g0)) - 1      reserve propellant per unit of dry mass (the
                                                reserve is burned after staging / payload release,
                                                with the stage dry: return, landing)
    propellant P = (m_above k_a) / (1 - f (1 + k_r) k_a - f k_r)
    dry D = f P;  stage gross = D + P

with m_above the payload (spacecraft) or the whole spacecraft stack (booster). A non-positive
denominator means the stage cannot be built with that structural fraction: `InfeasibleStage`.

Ideal velocity to orbit: dv = v_circular(200 km) - v_rotation(28.5 deg, due east) + losses.

Modelling choices that are not among the approved assumptions (recorded as Proposed, P17-01 and
P17-02): the booster's ascent burns at the mean of its sea-level and vacuum Isp; reserves burn at
vacuum Isp.

Lunar profiles (Part 1 section 3.2, decision E2): P3 flyby 3.3 km/s and P4 lunar orbit and return
5.0 km/s beyond LEO, at the spacecraft's Isp. Propellant in LEO, and the number of tanker flights
(each tanker is the same vehicle carrying its full payload as propellant; transfer losses are not
modelled), are computed for a range of mission payloads.

    python -m vtvl.sizing          # the sized vehicle, the lunar table and the sensitivities
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

G0 = 9.80665
MU = 3.986004418e14
R_EARTH = 6378137.0
OMEGA_EARTH = 7.292115e-5


class InfeasibleStage(ValueError):
    """A stage whose structural fraction leaves no room for the propellant it needs."""


@dataclass(frozen=True)
class Assumptions:
    # S-01 requirement
    payload: float = 100e3          # kg to orbit
    orbit_altitude: float = 200e3   # m, circular
    inclination_deg: float = 28.5   # due-east launch from this latitude
    # S-02 booster
    booster_isp_sl: float = 311.0
    booster_isp_vac: float = 340.0
    booster_eps: float = 0.06
    booster_reserve_dv: float = 1800.0   # return to launch site
    # S-03 spacecraft
    ship_isp: float = 375.0
    ship_eps: float = 0.10
    ship_reserve_dv: float = 200.0       # deorbit and landing
    # S-04 ascent losses
    losses: float = 1600.0

    @property
    def booster_isp_ascent(self) -> float:   # P17-01
        return 0.5 * (self.booster_isp_sl + self.booster_isp_vac)

    @property
    def dv_to_orbit(self) -> float:
        r = R_EARTH + self.orbit_altitude
        v_circ = math.sqrt(MU / r)
        v_rot = OMEGA_EARTH * R_EARTH * math.cos(math.radians(self.inclination_deg))
        return v_circ - v_rot + self.losses


@dataclass(frozen=True)
class Stage:
    dv_ascent: float
    propellant: float      # all of it, reserve included
    reserve: float         # the part kept for return / landing
    dry: float
    mass_above: float      # what the stage carries at its burnout (payload or spacecraft stack)

    @property
    def gross(self) -> float:
        return self.dry + self.propellant


def size_stage(mass_above: float, dv_ascent: float, isp_ascent: float, eps: float,
               dv_reserve: float, isp_reserve: float) -> Stage:
    f = eps / (1.0 - eps)
    k_a = math.expm1(dv_ascent / (isp_ascent * G0))
    k_r = math.expm1(dv_reserve / (isp_reserve * G0))
    denom = 1.0 - f * (1.0 + k_r) * k_a - f * k_r
    if denom <= 0.0:
        raise InfeasibleStage(f"structural fraction {eps} cannot deliver {dv_ascent:.0f} m/s "
                              f"with a {dv_reserve:.0f} m/s reserve")
    p = mass_above * k_a / denom
    d = f * p
    return Stage(dv_ascent, p, d * k_r, d, mass_above)


@dataclass(frozen=True)
class Vehicle:
    assumptions: Assumptions
    booster: Stage
    ship: Stage

    @property
    def liftoff_mass(self) -> float:
        return self.booster.gross + self.ship.gross + self.assumptions.payload


def size_vehicle(a: Assumptions, booster_dv: float) -> Vehicle:
    ship = size_stage(a.payload, a.dv_to_orbit - booster_dv, a.ship_isp, a.ship_eps,
                      a.ship_reserve_dv, a.ship_isp)
    booster = size_stage(a.payload + ship.gross, booster_dv, a.booster_isp_ascent, a.booster_eps,
                         a.booster_reserve_dv, a.booster_isp_vac)
    return Vehicle(a, booster, ship)


def optimal_vehicle(a: Assumptions = Assumptions()) -> Vehicle:
    """The split of ideal velocity that minimises the liftoff mass (bounded scalar search over the
    range where both stages are feasible, to 0.01 m/s)."""
    from scipy.optimize import minimize_scalar
    total = a.dv_to_orbit

    def glow(dv1: float) -> float:
        try:
            return size_vehicle(a, dv1).liftoff_mass
        except InfeasibleStage:
            return math.inf

    grid = [total * k / 400 for k in range(1, 400)]
    finite = [(glow(x), x) for x in grid]
    finite = [(g, x) for g, x in finite if math.isfinite(g)]
    if not finite:
        raise InfeasibleStage("no split of the ascent velocity gives a feasible vehicle")
    _, x0 = min(finite)
    step = total / 400
    res = minimize_scalar(glow, bounds=(max(x0 - step, 1.0), min(x0 + step, total - 1.0)),
                          method="bounded", options={"xatol": 0.01})
    return size_vehicle(a, float(res.x))


# --- Lunar profiles (E2) ----------------------------------------------------------------------

PROFILE_DV = {"P3 free-return flyby": 3300.0, "P4 lunar orbit and return": 5000.0}


def lunar_propellant(dry_mass: float, dv: float, isp: float) -> float:
    """Propellant in LEO for dv with this dry mass (the spacecraft's dry mass plus mission payload)."""
    return dry_mass * math.expm1(dv / (isp * G0))


@dataclass(frozen=True)
class LunarCase:
    profile: str
    mission_payload: float
    propellant_needed: float     # in LEO, at departure
    tank_capacity: float         # the spacecraft's tanks (its sized propellant load)
    arrives_with: float          # left in the tanks on reaching LEO, after its own ascent
    tanker_flights: int          # extra launches of the same vehicle carrying propellant
    fits_tanks: bool             # the needed propellant fits in the spacecraft's tanks


def lunar_case(v: Vehicle, profile: str, mission_payload: float) -> LunarCase:
    a = v.assumptions
    dry = v.ship.dry + mission_payload
    need = lunar_propellant(dry, PROFILE_DV[profile], a.ship_isp)
    # Launched with the mission payload instead of the design payload: propellant left in LEO is
    # what the sized tanks hold minus the ascent propellant for the lighter stack.
    k_a = math.expm1(v.ship.dv_ascent / (a.ship_isp * G0))
    # m_burnout (dry + payload + left) and ascent = m_burnout k_a, with ascent + left = tank capacity.
    left = (v.ship.propellant - (v.ship.dry + mission_payload) * k_a) / (1.0 + k_a)
    left = max(0.0, left)
    shortfall = max(0.0, need - left)
    tankers = math.ceil(shortfall / a.payload - 1e-12) if shortfall > 0 else 0
    return LunarCase(profile, mission_payload, need, v.ship.propellant, left, tankers,
                     need <= v.ship.propellant)


# --- Sensitivities ----------------------------------------------------------------------------

SWEEPS = {
    "payload": (80e3, 120e3),
    "booster_isp_sl": (300.0, 320.0),
    "booster_isp_vac": (330.0, 350.0),
    "booster_eps": (0.05, 0.07),
    "booster_reserve_dv": (1500.0, 2100.0),
    "ship_isp": (360.0, 380.0),
    "ship_eps": (0.09, 0.12),
    "ship_reserve_dv": (100.0, 400.0),
    "losses": (1400.0, 1800.0),
}


def sensitivities(a: Assumptions = Assumptions()):
    """Liftoff mass and P3 tanker flights (10 t mission payload) at the low and high value of each
    assumption, the others held. Returns {name: [(value, liftoff mass or None, tankers or None)]}."""
    out = {}
    for name, values in SWEEPS.items():
        rows = []
        for value in values:
            try:
                v = optimal_vehicle(replace(a, **{name: value}))
                rows.append((value, v.liftoff_mass, lunar_case(v, "P3 free-return flyby", 10e3).tanker_flights))
            except InfeasibleStage:
                rows.append((value, None, None))
        out[name] = rows
    return out


def report(a: Assumptions = Assumptions()) -> str:
    v = optimal_vehicle(a)
    t = lambda m: f"{m / 1e3:,.1f} t"  # noqa: E731
    lines = [
        "VTVL expansion vehicle, sized by vtvl.sizing (E3). ALL INPUTS ARE STATED ASSUMPTIONS.",
        f"Requirement: {t(a.payload)} to {a.orbit_altitude / 1e3:.0f} km at {a.inclination_deg} deg, both stages reusable",
        f"Ideal velocity to orbit: {a.dv_to_orbit:,.0f} m/s (losses {a.losses:.0f} m/s included)",
        "",
        f"{'':22}{'booster':>14}{'spacecraft':>14}",
        f"{'ascent dv':22}{v.booster.dv_ascent:>12,.0f} m/s{v.ship.dv_ascent:>10,.0f} m/s",
        f"{'propellant (all)':22}{t(v.booster.propellant):>14}{t(v.ship.propellant):>14}",
        f"{'  of it reserve':22}{t(v.booster.reserve):>14}{t(v.ship.reserve):>14}",
        f"{'dry mass':22}{t(v.booster.dry):>14}{t(v.ship.dry):>14}",
        f"{'stage gross':22}{t(v.booster.gross):>14}{t(v.ship.gross):>14}",
        f"Liftoff mass (with payload): {t(v.liftoff_mass)}",
        "",
        "Lunar profiles (propellant in LEO; tankers carry 100 t each, no transfer losses):",
    ]
    for prof in PROFILE_DV:
        for mp in (0.0, 10e3, 20e3):
            c = lunar_case(v, prof, mp)
            lines.append(f"  {prof:28} payload {t(mp):>8}: needs {t(c.propellant_needed):>9}, "
                         f"arrives with {t(c.arrives_with):>8}, tanker flights {c.tanker_flights}"
                         f"{'' if c.fits_tanks else '  (EXCEEDS TANK CAPACITY)'}")
    lines.append("")
    lines.append("Sensitivity (each assumption at its low / high value, others held): liftoff mass, P3 tankers (10 t):")
    for name, rows in sensitivities(a).items():
        cells = ", ".join(f"{val:g}: " + (f"{t(g)}, {n}" if g is not None else "infeasible") for val, g, n in rows)
        lines.append(f"  {name:20} {cells}")
    return "\n".join(lines)


def to_toml(a: Assumptions = Assumptions()) -> str:
    """The sized vehicle as a vehicle file (config/vehicles/expansion_sized.toml): masses and the
    assumptions they rest on. Generated, not hand-edited: rerun `python -m vtvl.sizing --write`."""
    v = optimal_vehicle(a)
    f = lambda x: repr(round(x, 6))  # noqa: E731
    return "\n".join([
        "# Generated by python -m vtvl.sizing --write (Phase 17, decision E3). Do not edit by hand.",
        "# ALL VALUES REST ON STATED ASSUMPTIONS (S-01 to S-04, P17-01, P17-02); no real vehicle's numbers.",
        "",
        "[assumptions]",
        *[f"{k} = {f(getattr(a, k))}" for k in a.__dataclass_fields__],
        "",
        "[booster]",
        f"ascent_dv_mps = {f(v.booster.dv_ascent)}",
        f"propellant_kg = {f(v.booster.propellant)}",
        f"reserve_kg = {f(v.booster.reserve)}",
        f"dry_kg = {f(v.booster.dry)}",
        "",
        "[spacecraft]",
        f"ascent_dv_mps = {f(v.ship.dv_ascent)}",
        f"propellant_kg = {f(v.ship.propellant)}",
        f"reserve_kg = {f(v.ship.reserve)}",
        f"dry_kg = {f(v.ship.dry)}",
        "",
        "[stack]",
        f"liftoff_kg = {f(v.liftoff_mass)}",
        "",
    ])


if __name__ == "__main__":
    import sys
    if len(sys.argv) == 3 and sys.argv[1] == "--write":
        pathlib_path = __import__("pathlib").Path(sys.argv[2])
        pathlib_path.write_text(to_toml(), encoding="utf-8")
        print(f"wrote {pathlib_path}")
    elif len(sys.argv) == 1:
        print(report())
    else:
        sys.exit("usage: python -m vtvl.sizing [--write FILE]")

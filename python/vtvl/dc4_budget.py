"""DC-4a: the lunar-mission propellant budget (docs/specs/DC4_ORBITAL_REFUELLING.md, approved 2026-11-29).
ANALYSIS, HYPOTHETICAL VEHICLES (E3); the payload tank, the mid-course allowance and the engine values are
UNRESOLVED placeholders.

  1. The TLI from the real insertion orbit (DC4-02): `vtvl_orbit freereturn ... --park-orbit 28.5 NODE LEAD`,
     at TLI epochs every 12 h over 30 days (one lunar month and a little more), both nodes whose plane contains the
     Moon's first-guess arrival direction, lead 170 deg; then a 1 deg lead refinement (160 to 180 deg) at the
     three lowest-dv epochs. Only converged designs whose entry is inside the corridor (ENT-01) count.
  2. The C++ ascent flown at the mission payload with the same engines (absolute thrusts held: the thrust-to-weight
     inputs are scaled by the mass ratio): the propellant on board in orbit.
  3. The budget (rocket equation, this module): the propellant needed before TLI for TLI + the mid-course
     allowance, with the S-05 reserve (deorbit and landing) carried unchanged to the return.
  4. The tanker (DC4-03): a 100 t payload tank, 10 % tank mass, plus the tanker's own ascent margin; its 3.3 t
     reserve kept. The number of tankers needed before rendezvous and transfer losses (those are DC-4b and DC-4c).

    python -m vtvl.dc4_budget --exe PATH --out DIR [--jobs N] [--start YYYY-MM-DD] [--days D]

Writes DIR/tli/*.json (one per design; a rerun skips finished ones), DIR/dc4_budget.json and DIR/dc4_budget.md
(generated: archive outside the repository).
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

from vtvl import ascent as A

G0 = 9.80665
INCLINATION_DEG = 28.5            # the insertion orbit (P18: latitude 28.5 deg, due east)
LEAD_DEG = 170.0                  # Phase 13's TLI lead
LEADS_FINE = tuple(float(x) for x in range(160, 181))
STEP_H = 12.0
MCC_DV = 200.0                    # DC4-06-A1 (2026-12-01; was 50): mid-course allowance at vacuum Isp (UNRESOLVED)
PAYLOAD = 0.0                     # DC4-01 (owner, 2026-11-29)
TANKER_PAYLOAD_TANK = 100e3       # DC4-03: the 100 t payload allowance as a propellant tank
TANK_FRACTION = 0.10              # DC4-03: tank mass / loaded tank (UNRESOLVED; sizing's ship structural fraction)
P13_TLI_DV = 3157.6887950363234   # Phase 13 design at 2027-01-10 00:00 UTC, G2 (parking orbit in the Moon's plane)
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLES (E3): DC-4a lunar-mission propellant budget; impulsive TLI (G2, analytic "
         "Moon); payload tank, mid-course allowance and engine values are UNRESOLVED placeholders; rendezvous and "
         "transfer losses are not yet included (DC-4b, DC-4c)")


# --- Independent references (no C++) -------------------------------------------------------------------------

def mass_ratio(dv: float, isp: float) -> float:
    if not (dv >= 0.0 and isp > 0.0):
        raise ValueError("need dv >= 0 and isp > 0")
    return math.exp(dv / (isp * G0))


def propellant_before_tli(tli_dv: float, dry: float, reserve: float, payload: float = PAYLOAD,
                          mcc_dv: float = MCC_DV, isp_vac: float = 375.0) -> float:
    """Propellant for TLI and the mid-course allowance, with the reserve carried to the return (excludes the
    reserve itself). Both burns at vacuum Isp; the end mass is dry + payload + reserve."""
    m_end = dry + payload + reserve
    return m_end * (mass_ratio(tli_dv + mcc_dv, isp_vac) - 1.0)


def tanker_delivery(margin_kg: float, tank: float = TANKER_PAYLOAD_TANK, fraction: float = TANK_FRACTION) -> float:
    """Propellant a tanker can give before rendezvous and transfer losses: the payload tank's propellant and its
    main-tank margin (its reserve is kept)."""
    if not 0.0 <= fraction < 1.0:
        raise ValueError("tank fraction must be in [0, 1)")
    return tank * (1.0 - fraction) + margin_kg


def tankers_needed(need: float, on_board: float, per_tanker: float) -> int:
    short = need - on_board
    if short <= 0.0:
        return 0
    if per_tanker <= 0.0:
        raise ValueError("a tanker that delivers nothing cannot close the budget")
    return math.ceil(short / per_tanker)


def raans_containing(inc_deg: float, m) -> list[float]:
    """Python reference of freereturn::raans_containing (closed form, independent)."""
    i = math.radians(inc_deg)
    rho = math.hypot(m[0], m[1])
    s = -m[2] * math.cos(i) / (math.sin(i) * rho)
    if abs(s) > 1:
        return []
    phi = math.atan2(m[1], m[0])
    out = [math.degrees(phi + math.asin(s)) % 360.0]
    if abs(s) < 1:
        out.append(math.degrees(phi + math.pi - math.asin(s)) % 360.0)
    return out


def orbit_normal(inc_deg: float, raan_deg: float):
    i, o = math.radians(inc_deg), math.radians(raan_deg)
    return (math.sin(i) * math.sin(o), -math.sin(i) * math.cos(o), math.cos(i))


# --- The C++ programs -----------------------------------------------------------------------------------------

def tli(exe: Path, when: dt.datetime, node: str, lead: float = LEAD_DEG) -> dict:
    d = [str(when.year), str(when.month), str(when.day), str(when.hour), str(when.minute), str(when.second)]
    r = subprocess.run([str(exe), "freereturn", *d, "--park-orbit", repr(INCLINATION_DEG), node, repr(lead)],
                       capture_output=True, text=True)
    try:
        o = json.loads(r.stdout)
    except json.JSONDecodeError:
        return {"converged": False, "message": "ERROR: " + (r.stdout + r.stderr)[:300]}
    keep = ("converged", "message", "tli_utc", "park", "dv_mag", "perilune", "entry", "accepted", "entry_check",
            "corridor", "park_nodes")
    return {k: o.get(k) for k in keep if k in o}


def ok(o: dict) -> bool:
    return bool(o.get("converged") and o.get("accepted"))


def same_engines(veh: A.AscentVehicle, payload: float) -> A.AscentVehicle:
    """The vehicle at another payload with the same absolute thrusts (the inputs are thrust-to-weight)."""
    return replace(veh, payload=payload, booster_tw=veh.booster_tw * veh.liftoff_mass / (veh.liftoff_mass - veh.payload + payload),
                   ship_tw=veh.ship_tw * veh.ship_stack / (veh.ship_stack - veh.payload + payload))


def ascent(exe: Path, payload: float) -> dict:
    v = same_engines(A.vehicle_from_file(), payload)
    r = A.run_cpp(exe, v, A.mission_from_file(), losses_assumed=A.sizing_losses())
    return {"payload_kg": payload, "ok": r["ok"], "solved": r["solved"], "margin_kg": r["margin_kg"],
            "reserve_kg": v.ship.reserve, "dry_kg": v.ship.dry, "violations": r["violations"],
            "gates": {k: g["pass"] for k, g in r["gates"].items()}, "liftoff_mass_kg": r["liftoff_mass_kg"],
            "booster_tw": v.booster_tw, "ship_tw": v.ship_tw, "max_accel_g": r["max_accel_g"],
            "min_throttle": r["min_throttle"], "errors": r["errors"]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=max(1, os.cpu_count() or 1))
    ap.add_argument("--start", default="2027-01-01")
    ap.add_argument("--days", type=float, default=30.0)
    a = ap.parse_args(argv)
    tdir = a.out / "tli"
    tdir.mkdir(parents=True, exist_ok=True)
    t0 = dt.datetime.fromisoformat(a.start)
    epochs = [t0 + dt.timedelta(hours=STEP_H * k) for k in range(int(a.days * 24 / STEP_H) + 1)]

    def run(item):
        when, node, lead = item
        f = tdir / f"{when:%Y%m%dT%H%M}_{node}_{lead:05.1f}.json"
        if f.exists():
            return json.loads(f.read_text())
        o = {"epoch": when.isoformat(), "node": node, "lead_deg": lead, **tli(a.exe, when, node, lead)}
        f.write_text(json.dumps(o, indent=1))
        return o

    with ThreadPoolExecutor(a.jobs) as pool:
        coarse = list(pool.map(run, [(e, n, LEAD_DEG) for e in epochs for n in ("a", "b")]))
        near = sorted((o for o in coarse if o.get("dv_mag") and o.get("accepted")), key=lambda o: o["dv_mag"])
        picks, seen = [], set()
        for o in near:
            if o["epoch"] not in seen:
                picks.append(o)
                seen.add(o["epoch"])
            if len(picks) == 3:
                break
        fine = list(pool.map(run, [(dt.datetime.fromisoformat(o["epoch"]), o["node"], L) for o in picks for L in LEADS_FINE]))
        asc = list(pool.map(lambda p: ascent(a.exe, p), (PAYLOAD, 100e3)))
    good = [o for o in coarse + fine if ok(o)]
    best = min(good, key=lambda o: o["dv_mag"]) if good else None
    mission, tanker = asc
    out = {"label": LABEL, "inclination_deg": INCLINATION_DEG, "p13_tli_dv": P13_TLI_DV, "mcc_dv": MCC_DV,
           "payload_kg": PAYLOAD, "coarse": coarse, "fine": fine, "best": best,
           "ascent_mission": mission, "ascent_tanker": tanker}
    if best:
        need = propellant_before_tli(best["dv_mag"], mission["dry_kg"], mission["reserve_kg"])
        per = tanker_delivery(tanker["margin_kg"])
        out["budget"] = {"tli_dv": best["dv_mag"], "propellant_needed_kg": need, "on_board_kg": mission["margin_kg"],
                         "margin_after_kg": mission["margin_kg"] - need, "tanker_delivers_kg": per,
                         "tankers_needed_before_losses": tankers_needed(need, mission["margin_kg"], per),
                         "dv_available_beyond_reserve": 375.0 * G0 * math.log(
                             (mission["dry_kg"] + PAYLOAD + mission["reserve_kg"] + mission["margin_kg"]) /
                             (mission["dry_kg"] + PAYLOAD + mission["reserve_kg"]))}
    (a.out / "dc4_budget.json").write_text(json.dumps(out, indent=1))
    (a.out / "dc4_budget.md").write_text(markdown(out))
    return 0


def markdown(o: dict) -> str:
    L = [f"# DC-4a budget (generated)\n\n{o['label']}\n", "| epoch | node | lead | converged | accepted | dv m/s |",
         "| --- | --- | --- | --- | --- | --- |"]
    for r in o["coarse"] + o["fine"]:
        dv = r.get("dv_mag")
        L.append(f"| {r['epoch']} | {r['node']} | {r['lead_deg']:.0f} | {r.get('converged')} | {r.get('accepted')} | "
                 f"{dv if dv is None else f'{dv:.3f}'} |")
    if o.get("budget"):
        L.append("\n" + json.dumps(o["budget"], indent=1))
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    raise SystemExit(main())

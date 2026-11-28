"""Phase RA: booster recovery by re-sizing and re-staging (docs/specs/RA_RESIZE_RESTAGE.md,
approved 2026-11-28). ANALYSIS, HYPOTHETICAL VEHICLES (E3).

For every candidate (RA-01, RA-02): the booster return reserve (boost-back and entry ideal dv; the
400 m/s landing reserve kept) and the booster's ascent dv (the liftoff-mass optimum minus an offset).
Each candidate is SIZED by the existing sizing code, its ascent RE-FLOWN by the C++ (the Phase 18
kick search and steering solve) and checked with the unchanged ascent gates AV-1 to AV-3 (RA-04),
then its booster is flown home by the C++ recovery with the approved guidance, limits and the P21
feasibility test, phase-gate aborts off (RA-05), to both sites of the closure report (RA-03):
the launch-site tower (config/recovery/expansion_recovery.toml) and the P21-01 burned downrange
site (config/recovery/expansion_downrange.toml). Costs are reported for every candidate (RA-06).
Nothing is selected automatically (RA-07).

    python -m vtvl.resize_restage --exe PATH --out DIR [--jobs N] [--reserve 1400,1800,...] [--offset 0,250,...]

writes DIR/<candidate>/vehicle.toml, DIR/resize_restage.json and DIR/resize_restage.md
(generated: do not commit; archive them as for P21).
"""
from __future__ import annotations

import argparse
import json
import math
import os
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

from vtvl import ascent, sizing
from vtvl import recovery as rc
from vtvl.recovery_trade import feasible

RESERVES = tuple(1400.0 + 400.0 * k for k in range(9))      # RA-02: 1,400 to 4,600 m/s
OFFSETS = tuple(250.0 * k for k in range(7))                # RA-02: 0 to 1,500 m/s below the optimum
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLES (E3): 3-DoF point masses; approved P19/P20 guidance, limits and "
         "the P21 feasibility test unchanged; a feasible case reaches the approach gate, it is not a capture")


def reserve_dv_check(dry: float, reserve: float, a: sizing.Assumptions) -> float:
    """RA-10 independent check: the ideal dv the reserve gives, burned as the two S-05 burns in order
    (boost-back and entry at vacuum Isp, then landing at sea-level Isp), minus the dv asked for.
    Written from the rocket equation, not from size_stage."""
    m0, mf = dry + reserve, dry
    m_mid = mf * math.exp(a.booster_reserve_sl_dv / (a.booster_isp_sl * ascent.G0))   # mass when the landing burn starts
    dv_vac = a.booster_isp_vac * ascent.G0 * math.log(m0 / m_mid)
    return dv_vac - a.booster_reserve_vac_dv


def booster_for(veh: ascent.AscentVehicle, config: Path) -> rc.Booster:
    """The recovery booster of THIS candidate: its dry mass, Isp and liftoff-rated thrust (the S-06
    definition, as in recovery.booster_from_files), engines and aero from the recovery config."""
    return rc.booster_from_files(config, dry=veh.booster.dry, isp_sl=veh.booster.isp_sl, isp_vac=veh.booster.isp_vac,
                                 liftoff_rated_thrust=veh.booster_tw * veh.liftoff_mass * ascent.G0)


def _recovery_summary(out: dict) -> dict:
    e = out.get("entry") or {}
    return {"feasible": feasible(out), "outcome": out["outcome"], "reason": out["reason"][:300],
            "entry_status": e.get("status"), "entry_peak_q_end": e.get("peak_q_end"), "entry_miss_end": e.get("miss_end"),
            "propellant_used_kg": out["propellant"]["used_kg"], "propellant_left_kg": out["propellant"]["left_kg"],
            "impact_zone_distance_m": (out.get("impact") or {}).get("zone_distance"), "gate": out.get("gate")}


def candidate(exe: Path, out_dir: Path, reserve_dv: float, offset: float) -> dict:
    a = sizing.Assumptions(booster_reserve_vac_dv=reserve_dv)
    row = {"reserve_vac_dv_mps": reserve_dv, "staging_offset_mps": offset}
    try:
        opt = sizing.optimal_vehicle(a)
        booster_dv = opt.booster.dv_ascent - offset
        v = sizing.size_vehicle(a, booster_dv)
    except sizing.InfeasibleStage as err:
        return {**row, "status": "SIZING_INFEASIBLE", "reason": str(err)}
    row.update(booster_ascent_dv_mps=booster_dv, optimum_booster_dv_mps=opt.booster.dv_ascent,
               liftoff_kg=v.liftoff_mass, booster_propellant_kg=v.booster.propellant, booster_reserve_kg=v.booster.reserve,
               booster_dry_kg=v.booster.dry, ship_propellant_kg=v.ship.propellant, ship_dry_kg=v.ship.dry,
               reserve_dv_check_mps=reserve_dv_check(v.booster.dry, v.booster.reserve, a))
    d = out_dir / f"R{reserve_dv:.0f}_S{offset:.0f}"
    d.mkdir(parents=True, exist_ok=True)
    vf = d / "vehicle.toml"
    vf.write_text(sizing.to_toml(a, booster_dv), encoding="utf-8")
    veh, m = ascent.vehicle_from_file(vf), ascent.mission_from_file()
    try:
        asc = ascent.run_cpp(exe, veh, m)
    except RuntimeError as err:
        return {**row, "status": "ASCENT_INFEASIBLE", "reason": str(err)[:300]}
    gates = {k: g["pass"] for k, g in (asc.get("gates") or {}).items()}
    row.update(ascent_ok=asc["ok"], ascent_error=asc.get("error", ""), gates=gates, margin_kg=asc.get("margin_kg"),
               max_q_pa=asc.get("max_q"), t_separation=asc.get("t_separation"))
    if not (asc["ok"] and gates and all(gates.values())):
        return {**row, "status": "ASCENT_INFEASIBLE",
                "reason": asc.get("error") or "gates: " + ", ".join(k for k, ok in gates.items() if not ok)}
    t0, y0 = asc["t_separation"], asc["y_booster_separation"][:7]
    vel = y0[3:6]
    row["separation_speed_mps"] = math.sqrt(sum(x * x for x in vel))
    row["separation_altitude_m"] = rc.height(y0[:3])
    (d / "separation.json").write_text(json.dumps({"t_separation": t0, "y_booster_separation": y0}))
    res = {}
    for name, cfg in (("launch_site", rc.RECOVERY_FILE), ("burned_downrange", rc.DOWNRANGE_FILE)):
        b, tol, base = booster_for(veh, cfg), rc.tolerance_from_file(cfg), rc.site_from_file(cfg)
        try:
            site = rc.cpp_site(exe, b, base, tol, t0, y0, config=cfg)[0] if name == "burned_downrange" else base
            res[name] = _recovery_summary(rc.run_cpp(exe, b, site, tol, t0, y0, config=cfg, no_abort=True))
        except RuntimeError as err:
            res[name] = {"feasible": False, "outcome": "ERROR", "reason": str(err)[:300]}
    row["recovery"] = res
    row["status"] = "RECOVERY_FEASIBLE" if any(r["feasible"] for r in res.values()) else "RECOVERY_INFEASIBLE"
    return row


def report(rows: list[dict], baseline_liftoff: float) -> str:
    lines = ["# Phase RA trade map: re-sizing and re-staging", "", LABEL, "",
             "Rows: booster boost-back and entry reserve (ideal dv; landing 400 m/s kept). Columns: booster ascent dv "
             "below the liftoff-mass optimum (earlier, slower staging). Cell: status; liftoff mass relative to the "
             f"baseline ({baseline_liftoff / 1e3:,.0f} t).", ""]
    offs = sorted({r["staging_offset_mps"] for r in rows})
    res = sorted({r["reserve_vac_dv_mps"] for r in rows})
    code = {"SIZING_INFEASIBLE": "size ✗", "ASCENT_INFEASIBLE": "ascent ✗", "RECOVERY_INFEASIBLE": "no return",
            "RECOVERY_FEASIBLE": "**RETURN OK**"}
    lines += ["| reserve \\ offset [m/s] | " + " | ".join(f"-{o:.0f}" for o in offs) + " |",
              "|---|" + "---|" * len(offs)]
    for R in res:
        cells = []
        for o in offs:
            r = next(x for x in rows if x["reserve_vac_dv_mps"] == R and x["staging_offset_mps"] == o)
            c = code[r["status"]]
            if "liftoff_kg" in r:
                c += f" ×{r['liftoff_kg'] / baseline_liftoff:.2f}"
            cells.append(c)
        lines.append(f"| {R:.0f} | " + " | ".join(cells) + " |")
    lines += ["", "## Every candidate", "",
              "| reserve | offset | status | liftoff [t] | reserve [t] | sep. speed [m/s] | launch site | burned downrange | reason |",
              "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        rec = r.get("recovery", {})
        f = lambda k: (f"{rec[k]['outcome']}" + (f" / entry {rec[k].get('entry_status')}" if rec[k].get('entry_status') else "")) if k in rec else "—"  # noqa: E731
        lines.append(f"| {r['reserve_vac_dv_mps']:.0f} | {r['staging_offset_mps']:.0f} | {r['status']} | "
                     f"{r.get('liftoff_kg', float('nan')) / 1e3:,.0f} | {r.get('booster_reserve_kg', float('nan')) / 1e3:,.1f} | "
                     f"{r.get('separation_speed_mps', float('nan')):,.0f} | {f('launch_site')} | {f('burned_downrange')} | "
                     f"{(r.get('reason') or '')[:90]} |")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument("--reserve", default=",".join(f"{x:g}" for x in RESERVES))
    ap.add_argument("--offset", default=",".join(f"{x:g}" for x in OFFSETS))
    a = ap.parse_args(argv)
    grid = [(float(R), float(o)) for R in a.reserve.split(",") for o in a.offset.split(",")]
    a.out.mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(lambda g: candidate(a.exe, a.out, *g), grid))
    base = sizing.optimal_vehicle().liftoff_mass
    (a.out / "resize_restage.json").write_text(json.dumps({"label": LABEL, "baseline_liftoff_kg": base, "rows": rows},
                                                          indent=1, default=str))
    text = report(rows, base)
    (a.out / "resize_restage.md").write_text(text, encoding="utf-8")
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

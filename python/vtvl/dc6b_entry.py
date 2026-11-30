"""DC-6b: entry guidance to the tower (docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md, DC6-04, DC6-07; approved
2026-11-30). ANALYSIS, HYPOTHETICAL VEHICLE (E3): the Phase 16 bank-angle predictor-corrector, unchanged
(`vtvl_orbit guided-state`), constant trim L/D 0.3, ballistic coefficient 300 kg/m^2 (placeholders); truth = the
guidance's nominal vehicle and atmosphere (no aerodynamic or density dispersion: only the entry states are
dispersed, by DC-6a); to the end of entry guidance at 25 km.

Flown: the 24 error-free site-targeted entries (DC-6a sweep) and every run of the three DC-6a campaigns (0, 330 and
225 deg). Criteria: reached 25 km; peak deceleration <= the Phase 16 guidance limit
(0.95 x 10 g = 9.5 g, as printed by the C++); peak heat flux <= 4 MW/m^2 (placeholder, as printed); miss from the tower at 25 km <= 5 km (DC6-07, UNRESOLVED).

    python -m vtvl.dc6b_entry --exe PATH --sweep FILE --campaign FILE --out DIR [--jobs N]
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

TOWER_LAT = 28.5
MISS_MAX = 5e3          # DC6-07 (UNRESOLVED)
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLE (E3): DC-6b entry guidance to the tower; Phase 16 guidance unchanged; "
         "3-DoF constant trim L/D 0.3, beta 300 (placeholders); nominal truth aerodynamics and atmosphere; limits and "
         "the 5 km miss criterion UNRESOLVED")


def fly(exe: Path, tdb: float, state: dict, lon: float) -> dict:
    p = subprocess.run([str(exe), "guided-state", repr(float(tdb)), "--state",
                        *(repr(float(x)) for x in state["r"] + state["v"]), "--target", repr(TOWER_LAT),
                        repr(float(lon))], capture_output=True, text=True)
    o = json.loads(p.stdout)
    g = o["guided"]
    out = {"reached": g["reached"], "outcome": g["outcome"], "miss_m": g["miss_m"], "downrange_miss_m": g["downrange_miss_m"],
           "crossrange_miss_m": g["crossrange_miss_m"], "peak_g": g["peak_g"], "peak_heat_flux": g["peak_heat_flux"],
           "heat_load": g["heat_load"], "duration": g["duration"], "reversals": g["reversals"], "final": g["final"],
           "g_limit": o["max_g_limit"], "heat_flux_limit": o["max_heat_flux_limit"]}
    out["failed"] = criteria(out)
    return out


def criteria(r: dict) -> list[str]:
    f = []
    if not r["reached"]:
        f.append("did not reach 25 km")
    if not r["peak_g"] <= r["g_limit"]:
        f.append("deceleration over the limit")
    if not r["peak_heat_flux"] <= r["heat_flux_limit"]:
        f.append("heat flux over the limit")
    if not r["miss_m"] <= MISS_MAX:
        f.append("miss over 5 km")
    return f


def stats(xs):
    xs = np.asarray(xs, float)
    return {"mean": float(xs.mean()), "p50": float(np.percentile(xs, 50)), "p99": float(np.percentile(xs, 99)),
            "max": float(xs.max())}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--sweep", type=Path, required=True)
    ap.add_argument("--campaign", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=max(1, os.cpu_count() or 1))
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    sweep = json.loads(a.sweep.read_text())
    camp = json.loads(a.campaign.read_text())
    jobs = []
    for row in sweep["rows"]:
        f = row["finite"]
        jobs.append(("sweep", row["lon"], -1, f["tli_tdb_s"] + f["t_cutoff"] + f["entry_t_s"], f["entry_state"], [], f["m_end"]))
    for lon, x in camp["lons"].items():
        for h in x["handover"]:
            jobs.append(("campaign", float(lon), h["run"], h["entry_tdb_s"], h["state"], h["failed"], h["mass_kg"]))

    def work(j):
        kind, lon, run, tdb, st, dc6a_failed, mass = j
        r = fly(a.exe, tdb, st, lon)
        # the hand-over to DC-6c: the final ECI state at final_tdb_s; the mass is unchanged by the unpowered entry
        return {"kind": kind, "lon": lon, "run": run, "dc6a_failed": dc6a_failed, "entry_tdb_s": tdb,
                "final_tdb_s": tdb + r["duration"], "mass_kg": mass, **r}

    with ThreadPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(work, jobs))
    summary = {}
    sw = [r for r in rows if r["kind"] == "sweep"]
    summary["sweep"] = {"flown": len(sw), "passed": sum(1 for r in sw if not r["failed"]), "miss_m": stats([r["miss_m"] for r in sw]),
                        "peak_g": stats([r["peak_g"] for r in sw]), "peak_heat_flux": stats([r["peak_heat_flux"] for r in sw])}
    for lon in camp["lons"]:
        cr = [r for r in rows if r["kind"] == "campaign" and r["lon"] == float(lon) and r["run"] > 0]
        both = [r for r in cr if not r["failed"] and not r["dc6a_failed"]]
        new = [r["run"] for r in cr if r["failed"] and not r["dc6a_failed"]]
        summary[lon] = {"runs": len(cr), "passed_6b": sum(1 for r in cr if not r["failed"]),
                        "passed_6a_and_6b": len(both), "new_failures_6b": new,
                        "dc6a_passed_6b_failed": len(new),
                        "failures_6b": {k: sum(1 for r in cr if k in r["failed"]) for k in sorted({x for r in cr for x in r["failed"]})},
                        "miss_m": stats([r["miss_m"] for r in cr]), "peak_g": stats([r["peak_g"] for r in cr]),
                        "peak_heat_flux": stats([r["peak_heat_flux"] for r in cr]),
                        "error_free": next(r for r in rows if r["kind"] == "campaign" and r["lon"] == float(lon) and r["run"] == 0)}
    (a.out / "dc6b_entry.json").write_text(json.dumps({"label": LABEL, "summary": summary, "rows": rows}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

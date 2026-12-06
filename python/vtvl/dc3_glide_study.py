"""DC-3: more glide authority for the booster (a SENSITIVITY; the owner's "More glide authority", 2026-12-05).

    python -m vtvl.dc3_glide_study --exe vtvl_orbit --rbc DIR --out DIR [--jobs 2] [--fix-compare]

ANALYSIS, HYPOTHETICAL VEHICLE (E3). DC-3's closest case (N2_t0.30_cut: R2200_S500 run 1, the downrange site, H2
60 kPa, two of nine engines at minimum throttle 0.30, the entry's stop test every 0.02 s) flown again with more glide
authority:
  - the grid-fin area (config/recovery/booster_6dof.toml [fins] area_m2, 4 m^2 per axis pair),
  - the fin deflection limit (limit_deg, 25 deg),
  - the glide's trim fraction (RB-c-1, 0.9 of the angle the fins can trim), and its angle-of-attack cap (10 deg).
Stage a (this run): the 6-DoF guided flight of each variant: the glide's cap and miss at the site, the peak q, and the
flight's own landing-ignition search. Stage b: DC-3a's landing-burn screening (landing_opt) for the variants stage a
finds promising. Nothing is adopted; every value is an UNRESOLVED placeholder.
"""
from __future__ import annotations

import argparse
import itertools
import json
import subprocess
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

from vtvl import booster6dof as b6
from vtvl import landing_opt as L
from vtvl import rb_guided_study as G
from vtvl import recovery as rc

CASE = next(c for c in L.STAGE2D if c["case"] == "N2_t0.30_cut")
AREAS = (4.0, 5.0, 6.0, 8.0)          # m^2 per axis pair (baseline 4)
LIMITS = (25.0, 30.0, 35.0)           # deg (baseline 25)
TRIMS = (0.9, 1.0)                    # of the fin trim angle (baseline 0.9)
ALPHA_MAX = 10.0                      # deg: the glide's own cap, unchanged (DC3a-A2's planner limit is also 10 deg)
LABEL = ("SENSITIVITY, HYPOTHETICAL VEHICLE (E3): DC-3's closest booster case with more glide authority (fin area, "
         "fin limit, trim fraction); nothing adopted; every value UNRESOLVED")


# The predictor study (owner's "Find and fix the predictor error", 2026-12-05; docs/reports/DC3_GLIDE_PREDICTOR_STUDY.md):
# the approved glide and the G-A1/G-A2 candidates, at the baseline fins, each with its glide log.
# G-A1 and G-A2 are the defaults since 2026-12-06; "--glide6-original" restores RB-c, then a flag turns one back on.
FIX_VARIANTS = {"RB-c": ("--glide6-original",), "G-A1": ("--glide6-original", "--glide6-body-force"),
                "G-A2": ("--glide6-original", "--control6-aero-ff"), "G-A1+G-A2": ()}


def fly_fix(exe: Path, vehicle: tuple, name: str, out: Path) -> dict:
    """One FIX_VARIANTS glide at the baseline fins; its glide log (one row per update) is written next to it."""
    f = out / f"fix_{name}.json"
    if f.exists():
        return json.loads(f.read_text())
    a = args_for(exe, vehicle, 4.0, 25.0, 0.9) + ["--glide6-log", str(out / f"fix_{name}_glide_log.csv")]
    r = subprocess.run([str(exe), *a, *FIX_VARIANTS[name]], capture_output=True, text=True)
    o = json.loads(r.stdout)["recovery"]
    row = {"variant": name, "outcome": o.get("outcome"), "glide_miss_m": (o.get("glide") or {}).get("impact_distance_m"),
           "peak_q_kpa": (o.get("flown") or {}).get("peak_q", 0) / 1e3,
           "propellant_left_kg": (o.get("propellant") or {}).get("left_kg")}
    f.write_text(json.dumps(row, indent=1))
    return row


def args_for(exe: Path, vehicle: tuple, area: float, limit: float, trim: float, csv: Path | None = None) -> list[str]:
    t0, y0, _ = vehicle
    cfg = G.SITES[CASE["site"]]
    b = L.case_booster(vehicle, CASE)
    ov = {("limits", "q_limit_pa"): CASE["q_limit"], ("guidance", "dt_s"): CASE["guidance_dt_s"]}
    act = replace(b6.actuation_from_file(), fin_area=area, fin_limit_deg=limit)
    a = rc.cpp_args(b, rc.site_from_file(cfg), rc.tolerance_from_file(cfg), t0, y0, config=cfg, overrides=ov)
    a += G.body_act_args(b6.body_from_file(), act) + ["--guided6", "--glide6", repr(ALPHA_MAX), repr(trim), "1.0"]
    if csv is not None:
        a += ["--guided6-csv", str(csv)]
    return a


def fly(exe: Path, vehicle: tuple, area: float, limit: float, trim: float, out: Path) -> dict:
    name = f"A{area:g}_L{limit:g}_T{trim:g}"
    f = out / f"{name}.json"
    if f.exists():
        return json.loads(f.read_text())
    csv = out / f"{name}.csv"
    r = subprocess.run([str(exe), *args_for(exe, vehicle, area, limit, trim, csv)], capture_output=True, text=True)
    try:
        o = json.loads(r.stdout)["recovery"]
    except (json.JSONDecodeError, KeyError):
        o = {"outcome": "ERROR", "reason": (r.stdout + r.stderr)[:300]}
    g = o.get("glide") or {}
    row = {"name": name, "fin_area_m2": area, "fin_limit_deg": limit, "trim_fraction": trim, "outcome": o.get("outcome"),
           "reason": o.get("reason"), "feasible": o.get("feasible"), "peak_q_kpa": (o.get("flown") or {}).get("peak_q", 0) / 1e3,
           "alpha_cap_min_deg": g.get("alpha_cap_min_deg"), "max_alpha_cmd_deg": g.get("max_alpha_cmd_deg"),
           "glide_miss_m": g.get("impact_distance_m"), "glide_start_s": g.get("start"), "landing_ignition_s": g.get("landing_ignition"),
           "propellant_left_kg": (o.get("propellant") or {}).get("left_kg"), "gate": o.get("gate"),
           "fin_saturated_s": (o.get("control") or {}).get("fin_saturated_s"), "max_fin_deg": (o.get("control") or {}).get("max_fin_deg")}
    f.write_text(json.dumps(row, indent=1))
    return row


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--rbc", type=Path, required=True, help="the folder holding R2200_S500_run1 (vehicle.toml, separation.json)")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--fix-compare", action="store_true",
                    help="the predictor study: the approved glide and the G-A1/G-A2 candidates, with glide logs")
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    vehicle = G.vehicles(a.exe, [a.rbc / CASE["design"]])[CASE["design"]]
    if a.fix_compare:
        with ThreadPoolExecutor(a.jobs) as pool:
            rows = list(pool.map(lambda n: fly_fix(a.exe, vehicle, n, a.out), FIX_VARIANTS))
        for r in rows:
            print(f"{r['variant']:10s} {str(r['outcome']):16s} glide miss {r['glide_miss_m']:.2f} m  peak q {r['peak_q_kpa']:.2f} kPa")
        return 0
    grid = list(itertools.product(AREAS, LIMITS, TRIMS))
    with ThreadPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(lambda p: fly(a.exe, vehicle, *p, a.out), grid))
    (a.out / "dc3_glide_study.json").write_text(json.dumps({"label": LABEL, "case": CASE, "rows": rows}, indent=1))
    for r in rows:
        print(f"{r['name']:16s} {str(r['outcome']):22s} miss {r['glide_miss_m'] if r['glide_miss_m'] is None else round(r['glide_miss_m'])} m"
              f"  cap {r['alpha_cap_min_deg']}  q {r['peak_q_kpa']:.2f} kPa  {str(r['reason'])[:60]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

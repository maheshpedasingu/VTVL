"""P21 recovery trade study (docs/specs/P21_RECOVERY_TRADE_STUDY.md; approved 2026-11-26).
ANALYSIS ONLY, HYPOTHETICAL: the ascent is NOT re-flown (extra propellant is added to the separation
mass; slower separations change only the separation velocity). Results bound what recovery needs;
they are not a vehicle design. The guidance is the approved P19/P20 guidance, not an optimum.

A case is FEASIBLE only if, with the phase-gate aborts off, the entry burn ends COMPLETE (or is not
needed) and the landing reaches the approach gate (GATE_REACHED). Everything else is infeasible,
with its reason.

    python -m vtvl.recovery_trade --out DIR --exe PATH [--separation JSON] [--jobs 2]
"""
from __future__ import annotations

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

from vtvl import recovery as rc
from vtvl import recovery_dispersions as rd

Q_LIMITS = (60e3, 80e3, 100e3, 120e3)
ENTRY_FRACTIONS = (0.30, 0.50, 0.70)
SPEED_CHANGES = (-100.0, -200.0, -300.0, -400.0, -500.0)
# A scan, not a bisection: feasibility is NOT monotone in the propellant (too little fails the entry,
# too much leaves the booster too heavy for the landing thrust; seen in the first run of this study).
PROPELLANT_GRID = (None, 150e3, 200e3, 250e3, 300e3, 350e3, 400e3, 500e3)  # None: the 99.3 t reserve
TOLERANCE = 5e3             # kg, the refinement of each feasible band's lower edge


def feasible(out: dict) -> bool:
    return out["outcome"] == "GATE_REACHED" and out["entry"]["status"] in ("COMPLETE", "NOT_NEEDED")


def scan_requirement(evaluate, grid, tol: float) -> dict:
    """Evaluate every grid value; report every feasible band; refine the lower edge of the lowest
    band by bisection between it and the infeasible grid value below (to tol). Non-monotone results
    are reported (an infeasible grid value above a feasible one)."""
    points = []

    def ev(p):
        ok, info = evaluate(p)
        points.append({"propellant_kg": p, "feasible": ok, "info": info})
        return ok

    flags = [ev(p) for p in grid]
    bands, start = [], None
    for g, ok in zip(grid, flags):
        if ok and start is None:
            start = g
        if not ok and start is not None:
            bands.append((start, prev))
            start = None
        prev = g
    if start is not None:
        bands.append((start, grid[-1]))
    if not bands:
        return {"required_kg": None, "result": "none on the grid " + ", ".join(f"{g / 1e3:.1f}" for g in grid) + " t",
                "bands": [], "points": points, "monotone": None}
    k = grid.index(bands[0][0])
    lo_edge = bands[0][0]
    if k > 0:
        a, b = grid[k - 1], grid[k]
        while b - a > tol:
            m = 0.5 * (a + b)
            if ev(m):
                b = m
            else:
                a = m
        lo_edge = b
    monotone = len(bands) == 1 and bands[0][1] == grid[-1]
    text = f"from {lo_edge / 1e3:.1f} t" + ("" if k == 0 else f" (infeasible at {grid[k - 1] / 1e3:.1f} t)")
    text += "; feasible grid bands: " + ", ".join(f"{a / 1e3:.0f}-{b / 1e3:.0f} t" for a, b in bands)
    return {"required_kg": lo_edge, "result": text, "bands": bands, "points": points, "monotone": monotone}


def bisect_requirement(evaluate, lo: float, hi: float, tol: float) -> dict:
    """Smallest propellant in [lo, hi] for which evaluate(p) -> (feasible, info) is feasible, to tol.
    Evaluates both ends first, then checks two points above the threshold found; records every point;
    flags a non-monotone result (an infeasible point above a feasible one)."""
    points = []

    def ev(p):
        ok, info = evaluate(p)
        points.append({"propellant_kg": p, "feasible": ok, "info": info})
        return ok

    if not ev(hi):
        return {"required_kg": None, "result": f"none up to {hi / 1e3:.0f} t", "points": points, "monotone": True}
    if ev(lo):
        return {"required_kg": lo, "result": f"feasible at the bracket start ({lo / 1e3:.1f} t)", "points": points,
                "monotone": True}
    a, b = lo, hi  # a infeasible, b feasible
    while b - a > tol:
        m = 0.5 * (a + b)
        if ev(m):
            b = m
        else:
            a = m
    # Bisection alone can never see a non-monotone result (it keeps every feasible point above every
    # infeasible one): two check points above the threshold can.
    for k in (0.25, 0.5):
        ev(b + k * (hi - b))
    feas = sorted(p["propellant_kg"] for p in points if p["feasible"])
    infeas = sorted(p["propellant_kg"] for p in points if not p["feasible"])
    monotone = not feas or not infeas or max(infeas) < min(feas)
    return {"required_kg": b, "result": f"{a / 1e3:.1f} to {b / 1e3:.1f} t", "points": points, "monotone": monotone}


def _summary(out: dict) -> dict:
    e = out["entry"]
    return {"outcome": out["outcome"], "reason": out["reason"][:300], "entry_status": e["status"],
            "entry_peak_q_end": e["peak_q_end"], "entry_miss_end": e["miss_end"], "entry_propellant": e["propellant_used_kg"],
            "propellant_left": out["propellant"]["left_kg"], "gate": out["gate"]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--separation", type=Path, default=None)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--site", choices=rd.SITES, default="burned",
                    help="burned: P21-01 (the scenario file, default); natural: P20-01 natural impact (P22-08)")
    a = ap.parse_args(argv)
    if a.separation:
        s = json.loads(a.separation.read_text())
        t0, y0 = s["t_separation"], np.array(s["y_booster_separation"][:7])
    else:
        t0, y0 = rc.separation_state(a.exe)
    cfg = rc.DOWNRANGE_FILE
    b0, tol = rc.booster_from_files(cfg), rc.tolerance_from_file(cfg)
    site, site_info = rd.nominal_site(a.exe, t0, y0, a.site)
    reserve = float(y0[6] - b0.dry)

    def run(prop: float, q: float, frac: float, dv: float = 0.0) -> dict:
        y = rc.with_mass(y0, b0.dry + prop)
        if dv:
            g = rc.ground_velocity_ecef(y, t0)
            lat, lon, _ = rc.geodetic(rc.eci_to_ecef(y[:3], t0))
            e, n, _ = rc.enu_axes(lat, lon)
            h = (g @ e) * e + (g @ n) * n
            y[3:6] += rc.ecef_to_eci(dv * h / np.linalg.norm(h), t0)
        return rc.run_cpp(a.exe, replace(b0, entry_fraction=frac), site, tol, t0, y, config=cfg, no_abort=True,
                          overrides={("limits", "q_limit_pa"): q})

    grid = tuple(reserve if g is None else g for g in PROPELLANT_GRID)

    def t1(combo):
        q, frac = combo
        r = scan_requirement(lambda p: (lambda o: (feasible(o), _summary(o)))(run(p, q, frac)), grid, TOLERANCE)
        return {"q_limit_pa": q, "entry_fraction": frac, **r}

    def t2(dv):
        o = run(reserve, 60e3, 0.30, dv)
        return {"speed_change_mps": dv, "feasible": feasible(o), **_summary(o)}

    combos = [(q, f) for q in Q_LIMITS for f in ENTRY_FRACTIONS]
    with ThreadPoolExecutor(a.jobs) as pool:
        t1_rows = list(pool.map(t1, combos))
        t2_rows = list(pool.map(t2, SPEED_CHANGES))
    a.out.mkdir(parents=True, exist_ok=True)
    label = ("ANALYSIS, HYPOTHETICAL: the ascent is NOT re-flown; results bound the need, not a design; "
             "approved P19/P20 guidance, not an optimum")
    (a.out / "trade.json").write_text(json.dumps({"label": label, "site": site_info, "reserve_kg": reserve,
                                                  "t1": t1_rows, "t2": t2_rows}, indent=1, default=str))
    lines = [f"# P21 trade study\n\n{label}\n", "## T1: return propellant needed at separation\n",
             "| q limit [kPa] | entry fraction | feasible propellant at separation | evaluations | single band to the top |", "|---|---|---|---|---|"]
    for r in t1_rows:
        lines.append(f"| {r['q_limit_pa'] / 1e3:.0f} | {r['entry_fraction']:.2f} | {r['result']} | {len(r['points'])} | "
                     f"{r['monotone']} |")
    lines += ["\n## T2: slower separation (99.3 t, 60 kPa, 30 %)\n", "| speed change [m/s] | feasible | outcome | entry |",
              "|---|---|---|---|"]
    for r in t2_rows:
        lines.append(f"| {r['speed_change_mps']:.0f} | {r['feasible']} | {r['outcome']} | {r['entry_status']}: "
                     f"q {r['entry_peak_q_end'] / 1e3:.0f} kPa, miss {r['entry_miss_end']:.0f} m |")
    (a.out / "trade.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

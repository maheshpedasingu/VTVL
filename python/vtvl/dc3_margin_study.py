"""DC-3: the margin plan over the whole landing window (owner's "Find the margin plan", 2026-12-06).

    python -m vtvl.dc3_margin_study --exe vtvl_orbit --rbc DIR --stage1 DIR --out DIR [--jobs 2] [--glide-original]

ANALYSIS, HYPOTHETICAL VEHICLE (E3). Stage 2 (S2-03 b) plans a second burn with the limits held back for the feedback
(MARGIN_LIMITS: 3.6 g, throttle 0.35 to 0.95, 6 deg/s, a 25 deg cone) and flies it, but only at three ignitions and
from three first guesses. Here every glide sample of the stage-1 window (and one either side) gets a margin plan from
seven first guesses at 20 nodes, refined to 40; each plan found is flown in the guided 6-DoF with tracking. Nothing is
adopted; every value is an UNRESOLVED placeholder.
"""
from __future__ import annotations

import argparse
import json
import subprocess
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from vtvl import landing_opt as L

CASE = "N2_t0.30_cut"     # --case; N2_t0.30_arms: the burn ends at the arms (landing_opt.ARMS_GATE_HEIGHT_M)
GUESS_FACTORS = (0.4, 0.6, 0.8, 1.0, 1.3, 1.6, 2.0)   # of the straight-line time to the gate (plan_burn uses 0.6, 1, 1.6)
LABEL = ("STUDY, HYPOTHETICAL VEHICLE (E3): DC-3's margin plan over the landing window; nothing adopted; every value "
         "UNRESOLVED")


def t_guesses(md: L.Model, t0: float, x0) -> tuple:
    d = np.linalg.norm(md.gate_eci(t0) - x0[:3])
    v = max(np.linalg.norm(x0[3:6] - np.cross(L.rc.OMEGA, x0[:3])), 1.0)
    base = 2.0 * d / v
    return tuple(min(max(base * k, 3.0), 150.0) for k in GUESS_FACTORS)


def one(item) -> dict:
    exe, vehicle, stage1, out, t_ig, extra, case = item
    global CASE
    CASE = case                          # passed explicitly: a spawned worker (Windows) does not inherit main's setting
    L.EXTRA_GUIDED = tuple(extra)
    from vtvl import booster6dof as b6
    c = next(x for x in L.CASES if x["case"] == CASE)
    body = b6.body_from_file()
    s = next(r for r in L.read_track(stage1 / "tracks" / f"{c['case']}.csv") if abs(r["t"] - t_ig) < 1e-6)
    b = L.case_booster(vehicle, c)
    from vtvl import rb_guided_study as G
    tol = L.rc.tolerance_from_file(G.SITES[c["site"]])
    site = L.case_site(exe, vehicle, c, b)
    md = L.margin_model(b, site, tol, s["axis"], body=body)
    rec = {"t": t_ig, "plan_found": False}
    p = L.plan_burn(md, s["t"], s["y"], nodes=20, t_guesses=t_guesses(md, s["t"], s["y"]))
    if p.ok:
        p40 = L.refine(md, p, L.NODES)
        if p40.ok:
            p = p40
    rec["plan_found"] = bool(p.ok)
    rec["violation"] = float(p.violation)
    if p.ok:
        rec["planned"] = {"nodes": p.nodes, "burn_time_s": p.T, "propellant_left_kg": float(p.x[-1, 6] - b.dry),
                          "binding": p.binding}
        f = out / f"margin_{t_ig:.3f}.csv"
        L.write_plan(p, f)
        r = subprocess.run(L.stage2_args(exe, vehicle, c, f), capture_output=True, text=True)
        o = json.loads(r.stdout)["recovery"]
        rec["flown"] = {k: o.get(k) for k in ("outcome", "reason", "feasible", "propellant", "flown", "gate", "control",
                                              "landing_plan")}
    print(f"t={t_ig:.1f}: plan {rec['plan_found']}; {(rec.get('flown') or {}).get('outcome')}", flush=True)
    return L.jsonable(rec)


def main(argv=None) -> int:
    from vtvl import rb_guided_study as G
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--rbc", type=Path, required=True)
    ap.add_argument("--stage1", type=Path, required=True, help="landing_opt's stage-1 folder for N2_t0.30_cut")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--case", default=CASE, choices=("N2_t0.30_cut", "N2_t0.30_arms"))
    ap.add_argument("--glide-original", action="store_true", help="fly RB-c's glide (as the stage-1 track, if it did)")
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    c = next(x for x in L.CASES if x["case"] == a.case)
    vehicle = G.vehicles(a.exe, [a.rbc / c["design"]])[c["design"]]
    row1 = json.loads((a.stage1 / "cases" / f"{c['case']}.json").read_text())
    w = row1["window"]
    ts = sorted(r["t"] for r in L.read_track(a.stage1 / "tracks" / f"{c['case']}.csv")
                if w["first_t"] - 0.51 <= r["t"] <= w["last_t"] + 0.51)
    extra = L.GLIDE_ORIGINAL if a.glide_original else ()
    with ProcessPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(one, [(a.exe, vehicle, a.stage1, a.out, t, extra, a.case) for t in ts]))
    (a.out / "margin_study.json").write_text(json.dumps({"label": LABEL, "case": a.case, "window": w, "rows": rows}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Phase RB-c, part 2: studies of the guided 6-DoF booster return (docs/specs/RB_6DOF_BOOSTER_RECOVERY.md,
RB-09; docs/reports/RB_c_GUIDED_PART1.md). ANALYSIS, HYPOTHETICAL VEHICLES (E3); all body, aerodynamic,
actuator and glide values are UNRESOLVED placeholders.

  grid         the P21 grid (q limit 60, 80, 100, 120 kPa x entry fraction 0.30, 0.50, 0.70) for each
               vehicle and site. q limits above the H2 value (60 kPa) are NOT feasible under H2: they show
               the limit a feasible return would need (as in P21).
  sensitivity  one placeholder at a time on the given cases: fin area, centre of pressure, landing engine
               fraction, glide cap.

    python -m vtvl.rb_guided_study --exe PATH --out DIR [--jobs N] [--study grid|sensitivity|both]
        [--candidates DIR ...]   Phase A candidate folders (vehicle.toml, separation.json); the baseline is always included

Writes DIR/rb_guided_study.json and DIR/rb_guided_study.md (generated: archive outside the repository).
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

from vtvl import ascent
from vtvl import booster6dof as b6
from vtvl import recovery as rc
from vtvl.resize_restage import booster_for

Q_LIMITS = (60e3, 80e3, 100e3, 120e3)          # P21 grid
ENTRY_FRACTIONS = (0.30, 0.50, 0.70)
H2_Q_LIMIT = 60e3
SITES = {"downrange": rc.DOWNRANGE_FILE, "launch": rc.RECOVERY_FILE}
SENSITIVITY = {                                 # one at a time, from the placeholder file's values
    "fin area x2 (8 m^2)": {"fin_area": 8.0},
    "fin area x4 (16 m^2)": {"fin_area": 16.0},
    "centre of pressure 45 m": {"x_cp": 45.0},
    "centre of pressure 32 m": {"x_cp": 32.0},
    "landing fraction 0.20": {"landing_fraction": 0.20},
    "landing fraction 0.30": {"landing_fraction": 0.30},
    "no glide": {"no_glide": True},
}
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLES (E3): 6-DoF guided return; placeholder aerodynamics, actuators and glide "
         "(UNRESOLVED); q limits above 60 kPa are outside H2; reaching the approach gate is not capture")


def body_act_args(body: b6.Body, act: b6.Actuation) -> list[str]:
    return ["--body6", repr(body.length), repr(body.x_cg_dry), repr(body.propellant_density),
            "--aero6", repr(body.ca.value[0]), repr(body.cn_alpha.value[0]), repr(body.x_cp.value[0]),
            "--control6", repr(act.control_period), repr(act.wn), repr(act.zeta), repr(act.rcs_torque_max),
            "--gimbal6", repr(act.gimbal_limit_deg), repr(act.gimbal_rate_deg_s), repr(act.gimbal_tau),
            "--fins6", repr(act.fin_area), repr(act.fin_cn_delta), repr(act.fin_x), repr(act.fin_limit_deg),
            repr(act.fin_rate_deg_s), repr(act.fin_tau), repr(act.fin_hinge_arm)]


def vehicles(exe: Path, candidates: list[Path]) -> dict:
    """name -> (t0, y0, AscentVehicle)."""
    t0, y0 = rc.separation_state(exe)
    out = {"baseline": (t0, list(y0), ascent.vehicle_from_file())}
    for d in candidates:
        s = json.loads((d / "separation.json").read_text())
        out[d.name] = (s["t_separation"], s["y_booster_separation"][:7], ascent.vehicle_from_file(d / "vehicle.toml"))
    return out


def run_case(exe: Path, vehicle: tuple, site: str, q_limit: float = H2_Q_LIMIT, entry_fraction: float | None = None,
             fin_area: float | None = None, x_cp: float | None = None, landing_fraction: float | None = None,
             no_glide: bool = False, throttle_min: float | None = None, extra: tuple = ()) -> dict:
    """extra: options appended to the flight (("--glide6-original",) for RB-c's glide, before G-A1/G-A2)."""
    t0, y0, veh = vehicle
    cfg = SITES[site]
    b = booster_for(veh, cfg)
    if entry_fraction is not None:
        b = replace(b, entry_fraction=entry_fraction)
    if landing_fraction is not None:
        b = replace(b, landing_fraction=landing_fraction)
    if throttle_min is not None:                # DC-2: global, as in the model (identical engines)
        b = replace(b, throttle_min=throttle_min)
    body, act = b6.body_from_file(), b6.actuation_from_file()
    if fin_area is not None:
        act = replace(act, fin_area=fin_area)
    if x_cp is not None:
        body = replace(body, x_cp=b6.Table((0.0,), (x_cp,)))
    args = rc.cpp_args(b, rc.site_from_file(cfg), rc.tolerance_from_file(cfg), t0, y0, config=cfg,
                       overrides={("limits", "q_limit_pa"): q_limit}) + body_act_args(body, act) + ["--guided6"]
    if no_glide:
        args.append("--no-glide6")
    args += list(extra)
    r = subprocess.run([str(exe), *args], capture_output=True, text=True)
    try:
        o = json.loads(r.stdout)["recovery"]
    except (json.JSONDecodeError, KeyError):
        return {"outcome": "ERROR", "reason": (r.stdout + r.stderr)[:300], "feasible": False}
    keep = ("outcome", "reason", "feasible", "entry_status", "t_end", "propellant", "flown", "glide", "gate", "control")
    return {k: o.get(k) for k in keep}


def summary(o: dict) -> str:
    if o.get("outcome") == "ERROR":
        return "error"
    s = "**GATE**" if o["feasible"] else o["outcome"].replace("_", " ").lower()
    return f"{s}; entry {o['entry_status'].lower()}; q {o['flown']['peak_q'] / 1e3:.0f} kPa"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument("--study", choices=("grid", "sensitivity", "both"), default="both")
    ap.add_argument("--candidates", type=Path, nargs="*", default=[])
    ap.add_argument("--sites", nargs="*", default=list(SITES))
    ap.add_argument("--sensitivity-cases", nargs="*", default=None, help="VEHICLE:SITE pairs (default: every vehicle, every site)")
    a = ap.parse_args(argv)
    vs = vehicles(a.exe, a.candidates)
    jobs = []
    if a.study in ("grid", "both"):
        jobs += [("grid", v, s, {"q_limit": q, "entry_fraction": f}) for v in vs for s in a.sites
                 for q in Q_LIMITS for f in ENTRY_FRACTIONS]
    if a.study in ("sensitivity", "both"):
        pairs = [tuple(p.split(":")) for p in a.sensitivity_cases] if a.sensitivity_cases else [(v, s) for v in vs for s in a.sites]
        jobs += [("sensitivity", v, s, {"_name": n, **kw}) for v, s in pairs for n, kw in SENSITIVITY.items()]
    with ThreadPoolExecutor(a.jobs) as pool:
        res = list(pool.map(lambda j: run_case(a.exe, vs[j[1]], j[2], **{k: v for k, v in j[3].items() if k != "_name"}), jobs))
    rows = [{"study": j[0], "vehicle": j[1], "site": j[2], **{k: v for k, v in j[3].items()}, **r} for j, r in zip(jobs, res)]
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "rb_guided_study.json").write_text(json.dumps({"label": LABEL, "rows": rows}, indent=1, default=str))
    md = ["# Phase RB-c part 2: guided 6-DoF studies", "", LABEL, ""]
    if any(r["study"] == "grid" for r in rows):
        md += ["## P21 grid (cell: outcome; entry burn; flown peak q)", ""]
        for v in vs:
            for s in a.sites:
                md += [f"### {v}, {s} site", "", "| q limit \\ entry fraction | " + " | ".join(f"{f:.2f}" for f in ENTRY_FRACTIONS) + " |",
                       "|---|" + "---|" * len(ENTRY_FRACTIONS)]
                for q in Q_LIMITS:
                    cells = [summary(next(r for r in rows if r["study"] == "grid" and r["vehicle"] == v and r["site"] == s
                                          and r["q_limit"] == q and r["entry_fraction"] == f)) for f in ENTRY_FRACTIONS]
                    md.append(f"| {q / 1e3:.0f} kPa{' (H2)' if q == H2_Q_LIMIT else ''} | " + " | ".join(cells) + " |")
                md.append("")
    sens = [r for r in rows if r["study"] == "sensitivity"]
    if sens:
        md += ["## Placeholder sensitivity (H2 limit 60 kPa, entry fraction 0.30)", "",
               "| Vehicle | Site | Change | Result | Max alpha [deg] | Impact from site [km] | Propellant left [t] | Reason |",
               "|---|---|---|---|---|---|---|---|"]
        for r in sens:
            g = r.get("glide") or {}
            md.append(f"| {r['vehicle']} | {r['site']} | {r['_name']} | {summary(r)} | {g.get('max_alpha_cmd_deg', 0):.1f} | "
                      f"{g.get('impact_distance_m', 0) / 1e3:.2f} | {(r.get('propellant') or {}).get('left_kg', 0) / 1e3:.1f} | "
                      f"{(r.get('reason') or '')[:80]} |")
    (a.out / "rb_guided_study.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    feasible = [r for r in rows if r.get("feasible")]
    print(f"{len(rows)} runs, {len(feasible)} reach the gate with the entry objectives met")
    for r in feasible:
        print("  FEASIBLE:", r["study"], r["vehicle"], r["site"], {k: r.get(k) for k in ("q_limit", "entry_fraction", "_name")})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

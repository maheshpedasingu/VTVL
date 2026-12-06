"""DC-5c: TLI execution errors, navigation knowledge errors and three mid-course corrections; the dispersed
campaign and the hand-over to DC-6 (docs/specs/DC5_LUNAR_MISSION_FLOWN.md, DC5-04 to DC5-08; approved 2026-11-30).
ANALYSIS, HYPOTHETICAL VEHICLE (E3): true states, 3-DoF, G3. Navigation is a stated knowledge-error model, not a
filter. Every error value is an UNRESOLVED placeholder approved for this study.

Each run (run 0 is error-free):
  1. The DC-5b burn vector with execution errors (magnitude 0.1 %, pointing 0.1 deg per transverse axis; 1-sigma),
     flown as a finite burn (`tliburn --fly`), from the DC-5a coasting state.
  2. Coast to MCC-1 (cutoff + 6 h; DC5-04 as amended 2026-11-30, was 24 h), MCC-2 (nominal perilune + 12 h), MCC-3 (nominal entry - 12 h): the planned
     times of the error-free run.
  3. At each: the estimated state = true + knowledge errors (1 km and 0.1 m/s per axis, 1-sigma, drawn afresh);
     the correction solved from the ESTIMATE (`vtvl_orbit mcc`, minimum norm on the requirements); skipped below
     0.1 m/s; otherwise executed impulsively on the TRUE state with its own execution errors, and the mass reduced
     by the rocket equation at 375 s.
  4. The true outcome: perilune (from the state after MCC-1), entry interface (after MCC-3) with the ENT-01
     corridor for that entry.
Criteria (DC5-06): entry inside its corridor; unbound perilune; perilune altitude >= 50 km; total correction dv
<= the allowance (DC4-06-A1: 200 m/s); propellant at entry >= the S-05 reserve. A failed criterion is reported by name; none is relaxed.

    python -m vtvl.dc5c_campaign --exe PATH --dc5b DIR/dc5b_burn.json --out DIR [--runs 200] [--jobs N] [--seed 20261130]
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from vtvl import dc5a_timing as t5
from vtvl import dc5b_burn as b5

G0 = 9.80665
SEED = 20261130
RUNS = 200                         # DC5-05 (UNRESOLVED)
TLI_MAG_SIGMA = 1e-3               # DC5-04: 0.1 % (1-sigma)
POINT_SIGMA_DEG = 0.1              # DC5-04: per transverse axis (1-sigma)
NAV_POS_SIGMA = 1000.0             # DC5-04: m per axis (1-sigma)
NAV_VEL_SIGMA = 0.1                # DC5-04: m/s per axis (1-sigma)
MCC_SKIP = 0.1                     # DC5-04: m/s
MCC1_HOURS = 6.0                   # DC5-04 as amended 2026-11-30 (was 24 h); after the TLI cutoff (UNRESOLVED)
MCC_ISP = 375.0
PERILUNE_MIN = 50e3                # DC5-06 (UNRESOLVED)
MCC_ALLOWANCE = 200.0              # DC4-06-A1 (2026-12-01; was 50)
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLE (E3): DC-5c dispersed lunar free return; true states, 3-DoF, G3; "
         "navigation as a stated knowledge-error model (not a filter); all error values, the schedule, the skip "
         "threshold, the perilune minimum and the run count are UNRESOLVED placeholders")


# --- Errors (independent of the C++) ---------------------------------------------------------------------------

def draws(run: int, seed: int = SEED) -> dict:
    """All random numbers of one run, from its own stream (deterministic, independent of the run order)."""
    if run == 0:
        z = np.zeros
        return {"tli_mag": 0.0, "tli_point": z(2), "nav": z((3, 6)), "exec_mag": z(3), "exec_point": z((3, 2))}
    g = np.random.default_rng([seed, run])
    return {"tli_mag": g.normal(0.0, TLI_MAG_SIGMA), "tli_point": g.normal(0.0, math.radians(POINT_SIGMA_DEG), 2),
            "nav": np.column_stack([g.normal(0.0, NAV_POS_SIGMA, (3, 3)), g.normal(0.0, NAV_VEL_SIGMA, (3, 3))]),
            "exec_mag": g.normal(0.0, TLI_MAG_SIGMA, 3),
            "exec_point": g.normal(0.0, math.radians(POINT_SIGMA_DEG), (3, 2))}


def transverse(u):
    """Two unit vectors perpendicular to u and to each other."""
    u = np.asarray(u, float) / np.linalg.norm(u)
    a = np.array([1.0, 0.0, 0.0]) if abs(u[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    p1 = np.cross(u, a)
    p1 /= np.linalg.norm(p1)
    return p1, np.cross(u, p1)


def executed(dv, mag_err: float, point_err) -> np.ndarray:
    """The burn delivered: magnitude scaled by (1 + mag_err), direction turned by the two transverse angles."""
    dv = np.asarray(dv, float)
    n = np.linalg.norm(dv)
    if n == 0.0:
        return dv.copy()
    u = dv / n
    p1, p2 = transverse(u)
    d = u + math.tan(point_err[0]) * p1 + math.tan(point_err[1]) * p2
    return (1.0 + mag_err) * n * d / np.linalg.norm(d)


# --- The C++ programs ------------------------------------------------------------------------------------------

def _f(xs):
    """Numbers as the C++ reads them (repr of a Python float; NumPy 2 would print np.float64(...))."""
    return [repr(float(x)) for x in xs]


def _run(exe: Path, *args) -> dict:
    p = subprocess.run([str(exe), *map(str, args)], capture_output=True, text=True)
    try:
        return json.loads(p.stdout)
    except json.JSONDecodeError:
        raise RuntimeError(f"{args[0]}: {(p.stdout + p.stderr)[:300]}")


def fly_tli(exe: Path, epoch: dt.datetime, r, v, m0: float, w, trace: Path | None = None) -> dict:
    """trace: also write the flown burn's states (every 1 s, `--fly-trace`, SEP-05) to this CSV."""
    sec = epoch.second + epoch.microsecond / 1e6
    o = _run(exe, "tliburn", epoch.year, epoch.month, epoch.day, epoch.hour, epoch.minute, repr(sec), "--tli-state",
             *_f(r), *_f(v), "--mass", repr(float(m0)), "--g3", t5.MOON_FILE, t5.SUN_FILE,
             "--fly", *_f(w), *(["--fly-trace", str(trace)] if trace else []))["fly"]
    if not o["ok"]:
        raise RuntimeError("TLI burn: " + o["error"])
    return o


def coast(exe: Path, r, v, tdb0: float, dt_s: float) -> tuple[list, list]:
    s = t5.propagate_g3(exe, [float(x) for x in r], [float(x) for x in v], float(tdb0), [float(dt_s)])[0]
    return s["r"], s["v"]


def _site_args(site):
    return [] if site is None else ["--site", *(repr(float(x)) for x in site)]


def solve(exe: Path, tdb: float, r, v, before: bool, aim: tuple | None = None, site: tuple | None = None,
          cross_only: bool = False, perilune_m: float | None = None) -> dict:
    extra = ([] if before else ["--after-perilune"]) + _site_args(site) + (["--site-cross-only"] if site and cross_only else [])
    if site and cross_only and perilune_m is not None:   # DC6-03-A1: the nominal return's own perilune altitude
        extra += ["--perilune", repr(float(perilune_m))]
    if aim is not None:
        extra += ["--aim", repr(float(aim[0])), *_f(aim[1])]
    return _run(exe, "mcc", repr(float(tdb)), "--state", *_f(r), *_f(v), *extra, "--g3", t5.MOON_FILE,
                t5.SUN_FILE)


def evaluate(exe: Path, tdb: float, r, v, before: bool, site: tuple | None = None) -> dict:
    extra = ([] if before else ["--after-perilune"]) + _site_args(site)
    return _run(exe, "evaluate", repr(float(tdb)), "--state", *_f(r), *_f(v), *extra, "--g3", t5.MOON_FILE,
                t5.SUN_FILE)["outcome"]


# --- One run ----------------------------------------------------------------------------------------------------

def nominal(d5b: dict, exe: Path | None = None, mcc1_s: float = MCC1_HOURS * 3600.0) -> dict:
    """The plan from the error-free run: the burn vector, the correction times (from the cutoff) and, with `exe`,
    the aim points: the nominal positions 12 h before the perilune (MCC-1), at MCC-3 (MCC-2) and 1 h before the
    entry (MCC-3), used only as first guesses when an uncorrected trajectory cannot be evaluated."""
    f = d5b["cpp"]["finite"]
    epoch = dt.datetime.fromisoformat(d5b["tli_epoch"])
    t_mcc = [mcc1_s, f["perilune"]["t_s"] + 12 * 3600.0, f["entry"]["t_s"] - 12 * 3600.0]
    out = {"epoch": epoch, "m0": d5b["mass_at_ignition_kg"], "w": f["w"], "t_mcc": t_mcc, "aims": [None, None, None],
           "perilune_m": f["perilune"]["altitude_m"]}
    if exe is not None:
        tdb_cut = t5.tdb_s(epoch) + f["burn"]["t_cutoff"]
        ta = [f["perilune"]["t_s"] - 12 * 3600.0, t_mcc[2], f["entry"]["t_s"] - 3600.0]
        sam = t5.propagate_g3(exe, f["burn"]["end"]["r"], f["burn"]["end"]["v"], tdb_cut, ta)
        out["aims"] = [(tdb_cut + t, s["r"]) for t, s in zip(ta, sam)]
    return out


def one_run(exe: Path, run: int, nom: dict, tli_state: dict, seed: int = SEED, site: tuple | None = None,
            site_from: int = 0, cross_only: bool = False) -> dict:
    """One run. `site` (DC-6a: LAT_DEG, LON_DEG, DOWNRANGE_KM) re-aims the corrections from MCC-(site_from + 1) on
    at a site; the earlier ones keep DC-5c's targets. site=None is DC-5c."""
    e = draws(run, seed)
    w = executed(nom["w"], e["tli_mag"], e["tli_point"])
    f = fly_tli(exe, nom["epoch"], tli_state["r"], tli_state["v"], nom["m0"], w)
    tdb_cut = f["tli_tdb_s"] + f["t_cutoff"]
    m = f["m_end"]
    r, v = f["end"]["r"], f["end"]["v"]
    t_prev = 0.0
    mccs, peri = [], None
    for k, t_k in enumerate(nom["t_mcc"]):
        before = k == 0
        r, v = coast(exe, r, v, tdb_cut + t_prev, t_k - t_prev)
        t_prev = t_k
        est_r = [float(x) for x in np.asarray(r) + e["nav"][k, :3]]
        est_v = [float(x) for x in np.asarray(v) + e["nav"][k, 3:]]
        c = solve(exe, tdb_cut + t_k, est_r, est_v, before, nom["aims"][k], site if k >= site_from else None,
                  cross_only, nom.get("perilune_m"))
        cmd = np.asarray(c["dv"], float)
        rec = {"mcc": k + 1, "t_s": t_k, "solver_converged": c["converged"], "solver_message": c["message"],
               "used_aim": c.get("used_aim", False),
               "commanded": float(np.linalg.norm(cmd)), "skipped": bool(np.linalg.norm(cmd) < MCC_SKIP),
               "state_before": {"r": [float(x) for x in r], "v": [float(x) for x in v]}, "mass_before_kg": m}
        if not rec["skipped"]:
            act = executed(cmd, e["exec_mag"][k], e["exec_point"][k])
            v = [float(x) for x in np.asarray(v) + act]
            m *= math.exp(-float(np.linalg.norm(act)) / (MCC_ISP * G0))
            rec["executed"] = float(np.linalg.norm(act))
            rec["dv_executed"] = [float(x) for x in act]
        else:
            rec["executed"] = 0.0
            rec["dv_executed"] = [0.0, 0.0, 0.0]
        mccs.append(rec)
        if before:   # the true perilune after MCC-1 (no burn between MCC-1 and the perilune)
            peri = evaluate(exe, tdb_cut + t_k, r, v, True)
    fin = evaluate(exe, tdb_cut + t_prev, r, v, False, site)
    total = sum(x["executed"] for x in mccs)
    out = {"run": run, "tli_dv_executed": float(np.linalg.norm(w)), "tli_mag_err": float(e["tli_mag"]),
           "tli": {"tdb_s": f["tli_tdb_s"], "t_cutoff": f["t_cutoff"], "m_end": f["m_end"], "end": f["end"]},
           "tli_point_err_deg": [math.degrees(a) for a in e["tli_point"]], "mccs": mccs, "mcc_total": total,
           "mass_at_entry_kg": m, "propellant_at_entry_kg": m - b5.DRY_KG,
           "perilune_altitude_m": peri["perilune"]["altitude_m"] if peri and peri["perilune"]["found"] else None,
           "perilune_energy": peri["perilune"]["energy"] if peri and peri["perilune"]["found"] else None,
           "entry_reached": fin["entry"]["reached"], "entry_fpa_deg": fin["entry"]["fpa_deg"],
           "entry_speed": fin["entry"]["speed"], "entry_state": fin["entry"]["state"],
           "entry_tdb_s": tdb_cut + t_prev + fin["entry"]["t_s"],
           "corridor": [fin.get("corridor", {}).get("steep_deg"), fin.get("corridor", {}).get("shallow_deg")],
           "accepted": bool(fin.get("accepted", False))}
    if site is not None:   # DC-6a: where the site lies from the actual entry (target: on the track, DOWNRANGE_KM)
        out["site_along_m"] = fin["site"]["along_m"] if fin.get("site") else None
        out["site_cross_m"] = fin["site"]["cross_m"] if fin.get("site") else None
    out["failed"] = criteria(out)
    return out


def criteria(r: dict) -> list[str]:
    """The names of the DC5-06 criteria a run fails (empty: it passes)."""
    f = []
    if not (r["entry_reached"] and r["accepted"]):
        f.append("entry outside its corridor" if r["entry_reached"] else "no entry")
    if r["perilune_energy"] is None or not r["perilune_energy"] > 0.0:
        f.append("lunar pass not unbound")
    if r["perilune_altitude_m"] is None or not r["perilune_altitude_m"] >= PERILUNE_MIN:
        f.append("perilune below 50 km")
    if not r["mcc_total"] <= MCC_ALLOWANCE:
        f.append(f"corrections over the {MCC_ALLOWANCE:g} m/s allowance")
    if not r["propellant_at_entry_kg"] >= b5.RESERVE_KG:
        f.append("propellant at entry below the reserve")
    return f


def summary(rows: list[dict]) -> dict:
    disp = [r for r in rows if r["run"] > 0]
    q = lambda xs: {"mean": float(np.mean(xs)), "p50": float(np.percentile(xs, 50)), "p99": float(np.percentile(xs, 99)),
                    "max": float(np.max(xs)), "min": float(np.min(xs))}
    return {"runs": len(disp), "passed": sum(1 for r in disp if not r["failed"]),
            "failures": {k: sum(1 for r in disp if k in r["failed"]) for k in
                         sorted({x for r in disp for x in r["failed"]})},
            "mcc_total": q([r["mcc_total"] for r in disp]),
            "mcc": [q([r["mccs"][k]["executed"] for r in disp]) for k in range(3)],
            "skipped": [sum(1 for r in disp if r["mccs"][k]["skipped"]) for k in range(3)],
            "solver_not_converged": [sum(1 for r in disp if not r["mccs"][k]["solver_converged"]) for k in range(3)],
            "used_aim": [sum(1 for r in disp if r["mccs"][k].get("used_aim")) for k in range(3)],
            "entry_fpa_deg": q([r["entry_fpa_deg"] for r in disp if r["entry_reached"]]),
            "entry_fpa_error_abs_deg": q([abs(r["entry_fpa_deg"] + 6.5) for r in disp if r["entry_reached"]]),
            "perilune_altitude_m": q([r["perilune_altitude_m"] for r in disp if r["perilune_altitude_m"] is not None]),
            "propellant_at_entry_kg": q([r["propellant_at_entry_kg"] for r in disp]),
            "entry_time_spread_s": q([r["entry_tdb_s"] - rows[0]["entry_tdb_s"] for r in disp])}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--dc5b", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--runs", type=int, default=RUNS)
    ap.add_argument("--jobs", type=int, default=max(1, os.cpu_count() or 1))
    ap.add_argument("--seed", type=int, default=SEED)
    ap.add_argument("--mcc1-hours", type=float, default=MCC1_HOURS,
                    help="MCC-1 time after the cutoff (DC5-04 as amended: 6 h; other values are a SENSITIVITY)")
    a = ap.parse_args(argv)
    rdir = a.out / "runs"
    rdir.mkdir(parents=True, exist_ok=True)
    d5b = json.loads(a.dc5b.read_text())
    nom = nominal(d5b, a.exe, a.mcc1_hours * 3600.0)
    st = d5b["tli_state"]   # the coasting state at the impulsive TLI time (DC-5b output)

    def work(i):
        f = rdir / f"run_{i:04d}.json"
        if f.exists():   # a stored flight; its verdict is re-derived so it follows the current criteria
            row = json.loads(f.read_text())
            row["failed"] = criteria(row)
            return row
        row = one_run(a.exe, i, nom, st, a.seed)
        f.write_text(json.dumps(row))
        return row

    with ThreadPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(work, range(a.runs + 1)))
    out = {"label": LABEL if a.mcc1_hours == MCC1_HOURS else LABEL + f"; SENSITIVITY: MCC-1 at cutoff + {a.mcc1_hours:g} h",
           "seed": a.seed, "mcc1_hours": a.mcc1_hours, "summary": summary(rows), "error_free": rows[0],
           "handover": {"error_free": {"entry_tdb_s": rows[0]["entry_tdb_s"], "state": rows[0]["entry_state"],
                                       "fpa_deg": rows[0]["entry_fpa_deg"], "speed": rows[0]["entry_speed"],
                                       "mass_kg": rows[0]["mass_at_entry_kg"]},
                        "dispersed": [{"run": r["run"], "entry_tdb_s": r["entry_tdb_s"], "state": r["entry_state"],
                                       "fpa_deg": r["entry_fpa_deg"], "speed": r["entry_speed"],
                                       "mass_kg": r["mass_at_entry_kg"], "failed": r["failed"]} for r in rows[1:]]},
           "failed_runs": [{"run": r["run"], "failed": r["failed"]} for r in rows if r["failed"]]}
    (a.out / "dc5c_campaign.json").write_text(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

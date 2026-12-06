"""DC-6e: the mission flown again at the refuelled mass, end to end (docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md, DC-6e
of amendment DC4-06-A2; the owner's answers of 2026-12-02: "65,702 kg, guidance knows (Recommended)" and "All three,
DC-4c per longitude (Recommended)"). ANALYSIS, HYPOTHETICAL VEHICLE (E3); every value an UNRESOLVED placeholder.

For each tower longitude (0, 330 and 225 deg), from DC-4c's plan for it (`dc4c_campaign --lon`):
  1. The return: DC-6a's dispersed campaign (DC-5c's errors; corrections aimed at the site as DC6-03-A1 from the
     second correction on, the first keeping DC-5c's target, DC6-03-A2), otherwise unchanged,
     from DC-4c's TLI state at DC-4c's refuelled mass before TLI (filled to DC-6's own arrival plus 20 t at the
     entry interface, DC4-06-A3): the error-free run and 200 dispersed runs.
  2. The entry, descent and capture: DC-6c and DC-6d as official (45 deg/s bank rate, the aim uprange by the fall's drift
     and calibrated by the longitude's own error-free run, DC-1's gate, the capture at the arriving mass with
     propellant), with one change: the entry's ballistic coefficient scales with each run's entry mass,
     300 kg/m^2 at 65,702 kg (DC-6's error-free 0 deg entry mass), flown and predicted by the guidance alike.
The DC-6d campaign drivers are called unchanged (the return's handovers in DC-6a's campaign format).

    python -m vtvl.dc6e_campaign --exe PATH --tower-exe PATH --sweep FILE --dc4c DIR --out DIR [--runs 200] [--jobs N]

Writes DIR/dc6e_return.json (the returns, DC-6a's format), DIR/dc6c_descent_dc1_gate.json and DIR/dc6d_catch.json (as
DC-6d), and DIR/dc6e_campaign.json (the summary) (generated: outside the repository).
"""
from __future__ import annotations

import argparse
import json
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from vtvl import dc5c_campaign as c
from vtvl import dc6a_campaign as a6
from vtvl import dc6c_descent as d6
from vtvl import dc6d_catch as k6

LONS = (0.0, 330.0, 225.0)
# DC6-06-A2 (2026-12-03; answer "Adopt S4, rerun DC-6e (Recommended)"): the landing burn aims 30 m above DC-1's gate,
# then a settle segment brings the spacecraft to rest at the gate with the thrust within 2 deg of vertical, ending
# within 0.5 m (horizontal and vertical), 0.2 m/s across, 0.3 m/s vertical and 1 deg of tilt. UNRESOLVED placeholders.
SETTLE = (30.0, 2.0)
SETTLE_TOL = (0.5, 0.5, 0.2, 0.3, 1.0)
# DC6-06-A3 (2026-12-03; answer "Adopt F1, rerun DC-6e (Recommended)"): the settle law uses at least 1 s as its time to
# go, so its gains do not grow without bound in the last steps (which left runs at rest on the gate but tilted 1.1 to
# 2 deg). UNRESOLVED placeholder.
SETTLE_TGO_FLOOR_S = 1.0
# DC6-03-A2 (2026-12-03; answer "Adopt the correction fix only (Recommended)"): the first mid-course correction (6 h
# after the TLI) keeps DC-5c's target; the later ones aim at the tower (cross-track, DC6-03-A1). With the tower already
# aimed at from the first correction, a band of TLI over-burns (+0.06 to +0.10 %) made the solver converge on an
# expensive solution (150 to 158 m/s) arriving 2 to 4 hours late, beyond the entry guidance's reach.
SITE_FROM = 1
# DC6-06-A4 (2026-12-05; answer "Adopt and rerun (Recommended)"): the landing burn and the settle laws in their
# terminal-acceleration form: each ends with the thrust vertical (a = 12 ZEM/tgo^2 - 6 ZEV/tgo - g). With the ZEM/ZEV
# laws, burns that ended near hover left the settle unable to finish within 1 deg of upright, and how many did so
# followed the aim's calibration (DC-6e 539 or 581 of 600).
SETTLE_TERMINAL_VERTICAL = True
BURN_TERMINAL_VERTICAL = True
BETA_REF_KG = 65_701.98261997015   # DC-6's error-free 0 deg entry mass (dc6a_campaign, lon 0, run 0)
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLE (E3): DC-6e end to end at the refuelled mass (DC-4c per longitude, filled to "
         "DC-6's arrival + 20 t at entry); DC-6a's dispersed return, DC-6c/6d's entry, descent and capture unchanged except "
         "the entry's ballistic coefficient = 300 kg/m^2 x entry mass / 65,702 kg (vehicle and guidance), and the final "
         "upright settle to rest at DC-1's gate (DC6-06-A2: 30 m, thrust within 2 deg, end box 0.5 m, 0.2/0.3 m/s, 1 deg; "
         "DC6-06-A3: its law's time to go at least 1 s; DC6-06-A4: the burn and settle laws end with the thrust vertical); "
         "the first mid-course correction on DC-5c's target (DC6-03-A2); CAP-8-A1 (a late swing <= 0.02 deg/s passes); "
         "every value UNRESOLVED")


def plan(dc4c: Path, lon: float) -> dict:
    f = dc4c / ("dc4c_campaign.json" if lon == 0.0 else f"dc4c_campaign_{lon:g}.json")
    d = json.loads(f.read_text())
    ch = next(t for t in d["tried"] if t["day"] == d["chosen_day"])
    return {"row": ch["row"], "m0": ch["fill"]["m_before_tli_kg"], "launch_utc": ch["launch_utc"], "tli_epoch": ch["tli_epoch"],
            "fill": ch["fill"], "ledger": ch["ledger"], "file": str(f)}


def returns(exe: Path, dc4c: Path, out: Path, runs: int, jobs: int) -> dict:
    results = {}
    for lon in LONS:
        p = plan(dc4c, lon)
        row = {**p["row"], "lon": lon}
        d5b, site = a6.nominal_for(exe, row, p["m0"])
        nom = c.nominal(d5b, exe)
        rdir = out / f"lon_{int(lon):03d}"
        rdir.mkdir(parents=True, exist_ok=True)

        def work(i):
            f = rdir / f"run_{i:04d}.json"
            if f.exists():
                r = json.loads(f.read_text())
                r["failed"] = c.criteria(r)
                return r
            r = c.one_run(exe, i, nom, d5b["tli_state"], c.SEED, site, SITE_FROM, True)
            f.write_text(json.dumps(r))
            return r

        with ThreadPoolExecutor(jobs) as pool:
            rows = list(pool.map(work, range(runs + 1)))
        summ = c.summary(rows)
        results[str(int(lon))] = {"site": site, "launch_utc": p["launch_utc"], "tli_epoch": d5b["tli_epoch"],
                                  "m_before_tli_kg": p["m0"], "dc4c": p["file"], "summary": summ, "error_free": rows[0],
                                  "failed_runs": [{"run": r["run"], "failed": r["failed"]} for r in rows if r["failed"]],
                                  "handover": [{"run": r["run"], "entry_tdb_s": r["entry_tdb_s"], "state": r["entry_state"],
                                                "fpa_deg": r["entry_fpa_deg"], "speed": r["entry_speed"],
                                                "mass_kg": r["mass_at_entry_kg"], "site_along_m": r.get("site_along_m"),
                                                "site_cross_m": r.get("site_cross_m"), "failed": r["failed"]} for r in rows]}
    return {"label": LABEL, "seed": c.SEED, "site_from": SITE_FROM, "cross_only": True, "lons": results}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--tower-exe", type=Path, required=True)
    ap.add_argument("--sweep", type=Path, required=True, help="DC-6a sweep (read by the DC-6c driver; its rows are skipped)")
    ap.add_argument("--dc4c", type=Path, required=True, help="the directory of DC-4c's plans for 0, 330 and 225 deg")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--runs", type=int, default=c.RUNS)
    ap.add_argument("--jobs", type=int, default=max(1, os.cpu_count() or 1))
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    rf = a.out / "dc6e_return.json"
    if not rf.exists():
        rf.write_text(json.dumps(returns(a.exe, a.dc4c, a.out, a.runs, a.jobs), indent=1))
    ret = json.loads(rf.read_text())
    d6.BETA_REF_KG = BETA_REF_KG
    d6.SETTLE, d6.SETTLE_TOL, d6.SETTLE_TGO_FLOOR_S = SETTLE, SETTLE_TOL, SETTLE_TGO_FLOOR_S
    d6.SETTLE_TERMINAL_VERTICAL, d6.BURN_TERMINAL_VERTICAL = SETTLE_TERMINAL_VERTICAL, BURN_TERMINAL_VERTICAL
    k6.main(["--tower-exe", str(a.tower_exe), "--exe", str(a.exe), "--sweep", str(a.sweep), "--campaign", str(rf),
             "--out", str(a.out), "--jobs", str(a.jobs), "--skip-sweep"])
    caught = json.loads((a.out / "dc6d_catch.json").read_text())
    rows = caught["rows"]
    summ = {}
    settle = {}
    for lon, x in ret["lons"].items():
        lr = [r for r in rows if r["kind"] == "campaign" and r["lon"] == float(lon)]
        disp = [r for r in lr if r["run"] > 0]
        betas = [r["ballistic_coefficient"] for r in disp if r.get("ballistic_coefficient")]
        sp = [r["settle_propellant"] for r in disp if not r["failed"] and r.get("settle_propellant") is not None]
        settle[lon] = {"propellant_kg": {"p50": float(np.median(sp)), "max": float(np.max(sp))} if sp else None,
                       "missed": sum(1 for r in disp if (r.get("reason") or "").startswith("settle"))}
        summ[lon] = {"return": x["summary"], "m_before_tli_kg": x["m_before_tli_kg"],
                     "error_free_entry_propellant_kg": x["error_free"]["propellant_at_entry_kg"],
                     "catch": caught["summary"].get(f"{float(lon):g}"),
                     "ballistic_coefficient": {"min": float(np.min(betas)), "max": float(np.max(betas))} if betas else None,
                     "settle": settle[lon]}
    (a.out / "dc6e_campaign.json").write_text(json.dumps({"label": LABEL, "beta_ref_kg": BETA_REF_KG, "settle": SETTLE, "settle_tol": SETTLE_TOL,
                                                          "settle_terminal_vertical": SETTLE_TERMINAL_VERTICAL,
                                                          "burn_terminal_vertical": BURN_TERMINAL_VERTICAL,
                                                          "settle_tgo_floor_s": SETTLE_TGO_FLOOR_S,
                                                          "summary": summ},
                                                         indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""DC-6a: the dispersed campaign of the site-targeted return, at three tower longitudes
(docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md, DC6-03; the owner's scope of 2026-11-30: 200 runs at 0 deg, 330 deg
and 225 deg). ANALYSIS, HYPOTHETICAL VEHICLE (E3): as DC-5c (true states, 3-DoF, G3, navigation as a stated
knowledge-error model), with the corrections aimed at the site: entry angle -6.5 deg, the tower 3,000 km along the
entry track and on it. Errors, schedule (MCC-1 at + 6 h), skip threshold, allowance and criteria as DC-5c.
Corrections (DC6-03-A1, 2026-11-30): the cross-track position and the entry angle, and before the perilune the
perilune altitude; the along-track position is left to the entry guidance.

    python -m vtvl.dc6a_campaign --exe PATH --sweep DIR/dc6a_sweep.json --out DIR [--lons 0 330 225] [--runs 200]
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from vtvl import dc5c_campaign as c
from vtvl import dc6a_sweep as sw

LONS = (0.0, 330.0, 225.0)   # the owner's scope: the baseline pad, the costliest and the cheapest injection
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLE (E3): DC-6a dispersed site-targeted return; corrections keep the tower on "
         "the entry track, the entry angle and the perilune altitude (DC6-03-A1); otherwise as DC-5c; all error values "
         "UNRESOLVED")


def nominal_for(exe: Path, row: dict, m0: float) -> tuple[dict, tuple]:
    """The error-free site-targeted flight of one sweep row, in the form DC-5c's run machinery reads."""
    ch, st = row["chosen"], row["tli_state"]
    when = dt.datetime.fromisoformat(ch["tli_epoch"])
    site = (sw.TOWER_LAT, row["lon"], sw.DOWNRANGE_KM)
    cpp = sw._run(exe, "tliburn", *sw._date_args(when), "--tli-state", *sw._f(st["r"]), *sw._f(st["v"]), "--mass",
                  repr(float(m0)), "--site", *site, "--g3", c.t5.MOON_FILE, c.t5.SUN_FILE)
    d5b = {"tli_epoch": ch["tli_epoch"], "mass_at_ignition_kg": m0, "cpp": cpp, "tli_state": st}
    return d5b, site


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--sweep", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--lons", type=float, nargs="*", default=list(LONS))
    ap.add_argument("--runs", type=int, default=c.RUNS)
    ap.add_argument("--jobs", type=int, default=max(1, os.cpu_count() or 1))
    ap.add_argument("--site-from", type=int, default=0,
                    help="the first correction aimed at the site (0 = MCC-1, as DC6-03; 1 = MCC-2 is a SENSITIVITY)")
    ap.add_argument("--full-site", dest="cross_only", action="store_false",
                    help="the corrections aim at the full site (DC6-03 as first approved; a SENSITIVITY since DC6-03-A1)")
    a = ap.parse_args(argv)
    sweep = json.loads(a.sweep.read_text())
    m0 = sweep["insertion"]["mass_kg"]
    results = {}
    for lon in a.lons:
        row = next(r for r in sweep["rows"] if r["lon"] == lon)
        d5b, site = nominal_for(a.exe, row, m0)
        nom = c.nominal(d5b, a.exe)
        rdir = a.out / f"lon_{int(lon):03d}"
        rdir.mkdir(parents=True, exist_ok=True)

        def work(i):
            f = rdir / f"run_{i:04d}.json"
            if f.exists():   # a stored flight; its verdict is re-derived so it follows the current criteria
                r = json.loads(f.read_text())
                r["failed"] = c.criteria(r)
                return r
            r = c.one_run(a.exe, i, nom, d5b["tli_state"], c.SEED, site, a.site_from, a.cross_only)
            f.write_text(json.dumps(r))
            return r

        with ThreadPoolExecutor(a.jobs) as pool:
            rows = list(pool.map(work, range(a.runs + 1)))
        summ = c.summary(rows)
        disp = [r for r in rows if r["run"] > 0 and r.get("site_along_m") is not None]
        summ["site_along_error_abs_m"] = c.summary.__globals__["np"].percentile(
            [abs(r["site_along_m"] - sw.DOWNRANGE_KM * 1e3) for r in disp], [50, 99]).tolist() if disp else None
        summ["site_cross_abs_m"] = c.summary.__globals__["np"].percentile(
            [abs(r["site_cross_m"]) for r in disp], [50, 99]).tolist() if disp else None
        results[str(int(lon))] = {"site": site, "launch_utc": row["chosen"]["launch_utc"], "tli_epoch": d5b["tli_epoch"],
                                  "summary": summ, "error_free": rows[0],
                                  "failed_runs": [{"run": r["run"], "failed": r["failed"]} for r in rows if r["failed"]],
                                  "handover": [{"run": r["run"], "entry_tdb_s": r["entry_tdb_s"], "state": r["entry_state"],
                                                "fpa_deg": r["entry_fpa_deg"], "speed": r["entry_speed"],
                                                "mass_kg": r["mass_at_entry_kg"], "site_along_m": r.get("site_along_m"),
                                                "site_cross_m": r.get("site_cross_m"), "failed": r["failed"]} for r in rows]}
    label = LABEL if a.site_from == 0 else LABEL + f"; SENSITIVITY: MCC-1 to MCC-{a.site_from} keep DC-5c's targets"
    if not a.cross_only:
        label += "; SENSITIVITY: corrections aimed at the full site (DC6-03 as first approved)"
    (a.out / "dc6a_campaign.json").write_text(json.dumps({"label": label, "seed": c.SEED, "site_from": a.site_from,
                                                          "cross_only": a.cross_only,
                                                          "lons": results}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

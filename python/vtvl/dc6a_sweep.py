"""DC-6a: the site-targeted return, error-free, swept over the tower's longitude
(docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md, DC6-02 option B, DC6-03; approved 2026-11-30).
ANALYSIS, HYPOTHETICAL VEHICLE (E3): true states, 3-DoF, G3; the tower at 28.5 deg N (the pad) and longitudes
0 to 345 deg in 15 deg steps (the pad longitude is a placeholder); the 3,000 km downrange target is UNRESOLVED.

  1. Candidates: launch days 27 to 29 January 2027, node b (the returns that arrive northbound, found by the
     January map), TLI revolutions 1 to 16. For each: the launch time and the TLI state as DC-5a, the untargeted
     G3 design from that state, and where its entry track crosses 28.5 deg N between 1,500 and 5,000 km.
  2. For each tower longitude: the three candidates whose crossing longitude is nearest are site-targeted
     (`freereturn --tli-state ... --site 28.5 LON 3000`); the lowest-dv design that converged, enters inside its
     corridor, and has an unbound perilune >= 50 km is kept.
  3. That design flown as the finite TLI burn (`tliburn --site`), error-free, to the entry interface.

    python -m vtvl.dc6a_sweep --exe PATH --out DIR [--jobs N]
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

from vtvl import dc5a_timing as t5
from vtvl import dc5b_burn as b5

TOWER_LAT = 28.5
LONGITUDES = tuple(float(x) for x in range(0, 360, 15))   # DC6-02 option B
DOWNRANGE_KM = 3000.0                                       # DC6-03 (UNRESOLVED)
REACH_KM = (1500.0, 5000.0)                                 # the measured reach of the Phase 16 guidance
DAYS = (dt.date(2027, 1, 27), dt.date(2027, 1, 28), dt.date(2027, 1, 29))
NODE_B = 1
REVS = tuple(range(1, 17))
TRIES = 3
PERILUNE_MIN = 50e3
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLE (E3): DC-6a site-targeted lunar return, error-free; true states, 3-DoF, G3; "
         "tower longitude swept (placeholder pad longitude); 3,000 km downrange target UNRESOLVED")


def _run(exe: Path, *args) -> dict:
    p = subprocess.run([str(exe), *map(str, args)], capture_output=True, text=True)
    try:
        return json.loads(p.stdout)
    except json.JSONDecodeError:
        raise RuntimeError(f"{args[0]}: {(p.stdout + p.stderr)[:300]}")


def _date_args(when: dt.datetime):
    return [when.year, when.month, when.day, when.hour, when.minute, repr(when.second + when.microsecond / 1e6)]


def _f(xs):
    return [repr(float(x)) for x in xs]


def crossing(entry_r, entry_v, entry_tdb: float, lat_deg: float = TOWER_LAT):
    """Where the entry's ground track (ground-relative heading at the interface, great circle on a sphere) crosses
    the latitude, between the reach limits: (downrange km, longitude deg) or None. Independent of the C++."""
    utc = t5.J2000_UTC + dt.timedelta(seconds=entry_tdb - t5.TT_MINUS_UTC)
    th = t5.era_rad(utc)
    w = 7.2921159e-5
    vr = [entry_v[0] + w * entry_r[1], entry_v[1] - w * entry_r[0], entry_v[2]]
    re, ve = t5.rot_z(-th, entry_r), t5.rot_z(-th, vr)
    u = t5.unit(re)
    h = t5.unit([a - t5.dot(ve, u) * b for a, b in zip(ve, u)])
    prev = None
    for k in range(int(REACH_KM[0]), int(REACH_KM[1]) + 1, 10):
        a = k / 6378.137
        p = [math.cos(a) * x + math.sin(a) * y for x, y in zip(u, h)]
        lat = math.degrees(math.asin(p[2]))
        if prev is not None and (prev[1] - lat_deg) * (lat - lat_deg) <= 0.0:
            return k, math.degrees(math.atan2(p[1], p[0])) % 360.0
        prev = (k, lat)
    return None


def candidate(exe: Path, ins: dict, day: dt.date, k: int) -> dict:
    L = t5.launch_for(exe, ins, k, day, NODE_B, dt.datetime.combine(day, dt.time(12)), 171.0)
    p = L["tli"]
    d = _run(exe, "freereturn", *_date_args(p["epoch"]), "--tli-state", *_f(p["r"]), *_f(p["v"]), "--g3",
             t5.MOON_FILE, t5.SUN_FILE)
    out = {"day": day.isoformat(), "rev": k, "launch_utc": L["launch"].isoformat(), "tli_epoch": p["epoch"].isoformat(),
           "r": p["r"], "v": p["v"], "converged": d.get("converged"), "accepted": d.get("accepted"),
           "dv_mag": d.get("dv_mag"), "crossing": None}
    if d.get("converged") and d.get("accepted"):
        ev = _run(exe, "evaluate", repr(d["tli_tdb_s"]), "--state", *_f(d["park"]["r"]),
                  *_f([a + b for a, b in zip(d["park"]["v"], d["dv"])]), "--g3", t5.MOON_FILE, t5.SUN_FILE)["outcome"]
        if ev["entry"]["reached"]:
            out["crossing"] = crossing(ev["entry"]["state"]["r"], ev["entry"]["state"]["v"],
                                       d["tli_tdb_s"] + ev["entry"]["t_s"])
    return out


def targeted(exe: Path, c: dict, lon: float) -> dict:
    when = dt.datetime.fromisoformat(c["tli_epoch"])
    d = _run(exe, "freereturn", *_date_args(when), "--tli-state", *_f(c["r"]), *_f(c["v"]), "--site", TOWER_LAT,
             lon, DOWNRANGE_KM, "--g3", t5.MOON_FILE, t5.SUN_FILE)
    ok = bool(d.get("converged") and d.get("accepted") and d["perilune"]["energy"] > 0.0
              and d["perilune"]["altitude_m"] >= PERILUNE_MIN)
    return {"day": c["day"], "rev": c["rev"], "launch_utc": c["launch_utc"], "tli_epoch": c["tli_epoch"],
            "converged": d.get("converged"), "message": d.get("message"), "accepted": d.get("accepted"),
            "dv_mag": d.get("dv_mag"), "perilune_altitude_m": d["perilune"]["altitude_m"],
            "perilune_energy": d["perilune"]["energy"], "entry_fpa_deg": d["entry"]["fpa_deg"],
            "site": d.get("site"), "ok": ok}


def finite(exe: Path, c: dict, lon: float, m0: float) -> dict:
    when = dt.datetime.fromisoformat(c["tli_epoch"])
    o = _run(exe, "tliburn", *_date_args(when), "--tli-state", *_f(c["r"]), *_f(c["v"]), "--mass", repr(m0), "--site",
             TOWER_LAT, lon, DOWNRANGE_KM, "--g3", t5.MOON_FILE, t5.SUN_FILE)
    f = o["finite"]
    return {"converged": f["converged"], "message": f["message"], "dv": f["dv"], "finite_loss": f["finite_loss"],
            "t_burn": f["burn"]["t_burn"], "m_end": f["burn"]["m_end"], "perilune_altitude_m": f["perilune"]["altitude_m"],
            "perilune_energy": f["perilune"]["energy"], "entry_fpa_deg": f["entry"]["fpa_deg"],
            "entry_speed": f["entry"]["speed"], "entry_t_s": f["entry"]["t_s"], "entry_state": f["entry"]["state"],
            "t_cutoff": f["burn"]["t_cutoff"], "tli_tdb_s": t5.tdb_s(when), "site": f.get("site"),
            "accepted": f.get("accepted"), "propellant_at_entry_kg": f["burn"]["m_end"] - b5.DRY_KG,
            "w": f["w"]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=max(1, os.cpu_count() or 1))
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    ins = t5.insertion(a.exe)
    cf = a.out / "candidates.json"
    if cf.exists():
        cands = json.loads(cf.read_text())
    else:
        with ThreadPoolExecutor(a.jobs) as pool:
            cands = list(pool.map(lambda dk: candidate(a.exe, ins, *dk), [(d, k) for d in DAYS for k in REVS]))
        cf.write_text(json.dumps(cands, indent=1))
    usable = [c for c in cands if c["crossing"]]

    def per_lon(lon):
        ranked = sorted(usable, key=lambda c: abs((c["crossing"][1] - lon + 180.0) % 360.0 - 180.0))[:TRIES]
        tries = [targeted(a.exe, c, lon) for c in ranked]
        good = [(tr, c) for tr, c in zip(tries, ranked) if tr["ok"]]
        row = {"lon": lon, "tries": tries, "chosen": None, "finite": None}
        if good:
            tr, c = min(good, key=lambda x: x[0]["dv_mag"])
            row["chosen"] = tr
            row["finite"] = finite(a.exe, c, lon, ins["mass_kg"])
            row["tli_state"] = {"r": c["r"], "v": c["v"]}
        return row

    with ThreadPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(per_lon, LONGITUDES))
    out = {"label": LABEL, "downrange_km": DOWNRANGE_KM, "insertion": ins, "candidates": len(cands),
           "usable": len(usable), "rows": rows}
    (a.out / "dc6a_sweep.json").write_text(json.dumps(out, indent=1, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

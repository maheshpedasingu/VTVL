"""DC-5a: launch time, parking-orbit coast and the TLI redesigned in G3 from the spacecraft's real state
(docs/specs/DC5_LUNAR_MISSION_FLOWN.md, DC5-02; approved 2026-11-30).
ANALYSIS, HYPOTHETICAL VEHICLES (E3): true states, 3-DoF; precession, nutation and polar motion neglected (the
project's ECI convention, src/orbit/frames.hpp); UT1 = UTC.

  1. The C++ ascent with no payload and the same engines (as DC-4a): the insertion state in the launch frame
     (ECI equal to ECEF at liftoff), at t_cut after liftoff.
  2. For each revolution k = 1..16 after insertion: the launch time L on the reference day such that, when the
     spacecraft reaches the TLI point (LEAD_REF degrees before the Moon's first-guess arrival direction projected on
     its plane), its orbit plane contains that direction (node a of DC-4a). The coast is propagated in G3; the
     launch time is corrected until the node error is below NODE_TOL_DEG.
  3. At each k, TLI points from LEADS: the TLI redesigned in G3 from the propagated state
     (`freereturn ... --tli-state ... --g3`). The lowest dv that converged and is inside the ENT-01 corridor is the
     DC-5a design.

    python -m vtvl.dc5a_timing --exe PATH --out DIR [--jobs N] [--day YYYY-MM-DD]

Writes DIR/dc5a_timing.json and DIR/dc5a_timing.md (generated: outside the repository).
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import os
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from vtvl import ascent as A
from vtvl import dc4_budget as b4

REPO = Path(__file__).resolve().parents[2]
MOON_FILE = REPO / "data" / "ephemeris" / "horizons_moon_geocentric_2026-11_2027-12_2h.txt"
SUN_FILE = REPO / "data" / "ephemeris" / "horizons_sun_geocentric_2026-11_2027-12_12h.txt"
REVS = tuple(range(1, 17))           # DC5-02 (UNRESOLVED: one day)
LEAD_REF = 170.0
LEADS = tuple(float(x) for x in range(166, 177))
FLIGHT_TIME_S = 3 * 86400.0          # the design's first-guess flight time (freereturn Spec default)
NODE_TOL_DEG = 1e-6
REF_TLI = dt.datetime(2027, 1, 12, 12, 0, 0)   # DC-4a best (G2): 2027-01-12 12:00 UTC, node a, lead 171
DC4A_G2_DV = 3155.285
RTOL, ATOL = 1e-12, 1e-6
OMEGA_E_DEG_S = 360.0 * 1.00273781191135448 / 86400.0
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLES (E3): DC-5a launch, coast and TLI redesign in G3 from the propagated "
         "state; true states, 3-DoF; impulsive TLI (the finite burn is DC-5b); precession and nutation neglected")

J2000_UTC = dt.datetime(2000, 1, 1, 12, 0, 0)
TT_MINUS_UTC = 37.0 + 32.184          # TAI-UTC = 37 s since 2017-01-01 (the project's table, P12-12)


# --- Time and frames (independent of the C++) ------------------------------------------------------------------

def tdb_s(utc: dt.datetime) -> float:
    """TT (= TDB at this fidelity) seconds since J2000, for UTC dates from 2017 to the table's expiry."""
    if not dt.datetime(2017, 1, 1) <= utc < dt.datetime(2027, 6, 28):
        raise ValueError("outside the leap-second table's validity used here (2017-01-01 to 2027-06-28)")
    return (utc - J2000_UTC).total_seconds() + TT_MINUS_UTC


def era_rad(utc: dt.datetime) -> float:
    """Earth rotation angle, IERS 2003 (UT1 = UTC)."""
    du = (utc - J2000_UTC).total_seconds() / 86400.0
    rev = (0.7790572732640 + 0.00273781191135448 * du + du % 1.0) % 1.0
    return 2.0 * math.pi * rev


def rot_z(a: float, x):
    c, s = math.cos(a), math.sin(a)
    return [c * x[0] - s * x[1], s * x[0] + c * x[1], x[2]]


def cross(a, c):
    return [a[1] * c[2] - a[2] * c[1], a[2] * c[0] - a[0] * c[2], a[0] * c[1] - a[1] * c[0]]


def dot(a, c):
    return sum(p * q for p, q in zip(a, c))


def unit(a):
    n = math.sqrt(dot(a, a))
    return [x / n for x in a]


def node_inc_deg(r, v) -> tuple[float, float]:
    h = unit(cross(r, v))
    return math.degrees(math.atan2(h[0], -h[1])) % 360.0, math.degrees(math.acos(h[2]))


def wrap180(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def lead_deg(r, v, m) -> float:
    """How far (deg, in the direction of motion) the position r is BEFORE the projection of m on the orbit plane."""
    h = unit(cross(r, v))
    mp = unit([x - dot(m, h) * y for x, y in zip(m, h)])
    ang = math.degrees(math.atan2(dot(cross(unit(r), mp), h), dot(unit(r), mp)))
    return ang % 360.0


# --- The C++ programs ------------------------------------------------------------------------------------------

def run(exe: Path, *args) -> dict:
    r = subprocess.run([str(exe), *map(str, args)], capture_output=True, text=True)
    try:
        return json.loads(r.stdout)
    except json.JSONDecodeError:
        raise RuntimeError(f"{args[:2]}: {(r.stdout + r.stderr)[:300]}")


def moon_at(exe: Path, tdb: float):
    return run(exe, "ephemeris", MOON_FILE, repr(tdb))["r"]


TIMES_ON_COMMAND_LINE = 500     # more output times than this go through --times-file


def propagate_g3(exe: Path, r, v, epoch_tdb: float, times, drag=None) -> list[dict]:
    """drag: (RHO_REF, H_REF, SCALE, BALLISTIC_COEFFICIENT) for docs/specs/DC4_DRAG_AND_TLI_SEPARATION.md DRAG-05 (a
    sensitivity); None: no drag, as DC-5a."""
    extra = [] if drag is None else ["--drag", *map(repr, map(float, drag))]
    times = list(times)
    if len(times) <= TIMES_ON_COMMAND_LINE:
        o = run(exe, "propagate", "--g3", MOON_FILE, SUN_FILE, *extra, f"g3:{epoch_tdb!r}", RTOL, ATOL, *map(repr, r),
                *map(repr, v), "0", *map(repr, times))
    else:   # Windows limits a command line to 32767 characters: the same times (repr, exact) through a file
        fd, path = tempfile.mkstemp(suffix=".txt", prefix="vtvl_times_")
        try:
            with os.fdopen(fd, "w") as fh:
                fh.write("\n".join(map(repr, map(float, times))) + "\n")
            o = run(exe, "propagate", "--g3", MOON_FILE, SUN_FILE, *extra, "--times-file", path, f"g3:{epoch_tdb!r}",
                    RTOL, ATOL, *map(repr, r), *map(repr, v), "0")
        finally:
            os.remove(path)
    if not o["ok"]:
        raise RuntimeError("propagation failed")
    return o["samples"]


def insertion(exe: Path) -> dict:
    v = b4.same_engines(A.vehicle_from_file(), 0.0)
    r = A.run_cpp(exe, v, A.mission_from_file(), losses_assumed=A.sizing_losses())
    if not (r["ok"] and r["solved"] and not r["violations"]):
        raise RuntimeError("the no-payload ascent did not solve cleanly")
    y = r["y_cutoff"]
    return {"t_cut": r["t_cutoff"], "r": y[0:3], "v": y[3:6], "mass_kg": y[6], "margin_kg": r["margin_kg"]}


def tli_point(exe: Path, ins: dict, launch: dt.datetime, k: int, lead: float) -> dict:
    """Propagate from insertion and return the state on revolution k where the spacecraft is `lead` degrees before
    the Moon's first-guess arrival direction projected on its plane."""
    era = era_rad(launch)
    r0, v0 = rot_z(era, ins["r"]), rot_z(era, ins["v"])
    t_ins = launch + dt.timedelta(seconds=ins["t_cut"])
    e_ins = tdb_s(t_ins)
    a = math.sqrt(dot(r0, r0))
    period = 2 * math.pi * math.sqrt(a ** 3 / 3.986004418e14)
    ts = [k * period + j * period / 72.0 for j in range(-36, 37)]          # revolution k, 5 deg samples
    sam = propagate_g3(exe, r0, v0, e_ins, ts)
    m = moon_at(exe, e_ins + k * period + FLIGHT_TIME_S)
    leads = [lead_deg(s["r"], s["v"], m) for s in sam]
    for j in range(len(sam) - 1):                                         # the crossing of the wanted lead
        d0, d1 = wrap180(leads[j] - lead), wrap180(leads[j + 1] - lead)
        if abs(d0 - d1) < 90.0 and (d0 > 0.0 >= d1 or d0 < 0.0 <= d1):   # not the jump half a turn away
            # the lead falls as the spacecraft moves toward the Moon's projection: refine by secant on time
            ta, tb, fa, fb = ts[j], ts[j + 1], d0, d1
            for _ in range(40):
                tc = tb - fb * (tb - ta) / (fb - fa)
                s = propagate_g3(exe, r0, v0, e_ins, [tc])[0]
                mc = moon_at(exe, e_ins + tc + FLIGHT_TIME_S)
                fc = wrap180(lead_deg(s["r"], s["v"], mc) - lead)
                if abs(fc) < 1e-9 or abs(tb - ta) < 1e-6:
                    break
                ta, fa, tb, fb = tb, fb, tc, fc
            return {"t_from_insertion": tc, "epoch": t_ins + dt.timedelta(seconds=tc), "tdb": e_ins + tc,
                    "r": s["r"], "v": s["v"], "moon_dir": mc}
    raise RuntimeError(f"no TLI point at lead {lead} on revolution {k}")


def launch_for(exe: Path, ins: dict, k: int, day: dt.date, node: int = 0, ref_tli: dt.datetime | None = None,
               lead: float = LEAD_REF) -> dict:
    """The launch time on `day` that puts the node at the TLI point (`lead`, revolution k) on the needed node
    (node 0 = "a", 1 = "b", in the order of raans_containing). `ref_tli` (default REF_TLI) only seeds the first
    guess. DC-5a uses the defaults; DC-6a uses node b on other days."""
    ref = REF_TLI if ref_tli is None else ref_tli
    # First guess: the node in the launch frame, turned by the Earth rotation angle, equals the node needed at the
    # reference TLI time.
    n_lf, inc = node_inc_deg(ins["r"], ins["v"])
    need0 = b4.raans_containing(inc, unit(moon_at(exe, tdb_s(ref) + FLIGHT_TIME_S)))[node]
    t0 = dt.datetime.combine(day, dt.time(0))
    era0 = math.degrees(era_rad(t0))
    launch = t0 + dt.timedelta(seconds=((need0 - n_lf - era0) % 360.0) / OMEGA_E_DEG_S)
    hist = []
    for _ in range(12):
        p = tli_point(exe, ins, launch, k, lead)
        node_now, inc_t = node_inc_deg(p["r"], p["v"])
        nodes = b4.raans_containing(inc_t, unit(p["moon_dir"]))
        if len(nodes) <= node:
            raise RuntimeError("the Moon's declination exceeds the inclination")
        err = wrap180(nodes[node] - node_now)
        hist.append(err)
        if abs(err) < NODE_TOL_DEG:
            return {"launch": launch, "tli": p, "node_deg": node_now, "inc_deg": inc_t, "node_error_deg": err,
                    "iterations": len(hist), "history": hist}
        launch += dt.timedelta(seconds=err / OMEGA_E_DEG_S)
    raise RuntimeError(f"launch time did not converge for revolution {k}: {hist}")


def design(exe: Path, p: dict) -> dict:
    e = p["epoch"]
    sec = e.second + e.microsecond / 1e6
    o = run(exe, "freereturn", e.year, e.month, e.day, e.hour, e.minute, repr(sec), "--tli-state",
            *map(repr, p["r"]), *map(repr, p["v"]), "--g3", MOON_FILE, SUN_FILE)
    keep = ("converged", "message", "tli_utc", "dv", "dv_mag", "perilune", "entry", "accepted", "corridor", "gravity",
            "newton_iterations")
    return {k: o.get(k) for k in keep if k in o}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=max(1, os.cpu_count() or 1))
    ap.add_argument("--day", default=None, help="launch day (default: the day before the DC-4a reference TLI)")
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    day = dt.date.fromisoformat(a.day) if a.day else (REF_TLI - dt.timedelta(days=1)).date()
    ins = insertion(a.exe)

    def per_rev(k):
        L = launch_for(a.exe, ins, k, day)
        rows = []
        for lead in LEADS:
            p = tli_point(a.exe, ins, L["launch"], k, lead)
            d = design(a.exe, p)
            rows.append({"lead_deg": lead, "tli_epoch": p["epoch"].isoformat(), "coast_s": p["t_from_insertion"],
                         "r": p["r"], "v": p["v"], **d})
        return {"rev": k, "launch_utc": L["launch"].isoformat(), "node_deg": L["node_deg"], "inc_deg": L["inc_deg"],
                "node_error_deg": L["node_error_deg"], "launch_iterations": L["iterations"], "designs": rows}

    with ThreadPoolExecutor(a.jobs) as pool:
        revs = list(pool.map(per_rev, REVS))
    good = [(r, d) for r in revs for d in r["designs"] if d.get("converged") and d.get("accepted")]
    best = min(good, key=lambda x: x[1]["dv_mag"]) if good else None
    out = {"label": LABEL, "launch_day": day.isoformat(), "insertion": ins, "revs": revs,
           "dc4a_g2_dv": DC4A_G2_DV,
           "best": None if not best else {"rev": best[0]["rev"], "launch_utc": best[0]["launch_utc"], **best[1]}}
    (a.out / "dc5a_timing.json").write_text(json.dumps(out, indent=1, default=str))
    (a.out / "dc5a_timing.md").write_text(markdown(out))
    return 0


def markdown(o: dict) -> str:
    L = [f"# DC-5a timing (generated)\n\n{o['label']}\n", "| rev | launch UTC | TLI UTC | lead | coast h | converged | accepted | dv m/s |",
         "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in o["revs"]:
        for d in r["designs"]:
            dv = d.get("dv_mag")
            L.append(f"| {r['rev']} | {r['launch_utc']} | {d['tli_epoch']} | {d['lead_deg']:.0f} | {d['coast_s'] / 3600:.3f} | "
                     f"{d.get('converged')} | {d.get('accepted')} | {'' if dv is None else f'{dv:.3f}'} |")
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    raise SystemExit(main())

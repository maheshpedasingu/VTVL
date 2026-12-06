"""DC-6c: the terminal descent to the approach gate, with the entry guidance aimed uprange of the tower
(docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md, DC6-04-A1, DC6-05, DC6-07). ANALYSIS, HYPOTHETICAL VEHICLE (E3).

For every entry (the 24 error-free longitudes and the three DC-6a campaigns):
1. The aim point (DC6-04-A1, A2): the entry guidance (`vtvl_orbit guided-state`, Phase 16's code with its bank rate
   at 45 deg/s, DC6-04-A2) is aimed at the point from which the predicted belly-first fall (`vtvl_orbit descent
   --fall-only`) ends over the tower at the flip height, less the guidance's steady miss (DC6-04-A2).
   Solved per entry with one re-aim: aim = tower - drift, the drift being the fall's horizontal travel from the 25 km
   point to the flip point (tower frame), from a first flight aimed at the tower. The guidance's steady miss is the
   error-free run's (per longitude), measured once before the dispersed runs; each run's own scatter stays as flown.
2. The descent (`vtvl_orbit descent`): fall, flip, landing burn to the S-08 gate.

Criteria (DC6-07): 25 km reached; deceleration and heat flux within the guidance's limits; miss at 25 km from the aim
point <= 5 km; the S-08 gate box at the end of the landing burn; propellant >= 0 at the gate. Every value is an
UNRESOLVED placeholder; the truth model is the guidance's nominal vehicle and atmosphere.

    python -m vtvl.dc6c_descent --exe PATH --sweep FILE --campaign FILE --out DIR [--jobs N]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from vtvl import dc6b_entry as b6

TOWER_LAT = 28.5
# DC6-04-A2 (2026-12-02): the spacecraft's entry guidance banks at 45 deg/s (UNRESOLVED; Phase 16's own value, 15,
# is unchanged for Phase 16). Every official DC-6c flight passes these options to `guided-state`.
GUIDANCE_SETTINGS: tuple = ("--bank-rate", "45")
# SENSITIVITY only (empty for the official runs): options that replace GUIDANCE_SETTINGS, e.g. ("--bank-rate", "30").
GUIDANCE_SENSITIVITY: tuple = ()
# DC-6d (2026-12-02; owner's answer "Retarget DC-6c to DC-1's gate"): the landing burn ends at DC-1's spacecraft gate,
# the centre of mass on the catch axis: (east, north, height) from the tower base, with the tower's catch side (T x)
# facing east (UNRESOLVED placeholder). None: the S-08 gate over the tower base (0, 0, 200 m), as first run.
GATE: tuple | None = None
# DC-6d: a step applied to every finished row before it is stored (the capture); None for DC-6c alone.
POST = None
# SENSITIVITIES only (the propellant study after DC-6d): the burn's target velocity at the gate (east, north, up;
# None = at rest), the hardpoints' height above the seat at the gate (None = DC-1's 100 m), and propellant added at the
# entry interface (kg; the entry guidance does not depend on the mass, only the descent and the capture do).
GATE_VELOCITY: tuple | None = None
GATE_ABOVE_SEAT: float | None = None
EXTRA_PROPELLANT_KG: float = 0.0
GATE_TOL: tuple | None = None   # (horizontal position, vertical position, horizontal speed, vertical speed, tilt deg)
# The hand-over study after DC-6e (2026-12-03, SENSITIVITY): the burn aims SETTLE[0] m above the gate, then a settle
# segment to rest at the gate with the thrust within SETTLE[1] deg of vertical (`descent --settle`); SETTLE_TOL its end
# box (horizontal and vertical position, horizontal and vertical speed, tilt; None = the C++ default 1 1 0.5 1 5).
SETTLE: tuple | None = None
SETTLE_TOL: tuple | None = None
SETTLE_TGO_FLOOR_S: float = 0.0   # the settle law's least time to go (`--settle-tgo-floor`; 0 = off)
BURN_TGO_FLOOR_S: float = 0.0     # the burn law's least time to go (`--burn-tgo-floor`; 0 = off, as DC-6c)
SETTLE_UPRIGHT_FIRST: bool = False   # the settle first turns upright at minimum throttle (`--settle-upright-first`)
SETTLE_TERMINAL_VERTICAL: bool = False   # the settle law ends with the thrust vertical (`--settle-terminal-vertical`)
BURN_TERMINAL_VERTICAL: bool = False     # the burn law ends with the thrust vertical (`--burn-terminal-vertical`)
# DC-6e (2026-12-02; answer "65,702 kg, guidance knows (Recommended)"): the entry's ballistic coefficient scales with
# each run's entry mass, BETA_REF at BETA_REF_KG (DC-6's error-free 0 deg entry mass), flown and predicted alike.
# None: Phase 16's 300 kg/m^2 for every mass (DC-6b to DC-6d).
BETA_REF = 300.0
BETA_REF_KG: float | None = None


def beta_for(mass: float) -> float | None:
    return None if BETA_REF_KG is None else BETA_REF * mass / BETA_REF_KG


def dc1_gate() -> tuple[float, float, float]:
    """DC-1's spacecraft gate as a centre-of-mass point in the tower frame (x east, y north, z up): the hardpoint
    midpoint height_above_seat above the seat on the catch axis, the vehicle upright (config/tower/*.toml)."""
    from vtvl import tower as T
    tw = T.tower_from_file()
    v = T.interface_from_file(T.SPACECRAFT_FILE)
    cs = T.capture_from_file(T.SPACECRAFT_FILE)
    h = cs.gate_height if GATE_ABOVE_SEAT is None else GATE_ABOVE_SEAT
    return (tw.catch_x, 0.0, T.seat_height(tw, v) + h - (v.hardpoints[0].station - v.x_cg))
A_WGS84 = 6_378_137.0
E2_WGS84 = 6.69437999014e-3
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLE (E3): DC-6c terminal descent; entry guidance aimed uprange of the tower by the "
         "predicted belly-first fall and calibrated by the error-free run's guidance miss (DC6-04-A1, A2); entry guidance "
         "bank rate 45 deg/s (DC6-04-A2); fall C_D 1.0 on 52 x 9 m, flip at 1,500 m and 20 deg/s, 1.4 MN catch "
         "engines (minimum throttle 0.35), ZEM/ZEV to the S-08 gate; nominal truth aerodynamics and atmosphere; no lift, "
         "attitude dynamics or flip aerodynamics; every value UNRESOLVED")


def _run(exe: Path, *args) -> dict:
    p = subprocess.run([str(exe), *map(str, args)], capture_output=True, text=True)
    if p.returncode != 0 or not p.stdout:
        raise RuntimeError(f"{args[0]} failed: {p.stderr.strip()}")
    return json.loads(p.stdout)


def offset_to_latlon(lat_deg: float, lon_deg: float, east: float, north: float) -> tuple[float, float]:
    """A point east/north metres from (lat, lon) on the ellipsoid (meridian and prime-vertical radii)."""
    s = math.sin(math.radians(lat_deg))
    w = math.sqrt(1.0 - E2_WGS84 * s * s)
    m = A_WGS84 * (1.0 - E2_WGS84) / w**3
    n = A_WGS84 / w
    return lat_deg + math.degrees(north / m), lon_deg + math.degrees(east / (n * math.cos(math.radians(lat_deg))))


def guided(exe: Path, tdb: float, state: dict, lat: float, lon: float, mass: float | None = None, log: Path | None = None) -> dict:
    """log: also write the flight's per-step log there (the preview; the flight is the same)."""
    b = None if mass is None else beta_for(mass)
    o = _run(exe, "guided-state", repr(float(tdb)), "--state", *(repr(float(x)) for x in state["r"] + state["v"]), "--target",
             repr(lat), repr(lon), *(GUIDANCE_SENSITIVITY or GUIDANCE_SETTINGS), *(["--beta", repr(float(b))] if b else []),
             *(["--log", str(log)] if log else []))
    return o


def descent(exe: Path, tdb: float, final: dict, mass: float, lon: float, fall_only: bool, segments: Path | None = None) -> dict:
    """segments: also write the flown segments there (`descent --segments`, for descent_ref's replay; PV-03)."""
    args = ["descent", repr(float(tdb)), "--state", *(repr(float(x)) for x in final["r"] + final["v"]), "--mass", repr(float(mass)),
            "--site", repr(TOWER_LAT), repr(float(lon))]
    if GATE is not None:
        args += ["--gate", *(repr(float(x)) for x in GATE)]
    if GATE_VELOCITY is not None:
        args += ["--gate-velocity", *(repr(float(x)) for x in GATE_VELOCITY)]
    if GATE_TOL is not None:
        args += ["--gate-tol", *(repr(float(x)) for x in GATE_TOL)]
    if BURN_TERMINAL_VERTICAL:
        args += ["--burn-terminal-vertical"]
    if BURN_TGO_FLOOR_S > 0.0:
        args += ["--burn-tgo-floor", repr(float(BURN_TGO_FLOOR_S))]
    if SETTLE is not None:
        args += ["--settle", *(repr(float(x)) for x in SETTLE)]
        if SETTLE_TOL is not None:
            args += ["--settle-tol", *(repr(float(x)) for x in SETTLE_TOL)]
        if SETTLE_UPRIGHT_FIRST:
            args += ["--settle-upright-first"]
        if SETTLE_TERMINAL_VERTICAL:
            args += ["--settle-terminal-vertical"]
        if SETTLE_TGO_FLOOR_S > 0.0:
            args += ["--settle-tgo-floor", repr(float(SETTLE_TGO_FLOOR_S))]
    return _run(exe, *args, *(["--fall-only"] if fall_only else []), *(["--segments", str(segments)] if segments else []))


def solve_aim(exe: Path, tdb: float, state: dict, mass: float, lon: float, bias_en=(0.0, 0.0)) -> dict:
    """The aim point (DC6-04-A1): fly once aimed at the tower, take the fall's drift, re-aim at tower - drift, fly again.
    One re-aim, not an iteration to convergence: the drift depends on the guided flight's end state, which changes by
    100 to 200 m from one aim to the next (the bank reversals change), so a fixed-point iteration wanders at that level
    instead of converging. The change in the drift between the two flights is reported (`aim_residual_m`).
    bias_en (SENSITIVITY, --calibrate): also subtract the guidance's steady miss, measured on the longitude's
    error-free run (east, north, metres)."""
    g0 = guided(exe, tdb, state, TOWER_LAT, lon, mass)
    if not g0["guided"]["reached"]:
        return {"converged": False, "why": "25 km not reached", "iterations": 1, "aim_en_m": [0.0, 0.0], "g": g0}
    f0 = descent(exe, tdb + g0["guided"]["duration"], g0["guided"]["final"], mass, lon, True)
    d0 = np.array(f0["flip_start"]["pos"][:2]) - np.array(f0["start"]["pos"][:2])
    e_aim, n_aim = float(-d0[0] - bias_en[0]), float(-d0[1] - bias_en[1])
    lat_a, lon_a = offset_to_latlon(TOWER_LAT, lon, e_aim, n_aim)
    g = guided(exe, tdb, state, lat_a, lon_a, mass)
    gg = g["guided"]
    if not gg["reached"]:
        return {"converged": False, "why": "25 km not reached", "iterations": 2, "aim_en_m": [e_aim, n_aim], "g": g}
    tf = tdb + gg["duration"]
    f = descent(exe, tf, gg["final"], mass, lon, True)
    d1 = np.array(f["flip_start"]["pos"][:2]) - np.array(f["start"]["pos"][:2])
    return {"converged": True, "iterations": 2, "aim_en_m": [e_aim, n_aim], "aim_latlon": [lat_a, lon_a], "g": g, "fall": f,
            "tf": tf, "aim_residual_m": float(np.hypot(*(d1 - d0)))}


def criteria(r: dict) -> list[str]:
    f = []
    if not r["reached"]:
        f.append("did not reach 25 km")
        return f
    if not r["peak_g"] <= r["g_limit"]:
        f.append("deceleration over the limit")
    if not r["peak_heat_flux"] <= r["heat_flux_limit"]:
        f.append("heat flux over the limit")
    if not r["miss_m"] <= b6.MISS_MAX:
        f.append("miss over 5 km")
    if r.get("outcome") != "gate_reached":
        f.append(f"gate not reached ({r.get('outcome')})")
    if not r.get("propellant_left", -1.0) >= 0.0:
        f.append("propellant below 0 at the gate")
    return f


def fly_one(exe: Path, kind: str, lon: float, run: int, tdb: float, state: dict, mass: float, bias_en=(0.0, 0.0)) -> dict:
    mass = mass + EXTRA_PROPELLANT_KG
    a = solve_aim(exe, tdb, state, mass, lon, bias_en)
    g = a["g"]
    gg = g["guided"]
    out = {"kind": kind, "lon": lon, "run": run, "entry_tdb_s": tdb, "mass_entry_kg": mass, "aim_converged": a["converged"],
           "aim_iterations": a["iterations"], "aim_en_m": a["aim_en_m"], "reached": gg["reached"], "miss_m": gg["miss_m"],
           "downrange_miss_m": gg["downrange_miss_m"], "crossrange_miss_m": gg["crossrange_miss_m"], "peak_g": gg["peak_g"],
           "peak_heat_flux": gg["peak_heat_flux"], "g_limit": g["max_g_limit"], "heat_flux_limit": g["max_heat_flux_limit"],
           "entry_duration": gg["duration"], "aim_residual_m": a.get("aim_residual_m"), "bias_en_m": list(bias_en),
           "ballistic_coefficient": g.get("ballistic_coefficient")}
    if "fall" in a:   # the 25 km point and the aim, tower frame: the guidance's miss as a vector
        out["guidance_end_en_m"] = a["fall"]["start"]["pos"][:2]
    if a["converged"]:
        d = descent(exe, a["tf"], gg["final"], mass, lon, False)
        out.update({"outcome": d["outcome"], "reason": d["reason"], "fall_time": d["fall_time"], "flip_time": d["flip_time"],
                    "flip_start": d["flip_start"], "flip_end": d["flip_end"], "end": d["end"], "start": d["start"],
                    "max_turn_deg_per_step": d["max_turn_deg_per_step"], "flip_propellant": d["flip_propellant"],
                    "burn_tgo": d["burn_tgo"], "burn_propellant": d["burn_propellant"], "burn_ideal_dv": d["burn_ideal_dv"],
                    "tgo_feasible": d["tgo_feasible"], "propellant_25km": mass - d["dry"], "propellant_left": d["propellant_left"],
                    "settle_tgo": d.get("settle_tgo"), "settle_propellant": d.get("settle_propellant"),
                    "settle_feasible": d.get("settle_feasible"), "burn_end": d.get("burn_end"),
                    "gate": d["gate"], "y_end": d["y_end"], "final_tdb_s": a["tf"], "axis_end": d["axis_end"],
                    "gate_point": d["gate_point"], "dry": d["dry"],
                    "flip_offset_m": math.hypot(*d["flip_start"]["pos"][:2])})
    else:
        out["why"] = a.get("why")
    out["failed"] = criteria(out)
    return out


def stats(xs):
    xs = np.asarray(xs, float)
    if xs.size == 0:
        return None
    return {"mean": float(xs.mean()), "p50": float(np.percentile(xs, 50)), "p99": float(np.percentile(xs, 99)),
            "min": float(xs.min()), "max": float(xs.max())}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--sweep", type=Path, required=True)
    ap.add_argument("--campaign", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=max(1, os.cpu_count() or 1))
    ap.add_argument("--guidance-sensitivity", default="",
                    help='SENSITIVITY: guided-state options replacing the official ones, e.g. "--bank-rate 15" (Phase 16\'s)')
    ap.add_argument("--runs", type=int, default=None, help="only campaign runs 0..N (a SENSITIVITY subset)")
    ap.add_argument("--lons", type=float, nargs="*", default=None, help="only these campaign longitudes (a SENSITIVITY subset)")
    ap.add_argument("--no-calibrate", action="store_true",
                    help="SENSITIVITY: aim off the fall's drift only, not the guidance's steady miss (DC6-04-A2)")
    ap.add_argument("--gate", choices=("dc1", "s08"), default="dc1",
                    help="dc1: DC-1's spacecraft gate on the catch axis (official since DC-6d); s08: over the tower base (the record)")
    ap.add_argument("--name", default="dc6c_descent", help="output file stem")
    ap.add_argument("--skip-sweep", action="store_true", help="SENSITIVITY: leave out the 24 error-free longitudes")
    a = ap.parse_args(argv)
    global GUIDANCE_SENSITIVITY, GATE
    GATE = dc1_gate() if a.gate == "dc1" else None
    GUIDANCE_SENSITIVITY = tuple(a.guidance_sensitivity.split())
    rdir = a.out / "runs"
    rdir.mkdir(parents=True, exist_ok=True)
    sweep = json.loads(a.sweep.read_text())
    camp = json.loads(a.campaign.read_text())
    jobs = []
    for row in ([] if a.skip_sweep else sweep["rows"]):
        f = row["finite"]
        jobs.append(("sweep", row["lon"], -1, f["tli_tdb_s"] + f["t_cutoff"] + f["entry_t_s"], f["entry_state"], f["m_end"]))
    for lon, x in camp["lons"].items():
        if a.lons is not None and float(lon) not in a.lons:
            continue
        for h in x["handover"]:
            if a.runs is not None and h["run"] > a.runs:
                continue
            jobs.append(("campaign", float(lon), h["run"], h["entry_tdb_s"], h["state"], h["mass_kg"]))

    # DC6-04-A2: the calibrated aim. Each campaign longitude's bias is its error-free run's guidance miss (the 25 km
    # point from the aim, tower frame), flown with the aim at tower - drift; each sweep longitude is calibrated by its
    # own error-free flight the same way.
    bias = {}
    if not a.no_calibrate:
        for kind, lon, run, tdb, st, m in jobs:
            key = (kind if kind == "sweep" else "campaign", lon)
            if (kind == "sweep" or run == 0) and key not in bias:
                r0 = fly_one(a.exe, kind, lon, run, tdb, st, m)
                if "guidance_end_en_m" in r0:
                    bias[key] = (np.array(r0["guidance_end_en_m"]) - np.array(r0["aim_en_m"])).tolist()

    def work(j):
        kind, lon, run, tdb, st, m = j
        f = rdir / f"{kind}_{int(lon):03d}_{run:04d}.json"
        if f.exists():
            return json.loads(f.read_text())
        r = fly_one(a.exe, kind, lon, run, tdb, st, m, tuple(bias.get((kind, lon), (0.0, 0.0))))
        if POST is not None:
            r = POST(r)
        f.write_text(json.dumps(r))
        return r

    with ThreadPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(work, jobs))

    def summ(rs):
        ok = [r for r in rs if not r["failed"]]
        flown = [r for r in rs if "outcome" in r]
        return {"runs": len(rs), "passed": len(ok),
                "failures": {k: sum(1 for r in rs if k in r["failed"]) for k in sorted({x for r in rs for x in r["failed"]})},
                "outcomes": {k: sum(1 for r in flown if r["outcome"] == k) for k in sorted({r["outcome"] for r in flown})},
                "miss_m": stats([r["miss_m"] for r in rs if r["reached"]]),
                "flip_offset_m": stats([r["flip_offset_m"] for r in flown]),
                "aim_offset_m": stats([math.hypot(*r["aim_en_m"]) for r in rs if r["aim_converged"]]),
                "propellant_25km_kg": stats([r["propellant_25km"] for r in flown]),
                "propellant_left_kg_passed": stats([r["propellant_left"] for r in ok]),
                "burn_propellant_kg_passed": stats([r["burn_propellant"] for r in ok]),
                "peak_g": stats([r["peak_g"] for r in rs if r["reached"]]),
                "peak_heat_flux": stats([r["peak_heat_flux"] for r in rs if r["reached"]])}

    summary = {"sweep": summ([r for r in rows if r["kind"] == "sweep"])}
    for lon in camp["lons"]:
        cr = [r for r in rows if r["kind"] == "campaign" and r["lon"] == float(lon)]
        if not cr:
            continue
        summary[lon] = summ([r for r in cr if r["run"] > 0])
        summary[lon]["error_free"] = next(r for r in cr if r["run"] == 0)
    label = LABEL + (f"; gate: DC-1's on the catch axis, centre of mass at {GATE} m (east, north, up; catch side east, "
                     "UNRESOLVED)" if GATE is not None else "; gate: S-08 over the tower base (as first run)")
    if GUIDANCE_SENSITIVITY:
        label += "; SENSITIVITY: entry guidance settings " + " ".join(GUIDANCE_SENSITIVITY) + " instead of " + " ".join(GUIDANCE_SETTINGS)
    if a.no_calibrate:
        label += "; SENSITIVITY: aim not calibrated by the guidance's steady miss"
    if a.runs is not None or a.lons is not None:
        label += f"; SENSITIVITY SUBSET: runs 0..{a.runs}, longitudes {a.lons}"
    (a.out / f"{a.name}.json").write_text(json.dumps({"label": label, "gate": GATE, "guidance_sensitivity": list(GUIDANCE_SENSITIVITY),
                                                        "guidance_settings": list(GUIDANCE_SENSITIVITY or GUIDANCE_SETTINGS),
                                                        "calibration_bias_en_m": {f"{k[0]} {k[1]:g}": v for k, v in bias.items()}, "summary": summary, "rows": rows}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

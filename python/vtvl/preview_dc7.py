"""The preview page's data from DC-7's linked run at the 0 deg tower (docs/specs/DC7_WHOLE_MISSION.md, DC7-05).

    python -m vtvl.preview_earth_moon --build-dir DIR --out FILE.html --dc7 --dc3-track runs/dc3_closest/N2_t0.30_cut.csv

ANALYSIS, HYPOTHETICAL VEHICLES (E3). Nothing here is new analysis: DC-7 flies the mission (`dc7_mission.fly`) and this
module samples it for drawing, in the page's existing data contract:
  launch   the no-payload ascent of DC-7 (the same C++ solution, re-flown by the Python reference for positions); the
           booster's return is DC-3's closest attempt, a DIFFERENT design (RB-c R2200_S500, run 1) from its own
           separation: drawn as a separate start, labelled BLOCKED (spec issue 2);
  moon     DC-7's TLI and G3 return with its recorded corrections, the Moon from the ephemeris file;
  entry    DC-7's guided entry (the flight the descent started from), with the descent given as facts and events;
  catch    DC-7's spacecraft capture at DC-1's gate; the booster catch NOT ATTEMPTED.
The refuelling (DC-4c) is given as events and facts only. Every value is an UNRESOLVED placeholder.
"""
from __future__ import annotations

import csv
import json
import math
import tempfile
from pathlib import Path

import numpy as np

from vtvl import ascent as A
from vtvl import dc4_budget as b4
from vtvl import dc5a_timing as t5
from vtvl import dc6c_descent as d6
from vtvl import dc7_mission as d7
from vtvl import preview_earth_moon as P
from vtvl import tower as T

LON = 0.0


def _km(x, d=4):
    return [round(float(v) / 1e3, d) for v in x]


def dc3_booster(track_csv: Path, t_sep_dc7: float) -> tuple[list, list, dict]:
    """DC-3's closest attempt (docs/reports/DC3_BOOSTER_CLOSURE.md) in the page's booster rows
    [t, x, y, z km, vx, vy, vz km/s, axis x, y, z, throttle]: ECI at its own liftoff, as the page's launch scene. Its
    clock is shifted so its separation is drawn at DC-7's (the shift is reported); its positions are its own. The axis
    is the body's x axis from its attitude; the throttle is DERIVED: the mass flow over the attempt's largest."""
    rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(track_csv, newline=""))]
    info = json.loads(Path(track_csv).with_suffix(".json").read_text())
    shift = t_sep_dc7 - rows[0]["t"]
    mdot = [0.0] + [max(0.0, (a["m"] - b["m"]) / (b["t"] - a["t"])) for a, b in zip(rows, rows[1:]) if b["t"] > a["t"]]
    top = max(mdot) or 1.0
    out = []
    for r, md in zip(rows, mdot):
        w, x, y, z = r["qw"], r["qx"], r["qy"], r["qz"]
        ax = [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)]
        out.append([round(r["t"] + shift, 3), *_km([r["x"], r["y"], r["z"]], 6), *_km([r["vx"], r["vy"], r["vz"]], 7),
                    *(round(c, 5) for c in ax), round(md / top, 4)])
    # the burns, from the mass flow (DERIVED): start and end of each run of decreasing mass
    burns, on = [], None
    for k in range(1, len(out)):
        if out[k][10] > 0.01 and on is None:
            on = out[k - 1][0]
        elif out[k][10] <= 0.01 and on is not None:
            burns.append([on, out[k - 1][0]])
            on = None
    g = info["glide"]
    t0 = out[0][0]
    phases = [["coasting (DC-3 attempt)", t0]]
    for a, b in burns:
        phases += [["burn (DC-3 attempt)", a], ["coasting (DC-3 attempt)", b]]
    phases.append(["gliding, landing burn not lit", g["start"] + shift])
    phases.sort(key=lambda x: x[1])
    ev = [[t0, "Booster (DC-3 attempt): separation",
           f"A different design (RB-c R2200_S500, run 1) from its own separation, drawn from here: its clock +{shift:.1f} s, "
           "its positions its own (spec issue 2)"]]
    ev += [[a, "Booster (DC-3 attempt): burn", f"{b - a:.1f} s (from the mass flow)"] for a, b in burns]
    ev += [[g["start"] + shift, "Booster (DC-3 attempt): glide to the landing", "fins steering; landing burn not yet lit"],
           [info["t_end"] + shift, "Booster: ground impact, return BLOCKED",
            f"{g['impact_distance_m']:.0f} m from the landing site, no landing ignition reached the gate; peak q "
            f"{info['flown']['peak_q'] / 1e3:.2f} kPa (DC-3 closed as infeasible)"]]
    facts = {"recovery_outcome": "BLOCKED (DC-3 closed as infeasible)", "booster_attempt": "DC-3 closest: RB-c R2200_S500 run 1",
             "booster_clock_shift_s": shift, "booster_miss_m": g["impact_distance_m"], "booster_flown_peak_q_kpa": info["flown"]["peak_q"] / 1e3,
             "booster_impact_zone_km": g["impact_distance_m"] / 1e3, "booster_propellant_used_kg": info["propellant"]["start_kg"] - info["propellant"]["left_kg"]}
    return out, ev, facts, phases


def lunar(exe: Path, o: dict) -> dict:
    k = o["_keep"]
    tli, craft_raw = k["tli"], k["craft"]
    t0 = tli["t_cutoff"]                                  # page time: from the TLI ignition
    craft = [[round(t0, 2), *_km(tli["end"]["r"], 3), *_km(tli["end"]["v"], 7)]]
    craft += [[round(t0 + c[0], 2), *_km(c[1], 3), *_km(c[2], 7)] for c in craft_raw]
    t_end = craft[-1][0]
    moon = [[round(float(tt), 1), *_km(t5.moon_at(exe, tli["tdb_s"] + float(tt)), 1)]
            for tt in list(np.arange(0.0, t_end, 7200.0)) + [t_end]]
    mt = [m[0] for m in moon]
    kp = int(np.argmin([math.dist(c[1:4], [float(np.interp(c[0], mt, [m[j] for m in moon])) for j in (1, 2, 3)]) for c in craft]))
    f = o["facts"]
    events = [[0.0, "Trans-lunar injection", f"{f['tli_dv']:.0f} m/s from the refuelled spacecraft, {tli['t_cutoff']:.1f} s burn"]]
    run_mccs = [e for e in o["timeline"] if e["event"].startswith("MCC-")]
    tli_met = next(e["met_s"] for e in o["timeline"] if e["event"] == "TLI ignition")
    events += [[e["met_s"] - tli_met, e["event"], e["note"]] for e in run_mccs]
    events += [[craft[kp][0], "Lunar flyby", f"{f['perilune_altitude_m'] / 1e3:.1f} km above the Moon, unbound"],
               [t_end, "Entry interface", f"{f['entry_speed']:.0f} m/s at {f['entry_fpa_deg']:.2f}°"]]
    events.sort(key=lambda e: e[0])
    utc = lambda name: next(e["utc"] for e in o["timeline"] if e["event"] == name)   # noqa: E731
    return {"craft": craft, "moon": moon, "era0": t5.era_rad(d7._utc(tli["tdb_s"])), "events": events,
            "facts": {"tli_utc": utc("TLI ignition") + "Z", "tli_dv_mps": round(f["tli_dv"]), "perilune_alt_km": round(f["perilune_altitude_m"] / 1e3, 1),
                      "perilune_t_s": craft[kp][0], "perilune_t_h": round(craft[kp][0] / 3600, 1), "entry_utc": utc("Entry interface") + "Z",
                      "entry_speed_mps": round(f["entry_speed"]), "entry_fpa_deg": round(f["entry_fpa_deg"], 2),
                      "gravity": "Earth (J2), Moon and Sun (G3)", "moon_model": "JPL Horizons ephemeris file",
                      "flyby": "unbound (a flyby, not an orbit)", "mcc_total_mps": round(f["mcc_total"], 2)}}


def entry(exe: Path, o: dict) -> dict:
    e = o["_keep"]["entry"]
    with tempfile.TemporaryDirectory() as d:
        log = Path(d) / "g.csv"
        g = d6.guided(exe, e["tdb"], e["state"], *e["aim_latlon"], e["mass"], log=log)
        rows = list(csv.DictReader(open(log, newline="")))
    if abs(g["guided"]["duration"] - e["guided"]["guided"]["duration"]) > 1e-9:
        raise RuntimeError("the logged entry is not the flight DC-7's descent started from")
    f = lambda r, k, s=1.0: round(float(r[k]) * s, 6)  # noqa: E731
    pick = rows[::4] + ([rows[-1]] if (len(rows) - 1) % 4 else [])
    track = [[f(r, "t"), f(r, "x_m", 1e-3), f(r, "y_m", 1e-3), f(r, "z_m", 1e-3), f(r, "vx_mps", 1e-3), f(r, "vy_mps", 1e-3),
              f(r, "vz_mps", 1e-3), f(r, "bank_deg", math.pi / 180.0), f(r, "g"), f(r, "altitude_m", 1e-3), f(r, "speed_mps"),
              f(r, "heat_flux_w_m2")] for r in pick]
    gg = g["guided"]
    dsc = o["_keep"]["descent_row"]
    ff = o["facts"]
    return {"track": track, "theta0": g["theta0"], "speed_mps": ff["entry_speed"], "fpa_deg": ff["entry_fpa_deg"],
            "range_km": None, "reached": gg["reached"], "miss_m": gg["miss_m"], "peak_g": gg["peak_g"],
            "peak_heat_flux": gg["peak_heat_flux"], "heat_load": gg["heat_load"], "reversals": gg["reversals"],
            "duration": gg["duration"], "ballistic_coefficient": g.get("ballistic_coefficient"),
            "descent": {"fall_s": dsc["fall_time"], "flip_s": dsc["flip_time"], "burn_s": dsc["burn_tgo"], "settle_s": dsc["settle_tgo"],
                        "flip_kg": dsc["flip_propellant"], "burn_kg": dsc["burn_propellant"], "settle_kg": dsc["settle_propellant"],
                        "gate_mass_kg": ff["gate_mass_kg"], "aim_uprange_m": dsc["aim_en_m"]}}


def catch(tower_exe: Path, o: dict) -> dict:
    tw = T.tower_from_file()
    v = T.interface_from_file(T.SPACECRAFT_FILE)
    cs = T.capture_from_file(T.SPACECRAFT_FILE)
    trace = o["_keep"]["trace"]
    keep = ("t", "x", "y", "z", "qw", "qx", "qy", "qz", "th0", "z0", "th1", "z1", "thrust")
    track = [[round(float(r[k]), 5) for k in keep] for r in trace[::2]]
    cap = o["facts"]["capture"]
    # the arm events, read off the trace (the row keeps only the outcome fields): the arms start to move, then stop
    th = [(r[0], r[8]) for r in track]
    arms = next((a for a, x in th if abs(x - th[0][1]) > math.radians(0.1)), None)
    closed = None
    if arms is not None:
        for i, (a, _) in enumerate(th):
            later = [y for b, y in th[i:] if b <= a + 1.0]
            if a > arms and th[-1][0] - a >= 1.0 and max(later) - min(later) < math.radians(0.01):
                closed = a
                break
    ship = {"name": v.name, "length_m": v.length, "max_thrust_n": cs.approach["max_thrust"], "x_cg_m": v.x_cg, "diameter_m": v.diameter,
            "hardpoints": [{"station_m": h.station, "azimuth_deg": h.azimuth_deg, "protrusion_m": h.protrusion, "radius_m": h.radius}
                           for h in v.hardpoints],
            "track": track, "outcome": cap["outcome"], "cap": cap["cap"], "reasons": cap["reasons"],
            "events": {"arms": arms, "closed": closed, "contact": cap["first_contact_s"], "cutoff": cap["cutoff_s"]},
            "contact": {"vz": cap["vertical_speed_at_contact_m_s"], "lateral": cap["lateral_error_at_contact_m"],
                        "tilt": cap["tilt_at_contact_deg"], "load_mn": max(cap["max_arm_load_n"]) / 1e6},
            "mass_kg": cap["mass_kg"], "propellant_used_kg": cap["propellant_used_kg"]}
    return {"tower": {"catch_x_m": tw.catch_x, "carriage_height_m": tw.carriage_height, "column_m": list(tw.column),
                      "arms": [{"pivot_x": a.pivot_x, "pivot_y": (1 if i == 0 else -1) * a.pivot_y, "length": a.length,
                                "radius": a.radius, "sign": 1 if i == 0 else -1} for i, a in enumerate(tw.arms)]},
            "vehicles": {"ship": ship}, "sequence": None, "booster_catch": "NOT ATTEMPTED (return BLOCKED, DC-3)"}


def build(exe: Path, tower_exe: Path, sweep: dict, dc3_track: Path) -> dict:
    o = d7.fly(exe, tower_exe, sweep, LON, keep=True)
    if not all(j["ok"] for j in o["joins"]):
        raise RuntimeError("a DC-7 join failed")
    veh = b4.same_engines(A.vehicle_from_file(), 0.0)
    res, stack, ship, telemetry, events, pad0 = P.ascent_tracks(exe, veh)
    asc = o["_keep"]["ascent"]
    if np.max(np.abs(np.array(res["y_cutoff"]) - np.array(asc["y_cutoff"]))) != 0.0:
        raise RuntimeError("the drawn ascent is not DC-7's")
    booster, bev, bfacts, bph = dc3_booster(dc3_track, float(res["t_separation"]))
    el, orb = P.orbit_track(exe, res)
    osc = res["osculating"]
    events["booster_phases"] = bph
    events["booster_end"] = booster[-1][0]
    refuel = [[e["met_s"], e["event"], e["note"]] for e in o["timeline"] if e["met_s"] > res["t_cutoff"] + 1.0 and e["event"] in (
        "Tanker insertion", "Docking", "Transfer complete, separation")]
    f = o["facts"]
    data = {
        "earth_radius_km": P.O.R_EARTH / 1e3, "moon_radius_km": 1737.4, "omega_earth": A.OMEGA_EARTH, "pad0_km": pad0,
        "site": {k: v for k, v in P.rc_site().items() if k in ("tower_e_m", "tower_n_m", "catch_height_m", "gate_height_m")},
        "diameter_m": 9.0,
        "launch": {"stack": stack, "ship": ship, "booster": booster, "booster_events": bev, "orbit": orb, "telemetry": telemetry,
                   "events": events,
                   "facts": {"insertion": f"{osc['perigee_altitude_m'] / 1e3:.1f} x {osc['apogee_altitude_m'] / 1e3:.1f} km, "
                                          f"{math.degrees(P.O.state_to_elements(np.array(res['y_cutoff'][:3]), np.array(res['y_cutoff'][3:6])).i):.1f} deg",
                             "period_min": round(el["period_s"] / 60, 1), "margin_kg": round(res["margin_kg"]), **bfacts,
                             "launch_utc": o["launch_utc"], "payload": "none (refuelled in orbit, DC-4)"}},
        "moonshot": lunar(exe, o),
        "entry": entry(exe, o),
        "catch": catch(tower_exe, o),
        "dc7": {"label": d7.LABEL, "lon": LON, "launch_utc": o["launch_utc"], "timeline": o["timeline"], "refuel_events": refuel,
                "ledger": o["ledger"], "joins": {"checked": len(o["joins"]), "passed": sum(j["ok"] for j in o["joins"])},
                "outcome": o["outcome"], "booster": o["booster"], "tower": o["tower"],
                "facts": {"rendezvous_dv": f["rendezvous_dv"], "delivered_kg": f["delivered_kg"], "propellant_left_kg": f["propellant_left_kg"]}},
    }
    return data

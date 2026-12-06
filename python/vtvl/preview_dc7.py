"""The preview page's data from DC-7's linked run at the 0 deg tower (docs/specs/DC7_WHOLE_MISSION.md, DC7-05).

    python -m vtvl.preview_earth_moon --build-dir DIR --out FILE.html --dc7 [--dc3-plan FILE] [--rbc DIR]

ANALYSIS, HYPOTHETICAL VEHICLES (E3). Nothing here is new analysis: DC-7 flies the mission (`dc7_mission.fly`) and this
module samples it for drawing, in the page's existing data contract:
  launch   the no-payload ascent of DC-7 (the same C++ solution, re-flown by the Python reference for positions); the
           booster's return is DC-3's that reaches the S-08 gate (PV-01), a DIFFERENT design (RB-c R2200_S500, run 1),
           flown now from its margin plan and drawn from its own separation; its catch INFEASIBLE (propellant);
  moon     DC-7's TLI and G3 return with its recorded corrections, the Moon from the ephemeris file;
  entry    DC-7's guided entry (the flight the descent started from), with the descent given as facts and events;
  catch    DC-7's spacecraft capture at DC-1's gate; the booster catch INFEASIBLE (propellant).
The refuelling (DC-4c) is given as events and facts only. Every value is an UNRESOLVED placeholder.
"""
from __future__ import annotations

import csv
import datetime as dt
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


DC3_PLAN = Path(__file__).resolve().parents[2] / "data" / "dc3" / "margin_481.267.csv"   # tracked (data/dc3/README.md)
RBC = Path(__file__).resolve().parents[2] / "data" / "dc3" / "rbc"


def dc3_flight(exe: Path, plan: Path = DC3_PLAN, rbc: Path = RBC, csv_out: Path | None = None) -> tuple[Path, dict]:
    """PV-01: DC-3's return that reaches the S-08 gate, flown now (the guided 6-DoF with the current defaults, G-A1 and
    G-A2) from its margin plan; the samples go to `csv_out` (a temporary file if None). Returns (csv, the JSON)."""
    import subprocess
    from vtvl import landing_opt as L
    from vtvl import rb_guided_study as G
    c = next(x for x in L.CASES if x["case"] == "N2_t0.30_cut")
    vehicle = G.vehicles(exe, [rbc / c["design"]])[c["design"]]
    if csv_out is None:
        csv_out = Path(tempfile.mkdtemp()) / "dc3_gate.csv"
    r = subprocess.run(L.stage2_args(exe, vehicle, c, plan) + ["--guided6-csv", str(csv_out)], capture_output=True, text=True)
    o = json.loads(r.stdout)["recovery"]
    if o["outcome"] != "GATE_REACHED":
        raise RuntimeError(f"DC-3's return did not reach the gate: {o['outcome']}, {o.get('reason')}")
    return csv_out, o


def dc3_booster(track_csv: Path, info: dict, t_sep_dc7: float) -> tuple[list, list, dict, list]:
    """DC-3's return (PV-01) in the page's booster rows [t, x, y, z km, vx, vy, vz km/s, axis x, y, z, throttle]: ECI
    at its own liftoff, as the page's launch scene. Its clock is shifted so its separation is drawn at DC-7's (the shift
    is reported); its positions are its own. The axis is the body's x axis from its attitude; the throttle is DERIVED:
    the mass flow over the flight's largest."""
    rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(track_csv, newline=""))]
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
    if on is not None:
        burns.append([on, out[-1][0]])
    g = info["glide"]
    lp = info["landing_plan"]
    t_ig = info["glide"]["landing_ignition"] + shift
    t0 = out[0][0]
    phases = [["coasting (DC-3)", t0]]
    for a, b in burns:
        name = "landing burn (DC-3)" if a >= t_ig - 1.0 else "burn (DC-3)"
        phases += [[name, a], ["coasting (DC-3)", b]]
    phases = [p for p in phases if not (p[0] == "coasting (DC-3)" and p[1] >= out[-1][0] - 1e-6)]
    phases.append(["gliding (DC-3)", g["start"] + shift])
    phases.sort(key=lambda x: x[1])
    gate = {q["name"].split(" [")[0]: q["value"] for q in info["gate"]}
    left = info["propellant"]["left_kg"]
    ev = [[t0, "Booster (DC-3): separation",
           f"A different design (RB-c R2200_S500, run 1) from its own separation, drawn from here: its clock +{shift:.1f} s, "
           "its positions its own"]]
    ev += [[a, "Booster (DC-3): " + ("landing burn" if a >= t_ig - 1.0 else "burn"), f"{b - a:.1f} s (from the mass flow)"]
           for a, b in burns]
    ev += [[g["start"] + shift, "Booster (DC-3): glide to the landing", "grid fins steering"],
           [info["t_end"] + shift, "Booster: at the approach gate",
            f"{gate['horizontal position error']:.2f} m off, {gate['vertical position error']:+.1f} m, "
            f"{gate['horizontal speed']:.2f} m/s sideways, {gate['vertical speed']:+.1f} m/s; {left / 1e3:.2f} t left. "
            "Tower catch INFEASIBLE: DC-1's capture needs at least 14 t"]]
    facts = {"recovery_outcome": "REACHES THE GATE; catch infeasible (propellant)", "recovery_short": "at the gate; no catch",
             "booster_attempt": "DC-3: RB-c R2200_S500 run 1, margin plan at 481.3 s",
             "booster_clock_shift_s": shift, "booster_gate": gate, "booster_flown_peak_q_kpa": info["flown"]["peak_q"] / 1e3,
             "booster_propellant_left_kg": left, "booster_plan_start_error_m": lp["start_position_error_m"],
             "booster_propellant_used_kg": info["propellant"]["start_kg"] - left}
    return out, ev, facts, phases


REFUEL_STEP_S = 60.0          # PV-02: drawing samples (the joins use the exact segment ends, not these)


def _lvlh(rs, vs, rt):
    """The tanker relative to the spacecraft in the spacecraft's LVLH: (R-bar up, V-bar along, H) km."""
    rs, vs, d = np.asarray(rs), np.asarray(vs), np.asarray(rt) - np.asarray(rs)
    up = rs / np.linalg.norm(rs)
    h = np.cross(rs, vs)
    h /= np.linalg.norm(h)
    along = np.cross(h, up)
    return [round(float(d @ up) / 1e3, 6), round(float(d @ along) / 1e3, 6), round(float(d @ h) / 1e3, 6)]


def refuel(exe: Path, o: dict) -> dict:
    """PV-02: the spacecraft and the tanker from the tanker's insertion to the TLI ignition, from DC-7's chosen DC-4c
    day. Page time: seconds from the tanker's insertion. Every coast is `propagate --g3` (DC-4c's model, no drag as
    adopted); each segment's end comes from a one-time call (exact), the drawing samples from a second call.
    Join R1: the replayed rendezvous ends at DC-4c's contact states (0.1 m, 1e-4 m/s). Join R2: the separation's
    distance at the TLI equals SEP-05's record (1 m), from the same sample times as DC-4c."""
    from vtvl import dc4b_rendezvous as r4
    from vtvl import dc4c_campaign as c4
    k = o["_keep"]
    ch, ins, tk_ins, launch, sc_epoch = k["c4"], k["sc_ins"], k["tk_ins"], k["launch"], k["sc_epoch"]
    rv, tk, led = ch["rendezvous"], ch["tanker"], ch["ledger"]["tankers"][0]
    ob, ms = rv["rendezvous"], ch["separation"]
    e0 = t5.tdb_s(sc_epoch)
    r0, v0 = t5.rot_z(t5.era_rad(launch), ins["r"]), t5.rot_z(t5.era_rad(launch), ins["v"])
    t_ins = tk["t_insert"]                                     # the tanker's insertion, from the spacecraft's
    tk_epoch = sc_epoch + dt.timedelta(seconds=t_ins)
    er = t5.tdb_s(tk_epoch)
    sc = t5.propagate_g3(exe, r0, v0, e0, [t_ins])[-1]        # as dc4b_rendezvous.tanker_day (G3, no drag)
    ys = (list(sc["r"]), list(sc["v"]))
    yt = r4.inertial(tk_ins, dt.datetime.fromisoformat(rv["launch_utc"]))
    yt = (list(yt[0]), list(yt[1]))
    ship, tank, rel = [], [], []

    def put(t, s_sc, s_tk):
        ship.append([round(t, 3), *_km(s_sc["r"], 4), *_km(s_sc["v"], 7)])
        tank.append([round(t, 3), *_km(s_tk["r"], 4), *_km(s_tk["v"], 7)])
        rel.append([round(t, 3), *_lvlh(s_sc["r"], s_sc["v"], s_tk["r"])])

    def leg(ta, tb, a, b, epoch, step):
        """Both craft from ta to tb (s, page time); a, b their states at ta. Returns their exact states at tb."""
        n = int((tb - ta) // step)
        ts = [j * step for j in range(1, n + 1) if j * step < tb - ta - 1e-6]
        if ts:
            sa = t5.propagate_g3(exe, a[0], a[1], epoch + ta, ts)
            sb = t5.propagate_g3(exe, b[0], b[1], epoch + ta, ts)
            for tt, x, y in zip(ts, sa, sb):
                put(ta + tt, x, y)
        ea = t5.propagate_g3(exe, a[0], a[1], epoch + ta, [tb - ta])[-1]
        eb = t5.propagate_g3(exe, b[0], b[1], epoch + ta, [tb - ta])[-1]
        put(tb, ea, eb)
        return (list(ea["r"]), list(ea["v"])), (list(eb["r"]), list(eb["v"]))

    put(0.0, {"r": ys[0], "v": ys[1]}, {"r": yt[0], "v": yt[1]})
    burns = sorted(ob["burns"], key=lambda b: b["t"])
    t = 0.0
    for b in burns + [{"t": ob["t_contact"], "dv": [0.0, 0.0, 0.0]}]:
        if b["t"] > t:
            step = 1.0 if b["t"] - t <= 60.0 else REFUEL_STEP_S
            ys, yt = leg(t, b["t"], ys, yt, er, step)
            t = b["t"]
        yt = (yt[0], [x + d for x, d in zip(yt[1], b["dv"])])
    joins = [{"join": "R1", "what": "the replayed tanker at contact = DC-4c's (m)", "value": math.dist(yt[0], ob["tanker_end"]["r"]), "tol": 0.1},
             {"join": "R1", "what": "the replayed tanker's velocity at contact = DC-4c's (m/s)", "value": math.dist(yt[1], ob["tanker_end"]["v"]), "tol": 1e-4},
             {"join": "R1", "what": "the replayed spacecraft at contact = DC-4c's (m)", "value": math.dist(ys[0], ob["target_end"]["r"]), "tol": 0.1}]
    # docked: the pair through the transfer (DC-4c MOM-01, the same call); page time from here: the tanker's insertion
    tc = ob["t_contact"]
    mom = ms["momentum"]
    m_sc, m_tk = mom["m_spacecraft_kg"], mom["m_tanker_kg"]
    vc = [(m_sc * a + m_tk * b) / (m_sc + m_tk) for a, b in zip(ob["target_end"]["v"], ob["tanker_end"]["v"])]
    sep = ms["separation"]
    te = sep["t_s"] - t_ins                                    # the separation, page time
    pair = (list(ob["target_end"]["r"]), vc)
    pa, _ = leg(tc, te, pair, pair, er, REFUEL_STEP_S)
    pe = t5.propagate_g3(exe, ob["target_end"]["r"], vc, e0 + t_ins + tc, [sep["t_s"] - (t_ins + tc)])[0]
    joins.append({"join": "R1", "what": "the pair at separation = DC-4c's coast (m)", "value": math.dist(pa[0], pe["r"]), "tol": 0.1})
    # separated: the same sample times as DC-4c's SEP-02 (so the distance at the TLI is its record), drawn every minute
    push, _, _, _, step = c4.SEPARATION
    t_tli = ch["t_tli_s"]
    n = int((t_tli - sep["t_s"]) // step)
    ts = [j * step for j in range(1, n + 1)] + [t_tli - sep["t_s"]]
    s_sc = t5.propagate_g3(exe, pe["r"], [a + d for a, d in zip(pe["v"], sep["spacecraft_dv"])], e0 + sep["t_s"], ts)
    s_tk = t5.propagate_g3(exe, pe["r"], [a + d for a, d in zip(pe["v"], sep["tanker_dv"])], e0 + sep["t_s"], ts)
    every = max(1, int(REFUEL_STEP_S // step))
    for j in list(range(every - 1, len(ts), every)) + ([len(ts) - 1] if (len(ts) % every) else []):
        put(te + ts[j], s_sc[j], s_tk[j])
    joins.append({"join": "R2", "what": "the distance at the TLI = SEP-05's record (m)",
                  "value": abs(math.dist(s_sc[-1]["r"], s_tk[-1]["r"]) - sep["at_tli_m"]), "tol": 1.0})
    for j in joins:
        j["ok"] = bool(j["value"] <= j["tol"])
    if not all(j["ok"] for j in joins):
        raise RuntimeError("a refuelling join failed: " + "; ".join(f"{j['what']} {j['value']:.3g}" for j in joins if not j["ok"]))
    # masses (DERIVED between the recorded points): the burns' own masses; boil-off and the transfer linear
    tl = {e["event"]: e for e in o["timeline"]}
    tli_met = tl["TLI ignition"]["met_s"]
    t_tli_page = tli_met - (tl["Tanker insertion"]["met_s"])
    mass = {"spacecraft": [[0.0, None], [tc, c4.b5.DRY_KG + led["receiver_before"]], [te, c4.b5.DRY_KG + led["receiver_after"]],
                           [t_tli_page, tl["TLI ignition"]["mass_kg"]]],
            "tanker": [[0.0, tk_ins["mass_kg"]]] + [[round(b["t"], 3), b["mass_after"]] for b in burns]
                      + [[tc, c4.TANKER_DRY_KG + led["propellant_contact"]], [te, c4.TANKER_DRY_KG + led["propellant_end"]]]}
    sc_at_ins = sc_mass_at(o, t_ins)
    mass["spacecraft"][0][1] = sc_at_ins
    pulses = [b for b in burns if b["name"].startswith("approach")]      # the final approach (FA-01/02), one event
    big = [b for b in burns if not b["name"].startswith("approach")]
    ev = [[0.0, "Tanker insertion", f"{tk_ins['mass_kg'] / 1e3:.1f} t; the spacecraft "
           f"{math.sqrt(sum(x * x for x in rel[0][1:])):,.0f} km away"]]
    for b in big:
        dv = math.sqrt(sum(x * x for x in b["dv"]))
        ev.append([round(b["t"], 3), "Tanker: " + b["name"], (f"{dv:.2f} m/s" if dv >= 0.01 else f"{dv * 1e3:.1f} mm/s") + "; "
                   f"{(b['mass_before'] - b['mass_after']):.1f} kg"])
    if pulses:
        ev.append([round(pulses[0]["t"], 3), "Tanker: final approach",
                   f"from {ob['standoff']:.0f} m: {len(pulses)} pulses, {sum(math.sqrt(sum(x * x for x in p['dv'])) for p in pulses):.3f} m/s "
                   f"in all, {ob['approach_s']:.0f} s"])
    ev += [[round(tc, 3), "Docking", f"closing at {ob['contact_speed']:.3f} m/s, {ob['lateral_offset']:.3f} m off the axis"],
           [round(te, 3), "Transfer complete, separation", f"{led['delivered'] / 1e3:.1f} t delivered in {led['duration'] / 60:.0f} min; "
            f"the tanker pushed {push:.2f} m/s forward (SEP-01-A2)"],
           [round(t_tli_page, 3), "TLI ignition", f"the craft {sep['at_tli_m'] / 1e3:.1f} km apart (SEP-05)"]]
    ev.sort(key=lambda e: e[0])
    return {"ship": ship, "tanker": tank, "rel": rel, "events": ev, "mass": mass, "joins": joins,
            "era0": t5.era_rad(tk_epoch), "t_end": t_tli_page, "t_contact": tc, "t_separation": te,
            "facts": {"tanker_insertion_utc": tk_epoch.isoformat(timespec="seconds") + "Z", "rendezvous_dv": ob["dv_total"],
                      "delivered_kg": led["delivered"], "transfer_s": led["duration"], "push_mps": push,
                      "at_tli_km": sep["at_tli_m"] / 1e3, "hold_m": ob["hold_distance"], "standoff_m": ob["standoff"],
                      "gravity": "Earth (J2), Moon and Sun (G3), as DC-4c"}}


def sc_mass_at(o: dict, t_from_sc_ins: float) -> float:
    """The spacecraft's mass at a time after its insertion, between the ledger's points (boil-off linear: DERIVED)."""
    k = o["_keep"]
    led = k["c4"]["ledger"]["tankers"][0]
    from vtvl import dc4c_campaign as c4
    m_ins, m_c = k["sc_ins"]["mass_kg"], c4.b5.DRY_KG + led["receiver_before"]
    return m_ins + (m_c - m_ins) * t_from_sc_ins / led["t_start"]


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
    # PV-04: the spacecraft's mass, DC-7's own timeline values (each recorded at its event, before that event's burn):
    # [page time, mass]; constant between the burns, linear during the finite TLI burn (DERIVED for drawing)
    tl_ev = [e for e in o["timeline"] if e["met_s"] >= tli_met - 1e-6 and e["mass_kg"] is not None
             and (e["event"].startswith(("TLI", "MCC-")) or e["event"] == "Entry interface")]
    mass = [[round(e["met_s"] - tli_met, 3), e["mass_kg"], e["event"]] for e in tl_ev]
    for ev_ in events:
        m_at = next((m[1] for m in reversed(mass) if m[0] <= ev_[0] + 1e-6), None)
        if m_at is not None and ev_[1] != "Trans-lunar injection":
            ev_[2] += f"; {m_at / 1e3:.2f} t"
    utc = lambda name: next(e["utc"] for e in o["timeline"] if e["event"] == name)   # noqa: E731
    return {"craft": craft, "moon": moon, "era0": t5.era_rad(d7._utc(tli["tdb_s"])), "events": events, "mass": mass,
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


def descent(exe: Path, o: dict) -> dict:
    """PV-03: DC-7's fall, flip, landing burn and settle, from the end of entry guidance to DC-1's gate. The C++ descent
    is re-run with DC-7's own settings (they are set by dc7_mission.fly) and its segments written, then replayed by the
    independent descent_ref and sampled in the tower frame (x east = the catch side, y north, z up from the column's
    base), in the capture's row format with t < 0 (the gate at t = 0). Join D1: the replay ends at DC-7's gate state
    (J6's 0.1 m). The thrust drawn is the descent engines' throttle times the catch engines' rating (the flame's size
    shows the throttle; DERIVED for drawing)."""
    from scipy.integrate import solve_ivp
    from vtvl import descent_ref as dr
    k = o["_keep"]
    e, dsc = k["entry"], k["descent_row"]
    g = e["guided"]
    final = g["guided"]["final"]
    tf = dsc["final_tdb_s"]
    with tempfile.TemporaryDirectory() as d:
        seg = Path(d) / "s.csv"
        rr = d6.descent(exe, tf, final, e["mass"], LON, False, segments=seg)
        segs = dr.read_segments(seg)
    if math.dist(rr["end"]["pos"], dsc["end"]["pos"]) > 1e-9:
        raise RuntimeError("the re-run descent is not DC-7's")
    theta0 = t5.era_rad(d7._utc(tf))                     # as DC-7's J6 (the Earth's rotation angle at the descent's start)
    lat = d6.TOWER_LAT
    ex, nx, ux = dr.enu_axes(math.radians(lat), math.radians(LON))
    y = np.zeros(8)
    y[:6] = final["r"] + final["v"]
    y[6] = e["mass"]
    rows, phases = [], []
    cs = T.capture_from_file(T.SPACECRAFT_FILE)
    v = T.interface_from_file(T.SPACECRAFT_FILE)
    t_gate = segs[-1]["t_end"]
    for sgm in segs:
        if not phases or phases[-1][0] != sgm["phase"]:
            phases.append([sgm["phase"], round(sgm["t"] - t_gate, 3)])
        if sgm["t_end"] <= sgm["t"]:
            continue
        sol = solve_ivp(lambda _t, yy, s_=sgm: dr.rhs(yy, s_["b"], s_["belly"], s_["engines"], s_["accel"]),
                        (sgm["t"], sgm["t_end"]), y, method="DOP853", rtol=dr.RTOL, atol=dr.ATOL, dense_output=True)
        if not sol.success:
            raise RuntimeError(sol.message)
        step = 0.5 if sgm["phase"] == "fall" else 0.1
        for t in list(np.arange(sgm["t"], sgm["t_end"], step)) + [sgm["t_end"]]:
            yy = sol.sol(t)
            p, w = dr.tower_point(yy, t, theta0, lat, LON)
            th = theta0 + dr.OMEGA_EARTH * t
            c, sn = math.cos(-th), math.sin(-th)
            rot = np.array([[c, -sn, 0.0], [sn, c, 0.0], [0.0, 0.0, 1.0]])
            if sgm["belly"]:
                ax = w / (np.linalg.norm(w) or 1.0)
            else:
                b = rot @ np.asarray(sgm["b"])
                ax = np.array([b @ ex, b @ nx, b @ ux])
            thr = 0.0
            if sgm["engines"]:
                pa = dr.atmosphere(max(dr.height(yy[:3]), 0.0))[0]
                isp = dr.isp_at_pressure(dr.V.isp_sl, dr.V.isp_vac, pa)
                f_av = dr.V.max_thrust * isp / dr.V.isp_sl
                thr = min(max(sgm["accel"] * yy[6] / f_av, dr.V.throttle_min), dr.V.throttle_max)
            q = d6k_capture_q(ax)
            arm = cs.arms["open_deg"] * T.DEG
            rows.append([round(float(t - t_gate), 3), *(round(float(x), 3) for x in p), *(round(float(x), 6) for x in q),
                         arm, 0.0, arm, 0.0, round(float(thr) * cs.approach["max_thrust"], 1)])
        y = sol.y[:, -1]
    end = rows[-1][1:4]
    d1 = math.dist(end, dsc["end"]["pos"])
    join = {"join": "D1", "what": "the replayed descent at the gate = DC-7's gate state (m)", "value": d1, "tol": 0.1, "ok": d1 <= 0.1}
    if not join["ok"]:
        raise RuntimeError(f"join D1 failed: {d1:.3g} m")
    names = {"fall": "Fall (belly first)", "flip": "Flip", "burn": "Landing burn", "settle": "Settle to the gate"}
    ev = [[ph[1], names.get(ph[0], ph[0]), ""] for ph in phases]
    ev[0][2] = f"from 25 km, {math.dist([0, 0, 0], dsc['start']['vel']):.0f} m/s ground speed"
    for x in ev:
        if x[1] == "Flip":
            x[2] = f"{dsc['flip_time']:.1f} s, {dsc['flip_propellant']:.0f} kg"
        elif x[1] == "Landing burn":
            x[2] = f"{dsc['burn_tgo']:.1f} s, {dsc['burn_propellant']:.0f} kg"
        elif x[1] == "Settle to the gate":
            x[2] = f"{(dsc['settle_tgo'] or 0):.1f} s, {(dsc['settle_propellant'] or 0):.0f} kg"
    return {"rows": rows, "events": ev, "join": join, "t0": rows[0][0]}


def d6k_capture_q(axis) -> list:
    """The attitude dc6d_catch.capture_state gives a body axis: DC-1's upright vehicle tilted by the shortest rotation."""
    z = np.array([0.0, 0.0, 1.0])
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    ax = np.cross(z, a)
    n = np.linalg.norm(ax)
    if n < 1e-12:
        q_tilt = np.array([1.0, 0.0, 0.0, 0.0]) if a[2] > 0 else np.array([0.0, 1.0, 0.0, 0.0])
    else:
        ang = math.acos(float(np.clip(z @ a, -1.0, 1.0)))
        q_tilt = np.concatenate([[math.cos(ang / 2)], math.sin(ang / 2) * ax / n])
    q = T.q_mul(q_tilt, T.UPRIGHT)
    return list(q / np.linalg.norm(q))


def catch(tower_exe: Path, o: dict, dsc: dict | None = None) -> dict:
    tw = T.tower_from_file()
    v = T.interface_from_file(T.SPACECRAFT_FILE)
    cs = T.capture_from_file(T.SPACECRAFT_FILE)
    trace = o["_keep"]["trace"]
    keep = ("t", "x", "y", "z", "qw", "qx", "qy", "qz", "th0", "z0", "th1", "z1", "thrust")
    track = [[round(float(r[k]), 5) for k in keep] for r in trace[::2]]
    if dsc is not None:                                   # PV-03: the descent before the gate (t < 0)
        track = [r for r in dsc["rows"] if r[0] < 0.0] + track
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
            "mass_kg": cap["mass_kg"], "propellant_used_kg": cap["propellant_used_kg"],
            "descent": None if dsc is None else {"t0": dsc["t0"], "events": dsc["events"], "join": dsc["join"]}}
    return {"tower": {"catch_x_m": tw.catch_x, "carriage_height_m": tw.carriage_height, "column_m": list(tw.column),
                      "arms": [{"pivot_x": a.pivot_x, "pivot_y": (1 if i == 0 else -1) * a.pivot_y, "length": a.length,
                                "radius": a.radius, "sign": 1 if i == 0 else -1} for i, a in enumerate(tw.arms)]},
            "vehicles": {"ship": ship}, "sequence": None, "booster_catch": d7.BOOSTER_CATCH + ": DC-3's return reaches the gate "
            "with 5.34 t; DC-1's capture needs at least 14 t"}


def build(exe: Path, tower_exe: Path, sweep: dict, dc3_plan: Path = DC3_PLAN, rbc: Path = RBC) -> dict:
    o = d7.fly(exe, tower_exe, sweep, LON, keep=True)
    if not all(j["ok"] for j in o["joins"]):
        raise RuntimeError("a DC-7 join failed")
    veh = b4.same_engines(A.vehicle_from_file(), 0.0)
    res, stack, ship, telemetry, events, pad0 = P.ascent_tracks(exe, veh)
    asc = o["_keep"]["ascent"]
    if np.max(np.abs(np.array(res["y_cutoff"]) - np.array(asc["y_cutoff"]))) != 0.0:
        raise RuntimeError("the drawn ascent is not DC-7's")
    track, info = dc3_flight(exe, dc3_plan, rbc)
    booster, bev, bfacts, bph = dc3_booster(track, info, float(res["t_separation"]))
    el, orb = P.orbit_track(exe, res)
    osc = res["osculating"]
    events["booster_phases"] = bph
    events["booster_end"] = booster[-1][0]
    refuel_ev = [[e["met_s"], e["event"], e["note"]] for e in o["timeline"] if e["met_s"] > res["t_cutoff"] + 1.0 and e["event"] in (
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
        "catch": catch(tower_exe, o, descent(exe, o)),
        "refuel": refuel(exe, o),
        "dc7": {"label": d7.LABEL, "lon": LON, "launch_utc": o["launch_utc"], "timeline": o["timeline"], "refuel_events": refuel_ev,
                "ledger": o["ledger"], "joins": {"checked": len(o["joins"]), "passed": sum(j["ok"] for j in o["joins"])},
                "outcome": o["outcome"], "booster": o["booster"], "tower": o["tower"],
                "facts": {"rendezvous_dv": f["rendezvous_dv"], "delivered_kg": f["delivered_kg"], "propellant_left_kg": f["propellant_left_kg"]}},
    }
    return data

"""DC-7: the whole mission, linked end to end, error-free, at each tower (docs/specs/DC7_WHOLE_MISSION.md).

    python -m vtvl.dc7_mission --exe vtvl_orbit --tower-exe vtvl_tower --out DIR [--sweep dc6a_sweep.json]
        [--lons 0 330 225] [--dc6e DIR]       (--sweep: optional; DC6A_SWEEP's epochs otherwise)

ANALYSIS, HYPOTHETICAL VEHICLES (E3). Not one simulation: each step is the driver that made its report, and every join
between them is checked (DC7-02). The booster flies to separation. Its return is DC-3's (a different design): it
reaches the approach gate, but its tower catch is INFEASIBLE by propellant (DC-3 closed 2026-12-06, DC7-03 as
updated by the preview spec PV-01). Every value is an UNRESOLVED placeholder.
"""
from __future__ import annotations

import argparse
import csv as _csv
import dataclasses
import datetime as dt
import json
import math
import tempfile
from pathlib import Path

import numpy as np

from vtvl import ascent as A
from vtvl import dc4_budget as b4
from vtvl import dc4c_campaign as c4
from vtvl import dc5a_timing as t5
from vtvl import dc5b_burn as b5
from vtvl import dc5c_campaign as c5
from vtvl import dc6a_campaign as a6
from vtvl import dc6c_descent as d6
from vtvl import dc6d_catch as k6
from vtvl import dc6e_campaign as e6
from vtvl import descent_ref as dr
from vtvl import tower as T

LONS = (0.0, 330.0, 225.0)
# DC-6a's sweep rows for the three towers: the only value DC-4c reads from them is the TLI epoch to keep (DC4-06-A4).
# Used when no sweep file is given (the file is generated output, not committed).
DC6A_SWEEP = {"rows": [{"lon": 0.0, "chosen": {"tli_epoch": "2027-01-28T16:11:51.895448"}},
                       {"lon": 330.0, "chosen": {"tli_epoch": "2027-01-28T17:42:56.630936"}},
                       {"lon": 225.0, "chosen": {"tli_epoch": "2027-01-28T01:02:51.570430"}}]}
REL = 1e-9                     # DC7-02: the joins' relative tolerance unless stated
DOCK_M = 0.01                  # J2: the G3 coast against the rendezvous's spacecraft at contact
REPLAY_M, REPLAY_MPS = 0.01, 1e-5   # J5: the return re-flown from its TLI with its recorded corrections, against its states
FRAME_M, FRAME_MPS = 0.1, 1e-3     # J6: the guided entry's end in the tower frame (Python's Earth rotation) against the
                                   # descent's start (the C++'s)
CAPTURE_M = 1e-4               # J7: the capture trace's first row against the hand-over (the trace's printed digits)
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLES (E3): DC-7 whole mission, error-free, linked from the reports' drivers with every "
         "join checked; the booster's return (DC-3, a different design) reaches the gate, its tower catch INFEASIBLE (propellant); "
         "every value UNRESOLVED")
# DC-3 closed 2026-12-06 (docs/reports/DC3_GLIDE_PREDICTOR_STUDY.md, DC3_CAPTURE_STUDY.md): the booster's return, as
# DC-3's design (RB-c R2200_S500 run 1, not DC-7's booster), reaches the S-08 gate; its catch is infeasible by propellant.
BOOSTER_RETURN = "REACHES THE GATE (DC-3, a different design)"
BOOSTER_WHY = ("DC-3: the margin plan at 481.3 s reaches the S-08 approach gate in 6-DoF with 5.34 t; DC-1's capture "
               "needs at least 14 t (docs/reports/DC3_CAPTURE_STUDY.md)")
BOOSTER_CATCH = "INFEASIBLE (propellant)"


class JoinError(RuntimeError):
    pass


def _rel(a, b) -> float:
    a, b = np.asarray(a, float), np.asarray(b, float)
    return float(np.linalg.norm(a - b) / max(np.linalg.norm(b), 1e-300))


def join(joins: list, name: str, what: str, got, want, tol: float, kind: str = "rel") -> None:
    """Record one join check; a failure stops the run with its name (DC7-02)."""
    d = _rel(got, want) if kind == "rel" else float(np.linalg.norm(np.asarray(got, float) - np.asarray(want, float)))
    ok = bool(d <= tol)
    joins.append({"join": name, "what": what, "difference": d, "kind": kind, "tolerance": tol, "ok": ok})
    if not ok:
        raise JoinError(f"{name} ({what}): difference {d:.3e} over {tol:.1e} ({kind})")


def _utc(tdb: float) -> dt.datetime:
    return t5.J2000_UTC + dt.timedelta(seconds=tdb - t5.TT_MINUS_UTC)


def _iso(x: dt.datetime) -> str:
    return x.isoformat(timespec="milliseconds")


def g3(exe: Path, r, v, epoch_tdb: float, times, atol: float) -> list[dict]:
    """t5.propagate_g3 with the absolute tolerance given: the return's coasts between corrections use t5's (1e-6); its
    last arc to the entry is found by the corrections' evaluator (`evaluate`, 1e-9). J5 replays each at its own."""
    o = t5.run(exe, "propagate", "--g3", t5.MOON_FILE, t5.SUN_FILE, f"g3:{epoch_tdb!r}", t5.RTOL, atol, *map(repr, r),
               *map(repr, v), "0", *map(repr, times))
    if not o["ok"]:
        raise RuntimeError("propagation failed")
    return o["samples"]


def ascent(exe: Path) -> dict:
    """Phase 18c's ascent with no payload (as DC-4c): the booster to separation, the spacecraft to insertion."""
    r = A.run_cpp(exe, b4.same_engines(A.vehicle_from_file(), 0.0), A.mission_from_file(), losses_assumed=A.sizing_losses())
    if not (r["ok"] and r["solved"] and not r["violations"]):
        raise RuntimeError("the no-payload ascent did not solve cleanly")
    return r


def fly(exe: Path, tower_exe: Path, sweep: dict, lon: float, keep: bool = False) -> dict:
    """One tower: launch to the end of the catch. keep: also return the samples the preview draws."""
    joins, ledger, timeline = [], [], []
    # --- ascent (Phase 18c, no payload) ---
    asc = ascent(exe)
    # --- refuelling (DC-4c as adopted) ---
    c4out = c4.campaign(exe, sweep, lon)
    ch = next((t for t in c4out["tried"] if t["day"] == c4out["chosen_day"]), None)
    if ch is None:
        raise RuntimeError("DC-4c found no feasible day")
    launch = dt.datetime.fromisoformat(ch["launch_utc"])
    sc_epoch = dt.datetime.fromisoformat(ch["sc_insertion_utc"])
    ins = c4out["spacecraft_insertion"]
    y = asc["y_cutoff"]
    # J1: ascent -> orbit
    join(joins, "J1", "insertion position (pad-fixed)", ins["r"], y[0:3], REL)
    join(joins, "J1", "insertion velocity", ins["v"], y[3:6], REL)
    join(joins, "J1", "insertion mass", [ins["mass_kg"]], [y[6]], REL)
    join(joins, "J1", "insertion time = launch + cut-off (s)", [(sc_epoch - launch).total_seconds()], [asc["t_cutoff"]],
         1e-5, "abs")   # the UTC strings keep microseconds
    era = t5.era_rad(launch)
    r0, v0 = t5.rot_z(era, ins["r"]), t5.rot_z(era, ins["v"])
    led = ch["ledger"]
    L0 = led["tankers"][0]
    join(joins, "J1", "spacecraft propellant at insertion (ledger)", [led["receiver_insert"]], [ins["mass_kg"] - b5.DRY_KG], REL)
    # J2: coast -> docking
    o = ch["rendezvous"]["rendezvous"]
    tk = ch["tanker"]
    e0 = t5.tdb_s(sc_epoch)
    coast = t5.propagate_g3(exe, r0, v0, e0, [tk["t_contact"]])[0]
    join(joins, "J2", "spacecraft at contact: G3 coast vs rendezvous (m)", coast["r"], o["target_end"]["r"], DOCK_M, "abs")
    # J3: docking -> transfer (the tanker's propellant account, and the masses the momentum used)
    join(joins, "J3", "tanker propellant at contact = insertion - boil-off - rendezvous",
         [L0["propellant_insert"] - L0["boiloff_before_contact"] - L0["rendezvous_propellant"]], [L0["propellant_contact"]], REL)
    join(joins, "J3", "tanker propellant after = contact - drawn - boil-off",
         [L0["propellant_contact"] - L0["drawn"] - L0["boiloff_donor_during"]], [L0["propellant_end"]], REL)
    join(joins, "J3", "delivered = drawn - lost", [L0["drawn"] - L0["lost"]], [L0["delivered"]], REL)
    join(joins, "J3", "spacecraft after = before + delivered - boil-off",
         [L0["receiver_before"] + L0["delivered"] - L0["boiloff_receiver_during"]], [L0["receiver_after"]], REL)
    ms = ch["separation"]
    join(joins, "J3", "docking masses (momentum) = ledger",
         [ms["momentum"]["m_spacecraft_kg"], ms["momentum"]["m_tanker_kg"]],
         [b5.DRY_KG + L0["receiver_before"], c4.TANKER_DRY_KG + L0["propellant_contact"]], REL)
    # J4: separation -> TLI
    m0 = ch["fill"]["m_before_tli_kg"]
    row = {**ch["row"], "lon": lon}
    d5b, site = a6.nominal_for(exe, row, m0)
    join(joins, "J4", "TLI position = the state after separation", d5b["tli_state"]["r"], ms["tli_state"]["r"], REL)
    join(joins, "J4", "TLI velocity = the state after separation", d5b["tli_state"]["v"], ms["tli_state"]["v"], REL)
    join(joins, "J4", "TLI epoch = DC-4c's (s)", [(dt.datetime.fromisoformat(d5b["tli_epoch"]) -
                                                   dt.datetime.fromisoformat(ch["tli_epoch"])).total_seconds()], [0.0], 1e-6, "abs")
    join(joins, "J4", "mass before TLI = the fill target = the ledger at TLI", [m0, m0], [b5.DRY_KG + led["receiver_tli"],
                                                                                        b5.DRY_KG + led["target"]], 1e-12)
    # --- TLI and the return (DC-6e's error-free run) ---
    nom = c5.nominal(d5b, exe)
    run = c5.one_run(exe, 0, nom, d5b["tli_state"], c5.SEED, site, e6.SITE_FROM, True)
    if run["failed"]:
        raise RuntimeError(f"the error-free return failed: {run['failed']}")
    tli = run["tli"]
    # J5: return -> entry. The TLI's end state, then the coast with the recorded corrections, re-flown here
    tdb_cut = tli["tdb_s"] + tli["t_cutoff"]
    r, v, t_prev, m = tli["end"]["r"], tli["end"]["v"], 0.0, tli["m_end"]
    craft = []
    for k, mc in enumerate(run["mccs"]):
        # the return's own coast (one call to its end, as `c5.coast`), then the samples for drawing from the same start
        end = g3(exe, r, v, tdb_cut + t_prev, [mc["t_s"] - t_prev], t5.ATOL)[-1]
        join(joins, "J5", f"coast to MCC-{k + 1}: replay vs the return (m)", end["r"], mc["state_before"]["r"], REPLAY_M, "abs")
        if keep:
            times = [float(x) for x in np.arange(600.0, mc["t_s"] - t_prev, 600.0)]
            craft += [[t_prev + x["t"], x["r"], x["v"]] for x in (g3(exe, r, v, tdb_cut + t_prev, times, t5.ATOL) if times else [])]
        craft.append([mc["t_s"], end["r"], end["v"]])
        r, v = end["r"], [a + b for a, b in zip(end["v"], mc["dv_executed"])]
        m *= math.exp(-mc["executed"] / (c5.MCC_ISP * c5.G0))
        t_prev = mc["t_s"]
    t_entry = run["entry_tdb_s"] - tdb_cut
    end = g3(exe, r, v, tdb_cut + t_prev, [t_entry - t_prev], 1e-9)[-1]
    if keep:
        times = [float(x) for x in np.arange(600.0, t_entry - t_prev, 600.0)]
        craft += [[t_prev + x["t"], x["r"], x["v"]] for x in (g3(exe, r, v, tdb_cut + t_prev, times, 1e-9) if times else [])]
    craft.append([t_entry, end["r"], end["v"]])
    join(joins, "J5", "entry position: replay vs the return (m)", end["r"], run["entry_state"]["r"], REPLAY_M, "abs")
    join(joins, "J5", "entry velocity: replay vs the return (m/s)", end["v"], run["entry_state"]["v"], REPLAY_MPS, "abs")
    join(joins, "J5", "entry mass = TLI end x the corrections' rocket equation", [m], [run["mass_at_entry_kg"]], REL)
    # --- entry, descent (DC-6e's settings) and capture ---
    d6.BETA_REF_KG = e6.BETA_REF_KG
    d6.SETTLE, d6.SETTLE_TOL, d6.SETTLE_TGO_FLOOR_S = e6.SETTLE, e6.SETTLE_TOL, e6.SETTLE_TGO_FLOOR_S
    d6.SETTLE_TERMINAL_VERTICAL, d6.BURN_TERMINAL_VERTICAL = e6.SETTLE_TERMINAL_VERTICAL, e6.BURN_TERMINAL_VERTICAL
    d6.GATE = d6.dc1_gate()
    tdb, st, me = run["entry_tdb_s"], run["entry_state"], run["mass_at_entry_kg"]
    cal = d6.fly_one(exe, "campaign", lon, 0, tdb, st, me)       # DC6-04-A2: the calibration by the error-free run
    bias = tuple((np.array(cal["guidance_end_en_m"]) - np.array(cal["aim_en_m"])).tolist())
    dsc = d6.fly_one(exe, "campaign", lon, 0, tdb, st, me, bias)
    if dsc["failed"]:
        raise RuntimeError(f"the descent did not reach the gate: {dsc['failed']}")
    join(joins, "J5", "the entry's start mass = the return's entry mass", [dsc["mass_entry_kg"]], [me], REL)
    # J6: entry -> descent, through an independent frame change (Python's Earth rotation angle)
    aim = d6.solve_aim(exe, tdb, st, me, lon, bias)
    fin = aim["g"]["guided"]["final"]
    tf = aim["tf"]
    join(joins, "J6", "the descent's start time = the end of entry guidance (s)", [tf], [dsc["final_tdb_s"]], 1e-9, "abs")
    p, w = dr.tower_point(np.array(fin["r"] + fin["v"]), 0.0, t5.era_rad(_utc(tf)), d6.TOWER_LAT, lon)
    join(joins, "J6", "the descent's start position, tower frame (m)", p, dsc["start"]["pos"], FRAME_M, "abs")
    join(joins, "J6", "the descent's start ground speed, tower frame (m/s)", w, dsc["start"]["vel"], FRAME_MPS, "abs")
    # J7: descent -> capture
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "c.csv"
        dsc = k6.catch(tower_exe, dsc, csv=path)
        with open(path, newline="") as fh:
            trace = list(_csv.DictReader(fh))
    cap = dsc["capture"]
    tw = T.tower_from_file()
    v0i = T.interface_from_file(T.SPACECRAFT_FILE)
    cs = T.capture_from_file(T.SPACECRAFT_FILE)
    mg = float(dsc["y_end"][6])
    vv = dataclasses.replace(v0i, mass=mg, i_axial=v0i.i_axial * mg / v0i.mass, i_trans=v0i.i_trans * mg / v0i.mass)
    s0 = k6.capture_state(tw, vv, cs, dsc["end"]["pos"], dsc["end"]["vel"], dsc["axis_end"])
    first = [float(trace[0][k]) for k in ("x", "y", "z")]
    join(joins, "J7", "the capture's first state = the gate hand-over (m)", first, s0[:3], CAPTURE_M, "abs")
    join(joins, "J7", "the capture's mass = the mass at the gate", [cap["mass_kg"]], [mg], REL)
    # J8: the mass ledger, launch to the end of the catch (spacecraft)
    used = {k: dsc[k] or 0.0 for k in ("flip_propellant", "burn_propellant", "settle_propellant")}
    join(joins, "J8", "gate mass = entry mass - flip - burn - settle", [me - sum(used.values())], [mg], REL)
    join(joins, "J8", "end mass = gate mass - capture propellant", [mg - cap["propellant_used_kg"]], [cap["mass_end_kg"]], REL)
    dry = b5.DRY_KG
    ledger = [
        ["insertion (end of ascent)", ins["mass_kg"]],
        ["boil-off to contact", -(led["receiver_insert"] - L0["receiver_before"])],
        ["received from the tanker (delivered)", L0["delivered"]],
        ["boil-off during the transfer", -L0["boiloff_receiver_during"]],
        ["boil-off to the TLI", -(L0["receiver_after"] - led["receiver_tli"])],
        ["TLI burn", -(m0 - tli["m_end"])],
        ["mid-course corrections", -(tli["m_end"] - me)],
        ["flip", -used["flip_propellant"]], ["landing burn", -used["burn_propellant"]], ["settle", -used["settle_propellant"]],
        ["capture", -cap["propellant_used_kg"]],
    ]
    total = sum(x[1] for x in ledger)
    join(joins, "J8", "the ledger sums to the mass at the end of the catch", [total], [cap["mass_end_kg"]], 1e-9)
    # --- the timeline (UTC, mission elapsed time from the spacecraft's launch, spacecraft mass) ---
    def ev(when: dt.datetime, name: str, mass: float | None, note: str = ""):
        timeline.append({"utc": _iso(when), "met_s": (when - launch).total_seconds(), "event": name, "mass_kg": mass, "note": note})
    ev(launch, "Liftoff", asc["liftoff_mass_kg"], "both stages")
    ev(launch + dt.timedelta(seconds=asc["t_separation"]), "Stage separation", asc["y_separation"][6],
       f"booster {asc['y_booster_separation'][6]:.0f} kg: its return as DC-3's (reaches the gate; catch infeasible)")
    ev(sc_epoch, "Orbit insertion", ins["mass_kg"], "200 km parking orbit")
    tk_ins_utc = sc_epoch + dt.timedelta(seconds=tk["t_insert"])
    ev(tk_ins_utc, "Tanker insertion", None, f"tanker launched {ch['rendezvous']['launch_utc']}")
    ev(sc_epoch + dt.timedelta(seconds=tk["t_contact"]), "Docking", dry + L0["receiver_before"],
       f"tanker closing at {ms['momentum']['relative_speed']:.3f} m/s; spacecraft +{ms['momentum']['spacecraft_dv_mag']:.4f} m/s")
    ev(sc_epoch + dt.timedelta(seconds=L0["t_end"]), "Transfer complete, separation", dry + L0["receiver_after"],
       f"{L0['delivered']:.0f} kg delivered; push {ms['separation']['push']:.2f} m/s")
    tli_utc = _utc(tli["tdb_s"])
    ev(tli_utc, "TLI ignition", m0, f"{run['tli_dv_executed']:.1f} m/s")
    ev(_utc(tdb_cut), "TLI cut-off", tli["m_end"], f"{tli['t_cutoff']:.1f} s burn")
    for mc in run["mccs"]:
        ev(_utc(tdb_cut + mc["t_s"]), f"MCC-{mc['mcc']}", mc["mass_before_kg"],
           "skipped (below the threshold)" if mc["skipped"] else f"{mc['executed']:.2f} m/s")
    ev(_utc(tdb), "Entry interface", me, f"{run['entry_speed']:.0f} m/s at {run['entry_fpa_deg']:.2f} deg")
    ev(_utc(tf), "End of entry guidance (25 km)", me, f"peak {dsc['peak_g']:.1f} g, {dsc['peak_heat_flux'] / 1e6:.2f} MW/m^2")
    ev(_utc(tf + dsc["flip_start"]["t"]), "Flip", me, "")
    ev(_utc(tf + dsc["flip_start"]["t"] + dsc["flip_time"]), "Landing burn", me - used["flip_propellant"], "")
    ev(_utc(tf + dsc["burn_end"]["t"]), "Settle", me - used["flip_propellant"] - used["burn_propellant"], "")
    ev(_utc(tf + dsc["end"]["t"]), "At DC-1's gate", mg, "")
    ev(_utc(tf + dsc["end"]["t"] + cap["first_contact_s"]), "Hardpoint contact", None,
       f"{-cap['vertical_speed_at_contact_m_s']:.2f} m/s down, {cap['lateral_error_at_contact_m']:.3f} m off")
    ev(_utc(tf + dsc["end"]["t"] + cap["cutoff_s"]), "Engine cut-off: " + cap["outcome"].upper(), cap["mass_end_kg"],
       "CAP-1..8 " + "".join("+" if c else "-" for c in cap["cap"]))
    out = {"lon": lon, "launch_utc": ch["launch_utc"], "tanker_day": ch["rendezvous"]["launch_utc"],
           "outcome": "captured" if (cap["outcome"] == "captured" and not dsc["catch_failed"]) else cap["outcome"],
           "catch_failed": dsc["catch_failed"],
           "booster": {"separation_met_s": asc["t_separation"], "state": asc["y_booster_separation"][:6],
                       "mass_kg": asc["y_booster_separation"][6], "return": BOOSTER_RETURN,
                       "why": BOOSTER_WHY, "tower_catch": BOOSTER_CATCH},
           "tower": {"configuration": "spacecraft from the start", "booster_catch": BOOSTER_CATCH,
                     "reset_after_booster": "not exercised", "spacecraft_catch": cap["outcome"]},
           "joins": joins, "ledger": [{"step": s, "kg": k} for s, k in ledger], "timeline": timeline,
           "facts": {"tli_dv": run["tli_dv_executed"], "mcc_total": run["mcc_total"], "perilune_altitude_m": run["perilune_altitude_m"],
                     "entry_speed": run["entry_speed"], "entry_fpa_deg": run["entry_fpa_deg"], "entry_mass_kg": me,
                     "peak_g": dsc["peak_g"], "peak_heat_flux": dsc["peak_heat_flux"], "gate_mass_kg": mg,
                     "propellant_left_kg": cap["mass_end_kg"] - dry, "capture": cap,
                     "rendezvous_dv": o["dv_total"], "delivered_kg": L0["delivered"]},
           "row": {k: dsc[k] for k in ("mass_entry_kg", "y_end", "end", "axis_end", "final_tdb_s", "entry_duration")}}
    if keep:
        out["_keep"] = {"craft": craft, "tli": tli, "tdb_cut": tdb_cut, "entry": {"tdb": tdb, "state": st, "mass": me,
                        "aim_latlon": aim["aim_latlon"], "guided": aim["g"]}, "descent_row": dsc, "trace": trace,
                        "ascent": asc, "launch": launch, "c4": ch, "sc_ins": ins, "tk_ins": c4out["tanker_insertion"],
                        "sc_epoch": sc_epoch}
    return out


def regression(out: dict, dc6e: Path) -> dict:
    """DC7-04: DC-7 against DC-6e's error-free row for the same tower (entry mass, gate state, capture outcome)."""
    rows = json.loads((dc6e / "dc6d_catch.json").read_text())["rows"]
    r = next(x for x in rows if x["kind"] == "campaign" and x["lon"] == out["lon"] and x["run"] == 0)
    return {"entry_mass_rel": _rel([out["row"]["mass_entry_kg"]], [r["mass_entry_kg"]]),
            "gate_state_rel": _rel(out["row"]["y_end"], r["y_end"]),
            "capture_same": (r["capture"] or {}).get("outcome") == out["tower"]["spacecraft_catch"]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--tower-exe", type=Path, required=True)
    ap.add_argument("--sweep", type=Path, default=None, help="DC-6a's sweep file (default: DC6A_SWEEP, its three rows)")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--lons", type=float, nargs="*", default=list(LONS))
    ap.add_argument("--dc6e", type=Path, default=None, help="DC-6e's output folder: the regression of DC7-04")
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    sweep = json.loads(a.sweep.read_text()) if a.sweep else DC6A_SWEEP
    res = {}
    for lon in a.lons:
        o = fly(a.exe, a.tower_exe, sweep, lon)
        if a.dc6e is not None:
            o["regression_dc6e"] = regression(o, a.dc6e)
        res[f"{lon:g}"] = o
        print(f"{lon:g} deg: {o['outcome']}; joins {sum(j['ok'] for j in o['joins'])}/{len(o['joins'])}")
    (a.out / "dc7_mission.json").write_text(json.dumps({"label": LABEL, "towers": res}, indent=1, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""DC-4: drag with each craft's own mass, and the spacecraft's coast in drag (a SENSITIVITY).

    python -m vtvl.dc4_drag_sensitivity --exe vtvl_orbit --out DIR [--lons 0 330 225]

docs/specs/DC4_DRAG_AND_TLI_SEPARATION.md DRAG-04/05. For each tower, DC-4c's official plan (no drag) is flown again with the
exponential thermosphere of DRAG-01 (USSA-1976 through 150 and 200 km) on every craft, each with its own mass over
Cd A, the docked pair over Cd 2A (the plan itself is not re-made: spec issue 2):
  - the spacecraft from its insertion to the tanker's insertion and through the rendezvous (DRAG-04),
  - the tanker through the rendezvous,
  - the pair through the transfer, then each craft to the TLI (DRAG-05).
Reported: the rendezvous's dv and docking, the TLI state's change (split into timing along the track and shape), and
the official plan's SEP-05 distance during the TLI burn. Not adopted (DRAG-03). Every value UNRESOLVED.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from vtvl import dc4b_rendezvous as r4
from vtvl import dc4c_campaign as c4
from vtvl import dc7_mission as d7

LABEL = ("SENSITIVITY, HYPOTHETICAL VEHICLES (E3): DC-4c with the exponential thermosphere (USSA-1976 through 150 and "
         "200 km, moderate activity only) on every craft, each with its own mass over Cd A; not adopted; every value "
         "UNRESOLVED")


def split(a: dict, b: dict) -> dict:
    """The change from b's state to a's: total, the timing along b's velocity (first order) and the rest (shape)."""
    dr = np.subtract(a["r"], b["r"])
    v = np.asarray(b["v"], float)
    dt = float(dr @ v / (v @ v))
    return {"position_m": float(np.linalg.norm(dr)), "velocity_mps": float(np.linalg.norm(np.subtract(a["v"], b["v"]))),
            "timing_s": dt, "shape_m": float(np.linalg.norm(dr - v * dt))}


def refine(exe: Path, a: dict, b: dict, epoch_tdb: float, first: dict) -> dict:
    """The timing and shape of a's change from b, exactly: b's G3 coast is searched around the first-order timing for
    the point nearest a (0.01 s, then the closest pair kept); the shape is that distance, split into the radius (a's
    altitude change) and the rest."""
    from vtvl import dc5a_timing as t5
    t0 = first["timing_s"]
    for half, step in ((5.0, 0.1), (0.1, 0.002)):
        ts = [t0 + k * step for k in range(-int(half / step), int(half / step) + 1)]
        sam = t5.propagate_g3(exe, b["r"], b["v"], epoch_tdb, ts)
        k = int(np.argmin([math.dist(x["r"], a["r"]) for x in sam]))
        t0 = ts[k]
    near = sam[k]
    return {"timing_s": t0, "shape_m": math.dist(near["r"], a["r"]),
            "radius_change_m": float(np.linalg.norm(a["r"]) - np.linalg.norm(near["r"])),
            "velocity_change_at_nearest_mps": math.dist(near["v"], a["v"])}


def replay(exe: Path, base: dict, lon: float) -> dict:
    """DC-4c's official plan (no drag) flown again with drag: the spacecraft's coast to the tanker's insertion, the
    rendezvous from there (same tanker launch, both craft in drag, each its own coefficient), the docking, the transfer
    and the separation, to the TLI epoch. The plan is not re-made (spec issue 2): the TLI epoch, the fill and the
    return stay the official ones, so the change in the TLI state is what a re-plan would have to absorb."""
    import datetime as dt
    from vtvl import dc5a_timing as t5
    ch = next(t for t in base["tried"] if t["day"] == base["chosen_day"])
    sc_ins = base["spacecraft_insertion"]
    tk_ins = base["tanker_insertion"]
    launch = dt.datetime.fromisoformat(ch["launch_utc"])
    sc_epoch = dt.datetime.fromisoformat(ch["sc_insertion_utc"])
    tk_launch = dt.datetime.fromisoformat(ch["rendezvous"]["launch_utc"])
    tk_epoch = dt.datetime.fromisoformat(ch["rendezvous"]["tanker_insertion_utc"])
    era = t5.era_rad(launch)
    r0, v0 = t5.rot_z(era, sc_ins["r"]), t5.rot_z(era, sc_ins["v"])
    rho, h, sc, cd, area = r4.DRAG
    bc_sc = sc_ins["mass_kg"] / (cd * area)
    t_ins = (tk_epoch - sc_epoch).total_seconds()
    tgt = t5.propagate_g3(exe, r0, v0, t5.tdb_s(sc_epoch), [t_ins], (rho, h, sc, bc_sc))[0]
    plain = t5.propagate_g3(exe, r0, v0, t5.tdb_s(sc_epoch), [t_ins])[0]
    tk = r4.inertial(tk_ins, tk_launch)
    o = r4.rendezvous(exe, (tgt["r"], tgt["v"]), tk, tk_ins["mass_kg"], 0.0, c4.FINAL_APPROACH, c4.TARGETED_RAISE,
                      t5.tdb_s(tk_epoch), r4.DRAG, sc_ins["mass_kg"])
    out = {"coast_to_tanker_insertion": split(tgt, plain), "docking_ok": o["docking_ok"], "dv": o["dv_total"],
           "propellant": o["propellant"], "wait_s": o["wait_s"], "drag_bc": o["drag_bc"], "drag_bc_target": o["drag_bc_target"],
           "official_dv": ch["rendezvous"]["rendezvous"]["dv_total"], "official_wait_s": ch["rendezvous"]["rendezvous"]["wait_s"]}
    if not o["docking_ok"]:
        return out
    tkd = {**ch["tanker"], "t_contact": t_ins + o["t_contact"]}
    led = ch["ledger"]       # the official masses (the ledger's transfer times move with the contact: shifted below)
    shift = tkd["t_contact"] - ch["tanker"]["t_contact"]
    led2 = {**led, "tankers": [{**led["tankers"][0], "t_end": led["tankers"][0]["t_end"] + shift}]}
    c4.DRAG = r4.DRAG
    try:
        ms = c4.momentum_and_separation(exe, sc_epoch, r0, v0, o, tkd, led2, ch["t_tli_s"])
    finally:
        c4.DRAG = None
    out.update({"contact_shift_s": shift, "separation": {k: ms["separation"][k] for k in ("min_after_check_m", "at_tli_m", "ok")},
                "tli_change": split(ms["tli_state"], ch["separation"]["tli_state"])})
    out["tli_change_exact"] = refine(exe, ms["tli_state"], ch["separation"]["tli_state"],
                                     t5.tdb_s(dt.datetime.fromisoformat(ch["tli_epoch"])), out["tli_change"])
    return out


def run(exe: Path, lon: float) -> dict:
    c4.DRAG = None
    base = c4.campaign(exe, d7.DC6A_SWEEP, lon)
    ch = next(t for t in base["tried"] if t["day"] == base["chosen_day"])
    return {"lon": lon, "official": {"day": ch["day"], "dv": ch["rendezvous"]["rendezvous"]["dv_total"],
                                     "separation_during_tli": ch["separation_during_tli"]},
            "drag": replay(exe, base, lon)}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--lons", type=float, nargs="*", default=list(d7.LONS))
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    res = {}
    for lon in a.lons:
        res[f"{lon:g}"] = r = run(a.exe, lon)
        dr = r["drag"]
        tc, te = dr.get("tli_change", {}), dr.get("tli_change_exact", {})
        print(f"{lon:g}: docking {dr['docking_ok']}, dv {dr['dv'] - dr['official_dv']:+.2f} m/s, TLI "
              f"{tc.get('position_m', math.nan):.0f} m ({te.get('timing_s', math.nan):+.2f} s, shape {te.get('shape_m', math.nan):.0f} m, "
              f"radius {te.get('radius_change_m', math.nan):+.0f} m); "
              f"SEP-05 min {r['official']['separation_during_tli']['min_m']:.0f} m")
    (a.out / "dc4_drag_sensitivity.json").write_text(json.dumps({"label": LABEL, "drag": r4.DRAG, "towers": res}, indent=1,
                                                                default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

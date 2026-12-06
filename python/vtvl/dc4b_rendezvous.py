"""DC-4b: the tanker's rendezvous with the waiting spacecraft (docs/specs/DC4_ORBITAL_REFUELLING.md, DC4-03, DC4-04,
amendments DC4-01-A1 and DC4-06-A2; placeholders chosen by the owner 2026-12-02: phasing at 170 km, half-orbit steps).
ANALYSIS, HYPOTHETICAL VEHICLES (E3): true states, point masses, impulsive burns, J2 gravity, no drag, no errors.

1. The spacecraft: the no-payload ascent (DC-4a, DC-5a), launched at the DC-6a design for the 0 deg tower
   (2027-01-27 21:01:23 UTC), coasting in its 200 km, 28.5 deg insertion orbit (J2).
2. The tanker (DC4-03): the same vehicle carrying the 100 t payload tank (the Phase 18c ascent), launched on each of
   the days 1 to 7 after the spacecraft at the in-plane opportunity. Its launch time is solved twice: first so that
   its insertion node equals the spacecraft's at that moment; then corrected (secant) so that the two nodes agree when
   the tanker arrives behind the spacecraft: the phasing orbit regresses faster than the spacecraft's (J2), so the
   tanker is launched slightly off the plane and drifts into it during the phasing.
3. The rendezvous (`vtvl_orbit rendezvous`, src/orbit/rendezvous.hpp): lower to the phasing orbit, phase, raise to
   1 km behind, HCW transfer to the hold point, hold, HCW closing to contact.

The mission timeline (the spacecraft's launch day set back so its TLI is unchanged, the tanker interval, the
transfer) is DC-4c's.

    python -m vtvl.dc4b_rendezvous --exe PATH --sweep FILE --out DIR [--days N]
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
from pathlib import Path

from vtvl import ascent as A
from vtvl import dc4_budget as b4
from vtvl import dc5a_timing as t5

RTOL, ATOL = 1e-11, 1e-6
TANKER_PAYLOAD = b4.TANKER_PAYLOAD_TANK
NODE_TOL_DEG = 1e-7
# DC-4 DRAG-01 (docs/specs/DC4_REFUELLING_LEFTOVERS.md; a SENSITIVITY, UNRESOLVED): an exponential thermosphere through
# the US Standard Atmosphere 1976 densities at 150 km (2.076e-9 kg/m^3) and 200 km (2.541e-10 kg/m^3); Cd 2.2; area
# 63.6 m^2 (the 9 m body's reference area).
DRAG = (2.076e-9, 150e3, 50e3 / math.log(2.076e-9 / 2.541e-10), 2.2, 63.6)
MIN_WAIT_RETRY_S = 3.5 * 86400.0   # half a lap of phasing at 170 km (about 7.3 days per lap)
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLES (E3): DC-4b rendezvous; point masses, impulsive burns, J2, no drag, no navigation "
         "or execution errors; phasing at 170 km, half-orbit HCW steps, 1 km hold, contact braked at contact (idealised); "
         "every value UNRESOLVED")


def insertion(exe: Path, payload: float) -> dict:
    v = b4.same_engines(A.vehicle_from_file(), payload)
    r = A.run_cpp(exe, v, A.mission_from_file(), losses_assumed=A.sizing_losses())
    if not (r["ok"] and r["solved"] and not r["violations"]):
        raise RuntimeError(f"the ascent with {payload:g} kg of payload did not solve cleanly")
    y = r["y_cutoff"]
    return {"payload_kg": payload, "t_cut": r["t_cutoff"], "r": y[0:3], "v": y[3:6], "mass_kg": y[6], "margin_kg": r["margin_kg"]}


def inertial(ins: dict, launch: dt.datetime):
    era = t5.era_rad(launch)
    return t5.rot_z(era, ins["r"]), t5.rot_z(era, ins["v"])


def propagate_j2(exe: Path, r, v, dt_s: float):
    o = t5.run(exe, "propagate", "j2", RTOL, ATOL, *map(repr, r), *map(repr, v), "0", repr(float(dt_s)))
    if not o.get("ok", False):
        raise RuntimeError("propagation failed")
    s = o["samples"][-1]
    return s["r"], s["v"]


def rendezvous(exe: Path, target, tanker, mass: float, min_wait: float = 0.0, final_approach=None,
               targeted_raise: bool = False, g3_epoch_tdb: float | None = None, drag=None, target_mass: float | None = None) -> dict:
    """final_approach: (standoff m, speed m/s, pulse s) for docs/specs/DC4B_FINAL_APPROACH.md; None: DC-4b as built.
    targeted_raise: docs/specs/DC4B_TARGETED_RAISE.md (off: DC-4b as built).
    g3_epoch_tdb: docs/specs/DC4B_G3_RENDEZVOUS.md, both craft in G3 with t = 0 at this TDB epoch; None: J2."""
    fa = [] if final_approach is None else ["--final-approach", *map(repr, map(float, final_approach))]
    fa += ["--targeted-raise"] if targeted_raise else []
    if g3_epoch_tdb is not None:
        fa += ["--g3", str(t5.MOON_FILE), str(t5.SUN_FILE), "--epoch", repr(float(g3_epoch_tdb))]
    if drag is not None:
        fa += ["--drag", *map(repr, map(float, drag))]
        if target_mass is not None:   # DRAG-04: the target's own ballistic coefficient
            fa += ["--drag-target-mass", repr(float(target_mass))]
    return t5.run(exe, "rendezvous", "--target", *map(repr, target[0] + target[1]), "--tanker", *map(repr, tanker[0] + tanker[1]),
                  "--mass", repr(float(mass)), "--min-wait", repr(float(min_wait)), *fa)




def tanker_day(rv_exe: Path, sc_ins: dict, sc_launch: dt.datetime, tk_ins: dict, day: dt.date, final_approach=None,
               targeted_raise: bool = False, g3: bool = False, drag=None, per_craft: bool = False) -> dict:
    """g3: docs/specs/DC4B_G3_RENDEZVOUS.md G3R-02, the spacecraft propagated to the tanker's insertion and the
    rendezvous flown in G3 (the model of the spacecraft's coast); False: J2, as DC-4b."""
    sc_epoch = sc_launch + dt.timedelta(seconds=sc_ins["t_cut"])
    r_sc0, v_sc0 = inertial(sc_ins, sc_launch)

    def at(launch: dt.datetime):
        e = launch + dt.timedelta(seconds=tk_ins["t_cut"])
        if g3:
            # DRAG-05 (per_craft, with drag): the spacecraft's own coast to the tanker's insertion in drag
            sd = None if not (drag is not None and per_craft) else (*drag[:3], sc_ins["mass_kg"] / (drag[3] * drag[4]))
            s = t5.propagate_g3(rv_exe, r_sc0, v_sc0, t5.tdb_s(sc_epoch), [(e - sc_epoch).total_seconds()], sd)[-1]
            tgt = (s["r"], s["v"])
        else:
            tgt = propagate_j2(rv_exe, r_sc0, v_sc0, (e - sc_epoch).total_seconds())
        tk = inertial(tk_ins, launch)
        return tgt, tk

    def epoch_of(launch: dt.datetime):
        return t5.tdb_s(launch + dt.timedelta(seconds=tk_ins["t_cut"])) if g3 else None

    # 1. the node match at insertion (first guess from the Earth's rotation, then Newton on the node error)
    n_lf, _ = t5.node_inc_deg(tk_ins["r"], tk_ins["v"])
    t0 = dt.datetime.combine(day, dt.time(0))
    tgt0, _ = at(t0)
    need, _ = t5.node_inc_deg(*tgt0)
    launch = t0 + dt.timedelta(seconds=((need - n_lf - math.degrees(t5.era_rad(t0))) % 360.0) / t5.OMEGA_E_DEG_S)
    hist = []
    for _ in range(20):
        tgt, tk = at(launch)
        err = t5.wrap180(t5.node_inc_deg(*tgt)[0] - t5.node_inc_deg(*tk)[0])
        hist.append(err)
        if abs(err) < NODE_TOL_DEG:
            break
        launch += dt.timedelta(seconds=err / t5.OMEGA_E_DEG_S)
    node_launch = launch
    # 2. the planes together at the arrival: secant on the launch time to zero the node difference after "raise 2"
    # Near a whole lap of phasing, a small launch shift can move the wait by a lap (the branch jumps); then the solve
    # is repeated on the next lap's branch (a minimum wait of MIN_WAIT_RETRY_S).
    def solve(min_wait: float):
        def node_diff(launch: dt.datetime):
            tgt, tk = at(launch)
            o = rendezvous(rv_exe, tgt, tk, tk_ins["mass_kg"], min_wait, final_approach, targeted_raise, epoch_of(launch), drag,
                           sc_ins["mass_kg"] if (drag is not None and per_craft) else None)
            return o["arrival_node_difference_deg"], o
        la = launch
        fa, _ = node_diff(la)
        lb = la + dt.timedelta(seconds=-fa / t5.OMEGA_E_DEG_S if fa else 1.0)
        fb, ob = node_diff(lb)
        node_hist = [fa, fb]
        for _ in range(20):
            if abs(fb) < NODE_TOL_DEG or fb == fa:
                break
            step = -fb * (lb - la).total_seconds() / (fb - fa)
            la, fa = lb, fb
            lb = lb + dt.timedelta(seconds=step)
            fb, ob = node_diff(lb)
            node_hist.append(fb)
        return lb, ob, node_hist
    lb, ob, node_hist = solve(0.0)
    branch = "first"
    if abs(node_hist[-1]) >= NODE_TOL_DEG:
        lb, ob, node_hist = solve(MIN_WAIT_RETRY_S)
        branch = "next lap"
    if abs(node_hist[-1]) >= NODE_TOL_DEG:
        raise RuntimeError(f"{day}: the arrival nodes did not converge: {node_hist}")
    tk_epoch = lb + dt.timedelta(seconds=tk_ins["t_cut"])
    return {"day": day.isoformat(), "launch_utc": lb.isoformat(), "node_match_launch_utc": node_launch.isoformat(),
            "launch_shift_s": (lb - node_launch).total_seconds(), "insertion_node_history_deg": hist,
            "arrival_node_history_deg": node_hist, "wait_branch": branch,
            "tanker_insertion_utc": tk_epoch.isoformat(),
            "contact_utc": (tk_epoch + dt.timedelta(seconds=ob["t_contact"])).isoformat(),
            "rendezvous": ob, "tanker_insertion_mass_kg": tk_ins["mass_kg"]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True, help="vtvl_orbit")
    ap.add_argument("--sweep", type=Path, required=True, help="DC-6a sweep (the spacecraft's launch at the 0 deg tower)")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--days", type=int, default=7)
    ap.add_argument("--final-approach", nargs=3, type=float, default=None, metavar=("STANDOFF_M", "SPEED_MPS", "PULSE_S"),
                    help="docs/specs/DC4B_FINAL_APPROACH.md (FA-01/02); off by default")
    ap.add_argument("--targeted-raise", action="store_true", help="docs/specs/DC4B_TARGETED_RAISE.md; off by default")
    ap.add_argument("--g3", action="store_true", help="docs/specs/DC4B_G3_RENDEZVOUS.md; off by default (J2)")
    ap.add_argument("--drag", action="store_true", help="docs/specs/DC4_REFUELLING_LEFTOVERS.md DRAG (a SENSITIVITY)")
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    sweep = json.loads(a.sweep.read_text())
    row = next(r for r in sweep["rows"] if r["lon"] == 0.0)
    sc_launch = dt.datetime.fromisoformat(row["chosen"]["launch_utc"])
    sc_ins = insertion(a.exe, 0.0)
    tk_ins = insertion(a.exe, TANKER_PAYLOAD)
    days = [tanker_day(a.exe, sc_ins, sc_launch, tk_ins, sc_launch.date() + dt.timedelta(days=d), a.final_approach,
                       a.targeted_raise, a.g3, DRAG if a.drag else None)
            for d in range(1, a.days + 1)]
    out = {"label": LABEL, "spacecraft_launch_utc": sc_launch.isoformat(), "spacecraft_insertion": sc_ins, "tanker_insertion": tk_ins,
           "days": days}
    (a.out / "dc4b_rendezvous.json").write_text(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""DC-6d: the tower catch and the end-to-end campaign (docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md, DC6-06, DC6-07).
ANALYSIS, HYPOTHETICAL VEHICLE (E3).

Every entry is flown as in DC-6c (the calibrated aim, the guided entry, the fall, the flip and the landing burn), with
the burn ending at DC-1's spacecraft gate (owner's answer "Retarget DC-6c to DC-1's gate": the centre of mass on the
catch axis, 12 m east of the column, 180.8 m up; the tower's catch side faces east, UNRESOLVED). Each run that reaches
the gate is handed to DC-1's capture (`vtvl_tower capture`, config/tower/capture_spacecraft.toml), unchanged except:
- the mass is the run's arriving mass, the placeholder inertias scaled with it, the centre-of-mass station unchanged
  (owner's answer "Each run's arriving mass");
- the capture burns propellant at the engines' sea-level Isp (330 s) from what is left at the gate, and running out
  before cut-off is a failure (owner's answer "Add propellant to the capture");
- the state: the burn's end position and ground-relative velocity in the tower frame, the body axis as the burn left
  it (the hardpoints' roll as DC-1's upright vehicle), no body rates (the descent is 3-DoF), the arms open;
- the sensing seed: DC-1's default for the error-free entries, the run number otherwise.
A run is an end-to-end success when every DC6-07 criterion holds and the capture outcome is `captured` (CAP-1 to CAP-8).

    python -m vtvl.dc6d_catch --exe PATH --tower-exe PATH --sweep FILE --campaign FILE --out DIR [--jobs N]
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
from pathlib import Path

import numpy as np

from vtvl import dc6c_descent as d6
from vtvl import tower as T

ISP_SL = 330.0               # the catch engines' sea-level Isp (descent.hpp, DC6-05; UNRESOLVED)
CAPTURE_DURATION_S = 130.0   # as DC-1's scenario runs: room for the approach, cut-off and the 30 s hold
CAPTURE_APPROACH: dict = {}  # SENSITIVITY only: DC-1 approach values replaced in the capture, e.g. {"v_descent": 0.6}
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLE (E3): DC-6d tower catch; DC-6c to DC-1's gate (catch side east), then DC-1's "
         "spacecraft capture at the arriving mass with propellant (Isp 330 s); every value UNRESOLVED")


def capture_state(tw, v, cs, pos, vel, axis):
    """DC-1's 22-element state: centre of mass `pos`, velocity `vel` (tower frame), body axis `axis` (the upright
    attitude tilted by the shortest rotation onto it), no rates, arms at the open angle."""
    s = np.zeros(22)
    z = np.array([0.0, 0.0, 1.0])
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    c = float(np.clip(z @ a, -1.0, 1.0))
    ax = np.cross(z, a)
    n = np.linalg.norm(ax)
    if n < 1e-12:
        q_tilt = np.array([1.0, 0.0, 0.0, 0.0])
    else:
        ang = math.acos(c)
        q_tilt = np.concatenate([[math.cos(ang / 2)], math.sin(ang / 2) * ax / n])
    q = T.q_mul(q_tilt, T.UPRIGHT)
    s[0:3] = pos
    s[3:6] = vel
    s[6:10] = q / np.linalg.norm(q)
    s[13] = s[16] = cs.arms["open_deg"] * T.DEG
    return s


def catch(exe: Path, row: dict, csv: Path | None = None) -> dict:
    """The capture of one DC-6c row at the gate (adds `capture` and `catch_failed` to the row). csv: also write the
    capture's trace there (DC-7's join check and preview; the capture is the same)."""
    tw = T.tower_from_file()
    v0 = T.interface_from_file(T.SPACECRAFT_FILE)
    cs = T.capture_from_file(T.SPACECRAFT_FILE)
    if row.get("outcome") != "gate_reached":
        row["capture"] = None
        row["catch_failed"] = ["not at the gate"]
        return row
    m = float(row["y_end"][6])
    f = m / v0.mass
    v = dataclasses.replace(v0, mass=m, i_axial=v0.i_axial * f, i_trans=v0.i_trans * f)
    s0 = capture_state(tw, v, cs, row["end"]["pos"], row["end"]["vel"], row["axis_end"])
    seed = 20261129 if row["run"] <= 0 else row["run"]
    r = T.run_capture(exe, tw, v, cs, s0, CAPTURE_DURATION_S, sensing={"seed": seed},
                      approach={**CAPTURE_APPROACH, "isp": ISP_SL, "propellant": max(0.0, m - row["dry"])}, csv=csv)
    keep = ("outcome", "cap", "reasons", "first_contact_s", "cutoff_s", "abort_s", "first_strike_s", "lateral_error_at_contact_m",
            "vertical_speed_at_contact_m_s", "lateral_speed_at_contact_m_s", "tilt_at_contact_deg", "max_arm_load_n",
            "hover_margin", "propellant_used_kg", "flameout_s", "mass_end_kg")
    row["capture"] = {k: r[k] for k in keep}
    row["capture"]["mass_kg"] = m
    row["capture"]["seed"] = seed
    row["catch_failed"] = [] if r["outcome"] == "captured" else [f"capture {r['outcome']}: " + "; ".join(r["reasons"])]
    return row


def summary(rows: list[dict]) -> dict:
    out = {}

    def summ(rs):
        ok = [r for r in rs if not r["failed"] and not r["catch_failed"]]
        caps = [r for r in rs if r.get("capture")]
        left = [r["capture"]["mass_kg"] - r["dry"] - r["capture"]["propellant_used_kg"] for r in ok]
        return {"runs": len(rs), "at_gate": sum(1 for r in rs if not r["failed"]), "captured_end_to_end": len(ok),
                "capture_outcomes": {k: sum(1 for r in caps if r["capture"]["outcome"] == k)
                                     for k in sorted({r["capture"]["outcome"] for r in caps})},
                "flameouts": sum(1 for r in caps if r["capture"]["flameout_s"] >= 0.0),
                "capture_propellant_kg": d6.stats([r["capture"]["propellant_used_kg"] for r in caps]),
                "propellant_after_catch_kg": d6.stats(left)}

    out["sweep"] = summ([r for r in rows if r["kind"] == "sweep"])
    for lon in sorted({r["lon"] for r in rows if r["kind"] == "campaign"}):
        cr = [r for r in rows if r["kind"] == "campaign" and r["lon"] == lon]
        out[f"{lon:g}"] = summ([r for r in cr if r["run"] > 0])
        e = next((r for r in cr if r["run"] == 0), None)
        out[f"{lon:g}"]["error_free"] = None if e is None else {
            "at_gate": not e["failed"], "capture": e.get("capture"), "failed": e["failed"] + e["catch_failed"]}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--tower-exe", type=Path, required=True)
    ap.add_argument("--gate-velocity", type=float, nargs=3, default=None, help="SENSITIVITY: the burn's target velocity at the gate")
    ap.add_argument("--gate-above-seat", type=float, default=None, help="SENSITIVITY: the hardpoints' height above the seat at the gate")
    ap.add_argument("--extra-propellant", type=float, default=0.0, help="SENSITIVITY: propellant added at the entry interface, kg")
    ap.add_argument("--capture-set", nargs="*", default=[], help="SENSITIVITY: DC-1 approach values, NAME=VALUE")
    ap.add_argument("--gate-tol", type=float, nargs=5, default=None,
                    help="SENSITIVITY: the burn's end box: horizontal and vertical position, horizontal and vertical speed, tilt (deg)")
    ap.add_argument("--settle", type=float, nargs=2, default=None, metavar=("HEIGHT_M", "TILT_DEG"),
                    help="SENSITIVITY (hand-over study): the burn aims HEIGHT_M above the gate, then a settle to rest with the "
                         "thrust within TILT_DEG of vertical")
    ap.add_argument("--settle-tol", type=float, nargs=5, default=None,
                    help="SENSITIVITY: the settle's end box (horizontal, vertical position; horizontal, vertical speed; tilt deg)")
    ap.add_argument("--settle-tgo-floor", type=float, default=0.0, help="SENSITIVITY: the settle law's least time to go (s)")
    ap.add_argument("--burn-tgo-floor", type=float, default=0.0, help="SENSITIVITY: the burn law's least time to go (s)")
    a, rest = ap.parse_known_args(argv)
    tower_exe = a.tower_exe
    sens = []
    if a.gate_velocity is not None:
        d6.GATE_VELOCITY = tuple(a.gate_velocity)
        sens.append(f"gate velocity {a.gate_velocity}")
    if a.gate_above_seat is not None:
        d6.GATE_ABOVE_SEAT = a.gate_above_seat
        sens.append(f"gate {a.gate_above_seat:g} m above the seat")
    if a.extra_propellant:
        d6.EXTRA_PROPELLANT_KG = a.extra_propellant
        sens.append(f"+{a.extra_propellant:g} kg propellant at entry")
    if a.gate_tol is not None:
        d6.GATE_TOL = tuple(a.gate_tol)
        sens.append(f"burn end box {a.gate_tol}")
    if a.settle is not None:
        d6.SETTLE = tuple(a.settle)
        d6.SETTLE_TOL = tuple(a.settle_tol) if a.settle_tol is not None else None
        sens.append(f"settle segment {a.settle[0]:g} m, {a.settle[1]:g} deg" + (f", end box {a.settle_tol}" if a.settle_tol else ""))
    if a.settle_tgo_floor > 0.0:
        d6.SETTLE_TGO_FLOOR_S = a.settle_tgo_floor
        sens.append(f"settle law time-to-go floor {a.settle_tgo_floor:g} s")
    if a.burn_tgo_floor > 0.0:
        d6.BURN_TGO_FLOOR_S = a.burn_tgo_floor
        sens.append(f"burn law time-to-go floor {a.burn_tgo_floor:g} s")
    for kv in a.capture_set:
        k, v = kv.split("=")
        CAPTURE_APPROACH[k] = float(v)
        sens.append(f"capture {k} = {v}")
    d6.POST = lambda row: catch(tower_exe, row)
    rest = [*rest, "--name", "dc6c_descent_dc1_gate"]
    d6.main(rest)
    out = Path(rest[rest.index("--out") + 1])
    rows = json.loads((out / "dc6c_descent_dc1_gate.json").read_text())["rows"]
    for r in rows:   # runs stored before the capture step existed would lack it
        if "catch_failed" not in r:
            catch(tower_exe, r)
    label = LABEL + ("; SENSITIVITY: " + ", ".join(sens) if sens else "")
    (out / "dc6d_catch.json").write_text(json.dumps({"label": label, "sensitivity": sens, "summary": summary(rows), "rows": rows},
                                                    indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

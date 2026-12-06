"""DC-3: the booster's tower capture from the flown gate state, and a faster capture (owner's "1 engine, min throttle
0.25 (Recommended)" then "Study a faster capture (Recommended)", 2026-12-06).

    python -m vtvl.dc3_capture_study --exe vtvl_orbit --tower-exe vtvl_tower --rbc DIR --plan FILE --out DIR [--jobs 2]

ANALYSIS, HYPOTHETICAL VEHICLE (E3). A STUDY: nothing is adopted; every value is an UNRESOLVED placeholder.
- The flight: DC-3's margin plan that reaches the S-08 gate (N2_t0.30_cut, ignition 481.3 s), flown by the guided
  6-DoF to the plan's end (`--plan`, from runs/dc3_glide_study/margin_481.267.csv).
- The hand-over: the centre of mass and its ground-relative velocity at the gate, in DC-1's tower frame (x east, y
  north, z up from the ground at the column; the S-08 tower point on the catch axis x = catch_x, y = 0); the body axis
  as flown (the hardpoints' roll as DC-1's upright vehicle); no rates (as DC-6d; the flown rates are reported); arms
  open.
- The vehicle: this booster's mass at the gate and the RB-a mass properties at that mass; DC-1's hardpoints.
- The engines: one of the two landing engines (1/9 of the liftoff-rated thrust) at a minimum throttle of 0.22 (the
  owner chose 0.25; at 0.25 the minimum thrust is 0.89 of the weight and DC-1's cut-off, which waits for the arms to
  carry their share, never comes); sea-level Isp 311 s from the propellant left at the gate; running out before
  cut-off is a failure.
- The variants: DC-1's booster approach placeholders (descent speed near the arms, top speed, braking, the align
  hold), one grid, each flown with the default sensing seed; the fastest captured variants are re-flown with ten
  seeds.
"""
from __future__ import annotations

import argparse
import dataclasses
import itertools
import json
import math
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from vtvl import booster6dof as b6
from vtvl import dc6d_catch as d6d
from vtvl import landing_opt as L
from vtvl import rb_guided_study as G
from vtvl import recovery as rc
from vtvl import tower as T

CASE = "N2_t0.30_cut"        # --case; N2_t0.30_arms: the burn ends at the arms (landing_opt.ARMS_GATE_HEIGHT_M)
THROTTLE_MIN = 0.22          # the capture's minimum throttle (see the docstring); UNRESOLVED
ISP_SL = 311.0               # the booster's sea-level Isp (the recovery model's isp_sl)
ENGINES = 1                  # of nine: one of the two landing engines
DURATION_S = 130.0
GRID = {"v_descent": (0.5, 0.8, 1.0), "v_max": (12.0, 20.0, 30.0), "a_brake": (1.5, 3.0, 5.0), "h_align": (6.0, 3.0)}
SEEDS = tuple(range(1, 11))
LABEL = ("STUDY, HYPOTHETICAL VEHICLE (E3): DC-3's booster captured from the flown 6-DoF gate state, one engine at "
         "0.22 minimum, with propellant; DC-1 approach placeholders varied; nothing adopted; every value UNRESOLVED")


def flown_gate(exe: Path, vehicle: tuple, plan: Path, out: Path) -> dict:
    """The guided 6-DoF flight of `plan` to its end: the gate state in DC-1's tower frame (cached)."""
    f = out / "gate_state.json"
    if f.exists():
        return json.loads(f.read_text())
    c = next(x for x in L.CASES if x["case"] == CASE)
    csv = out / "flight.csv"
    r = subprocess.run(L.stage2_args(exe, vehicle, c, plan) + ["--guided6-csv", str(csv)], capture_output=True, text=True)
    o = json.loads(r.stdout)["recovery"]
    rows = np.genfromtxt(csv, delimiter=",", names=True)
    last = rows[-1]
    t = float(last["t"])
    r_eci = np.array([last["x"], last["y"], last["z"]])
    y = np.array([last["x"], last["y"], last["z"], last["vx"], last["vy"], last["vz"], last["m"]])
    b = L.case_booster(vehicle, c)
    site = L.case_site(exe, vehicle, c, b)
    fr = rc.make_frames(site)
    d = rc.eci_to_ecef(r_eci, t) - fr.tower
    w = rc.ground_velocity_ecef(y, t)
    qw, qx, qy, qz = (float(last[k]) for k in ("qw", "qx", "qy", "qz"))
    ax_eci = np.array([1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy + qw * qz), 2 * (qx * qz - qw * qy)])
    ax = rc.eci_to_ecef(ax_eci, t)       # a rotation: the direction rotates as a position does
    enu = lambda v: [float(v @ fr.te), float(v @ fr.tn), float(v @ fr.tu)]  # noqa: E731
    tw = T.tower_from_file()
    p = enu(d)
    g = {"t": t, "outcome": o["outcome"], "gate": o["gate"], "mass_kg": float(last["m"]),
         "propellant_kg": float(last["m"]) - b.dry, "dry_kg": b.dry,
         "pos": [tw.catch_x + p[0], p[1], p[2]], "vel": enu(w), "axis": enu(ax),
         "rates_rad_s": [float(last["wx"]), float(last["wy"]), float(last["wz"])],
         "frame": "DC-1 tower frame: x east, y north, z up from the ground; the S-08 tower point at x = catch_x, y = 0"}
    f.write_text(json.dumps(g, indent=1))
    return g


def vehicle_at(vehicle: tuple, mass: float) -> T.Interface:
    c = next(x for x in L.CASES if x["case"] == CASE)
    b = L.case_booster(vehicle, c)
    mp = b6.mass_properties(b, b6.body_from_file(), mass)
    v0 = T.interface_from_file(T.BOOSTER_FILE)
    return dataclasses.replace(v0, mass=mass, x_cg=mp.x_cg, i_axial=mp.i_axial, i_trans=mp.i_trans)


def capture(tex: Path, vehicle: tuple, g: dict, approach: dict, seed: int | None = None,
            propellant: float | None = None) -> dict:
    c = next(x for x in L.CASES if x["case"] == CASE)
    b = L.case_booster(vehicle, c)
    tw, cs = T.tower_from_file(), T.capture_from_file(T.BOOSTER_FILE)
    v = vehicle_at(vehicle, g["mass_kg"])
    s0 = d6d.capture_state(tw, v, cs, g["pos"], g["vel"], g["axis"])
    ap = {"max_thrust": ENGINES * b.liftoff_rated_thrust / 9, "throttle_min": THROTTLE_MIN, "isp": ISP_SL,
          "propellant": g["propellant_kg"] if propellant is None else propellant, **approach}
    r = T.run_capture(tex, tw, v, cs, s0, DURATION_S, approach=ap, sensing=None if seed is None else {"seed": seed})
    keep = ("outcome", "reasons", "first_contact_s", "cutoff_s", "propellant_used_kg", "flameout_s",
            "lateral_error_at_contact_m", "vertical_speed_at_contact_m_s", "lateral_speed_at_contact_m_s",
            "tilt_at_contact_deg", "max_arm_load_n", "cap")
    return {**{k: r.get(k) for k in keep}, "approach": approach, "seed": seed}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--tower-exe", type=Path, required=True)
    ap.add_argument("--rbc", type=Path, required=True)
    ap.add_argument("--plan", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--case", default="N2_t0.30_cut", choices=("N2_t0.30_cut", "N2_t0.30_arms"))
    a = ap.parse_args(argv)
    global CASE
    CASE = a.case
    a.out.mkdir(parents=True, exist_ok=True)
    c = next(x for x in L.CASES if x["case"] == CASE)
    vehicle = G.vehicles(a.exe, [a.rbc / c["design"]])[c["design"]]
    g = flown_gate(a.exe, vehicle, a.plan, a.out)
    print(f"gate: {g['outcome']}, {g['mass_kg']:.0f} kg ({g['propellant_kg']:.0f} kg propellant), pos {np.round(g['pos'], 2)}, "
          f"vel {np.round(g['vel'], 2)}, rates {np.round(g['rates_rad_s'], 4)} rad/s", flush=True)
    base = {"approach": {}, "nominal": capture(a.tower_exe, vehicle, g, {}),
            "nominal_unlimited": capture(a.tower_exe, vehicle, g, {}, propellant=1e9)}
    keys = list(GRID)
    combos = [dict(zip(keys, vals)) for vals in itertools.product(*GRID.values())]
    with ThreadPoolExecutor(a.jobs) as pool:
        grid = list(pool.map(lambda ap_: capture(a.tower_exe, vehicle, g, ap_), combos))
    ok = sorted((r for r in grid if r["outcome"] == "captured"), key=lambda r: r["propellant_used_kg"])
    seeds = []
    for best in ok[:3]:
        with ThreadPoolExecutor(a.jobs) as pool:
            rs = list(pool.map(lambda s: capture(a.tower_exe, vehicle, g, best["approach"], seed=s), SEEDS))
        seeds.append({"approach": best["approach"], "captured": sum(r["outcome"] == "captured" for r in rs),
                      "runs": rs})
    out = {"label": LABEL, "case": CASE, "gate": g, "throttle_min": THROTTLE_MIN, "engines": ENGINES, **base, "grid": grid,
           "seeds": seeds}
    (a.out / "capture_study.json").write_text(json.dumps(L.jsonable(out), indent=1))
    n = base["nominal"]
    print(f"nominal (DC-1 approach): {n['outcome']}; used {n['propellant_used_kg']:.0f} kg; flame-out {n['flameout_s']}")
    u = base["nominal_unlimited"]
    print(f"nominal, unlimited propellant: {u['outcome']}; cut-off {u['cutoff_s']}; used {u['propellant_used_kg']:.0f} kg")
    print(f"grid: {len(ok)} of {len(grid)} captured")
    for r in ok[:8]:
        print(f"  {r['approach']}: cut-off {r['cutoff_s']:.1f} s, used {r['propellant_used_kg']:.0f} kg")
    for s in seeds:
        print(f"seeds {s['approach']}: {s['captured']} of {len(s['runs'])} captured")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

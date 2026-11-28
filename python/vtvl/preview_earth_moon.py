"""Two-stage Earth-Moon PREVIEW (tracker #27, started by the owner's decision of 2026-11-28).

    python -m vtvl.preview_earth_moon --build-dir <dir with vtvl_orbit> --out preview.html

Writes one self-contained HTML page (no network, no libraries) that draws, in Earth-centred
inertial (ECI) axes, trajectories computed when the command runs:

  1. Ascent: the booster from the pad to separation, the spacecraft to orbit insertion. The C++
     program solves the steering; the positions are the Python reference re-flight of that
     steering (it agrees with the C++ cutoff to millimetres, Phase 22 D2 check (d)).
  2. Booster recovery attempt (return to the launch site, R1): flown by the C++ program; the
     positions are the Python replay of its command record (Phase 22 D4 check (d)).
  3. One orbit after insertion: C++ orbit propagation with J2.
  4. Free return to the Moon and back: the C++ Phase 13 design (`vtvl_orbit freereturn`), from its
     OWN 200 km parking orbit on its own date. It is a separate analysis: the ascent above is not
     phased to it, and gravity is level G2 (analytic Moon).

Nothing is drawn by hand and nothing is animated by the page beyond interpolating these samples.
This is a PREVIEW, not the Phase 31 viewer: 3-DoF point masses (no vehicle attitudes, no
plumes), no Earth rotation or texture, the vehicles are dots.
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

from vtvl import ascent as A
from vtvl import orbit as O
from vtvl import recovery as rc

EXE = ".exe" if __import__("os").name == "nt" else ""
FR_DATE = ("2027", "1", "10", "0", "0", "0")      # the date of the Phase 13 tests


def _pts(ts, ys):
    return [[round(float(t), 3), *(round(float(v) / 1e3, 4) for v in y[:3])] for t, y in zip(ts, ys)]


def ascent_tracks(exe: Path):
    veh, m = A.vehicle_from_file(), A.mission_from_file()
    res = A.run_cpp(exe, veh, m, losses_assumed=A.sizing_losses())
    if not (res.get("ok") and res.get("solved")):
        raise RuntimeError(f"the ascent did not solve: {res.get('termination')}")
    st = res["steering"]
    b = A.fly_booster(veh, m, st["kick_deg"])
    booster = []
    for sol in b.sol:
        ts = np.arange(sol.t[0], sol.t[-1], 1.0).tolist() + [sol.t[-1]]
        booster += _pts(ts, [sol.sol(t) for t in ts])
    ship_sol = A.fly_ship(veh, b.t_staged, b.y_staged, st["a"], st["b"], st["psi"], st["t_cut"], dense=True)
    ts = np.arange(ship_sol.t[0], ship_sol.t[-1], 2.0).tolist() + [ship_sol.t[-1]]
    ship = _pts(ts, [ship_sol.sol(t) for t in ts])
    return res, booster, ship


def recovery_track(exe: Path, res: dict):
    t0 = res["t_separation"]
    y0 = np.array(res["y_booster_separation"][:7], float)
    b, site, tol = rc.booster_from_files(), rc.site_from_file(), rc.tolerance_from_file()
    with tempfile.TemporaryDirectory() as d:
        cmd = Path(d) / "c.csv"
        out = subprocess.run([str(exe), *rc.cpp_args(b, site, tol, t0, y0), "--commands", str(cmd)],
                             capture_output=True, text=True)
        r = json.loads(out.stdout)["recovery"]
        commands = rc.read_commands(cmd)
    y = np.zeros(8)
    y[:7] = y0
    pts = []
    for c in commands:
        if c["t_end"] > c["t"]:
            sol = solve_ivp(lambda _t, yy, c=c: rc.rhs(b, c["u"], c["fraction"], c["accel"], yy, rc.NOMINAL),
                            (c["t"], c["t_end"]), y, method="DOP853", rtol=rc.RTOL, atol=rc.ATOL, dense_output=True)
            ts = np.arange(c["t"], c["t_end"], 2.0).tolist() + [c["t_end"]]
            pts += _pts(ts, [sol.sol(t) for t in ts])
            y = sol.y[:, -1]
    thin = [pts[0]]
    for q in pts[1:]:
        if q[0] - thin[-1][0] >= 1.0:
            thin.append(q)
    if thin[-1] != pts[-1]:
        thin.append(pts[-1])
    return r, thin


def orbit_track(exe: Path, res: dict):
    y = np.array(res["y_cutoff"], float)
    el = O.run_cpp(exe, "elements", *y[:6])
    t_cut = res["t_cutoff"]
    times = list(np.arange(60.0, el["period_s"], 60.0)) + [el["period_s"]]
    pr = O.run_cpp(exe, "propagate", "j2", 1e-12, 1e-9, *y[:6], 0.0, *times)
    pts = [[round(t_cut, 3), *(round(float(v) / 1e3, 4) for v in y[:3])]]
    pts += [[round(t_cut + s["t"], 3), *(round(float(v) / 1e3, 4) for v in s["r"])] for s in pr["samples"]]
    return el, pts


def freereturn_track(exe: Path):
    with tempfile.TemporaryDirectory() as d:
        csv = Path(d) / "fr.csv"
        out = subprocess.run([str(exe), "freereturn", *FR_DATE, "--csv", str(csv)], capture_output=True, text=True,
                             check=True)
        summary = json.loads(out.stdout)
        data = np.genfromtxt(csv, delimiter=",", names=True)
    craft = [[round(float(r["t_s"]), 3), round(r["x_m"] / 1e3, 4), round(r["y_m"] / 1e3, 4), round(r["z_m"] / 1e3, 4),
              round(r["vx_mps"] / 1e3, 7), round(r["vy_mps"] / 1e3, 7), round(r["vz_mps"] / 1e3, 7)] for r in data]
    moon = [[round(float(r["t_s"]), 1), round(r["moon_x_m"] / 1e3, 1), round(r["moon_y_m"] / 1e3, 1),
             round(r["moon_z_m"] / 1e3, 1)] for r in data]
    return summary, craft, moon


def build(exe: Path) -> dict:
    res, booster, ship = ascent_tracks(exe)
    rec, rec_pts = recovery_track(exe, res)
    el, orb = orbit_track(exe, res)
    fr, craft, moon = freereturn_track(exe)
    osc = res["osculating"]
    return {
        "earth_radius_km": O.R_EARTH / 1e3,
        "moon_radius_km": 1737.4,
        "launch": {
            "booster": booster, "ship": ship, "orbit": orb,
            "recovery": rec_pts,
            "events": {"separation_t": res["t_separation"], "cutoff_t": res["t_cutoff"]},
            "facts": {
                "insertion": f"{osc['perigee_altitude_m'] / 1e3:.1f} x {osc['apogee_altitude_m'] / 1e3:.1f} km, "
                             f"{math.degrees(O.state_to_elements(np.array(res['y_cutoff'][:3]), np.array(res['y_cutoff'][3:6])).i):.1f} deg",
                "period_min": round(el["period_s"] / 60, 1),
                "margin_kg": round(res["margin_kg"]),
                "separation_t": round(res["t_separation"], 1),
                "recovery_outcome": rec["outcome"],
                "recovery_reason": rec["reason"][:220],
            },
        },
        "moonshot": {
            "craft": craft, "moon": moon,
            "facts": {
                "tli_utc": fr["tli_utc"], "tli_dv_mps": round(fr["dv_mag"]),
                "perilune_alt_km": round(fr["perilune"]["altitude_m"] / 1e3, 1),
                "perilune_t_h": round(fr["perilune"]["t_s"] / 3600, 1), "perilune_t_s": fr["perilune"]["t_s"],
                "entry_utc": fr["entry"]["utc"], "entry_speed_mps": round(fr["entry"]["speed"]),
                "entry_fpa_deg": round(fr["entry"]["fpa_deg"], 2), "gravity": fr["gravity"], "moon_model": fr["moon"],
                "flyby": "unbound (positive energy relative to the Moon): a flyby, not an orbit",
            },
        },
    }


PAGE = Path(__file__).with_name("preview_earth_moon.html")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m vtvl.preview_earth_moon", description=__doc__.split("\n\n")[0])
    ap.add_argument("--build-dir", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    exe = a.build_dir / f"vtvl_orbit{EXE}"
    if not exe.is_file():
        print(f"missing program: {exe}")
        return 2
    data = build(exe)
    html = PAGE.read_text(encoding="utf-8").replace("/*__DATA__*/null", json.dumps(data, separators=(",", ":")))
    a.out.write_text(html, encoding="utf-8")
    print(f"wrote {a.out} ({len(html) // 1024} KB). Open it in a browser (no server needed).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

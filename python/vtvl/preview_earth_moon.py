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


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _vrel(y):
    return y[3:6] - np.cross(A.OMEGA, y[0:3])


def _row(t, y, u, thr):
    """[t, x, y, z (km), vx, vy, vz (km/s), ux, uy, uz (attitude axis), throttle]"""
    return [round(float(t), 3), *(round(float(v) / 1e3, 6) for v in y[:3]), *(round(float(v) / 1e3, 7) for v in y[3:6]),
            *(round(float(c), 5) for c in u), round(float(thr), 4)]


def _times(t0, t1, fine, coarse, dense_until):
    ts = list(np.arange(t0, min(t1, dense_until), fine)) + list(np.arange(max(t0, dense_until), t1, coarse)) + [t1]
    return sorted(set(round(float(t), 6) for t in ts if t0 <= t <= t1))


def ascent_tracks(exe: Path, veh=None):
    """The stack and the spacecraft, with the attitude axis each one's steering law commands:
    vertical rise, kick, gravity turn (thrust along the air-relative velocity), then the
    spacecraft's linear-tangent law; between separation and ignition the spacecraft coasts and
    its axis is held at the separation direction (no attitude is modelled there).
    veh: the vehicle (default: the scenario file's; DC-7 passes the no-payload one)."""
    veh, m = veh or A.vehicle_from_file(), A.mission_from_file()
    with tempfile.TemporaryDirectory() as d:
        log = Path(d) / "log.csv"
        res = A.run_cpp(exe, veh, m, log=log, losses_assumed=A.sizing_losses())
        tel = np.genfromtxt(log, delimiter=",", names=True, dtype=None, encoding="utf-8")
    if not (res.get("ok") and res.get("solved")):
        raise RuntimeError(f"the ascent did not solve: {res.get('termination')}")
    st = res["steering"]
    b = A.fly_booster(veh, m, st["kick_deg"])
    r0, up, east, north = A.pad(m)
    az, kick = A.launch_azimuth(m), math.radians(st["kick_deg"])
    tilt = math.cos(kick) * up + math.sin(kick) * (math.sin(az) * east + math.cos(az) * north)
    rot = lambda t, v: A.rot_z(A.OMEGA_EARTH * t) @ v           # noqa: E731
    mdot = veh.booster_tw * veh.liftoff_mass / veh.booster.isp_sl

    def thr_booster(y):
        pr, _, _ = A.atmosphere(A.geodetic_altitude(y[0:3]))
        f = mdot * A.G0 * A.isp_at_pressure(veh.booster.isp_sl, veh.booster.isp_vac, pr)
        return min(max(veh.max_accel_g * A.G0 * y[6] / f, veh.throttle_min), veh.throttle_max)

    stack = []
    for k, sol in enumerate(b.sol[:3]):
        for t in _times(sol.t[0], sol.t[-1], 0.2, 0.5, sol.t[-1] - 15 if k == 2 else sol.t[-1]):
            y = sol.sol(t)
            u = rot(t, up) if k == 0 else rot(t, tilt) if k == 1 else _unit(_vrel(y))
            stack.append(_row(t, y, u, thr_booster(y)))
    t_sep = b.t_separation
    u_sep = _unit(_vrel(b.y_separation))
    ship = []
    for sol in b.sol[3:]:
        for t in _times(sol.t[0], sol.t[-1], 0.05, 0.05, sol.t[-1]):
            ship.append(_row(t, sol.sol(t), u_sep, 0.0))
    ship_sol = A.fly_ship(veh, b.t_staged, b.y_staged, st["a"], st["b"], st["psi"], st["t_cut"], dense=True)
    steer = A.ship_direction(st["a"], st["b"], st["psi"], b.t_staged)
    mdot_s = veh.ship_tw * veh.ship_stack / veh.ship.isp_vac
    for t in _times(ship_sol.t[0], ship_sol.t[-1], 0.1, 1.0, ship_sol.t[0] + 20):
        y = ship_sol.sol(t)
        thr = min(max(veh.max_accel_g * A.G0 * y[6] / (mdot_s * A.G0 * veh.ship.isp_vac), veh.throttle_min), veh.throttle_max)
        ship.append(_row(t, y, steer(t, y[0:3], y[3:6], _vrel(y)), thr))
    telemetry = [[round(float(r["t_s"]), 3), str(r["phase"]), round(float(r["altitude_m"]), 1), round(float(r["speed_mps"]), 2),
                  round(float(r["air_speed_mps"]), 2), round(float(r["mass_kg"]), 1), round(float(r["throttle"]), 4),
                  round(float(r["accel_g"]), 3), round(float(r["q_pa"]), 1), round(float(r["mach"]), 3)] for r in tel]
    events = {"liftoff": 0.0, "kick": float(b.t_vertical), "gravity_turn": float(b.t_pitchover), "meco": float(b.t_burnout),
              "separation": float(t_sep), "ship_ignition": float(b.t_staged), "seco": float(res["t_cutoff"]),
              "clearance_m": round(float(b.clearance), 2), "max_q_t": float(tel["t_s"][int(np.argmax(tel["q_pa"]))]),
              "max_q_pa": float(np.max(tel["q_pa"]))}
    pad0 = [round(float(v) / 1e3, 6) for v in r0]
    return res, stack, ship, telemetry, events, pad0


def recovery_track(exe: Path, res: dict):
    """The C++ return-to-launch-site flight (R1), replayed by the Python reference with its command
    record: positions, and the attitude axis = the commanded thrust direction (0.1 s segments)."""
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
    pts, phases, last = [], [], -1.0
    for c in commands:
        if c["t_end"] > c["t"]:
            sol = solve_ivp(lambda _t, yy, c=c: rc.rhs(b, c["u"], c["fraction"], c["accel"], yy, rc.NOMINAL),
                            (c["t"], c["t_end"]), y, method="DOP853", rtol=rc.RTOL, atol=rc.ATOL, dense_output=True)
            step = 1.0 if c["phase"] == "abort-coast" else 0.1
            for t in [c["t"]] + list(np.arange(c["t"] + step, c["t_end"], step)):
                if t - last >= step - 1e-9:
                    pts.append(_row(t, sol.sol(t), c["u"], c["fraction"]))
                    last = t
            y = sol.y[:, -1]
            if not phases or phases[-1][0] != c["phase"]:
                phases.append([c["phase"], round(c["t"], 3)])
    pts.append(_row(commands[-1]["t_end"], y, commands[-1]["u"], 0.0))
    return r, pts, phases


def orbit_track(exe: Path, res: dict):
    y = np.array(res["y_cutoff"], float)
    el = O.run_cpp(exe, "elements", *y[:6])
    t_cut = res["t_cutoff"]
    times = list(np.arange(60.0, el["period_s"], 60.0)) + [el["period_s"]]
    pr = O.run_cpp(exe, "propagate", "j2", 1e-12, 1e-9, *y[:6], 0.0, *times)
    pts = [[round(t_cut, 3), *(round(float(v) / 1e3, 6) for v in y[:3]), *(round(float(v) / 1e3, 7) for v in y[3:6])]]
    pts += [[round(t_cut + s["t"], 3), *(round(float(v) / 1e3, 6) for v in s["r"]), *(round(float(v) / 1e3, 7) for v in s["v"])]
            for s in pr["samples"]]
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


ENTRY_RANGE_KM = 2500.0   # the ENT-V2 campaign's target range (vtvl_orbit entry-campaign default)


def entry_track(exe: Path, fr: dict) -> dict:
    """The spacecraft's guided entry (Phase 16, `vtvl_orbit guided`) at the free return's entry speed and flight-path
    angle, from an equatorial entry interface at 120 km (the program's own start, not the free return's position).
    Rows every 2 s: [t, x, y, z km (ECI), vx, vy, vz km/s, bank rad, g, altitude km, speed m/s, heat flux W/m^2]."""
    import csv
    import tempfile
    speed, fpa = fr["entry"]["speed"], fr["entry"]["fpa_deg"]
    with tempfile.TemporaryDirectory() as d:
        log = Path(d) / "entry.csv"
        out = subprocess.run([str(exe), "guided", repr(float(speed)), repr(float(fpa)), repr(ENTRY_RANGE_KM), "--log", str(log)],
                             capture_output=True, text=True)
        res = json.loads(out.stdout)["guided"]
        with open(log, newline="") as fh:
            rows = list(csv.DictReader(fh))
    f = lambda r, k, s=1.0: round(float(r[k]) * s, 6)  # noqa: E731
    track = [[f(r, "t_s"), f(r, "x_m", 1e-3), f(r, "y_m", 1e-3), f(r, "z_m", 1e-3), f(r, "vx_mps", 1e-3), f(r, "vy_mps", 1e-3),
              f(r, "vz_mps", 1e-3), f(r, "bank_rad"), f(r, "g"), f(r, "altitude_m", 1e-3), f(r, "speed_mps"), f(r, "heat_flux_w_m2")]
             for r in rows[::4]]
    if track[-1][0] != float(rows[-1]["t_s"]):
        r = rows[-1]
        track.append([f(r, "t_s"), f(r, "x_m", 1e-3), f(r, "y_m", 1e-3), f(r, "z_m", 1e-3), f(r, "vx_mps", 1e-3), f(r, "vy_mps", 1e-3),
                      f(r, "vz_mps", 1e-3), f(r, "bank_rad"), f(r, "g"), f(r, "altitude_m", 1e-3), f(r, "speed_mps"), f(r, "heat_flux_w_m2")])
    return {"track": track, "speed_mps": speed, "fpa_deg": fpa, "range_km": ENTRY_RANGE_KM,
            "reached": res["reached"], "miss_m": res["miss_m"], "peak_g": res["peak_g"], "peak_heat_flux": res["peak_heat_flux"],
            "heat_load": res["heat_load"], "reversals": res["reversals"], "duration": res["duration"]}


def catch_tracks(tower_exe: Path) -> dict | None:
    """DC1-13: the tower catch of each vehicle from vtvl_tower (capture + sequence), for the page's capture scene.
    Rows every 0.1 s: [t, x, y, z (tower frame T, m), qw, qx, qy, qz (body to T), th0, z0, th1, z1, thrust N]."""
    import csv
    import tempfile
    from vtvl import tower as T
    if not tower_exe.is_file():
        return None
    tw = T.tower_from_file()
    out = {"tower": {"catch_x_m": tw.catch_x, "carriage_height_m": tw.carriage_height, "column_m": list(tw.column),
                     "arms": [{"pivot_x": a.pivot_x, "pivot_y": (1 if i == 0 else -1) * a.pivot_y, "length": a.length,
                               "radius": a.radius, "sign": 1 if i == 0 else -1} for i, a in enumerate(tw.arms)]},
           "vehicles": {}}
    pair = []
    for name, f in (("booster", T.BOOSTER_FILE), ("ship", T.SPACECRAFT_FILE)):
        v, cs = T.interface_from_file(f), T.capture_from_file(f)
        pair.append((v, cs))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "c.csv"
            r = T.run_capture(tower_exe, tw, v, cs, T.gate_state(tw, v, cs), 75.0, csv=path)
            with open(path, newline="") as fh:
                rows = list(csv.DictReader(fh))
        keep = ("t", "x", "y", "z", "qw", "qx", "qy", "qz", "th0", "z0", "th1", "z1", "thrust")
        track = [[round(float(row[k]), 5) for k in keep] for row in rows[::2]]
        out["vehicles"][name] = {
            "name": v.name, "length_m": v.length, "max_thrust_n": cs.approach["max_thrust"], "x_cg_m": v.x_cg, "diameter_m": v.diameter,
            "hardpoints": [{"station_m": h.station, "azimuth_deg": h.azimuth_deg, "protrusion_m": h.protrusion, "radius_m": h.radius}
                           for h in v.hardpoints],
            "track": track, "outcome": r["outcome"], "cap": r["cap"], "reasons": r["reasons"],
            "events": {"arms": min(x for x in r["arm_command_s"] if x >= 0) if max(r["arm_command_s"]) >= 0 else None,
                       "closed": max(r["arms_closed_s"]) if min(r["arms_closed_s"]) >= 0 else None,
                       "contact": r["first_contact_s"], "cutoff": r["cutoff_s"]},
            "contact": {"vz": r["vertical_speed_at_contact_m_s"], "lateral": r["lateral_error_at_contact_m"],
                        "tilt": r["tilt_at_contact_deg"], "load_mn": max(r["max_arm_load_n"]) / 1e6},
        }
    seq = T.run_sequence(tower_exe, tw, *pair)
    out["sequence"] = {"summary": seq["summary"], "ready_again_s": seq["ready_again_s"], "events": seq["events"]}
    return out


def build(exe: Path) -> dict:
    res, stack, ship, telemetry, events, pad0 = ascent_tracks(exe)
    rec, rec_pts, rec_phases = recovery_track(exe, res)
    el, orb = orbit_track(exe, res)
    fr, craft, moon = freereturn_track(exe)
    osc = res["osculating"]
    events["booster_phases"] = rec_phases
    events["booster_end"] = rec_pts[-1][0]
    return {
        "_fr": fr,
        "earth_radius_km": O.R_EARTH / 1e3, "moon_radius_km": 1737.4,
        "omega_earth": A.OMEGA_EARTH, "pad0_km": pad0,
        "site": {k: v for k, v in rc_site().items() if k in ("tower_e_m", "tower_n_m", "catch_height_m", "gate_height_m")},
        "diameter_m": 9.0,      # config/recovery/expansion_recovery.toml [aero] diameter_m (UNRESOLVED placeholder)
        "launch": {
            "stack": stack, "ship": ship, "booster": rec_pts, "orbit": orb, "telemetry": telemetry, "events": events,
            "facts": {
                "insertion": f"{osc['perigee_altitude_m'] / 1e3:.1f} x {osc['apogee_altitude_m'] / 1e3:.1f} km, "
                             f"{math.degrees(O.state_to_elements(np.array(res['y_cutoff'][:3]), np.array(res['y_cutoff'][3:6])).i):.1f} deg",
                "period_min": round(el["period_s"] / 60, 1), "margin_kg": round(res["margin_kg"]),
                "recovery_outcome": rec["outcome"],
                "booster_propellant_used_kg": round(rec["propellant"]["used_kg"]),
                "booster_impact_zone_km": round(rec["impact"]["zone_distance"] / 1e3, 1),
                "booster_flown_peak_q_kpa": round(rec["flown"]["peak_q"] / 1e3, 1),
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


# Longitude offsets of the owner's models (measured on their pictures): Greenwich and the lunar near side at the map centre.
EARTH_LON0 = 90.0
MOON_LON0 = 58.0


def rc_site() -> dict:
    """S-08 tower and gate geometry (config/recovery/expansion_recovery.toml [site]): UNRESOLVED placeholders."""
    from vtvl import recovery
    return recovery.load_config(recovery.RECOVERY_FILE)["site"]


PAGE = Path(__file__).with_name("preview_earth_moon.html")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m vtvl.preview_earth_moon", description=__doc__.split("\n\n")[0])
    ap.add_argument("--build-dir", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--glb", type=Path, default=None,
                    help="optional visual stand-in model (E3-A1): a .glb with 'Starship' and 'Superheavy' nodes; "
                         "credited on the page; nothing computed depends on it")
    ap.add_argument("--earth-glb", type=Path, default=None, help="optional Earth surface picture from a textured-sphere .glb (owner-stated: NASA)")
    ap.add_argument("--moon-glb", type=Path, default=None, help="optional Moon surface picture from a textured-sphere .glb (owner-stated: GitHub)")
    ap.add_argument("--dc7", action="store_true",
                    help="DC7-05: every scene from DC-7's linked run at the 0 deg tower")
    ap.add_argument("--dc3-plan", type=Path, default=None,
                    help="with --dc7: DC-3's margin plan that reaches the gate (default runs/dc3_glide_study/margin_481.267.csv)")
    ap.add_argument("--rbc", type=Path, default=None, help="with --dc7: the RB-c vehicle folders (default runs/rbc)")
    a = ap.parse_args(argv)
    exe = a.build_dir / f"vtvl_orbit{EXE}"
    if not exe.is_file():
        print(f"missing program: {exe}")
        return 2
    if a.dc7:
        from vtvl import dc7_mission, preview_dc7
        data = preview_dc7.build(exe, a.build_dir / f"vtvl_tower{EXE}", dc7_mission.DC6A_SWEEP,
                                 a.dc3_plan or preview_dc7.DC3_PLAN, a.rbc or preview_dc7.RBC)
    else:
        data = build(exe)
        data["catch"] = catch_tracks(a.build_dir / f"vtvl_tower{EXE}")   # None: no capture scene (vtvl_tower not built)
        data["entry"] = entry_track(exe, data["_fr"])
        del data["_fr"]
    if a.glb:
        from vtvl.preview_model import convert
        data["model"] = convert(a.glb)
    if a.earth_glb or a.moon_glb:   # owner-stated provenance (2026-11-29): Earth from NASA, Moon from GitHub, free to use
        from vtvl.preview_planets import data_url, equirect
        data["textures"] = {"earth": data_url(equirect(a.earth_glb, 2048, EARTH_LON0)) if a.earth_glb else None,
                            "moon": data_url(equirect(a.moon_glb, 1024, MOON_LON0)) if a.moon_glb else None}
    html = PAGE.read_text(encoding="utf-8").replace("/*__DATA__*/null", json.dumps(data, separators=(",", ":")))
    a.out.write_text(html, encoding="utf-8")
    print(f"wrote {a.out} ({len(html) // 1024} KB). Open it in a browser (no server needed).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""DC-5b: the TLI flown as a finite, throttled burn and the error-free flight to the entry interface
(docs/specs/DC5_LUNAR_MISSION_FLOWN.md, DC5-03, DC5-08; approved 2026-11-30).
ANALYSIS, HYPOTHETICAL VEHICLE (E3): true states, 3-DoF, G3; no errors and no corrections (DC-5c).

  1. The DC-5a design (`dc5a_timing.json`): the coasting state at the impulsive TLI time and the mass.
  2. `vtvl_orbit tliburn`: the impulsive G3 design from that state, then the finite burn (rated thrust, 4 g hold,
     fixed inertial direction, centred, cutoff on achieved dv) retargeted by Newton to the same targets.
  3. An independent SciPy re-flight (this module): the burn integrated with the mass as a state (throttle from the
     mass, cutoff as an event on the integrated dv), then `orbit.fly_free_return_g3` from the cutoff.
  4. The propellant at the entry interface and the hand-over state for DC-6 (DC5-07, error-free run).

    python -m vtvl.dc5b_burn --exe PATH --dc5a DIR/dc5a_timing.json --out DIR
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import subprocess
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

from vtvl import orbit as ob
from vtvl import dc5a_timing as t5

G0 = 9.80665
ENGINE = {"thrust_n": 5_632_273.434025819, "isp_s": 375.0, "accel_limit_g": 4.0, "throttle_min": 0.40,
          "throttle_max": 1.0}
DRY_KG = 53_814.672629               # sizing (expansion_sized.toml), the spacecraft's dry mass
RESERVE_KG = 3_324.682364            # S-05 reserve
MCC_ALLOWANCE = 200.0                # DC4-06-A1 (2026-12-01; was 50)
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLE (E3): DC-5b finite TLI burn and error-free flight to the entry interface; "
         "true states, 3-DoF, G3; no execution or navigation errors and no corrections (DC-5c); throttle_min and the "
         "mid-course allowance UNRESOLVED")


# --- Independent references -----------------------------------------------------------------------------------

def throttle_of_mass(m: float, e: dict = ENGINE) -> float:
    """The ascent's law (P18-04): hold the acceleration limit, clamped."""
    return min(e["throttle_max"], max(e["throttle_min"], e["accel_limit_g"] * G0 * m / e["thrust_n"]))


def burn_mass_ode(m0: float, dv: float, e: dict = ENGINE) -> dict:
    """The burn without gravity: integrate m' = -throttle(m) mdot and dv' = throttle F / m, stop at dv."""
    mdot = e["thrust_n"] / (e["isp_s"] * G0)

    def rhs(_t, y):
        th = throttle_of_mass(y[0], e)
        return [-th * mdot, th * e["thrust_n"] / y[0]]

    def done(_t, y):
        return y[1] - dv
    done.terminal, done.direction = True, 1.0
    s = solve_ivp(rhs, (0.0, 1e4), [m0, 0.0], method="DOP853", rtol=1e-12, atol=1e-9, events=done)
    return {"t_burn": float(s.t_events[0][0]), "m_end": float(s.y_events[0][0][0])}


def fly_burn_g3(r0, v0, t_ign: float, tli_tdb: float, w, m0: float, moon, sun, e: dict = ENGINE):
    """The burn in G3 with SciPy: state (r, v, m, dv); thrust along w/|w|; stop when dv reaches |w|.
    t_ign is relative to the impulsive TLI time (the G3 epoch). Returns (t_cutoff, r, v, m)."""
    u = np.asarray(w, float) / np.linalg.norm(w)
    dv_cmd = float(np.linalg.norm(w))
    mdot = e["thrust_n"] / (e["isp_s"] * G0)

    def third(gm, r, rb):
        d = r - rb
        return -gm * (d / np.linalg.norm(d) ** 3 + rb / np.linalg.norm(rb) ** 3)

    def rhs(t, y):
        r, m = y[:3], y[6]
        rm, _ = moon.state(tli_tdb + t)
        rs, _ = sun.state(tli_tdb + t)
        th = throttle_of_mass(m, e)
        a = ob.acceleration(r, True) + third(moon.gm, r, rm) + third(sun.gm, r, rs) + th * e["thrust_n"] / m * u
        return np.concatenate([y[3:6], a, [-th * mdot, th * e["thrust_n"] / m]])

    def done(_t, y):
        return y[7] - dv_cmd
    done.terminal, done.direction = True, 1.0
    s = solve_ivp(rhs, (t_ign, t_ign + 1e3), np.concatenate([r0, v0, [m0, 0.0]]), method="DOP853", rtol=1e-12,
                  atol=1e-9, events=done)
    y = s.y_events[0][0]
    return float(s.t_events[0][0]), y[:3], y[3:6], float(y[6])


def propellant_budget(m_cutoff: float, dry: float = DRY_KG, reserve: float = RESERVE_KG,
                      mcc: float = MCC_ALLOWANCE, isp: float = 375.0) -> dict:
    """Propellant at the entry interface without corrections, and after the full mid-course allowance."""
    after_mcc = m_cutoff * math.exp(-mcc / (isp * G0))
    return {"at_entry_no_mcc_kg": m_cutoff - dry, "above_reserve_no_mcc_kg": m_cutoff - dry - reserve,
            "at_entry_after_allowance_kg": after_mcc - dry, "above_reserve_after_allowance_kg": after_mcc - dry - reserve}


# --- The C++ program and the run ------------------------------------------------------------------------------

def run_cpp(exe: Path, epoch: dt.datetime, r, v, m0: float, csv: Path | None = None) -> dict:
    sec = epoch.second + epoch.microsecond / 1e6
    args = [str(exe), "tliburn", *map(str, (epoch.year, epoch.month, epoch.day, epoch.hour, epoch.minute)), repr(sec),
            "--tli-state", *map(repr, r), *map(repr, v), "--mass", repr(m0), "--g3", str(t5.MOON_FILE), str(t5.SUN_FILE)]
    if csv is not None:
        args += ["--csv", str(csv)]
    p = subprocess.run(args, capture_output=True, text=True)
    return json.loads(p.stdout)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--dc5a", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    d5 = json.loads(a.dc5a.read_text())
    best = d5["best"]
    epoch = dt.datetime.fromisoformat(best["tli_epoch"])
    m0 = d5["insertion"]["mass_kg"]
    c = run_cpp(a.exe, epoch, best["r"], best["v"], m0, a.out / "dc5b_burn.csv")
    f = c["finite"]
    out = {"label": LABEL, "tli_epoch": best["tli_epoch"], "launch_utc": best["launch_utc"], "mass_at_ignition_kg": m0,
           "tli_state": {"r": best["r"], "v": best["v"]},   # the coasting state at the impulsive TLI time (DC-5c)
           "cpp": c}
    # Independent references.
    b = f["burn"]
    ode = burn_mass_ode(m0, f["dv"])
    moon, sun = ob.HorizonsTable(ob.MOON_TABLE), ob.HorizonsTable(ob.SUN_TABLE)
    tli_tdb = t5.tdb_s(epoch)
    tc, rc, vc, mc = fly_burn_g3(np.array(b["start"]["r"]), np.array(b["start"]["v"]), b["t_ignition"], tli_tdb,
                                 f["w"], m0, moon, sun)
    peri, tp, fpa, spd, te = ob.fly_free_return_g3(rc, vc, tli_tdb + tc, moon, sun)
    out["reference"] = {
        "burn_without_gravity": ode,
        "cutoff_t": tc, "cutoff_mass_kg": mc,
        "cutoff_position_diff_m": float(np.linalg.norm(rc - np.array(b["end"]["r"]))),
        "cutoff_velocity_diff_mps": float(np.linalg.norm(vc - np.array(b["end"]["v"]))),
        "perilune_altitude_m": peri, "perilune_t_s": tp, "entry_fpa_deg": fpa, "entry_speed": spd, "entry_t_s": te}
    out["budget"] = propellant_budget(b["m_end"])
    # Hand-over (DC5-07, error-free run): the entry-interface state and time.
    e = f["entry"]
    cutoff_utc = epoch + dt.timedelta(seconds=b["t_cutoff"])
    out["handover"] = {"entry_utc": (cutoff_utc + dt.timedelta(seconds=e["t_s"])).isoformat(), "state": e["state"],
                       "speed": e["speed"], "fpa_deg": e["fpa_deg"], "mass_kg": b["m_end"],
                       "propellant_kg": b["m_end"] - DRY_KG}
    (a.out / "dc5b_burn.json").write_text(json.dumps(out, indent=1, default=str))
    return 0 if f["converged"] and f.get("accepted") else 2


if __name__ == "__main__":
    raise SystemExit(main())

"""Phase 19 sensitivity studies (S-08: tower position, gate tolerances, zone location, engine
fractions, minimum throttle, turn rate). Every run is the C++ program (`vtvl_orbit recover`)
with ONE value changed from config/recovery/expansion_recovery.toml; the outcome and every
margin are recorded, never a pass assumed.

Two families:
  * DESCENT: the synthetic descent state above the tower (recovery.descent_test_state), from the
    `descent` phase: cheap, exercises the landing burn, gate criteria and aborts. Hypothetical.
  * MISSION: from the nominal ascent's separation state (the ascent program), the full return.
    `--no-abort` runs are ANALYSIS (they measure what the guided return does, not a verdict).

    python -m vtvl.recovery_sweeps --out DIR [--mission]
writes DIR/recovery_sweeps.json and DIR/recovery_sweeps.md (generated: do not commit).
"""
from __future__ import annotations

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

from vtvl import recovery as rc

ROOT = Path(__file__).resolve().parents[2]


def _summary(name: str, value, out: dict) -> dict:
    gate = {g["name"]: (g["value"], g["margin"]) for g in out.get("gate", [])}
    pred = out.get("predicted", {})
    return {"study": name, "value": value, "outcome": out["outcome"], "reason": out["reason"],
            "aborted": out.get("abort", {}).get("aborted"), "propellant_used_kg": out.get("propellant", {}).get("used_kg"),
            "propellant_left_kg": out.get("propellant", {}).get("left_kg"),
            "landing_tw_dry_sl": out.get("thrust", {}).get("landing_tw_at_dry_mass_sl"),
            "predicted_outcome": pred.get("outcome"), "predicted_min_landing_tw": pred.get("min_landing_tw"),
            "impact_zone_distance": out.get("impact", {}).get("zone_distance"),
            "abort_min_tower_distance": out.get("impact", {}).get("min_tower_distance"),
            "gate": gate, "analysis_only": out.get("labels", {}).get("analysis_only")}


def descent_cases():
    """(study, value, booster, site, tolerance, state builder kwargs, overrides)."""
    b0, s0, t0 = rc.booster_from_files(), rc.site_from_file(), rc.tolerance_from_file()
    land = replace(b0, landing_fraction=0.10)  # the approved value (P19-13), explicit for the sweeps
    cases = []
    for f in (0.03, 0.04, 0.05, 0.06, 0.08, 0.10, 0.15):
        cases.append(("landing_fraction", f, replace(b0, landing_fraction=f), s0, t0, {}))
    for tm in (0.2, 0.4, 0.6, 0.8):
        cases.append(("throttle_min (landing 0.10)", tm, replace(land, throttle_min=tm), s0, t0, {}))
    for tr in (2.0, 5.0, 10.0, 20.0):
        cases.append(("turn_rate_deg_s (landing 0.10)", tr, replace(land, turn_rate_deg=tr), s0, t0, {}))
    for k in (0.1, 0.25, 0.5, 1.0, 2.0):
        tol = rc.GateTolerance(t0.horizontal_position * k, t0.vertical_position * k, t0.horizontal_speed * k,
                               t0.vertical_speed * k)
        cases.append(("gate_tolerance_scale (landing 0.10)", k, land, s0, tol, {}))
    for e, n in ((0.0, 500.0), (0.0, 0.0), (500.0, 500.0), (-1000.0, 2000.0)):
        cases.append(("tower_e_n (landing 0.10)", (e, n), land, replace(s0, tower_e=e, tower_n=n), t0, {}))
    return cases


def zone_cases():
    """Aborts from 5 km above pad ENU (5000, 0) with the former 3 % landing thrust (so the landing is
    infeasible and the booster aborts); the zone moved."""
    s0, t0 = rc.site_from_file(), rc.tolerance_from_file()
    b0 = replace(rc.booster_from_files(), landing_fraction=0.03)
    cases = []
    for e, n, radius in ((5000.0, 0.0, 1000.0), (4000.0, 0.0, 1000.0), (3000.0, 0.0, 1000.0),
                         (5000.0, 3000.0, 1000.0), (3500.0, 0.0, 1000.0)):
        cases.append(("zone_e_n_radius (landing 0.03)", (e, n, radius), b0, replace(s0, zone_e=e, zone_n=n, zone_radius=radius),
                      t0, {}))
    return cases


def run_descent(exe: Path, case) -> dict:
    name, value, b, s, tol, _ = case
    y0 = rc.descent_test_state(s, b)
    return _summary(name, value, rc.run_cpp(exe, b, s, tol, 0.0, y0, start_phase="descent"))


def run_zone(exe: Path, case) -> dict:
    name, value, b, s, tol, _ = case
    f0 = rc.make_frames(rc.site_from_file())  # the start is fixed in pad ENU, not moved with the zone
    base = f0.pad + 5000.0 * f0.e
    y0 = rc.state_above(base, 5000.0, 100.0, 0.0, -150.0, b.dry + 5000.0)
    return _summary(name, value, rc.run_cpp(exe, b, s, tol, 0.0, y0, start_phase="descent"))


def mission_cases():
    b0, s0, t0 = rc.booster_from_files(), rc.site_from_file(), rc.tolerance_from_file()
    cases = [("mission nominal", "approved values (upward-only loft, P19-11/14)", b0, {}, False),
             ("mission horizontal-only boostback (P19-04)", "boostback_vertical 0", b0, {"vertical": 0}, False)]
    for f in (0.6, 1.0):
        cases.append(("mission boostback_fraction (no abort, analysis)", f, replace(b0, boostback_fraction=f), {}, True))
    for vertical in (1, 0):
        for extra in (0.0, 150e3, 300e3, 450e3):
            cases.append((f"mission return propellant, boostback_vertical {vertical} (no abort, analysis)", extra, b0,
                          {"extra": extra, "vertical": vertical}, True))
    return cases


def run_mission(exe: Path, t_sep: float, y_sep, case) -> dict:
    name, value, b, kw, no_abort = case
    y0 = rc.with_mass(y_sep, y_sep[6] + kw.get("extra", 0.0))
    ov = {("guidance", "boostback_vertical"): kw["vertical"]} if "vertical" in kw else None
    out = rc.run_cpp(exe, b, rc.site_from_file(), rc.tolerance_from_file(), t_sep, y0, no_abort=no_abort, overrides=ov)
    row = _summary(name, value, out)
    row["start_propellant_kg"] = out["propellant"]["start_kg"]
    row["burns"] = out["burns"]
    row["boostback_prediction_tower_distance"] = out["boostback_prediction"]["tower_distance"]
    row["flown_peak_q"] = out["flown"]["peak_q"]
    return row


def downrange_cases():
    """Phase 20 (P20-02 test list): from the nominal separation state with the NOMINAL site fixed.
    (study, value, separation velocity change along the downrange ground track [m/s], overrides)."""
    return [("downrange nominal", "approved values", 0.0, {}),
            ("downrange shortfall (separation -20 m/s along track)", -20.0, -20.0, {}),
            ("downrange overshoot (separation +20 m/s along track)", 20.0, 20.0, {}),
            ("downrange high heating (heat limit 0.2 MW/m^2)", 0.2e6, 0.0, {("limits", "heat_limit_w_m2"): 0.2e6}),
            ("downrange tilt limit", 5.0, 0.0, {("entry_steering", "tilt_max_deg"): 5.0}),
            ("downrange tilt limit", 30.0, 0.0, {("entry_steering", "tilt_max_deg"): 30.0}),
            ("downrange miss tolerance", 500.0, 0.0, {("entry_steering", "miss_tolerance_m"): 500.0}),
            ("downrange miss tolerance", 2000.0, 0.0, {("entry_steering", "miss_tolerance_m"): 2000.0})]


def run_downrange(exe: Path, t_sep: float, y_sep, site, case) -> dict:
    """With aborts ON (the verdict) and the entry report; the site is the nominal one."""
    name, value, dv, ov = case
    cfg = rc.DOWNRANGE_FILE
    b, tol = rc.booster_from_files(cfg), rc.tolerance_from_file(cfg)
    y = np.array(y_sep, float)
    if dv:
        # along the horizontal ground velocity at separation
        g = rc.ground_velocity_ecef(y, t_sep)
        lat, lon, _ = rc.geodetic(rc.eci_to_ecef(y[:3], t_sep))
        e, n, _ = rc.enu_axes(lat, lon)
        h = (g @ e) * e + (g @ n) * n
        y[3:6] += rc.ecef_to_eci(dv * h / np.linalg.norm(h), t_sep)
    out = rc.run_cpp(exe, b, site, tol, t_sep, y, config=cfg, overrides=ov)
    row = _summary(name, value, out)
    row["entry"] = out["entry"]
    row["predicted_entry_reason"] = out["predicted"]["reason"]
    row["flown_peak_q"] = out["flown"]["peak_q"]
    row["flown_peak_heat"] = out["flown"]["peak_heat"]
    row["burns"] = out["burns"]
    return row


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--exe", type=Path, default=None)
    ap.add_argument("--mission", action="store_true", help="also the mission-scale runs (minutes)")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--downrange-only", action="store_true", help="only the Phase 20 downrange cases")
    ap.add_argument("--separation", type=Path, default=None, help="JSON with t_separation, y_booster_separation")
    a = ap.parse_args(argv)
    exe = a.exe
    if exe is None:
        for d in ("build/linux-gcc", "build/linux-clang", "build/windows-msvc/Release", "build/windows-msvc"):
            for n in ("vtvl_orbit", "vtvl_orbit.exe"):
                if (ROOT / d / n).is_file():
                    exe = ROOT / d / n
                    break
            if exe:
                break
    rows = []
    if a.downrange_only:
        from vtvl import recovery_dispersions as rd
        if a.separation:
            sj = json.loads(a.separation.read_text())
            t_sep, y_sep = sj["t_separation"], np.array(sj["y_booster_separation"][:7])
        else:
            t_sep, y_sep = rc.separation_state(exe)
        site, _ = rd.nominal_site(exe, t_sep, y_sep)
        with ThreadPoolExecutor(a.jobs) as pool:
            rows = list(pool.map(lambda c: run_downrange(exe, t_sep, y_sep, site, c), downrange_cases()))
        a.out.mkdir(parents=True, exist_ok=True)
        (a.out / "downrange_sweeps.json").write_text(json.dumps(rows, indent=1, default=str))
        for r in rows:
            e = r["entry"]
            print(f"{r['study']} | {r['value']} | {r['outcome']} | entry {e['status']} (predicted: {r['predicted_entry_reason'][:160]}) "
                  f"| flown q {r['flown_peak_q'] / 1e3:.0f} kPa | left {r['propellant_left_kg'] / 1e3:.1f} t")
        return 0
    with ThreadPoolExecutor(a.jobs) as pool:
        rows += list(pool.map(lambda c: run_descent(exe, c), descent_cases()))
        rows += list(pool.map(lambda c: run_zone(exe, c), zone_cases()))
        if a.mission:
            t_sep, y_sep = rc.separation_state(exe)
            rows += list(pool.map(lambda c: run_mission(exe, t_sep, y_sep, c), mission_cases()))
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "recovery_sweeps.json").write_text(json.dumps(rows, indent=1, default=str))
    lines = ["| study | value | outcome | propellant used / left [kg] | gate margins (h pos, v pos, h spd, v spd) | note |",
             "|---|---|---|---|---|---|"]
    for r in rows:
        margins = ", ".join(f"{m:.2f}" for _, m in r["gate"].values()) if r["gate"] else "-"
        used = r["propellant_used_kg"]
        left = r["propellant_left_kg"]
        note = r["predicted_outcome"] if r["aborted"] else ""
        if r.get("impact_zone_distance") and r["aborted"]:
            note += f"; impact {r['impact_zone_distance']:.0f} m from zone centre, abort min tower dist {r['abort_min_tower_distance']:.0f} m"
        if r.get("analysis_only"):
            note += " [ANALYSIS: no abort]"
        if "boostback_prediction_tower_distance" in r:
            note += f"; boostback-end predicted impact {r['boostback_prediction_tower_distance'] / 1e3:.1f} km from tower"
        lines.append(f"| {r['study']} | {r['value']} | {r['outcome']} | {used:.0f} / {left:.0f} | {margins} | {note} |")
    (a.out / "recovery_sweeps.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

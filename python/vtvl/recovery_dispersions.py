"""Phase 20 dispersion study (P20-04, approved; hypothetical, UNRESOLVED): the downrange booster
recovery flown by the C++ program (`vtvl_orbit recover --downrange-site`) for sampled separation
states and atmospheres. The sampling lives here (deterministic for a seed and configuration,
tested); every case is recorded, failures included; nothing is excluded from the statistics.
100 cases are a study, NOT a statistical safety certification.

    python -m vtvl.recovery_dispersions --out DIR [--cases N] [--jobs J]
writes DIR/dispersions.json (every case and its result) and DIR/dispersions.md (generated).
"""
from __future__ import annotations

import argparse
import json
import math
import tomllib
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from vtvl import recovery as rc

SCHEMA = {
    "sampling": {"seed": lambda x: isinstance(x, int) and x >= 0, "cases": lambda x: isinstance(x, int) and x >= 1,
                 "clip_sigma": lambda x: 0 < x < 10},
    "separation": {"position_sigma_m": lambda x: x >= 0, "velocity_sigma_mps": lambda x: x >= 0},
    "atmosphere": {"density_sigma_rel": lambda x: 0 <= x < 0.3, "cd_sigma_rel": lambda x: 0 <= x < 0.3,
                   "wind_speed_mps": lambda x: x >= 0, "wind_ceiling_m": lambda x: x >= 0},
}


def load(path: Path = rc.DISPERSION_FILE) -> dict:
    d = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    for t in d:
        if t not in SCHEMA:
            raise ValueError(f"unknown table [{t}]")
    for t, keys in SCHEMA.items():
        if t not in d:
            raise ValueError(f"missing table [{t}]")
        for k in d[t]:
            if k not in keys:
                raise ValueError(f"unknown key {t}.{k}")
        for k, ok in keys.items():
            if k not in d[t]:
                raise ValueError(f"missing key {t}.{k}")
            x = d[t][k]
            if isinstance(x, bool) or not isinstance(x, (int, float)) or not ok(x):
                raise ValueError(f"{t}.{k} = {x!r} out of range")
    # clip_sigma < 10 and sigma_rel < 0.3 keep the scale factors >= 1 - 3 = positive (3 = 10 x 0.3)
    return d


@dataclass(frozen=True)
class Case:
    index: int
    d_position: tuple  # ECI [m]
    d_velocity: tuple  # ECI [m/s]
    density_scale: float
    cd_scale: float
    wind_from_deg: float
    wind_east: float   # the wind's velocity (toward which it blows), local east [m/s]
    wind_north: float


def sample(cfg: dict, cases: int | None = None) -> list[Case]:
    """Draw order per case: 3 position, 3 velocity, density z, Cd z, wind direction. Independent."""
    s, sep, atm = cfg["sampling"], cfg["separation"], cfg["atmosphere"]
    rng = np.random.default_rng(s["seed"])
    clip = s["clip_sigma"]
    out = []
    for i in range(cases if cases is not None else s["cases"]):
        dp = rng.normal(0.0, 1.0, 3) * sep["position_sigma_m"]
        dv = rng.normal(0.0, 1.0, 3) * sep["velocity_sigma_mps"]
        zd = float(np.clip(rng.normal(), -clip, clip))
        zc = float(np.clip(rng.normal(), -clip, clip))
        az = float(rng.uniform(0.0, 360.0))
        spd = atm["wind_speed_mps"]
        # FROM azimuth az (north toward east): the air moves toward az + 180 deg.
        we = -spd * math.sin(math.radians(az))
        wn = -spd * math.cos(math.radians(az))
        out.append(Case(i, tuple(float(x) for x in dp), tuple(float(x) for x in dv), 1.0 + atm["density_sigma_rel"] * zd, 1.0 + atm["cd_sigma_rel"] * zc, az,
                        we, wn))
    return out


SITES = ("burned", "natural")


def nominal_site(exe: Path, t0: float, y0, site: str = "burned") -> tuple[rc.Site, dict]:
    """The NOMINAL site, computed ONCE from the declared nominal reference (the nominal separation
    state, the downrange scenario, the nominal atmosphere), by the C++. `site` (P22-08): "burned" is
    the scenario file's definition (P21-01 burned trajectory, today's default); "natural" is the
    P20-01 natural impact (burned_site 0), for the Phase 20 campaign. Every dispersed case targets it."""
    if site not in SITES:
        raise ValueError(f"site must be one of {SITES}, not {site!r}")
    cfg = rc.DOWNRANGE_FILE
    b, base, tol = rc.booster_from_files(cfg), rc.site_from_file(cfg), rc.tolerance_from_file(cfg)
    ov = {("downrange", "burned_site"): 0} if site == "natural" else None
    site_obj, dr = rc.cpp_site(exe, b, base, tol, t0, y0, config=cfg, overrides=ov)
    return site_obj, dict(dr, site_option=site)


def fly_case(exe: Path, site: rc.Site, t0: float, y0, case: Case, atm_ceiling: float) -> dict:
    cfg = rc.DOWNRANGE_FILE
    b = rc.booster_from_files(cfg)
    b = replace(b, cd=b.cd * case.cd_scale)
    y = np.array(y0, float)
    y[:3] += case.d_position
    y[3:6] += case.d_velocity
    env = rc.Environment(case.density_scale, case.wind_east, case.wind_north, atm_ceiling)
    out = rc.run_cpp(exe, b, site, rc.tolerance_from_file(cfg), t0, y, config=cfg, env=env)
    return {"case": case.__dict__, "outcome": out["outcome"], "reason": out["reason"], "entry": out.get("entry"),
            "propellant_left_kg": out["propellant"]["left_kg"], "flown": out["flown"], "limits": out["limits"],
            "impact": out["impact"], "gate": out["gate"], "downrange": out.get("downrange"),
            "predicted_outcome": out["predicted"]["outcome"], "predicted_reason": out["predicted"]["reason"]}


def summarise(rows: list[dict]) -> dict:
    n = len(rows)
    outcomes = {}
    for r in rows:
        outcomes[r["outcome"]] = outcomes.get(r["outcome"], 0) + 1
    entry = {}
    for r in rows:
        k = (r["entry"] or {}).get("status", "?")
        entry[k] = entry.get(k, 0) + 1
    pq = np.array([r["flown"]["peak_q"] for r in rows])
    ph = np.array([r["flown"]["peak_heat"] for r in rows])
    left = np.array([r["propellant_left_kg"] for r in rows])
    ends = np.array([r["downrange"]["end_from_site_m"] for r in rows if r.get("downrange")])
    pred_entry = {}
    for r in rows:
        k = r["predicted_outcome"]
        pred_entry[k] = pred_entry.get(k, 0) + 1
    stat = lambda a: {"min": float(a.min()), "median": float(np.median(a)), "max": float(a.max())} if a.size else None  # noqa: E731
    q_over = sum(1 for r in rows if r["limits"]["q_margin"] < 0)
    h_over = sum(1 for r in rows if r["limits"]["heat_margin"] < 0)
    return {"cases": n, "outcomes": outcomes, "flown_q_limit_exceeded": q_over, "flown_heat_limit_exceeded": h_over, "gate_reached": outcomes.get("GATE_REACHED", 0),
            "success_rate_gate": outcomes.get("GATE_REACHED", 0) / n, "abort_in_zone": outcomes.get("ABORT_IN_ZONE", 0),
            "entry_status": entry, "predicted_outcomes": pred_entry, "flown_peak_q_pa": stat(pq),
            "flown_peak_heat_w_m2": stat(ph), "propellant_left_kg": stat(left), "end_from_site_m": stat(ends),
            "note": "100 cases are a study, not a statistical safety certification; all cases included"}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--separation", type=Path, default=None, help="JSON with t_separation, y_booster_separation (else: run the ascent)")
    ap.add_argument("--cases", type=int, default=None)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--site", choices=SITES, default="burned",
                    help="burned: P21-01 (the scenario file, default); natural: P20-01 natural impact (P22-08)")
    a = ap.parse_args(argv)
    cfg = load()
    if a.separation:
        s = json.loads(a.separation.read_text())
        t0, y0 = s["t_separation"], np.array(s["y_booster_separation"][:7])
    else:
        t0, y0 = rc.separation_state(a.exe)
    site, site_info = nominal_site(a.exe, t0, y0, a.site)
    cases = sample(cfg, a.cases)
    ceiling = cfg["atmosphere"]["wind_ceiling_m"]
    with ThreadPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(lambda c: fly_case(a.exe, site, t0, y0, c, ceiling), cases))
    summary = summarise(rows)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "dispersions.json").write_text(json.dumps({"config": cfg, "site": site_info, "summary": summary, "cases": rows},
                                                        indent=1, default=str))
    lines = [f"# Downrange dispersion study ({summary['cases']} cases, seed {cfg['sampling']['seed']})", "",
             "HYPOTHETICAL, UNRESOLVED. Not a safety certification.", "", "```", json.dumps(summary, indent=1), "```", "",
             "| case | outcome | entry | peak q [kPa] | propellant left [t] | end from site [m] |", "|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f"| {r['case']['index']} | {r['outcome']} | {(r['entry'] or {}).get('status')} | "
                     f"{r['flown']['peak_q'] / 1e3:.0f} | {r['propellant_left_kg'] / 1e3:.1f} | "
                     f"{(r['downrange'] or {}).get('end_from_site_m', float('nan')):.0f} |")
    (a.out / "dispersions.md").write_text("\n".join(lines) + "\n")
    print(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

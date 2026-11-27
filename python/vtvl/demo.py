"""Phase 22: the reproducible demonstration (docs/specs/P22_DEMONSTRATION.md, approved 2026-11-27).

    python -m vtvl.demo --build-dir <dir with vtvl_sim, vtvl_fsw, vtvl_orbit> --out <new empty dir>
                        [--archive <VTVL_recovery_outputs_P19_P21.zip>] [--full-studies [--jobs N]]

One command runs four components with their checks and writes one report:

    D1  the hop (VTVL-H1), in-process and with the flight software in its own process (SIL)
    D2  the 3-DoF ascent to orbit of the sized two-stage vehicle (analysis, truth-fed guidance)
    D3  orbit propagation of D2's insertion state with J2
    D4  the recovery finding: three nominal concepts re-flown live from D2's separation state

This module adds no physics: every trajectory comes from the C++ programs, and every independent
check from the existing Python references (`ascent`, `orbit`, `recovery`). Expected values and
tolerances come from `config/demo/demo.toml`, each with its source.

Statuses: PASS, FAIL, UNRESOLVED (a check whose criterion is not approved yet; not PASS, P22-06A),
NOT RUN (could not run, with the reason), SKIPPED (an optional check whose input was not given).
Exit code (P22-06, P22-06A): 0 when every component is PASS; 1 when any is FAIL, NOT RUN or
UNRESOLVED; 2 for a usage error or a missing program.

This demonstration does not replace the test suites: acceptance rests on ctest (fast and full) and
pytest --full on Windows and Linux.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import platform
import re
import subprocess
import sys
import time
import tomllib
import zipfile
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from vtvl import ascent as A
from vtvl import orbit as O
from vtvl import recovery as rc

ROOT = Path(__file__).resolve().parents[2]
DEMO_FILE = ROOT / "config" / "demo" / "demo.toml"
CLOSING = ("This demonstration does not replace the test suites; acceptance rests on ctest (fast and "
           "full) and pytest --full on Windows and Linux.")
EXE = ".exe" if os.name == "nt" else ""

PASS, FAIL, UNRESOLVED, NOT_RUN, SKIPPED = "PASS", "FAIL", "UNRESOLVED", "NOT RUN", "SKIPPED"


# --- small helpers ---------------------------------------------------------------------------

def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for block in iter(lambda: fh.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def check(cid: str, what: str, status: str, measured=None, limit=None, source: str = "") -> dict:
    return {"id": cid, "check": what, "status": status, "measured": measured, "limit": limit, "source": source}


def passed(ok: bool) -> str:
    return PASS if ok else FAIL


def component_status(checks: list[dict]) -> str:
    s = [c["status"] for c in checks if c["status"] != SKIPPED]
    if not s:
        return NOT_RUN
    for word in (FAIL, NOT_RUN, UNRESOLVED):
        if word in s:
            return word
    return PASS


def run(cmd: list[str], cwd: Path = ROOT, timeout: float | None = None) -> subprocess.CompletedProcess:
    return subprocess.run([str(c) for c in cmd], cwd=cwd, capture_output=True, text=True, timeout=timeout)


def load_demo(path: Path = DEMO_FILE) -> dict:
    with open(path, "rb") as fh:
        return tomllib.load(fh)


# --- D1: the hop -----------------------------------------------------------------------------

def d1_hop(cfg: dict, build: Path, out: Path) -> dict:
    c = cfg["d1_hop"]
    scenario = c["scenario"]
    sim, fsw = build / f"vtvl_sim{EXE}", build / f"vtvl_fsw{EXE}"
    runs = {}
    for name, extra in (("in_process", []), ("sil", ["--fsw-process", str(fsw)])):
        d = out / "d1_hop" / name
        r = run([sim, scenario, "--out", d, *extra])
        (out / "d1_hop" / f"{name}_console.txt").write_text(r.stdout + r.stderr, encoding="utf-8")
        runs[name] = (r.returncode, json.loads((d / "run.json").read_text()) if (d / "run.json").is_file() else None)
    checks = []
    for name, (code, rj) in runs.items():
        checks.append(check(f"a-{name}", f"vtvl_sim ({name}) exits 0 and writes run.json",
                            passed(code == 0 and rj is not None), {"exit": code}, "exit 0", "vtvl_sim"))
    rj = runs["in_process"][1]
    sil = runs["sil"][1]
    if rj is None or sil is None:
        return {"checks": checks}
    td = rj["touchdown"]
    checks.append(check("b", "touchdown within the touchdown limits; terminal event landed",
                        passed(rj["termination"] == "landed" and td["outcome"] == "landed" and td["within_limits"] is True),
                        {k: td[k] for k in ("vertical_speed_m_s", "horizontal_speed_m_s", "tilt_deg",
                                            "body_rate_deg_s", "miss_distance_m", "within_limits")},
                        "run.json touchdown.within_limits", "LND-01; run.json touchdown block"))
    chain = c["guidance_chain"]
    seen = []
    guards_ok = True
    for e in rj["events"]:
        m = re.match(r"guidance (\w+) -> (\w+): (.+)", e["name"])
        if m:
            seen.append((m.group(1), m.group(2)))
            guards_ok &= bool(m.group(3).strip())
    want = list(zip(chain[:-1], chain[1:]))
    checks.append(check("c", "every guidance transition PadHold to Landed logged in order, each with its guard",
                        passed(seen == want and guards_ok), [f"{a}->{b}" for a, b in seen],
                        [f"{a}->{b}" for a, b in want], "demo.toml d1_hop.guidance_chain; run.json events"))
    checks.append(check("d", "no ground-truth access by the flight software",
                        passed(rj["truth_access"] is False and sil["truth_access"] is False),
                        {"in_process": rj["truth_access"], "sil": sil["truth_access"]}, False, "FSW isolation (V-14)"))
    checks.append(sil_check(sil, td))
    return {"checks": checks, "touchdown": td, "t_end_s": rj["t_end_s"], "apogee_m": rj["apogee_m"]}


def sil_check(sil: dict, td: dict) -> dict:
    """P22-05: the run whose flight software ran as its own program (run.json names it `vtvl_fsw`,
    or `vtvl_fsw.exe` on Windows) lands with a touchdown block identical to the in-process run's."""
    separate = Path(str(sil["flight_computer"])).stem == "vtvl_fsw"
    return check("e", "SIL equality: the separate-process run lands identically (P22-05)",
                 passed(separate and sil["touchdown"] == td),
                 {"flight_computer": sil["flight_computer"], "touchdown_equal": sil["touchdown"] == td},
                 "flight software vtvl_fsw[.exe]; identical touchdown block", "P22-05")


# --- D2: ascent to orbit ---------------------------------------------------------------------

def d2_ascent(cfg: dict, build: Path, out: Path) -> dict:
    c = cfg["d2_ascent"]
    for key, module_path in (("scenario", A.SCENARIO_FILE), ("vehicle", A.VEHICLE_FILE)):
        if (ROOT / c[key]).resolve() != Path(module_path).resolve():
            raise RuntimeError(f"demo.toml d2_ascent.{key} is {c[key]}, but the ascent module reads {module_path}")
    d = out / "d2_ascent"
    d.mkdir(parents=True)
    veh, m = A.vehicle_from_file(), A.mission_from_file()
    losses = A.sizing_losses()
    res = A.run_cpp(build / f"vtvl_orbit{EXE}", veh, m, log=d / "ascent_log.csv", losses_assumed=losses)
    (d / "ascent.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    checks = []
    term = res.get("termination", {})
    checks.append(check("a", "ascent solved; terminated at spacecraft CUTOFF; exit 0",
                        passed(res.get("ok") and res.get("solved") and term.get("reason") == "CUTOFF"
                               and term.get("phase") == "spacecraft" and res["exit_code"] == 0),
                        {"ok": res.get("ok"), "solved": res.get("solved"), "termination": term.get("reason"),
                         "phase": term.get("phase"), "exit": res["exit_code"]}, "CUTOFF, spacecraft, exit 0", "P18-06"))
    if not (res.get("ok") and res.get("solved")):
        return {"checks": checks, "result": res}
    kick = res["steering"]["kick_deg"]
    sol = A.solve_kick(veh, m, kick)
    py = A.gates(veh, m, sol, losses)
    cpp_g = {k: v["pass"] for k, v in res["gates"].items()}
    py_g = {k: bool(py[k][0]) for k in ("AV-1", "AV-2", "AV-3")}
    checks.append(check("b", "exit gates AV-1 to AV-3 pass in the C++ and agree with the Python evaluation",
                        passed(all(cpp_g.values()) and cpp_g == py_g), {"cpp": cpp_g, "python": py_g},
                        "all pass, equal", "P18-06; test_gates_agree_between_the_codes"))
    hashes = {"scenario": (res.get("scenario_file_sha256"), A.file_sha256(A.SCENARIO_FILE)),
              "vehicle": (res.get("vehicle_file_sha256"), A.file_sha256(A.VEHICLE_FILE))}
    checks.append(check("c", "provenance: the hashes the result carries equal the input files' SHA-256",
                        passed(all(a == b for a, b in hashes.values())), hashes, "equal", "P18-11"))
    st = res["steering"]
    b = A.fly_booster(veh, m, kick)
    yc = A.fly_ship(veh, b.t_staged, b.y_staged, st["a"], st["b"], st["psi"], st["t_cut"]).y[:, -1]
    y = np.array(res["y_cutoff"])
    dpos, dvel = float(np.linalg.norm(y[:3] - yc[:3])), float(np.linalg.norm(y[3:6] - yc[3:6]))
    dmargin = abs(res["margin_kg"] - A.margin(veh, yc))
    checks.append(check("d", "independent check (L3): the Python reference re-flies the C++ steering to the same cutoff",
                        passed(dpos < c["reflight_position_m"] and dvel < c["reflight_velocity_mps"]
                               and dmargin < c["reflight_margin_kg"]),
                        {"position_m": dpos, "velocity_mps": dvel, "margin_kg": dmargin},
                        {"position_m": c["reflight_position_m"], "velocity_mps": c["reflight_velocity_mps"],
                         "margin_kg": c["reflight_margin_kg"]}, "test_cpp_and_python_fly_the_same_trajectory"))
    return {"checks": checks, "result": res}


# --- D3: orbit propagation -------------------------------------------------------------------

def energy_j2(r, v) -> float:
    rn = float(np.linalg.norm(r))
    s = r[2] / rn
    u = -O.MU / rn * (1.0 - O.J2 * (O.R_EARTH / rn) ** 2 * 0.5 * (3.0 * s * s - 1.0))
    return 0.5 * float(v @ v) + u


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def d3_orbit(cfg: dict, build: Path, out: Path, ascent_result: dict) -> dict:
    c = cfg["d3_orbit"]
    exe = build / f"vtvl_orbit{EXE}"
    d = out / "d3_orbit"
    d.mkdir(parents=True)
    y0 = np.array(ascent_result["y_cutoff"], float)
    r0, v0 = y0[:3], y0[3:6]
    el = O.run_cpp(exe, "elements", *r0, *v0)
    a, e = el["a"], el["e"]
    peri, apo = a * (1 - e) - O.R_EARTH, a * (1 + e) - O.R_EARTH
    osc = ascent_result["osculating"]
    dperi, dapo = abs(peri - osc["perigee_altitude_m"]), abs(apo - osc["apogee_altitude_m"])
    checks = [check("a", "the insertion orbit from `elements` equals the ascent's reported orbit",
                    passed(dperi <= c["insertion_roundoff_m"] and dapo <= c["insertion_roundoff_m"]),
                    {"perigee_altitude_m": peri, "apogee_altitude_m": apo, "differences_m": [dperi, dapo]},
                    c["insertion_roundoff_m"], "demo.toml d3_orbit.insertion_roundoff_m (round-off allowance)")]
    period = el["period_s"]
    t_end = c["periods"] * period
    times = list(np.arange(0.0, t_end, c["sample_s"])[1:]) + [t_end]
    t0 = time.perf_counter()
    prop = O.run_cpp(exe, "propagate", "j2", c["rtol"], c["atol"], *r0, *v0, 0.0, *times)
    runtime = time.perf_counter() - t0
    samples = prop["samples"]
    with open(d / "samples.csv", "w", encoding="utf-8") as fh:
        fh.write("t,x,y,z,vx,vy,vz,steps,rejected,evaluations\n")
        for s in samples:
            fh.write(",".join(repr(float(x)) for x in [s["t"], *s["r"], *s["v"]]) +
                     f",{s['steps']},{s['rejected']},{s['evaluations']}\n")
    (d / "propagation.json").write_text(json.dumps({"elements": el, "times": len(times), "ok": prop["ok"]}, indent=1),
                                        encoding="utf-8")
    if not (prop["ok"] and len(samples) == len(times)):
        checks.append(check("b", "propagation completed", FAIL, {"ok": prop["ok"], "samples": len(samples)},
                            len(times), "vtvl_orbit propagate"))
        return {"checks": checks}
    rs = [np.array(s["r"]) for s in samples]
    vs = [np.array(s["v"]) for s in samples]
    e0, hz0 = energy_j2(r0, v0), float(np.cross(r0, v0)[2])
    de = max(abs(energy_j2(r, v) - e0) / abs(e0) for r, v in zip(rs, vs))
    dh = max(abs(float(np.cross(r, v)[2]) - hz0) / abs(hz0) for r, v in zip(rs, vs))
    checks.append(check("b", "conservation: J2 energy integral and polar angular momentum, largest relative error",
                        passed(de <= c["conservation_relative"] and dh <= c["conservation_relative"]),
                        {"energy_j2": de, "h_z": dh}, c["conservation_relative"], "ORB-V2 bound (P22-03)"))
    # ORB-V3's method: average the osculating node over one orbit at each end of the span.
    t_arr = np.array([s["t"] for s in samples])
    raan = [O.state_to_elements(r, v).raan for r, v in zip(rs, vs)]
    ref = raan[0]
    first = [i for i, t in enumerate(t_arr) if t < period]
    last = [i for i, t in enumerate(t_arr) if t > t_end - period]
    w0 = float(np.mean([_wrap(raan[i] - ref) for i in first]))
    w1 = float(np.mean([_wrap(raan[i] - ref) for i in last]))
    dt = float(np.mean(t_arr[last]) - np.mean(t_arr[first]))
    measured = (w1 - w0) / dt
    i0 = O.state_to_elements(r0, v0).i
    theory, _ = O.j2_secular_rates(a, e, i0)
    rel = abs(measured - theory) / abs(theory)
    checks.append(check("c", "mean nodal regression within 1 % of first-order J2 theory (L4); apsidal rotation "
                        "not checked (near-circular orbit, argument of periapsis ill-defined)",
                        passed(rel <= c["nodal_rate_relative"]),
                        {"measured_deg_per_day": math.degrees(measured) * 86400,
                         "theory_deg_per_day": math.degrees(theory) * 86400, "relative": rel},
                        c["nodal_rate_relative"], "ORB-V3 (Part 2 section 1.3)"))
    py = O.propagate(r0, v0, 0.0, times, j2=True, rtol=c["rtol"], atol=c["atol"])
    dpos = max(float(np.linalg.norm(np.array(s["r"]) - p["r"])) for s, p in zip(samples, py))
    dvel = max(float(np.linalg.norm(np.array(s["v"]) - p["v"])) for s, p in zip(samples, py))
    checks.append(check("d", "independent check (L3): SciPy DOP853 with the same settings, at every sample",
                        passed(dpos < c["crosscheck_position_m"] and dvel < c["crosscheck_velocity_mps"]),
                        {"position_m": dpos, "velocity_mps": dvel},
                        {"position_m": c["crosscheck_position_m"], "velocity_mps": c["crosscheck_velocity_mps"]},
                        "ORB-V10; test_cpp_matches_scipy_dop853_step_for_step"))
    ref_end = np.concatenate([samples[-1]["r"], samples[-1]["v"]])
    conv = {}
    for rt in c["convergence_rtols"]:
        s = O.run_cpp(exe, "propagate", "j2", rt, c["atol"], *r0, *v0, 0.0, t_end)["samples"][-1]
        y = np.concatenate([s["r"], s["v"]])
        conv[repr(rt)] = {"position_m": float(np.linalg.norm(y[:3] - ref_end[:3])),
                          "velocity_mps": float(np.linalg.norm(y[3:] - ref_end[3:]))}
    pos = [conv[repr(rt)]["position_m"] for rt in c["convergence_rtols"]]   # loosest first
    checks.append(check("e", f"numerical convergence (L5): final-state difference from rtol {c['rtol']} shrinks as "
                        "the tolerance tightens (sizes reported, not judged against a limit)",
                        passed(all(x > y for x, y in zip(pos, pos[1:]))), conv, "monotone decrease", "P22-03"))
    return {"checks": checks, "settings": {"integrator": c["integrator"], "rtol": c["rtol"], "atol": c["atol"],
                                           "periods": c["periods"], "sample_s": c["sample_s"],
                                           "period_s": period, "span_s": t_end, "samples": len(samples),
                                           "steps": sum(s["steps"] for s in samples),
                                           "rejected": sum(s["rejected"] for s in samples),
                                           "evaluations": sum(s["evaluations"] for s in samples),
                                           "runtime_s": runtime},
            "note": "Tolerance and convergence bound the integration error of this model (gravity level G1: "
                    "point-mass Earth + J2) only; they are not evidence of physical accuracy."}


# --- D4: the recovery finding ----------------------------------------------------------------

def _from_reason(pattern: str, text: str) -> float:
    m = re.search(pattern, text)
    if not m:
        raise ValueError(f"the C++ reason text no longer matches /{pattern}/: {text[:200]}")
    return float(m.group(1))


def recovery_numbers(case: str, res: dict) -> dict:
    """The quantities the closure report states for each case, read from one result."""
    pr = res["predicted"]
    if case == "R1":
        burn = res["burns"][0]
        return {"propellant_used_kg": res["propellant"]["used_kg"],
                "burn_duration_s": burn["t_end"] - burn["t_start"], "burn_ideal_dv_mps": burn["ideal_dv"],
                "predicted_impact_tower_km": _from_reason(r"predicted impact ([\d.]+) km from the tower", pr["reason"]),
                "impact_zone_distance_km": res["impact"]["zone_distance"] / 1e3,
                "flown_peak_q_kpa": res["flown"]["peak_q"] / 1e3}
    dr = res["downrange"]
    n = {"site_pad_e_km": dr["site_pad_e"] / 1e3, "site_pad_n_km": dr["site_pad_n"] / 1e3,
         "reserve_t": pr["propellant_left_kg"] / 1e3,
         "predicted_peak_q_kpa": _from_reason(r"peak q ([\d.]+) Pa", pr["reason"]) / 1e3,
         "predicted_miss_m": _from_reason(r"predicted miss ([\d.]+) m", pr["reason"]),
         "flown_peak_q_kpa": res["flown"]["peak_q"] / 1e3}
    return n


def classification_check(case: str, exp: dict, res: dict) -> dict:
    """Outcome classes against the closure report, compared exactly (P22-04: never weakened). A case
    that reaches the gate, or any changed class, FAILS as a changed finding: never reported as a
    success, never quietly reported as the old finding."""
    exceeded = res["flown"]["peak_q"] > res["limits"]["q_limit"] or res["flown"]["peak_heat"] > res["limits"]["heat_limit"]
    live = {"outcome": res["outcome"], "predicted_outcome": res["predicted"]["outcome"],
            "abort_phase": res["abort"]["phase"] if res["abort"]["aborted"] else None,
            "limits_exceeded": bool(exceeded)}
    want = {k: exp[k] for k in ("outcome", "predicted_outcome", "abort_phase", "limits_exceeded")}
    ok = live == want and res["outcome"] != "GATE_REACHED"
    ch = check(f"{case}-b", f"{case}: outcome classification equals the closure report's, exactly", passed(ok),
               live, want, exp["source"])
    if not ok:
        ch["finding"] = "FINDING CHANGED: investigate before any claim"
    return ch


def numbers_check(case: str, exp: dict, nums: dict, numeric_tol: float | None) -> dict:
    """Key numbers, two parts (P22-04, approved 2026-11-27): (i) each agrees with the closure report
    to the digits it prints; (ii) each agrees with its full-precision reference within numeric_tol
    (relative). With no approved tolerance, or a number without a reference, the check is
    UNRESOLVED (not PASS, P22-06A)."""
    rows = []
    for item in exp["numbers"]:
        live = nums[item["key"]]
        ref = item.get("reference")
        rows.append({"quantity": item["key"], "live": live, "report": item["report"], "expected": item["value"],
                     "difference": live - item["value"],
                     "consistent_with_printed_value": abs(live - item["value"]) <= item["printed"] / 2 + 1e-12,
                     "reference": ref,
                     "relative_to_reference": None if ref is None else abs(live - ref) / abs(ref)})
    if numeric_tol is None or any(r["reference"] is None for r in rows):
        st = UNRESOLVED
    else:
        st = passed(all(r["consistent_with_printed_value"] and r["relative_to_reference"] <= numeric_tol
                        for r in rows))
    return check(f"{case}-c", f"{case}: key numbers: (i) the closure report to its printed digits; "
                 "(ii) the full-precision reference (P22-04)", st, rows,
                 {"printed_digits": True, "reference_relative": numeric_tol} if numeric_tol is not None
                 else "UNRESOLVED (P22-04 tolerance not approved)", exp["source"])


def run_recovery(exe: Path, d: Path, name: str, args: list[str]) -> dict:
    cmd = d / f"{name}_commands.csv"
    r = run([exe, *args, "--commands", cmd])
    (d / f"{name}.json").write_text(r.stdout, encoding="utf-8")
    if not r.stdout.strip():
        raise RuntimeError(f"vtvl_orbit recover printed nothing (exit {r.returncode}): {r.stderr.strip()}")
    res = json.loads(r.stdout)["recovery"]
    res["exit_code"] = r.returncode
    return res


def d4_recovery(cfg: dict, build: Path, out: Path, ascent_result: dict, archive: Path | None) -> dict:
    c = cfg["d4_recovery"]
    exe = build / f"vtvl_orbit{EXE}"
    d = out / "d4_recovery"
    d.mkdir(parents=True)
    rec_cfg, dr_cfg = ROOT / c["recovery_config"], ROOT / c["downrange_config"]
    if rec_cfg.resolve() != rc.RECOVERY_FILE.resolve() or dr_cfg.resolve() != rc.DOWNRANGE_FILE.resolve():
        raise RuntimeError("demo.toml d4_recovery configuration paths differ from the recovery module's")
    # P22-07: the live D2 separation state (the same fields recovery.separation_state reads).
    t_sep = ascent_result["t_separation"]
    y_sep = np.array(ascent_result["y_booster_separation"][:7], float)
    (d / "separation.json").write_text(json.dumps({"t_separation": t_sep, "y_booster_separation": list(y_sep),
                                                   "from": "D2 live result"}, indent=1), encoding="utf-8")
    b1, s1, tol1 = rc.booster_from_files(), rc.site_from_file(), rc.tolerance_from_file()
    b2, base2, tol2 = rc.booster_from_files(dr_cfg), rc.site_from_file(dr_cfg), rc.tolerance_from_file(dr_cfg)
    natural = {("downrange", "burned_site"): 0}
    site_nat, _ = rc.cpp_site(exe, b2, base2, tol2, t_sep, y_sep, config=dr_cfg, overrides=natural)
    site_burn, _ = rc.cpp_site(exe, b2, base2, tol2, t_sep, y_sep, config=dr_cfg)
    cases = {
        "R1": (b1, rc.cpp_args(b1, s1, tol1, t_sep, y_sep), rc.RECOVERY_FILE),
        "R2": (b2, rc.cpp_args(b2, site_nat, tol2, t_sep, y_sep, config=dr_cfg, overrides=natural), dr_cfg),
        "R3": (b2, rc.cpp_args(b2, site_burn, tol2, t_sep, y_sep, config=dr_cfg), dr_cfg),
    }
    numeric_tol = c.get("numeric_relative")   # P22-04: absent until approved
    results, checks = {}, []
    for case, (b, args, config) in cases.items():
        exp = c[case]
        res = run_recovery(exe, d, case, args)
        results[case] = res
        ok_json = res.get("ok") is True and res["exit_code"] in (0, 1)
        checks.append(check(f"{case}-a", f"{case}: the program completes and prints its result",
                            passed(ok_json), {"ok": res.get("ok"), "exit": res["exit_code"]}, "ok, exit 0 or 1",
                            "vtvl_orbit recover"))
        if not ok_json:
            continue
        checks.append(classification_check(case, exp, res))
        checks.append(numbers_check(case, exp, recovery_numbers(case, res), numeric_tol))
        t, y = rc.replay(b, t_sep, y_sep, rc.read_commands(d / f"{case}_commands.csv"))
        dpos = float(np.linalg.norm(y[:3] - np.array(res["y_end"][:3])))
        dvel = float(np.linalg.norm(y[3:6] - np.array(res["y_end"][3:6])))
        checks.append(check(f"{case}-d", f"{case}: independent check (L3): the Python replay of the command record "
                            "ends where the C++ flight ends", passed(dpos < c["replay_position_m"]),
                            {"position_m": dpos, "velocity_mps_reported": dvel}, c["replay_position_m"],
                            "test_full_mission_return_is_reported_honestly"))
        with open(config, "rb") as fh:
            want_num = tomllib.load(fh)["numerics"]
        n = res.get("numerical", {})
        want_num = dict(want_num, integrator="DOP853", event_location_tolerance_s=c["event_location_tolerance_s"])
        num_ok = all(n.get(k) == v for k, v in want_num.items())
        checks.append(check(f"{case}-e", f"{case}: E4-A1-G1: the result carries its effective solver settings, "
                            "equal to the configuration", passed(num_ok), n, want_num, "E4-A1-G1"))
    if archive is None:
        checks.append(check("archive", "the archived outputs' SHA-256 (closure report section 8)", SKIPPED,
                            None, c["archive_sha256"], "--archive not given"))
    else:
        checks.append(archive_check(archive, c["archive_sha256"]))
    return {"checks": checks, "finding": c["finding"], "results": {k: {"outcome": v.get("outcome"),
                                                                        "reason": v.get("reason")}
                                                                    for k, v in results.items()}}


def archive_check(path: Path, want: str) -> dict:
    got = sha256(path)
    bad = []
    if got == want:
        with zipfile.ZipFile(path) as z:
            names = z.namelist()
            sums = next((n for n in names if n.endswith("SHA256SUMS")), None)
            prefix = sums[: -len("SHA256SUMS")] if sums else ""
            for line in (z.read(sums).decode().splitlines() if sums else []):
                h, name = line.split(maxsplit=1)
                member = prefix + name.removeprefix("./")
                if member not in names or hashlib.sha256(z.read(member)).hexdigest() != h:
                    bad.append(name)
            if not sums:
                bad.append("SHA256SUMS missing")
    return check("archive", "the archive's SHA-256 equals the closure report's, and every file in its SHA256SUMS "
                 "hashes correctly", passed(got == want and not bad), {"sha256": got, "bad_files": bad}, want,
                 "closure report section 8")


# --- D4 full studies (--full-studies; P22-08) --------------------------------------------------

def studies_checks(exp: dict, results: dict, numeric_tol: float | None) -> list[dict]:
    """The campaign summaries against the closure report: counts exactly; the printed peak-q range by
    the P22-04 two-part check. A campaign that reaches the gate is a changed finding."""
    out = []
    s = results.get("sensitivity_natural")
    if s is not None:
        e = exp["sensitivity_natural"]
        gates = sum(1 for r in s if r["outcome"] == "GATE_REACHED")
        aborts = sum(1 for r in s if r["outcome"].startswith("ABORT"))
        ok = len(s) == e["cases"] and gates == e["gate_reached"] and aborts == len(s)
        ch = check("S1", e["title"] + ": every case aborts, none reaches the gate", passed(ok),
                   {"cases": len(s), "gate_reached": gates, "aborts": aborts, "outcomes": [r["outcome"] for r in s]},
                   {"cases": e["cases"], "gate_reached": e["gate_reached"], "aborts": e["cases"]}, e["source"])
        if gates:
            ch["finding"] = "FINDING CHANGED: investigate before any claim"
        out.append(ch)
    for i, kind in enumerate(("natural", "burned")):
        key = f"dispersions_{kind}"
        if key not in results:
            continue
        e, sm = exp[key], results[key]
        counts = {k: sm[k] for k in ("cases", "gate_reached", "abort_in_zone", "flown_q_limit_exceeded")}
        want = {k: e[k] for k in counts}
        ch = check(f"S{2 + i}a", e["title"] + ": outcome counts equal the closure report's, exactly",
                   passed(counts == want and sm["gate_reached"] == 0), counts, want, e["source"])
        if sm["gate_reached"]:
            ch["finding"] = "FINDING CHANGED: investigate before any claim"
        out.append(ch)
        nums = {"flown_peak_q_min_kpa": sm["flown_peak_q_pa"]["min"] / 1e3,
                "flown_peak_q_max_kpa": sm["flown_peak_q_pa"]["max"] / 1e3}
        nc = numbers_check(f"S{2 + i}", e, nums, numeric_tol)
        nc["id"], nc["check"] = f"S{2 + i}b", e["title"] + ": flown peak q range: " + nc["check"].split(": ", 1)[1]
        out.append(nc)
    for i, kind in enumerate(("natural", "burned")):
        key = f"trade_{kind}"
        if key not in results:
            continue
        e, t = exp[key], results[key]
        flights = sum(len(r["points"]) for r in t["t1"])
        f1 = sum(1 for r in t["t1"] if r["required_kg"] is not None)
        f2 = sum(1 for r in t["t2"] if r["feasible"])
        ok = flights == e["grid_flights"] and f1 == e["feasible_t1"] and f2 == e["feasible_t2"]
        ch = check(f"S{4 + i}", e["title"] + ": no feasible point; grid size as recorded", passed(ok),
                   {"grid_flights": flights, "feasible_t1": f1, "feasible_t2": f2},
                   {k: e[k] for k in ("grid_flights", "feasible_t1", "feasible_t2")}, e["source"])
        if f1 or f2:
            ch["finding"] = "FINDING CHANGED: investigate before any claim"
        out.append(ch)
    return out


def d4_studies(cfg: dict, build: Path, out: Path, ascent_result: dict, jobs: int) -> dict:
    """Re-runs the closure report's campaigns with the existing scripts and functions, from the live
    D2 separation state: the P20 sensitivity cases (natural site), both 100-case dispersion campaigns
    and both P21 trade grids (`--site natural|burned`, P22-08)."""
    from concurrent.futures import ThreadPoolExecutor

    from vtvl import recovery_dispersions as rd
    from vtvl import recovery_sweeps as rs
    from vtvl import recovery_trade as rt
    exe = build / f"vtvl_orbit{EXE}"
    d = out / "d4_studies"
    d.mkdir(parents=True)
    sep = d / "separation.json"
    t_sep = ascent_result["t_separation"]
    y_sep = np.array(ascent_result["y_booster_separation"][:7], float)
    sep.write_text(json.dumps({"t_separation": t_sep, "y_booster_separation": list(y_sep), "from": "D2 live result"}),
                   encoding="utf-8")
    results, times = {}, {}
    t0 = time.perf_counter()
    site_nat, _ = rd.nominal_site(exe, t_sep, y_sep, "natural")
    with ThreadPoolExecutor(jobs) as pool:
        rows = list(pool.map(lambda c: rs.run_downrange(exe, t_sep, y_sep, site_nat, c), rs.downrange_cases()))
    (d / "sensitivity_natural.json").write_text(json.dumps(rows, indent=1, default=str), encoding="utf-8")
    results["sensitivity_natural"] = rows
    times["sensitivity_natural"] = time.perf_counter() - t0
    for kind in ("natural", "burned"):
        t0 = time.perf_counter()
        rd.main(["--out", str(d / f"dispersions_{kind}"), "--exe", str(exe), "--separation", str(sep),
                 "--jobs", str(jobs), "--site", kind])
        results[f"dispersions_{kind}"] = json.loads((d / f"dispersions_{kind}" / "dispersions.json").read_text())["summary"]
        times[f"dispersions_{kind}"] = time.perf_counter() - t0
    for kind in ("natural", "burned"):
        t0 = time.perf_counter()
        rt.main(["--out", str(d / f"trade_{kind}"), "--exe", str(exe), "--separation", str(sep),
                 "--jobs", str(jobs), "--site", kind])
        results[f"trade_{kind}"] = json.loads((d / f"trade_{kind}" / "trade.json").read_text())
        times[f"trade_{kind}"] = time.perf_counter() - t0
    checks = studies_checks(cfg["d4_studies"], results, cfg["d4_recovery"].get("numeric_relative"))
    return {"checks": checks, "runtimes_s": times}


# --- the report ------------------------------------------------------------------------------

CLAIMS = {
    "D1": ("The hop (VTVL-H1)", "Verified (Phases 1 to 10: L1, L2, L4, L6, SIL)",
           ["Flat Earth (D2, E1)", "Hypothetical vehicle", "Touchdown limits are the project's stated limits, "
            "not a physical certification"]),
    "D2": ("Ascent to orbit (3-DoF)", "Met (analysis): implemented, tested, verified, cross-checked; truth-fed "
           "guidance; hypothetical vehicle",
           ["3-DoF point mass", "Truth-fed guidance (FSW-10 not met, E6 note)", "Placeholder drag (S-07)",
            "UNRESOLVED engine and separation values (P18-04, P18-08)", "Vehicle sized by the Phase 17 tool"]),
    "D3": ("Orbit propagation (J2)", "Verified orbital module (Phase 12) applied to the D2 insertion state",
           ["Gravity level G1 (point-mass Earth + J2): no drag, Moon, Sun or higher harmonics",
            "Lifetime not predicted", "Tolerance and convergence bound integration error only; not evidence "
            "of physical accuracy"]),
    "D4S": ("The recovery studies (--full-studies)", "The closure report's campaigns reproduced: the same "
            "INFEASIBLE finding across the sensitivity cases, both 100-case dispersion campaigns and both trade grids",
            ["As D4", "100 cases are a study, not a statistical safety certification"]),
    "D4": ("The recovery finding", "INFEASIBLE FOR THE CURRENT VEHICLE CONFIGURATION AND ENTRY-BURN-ONLY GUIDANCE",
           ["3-DoF point mass; no grid fins or attitude dynamics", "Truth-fed guidance; P20-I6 (true atmosphere)",
            "No recovery convergence study (E4-A1-G3) and no event-location accuracy test (E4-A1-G2): deferred "
            "to Phase 25", "Scope: this vehicle and this guidance, not all architectures"]),
}


def provenance(build: Path, argv: list[str]) -> dict:
    cache = next((p / "CMakeCache.txt" for p in (build, build.parent) if (p / "CMakeCache.txt").is_file()), None)
    cmake = {}
    if cache:
        for line in cache.read_text(errors="replace").splitlines():
            for key in ("CMAKE_CXX_COMPILER", "CMAKE_BUILD_TYPE", "CMAKE_GENERATOR"):
                if line.startswith(key + ":"):
                    cmake[key] = line.split("=", 1)[1]
    import scipy
    programs = {n: sha256(build / f"{n}{EXE}") for n in ("vtvl_sim", "vtvl_fsw", "vtvl_orbit")}
    inputs = {}
    cfg = load_demo()
    for rel in (cfg["d1_hop"]["scenario"], cfg["d2_ascent"]["scenario"], cfg["d2_ascent"]["vehicle"],
                cfg["d4_recovery"]["recovery_config"], cfg["d4_recovery"]["downrange_config"], "config/demo/demo.toml"):
        inputs[rel] = sha256(ROOT / rel)
    return {"date": datetime.now(timezone.utc).isoformat(timespec="seconds"), "platform": platform.platform(),
            "cmake": cmake, "python": sys.version.split()[0], "numpy": np.__version__, "scipy": scipy.__version__,
            "programs_sha256": programs, "inputs_sha256": inputs, "command": " ".join(argv)}


def write_report(out: Path, report: dict) -> None:
    (out / "demo_report.json").write_text(json.dumps(report, indent=1, default=str), encoding="utf-8")
    L = ["# VTVL Phase 22 demonstration report", "",
         f"Overall: **{report['overall']}** (exit code {report['exit_code']}). {report['date']}, {report['provenance']['platform']}.",
         "", "All vehicles are hypothetical; all results are properties of the model, not of a real vehicle.", ""]
    for cid, comp in report["components"].items():
        title, claim, lims = CLAIMS[cid]
        L += [f"## {cid}: {title}: {comp['status']}", "", f"Claim: {claim}.", ""]
        if cid == "D4":
            L += [f"**Finding: {comp.get('finding', CLAIMS['D4'][1])}**", ""]
        if comp.get("reason"):
            L += [f"Not run: {comp['reason']}", ""]
        L += ["| Check | Status | Measured | Criterion | Source |", "| --- | --- | --- | --- | --- |"]
        for ch in comp.get("checks", []):
            meas = json.dumps(ch["measured"], default=str)
            if len(meas) > 300:
                meas = meas[:300] + " ..."
            extra = f" **{ch['finding']}**" if ch.get("finding") else ""
            L.append(f"| {ch['id']}: {ch['check']}{extra} | {ch['status']} | `{meas}` | "
                     f"`{json.dumps(ch['limit'], default=str)}` | {ch['source']} |")
        if comp.get("note"):
            L += ["", comp["note"]]
        L += ["", "Limitations: " + "; ".join(lims) + ".", ""]
    p = report["provenance"]
    L += ["## Provenance", "", f"- Command: `{p['command']}`", f"- Build: {p['cmake']}",
          f"- Python {p['python']}, NumPy {p['numpy']}, SciPy {p['scipy']}",
          "- Programs: " + ", ".join(f"{k} `{v[:16]}`" for k, v in p["programs_sha256"].items()),
          "- Inputs: " + ", ".join(f"{k} `{v[:16]}`" for k, v in p["inputs_sha256"].items()), "", CLOSING, ""]
    (out / "DEMO_REPORT.md").write_text("\n".join(L), encoding="utf-8")


# --- main ------------------------------------------------------------------------------------

def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    ap = argparse.ArgumentParser(prog="python -m vtvl.demo", description=__doc__.split("\n\n")[0])
    ap.add_argument("--build-dir", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--archive", type=Path, default=None)
    ap.add_argument("--full-studies", action="store_true",
                    help="also re-run the closure report's campaigns (several hundred flights; long)")
    ap.add_argument("--jobs", type=int, default=2, help="parallel flights for --full-studies")
    try:
        a = ap.parse_args(argv)
    except SystemExit:
        return 2
    build = a.build_dir.resolve()
    missing = [n for n in ("vtvl_sim", "vtvl_fsw", "vtvl_orbit") if not (build / f"{n}{EXE}").is_file()]
    if missing:
        print(f"vtvl.demo: missing program(s) in {build}: {', '.join(missing)}", file=sys.stderr)
        return 2
    if a.jobs < 1:
        print("vtvl.demo: --jobs must be at least 1", file=sys.stderr)
        return 2
    if a.archive is not None and not a.archive.is_file():
        print(f"vtvl.demo: archive not found: {a.archive}", file=sys.stderr)
        return 2
    out = a.out.resolve()
    if out.exists() and (not out.is_dir() or any(out.iterdir())):
        print(f"vtvl.demo: {out} exists and is not empty; a demonstration never overwrites an earlier one",
              file=sys.stderr)
        return 2
    out.mkdir(parents=True, exist_ok=True)
    cfg = load_demo()
    comps: dict[str, dict] = {}

    def attempt(cid, fn, *args):
        t0 = time.perf_counter()
        try:
            r = fn(*args)
            r["status"] = component_status(r["checks"])
        except Exception as e:   # reported, never hidden
            r = {"status": FAIL, "checks": [check("error", "component ran to completion", FAIL, repr(e))]}
        r["runtime_s"] = time.perf_counter() - t0
        comps[cid] = r
        print(f"{cid} {CLAIMS[cid][0]}: {r['status']} ({r['runtime_s']:.1f} s)", flush=True)
        return r

    attempt("D1", d1_hop, cfg, build, out)
    d2 = attempt("D2", d2_ascent, cfg, build, out)
    if d2["status"] == PASS:
        attempt("D3", d3_orbit, cfg, build, out, d2["result"])
        attempt("D4", d4_recovery, cfg, build, out, d2["result"], a.archive)
        if a.full_studies:
            attempt("D4S", d4_studies, cfg, build, out, d2["result"], max(1, a.jobs))
    else:
        for cid in ("D3", "D4") + (("D4S",) if a.full_studies else ()):
            comps[cid] = {"status": NOT_RUN, "checks": [], "reason": "D2 did not PASS, so there is no live initial state"}
            print(f"{cid} {CLAIMS[cid][0]}: NOT RUN (D2 did not PASS)", flush=True)
    comps["D4"].setdefault("finding", cfg["d4_recovery"]["finding"])
    for c in comps.values():
        c.pop("result", None)
    overall = PASS if all(c["status"] == PASS for c in comps.values()) else "NOT PASS"
    code = 0 if overall == PASS else 1
    report = {"overall": overall, "exit_code": code, "date": datetime.now(timezone.utc).isoformat(timespec="seconds"),
              "components": comps, "provenance": provenance(build, ["python", "-m", "vtvl.demo", *argv]),
              "closing": CLOSING}
    write_report(out, report)
    skipped = [f"{cid}/{ch['id']}" for cid, c in comps.items() for ch in c.get("checks", []) if ch["status"] == SKIPPED]
    unresolved = [f"{cid}/{ch['id']}" for cid, c in comps.items() for ch in c.get("checks", []) if ch["status"] == UNRESOLVED]
    print(f"Finding (D4): {cfg['d4_recovery']['finding']}")
    if unresolved:
        print("UNRESOLVED (not PASS): " + ", ".join(unresolved))
    if skipped:
        print("SKIPPED: " + ", ".join(skipped))
    print(f"Overall: {overall} (exit {code}). Report: {out / 'DEMO_REPORT.md'}")
    print(CLOSING)
    return code


if __name__ == "__main__":
    raise SystemExit(main())

"""DC-4c: the propellant transfer and the refuelling campaign (docs/specs/DC4_ORBITAL_REFUELLING.md, DC4-05, DC4-06;
amendments DC4-01-A1, DC4-06-A2, and the owner's answers of 2026-12-02: DC4-06-A3, DC4-06-A4, DC4-05-A1).
ANALYSIS, HYPOTHETICAL VEHICLES (E3): every value is an UNRESOLVED placeholder.

  1. The TLI is kept at DC-6a's design for the 0 deg tower (2027-01-28 16:11:52 UTC; DC4-06-A4): the spacecraft
     launches earlier, on revolution k of DC-5a's launch-time search (node b) that puts its TLI nearest that time.
     The site-targeted return is designed again from that TLI state (`freereturn --site 28.5 0 3000`).
  2. The fill target (DC4-06-A3): the mass before TLI at which the error-free finite TLI burn (`tliburn --site`)
     ends 20 t heavier than the same burn from the unrefuelled insertion mass, so the return reaches the entry
     interface with 20 t more than DC-6 had (the propellant study's +20 t case).
  3. One tanker (the same vehicle with the 100 t payload tank, DC4-03) launches the next day; its rendezvous is
     DC-4b's (`vtvl_orbit rendezvous`, the launch time solved as DC-4b). Docking starts the transfer at once.
  4. The ledger (`vtvl_orbit refuel`): boil-off on both vehicles from their insertions, the rendezvous burns, the
     transfer at 50 kg/s with 1 % loss, filled to the target (only what is needed, DC4-06-A3), then boil-off to TLI.
     Checked against the independent reference (refuel_ref).
  5. The launch day is the latest one on which the transfer ends before the TLI (least boil-off); earlier days are
     tried in turn. N = 1 when that works; if no single tanker can fill the target, N is reported as larger.
  6. The handover to DC-6e: the error-free return flown at the target mass (DC-5c's run 0 machinery) to the entry
     interface, against the same return at the unrefuelled mass.

    python -m vtvl.dc4c_campaign --exe PATH --sweep FILE --out DIR [--lon DEG]

`--lon` (DC-6e, 2026-12-02: answer "All three, DC-4c per longitude"): plan for another of DC-6a's tower longitudes
(330 and 225 deg); the output is then dc4c_campaign_LON.json.

Writes DIR/dc4c_campaign.json, or DIR/dc4c_campaign_LON.json for another longitude (generated: outside the repository).
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
from pathlib import Path

from vtvl import ascent as A
from vtvl import dc4_budget as b4
from vtvl import dc4b_rendezvous as r4
from vtvl import dc5a_timing as t5
from vtvl import dc5b_burn as b5
from vtvl import dc5c_campaign as c5
from vtvl import dc6a_campaign as a6
from vtvl import dc6a_sweep as sw
from vtvl import refuel_ref as ref

LON = 0.0                       # the baseline tower (DC-6's 0 deg campaign)
FINAL_APPROACH = (20.0, 0.05, 10.0)   # docs/specs/DC4B_FINAL_APPROACH.md FA-05 (adopted 2026-12-04; UNRESOLVED): standoff m,
                                      # speed m/s, pulse s; None reproduces DC-4c as first run
TARGETED_RAISE = True           # docs/specs/DC4B_TARGETED_RAISE.md TR-04 (adopted 2026-12-04); False: DC-4b's raise
G3_RENDEZVOUS = True            # docs/specs/DC4B_G3_RENDEZVOUS.md G3R-03 (adopted 2026-12-04); False: J2 (DC4-04)
SEPARATION = (0.20, 600.0, 100.0, 1000.0, 10.0)   # docs/specs/DC4_REFUELLING_LEFTOVERS.md SEP-01-A1/02 (UNRESOLVED): push m/s
                                # (tanker along SEPARATION_SIGN x V-bar), check from s, minimum m after it, minimum m at TLI, sample s;
                                # with MOM-01 adopted for DC-4c (SEP-03). None reproduces DC-4c without them.
# SEP-01-A2 (2026-12-05; answer "Push forward + fix the solver (Recommended)"): the tanker is pushed along +V-bar
# (forward). The backward push of SEP-01-A1 (-1) sent it below and ahead, into the TLI burn's path: 461 m at 225 deg.
SEPARATION_SIGN = 1.0
EXTRA_AT_ENTRY_KG = 20_000.0
# docs/specs/DC4_DRAG_AND_TLI_SEPARATION.md DRAG-04/05 (a SENSITIVITY; None: no drag, the official DC-4c): the
# exponential thermosphere (RHO_REF, H_REF, SCALE, CD, AREA) on every craft, each with its own mass over Cd A; the
# docked pair over Cd 2A. Set by `python -m vtvl.dc4_drag_sensitivity`.
DRAG = None


def _drag(mass: float, area_factor: float = 1.0):
    """The propagator's drag for a craft of this mass (DRAG-05), or None without DRAG."""
    return None if DRAG is None else (*DRAG[:3], mass / (DRAG[3] * DRAG[4] * area_factor))    # DC4-01-A1 / DC4-06-A3 (UNRESOLVED)
RATE_KG_S, LOSS, BOILOFF = 50.0, 0.01, 0.001   # DC4-05, DC4-06 (UNRESOLVED)
TANKER_DRY_KG = b5.DRY_KG + b4.TANK_FRACTION * b4.TANKER_PAYLOAD_TANK   # the vehicle plus the payload tank's structure
DAYS_BEFORE = (1, 2, 3, 4, 5, 6, 7)   # spacecraft launch days before the TLI day, latest first
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLES (E3): DC-4c refuelling campaign; one tanker, DC-4b's rendezvous (G3 by G3R-03, final approach, targeted raise, "
         "impulsive, point masses), transfer as mass at 50 kg/s with 1 % loss, boil-off 0.1 %/day on both vehicles, masses only (no "
         "centre of mass, DC4-05-A1); filled to the +20 t-at-entry target (DC4-06-A3) with the TLI kept at DC-6a's design "
         "(DC4-06-A4); docking and separation as momentum-conserving point-mass impulses (MOM-01, SEP-01-A1); settling and "
         "fluid behaviour not modelled; every value UNRESOLVED")


def _period(ins: dict) -> float:
    a = math.sqrt(sum(x * x for x in ins["r"]))
    return 2.0 * math.pi * math.sqrt(a**3 / 3.986004418e14)


def launch_near(exe: Path, ins: dict, day: dt.date, tli_ref: dt.datetime) -> dict:
    """DC-5a's launch-time search on `day` (node b), on the revolution whose TLI is nearest tli_ref."""
    P = _period(ins)
    k = max(1, round((tli_ref - dt.datetime.combine(day, dt.time(21))).total_seconds() / P))
    seen = {}
    for _ in range(6):
        L = t5.launch_for(exe, ins, k, day, sw.NODE_B, tli_ref)
        seen[k] = L
        dk = round((tli_ref - L["tli"]["epoch"]).total_seconds() / P)
        if dk == 0 or k + dk in seen:
            break
        k += dk
    k, L = min(seen.items(), key=lambda kv: abs((tli_ref - kv[1]["tli"]["epoch"]).total_seconds()))
    return {"k": k, **L}


def tli_end_mass(exe: Path, row: dict, m0: float) -> float:
    d5b, _ = a6.nominal_for(exe, row, m0)
    f = d5b["cpp"]["finite"]
    if not (f["converged"] and f.get("accepted")):
        raise RuntimeError(f"the finite TLI at {m0:.1f} kg did not converge: {f['message']}")
    return f["burn"]["m_end"]


def fill_target(exe: Path, row: dict, m_ins: float) -> dict:
    """The mass before TLI whose finite burn ends EXTRA_AT_ENTRY_KG heavier than the burn from m_ins (secant)."""
    base = tli_end_mass(exe, row, m_ins)
    want = base + EXTRA_AT_ENTRY_KG
    x0, x1 = m_ins, m_ins + EXTRA_AT_ENTRY_KG * math.exp(3170.0 / (9.80665 * 375.0))   # first guess: the rocket equation
    f0, f1 = base - want, tli_end_mass(exe, row, x1) - want
    hist = [f0, f1]
    for _ in range(30):
        if abs(f1) < 1e-3:
            break
        x0, x1, f0 = x1, x1 - f1 * (x1 - x0) / (f1 - f0), f1
        f1 = tli_end_mass(exe, row, x1) - want
        hist.append(f1)
    if abs(f1) >= 1e-3:
        raise RuntimeError(f"the fill target did not converge: {hist}")
    return {"m_before_tli_kg": x1, "propellant_before_tli_kg": x1 - b5.DRY_KG, "tli_end_base_kg": base,
            "tli_end_target_kg": want, "secant_residuals_kg": hist}


def ledger_args(sc_ins: dict, t_tli: float, target: float, capacity: float, tk: dict | None) -> list[str]:
    a = ["refuel", "--receiver", repr(b5.DRY_KG), repr(b5.RESERVE_KG), repr(sc_ins["mass_kg"] - b5.DRY_KG), "--tli", repr(t_tli),
         "--target", repr(target), "--capacity", repr(capacity), "--rate", repr(RATE_KG_S), "--loss", repr(LOSS),
         "--boiloff", repr(BOILOFF)]
    if tk is not None:
        a += ["--tanker", repr(tk["t_insert"]), repr(tk["dry"]), repr(tk["reserve"]), repr(tk["propellant"]), repr(tk["t_contact"])]
        for t, dv in tk["burns"]:
            a += ["--burn", repr(t), repr(dv)]
    return a


def run_ledger(exe: Path, args: list[str]) -> dict:
    import subprocess
    p = subprocess.run([str(exe), *args], capture_output=True, text=True)
    try:
        return json.loads(p.stdout)
    except json.JSONDecodeError:
        raise RuntimeError(f"refuel: {(p.stdout + p.stderr)[:300]}")


def _add(a, b, k=1.0):
    return [x + k * y for x, y in zip(a, b)]


def _unit(a):
    n = math.sqrt(sum(x * x for x in a))
    return [x / n for x in a]


def momentum_and_separation(exe: Path, sc_epoch: dt.datetime, r0, v0, o: dict, tk: dict, led: dict,
                            t_tli: float) -> dict:
    """MOM-01 and SEP-01/02 (docs/specs/DC4_REFUELLING_LEFTOVERS.md). Times from the spacecraft's insertion.
    MOM-01: at contact the two join, momentum conserved, at the spacecraft's position (point masses); the pair coasts
    (G3) through the transfer. SEP-01: at the transfer's end the tanker is pushed SEPARATION[0] m/s relative, straight
    backward along the pair's track (-V-bar), momentum conserved. SEP-02: their distance sampled every SEPARATION[4] s
    from separation to the TLI's ignition. The spacecraft's TLI state then includes both impulses (SEP-03); it is
    compared with its plain G3 coast (SEP-04)."""
    push, t_check, d_min, d_tli, step = SEPARATION
    e0 = t5.tdb_s(sc_epoch)
    T = led["tankers"][0]
    tc, te = tk["t_contact"], T["t_end"]
    m_sc = b5.DRY_KG + T["receiver_before"]                 # at contact (the ledger's masses)
    m_tk = TANKER_DRY_KG + T["propellant_contact"]
    rs, vs = o["target_end"]["r"], o["target_end"]["v"]    # the rendezvous's spacecraft at contact (G3, G3R-03)
    vt = o["tanker_end"]["v"]
    vc = [(m_sc * a + m_tk * b) / (m_sc + m_tk) for a, b in zip(vs, vt)]
    p_before = [m_sc * a + m_tk * b for a, b in zip(vs, vt)]
    p_after = [(m_sc + m_tk) * x for x in vc]
    mom = {"m_spacecraft_kg": m_sc, "m_tanker_kg": m_tk, "relative_speed": math.dist(vs, vt),
           "spacecraft_dv": [a - b for a, b in zip(vc, vs)], "spacecraft_dv_mag": math.dist(vc, vs),
           "momentum_rel_error": math.dist(p_before, p_after) / math.sqrt(sum(x * x for x in p_before))}
    # the pair from contact to the transfer's end (the masses move between them; no external impulse)
    pe = t5.propagate_g3(exe, rs, vc, e0 + tc, [te - tc], _drag(m_sc + m_tk, 2.0))[0]
    m_sc2 = b5.DRY_KG + T["receiver_after"]
    m_tk2 = TANKER_DRY_KG + T["propellant_end"]
    along = _unit(t5.cross(t5.cross(pe["r"], pe["v"]), pe["r"]))   # the LVLH along-track axis (V-bar)
    dv_tk = [SEPARATION_SIGN * push * m_sc2 / (m_sc2 + m_tk2) * x for x in along]
    dv_sc = [-SEPARATION_SIGN * push * m_tk2 / (m_sc2 + m_tk2) * x for x in along]
    n = int((t_tli - te) // step)
    ts = [k * step for k in range(1, n + 1)] + [t_tli - te]
    sc = t5.propagate_g3(exe, pe["r"], _add(pe["v"], dv_sc), e0 + te, ts, _drag(m_sc2))
    tkr = t5.propagate_g3(exe, pe["r"], _add(pe["v"], dv_tk), e0 + te, ts, _drag(m_tk2))
    d = [math.dist(a["r"], b["r"]) for a, b in zip(sc, tkr)]
    after = [x for t, x in zip(ts, d) if t >= t_check]
    # the drift's direction, early (HCW: a -V-bar push puts the tanker below and then ahead)
    k1 = min(range(len(ts)), key=lambda k: abs(ts[k] - 3600.0))
    rel = [a - b for a, b in zip(tkr[k1]["r"], sc[k1]["r"])]
    rr = _unit(sc[k1]["r"])
    vv = _unit(t5.cross(t5.cross(sc[k1]["r"], sc[k1]["v"]), sc[k1]["r"]))
    sep = {"t_s": te, "push": push, "m_spacecraft_kg": m_sc2, "m_tanker_kg": m_tk2, "spacecraft_dv": dv_sc,
           "tanker_dv": dv_tk, "momentum_rel_error": math.dist([m_sc2 * a + m_tk2 * b for a, b in zip(dv_sc, dv_tk)],
                                                              [0.0, 0.0, 0.0]) / (push * m_sc2 * m_tk2 / (m_sc2 + m_tk2)),
           "samples": len(d), "min_after_check_m": min(after) if after else None, "at_tli_m": d[-1],
           "tanker_lvlh_after_1h_m": {"radial": sum(a * b for a, b in zip(rel, rr)),
                                      "along": sum(a * b for a, b in zip(rel, vv))},
           "ok_after_check": bool(after) and min(after) >= d_min, "ok_at_tli": d[-1] >= d_tli,
           "tanker_after": {"r": pe["r"], "v": _add(pe["v"], dv_tk)}}
    sep["ok"] = sep["ok_after_check"] and sep["ok_at_tli"]
    plain = t5.propagate_g3(exe, r0, v0, e0, [t_tli], _drag(m_sc))[0]
    tli = sc[-1]
    return {"momentum": mom, "separation": sep, "tli_state": {"r": tli["r"], "v": tli["v"]},
            "tli_state_plain": {"r": plain["r"], "v": plain["v"]},
            "tli_change_m": math.dist(tli["r"], plain["r"]), "tli_change_mps": math.dist(tli["v"], plain["v"])}


def separation_during_tli(exe: Path, sc_epoch: dt.datetime, ms: dict, row: dict, m0: float, t_tli: float) -> dict:
    """SEP-05 (docs/specs/DC4_DRAG_AND_TLI_SEPARATION.md): the distance from the tanker during the finite TLI burn.
    The burn as the return flies it (DC-5b's design from this TLI state and mass, flown with `--fly-trace`), the
    tanker's coast from the separation sampled at the same times (with DRAG when set)."""
    import csv
    import tempfile
    d5b, _ = a6.nominal_for(exe, row, m0)
    nom = c5.nominal(d5b)
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "burn.csv"
        f = c5.fly_tli(exe, nom["epoch"], d5b["tli_state"]["r"], d5b["tli_state"]["v"], nom["m0"], nom["w"], path)
        rows = [{k: float(x) for k, x in r.items()} for r in csv.DictReader(open(path, newline=""))]
    e0 = t5.tdb_s(sc_epoch)
    te = ms["separation"]["t_s"]
    t_ign = t_tli + f["t_ignition"]                      # from the spacecraft's insertion
    ta = ms["separation"]["tanker_after"]
    m_tk2 = ms["separation"]["m_tanker_kg"]
    tk = t5.propagate_g3(exe, ta["r"], ta["v"], e0 + te, [t_ign + r["t_s"] - te for r in rows], _drag(m_tk2))
    dist = [math.dist([r["x_m"], r["y_m"], r["z_m"]], s["r"]) for r, s in zip(rows, tk)]
    end_check = math.dist([rows[-1]["x_m"], rows[-1]["y_m"], rows[-1]["z_m"]], f["end"]["r"])
    return {"samples": len(rows), "burn_s": rows[-1]["t_s"], "min_m": min(dist), "at_ignition_m": dist[0], "at_cutoff_m": dist[-1],
            "trace_end_vs_burn_end_m": end_check, "ok": min(dist) >= SEPARATION[3]}


def plan_day(exe: Path, sc_ins: dict, tk_ins: dict, row0: dict, tli_ref: dt.datetime, day: dt.date, capacity: float,
             lon: float = LON) -> dict:
    L = launch_near(exe, sc_ins, day, tli_ref)
    tli = L["tli"]
    row = {"lon": lon, "chosen": {"tli_epoch": tli["epoch"].isoformat()}, "tli_state": {"r": tli["r"], "v": tli["v"]}}
    design = sw.targeted(exe, {**row["chosen"], "day": day.isoformat(), "rev": L["k"], "launch_utc": L["launch"].isoformat(),
                               "r": tli["r"], "v": tli["v"]}, lon)
    out = {"day": day.isoformat(), "rev": L["k"], "launch_utc": L["launch"].isoformat(), "tli_epoch": tli["epoch"].isoformat(),
           "tli_shift_s": (tli["epoch"] - tli_ref).total_seconds(), "design": design, "row": row}
    if not design["ok"]:
        out["why"] = "the site-targeted return did not converge from this TLI state"
        return out
    fill = fill_target(exe, row, sc_ins["mass_kg"])
    out["fill"] = fill
    target = fill["propellant_before_tli_kg"]
    sc_epoch = L["launch"] + dt.timedelta(seconds=sc_ins["t_cut"])
    t_tli = (tli["epoch"] - sc_epoch).total_seconds()
    rv = r4.tanker_day(exe, sc_ins, L["launch"], tk_ins, day + dt.timedelta(days=1), FINAL_APPROACH, TARGETED_RAISE,
                       G3_RENDEZVOUS, DRAG, per_craft=DRAG is not None)
    o = rv["rendezvous"]
    tk_epoch = dt.datetime.fromisoformat(rv["tanker_insertion_utc"])
    t_ins = (tk_epoch - sc_epoch).total_seconds()
    tk = {"t_insert": t_ins, "dry": TANKER_DRY_KG, "reserve": b5.RESERVE_KG, "propellant": tk_ins["mass_kg"] - TANKER_DRY_KG,
          "t_contact": t_ins + o["t_contact"],
          "burns": [(t_ins + b["t"], math.sqrt(sum(x * x for x in b["dv"]))) for b in sorted(o["burns"], key=lambda b: b["t"])]}
    out.update({"rendezvous": rv, "tanker": tk, "t_tli_s": t_tli, "sc_insertion_utc": sc_epoch.isoformat()})
    led = run_ledger(exe, ledger_args(sc_ins, t_tli, target, capacity, tk))
    out["ledger"] = led
    out["ledger_ref"] = ref.ledger({"dry": b5.DRY_KG, "reserve": b5.RESERVE_KG, "propellant": sc_ins["mass_kg"] - b5.DRY_KG},
                                   t_tli, target, [tk], RATE_KG_S, LOSS, BOILOFF)
    # one tanker's most: filled until the tanker reaches its reserve (a target it cannot meet)
    out["one_tanker_most"] = run_ledger(exe, ledger_args(sc_ins, t_tli, capacity, 0.0, tk))
    out["no_tanker"] = run_ledger(exe, ledger_args(sc_ins, t_tli, target, capacity, None))
    # the spacecraft's own coast to the TLI is G3 (DC-5a). With G3_RENDEZVOUS (G3R-03) the distance is between the
    # rendezvous's spacecraft at contact and the G3 coast's (about zero); without it, the J2 spacecraft's (DC4-04).
    r0, v0 = t5.rot_z(t5.era_rad(L["launch"]), sc_ins["r"]), t5.rot_z(t5.era_rad(L["launch"]), sc_ins["v"])
    tc = tk["t_contact"]
    rg = t5.propagate_g3(exe, r0, v0, t5.tdb_s(sc_epoch), [float(tc)], _drag(sc_ins["mass_kg"]))[0]["r"]
    if G3_RENDEZVOUS:
        out["rendezvous_vs_g3_at_contact_m"] = math.dist(o["target_end"]["r"], rg)
    rj, _ = r4.propagate_j2(exe, r0, v0, tc)
    out["j2_vs_g3_at_contact_m"] = math.dist(rj, rg)
    out["transfer_ends_before_tli_s"] = t_tli - led["tankers"][0]["t_end"] if led["tankers"] else None
    out["feasible"] = bool(led["ok"])
    if SEPARATION is not None and led["ok"]:
        # SEP-03: the TLI state includes the docking's and the separation's impulses; the return is designed again
        # from it at the same TLI epoch, the fill target and the ledger with it. The separation's time (the transfer's
        # end) moves with the fill; repeated until it moves by less than 1 s.
        out["without_separation"] = {"design": design, "row": row, "fill": fill, "ledger": led}
        hist = []
        for _ in range(4):
            ms = momentum_and_separation(exe, sc_epoch, r0, v0, o, tk, led, t_tli)
            row = {"lon": lon, "chosen": {"tli_epoch": tli["epoch"].isoformat()}, "tli_state": ms["tli_state"]}
            design = sw.targeted(exe, {**row["chosen"], "day": day.isoformat(), "rev": L["k"],
                                       "launch_utc": L["launch"].isoformat(), **ms["tli_state"]}, lon)
            if not design["ok"]:
                out.update({"feasible": False, "separation": ms, "why": "the site-targeted return did not converge "
                            "from the separated TLI state"})
                return out
            fill = fill_target(exe, row, sc_ins["mass_kg"])
            target = fill["propellant_before_tli_kg"]
            t_end0 = led["tankers"][0]["t_end"]
            led = run_ledger(exe, ledger_args(sc_ins, t_tli, target, capacity, tk))
            hist.append(led["tankers"][0]["t_end"] - t_end0 if led["tankers"] else None)
            if not led["ok"] or abs(hist[-1]) < 1.0:
                break
        else:
            raise RuntimeError(f"the separation time did not settle: {hist}")
        # ms (and so the design) used the previous ledger's transfer end: hist[-1] (< 1 s) is that difference
        out.update({"separation": ms, "separation_time_changes_s": hist, "design": design, "row": row, "fill": fill,
                    "ledger": led,
                    "ledger_ref": ref.ledger({"dry": b5.DRY_KG, "reserve": b5.RESERVE_KG,
                                              "propellant": sc_ins["mass_kg"] - b5.DRY_KG}, t_tli, target, [tk], RATE_KG_S,
                                             LOSS, BOILOFF),
                    "no_tanker": run_ledger(exe, ledger_args(sc_ins, t_tli, target, capacity, None)),
                    "transfer_ends_before_tli_s": t_tli - led["tankers"][0]["t_end"] if led["tankers"] else None,
                    "feasible": bool(led["ok"]) and ms["separation"]["ok"]})
        out["separation_during_tli"] = separation_during_tli(exe, sc_epoch, ms, row, fill["m_before_tli_kg"], t_tli)
        if not ms["separation"]["ok"]:
            out["why"] = "SEP-02: the separation's distance check failed"
        elif not out["separation_during_tli"]["ok"]:
            out["feasible"] = False
            out["why"] = "SEP-05: the tanker within 1 km during the TLI burn"
    return out


def handover(exe: Path, row: dict, m0: float) -> dict:
    """DC-5c's error-free run (run 0) of this return at mass m0, to the entry interface (as DC-6a's campaign)."""
    d5b, site = a6.nominal_for(exe, row, m0)
    nom = c5.nominal(d5b, exe)
    r = c5.one_run(exe, 0, nom, d5b["tli_state"], c5.SEED, site, 0, True)
    keep = ("failed", "mcc_total", "mass_at_entry_kg", "propellant_at_entry_kg", "perilune_altitude_m", "entry_reached",
            "entry_fpa_deg", "entry_speed", "entry_state", "entry_tdb_s", "site_along_m", "site_cross_m")
    return {k: r.get(k) for k in keep} | {"m0_kg": m0, "tli_dv_executed": r["tli_dv_executed"]}


def campaign(exe: Path, sweep: dict, lon: float = LON) -> dict:
    """DC-4c for one tower longitude: the latest feasible day (DAYS_BEFORE), its plan and the hand-overs (main's output)."""
    row0 = next(r for r in sweep["rows"] if r["lon"] == lon)
    tli_ref = dt.datetime.fromisoformat(row0["chosen"]["tli_epoch"])
    sc_ins = t5.insertion(exe)
    tk_ins = r4.insertion(exe, r4.TANKER_PAYLOAD)
    capacity = A.vehicle_from_file().ship.propellant
    tried = []
    chosen = None
    for n in DAYS_BEFORE:
        d = plan_day(exe, sc_ins, tk_ins, row0, tli_ref, tli_ref.date() - dt.timedelta(days=n), capacity, lon)
        tried.append(d)
        if d.get("feasible"):
            chosen = d
            break
    out = {"label": LABEL, "lon": lon, "tli_reference_utc": tli_ref.isoformat(), "spacecraft_insertion": sc_ins, "tanker_insertion": tk_ins,
           "capacity_kg": capacity, "settings": {"rate_kg_s": RATE_KG_S, "loss": LOSS, "boiloff_per_day": BOILOFF,
                                                  "extra_at_entry_kg": EXTRA_AT_ENTRY_KG, "tanker_dry_kg": TANKER_DRY_KG,
                                                  "separation": SEPARATION},
           "tried": tried, "chosen_day": chosen["day"] if chosen else None, "tankers_needed": 1 if chosen else None}
    if chosen:
        out["handover_refuelled"] = handover(exe, chosen["row"], chosen["fill"]["m_before_tli_kg"])
        out["handover_unrefuelled"] = handover(exe, chosen["row"], sc_ins["mass_kg"])
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--sweep", type=Path, required=True, help="DC-6a sweep (dc6a_sweep.json): the TLI to keep")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--lon", type=float, default=LON, help="the tower longitude (one of DC-6a's sweep rows)")
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    out = campaign(a.exe, json.loads(a.sweep.read_text()), a.lon)
    name = "dc4c_campaign.json" if a.lon == LON else f"dc4c_campaign_{a.lon:g}.json"
    (a.out / name).write_text(json.dumps(out, indent=1, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

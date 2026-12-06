"""DC-2: the booster landing-engine trade (docs/specs/DC2_LANDING_ENGINE_TRADE.md, approved 2026-11-29).
ANALYSIS, HYPOTHETICAL VEHICLES (E3); the engine count (nine identical engines, DC2-01) and every engine value
studied are UNRESOLVED placeholders.

The RB-c guided 6-DoF return (rb_guided_study.run_case, unchanged method) is flown with only the landing-engine
values changed: N = 1, 2, 3 of nine engines (landing fraction N/9) x minimum throttle 0.40, 0.30, 0.20, for the
four RB-c designs at both sites. The current values (fraction 0.10, minimum 0.40) are flown once per design and
site as the reference. The minimum throttle is global in the model, so it applies to every burn (identical engines).

    python -m vtvl.dc2_engine_trade --exe PATH --out DIR [--jobs N] [--candidates DIR ...] [--sites ...]

Each case is written to DIR/cases/<design>__<site>__<case>.json as it finishes (a rerun skips finished cases),
then DIR/dc2_engine_trade.json and DIR/dc2_engine_trade.md (generated: archive outside the repository).
"""
from __future__ import annotations

import argparse
import json
import math
import os
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

from vtvl import recovery as rc
from vtvl import rb_guided_study as G
from vtvl.resize_restage import booster_for

ENGINES = 9                                    # DC2-01: new placeholder (UNRESOLVED)
ENGINE_COUNTS = (1, 2, 3)                      # DC2-02
THROTTLE_MINS = (0.40, 0.30, 0.20)             # S-08, DC1-D1, below both
REFERENCE = {"case": "reference", "engines": None, "landing_fraction": 0.10, "throttle_min": 0.40}
LABEL = ("ANALYSIS, HYPOTHETICAL VEHICLES (E3): DC-2 landing-engine trade on the RB-c guided 6-DoF return; nine "
         "identical engines and every engine value are UNRESOLVED placeholders; H2 (60 kPa) and every approved limit "
         "unchanged; reaching the approach gate is not capture")


def landing_fraction(n: int, engines: int = ENGINES) -> float:
    """Fraction of the liftoff-rated thrust on N lit engines of `engines` identical ones (DC2-01)."""
    if not isinstance(n, int) or isinstance(n, bool) or not 1 <= n <= engines:
        raise ValueError(f"engine count must be an integer in 1..{engines}, got {n!r}")
    return n / engines


def check_throttle(t: float) -> float:
    if not (isinstance(t, (int, float)) and math.isfinite(t) and 0.0 < t <= 1.0):
        raise ValueError(f"minimum throttle must be in (0, 1], got {t!r}")
    return float(t)


def landing_thrust(n: int, throttle_min: float, liftoff_thrust: float) -> tuple[float, float]:
    """(full, minimum) landing thrust in N for N lit engines."""
    full = landing_fraction(n) * liftoff_thrust
    return full, check_throttle(throttle_min) * full


def cases() -> list[dict]:
    out = [dict(REFERENCE)]
    for n in ENGINE_COUNTS:
        for t in THROTTLE_MINS:
            out.append({"case": f"N{n}_t{t:.2f}", "engines": n, "landing_fraction": landing_fraction(n),
                        "throttle_min": t})
    return out


def blockers(o: dict, q_limit: float = G.H2_Q_LIMIT) -> list[str]:
    """What stopped the return, in flight order. Empty when the gate was reached under every limit."""
    if o.get("outcome") == "ERROR":
        return ["error"]
    if o.get("feasible"):
        return []
    out = []
    reason = (o.get("reason") or "").lower()
    es = o.get("entry_status") or ""
    if "boostback" in reason:
        return ["propellant (boostback)"]
    if es == "DEPLETED":
        return ["propellant (entry burn)"]
    if es == "INFEASIBLE" or (o.get("flown") or {}).get("peak_q", 0.0) > q_limit:
        out.append("entry q")
    if o.get("outcome") == "GATE_MISSED":
        out.append("gate box")
    elif "landing ignition" in reason or "gate time" in reason:
        out.append("landing timing")
    elif o.get("outcome") == "PROPELLANT_DEPLETED":
        out.append("propellant (landing)")
    elif not out:
        out.append("other")
    return out


def metrics(o: dict, b: rc.Booster, site: str = "downrange") -> dict:
    """DC2-05 quantities derived from the run and the booster values (labelled DERIVED in the report)."""
    full = b.landing_fraction * b.liftoff_rated_thrust
    tmin = b.throttle_min * full
    w_dry = b.dry * rc.G0
    p = o.get("propellant") or {}
    left = p.get("left_kg")
    gate_reached = bool(o.get("feasible"))
    m_end = b.dry + left if left is not None else None
    out = {
        "landing_thrust_full_n": full,
        "landing_thrust_min_n": tmin,
        "tw_min_dry": tmin / w_dry,
        "hover_possible_dry": tmin / w_dry <= 1.0,
        "tw_min_end": tmin / (m_end * rc.G0) if m_end else None,
        "tw_min_gate": tmin / (m_end * rc.G0) if (m_end and gate_reached) else None,
        "end_mass_kg": m_end,
    }
    # Downrange there is no burn before the entry burn, so start - entry burn is what is left after it. At the
    # launch site the boostback comes first and its propellant is not output: N/A rather than an estimate.
    if site == "downrange" and p.get("start_kg") is not None and p.get("entry_kg") is not None:
        out["propellant_after_entry_kg"] = p["start_kg"] - p["entry_kg"]
    else:
        out["propellant_after_entry_kg"] = None
    # Not derivable: the run's final reason replaces the entry burn's, and the protected reserve is not output.
    return out


def run_one(exe: Path, vehicle: tuple, site: str, c: dict, extra: tuple = ()) -> dict:
    """extra: as rb_guided_study.run_case (("--glide6-original",) flies RB-c's glide, as DC-2 did)."""
    o = G.run_case(exe, vehicle, site, landing_fraction=c["landing_fraction"], throttle_min=c["throttle_min"],
                   extra=extra)
    return o


def booster(vehicle: tuple, site: str, c: dict) -> rc.Booster:
    b = booster_for(vehicle[2], G.SITES[site])
    return replace(b, landing_fraction=c["landing_fraction"], throttle_min=c["throttle_min"])


def gate_miss(o: dict) -> dict:
    return {g["name"]: g["value"] for g in (o.get("gate") or [])}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2)))
    ap.add_argument("--candidates", type=Path, nargs="*", default=[])
    ap.add_argument("--sites", nargs="*", default=list(G.SITES))
    ap.add_argument("--designs", nargs="*", default=None, help="subset of design names (default: all)")
    ap.add_argument("--only-reference", action="store_true")
    a = ap.parse_args(argv)
    vs = G.vehicles(a.exe, a.candidates)
    if a.designs:
        vs = {k: v for k, v in vs.items() if k in a.designs}
    cdir = a.out / "cases"
    cdir.mkdir(parents=True, exist_ok=True)
    todo = [(d, s, c) for d in vs for s in a.sites for c in (cases()[:1] if a.only_reference else cases())]

    def work(item):
        d, s, c = item
        f = cdir / f"{d}__{s}__{c['case']}.json"
        if f.exists():
            return json.loads(f.read_text())
        o = run_one(a.exe, vs[d], s, c)
        row = {"design": d, "site": s, **c, "result": o, "blockers": blockers(o),
               "derived": metrics(o, booster(vs[d], s, c), s), "gate_values": gate_miss(o)}
        f.write_text(json.dumps(row, indent=1))
        print(f"{d} {s} {c['case']}: {G.summary(o)}; {', '.join(row['blockers']) or 'GATE'}", flush=True)
        return row

    with ThreadPoolExecutor(a.jobs) as pool:
        rows = list(pool.map(work, todo))
    (a.out / "dc2_engine_trade.json").write_text(json.dumps({"label": LABEL, "engines": ENGINES, "rows": rows},
                                                            indent=1))
    (a.out / "dc2_engine_trade.md").write_text(markdown(rows))
    return 0


def markdown(rows: list[dict]) -> str:
    L = [f"# DC-2 landing-engine trade (generated)\n\n{LABEL}\n",
         "| design | site | case | fraction | min | outcome | entry | peak q kPa | blockers | after entry t | "
         "T/W min dry | ignition s | left t |", "|" + " --- |" * 13]
    for r in rows:
        o, d = r["result"], r["derived"]
        pq = (o.get("flown") or {}).get("peak_q")
        pae = d.get("propellant_after_entry_kg")
        left = (o.get("propellant") or {}).get("left_kg")
        ig = (o.get("glide") or {}).get("landing_ignition") or None     # 0 = no ignition found
        L.append(f"| {r['design']} | {r['site']} | {r['case']} | {r['landing_fraction']:.3f} | {r['throttle_min']:.2f} | "
                 f"{o.get('outcome')} | {o.get('entry_status')} | {pq / 1e3 if pq else float('nan'):.1f} | "
                 f"{', '.join(r['blockers']) or '**GATE**'} | {pae / 1e3 if pae is not None else float('nan'):.1f} | "
                 f"{d['tw_min_dry']:.2f} | {ig if ig is not None else float('nan'):.1f} | "
                 f"{left / 1e3 if left is not None else float('nan'):.1f} |")
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    raise SystemExit(main())

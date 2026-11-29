"""DC-1 increment 2 study: the numbers in docs/reports/DC1_INC2_CAPTURE_GUIDANCE.md, regenerated from the
command line (no hand-copied values):

    python -m vtvl.dc1_capture_study [--exe build/.../vtvl_tower] [--seeds 40] [--json out.json]

1. nominal capture of each vehicle from its gate state (config/tower/capture_*.toml);
2. sensing seeds 1..N at the nominal gate;
3. the pre-catch clearance (arm surface to body) 0.1 / 0.2 / 0.3 m over the same seeds, the corridor and the
   abort limit scaled with it - the sensitivity behind decision DC1-D2 (approved: booster 0.2 m);
4. DC1-11 scenarios available in increment 2: gate corners (S-08: <= 5 m, <= 2 m/s, |vz| <= 5 m/s), an initial
   tilt, a ranging bias, one arm late, one arm failed, the S-08 minimum throttle.
Every value is an UNRESOLVED placeholder (E3). Outcome labels are increment 2's; CAP-1..CAP-8 are increment 3's.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

from vtvl import tower as T

KEYS = ("outcome", "first_contact_s", "cutoff_s", "abort_s", "first_strike_s", "arm_command_s", "arms_closed_s",
        "vertical_speed_at_contact_m_s", "lateral_error_at_contact_m", "tilt_at_contact_deg", "max_abs_ey_closing_m",
        "max_arm_load_n", "hover_margin", "meas_pos_err_rms_m", "filt_pos_err_rms_m")

SCENARIOS = [
    ("gate corner +x outward", dict(offset=(5.0, 0.0), velocity=(2.0, 0.0, -5.0)), {}),
    ("gate corner +y outward", dict(offset=(0.0, 5.0), velocity=(0.0, 2.0, -5.0)), {}),
    ("gate corner toward the column", dict(offset=(-3.5, 3.5), velocity=(-1.4, -1.4, 5.0)), {}),
    ("gate centre at rest", dict(offset=(0.0, 0.0), velocity=(0.0, 0.0, 0.0)), {}),
    ("initial tilt 3 deg", dict(tilt_deg=3.0), {}),
    ("ranging bias y 0.15 m", {}, dict(sensing={"bias_y": 0.15})),
    ("ranging bias y 0.25 m", {}, dict(sensing={"bias_y": 0.25})),
    ("arm 1 late 5 s", {}, dict(arms={"delay1": 5.0})),
    ("arm 1 failed", {}, dict(arms={"enabled1": 0.0})),
    ("S-08 minimum throttle 0.40", {}, dict(approach={"throttle_min": 0.40})),
]


def label(r: dict) -> str:
    o = r["outcome"]
    if r["first_strike_s"] >= 0:
        o += "+strike"
    if r["outcome"] == "contact" and r["cutoff_s"] < 0:
        o += "+no_cutoff"
    return o


def study(exe: Path, seeds: int = 40) -> dict:
    tw = T.tower_from_file()
    out = {"label": "DC-1 increment 2 study (UNRESOLVED placeholders)", "vehicles": {}}
    for name, f in (("booster", T.BOOSTER_FILE), ("spacecraft", T.SPACECRAFT_FILE)):
        v, cs = T.interface_from_file(f), T.capture_from_file(f)
        g = T.gate_state(tw, v, cs)
        res = {"nominal": {k: T.run_capture(exe, tw, v, cs, g, 60.0)[k] for k in KEYS}}
        sweep = {}
        for clr in (0.1, 0.2, 0.3):
            scale = clr / cs.arms["clearance"]
            counts: dict = {}
            worst = 0.0
            for seed in range(1, seeds + 1):
                r = T.run_capture(exe, tw, v, cs, g, 60.0, sensing={"seed": seed}, arms={"clearance": clr},
                                  approach={"corridor": cs.approach["corridor"] * scale,
                                            "abort_lateral": cs.approach["abort_lateral"] * scale})
                counts[label(r)] = counts.get(label(r), 0) + 1
                worst = max(worst, r["max_abs_ey_closing_m"])
            sweep[f"{clr:.1f}"] = {"outcomes": counts, "worst_abs_ey_closing_m": worst}
        res["clearance_sweep"] = sweep
        res["scenarios"] = {}
        for tag, gate_kw, run_kw in SCENARIOS:
            r = T.run_capture(exe, tw, v, cs, T.gate_state(tw, v, cs, **gate_kw), 70.0, **run_kw)
            res["scenarios"][tag] = {"label": label(r), **{k: r[k] for k in KEYS}}
        out["vehicles"][name] = res
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--exe", default=os.environ.get("VTVL_TOWER_EXE", str(T.ROOT / "build" / "linux-gcc" / "vtvl_tower")))
    ap.add_argument("--seeds", type=int, default=40)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    res = study(Path(a.exe), a.seeds)
    text = json.dumps(res, indent=1)
    if a.json:
        a.json.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

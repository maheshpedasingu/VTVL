"""Stability margins of the attitude controller at five flight conditions (CTL-02).

Usage (from python/):
    python scripts/control_margins.py [--out DIR]

Prints the margin table (the one in MATHEMATICAL_MODEL.md, model M-13) and, with --out,
writes control_bode.png (open-loop Bode plot of the pitch/yaw loop at each condition) and
control_step.png (2 deg step of the discrete-time loop at each condition). Reads only the
vehicle file; the model is in vtvl/control_model.py.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vtvl import control_model as cm  # noqa: E402
from vtvl import vehicle_h1  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, help="directory for the plots")
    args = ap.parse_args()
    cfg = vehicle_h1.load()

    print(f"Delay {cm.DELAY_S * 1e3:.0f} ms, gimbal lag {cfg['engine']['gimbal_time_constant_s']} s, "
          f"wn {cfg['control']['pitch_yaw_natural_freq_rad_s']} rad/s, "
          f"zeta {cfg['control']['pitch_yaw_damping']}")
    print("| Condition | T x_cm / J [1/s^2] | kappa | a [1/s^2] | crossover [rad/s] | PM [deg] "
          "| GM [dB] | lower GM [dB] | delay margin [ms] |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    rows = []
    for c in cm.CONDITIONS:
        m = cm.axis_model(cfg, c)
        g = cm.margins(m)
        rows.append((c, m, g))
        lgm = "-" if math.isinf(g.lower_gain_margin_db) else f"{g.lower_gain_margin_db:.1f}"
        print(f"| {c.name} | {m.b:.2f} | {m.kappa:.3f} | {m.a:+.3f} | {g.crossover_rad_s:.2f} | "
              f"{g.phase_margin_deg:.1f} | {g.gain_margin_db:.1f} | {lgm} | {g.delay_margin_s * 1e3:.0f} |")
    r = cm.roll_margins(cfg)
    print(f"| roll (RCS, linear average) | - | 1 | 0 | {r.crossover_rad_s:.2f} | {r.phase_margin_deg:.1f} | "
          f"{r.gain_margin_db:.1f} | - | {r.delay_margin_s * 1e3:.0f} |")
    db = [math.degrees(cm.roll_dead_band_rad(cfg, u)) for u in (2400.0, 0.0)]
    print(f"Roll dead band (minimum on-time): {db[0]:.2f} deg full, {db[1]:.2f} deg empty")

    if args.out is None:
        return
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    args.out.mkdir(parents=True, exist_ok=True)
    w = np.logspace(-1, 2.5, 2000)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 7), sharex=True)
    for c, m, _ in rows:
        lw = cm.loop(m, w)
        ax1.semilogx(w, 20 * np.log10(np.abs(lw)), label=c.name)
        ax2.semilogx(w, np.degrees(np.unwrap(np.angle(lw))))
    ax1.axhline(0.0, color="k", lw=0.6)
    ax2.axhline(-180.0, color="k", lw=0.6)
    ax1.set_ylabel("|L| [dB]")
    ax2.set_ylabel("phase L [deg]")
    ax2.set_xlabel("frequency [rad/s]")
    ax1.legend(fontsize=7)
    ax1.set_title("Pitch/yaw open loop, broken at the gimbal command")
    fig.tight_layout()
    fig.savefig(args.out / "control_bode.png", dpi=120)

    fig, ax = plt.subplots(figsize=(8, 4))
    for c, _, _ in rows:
        t, th = cm.stepped_response(cfg, c, 2.0 * math.pi / 180.0)
        ax.plot(t, np.degrees(th), label=c.name)
    ax.set_xlabel("time after step [s]")
    ax.set_ylabel("attitude [deg]")
    ax.set_title("2 deg step, discrete-time loop (100 Hz, gimbal lag and rate limit)")
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(args.out / "control_step.png", dpi=120)
    print(f"wrote {args.out / 'control_bode.png'} and {args.out / 'control_step.png'}")


if __name__ == "__main__":
    main()

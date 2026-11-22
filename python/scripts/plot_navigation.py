"""Plot navigation errors (estimate minus truth) against the filter's own 3-sigma bounds.

Usage:  python scripts/plot_navigation.py <run_dir>      (from the python/ directory)

Needs a run made with sensors.mode = "realistic" (navigation.csv, nav_errors.csv).
A consistent filter keeps its error inside +/- 3 sigma almost all the time and uses
most of that band; errors well outside it mean the filter is overconfident.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np


def main() -> None:
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    run_dir = Path(sys.argv[1])
    est = np.genfromtxt(run_dir / "navigation.csv", delimiter=",", names=True)
    err = np.genfromtxt(run_dir / "nav_errors.csv", delimiter=",", names=True)
    t = err["t_s"]
    panels = [("ex", "sig_x", "east position [m]", 1.0), ("ez", "sig_z", "vertical position [m]", 1.0),
              ("evz", "sig_vz", "vertical velocity [m/s]", 1.0), ("ethx", "sig_thx", "heading error [deg]", 180 / np.pi),
              ("ethy", "sig_thy", "tilt error (y_b) [deg]", 180 / np.pi), ("ebax", "sig_bax", "accel bias x_b [m/s^2]", 1.0)]
    fig, ax = plt.subplots(len(panels), 1, figsize=(7.5, 11), sharex=True)
    for a, (e, s, label, k) in zip(ax, panels):
        a.fill_between(t, -3 * k * est[s], 3 * k * est[s], color="0.85", label="filter +/- 3 sigma")
        a.plot(t, k * err[e], lw=0.8, label="estimate minus truth")
        a.set_ylabel(label, fontsize=8)
        a.grid(alpha=0.3)
    ax[0].legend(fontsize=8, loc="upper right")
    ax[-1].set_xlabel("time [s]")
    inside = np.mean(np.abs(err["ez"]) <= 3 * est["sig_z"]) * 100
    fig.suptitle(f"{run_dir.name}: navigation error vs filter uncertainty "
                 f"(vertical inside 3 sigma {inside:.0f} % of the time)", fontsize=10)
    fig.tight_layout()
    out = run_dir / "navigation_overview.png"
    fig.savefig(out, dpi=140)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()

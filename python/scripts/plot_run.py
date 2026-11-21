"""Plot a VTVL run: altitude, vertical velocity, mass and thrust against time.

Usage (from python/):  python scripts/plot_run.py <run_dir>
Writes <run_dir>/run_overview.png. All values come from telemetry.csv; this
script computes nothing physical (directive: visualisation consumes output).
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vtvl.telemetry import load_run  # noqa: E402


def main() -> None:
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    run_dir = Path(sys.argv[1])
    meta, d = load_run(run_dir)
    fig, ax = plt.subplots(4, 1, figsize=(7.5, 9), sharex=True)
    for a, col, label in zip(
        ax,
        ("z_m", "vz_m_s", "mass_kg", "thrust_n"),
        ("altitude z [m]", "vertical velocity [m/s]", "mass [kg]", "thrust [N]"),
    ):
        a.plot(d["t_s"], d[col], lw=1.4)
        a.set_ylabel(label)
        a.grid(alpha=0.3)
    ax[-1].set_xlabel("time [s]")
    flag = "TRUTH-ACCESS TEST MODE" if meta["truth_access"] else "sensor-based"
    fig.suptitle(f"{meta['scenario_name']} ({meta['vehicle_name']}) - {meta['termination']} "
                 f"at {meta['t_end_s']:.2f} s - {flag}", fontsize=10)
    fig.tight_layout()
    out = run_dir / "run_overview.png"
    fig.savefig(out, dpi=140)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()

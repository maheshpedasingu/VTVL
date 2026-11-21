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
    panels = [("z_m", "altitude z [m]"), ("vz_m_s", "vertical velocity [m/s]"), ("mass_kg", "mass [kg]"),
              ("thrust_n", "thrust [N]")]
    names = d.dtype.names or ()
    if "throttle_actual" in names:
        panels.append(("throttle_actual", "throttle (actual) [-]"))
    if "aero_force_n" in names and float(abs(d["aero_force_n"]).max()) > 0.0:
        panels.append(("aero_force_n", "aero force [N]"))
    if "tilt_deg" in names and float(abs(d["tilt_deg"]).max()) > 0.0:
        panels.append(("tilt_deg", "tilt from vertical [deg]"))
    fig, ax = plt.subplots(len(panels), 1, figsize=(7.5, 2.2 * len(panels) + 0.4), sharex=True)
    for a, (col, label) in zip(ax, panels):
        a.plot(d["t_s"], d[col], lw=1.4)
        a.set_ylabel(label)
        a.grid(alpha=0.3)
    if "throttle_cmd" in names:
        i = [c for c, _ in panels].index("throttle_actual") if "throttle_actual" in names else None
        if i is not None:
            ax[i].plot(d["t_s"], d["throttle_cmd"], lw=1.0, ls="--", label="command")
            ax[i].legend(loc="upper right", fontsize=8)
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

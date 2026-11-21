"""Plot realistic sensor measurements against the truth for one run.

Usage:  python scripts/plot_measurements.py <run_dir>      (from the python/ directory)

Needs a run made with sensors.mode = "realistic" (telemetry.csv, measurements.csv).
Barometric altitude is obtained here by inverting the USSA-1976 troposphere
formula analytically (valid below 11 km, including slightly below sea level,
where a biased barometer can read); this is a plotting aid, not the flight
software's inversion. The altimeter measures range from
its mount (footpad level) along -x_b, so near upright it reads the CoM altitude
minus the mount's distance below the CoM.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vtvl.reference_6dof import G0, M0, R_STAR  # noqa: E402
from vtvl.telemetry import load_run  # noqa: E402

R0 = 6356766.0
T0, P0, LAPSE = 288.15, 101325.0, -0.0065  # USSA-1976 layer 0


def baro_altitude(p: float) -> float:
    """Geometric altitude from pressure, troposphere layer only (p > 22632 Pa)."""
    h_geopotential = (T0 / LAPSE) * ((p / P0) ** (-R_STAR * LAPSE / (G0 * M0)) - 1.0)
    return R0 * h_geopotential / (R0 - h_geopotential)


def main() -> None:
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    run_dir = Path(sys.argv[1])
    meta, truth = load_run(run_dir)
    m = np.genfromtxt(run_dir / "measurements.csv", delimiter=",", names=True, dtype=None, encoding="utf-8")
    sel = lambda name: m[m["sensor"] == name]  # noqa: E731

    fig, ax = plt.subplots(3, 1, figsize=(7.5, 8), sharex=True)
    ax[0].plot(truth["t_s"], truth["z_m"], "k", lw=1.2, label="truth (CoM)")
    g = sel("gnss")
    ax[0].plot(g["t_meas_s"], g["v3"], ".", ms=3, label="GNSS z")
    b = sel("baro")
    ax[0].plot(b["t_meas_s"], [baro_altitude(p) for p in b["v1"]], ".", ms=2, alpha=0.6, label="barometer (inverted)")
    a = sel("altimeter")
    a = a[a["valid"] == 1]
    ax[0].plot(a["t_meas_s"], a["v1"], ".", ms=2, label="altimeter range")
    ax[0].set_ylabel("altitude [m]")
    ax[0].legend(fontsize=8)

    i = sel("imu")
    dt = np.diff(np.concatenate([[0.0], i["t_meas_s"]]))
    ax[1].plot(i["t_meas_s"], i["v1"] / dt, lw=0.6, label="accelerometer x_b")
    ax[1].set_ylabel("specific force [m/s^2]")
    ax[1].legend(fontsize=8)

    p = sel("propellant")
    ax[2].plot(p["t_meas_s"], p["v1"], lw=0.6, label="propellant gauge")
    ax[2].plot(truth["t_s"], truth["usable_propellant_kg"], "k", lw=1.0, label="truth")
    ax[2].set_ylabel("usable propellant [kg]")
    ax[2].set_xlabel("time [s]")
    ax[2].legend(fontsize=8)
    for a_ in ax:
        a_.grid(alpha=0.3)
    fig.suptitle(f"{meta['scenario_name']} - sensors: {meta.get('sensor_mode', '?')}", fontsize=10)
    fig.tight_layout()
    out = run_dir / "measurements_overview.png"
    fig.savefig(out, dpi=140)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()

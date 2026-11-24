"""Plot a free-return trajectory written by `vtvl_orbit freereturn ... --csv FILE` (Phase 13).

    python -m vtvl.freereturn_plot trajectory.csv summary.json out.png

Two views: left, Earth-centred inertial axes projected onto the Moon's orbital plane at
perilune; right, the rotating Earth-Moon frame (x toward the Moon), where a free return draws
its figure eight. Distances in thousands of km. The Moon is the ANALYTIC model (labelled).
"""
from __future__ import annotations

import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

SURFACE, INK, INK2, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
SC, MOON = "#2a78d6", "#eb6834"  # categorical slots 1 and 2 (validated pair)


def main(csv_path: str, json_path: str, out: str) -> None:
    d = np.genfromtxt(csv_path, delimiter=",", names=True)
    summary = json.loads(open(json_path).read())
    r = np.c_[d["x_m"], d["y_m"], d["z_m"]] / 1e6
    m = np.c_[d["moon_x_m"], d["moon_y_m"], d["moon_z_m"]] / 1e6
    t = d["t_s"]
    tp = summary["perilune"]["t_s"]
    k = int(np.argmin(np.abs(t - tp)))
    # Inertial plane: Moon's orbital plane at perilune (approximated by the Moon's positions).
    mv = (m[min(k + 1, len(m) - 1)] - m[max(k - 1, 0)])
    ex = m[k] / np.linalg.norm(m[k])
    ez = np.cross(ex, mv); ez /= np.linalg.norm(ez)
    ey = np.cross(ez, ex)

    fig, axes = plt.subplots(1, 2, figsize=(12, 5.6), facecolor=SURFACE)
    for ax in axes:
        ax.set_facecolor(SURFACE)
        ax.set_aspect("equal")
        ax.grid(color=GRID, linewidth=0.6)
        for s in ax.spines.values():
            s.set_color(GRID)
        ax.tick_params(colors=INK2, labelsize=9)
        ax.set_xlabel("thousand km", color=INK2, fontsize=9)

    ax = axes[0]
    ax.plot(r @ ex, r @ ey, color=SC, lw=2, label="Spacecraft")
    ax.plot(m @ ex, m @ ey, color=MOON, lw=2, label="Moon (analytic)")
    ax.scatter([0], [0], s=60, color=INK, zorder=3)
    ax.annotate("Earth", (0, 0), xytext=(8, -14), textcoords="offset points", color=INK, fontsize=9)
    ax.scatter([m[k] @ ex], [m[k] @ ey], s=40, color=MOON, edgecolor=SURFACE, linewidth=2, zorder=3)
    ax.annotate("perilune", (r[k] @ ex, r[k] @ ey), xytext=(-60, 12), textcoords="offset points",
                color=INK2, fontsize=9)
    ax.set_title("Inertial view, Moon's orbital plane", color=INK, fontsize=11, loc="left")
    ax.legend(frameon=False, labelcolor=INK, fontsize=9, loc="lower left")

    ax = axes[1]
    xs, ys = [], []
    for ri, mi, i in zip(r, m, range(len(r))):
        j0, j1 = max(i - 1, 0), min(i + 1, len(m) - 1)
        ux = mi / np.linalg.norm(mi)
        uz = np.cross(mi, m[j1] - m[j0]); uz /= np.linalg.norm(uz)
        uy = np.cross(uz, ux)
        xs.append(ri @ ux); ys.append(ri @ uy)
    ax.plot(xs, ys, color=SC, lw=2, label="Spacecraft")
    dm = np.linalg.norm(m[k])
    ax.scatter([0], [0], s=60, color=INK, zorder=3)
    ax.annotate("Earth", (0, 0), xytext=(8, -14), textcoords="offset points", color=INK, fontsize=9)
    ax.scatter([dm], [0], s=40, color=MOON, edgecolor=SURFACE, linewidth=2, zorder=3)
    ax.annotate("Moon", (dm, 0), xytext=(8, 8), textcoords="offset points", color=INK, fontsize=9)
    ax.set_title("Rotating Earth-Moon frame (x toward the Moon)", color=INK, fontsize=11, loc="left")

    p, e = summary["perilune"], summary["entry"]
    fig.suptitle(
        f"P3 free return, TLI {summary['tli_utc'][:16]} UTC: dv {summary['dv_mag']:.0f} m/s, "
        f"perilune {p['altitude_m'] / 1e3:.0f} km after {p['t_s'] / 3600:.1f} h, "
        f"entry {e['fpa_deg']:.2f} deg at {e['speed'] / 1e3:.2f} km/s after {e['t_s'] / 86400:.2f} d",
        color=INK, fontsize=11, x=0.01, ha="left")
    fig.text(0.01, 0.01, "Gravity G2: Earth with J2 and the ANALYTIC Moon (mean elements, not an ephemeris). "
             "Entry angle target is a placeholder until the entry corridor (ENT-01).", color=INK2, fontsize=8)
    fig.tight_layout(rect=(0, 0.03, 1, 0.95))
    fig.savefig(out, dpi=150, facecolor=SURFACE)


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])

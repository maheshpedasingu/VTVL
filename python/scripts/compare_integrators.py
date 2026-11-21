"""Phase 1 numerical-methods comparison (directive section 8).

Compares explicit Euler, semi-implicit Euler, classical RK4 and SciPy's adaptive
DOP853 on problems with EXACT solutions, so every error is measured, not guessed:

  1. Harmonic oscillator  x'' = -w^2 x       exact x = cos(w t)    (tests phase and energy)
  2. Free fall            z'' = -g           exact quadratic       (the hop's simplest case)
  3. Long-run energy      oscillator for 200 s at a coarse step     (stability character)

Run from the python/ directory:
    python scripts/compare_integrators.py
Writes python/output/integrator_comparison.csv and .png (generated, not committed).
"""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vtvl.integrators import explicit_euler, observed_order, rk4, semi_implicit_euler  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "output"
G0 = 9.80665  # standard gravity [m/s^2], defined constant
W = 1.0  # oscillator angular frequency [rad/s]
STEPS = [0.1, 0.05, 0.025, 0.0125]


def oscillator_errors(t_end: float = 20.0) -> dict[str, list[float]]:
    exact = np.array([np.cos(W * t_end), -W * np.sin(W * t_end)])
    f = lambda t, y: np.array([y[1], -(W**2) * y[0]])  # noqa: E731
    acc = lambda t, x: -(W**2) * x  # noqa: E731
    out: dict[str, list[float]] = {"explicit_euler": [], "semi_implicit_euler": [], "rk4": []}
    for h in STEPS:
        out["explicit_euler"].append(float(np.linalg.norm(explicit_euler(f, [1.0, 0.0], 0.0, t_end, h) - exact)))
        x, v = semi_implicit_euler(acc, np.array([1.0]), np.array([0.0]), 0.0, t_end, h)
        out["semi_implicit_euler"].append(float(np.linalg.norm(np.array([x[0], v[0]]) - exact)))
        out["rk4"].append(float(np.linalg.norm(rk4(f, [1.0, 0.0], 0.0, t_end, h) - exact)))
    return out


def free_fall_errors(t_end: float = 10.0) -> dict[str, list[float]]:
    z0, v0 = 100.0, 5.0
    exact = np.array([z0 + v0 * t_end - 0.5 * G0 * t_end**2, v0 - G0 * t_end])
    f = lambda t, y: np.array([y[1], -G0])  # noqa: E731
    acc = lambda t, z: np.array([-G0])  # noqa: E731
    out: dict[str, list[float]] = {"explicit_euler": [], "semi_implicit_euler": [], "rk4": []}
    for h in STEPS:
        out["explicit_euler"].append(float(np.linalg.norm(explicit_euler(f, [z0, v0], 0.0, t_end, h) - exact)))
        z, v = semi_implicit_euler(acc, np.array([z0]), np.array([v0]), 0.0, t_end, h)
        out["semi_implicit_euler"].append(float(np.linalg.norm(np.array([z[0], v[0]]) - exact)))
        out["rk4"].append(float(np.linalg.norm(rk4(f, [z0, v0], 0.0, t_end, h) - exact)))
    return out


def energy_drift(t_end: float = 200.0, h: float = 0.05) -> dict[str, float]:
    """Relative change in oscillator energy E = (v^2 + w^2 x^2)/2 after a long run."""
    f = lambda t, y: np.array([y[1], -(W**2) * y[0]])  # noqa: E731
    acc = lambda t, x: -(W**2) * x  # noqa: E731
    e = lambda x, v: 0.5 * (v**2 + W**2 * x**2)  # noqa: E731
    e0 = e(1.0, 0.0)
    ye = explicit_euler(f, [1.0, 0.0], 0.0, t_end, h)
    xs, vs = semi_implicit_euler(acc, np.array([1.0]), np.array([0.0]), 0.0, t_end, h)
    yr = rk4(f, [1.0, 0.0], 0.0, t_end, h)
    return {
        "explicit_euler": float(e(ye[0], ye[1]) / e0 - 1.0),
        "semi_implicit_euler": float(e(xs[0], vs[0]) / e0 - 1.0),
        "rk4": float(e(yr[0], yr[1]) / e0 - 1.0),
    }


def dop853_errors(t_end: float = 20.0) -> list[tuple[float, float, int]]:
    exact = np.array([np.cos(W * t_end), -W * np.sin(W * t_end)])
    rows = []
    for rtol in (1e-3, 1e-6, 1e-9, 1e-12):
        sol = solve_ivp(lambda t, y: [y[1], -(W**2) * y[0]], (0.0, t_end), [1.0, 0.0], method="DOP853",
                        rtol=rtol, atol=rtol * 1e-3)
        rows.append((rtol, float(np.linalg.norm(sol.y[:, -1] - exact)), int(sol.nfev)))
    return rows


def main() -> None:
    OUT.mkdir(exist_ok=True)
    osc, ff, drift, dop = oscillator_errors(), free_fall_errors(), energy_drift(), dop853_errors()

    print("1. Harmonic oscillator, t = 20 s: final state error")
    print(f"   {'h [s]':>8s} " + " ".join(f"{k:>20s}" for k in osc))
    for i, h in enumerate(STEPS):
        print(f"   {h:8.4f} " + " ".join(f"{osc[k][i]:20.3e}" for k in osc))
    for k, errs in osc.items():
        print(f"   observed order {k:20s}: " + ", ".join(f"{p:.2f}" for p in observed_order(errs)))

    print("\n2. Free fall, t = 10 s: final state error")
    for k, errs in ff.items():
        print(f"   {k:20s}: " + ", ".join(f"{e:.3e}" for e in errs))

    print("\n3. Oscillator energy change after 200 s at h = 0.05 s (relative)")
    for k, d in drift.items():
        print(f"   {k:20s}: {d:+.3e}")

    print("\n4. SciPy DOP853 (adaptive), oscillator t = 20 s")
    for rtol, err, nfev in dop:
        print(f"   rtol {rtol:7.0e}: error {err:.3e}, derivative evaluations {nfev}")

    with (OUT / "integrator_comparison.csv").open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["problem", "method", "h_s", "final_error"])
        for name, table in (("oscillator", osc), ("free_fall", ff)):
            for k, errs in table.items():
                for h, e in zip(STEPS, errs):
                    w.writerow([name, k, h, e])

    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        for k, errs in osc.items():
            ax.loglog(STEPS, errs, "o-", label=k.replace("_", " "))
        ax.set_xlabel("step size h [s]")
        ax.set_ylabel("final state error (oscillator, t = 20 s)")
        ax.set_title("Error vs step: slope = order of the method")
        ax.grid(True, which="both", alpha=0.3)
        ax.legend()
        fig.tight_layout()
        fig.savefig(OUT / "integrator_comparison.png", dpi=150)
        print(f"\nWrote {OUT / 'integrator_comparison.csv'} and .png")
    except ImportError:
        print("\nmatplotlib not installed: CSV written, plot skipped")


if __name__ == "__main__":
    main()

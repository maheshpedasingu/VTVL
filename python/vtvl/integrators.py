"""Fixed-step integrators for the Phase 1 numerical-methods comparison.

Each solves dy/dt = f(t, y) from t0 to t1 with a fixed step h and returns the
final state. They are written as plainly as possible because the point is to
see how each method's error behaves, not to be fast.

Methods and their global error order p (error ~ C * h^p):
  explicit Euler       p = 1   y += h f(t, y)
  semi-implicit Euler  p = 1   v += h a(x); x += h v   (mechanical systems only;
                               symplectic: keeps energy bounded for oscillators)
  classical RK4        p = 4   see src/core/rk4.hpp for the formula
"""

from __future__ import annotations

from typing import Callable

import numpy as np

Deriv = Callable[[float, np.ndarray], np.ndarray]


def _steps(t0: float, t1: float, h: float) -> int:
    n = round((t1 - t0) / h)
    if not np.isclose(n * h, t1 - t0, rtol=0.0, atol=1e-12 * max(1.0, abs(t1 - t0))):
        raise ValueError("step h must divide the interval exactly")
    return n


def explicit_euler(f: Deriv, y0: np.ndarray, t0: float, t1: float, h: float) -> np.ndarray:
    y = np.array(y0, dtype=float)
    for n in range(_steps(t0, t1, h)):
        y = y + h * f(t0 + n * h, y)
    return y


def semi_implicit_euler(
    accel: Callable[[float, np.ndarray], np.ndarray],
    x0: np.ndarray,
    v0: np.ndarray,
    t0: float,
    t1: float,
    h: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Update velocity first, then position with the NEW velocity."""
    x = np.array(x0, dtype=float)
    v = np.array(v0, dtype=float)
    for n in range(_steps(t0, t1, h)):
        v = v + h * accel(t0 + n * h, x)
        x = x + h * v
    return x, v


def rk4(f: Deriv, y0: np.ndarray, t0: float, t1: float, h: float) -> np.ndarray:
    y = np.array(y0, dtype=float)
    for n in range(_steps(t0, t1, h)):
        t = t0 + n * h
        k1 = f(t, y)
        k2 = f(t + 0.5 * h, y + 0.5 * h * k1)
        k3 = f(t + 0.5 * h, y + 0.5 * h * k2)
        k4 = f(t + h, y + h * k3)
        y = y + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    return y


def observed_order(errors: list[float], ratio: float = 2.0) -> list[float]:
    """p = log(e_coarse / e_fine) / log(ratio) for consecutive step halvings."""
    return [float(np.log(errors[i] / errors[i + 1]) / np.log(ratio)) for i in range(len(errors) - 1)]

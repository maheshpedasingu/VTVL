"""DC-4c independent reference for the propellant ledger (src/orbit/refuel.hpp; spec DC4-05, DC4-06, DC4-07).

The same rates written again and integrated numerically with SciPy (no closed forms shared with the C++):
  boil-off      dp/dt = -k p,  k = -ln(1 - f) / 86400   (a fraction f per day)
  transfer      donor dp/dt = -k p - r,  receiver dp/dt = -k p + (1 - loss) r
  burns         m1 = m0 exp(-dv / (g0 isp))
The transfer's end is found by an event on the integration (the receiver's need, valued at the TLI time, or the
donor's reserve), not by the C++'s logarithm. Masses only (DC4-05-A1).
ANALYSIS, HYPOTHETICAL VEHICLES (E3): every value an UNRESOLVED placeholder.
"""
from __future__ import annotations

import math

from scipy.integrate import solve_ivp

G0 = 9.80665
DAY = 86400.0


def rate(f: float) -> float:
    return -math.log(1.0 - f) / DAY


def boil(p: float, dt_s: float, f: float) -> float:
    if dt_s == 0.0 or p == 0.0:
        return p
    sol = solve_ivp(lambda _t, y: [-rate(f) * y[0]], (0.0, dt_s), [p], method="DOP853", rtol=1e-13, atol=1e-9)
    return float(sol.y[0, -1])


def ledger(receiver: dict, t_tli: float, target: float, tankers: list[dict], rate_kg_s: float = 50.0, loss: float = 0.01,
           boiloff: float = 0.001, isp: float = 375.0) -> dict:
    """receiver: {dry, reserve, propellant}; tankers: [{t_insert, dry, reserve, propellant, t_contact, burns: [(t, dv)]}]."""
    k = rate(boiloff)
    a = (1.0 - loss) * rate_kg_s
    pr, tr = receiver["propellant"], 0.0
    out = {"tankers": []}
    for tk in tankers:
        pd, td = tk["propellant"], tk["t_insert"]
        burn_props = []
        for t, dv in tk["burns"]:
            pd = boil(pd, t - td, boiloff)
            td = t
            m0 = tk["dry"] + pd
            dm = m0 * (1.0 - math.exp(-dv / (G0 * isp)))
            pd -= dm
            burn_props.append(dm)
        pd = boil(pd, tk["t_contact"] - td, boiloff)
        pr = boil(pr, tk["t_contact"] - tr, boiloff)
        left = t_tli - tk["t_contact"]
        # integrate the transfer until the receiver, boiled off to the TLI time, holds the target, or the donor its reserve
        need = lambda t, y: y[1] * math.exp(-k * (left - t)) - target  # noqa: E731
        need.terminal = True
        reserve = lambda t, y: y[0] - tk["reserve"]  # noqa: E731
        reserve.terminal = True
        if need(0.0, [pd, pr]) >= 0.0:
            T, pd1, pr1, at_reserve = 0.0, pd, pr, False
        else:
            sol = solve_ivp(lambda t, y: [-k * y[0] - rate_kg_s, -k * y[1] + a], (0.0, max(left, 1.0) * 2.0 + 1e6),
                            [pd, pr], method="DOP853", rtol=1e-13, atol=1e-9, events=[need, reserve])
            hit = [(e[0], i) for i, e in enumerate(sol.t_events) if len(e)]
            T, which = min(hit)
            yT = sol.y_events[which][0]
            pd1, pr1, at_reserve = float(yT[0]), float(yT[1]), which == 1
        out["tankers"].append({"burn_propellant": burn_props, "propellant_contact": pd, "duration": T, "delivered": a * T,
                               "lost": loss * rate_kg_s * T, "propellant_end": pd1, "receiver_after": pr1,
                               "at_reserve": at_reserve, "transfer_fits": T <= left})
        pr, tr = pr1, tk["t_contact"] + T
    pr = boil(pr, t_tli - tr, boiloff)
    out["receiver_tli"] = pr
    out["margin_kg"] = pr - target
    return out

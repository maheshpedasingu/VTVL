# Phase RA: re-sizing and re-staging for booster recovery (runs 1 and 2)

**Status: CLOSED (2026-11-28), accepted by the owner (RA-C1). No candidate chosen; no baseline changed.**
Run 1 (sections 1 to 5): S-04 losses held at 1,600 m/s. Run 2 (sections 6 to 8): RA-I1.
Specification: `docs/specs/RA_RESIZE_RESTAGE.md` (approved 2026-11-28). Analysis of hypothetical
vehicles (E3), 3-DoF; guidance, limits and the P21 feasibility test unchanged; a feasible case
reaches the approach gate, it is not a capture.

## 1. Result

63 candidates: **1 RECOVERY_FEASIBLE, 13 RECOVERY_INFEASIBLE, 49 ASCENT_INFEASIBLE**, 0 sizing
failures. The baseline candidate (1,400 m/s, optimum split) reproduces the recorded P19–P21 finding
(launch site: propellant depleted in the boostback; downrange: entry burn infeasible).

| reserve \ offset [m/s] | -0 | -250 | -500 | -750 | -1000 | -1250 | -1500 |
|---|---|---|---|---|---|---|---|
| 1400 | no return ×1.00 | no return ×1.01 | no return ×1.02 | no return ×1.05 | ascent ✗ ×1.10 | ascent ✗ ×1.17 | ascent ✗ ×1.27 |
| 1800 | no return ×1.05 | no return ×1.06 | no return ×1.08 | ascent ✗ ×1.12 | ascent ✗ ×1.18 | ascent ✗ ×1.26 | ascent ✗ ×1.39 |
| 2200 | no return ×1.11 | no return ×1.12 | **RETURN OK** ×1.15 | ascent ✗ ×1.19 | ascent ✗ ×1.27 | ascent ✗ ×1.37 | ascent ✗ ×1.54 |
| 2600 | no return ×1.19 | no return ×1.20 | ascent ✗ ×1.23 | ascent ✗ ×1.29 | ascent ✗ ×1.38 | ascent ✗ ×1.52 | ascent ✗ ×1.74 |
| 3000 | no return ×1.27 | ascent ✗ ×1.28 | ascent ✗ ×1.32 | ascent ✗ ×1.40 | ascent ✗ ×1.52 | ascent ✗ ×1.71 | ascent ✗ ×2.02 |
| 3400 | no return ×1.37 | ascent ✗ ×1.39 | ascent ✗ ×1.44 | ascent ✗ ×1.54 | ascent ✗ ×1.70 | ascent ✗ ×1.97 | ascent ✗ ×2.45 |
| 3800 | ascent ✗ ×1.50 | ascent ✗ ×1.52 | ascent ✗ ×1.59 | ascent ✗ ×1.72 | ascent ✗ ×1.94 | ascent ✗ ×2.34 | ascent ✗ ×3.15 |
| 4200 | ascent ✗ ×1.65 | ascent ✗ ×1.68 | ascent ✗ ×1.77 | ascent ✗ ×1.95 | ascent ✗ ×2.29 | ascent ✗ ×2.94 | ascent ✗ ×4.57 |
| 4600 | ascent ✗ ×1.85 | ascent ✗ ×1.89 | ascent ✗ ×2.02 | ascent ✗ ×2.28 | ascent ✗ ×2.82 | ascent ✗ ×4.05 | ascent ✗ ×8.86 |

Cell: status; liftoff mass relative to the baseline (2,889 t). Columns: booster ascent dv below the
liftoff-mass optimum.

## 2. The feasible candidate (R2200_S500)

| Quantity | Value |
| --- | --- |
| Booster return reserve | 2,200 m/s boost-back and entry + 400 m/s landing (167.7 t) |
| Staging | 500 m/s earlier than the optimum: T+134.7 s, 56.9 km, 2,341 m/s (baseline 157.3 s, 73.0 km, 3,194 m/s) |
| Liftoff mass | 3,316 t (x1.15 of the baseline) |
| Ascent gates | AV-1 to AV-3 PASS; spacecraft margin **748 kg** (baseline 9,274 kg); max q 37.5 kPa |
| Launch-site return | **infeasible**: propellant depleted during the entry burn (q 118 kPa, miss 3.7 km) |
| Burned downrange site | **GATE_REACHED**: entry COMPLETE, peak q 57.4 kPa (limit 60), miss 18.7 m (tolerance 50), 4.3 t left; every gate error well inside its tolerance |

It is an **isolated point**: its neighbours (2,200/250, 2,600/0, 2,600/250) are infeasible, and its
two margins that matter are thin (748 kg spacecraft propellant, 2.6 kPa of q). Its robustness is
unknown until the RA-07 dispersion study is run on it.

## 3. Why 49 candidates fail the ascent (a limit of the method, not only of physics)

Their spacecraft ends a few tonnes short of its reserve (typically 2–5 t), or the steering solve
stops converging. The sizing holds the S-04 loss allowance fixed at 1,600 m/s for every candidate,
but staging earlier (or carrying a heavier booster) lengthens the spacecraft's burn at lower
thrust-to-weight and raises the gravity losses actually flown. Those candidates are therefore sized
too small for the ascent they must fly. Their recovery was never evaluated, so **the upper and right
part of the map is undecided, not shown infeasible.**

A possible remedy is to re-size each candidate with its own flown losses (iterate: size, fly, use
the flown losses, re-size, to convergence). That changes how S-04 is applied, so it is **Proposed
(RA-I1), not applied**.

## 4. What this run shows and does not show

- Shows: with the current 3-DoF guidance, a heavier booster reserve and earlier staging can bring the
  booster to the **downrange** approach gate (one candidate). No candidate returns to the launch site.
- Does not show: robustness (no dispersions yet), the undecided region of section 3, a capture, or
  anything about a real vehicle.

## 5. Reproducibility

Command: `python -m vtvl.resize_restage --exe build/linux-gcc/vtvl_orbit --out DIR --jobs 2 --fixed-losses`
(Linux GCC 13, 2 cores, about 19 min). Outputs archived outside the repository:
`VTVL_RA_outputs_run1.zip`, SHA-256 75597c404a420f57f0eb10a3a62c1500209af844d6fa9e6fd8fe3ef53b79fc6e.
Code: `python/vtvl/resize_restage.py`; sizing option `to_toml(a, booster_dv)` (the default output is
byte-identical to `config/vehicles/expansion_sized.toml`, tested); tests
`python/tests/test_resize_restage.py` (11 pass).


---

# Run 2 (RA-I1 approved 2026-11-28): every candidate sized with its own flown losses

**Rule applied:** loss allowance = flown losses + 111.6 m/s (the pad the validated baseline itself
carries: 1,600 allowed, 1,488.4 flown), never below S-04's 1,600 m/s; raised in 200 m/s steps while
the ascent does not close; iterated to 1 m/s. Every candidate that could be sized converged.

## 6. Result

63 candidates: **0 RECOVERY_FEASIBLE, 45 RECOVERY_INFEASIBLE, 18 SIZING_INFEASIBLE** (the stage
cannot carry its reserve at 6 % structure with the larger allowance), **0 ascent failures**: RA-I1
removed the method limit of section 3, and every sized candidate now reaches orbit with a margin of
9.3 to 19.4 t.

| reserve \ offset [m/s] | -0 | -250 | -500 | -750 | -1000 | -1250 | -1500 |
|---|---|---|---|---|---|---|---|
| 1400 | no return ×1.00 | no return ×1.03 | no return ×1.07 | no return ×1.14 | no return ×1.25 | no return ×1.43 | no return ×1.76 |
| 1800 | no return ×1.07 | no return ×1.10 | no return ×1.16 | no return ×1.25 | no return ×1.40 | no return ×1.66 | no return ×2.22 |
| 2200 | no return ×1.14 | no return ×1.19 | no return ×1.26 | no return ×1.39 | no return ×1.60 | no return ×2.04 | no return ×3.14 |
| 2600 | no return ×1.24 | no return ×1.30 | no return ×1.40 | no return ×1.58 | no return ×1.93 | no return ×2.73 | size ✗ |
| 3000 | no return ×1.36 | no return ×1.44 | no return ×1.58 | no return ×1.86 | no return ×2.48 | size ✗ | size ✗ |
| 3400 | no return ×1.51 | no return ×1.62 | no return ×1.85 | no return ×2.33 | size ✗ | size ✗ | size ✗ |
| 3800 | no return ×1.71 | no return ×1.88 | no return ×2.27 | no return ×3.24 | size ✗ | size ✗ | size ✗ |
| 4200 | no return ×1.98 | no return ×2.28 | no return ×3.02 | size ✗ | size ✗ | size ✗ | size ✗ |
| 4600 | no return ×2.40 | no return ×2.97 | size ✗ | size ✗ | size ✗ | size ✗ | size ✗ |

## 7. What run 2 shows

1. **Launch-site return: infeasible in every candidate.** Small reserves run out in the boostback;
   larger ones run out in the entry burn.
2. **Downrange: near misses only.** Closest: R1800_S750 (3,612 t, x1.25): entry burn COMPLETE, q
   57 kPa, miss 33 m, but no landing ignition reaches the gate; R1400_S1250: propellant depleted at
   q 61 kPa, miss 403 m.
3. **More reserve does not help past about 2,600 m/s**: the booster carries 100 to 700 t into the
   entry, the burn reverses the air-relative velocity before its objectives are met, and misses grow
   to tens of kilometres (closure report reasons 4 and 5, now seen across the whole map).
4. **The run-1 success is fragile.** R2200_S500 sized with RA-I1 is 335 t heavier (its larger
   spacecraft makes a larger booster) and separates at the same 2,344 m/s and 57 km, yet its entry
   burn now reverses the air-relative velocity with a 23 km miss. The run-1 vehicle itself is still a
   valid vehicle under the approved gates (AV-1 to AV-3 pass, margin 748 kg >= 0); it is not
   invalidated, but a mass change of this size flips its outcome.

## 8. Conclusion of Phase A (for owner review)

Energy is no longer the only blocker: candidates with ample reserve still fail, because the
entry-burn-only 3-DoF guidance cannot steer the impact point without propellant (closure report
reasons 3 to 5). This is what Phase B (6-DoF aerodynamic steering, closure report section 9) is for.
Re-sizing alone, within this guidance, does not give a robust recovery; one fragile downrange
success exists (run 1).

Run 2 outputs archived outside the repository: `VTVL_RA_outputs_run2.zip` (SHA-256 in DECISIONS.md).
Command: `python -m vtvl.resize_restage --exe build/linux-gcc/vtvl_orbit --out DIR --jobs 2` (run 1:
add `--fixed-losses`), about 45 min on 2 cores.

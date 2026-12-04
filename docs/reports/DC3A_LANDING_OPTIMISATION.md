# DC-3a stage 1: optimised landing burn for the booster (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).** Spec: `docs/specs/DC3A_OPTIMISED_LANDING_GUIDANCE.md` (approved
2026-12-03: two stages, the six H2 cells plus two diagnostics, the placeholder cones and node count). Stage 1 is
planning only: **a burn found here is "a burn exists", not success** (DC3a-06). Success needs the 6-DoF flight of
stage 2. Reaching the approach gate is not capture. Every new value is an UNRESOLVED placeholder.

Generated tables and every run: `/tmp/dc3a` (outside the repository), made by
`python -m vtvl.landing_opt --exe ... --out ... --rbc ... --jobs 2 --cone-sensitivity N2_t0.40 N2_t0.30`.

## 1. Answer

**Yes, for five of the six cells under H2, a landing burn to the approach gate exists** inside every approved
limit, planned from the flown 6-DoF glide and confirmed by an independent replay. The approved guidance found none
for any of them ("no landing ignition reaches the gate; impact 356 m", DC-2).

| Cell (2 or 3 of 9 engines, min throttle) | Burn exists | Ignition window, height above gate | Best plan: ignition, burn | Propellant at the gate (2N mesh) |
| --- | --- | --- | --- | --- |
| N2, 0.40 | yes | 1,220 to 1,953 m | 1,363 m, 11.2 s | 4.83 t (4.69 t) |
| N2, 0.30 | yes | 1,220 to 3,067 m | 1,803 m, 11.9 s | 5.16 t (5.11 t) |
| N2, 0.20 | yes | 1,220 to 5,876 m | 1,953 m, 12.3 s | 5.28 t (5.24 t) |
| N3, 0.40 | **no burn found** | none | none | none |
| N3, 0.30 | yes | 1,363 to 1,508 m | 1,508 m, 11.5 s | 4.85 t (4.67 t) |
| N3, 0.20 | yes | 1,220 to 3,067 m | 1,953 m, 12.4 s | 5.14 t (5.10 t) |
| Diagnostic: R1800_S750 at 100 kPa (outside H2) | none found | none | none | none |
| Diagnostic: R2200_S500 at 80 kPa (outside H2) | none found | none | none | none |

Every cell starts its landing with the same 22.85 t of propellant (the entry is identical in all six). The window
is at the glide track's spacing (0.5 s, about 130 to 300 m of height). "No burn found" for N3, 0.40 and for the
diagnostics is **not a proof** everywhere (section 4).

**By the stop rule (DC3a-09), stage 2 is warranted.** Which arrangement to carry into it is the owner's decision
(section 8).

## 2. What the burns look like

- **Ignition about 1.4 to 2 km above the gate**, falling at about 290 to 300 m/s, about 400 m short of the site.
  The burn lasts 11 to 12.5 s.
- **The throttle switches between its two limits**: the minimum throttle, then a pulse at the 4 g limit, the
  minimum again, then 4 g to the end. N2, 0.30: minimum 0 to 2.4 s, 4 g 2.4 to 4.2 s, minimum 4.2 to 7.4 s, 4 g
  7.4 to 11.9 s. The approved law does the reverse: its demand falls toward the end and saturates at the minimum.
- **The burn moves the booster about 400 m sideways**, so the thrust tilts to the placeholder 30° cone and turns at
  the 10 °/s limit. Every plan bounds the cone, the turn rate, the 4 g limit and the minimum throttle.
- **The plans end on the edges of the planning box** (half the S-08 box). The replay ends inside the full box in
  every case: 2.5 to 2.9 m off, 2.1 to 2.2 m low, about 1.0 m/s sideways, 2.5 m/s down.
- **N3, 0.40 has no room.** Its minimum thrust is 3.8 g at ignition mass. It reaches 4 g once 7 t is burnt, so
  below that mass the engine cannot throttle low enough without breaking 4 g. Both limits are held (section 6,
  item 5), and stopping from about 280 m/s needs about 18 t.

## 3. Sensitivity to the thrust cone (placeholder 30°, bound in every plan)

| Cell | 30° (placeholder) | 20° | 15° |
| --- | --- | --- | --- |
| N2, 0.40 | 1,220 to 1,953 m, 4.83 t | 1,655 to 1,803 m, 4.68 t | **none** |
| N2, 0.30 | 1,220 to 3,067 m, 5.16 t | 1,363 to 3,067 m, 5.03 t | 1,508 to 2,737 m, 4.45 t |

These are screening-mesh values (N = 20). The result depends on the placeholder cone: at 0.40 it disappears at
15°, and at 0.30 it survives. The cone sets how fast the burn can remove the glide's 400 m miss. Another way to
narrow it would be to end the glide nearer the site, but that is not part of DC-3a.

## 4. Infeasibility verdicts

Each glide sample gets one of three verdicts:
- **TOO_HIGH (bound)** or **TOO_LOW (bound)**: proven by two one-dimensional bounds that give the burn every
  advantage. Too low means full thrust at 4 g, all of the drag upward, and it still cannot stop. Too high means
  minimum thrust tilted to the cone, the least drag, and it still stops above the box, after which it cannot hover.
- **BURN FOUND**: feasible to 1e-6 (scaled), and replayed.
- **NOT FOUND (solver)**: SLSQP did not reach a feasible point from three first guesses. **This is not a proof.**

For N3, 0.40, every sample is proven out except two (1,220 and 1,079 m), which are solver-only. For the
diagnostics, every sample is solver-only. Their glides end at the approved ignition, which is 4 km above the gate,
and no 6-DoF glide exists below it.

## 5. Verification (DC3a-07)

| Check | Result |
| --- | --- |
| (a) One-dimensional vertical landing against its closed form (minimum, then full thrust, one switch; rocket equation per phase) | **Pass**: propellant within 0.1 %, burn time within 0.5 %, switch within two intervals (`test_landing_opt.py`) |
| (b) Mesh: N, 2N, 4N change the propellant by under 0.5 % | **Not met for two cells.** N2, 0.40: +0.78 % at 2N, +1.25 % at 4N (4N stopped at its iteration limit). N3, 0.30: +0.98 % at 2N. Met for N2, 0.30 (+0.26 %), N2, 0.20 (+0.19 %), N3, 0.20 (+0.27 %); in the 1-D test (N = 20, 40, 80). Every 2N plan is still feasible: the existence of a burn holds; its propellant is uncertain by about 1 %. 4N was run on one cell only (about 30 min per solve here). |
| (c) Every plan replayed independently (DOP853, the planned throttle and direction, thrust from the flown pressure) ends in the gate box | **Pass**: all five |
| (d) Too little propellant reported infeasible from every guess | **Pass** in the 1-D test; in the booster cases, by the bounds of section 4 |
| (e) Determinism | **Pass** |
| (f) The approved landing unchanged | **Pass**: no existing code changed. The new module is separate; RB-c and DC-2 tracks are flown by the unchanged program. |
| trust-constr cross-check (DC3a-04) | **Partial**: in every cell it reached a feasible point (1 to 5 % more propellant than SLSQP) but stopped at its evaluation limit. It confirms feasibility, not the optimum. |

## 6. Where stage 1 departs from the spec as written (for the owner's approval)

1. **The planning box is half the S-08 box.** This is a new placeholder (UNRESOLVED) that leaves room for the
   replay and for stage 2's tracking.
2. **Ignition happens at a sample of the flown 6-DoF glide, not after a 3-DoF coast.** A 3-DoF coast would not
   follow the 6-DoF glide, which has lift. Samples were screened 2 s apart. Then the window's edges were resolved
   at the track's 0.5 s, except N2, 0.30, which was screened at 0.5 s throughout.
3. **The turn rate is a constraint, not only a check**, including from the body axis at ignition. **The glide-slope
   cone's apex is at the bottom of the gate box** (5 m below the gate) and applies to every node but the last. It
   never binds.
4. **Controls are the throttle and two tilt angles from the gate's vertical**, so the throttle range is a simple
   bound.
5. **Both the minimum throttle and 4 g are hard limits.** The approved thrust law instead lets 4 g cut the thrust
   below the minimum throttle. That is not physical for an engine, so it is not used.
6. **The 1-D reference is "minimum, then full thrust"**, not "coast, then full thrust", because the engine is lit
   from the start.
7. **The landing has no reserve beyond the dry mass**, as approved for the landing burn. What is left at the gate
   (4.7 to 5.3 t) must cover the capture's 100 m below the gate. That is DC-3's to check.

## 7. Fundamental issues

1. **The capture cannot hover on these arrangements as they stand.** DC-1's capture assumes a 10 % fraction with a
   0.30 minimum. With two of nine engines at 0.30, the minimum thrust is about 3.0 MN against about 1.4 MN of
   weight at the gate: 2.1 times the weight. The capture after the gate needs either fewer engines (one engine at
   0.30 is still 1.07 times the weight; at 0.20 it is 0.72) or a capture designed without hovering. This is the
   DC1-D1 reconciliation that DC3a-09 requires before DC-3.
2. **The result depends on the placeholder cone** (section 3) and on the glide's 400 m miss.
3. **No hover, so no slack.** Every plan ends exactly at the gate at the 4 g limit, with the thrust on its cone and
   turning at its limit. Stage 2 has to show the plan survives the 6-DoF flight: attitude lag and the
   feedback's lack of headroom. (Corrected 2026-12-03: an earlier version said "0.2 s throttle lag"; the 6-DoF
   model has no throttle lag.)
4. **The guidance is truth-fed**, as before (E6).

## 8. Owner decisions (2026-12-03, at the stage-1 check-in)

- **Stage 2 arrangement: two of nine engines at minimum throttle 0.30** (answer "2 engines, min 0.30
  (Recommended)"; DC3a-A2). Stage 2 is approved, not started.
- **DC3a-A1 approved**, including the planning box at half the S-08 box (answer "Approve DC3a-A1 (Recommended)").
- **Mesh shortfall accepted**: the propellant is reported at 2N and is uncertain by about 1 % (answer "Accept,
  report the 2N value (Recommended)").
- Still open: DC1-D1's reconciliation with the chosen arrangement before DC-3 (section 7, item 1).

## 9. Method

- `python/vtvl/landing_opt.py`: trapezoidal collocation, N = 40 (reporting), with screening at N = 20.
- Constraint Jacobians come from grouped forward differences: nodes three apart are perturbed together, giving 31
  evaluations per Jacobian.
- SLSQP is the main solver. Three first guesses are flown from a ZEM/ZEV-style law, so they are dynamically
  consistent.
- Dynamics come from the independent Python reference (`recovery.py`'s model: J2, USSA-1976, drag on the
  air-relative velocity, pressure-dependent Isp).
- Tracks come from `vtvl_orbit recover --guided6 --guided6-csv`, which is unchanged.

## 10. Not claimed

No real booster is shown to land or be caught. These are planned burns, not flown ones, for placeholder vehicles,
engines and limits, with true-state guidance.

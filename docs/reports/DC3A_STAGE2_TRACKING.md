# DC-3a stage 2: the planned landing burn flown in 6-DoF (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).**
- Spec: `docs/specs/DC3A_STAGE2_PLAN_TRACKING.md`, approved 2026-12-03.
- Arrangement: two of nine engines at minimum throttle 0.30 (DC3a-A2).
- Every value here is an UNRESOLVED placeholder. Reaching the approach gate is not capture.
- Runs: `python -m vtvl.landing_opt --exe ... --out <stage 1 folder> --rbc ... --stage2 <folder>`. Outputs are
  kept outside the repository.

## 1. Answer

**No.** None of the six flights reaches the gate. The cause is a fundamental mismatch between the planning model
and the 6-DoF model, not the tracking law.

| Ignition (height above gate) | Plan | Plan exists | 6-DoF outcome | Gate values: horizontal m, vertical m, horizontal m/s, vertical m/s | Peak tracking error | Peak attitude error |
| --- | --- | --- | --- | --- | --- | --- |
| Best (1,803 m) | (a) stage 1 | yes | GATE_MISSED, 2.0 t left | 74.5, +422.8, 94.9, +57.6 | 432 m, 111 m/s | 13.6° |
| Best | (b) margin | yes | propellant ran out | – | 458 m, 113 m/s | 128.7° (lost control) |
| Highest (3,067 m) | (a) stage 1 | yes | propellant ran out | – | 991 m | 126.4° (lost control) |
| Highest | (b) margin | **no plan** | – | – | – | – |
| Lowest (1,220 m) | (a) stage 1 | yes | GATE_MISSED, 2.4 t left | 76.3, +113.0, 75.6, +46.4 | 139 m | 12.7° |
| Lowest | (b) margin | **no plan** | – | – | – | – |

- **The glide hands over exactly at the plan's start.** Position and velocity errors at ignition are 0 to 1e-13
  (S2-06 b).
- **The tracking law works on the point mass.** In Ideal mode with zero gains, the plan ends 0.14 m and 0.03 m/s from
  the independent Python replay (S2-06 c). With the gains on, a start 20 m and 2 m/s off the plan is corrected
  (S2-06 d).

## 2. The fundamental issue: the plan ignores the 6-DoF aerodynamic normal force

- **Stage 1 plans a point mass with drag only** (the 3-DoF recovery model). In 6-DoF the thrust follows the body
  axis, so pointing the thrust 30° from vertical while falling at 200 to 300 m/s puts the body at a large angle of
  attack.
- **Along the stage-1 plan (best ignition) the angle of attack reaches 41°.** At about 3.6 s, with 22 kPa of dynamic
  pressure, the linear normal-force model (CN_alpha 2 per rad, RB-a placeholder, no stall) gives about 2 MN of side
  force. The thrust at that moment is 3 to 6 MN.
- **The plan does not have that force.** The booster drifts hundreds of metres off the plan, and the feedback's
  command sits on the cone for most of the burn (10.3 of 11.9 s at the best ignition).
- **In two flights the attitude control is lost** (up to 129° of error, RCS saturated for 13.8 s, the fins for
  40 s). In the two flights that keep control, the fins saturate only as long as in the glide alone (22 s, the RB-c
  value), so the miss there comes from the force, not the control.
- **The 6-DoF model is also outside its validity.** Its normal force is linear in the angle of attack with no stall.
  The glide that the same model flies is capped at 10° (RB-c-1). So the plans are wrong for the 6-DoF model, and
  that model is not trustworthy at the angles the plans reach.

The margin plans don't help: they still move 400 m sideways, so they tilt just as far (25°) for longer. They exist
only at the best ignition, not at either end of the window.

## 3. Verification status (S2-06)

| Check | Result |
| --- | --- |
| (a) RB-c and DC-2 reproduced with the option off | **Pass**: all 341 existing C++ tests and the Python suite unchanged |
| (b) Hand-over state equals the plan's first state | **Pass**: 0 m and 1e-13 m/s |
| (c) Zero-gain Ideal flight against the Python replay, 1 m / 0.1 m/s | **Pass**: 0.14 m, 0.03 m/s (`test_dc3a_stage2.py`). The feed-forward is taken mid-period so the 0.02 s hold is centred; held at the period's start, the difference was 0.95 m and 0.23 m/s. |
| (d) Offset start corrected by the gains | **Pass** (`test_dc3a_tracking.cpp`) |
| (e) Determinism | **Pass** |

## 4. Proposed ways forward (owner's decision; nothing done)

1. **Plan with the 6-DoF aerodynamics, and keep the angle of attack within the model's range.** Add the normal
   force (CN_alpha × angle of attack, the thrust axis taken as the body axis) to the stage-1 planner. Limit the
   angle of attack to 10°, the approved glide cap, whenever the dynamic pressure is above a threshold (an
   UNRESOLVED placeholder). Then rerun stage 1 for the chosen arrangement and fly again.

   Expected: the sideways move must then come mostly from the glide or from the normal force itself, not from
   tilting the thrust. A burn may no longer exist.
2. **(Corrected 2026-12-04: the premise below is wrong. The glide does aim at the site; its angle of attack is on
   the fin-trim cap the whole glide, so the miss is a limit of authority, not of aim. See
   `docs/specs/DC3A_STAGE2B_AERO_PLANNER.md`, section 1.)** **Remove the sideways move at its source.** The glide ends about 400 m short of the site, and that is why every
   plan tilts. Re-aiming the glide (RB-c's predictor-corrector) at the burn's start point instead of the ground
   impact would change the approved RB-c glide.
3. **Both**, in that order.

## 5. Not claimed

No real booster is shown to land or be caught. This is a placeholder vehicle with true-state guidance.

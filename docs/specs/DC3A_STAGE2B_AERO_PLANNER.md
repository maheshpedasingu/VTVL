# DC-3a stage 2b: plan with the 6-DoF aerodynamics, then the glide (specification)

**Status: APPROVED (2026-12-04; answers "Change the limits", then "10° (proposed)" and "2 kPa (proposed)", i.e. as
proposed; step-2 preference "Aim the entry burn"). Step 1 done: no burn exists
(`docs/reports/DC3A_STAGE2B_AERO_PLANNER.md`). As built, the "too high" bound is not claimed with the aerodynamics
(the normal force can push down), and the "too low" bound uses the largest aerodynamic force within the limit.**
- Owner's direction of 2026-12-04: "Both: aero planner, then re-aim glide (Recommended)", after stage 2 found that
  no 6-DoF flight reaches the gate (`docs/reports/DC3A_STAGE2_TRACKING.md`).
- Arrangement: two of nine engines at minimum throttle 0.30 (DC3a-A2), plan tracking with no re-solve (DC3a-A3).
- Analysis of hypothetical vehicles (E3). Every new value is an UNRESOLVED placeholder. Reaching the approach gate is
  not capture.

## 1. Fundamental issue found while writing this: the glide cannot simply be re-aimed

The second half of the owner's direction ("re-aim the glide") rests on something I said in the stage-2 report:
that the glide ends about 400 m short because of where it aims. **That was wrong.** The glide does aim at the site
(its predictor-corrector drives the predicted ground impact to the site). But its angle of attack sits on its cap
for the whole glide: the commanded angle is 4.11°, and the cap is also 4.11°, set by the grid fins' trim limit (90 %
of the fin limit, RB-c-1).

So the 356 m miss at the ground (about 400 m at the burn's start) is a limit of **authority, not aim**. Re-aiming
at the burn's start instead of the ground moves the target by a few metres along a steep track and cannot remove
it. Removing it needs one of these, each a change to an approved design (owner's decision, section 4, step 2):
- more fin authority (the fin area or limit placeholders);
- a higher cap (trim_fraction);
- aiming the entry burn at the site.

## 2. What stays fixed

- The S-08 gate box, H2, 4 g, the 10 °/s turn rate, the 30° cone, and the vehicles.
- The 6-DoF model with its aerodynamics, controller and actuators.
- The glide and the entry. E4-A1.
- The stage-2 tracking law and gains (S2-02).
- Stage 1's existing planner, unchanged when the new model is off.

## 3. Proposed decisions (step 1: the planner)

| ID | Proposal |
| --- | --- |
| S2b-01 | **The planner flies the 6-DoF aerodynamic force.** The body axis is taken as the thrust direction (the gimbal, up to 8°, is for torque). The force is exactly the RB-a model, not drag along the velocity: an axial force q S CA along the body axis, and a normal force q S CN_alpha × alpha against the air velocity's component across the body. As an option of `landing_opt.py`, off by default (stage 1 unchanged). |
| S2b-02 | **Angle of attack limited to 10° while the dynamic pressure is above 2 kPa.** 10° is the approved glide cap (RB-c-1) and the most the linear, no-stall model is trusted for. The 2 kPa threshold is UNRESOLVED; below it the angle is free, because near the gate the air speed is small and the angle meaningless. Implemented smoothly: alpha ≤ 10° + 80° × max(0, 1 − q / 2 kPa). |
| S2b-03 | **Trim reported, not constrained.** For each plan: the gimbal angle needed to hold the aerodynamic moment at the planned angle of attack, (x_cp − x_cg) × normal force / (thrust × lever), against the 8° limit. The 6-DoF flight then shows whether the attitude holds. |
| S2b-04 | **Stage 1 again for N2_t0.30 only**: the window screened with the new model, at N = 40 and 2N, plus the margin plan of S2-03 with the same aerodynamics. Then stage 2 again: the best ignition and the window's two ends, each with both plans, flown with `--landing-plan` (no C++ change). |
| S2b-05 | **Verification.** (a) The planner's aerodynamic force equals the Python 6-DoF reference's `aero_load` (`booster6dof.py`, which RB-a checked against the C++) to 1e-9 relative, at several states and angles. (b) With the new model off, stage 1 is reproduced exactly (existing tests). (c) The replay of each plan uses the same aerodynamics and ends in the box. (d) Mesh 2N, as accepted for stage 1. |
| S2b-06 | **Stop rule.** If no burn exists with the aerodynamics and the 10° limit, the report says so with the binding limit. Step 2 then needs the owner's choice of section 1's options, each a separate spec; nothing in the glide or entry is changed without it. If a burn exists but the 6-DoF flight still misses, the report states why before anything else is tried. |

## 4. Step 2 (not proposed in detail yet)

Only if step 1 finds no burn, or finds burns that the 6-DoF flight cannot hold. Then the owner chooses how to give
the glide or the entry the authority to remove the 400 m miss (section 1), and that choice gets its own spec.

## 5. Expected result, stated before running (to be checked, not assumed)

At 10° and 20 to 40 kPa, the normal force is about 0.4 to 0.9 MN, so 3 to 6 m/s² sideways on a 150 t booster. Over
the 5 to 6 s of high dynamic pressure, that moves it roughly 50 to 100 m, well short of 400 m. **A burn is likely not
to exist**, which points to step 2. This is an expectation, not a result.

## 6. Deliverables

- `landing_opt.py`: the aerodynamic option, the limit, the trim report, and the stage-1 and stage-2 reruns.
- Tests for S2b-05.
- Report `docs/reports/DC3A_STAGE2B_AERO_PLANNER.md`.
- DECISIONS entries, including the correction in section 1.

## 7. Not claimed

No real booster is shown to land or be caught.

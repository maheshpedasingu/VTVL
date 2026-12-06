# Phase RB: 6-DoF booster recovery with aerodynamic steering (specification)

**Status: APPROVED as written (2026-11-28, Mahesh Pedasingu). Built in increments RB-a, RB-b, RB-c (RB-12).**
Direction RA-D1 (approved 2026-11-28): "Re-size, then 6-DoF". Phase A closed (RA-C1) with the
finding that re-sizing alone, within the entry-burn-only 3-DoF guidance, gives no robust recovery
(`docs/reports/RA_RESIZE_RESTAGE.md`). This phase is the study proposed in section 9 of the P19–P21
closure report and corresponds to roadmap Phase 25 (Part 1 §5) for the booster alone.

## 1. Question

Does aerodynamic steering after a shorter entry burn (grid fins, body angle of attack), with
attitude dynamics and engine gimbal, let the booster reach the approach gate within all the
approved limits, and with how much margin? If it does, for which vehicles: today's baseline, the
Phase A near misses, or neither?

## 2. What stays fixed

- The approach gate, its tolerances, the S-08 geometry, the limits (q 60 kPa, 4 g, heating
  1 MW/m^2), the P21 feasibility test and the dispersion model and seed. **No criterion is weakened.**
- The ascent baseline (Phase 18c) and every Phase A candidate file: RB starts from their computed
  separation states and does not re-fly or re-size anything.
- The 3-DoF recovery code (P19–P21) stays as it is; RB is a new simulation, verified against it.
- E4-A1: this 6-DoF simulation integrates with **fixed-step RK4** (no change requested).

## 3. Proposed decisions

| ID | Proposal | Status |
| --- | --- | --- |
| RB-01 | **Scope: the booster alone**, from a given separation state, to the approach gate. No capture (H3–H5 stay with roadmap Phase 26), no ship, no multi-vehicle executive. This lets RB run before roadmap Phases 23 and 24; the roadmap row 25 dependency on 24 is amended for the booster-alone study only. | Approved |
| RB-02 | **Rigid body**: 6-DoF quaternion dynamics, inertia and centre of mass varying with propellant, reusing the hop's rigid-body and mass-property models (`src/world`) where they apply; round rotating Earth, the same gravity and atmosphere as the 3-DoF recovery. | Approved |
| RB-03 | **Body aerodynamics**: axial and normal force and pitching moment against Mach and angle of attack, as tables, centre of pressure against the centre of mass. **All table values UNRESOLVED placeholders**, derived and labelled, with a sensitivity study on each (Part 3 §1.2). | Approved |
| RB-04 | **Grid fins**: four fins, normal force proportional to local angle of attack up to stall, Mach correction, hinge moment, deflection and rate limits, actuator lag. Size, limits and coefficients **UNRESOLVED placeholders** (Part 3 §1.2). | Approved |
| RB-05 | **Engine gimbal**: deflection and rate limits and actuator dynamics from the Phase 6 model; the engine fractions, throttle range and 4 g cap of P19 unchanged. | Approved |
| RB-06 | **Guidance**: the approved P19 flip and boostback and the P20 entry burn, ending earlier; then a new aerodynamic divert (angle-of-attack command from the existing impact predictor); then the approved ZEM/ZEV landing to the gate with gimbal. Truth-fed, as P19–P21 (navigation stays with a later phase; flagged). | Approved |
| RB-07 | **Control**: an attitude controller (fins in the atmosphere, gimbal when an engine is lit, cold-gas RCS outside the atmosphere with UNRESOLVED thrust); gains documented and tested. | Approved |
| RB-08 | **Verification**: (a) with fins fixed, angle of attack held at zero and attitude ideal, RB reproduces the 3-DoF recovery of the same case (tolerance to be measured and recorded, as P22-04); (b) an independent Python reference of the new forces and moments; (c) closed-form checks of the rigid-body motion; (d) a time-step convergence study (RK4). | Approved |
| RB-09 | **Cases**: the baseline vehicle and the Phase A near misses R1800_S750 (run 2), R1400_S1250 (run 2) and R2200_S500 (run 1, still a valid vehicle), to both sites; then the P21 grid of entry fraction and q limit, and 100-case dispersions of any feasible case. | Approved |
| RB-10 | **Outputs**: a report with every case, its outcome and reason, and the margin to each limit; the preview page shows the computed result, never a fabricated catch. | Approved |
| RB-11 | **Exit**: feasible and robust for a vehicle: proposed as the recovery baseline (separate approval), and Phase 26 (capture) may be specified. Not feasible: the report says why, and the remaining levers (lift, an optimised guidance, a different landing-engine arrangement, a different mission) are listed for the owner. | Approved |
| RB-12 | **Staging**: built in increments, each with its own tests and an owner check-in: RB-a rigid body and aerodynamics with RB-08(a) and (c); RB-b fins, gimbal and controller; RB-c the divert guidance and the cases. | Approved |

## 4. Unresolved items the owner should know about

- Every aerodynamic and fin value (RB-03, RB-04) is a placeholder with no test data: a feasible
  result will depend on them, and the sensitivity studies will say by how much.
- RCS thrust, actuator limits and controller gains are design choices, not physical facts.
- Truth-fed guidance (decision #31) remains optimistic.
- The roadmap dependency amendment in RB-01.

## 5. Not claimed

A feasible RB result shows the approach gate is reachable in a 6-DoF simulation with placeholder
aerodynamics. It is not a capture, not a validated vehicle, and says nothing about any real booster.

## 6. Amendment RB-06-A1 (2026-12-06; owner's "Make them defaults (Recommended)")

From `docs/reports/DC3_GLIDE_PREDICTOR_STUDY.md`. The guided 6-DoF flight (RB-c) changes in two ways.

- **G-A1, the glide predictor.** It applies the 6-DoF body force law on the commanded glide axis: the axial force
  along the tilted axis plus the normal force, so the side force is about (CNa − CA)·α, not CNa·α. It also applies
  the grid-fin force that trims the normal force's moment, −N·(x_cp − x_cg)/(x_fin − x_cg).
  (`Glide::body_force_predictor`, default true.)
- **G-A2, the attitude controller.** Throughout the guided flight it cancels the modelled aerodynamic moment, so the
  vehicle holds the commanded angle of attack.
  - Without it, the PD loop leaves a steady error of M_aero/(I·ωn²).
  - The controller knows the aerodynamics exactly (a placeholder).
  - `Glide::aero_feedforward` (default true) switches on `Actuation::aero_feedforward`.
  - The RB-b controlled replays keep `Actuation`'s own default, which is off.
- **Reproducing RB-c.** `--glide6-original` turns both off and reproduces RB-c exactly. The reports written before
  this date were flown that way.

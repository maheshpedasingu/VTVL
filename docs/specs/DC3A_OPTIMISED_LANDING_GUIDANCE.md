# DC-3a: optimised landing guidance for the booster (specification)

**Status: APPROVED (2026-12-03; answers "Two stages, as proposed (Recommended)", "Six H2 cells + 2 diagnostics
(Recommended)", "Accept as UNRESOLVED placeholders (Recommended)"). Stage 1 done (report
`docs/reports/DC3A_LANDING_OPTIMISATION.md`); amendment DC3a-A1 APPROVED; stage 2 approved with two of nine engines
at minimum throttle 0.30 and tracking the plan without re-solving it (DC3a-A3), not started.** Owner's direction
of 2026-12-03: "Optimised landing guidance study (Recommended)", lever 3 of the RB-c report (section 5), so that DC-3
(the booster catch end to end) and DC-7 (the whole mission, two catches) can go ahead if a return is feasible. Analysis of hypothetical vehicles
(E3); every new value is an UNRESOLVED placeholder. Reaching the approach gate is not capture.

## 1. The question

Can a landing burn **planned by optimisation** (the whole burn at once, inside the engines' throttle range), instead
of the approved ignition search and ZEM/ZEV law, bring the booster from where its guided 6-DoF return stands to the
S-08 approach gate within every approved limit? For which of the cases already flown?

## 2. Why this lever, and what it can and cannot answer

- **Six cells pass everything up to the landing.** In DC-2, R2200_S500 run 1 at the downrange site with two or three
  of nine engines (fraction 0.222 or 0.333) and any minimum throttle (0.40, 0.30, 0.20) completes the entry within
  H2 (59.90 kPa) with 22.9 t left, and fails only on landing timing: "no landing ignition reaches the gate; impact
  356 m". Their thrust-to-weight at minimum throttle is 1.27 to 3.82 (gate and dry mass): the booster **cannot
  hover**, so the gate must be reached at the end of a burn that never throttles below the minimum. The approved law
  (a fixed ignition searched on a grid, then ZEM/ZEV, which asks for less and less thrust near the end) cannot do
  that: it saturates at the minimum and overshoots, about 11 m low and falling 16 m/s in the RB-c diagnosis.
- **An optimised burn handles the minimum throttle by construction**: it chooses ignition time, throttle and
  direction together, and either finds a burn that ends in the gate box or reports that none exists. A "none" from an
  optimiser that has been checked is a stronger finding than the grid search's.
- **It cannot fix the entry.** Every other cell of RB-c and DC-2 breaks H2 (61.2 to 158 kPa) before the landing; a
  landing guidance does not change that. Those cells are out of scope under H2 (section 4, DC3a-05).

## 3. What stays fixed

- The approach gate and its box (S-08: 200 m, 100 m above the catch point; ≤ 5 m horizontal, |v_up| ≤ 5 m/s, ≤ 2 m/s
  horizontal), H2 (60 kPa), 4 g, the 10 deg/s turn rate, the vehicles, Phase B's 6-DoF model and its entry burn and
  glide, the engine arrangements of DC-2. **No criterion is weakened.**
- E4-A1: the 6-DoF flight keeps fixed-step RK4.
- The approved 3-DoF and 6-DoF code stays as it is; the optimised landing is new code, off unless selected.

## 4. Proposed decisions

| ID | Proposal |
| --- | --- |
| DC3a-01 | **Scope: the booster's landing only**, from the 6-DoF state where the approved guidance starts its landing (after the glide) to the approach gate. No capture (that is DC-3), no entry change. |
| DC3a-02 | **Two stages, the second only if the first finds a burn.** Stage 1 (planning): from each case's 6-DoF state at the start of the landing, solve the optimal burn offline and say whether one exists, and with how much propellant to spare. Stage 2 (flight): fly it in the 6-DoF model with the attitude control tracking the planned thrust direction and the plan re-solved during the burn, and check the gate there. Stage 2 gets its own check-in. |
| DC3a-03 | **The problem** (3-DoF point mass, round rotating Earth as in the 3-DoF recovery, drag included): minimise the propellant used, free burn time, subject to the thrust between the minimum and the maximum of the case's arrangement, the thrust direction within a cone about the local vertical (placeholder 30 deg, UNRESOLVED; the turn rate checked on the result), staying above a glide-slope cone toward the gate (placeholder 5 deg above the horizontal, UNRESOLVED, no flight below the gate's surroundings), the propellant reserve of the approved rule kept, and ending inside the gate box. The ignition is the start of the plan (a coast before it is allowed). |
| DC3a-04 | **The method: direct collocation with SciPy only** (no new dependency): the burn split into N intervals (placeholder N = 40, refined to check convergence), the dynamics as trapezoidal defect constraints, solved by SciPy's `trust-constr` (SLSQP as a cross-check), started from several first guesses (a constant-deceleration burn at several ignition heights). The result is replayed by an independent integration (SciPy `solve_ivp`, DOP853) of the planned throttle and direction, which must end inside the gate box. |
| DC3a-05 | **The cases.** Under H2: the six DC-2 cells of section 2 (R2200_S500 run 1, downrange, 2 or 3 engines, minimum 0.40, 0.30, 0.20). As a diagnostic only, labelled outside H2 and never counted as success: the RB-c cells that reached the descent above H2 (R1800_S750 at 100 kPa, R2200_S500 at 80 kPa, downrange). Nothing else without approval. |
| DC3a-06 | **Success** is the approved one: the gate box reached with every limit kept (H2 already met by the entry; 4 g; turn rate; reserve), **in the 6-DoF flight of stage 2**. A stage-1 plan alone is reported as "a burn exists", not as success. |
| DC3a-07 | **Verification.** (a) A one-dimensional vertical landing with constant gravity and no drag, whose fuel-optimal burn is known in closed form (full thrust from the exact ignition height, or the minimum-throttle limit), reproduced within 0.1 % of propellant and 0.5 m of ignition height. (b) Mesh refinement: N, 2N and 4N change the propellant by under 0.5 %. (c) The independent replay of every plan ends in the gate box. (d) An infeasible case (too little propellant) is reported as infeasible from every first guess, with the constraint that blocks it. (e) Determinism. (f) The approved landing is unchanged when the option is off (RB-c and DC-2 reproduced). |
| DC3a-08 | **What is reported per case.** A burn exists or not, and the binding constraint if not. Ignition height and time, burn time, throttle profile (how long at the minimum), propellant used and left, the end state against the gate box, peak tilt and turn rate. For stage 2, the 6-DoF outcome against the gate. |
| DC3a-09 | **Stop rule.** If no case under H2 has a burn in stage 1, the report says so with the binding constraint per case, and stage 2 is not built. If one does, its arrangement is proposed to the owner as the booster's landing-engine placeholder, and DC1-D1 (the catch's 0.30 minimum, 10 % fraction) is reconciled with it, before DC-3. |

## 5. Fundamental issues stated now (directive section 10)

1. **No hover means no margin for waiting.** With thrust-to-weight above 1 at the minimum throttle, the booster
   reaches the gate only at the end of a burn timed to the second; any delay ends low and falling. Stage 2 must show
   the plan survives the 6-DoF flight (attitude lag, re-planning; correction 2026-12-03: the 6-DoF model has no throttle lag, the thrust follows the command within one control period, so "throttle lag 0.2 s" written here before was wrong), not only stage 1.
2. **The gate hands over to a capture designed for a different engine setting.** DC-1's booster capture assumes one
   10 % landing fraction with a 0.30 minimum (DC1-D1), so that it can hover; the six cells use 22 or 33 % and a
   minimum of 0.20 to 0.40. If a cell works here, the capture has to be reconciled before DC-3 (DC3a-09).
3. **The guidance is still truth-fed** (E6 note): it uses the true state, like every guidance in `vtvl_orbit`. This is
   analysis, not flight software.

## 6. Expected result, stated before running (to be checked, not assumed)

With 22.9 t left and a minimum thrust-to-weight of 1.3 to 3.8, a burn to the gate is physically possible if the
booster can start it high enough; an optimiser should find one for the lower minimum throttles (0.20, 0.30) and may
not for 0.40 with three engines (the highest minimum thrust). This is an expectation, not a result.

## 7. Deliverables

- `python/vtvl/landing_opt.py` (stage 1: the collocation planner, the cases, the replay), its tests
  (`python/tests/test_landing_opt.py`, DC3a-07), and the report `docs/reports/DC3A_LANDING_OPTIMISATION.md`.
- Stage 2, only after the stage-1 check-in: the 6-DoF flight with the planned burn, in C++ alongside
  `booster6dof_guided`, with its tests.
- DECISIONS.md entries; the spec amended only with the owner's approval.

## 8. Not claimed

No real booster is shown to land or be caught. A burn found here is a property of placeholder vehicles, engines and
limits, flown with true-state guidance.

## 9. Amendments

**DC3a-A1 (APPROVED 2026-12-03, answer "Approve DC3a-A1 (Recommended)"): how stage 1 was carried out, where it
departs from sections 4 and 5 as written.**
1. The plan ends inside a planning box of half the S-08 box (new placeholder, UNRESOLVED); the replay is checked
   against the full box.
2. Ignition is at a sample of the flown 6-DoF glide (no 3-DoF coast before it), screened 2 s apart with N = 20,
   the window's edges then resolved at the track's 0.5 s; the reported plan is solved at N = 40.
3. The turn rate (10 deg/s) is a constraint, including from the body axis at ignition; the glide-slope cone's apex
   is at the bottom of the gate box and it applies to every node but the last.
4. The controls are the throttle and two tilt angles from the gate's vertical.
5. Both the minimum throttle and 4 g are hard limits (the approved thrust law's cut below the minimum throttle at
   4 g is not used).
6. DC3a-07(a)'s reference is "minimum, then full thrust" (the engine is lit from the start); checked: propellant
   0.1 %, burn time 0.5 %, the switch within two intervals.
7. Infeasibility: two one-dimensional bounds prove a start too low or too high; otherwise "not found (solver)",
   which is not a proof.
8. DC3a-07(b): 4N run on one cell only (cost); the 0.5 % criterion is not met by two cells (0.78 % and 0.98 % at 2N),
   reported, not hidden. The trust-constr cross-check stops at its evaluation limit in every cell: it confirms
   feasibility, not the optimum. Accepted (answer "Accept, report the 2N value (Recommended)"): the propellant is
   reported at 2N and treated as uncertain by about 1 %.

**DC3a-A2 (APPROVED 2026-12-03, answer "2 engines, min 0.30 (Recommended)"): stage 2 flies two of nine engines
(landing fraction 2/9) at minimum throttle 0.30 (DC-2 cell N2_t0.30), as the booster's landing-engine placeholder
(UNRESOLVED). DC1-D1 (the capture's 10 % fraction, 0.30 minimum) is still to be reconciled before DC-3 (DC3a-09).**

**DC3a-A3 (APPROVED 2026-12-03, answer "Track the plan, no re-solve (Recommended)"): stage 2 does not re-solve the
plan in flight.** Fundamental issue stated first: the C++ code has no optimiser and no solver library is available
(Stage 1 used SciPy). Stage 2 therefore flies the stage-1 plan (planned once in Python, passed to the C++ program
as a file): the 6-DoF attitude control follows the planned thrust direction and the throttle follows the planned
throttle, with a feedback correction on the deviation from the planned trajectory (its gains UNRESOLVED
placeholders, proposed with the stage-2 design). DC3a-02's "re-solved during the burn" is replaced by this; a C++
solver is not proposed.

**DC3a-CLOSE (2026-12-04, "Close DC-3a, move on (Recommended)"): DC-3a is closed without a feasible booster
return.** For two of nine engines at 0.30 under the current placeholders:
- a burn exists as a point-mass plan (stage 1);
- that plan misses in 6-DoF because it has no normal force (stage 2);
- with the 6-DoF aerodynamics and a 10° angle-of-attack limit, it reaches at best about 185 m from the gate
  (stage 2b);
- aiming the entry burn makes the miss worse (stage 2c).

DC-3 and DC-7 remain BLOCKED. The levers still open are recorded in `docs/reports/DC3A_STAGE2C_ENTRY_AIM.md`,
section 4 (continuous entry cutoff with cross-track aim; more glide authority). Nothing was decided on them.

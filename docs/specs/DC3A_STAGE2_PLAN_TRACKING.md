# DC-3a stage 2: the planned landing burn flown in 6-DoF (specification)

**Status: APPROVED (2026-12-03; answers "Both plans, margins as proposed (Recommended)", "wp 0.5, ζp 0.8
(Recommended)", "Approve S2-01, S2-04 to S2-07 (Recommended)"). Built and flown; no flight reaches the gate. A
fundamental issue was found (the plan has no aerodynamic normal force): `docs/reports/DC3A_STAGE2_TRACKING.md`.
S2-02 as built takes the feed-forward at the middle of each 0.02 s control period.** Follows DC-3a stage 1
(`docs/specs/DC3A_OPTIMISED_LANDING_GUIDANCE.md`, `docs/reports/DC3A_LANDING_OPTIMISATION.md`) and its check-in:
- DC3a-A2: two of nine engines at minimum throttle 0.30;
- DC3a-A3: track the plan, with no re-solve in flight.

This is analysis of hypothetical vehicles (E3). Every new value is an UNRESOLVED placeholder. Reaching the approach
gate is not capture.

## 1. The question

Does the stage-1 burn still reach the approach gate when the 6-DoF booster flies it? That means the rigid body,
the RB-b attitude controller, the gimbal, the grid fins and RCS, all within every approved limit. This is the
success test of DC3a-06.

## 2. Fundamental issues, stated before the design

1. **The plan has no headroom.** Every stage-1 plan rides every limit at once:
   - the throttle is bang-bang between its minimum and the 4 g limit;
   - the thrust is on its 30° cone;
   - the direction turns at 10 °/s.

   So a feedback correction cannot push in the needed direction for most of the burn. At the minimum throttle it
   cannot ask for less thrust; at 4 g it cannot ask for more; on the cone it cannot tilt further. A plan flown
   exactly as planned is likely to miss by whatever the 6-DoF flight loses.
2. **The attitude lags the plan's turns.** The RB-b controller is proportional-derivative on the attitude error, with
   no rate feed-forward (wn 1.5 rad/s, ζ 0.8). Following a 10 °/s turn, it lags by about 2ζ/wn × 10 °/s ≈ 11°. The
   thrust follows the body axis, so the thrust direction lags too. In RB-c this lag acted on the ZEM/ZEV burn as
   well.
3. **No throttle lag.** The 6-DoF model sets the thrust within one 0.02 s control period. (The DC-3a spec said 0.2 s
   before; that was wrong and is corrected there.)
4. **The guidance is truth-fed** (E6), as before.

Issues 1 and 2 are why S2-03 proposes planning with margins kept back for the feedback.

## 3. What stays fixed

- The S-08 gate box, H2, 4 g, the 10 °/s turn rate, the 30° cone.
- The vehicles and the RB 6-DoF model with its controller and actuators.
- The glide, flown unchanged up to the ignition. E4-A1: fixed-step RK4.
- The approved landing (ZEM/ZEV) is unchanged when the new option is off.

## 4. Proposed decisions

| ID | Proposal |
| --- | --- |
| S2-01 | **Interface.** New option `vtvl_orbit recover ... --guided6 --landing-plan FILE`, off by default. FILE is a CSV written by `landing_opt.py` with these columns: t; ECI r, v, m; thrust F. The guided return flies its glide unchanged up to the plan's first time, which must be a glide time; the plan is refused if the glide's own ignition comes first or if the plan starts before the glide. From that time the landing burn tracks the plan (S2-02) to its last time, where the S-08 gate is checked. The JSON reports the state at ignition against the plan's first state, and the tracking error. |
| S2-02 | **Tracking law** (in ECI, the plan interpolated linearly): a_cmd = F_plan/m_plan + Kp (r_plan − r) + Kd (v_plan − v). The thrust direction is a_cmd's, limited to the 30° cone about the gate's vertical, then turned toward at most 10 °/s (the existing `turn`). The magnitude goes to the model as the commanded acceleration; the model clamps it to the throttle range and 4 g. Gains: Kp = wp², Kd = 2 ζp wp, with **wp = 0.5 rad/s and ζp = 0.8** (UNRESOLVED; a third of the attitude bandwidth). |
| S2-03 | **Two plans per case.** (a) The stage-1 plan as approved: a diagnostic of what the 6-DoF flight loses. (b) A **margin plan**, solved by `landing_opt.py` with limits held back for the feedback: cone 25° (of 30), turn rate 6 °/s (of 10), thrust acceleration 3.6 g (of 4), throttle between 0.35 and 0.95 (of 0.30 to 1.0). All of these are UNRESOLVED. The flown limits stay the approved ones. If no margin plan exists, the report says so, and the margins are not relaxed without approval. |
| S2-04 | **Cases.** N2_t0.30 only (DC3a-A2): the best ignition of the window plus two others, one near each end of the window, each with plans (a) and (b). |
| S2-05 | **Success** (DC3a-06): the full S-08 gate box at the plan's end time, the entry COMPLETE (H2), 4 g by the model, and the commanded turn rate ≤ 10 °/s. Also reported: the peak attitude error and the actuator saturation times. |
| S2-06 | **Verification.** (a) With the option off, the RB-c and DC-2 runs are reproduced exactly (existing tests unchanged). (b) The 6-DoF state at the plan's first time equals the plan's first state to 1e-6 m and 1e-6 m/s (the same glide). (c) Point-mass check: with the attitude held exactly on command and zero gains, the C++ tracking reproduces the Python replay of the plan (DC3a-07c) within 1 m and 0.1 m/s at the gate. (d) Convergence: in the same point-mass mode, a start 20 m and 2 m/s off the plan reaches the box with the gains on and misses with them off. (e) Determinism. C++ unit tests plus a Python test against `landing_opt.replay`. |
| S2-07 | **Reporting.** `docs/reports/DC3A_STAGE2_TRACKING.md`: per case and plan, the gate values against the box, the propellant left, the peak tracking error, the attitude error, saturation, and the commanded turn rate. If a case reaches the gate, the next step is DC-3, which needs the DC1-D1 reconciliation first. |

## 5. Deliverables

- C++:
  - `src/orbit/booster6dof_guided.cpp/.hpp` (the plan option and the tracking law; nothing else changed);
  - `src/apps/vtvl_orbit.cpp` (`--landing-plan`);
  - `tests/unit/` tests for S2-06 (b) to (e).
- Python:
  - `landing_opt.py`: writing the plan CSV, the margin limits, a stage-2 driver;
  - its tests.
- Report, DECISIONS entries, and this spec amended only with the owner's approval.

## 6. Not claimed

No real booster is shown to land or be caught. Reaching the approach gate in 6-DoF with true-state guidance is a
property of placeholder vehicles, actuators and limits.

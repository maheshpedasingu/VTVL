# DC-3: the booster catch, closed without a feasible return (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).**

> **Superseded in part (2026-12-06).** DC-3 was reopened. `docs/reports/DC3_GLIDE_PREDICTOR_STUDY.md` found three
> modelling errors in the glide and a bug that put the planner's site 160 m from the flown one for N2_t0.30_cut. With
> those fixed, a return reaches the approach gate. This report is kept as the record of the model as it was
> (`--glide6-original`).
- Owner's decisions of 2026-12-04/05:
  - "Verified close-out (Recommended)" for the 4-day plan;
  - "Exact entry cutoff + sideways aim (Recommended)" as the last booster attempt;
  - then "Close DC-3, go to close-out (Recommended)".
- Every value is an UNRESOLVED placeholder.

## 1. Answer

**No booster return reaches the S-08 approach gate under the current placeholders, so DC-3 (the booster catch end
to end) is closed as infeasible, and DC-7 runs with the booster stated as blocked.**

## 2. The last attempt (day 1, 2026-12-05): an exact entry cutoff

The cell is N2_t0.30: two of nine engines at minimum throttle 0.30 (DC3a-A2), R2200_S500 run 1, the downrange site,
H2 60 kPa.

| Entry stop test every | Peak q | Propellant after the entry | Glide's ground miss | Where the miss lies |
| --- | --- | --- | --- | --- |
| 0.1 s (approved RB-c) | 59.90 kPa | 22.85 t | 356 m | along the track, short |
| 0.05 s | 59.98 kPa | 22.97 t | 152 m | |
| 0.02 s | 59.98 kPa | 22.97 t | 152 m | about 300 m short of the tower at the end of the track, 6 m across |

- **The 0.1 s stop check caused about 200 m of the miss.** This confirms the inference in the DC-3a stage 2c report,
  now measured. A finer check converges by 0.05 s.
- **The landing burn still cannot reach the gate.** It was planned with the 6-DoF aerodynamics and the angle of
  attack held to 10° above 2 kPa (stage 2b's planner).
  - The closest-miss diagnostic over the window (ignition 1.3 to 2.8 km above the gate) gets no nearer than
    **141 m**, at 1.9 km, with 2.9 t left.
  - The screening found no burn at any of the 33 samples tried: 31 not found by the solver, 2 proven too low. It was
    stopped by the session at 2.35 km above the gate, before its last samples; the closest-miss diagnostic covers
    the rest.
- **Sideways aim cannot help.** The miss is along the track, and only 6 m across.
- **Landing farther along the track would break H2.** It needs less entry deceleration, and the burn already stops
  at the first moment the predicted peak is within 60 kPa.

## 3. The whole evidence for DC-3

| Step | Result |
| --- | --- |
| Phase RA (re-size, re-stage) | no robust recovery |
| Phase RB (6-DoF booster, grid fins, gimbal, RCS), 105 runs | none feasible: entry q over H2, or the landing engines' minimum thrust |
| DC-2 (72 landing-engine arrangements) | none feasible; 6 cells pass the entry within H2, then miss the landing |
| DC-3a stage 1 (optimised burn, point mass) | a burn exists for 5 of 6 cells |
| DC-3a stage 2 (that burn flown in 6-DoF) | misses by 75 to 423 m or loses control: the plan has no aerodynamic normal force |
| DC-3a stage 2b (planner with the 6-DoF aerodynamics, 10° limit) | no burn; closest 185 m |
| DC-3a stage 2c (aiming the entry burn) | worse: 3.8 to 5.2 km |
| Day 1 (exact entry cutoff) | glide miss 152 m; closest 141 m; no burn |

## 4. What was not tried (recorded for future work, not decided)

1. **Defining the downrange tower's position from the 6-DoF return.** The site is now where a 3-DoF version of the
   burned trajectory lands. Placing the tower where the 6-DoF return comes down would move the target to the
   vehicle, a placeholder choice rather than a guidance result. Offered on day 1; not chosen.
2. **More glide authority:** the fin area or limit placeholders, or the trim fraction (0.9).
3. **Reconciling the tower's capture (DC1-D1)** with a booster that cannot hover. Needed only once a return reaches
   the gate.

## 5. Code left in place (all off by default)

- `--landing-plan`, `--landing-plan-gains`, `--landing-plan-ideal`, `--entry-aim` (`vtvl_orbit recover --guided6`).
- `landing_opt.py` with `--aero`, `--stage2`, `--stage2-case`, and the case `N2_t0.30_cut`, whose
  `guidance_dt_s = 0.02` overrides the approved `[guidance] dt_s` only for that case.
- No approved default changed.

## 6. Not claimed

No real booster is shown to land, to be caught, or to be unable to.

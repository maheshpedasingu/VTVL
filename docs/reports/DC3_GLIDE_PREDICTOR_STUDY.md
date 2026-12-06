# DC-3 reopened: the glide predictor, and a landing burn that nearly reaches the gate (study report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3). A STUDY: nothing here is adopted.**
- Owner's decisions of 2026-12-05: "Booster return: reopen DC-3", "More glide authority (Recommended)", then "Find and
  fix the predictor error (Recommended)".
- The case is DC-3's closest: N2_t0.30_cut (R2200_S500 run 1, the downrange site, H2 60 kPa, two of nine engines at
  minimum throttle 0.30, the entry's stop test every 0.02 s).
- Every value is an UNRESOLVED placeholder.

## 1. Answer

The glide missed by 152 m because of three modelling errors in how it was guided. A separate bug in the landing-burn
planner made it aim 160 m from the site the flight was going to.

With all four corrected (all off by default, none adopted):
- the glide's ground impact is **0.13 m** from the site (it was 152 m);
- the landing burn is found over a window of 2.68 to 1.04 km above the gate (DC-3 found none before);
- the best burn, flown in full 6-DoF with tracking, ends **1.1 m** from the gate horizontally, 0.1 m/s sideways and
  3.1 m/s down: all inside the box. It is **5.3 m low against a 5 m limit**, so **the gate is still missed, by
  0.3 m**. 7.26 t of propellant is left.

This is the first DC-3 return to come near the gate. It is not a pass. DC-3 stays infeasible until a flight meets
every gate criterion.

## 2. What was wrong

### 2.1 The predictor counted twice the lift (G-A1, part 1)

**The fault.** The glide predictor modelled the lift as `qS·CNa·α`, perpendicular to the air velocity.

**What the 6-DoF body actually gets.** The body's axial force acts along its tilted axis, so part of it opposes the
lift. The side force is `qS(CNa·α·cos α − CA·sin α)`, which is about `(CNa − CA)·α`. With the placeholders CNa = 2
and CA = 1, that is half of what the predictor assumed. The drag is also slightly larger: `qS(CA·cos α + CNa·α·sin α)`.

**How it was checked.**
- Derived from the 6-DoF force law (`booster6dof.hpp`).
- Confirmed independently in Python:
  - at 0.5°, the side force is 0.00873 against the predictor's 0.01745 (per unit qS);
  - at 10°, it is 0.170 against 0.349.

### 2.2 The predictor ignored the grid-fin force (G-A1, part 2)

**The fault.** To hold an angle of attack against the restoring moment, the fins push sideways *against* the lift:
`F_fin = −N·(x_cp − x_cg)/(x_fin − x_cg)`. With x_cp 38.5 m, x_fin 66 m and x_cg near 25 m, this removes about a
third of the normal force. The predictor did not model it.

**The fix.** G-A1 uses the 6-DoF force law itself on the commanded glide axis, plus this trim force.

### 2.3 The vehicle flew about 70% of the commanded angle (G-A2)

**The fault.** The attitude controller is the approved PD law, `τ = I(ωn²e − 2ζωn·ω)`. It has no term for the
aerodynamic moment. Under that moment it holds a steady error of `M_aero/(I·ωn²)`.

**Measured.** At high dynamic pressure the vehicle flew 1.0° for a 1.47° command, and 2.7° for 4.1°.

**The fix.** G-A2 adds a feed-forward that cancels the modelled aerodynamic moment (perfect knowledge, a
placeholder). The flown angle then matches the command: 4.10° for 4.10°.

### 2.4 The planner aimed at the wrong site (a bug)

**The fault.** `landing_opt` asked the C++ for the downrange site without the case's overrides.
- The downrange site is where the 3-DoF burned return lands, so it depends on the entry's stop test.
- N2_t0.30_cut sets that test to 0.02 s (DC-3's day 1). The planner's site therefore lay **160 m west** of the site
  the 6-DoF flight used (0.2 m north).
- Every screening of this case since day 1 planned to that point, including the closure report's "closest 141 m".

**The fix.** The site call now gets exactly the flights' overrides (`case_overrides`, `case_site`). Other cases have
no stop-test override, so they are unchanged.

### 2.5 How it was found

A diagnostic log (`--glide6-log`, one row per glide update, off by default) recorded the predicted miss against the
command and the flown angle.
- **Before.** The predicted miss was nulled at every update, yet the next update found the vehicle short again. The
  shortfall grew with dynamic pressure (−3, −7, −12, −17 m per update). The command crept up to the 4.1° cap at
  3.5 km, and the last 12 s lost 150 m.
- **After.** The command is a steady 3.4°, and the predicted miss stays at zero from 41 km to the ground. The old
  predictor thought 0.55° was enough; the real lift per degree is about a sixth of what it assumed.

## 3. The glide, one change at a time

| Glide (same entry, same case) | Miss at the site |
| --- | --- |
| Approved (RB-c) | 152 m |
| Feed-forward only (G-A2) | 128 m |
| Force law only, no fin term | 120 m |
| Force law (no fin term) + feed-forward | 85 m |
| G-A1 complete (force law + fin term) | 45 m |
| **G-A1 + G-A2** | **0.13 m** |

- The flown peak q stays within H2: 59.80 kPa against 60 kPa.
- The cap is still 4.1° (0.9 of the fin trim); the glide uses 3.4° of it.
- The fins saturate for 25 s. This is not new: the approved run saturates for 21 s.

## 4. The landing burn (DC-3a stage 2b planner, 6-DoF aerodynamics)

| Glide | Site | Window above the gate | Best burn (point mass) |
| --- | --- | --- | --- |
| Approved | wrong (day 1) | none: closest 141 m | none |
| G-A1 + G-A2 | wrong | 2.37 to 1.76 km | 3.11 t left |
| Approved | corrected | 2.51 to 1.59 km | 3.78 t left, ignition 1.59 km; 10° angle-of-attack bound and minimum throttle binding |
| **G-A1 + G-A2** | **corrected** | **2.68 to 1.04 km** | **7.26 t left, ignition 1.04 km; an 8 s, nearly vertical burn (4° tilt, 2.6° gimbal needed)** |

**Verification of the best burn (G-A1 + G-A2, corrected site).**
- Feasible to 1.7e-10 (SLSQP, 40 nodes).
- 80 nodes: the propellant changes by +0.005 %, but that solve stopped at its iteration limit.
- The trust-constr cross-check did not converge (function-evaluation limit, violation 7.6e-4). This is stated, not
  hidden.
- The point-mass replay ends inside the box: 2.47 m off, 2.52 m low, 1.0 m/s sideways, 2.51 m/s down.

## 5. The burn flown in 6-DoF (stage 2: the plan tracked, S2-02 gains 0.5 rad/s and 0.8)

| Glide, site | Ignition | Horizontal / vertical position | Horizontal / vertical speed | Result |
| --- | --- | --- | --- | --- |
| G-A1 + G-A2, wrong site | 1.91 km | 135 m / 24 m | 31 / 4.8 m/s | missed (the plan ends 158 m from the flown gate) |
| Approved, corrected | 1.59 km | 25 m / 8.1 m | 26 / 15 m/s | missed |
| Approved, corrected | 2.51 km | 19 m / 51 m | 22 / 6.2 m/s | missed |
| G-A1 + G-A2, corrected | 2.68 km | 38 m / 13 m | 16 / 1.5 m/s | missed |
| **G-A1 + G-A2, corrected** | **1.04 km** | **1.1 m / 5.3 m low** | **0.1 / 3.1 m/s** | **missed by 0.3 m (vertical)** |

Limits: 5 m, 5 m, 2 m/s, 5 m/s.

**Where the 5.3 m comes from.** The plan minimises propellant, so it ends on the corner of its planning box (half the
S-08 box): 2.5 m low and 2.5 m/s down. The 6-DoF tracking adds another 2.8 m low.

**The margin plans.** Stage 2 also re-solves a margin plan for each ignition. The solver found none (not a proof).

**Further diagnostics.**
- **Wrong-site plan flown with perfect attitude** (`--landing-plan-ideal`): it follows itself to within 5 m and
  arrives at the right speeds, yet ends 158 m from the gate. This is how the site bug was found.
- **The approved glide's plans:** with a 10° angle of attack and a 29° tilt, the 6-DoF attitude lags the plan by
  about 11° early in the burn, then oscillates (5 to 32°).
- **Tried and rejected (G-A3): damping relative to the command's turn rate**, so the PD loop would not trail a 10°/s
  command. Applied to the tracked burn, it was worse: 171 m off, with the gimbal, fins and RCS saturated. It is
  removed from the code.

## 6. Code (all off by default; the approved behaviour is unchanged)

**C++**
- `--glide6-body-force`: `Glide::body_force_predictor` (G-A1).
- `--control6-aero-ff`: `Actuation::aero_feedforward` (G-A2).
- `--glide6-log FILE`: diagnostic.
- The JSON glide block reports `body_force_predictor`.

**Python**
- `landing_opt --glide-fix` passes both flags to every guided flight. The work item carries it, because a spawned
  worker (Windows) does not inherit the setting.

**The site fix (this one changes behaviour)**
- `landing_opt.case_overrides` and `case_site`: the site gets the case's overrides.
- This changes results only for N2_t0.30_cut.

**Checks**
- The approved glide, re-flown with the rebuilt binary, reproduces its miss to the last digit (151.97889071439502 m)
  and its propellant (22966.26118485289 kg).

**Tests**
- C++ (355 pass): `AeroFeedForwardCancelsTheModelledMomentAndIsOffByDefault` (the moment is cancelled to 1e-6, and the
  option is off by default).
- Python fast (448 passed, 2 skipped): `--glide-fix` is off by default and reaches every flight; the site and the
  flights share the case's overrides.
- The predictor itself is private to the C++. Its check is the closed loop: the predicted miss is held at zero and the
  flight lands 0.13 m from the site.

## 7. Open

- **The 0.3 m.** Options: a margin plan that the solver can find, a tighter vertical planning box, or tracking gains.
  Each is a separate decision.
- **The tower's capture of a booster that cannot hover (DC1-D1).** Needed only once a return reaches the gate.
- **The day-1 closure report's numbers for this case** were computed against the wrong site. They are superseded by
  this report if the site fix is approved.

## 8. Not claimed

No real booster is shown to land, to be caught, or to be unable to. The aerodynamic feed-forward assumes the
controller knows the vehicle's aerodynamics exactly.

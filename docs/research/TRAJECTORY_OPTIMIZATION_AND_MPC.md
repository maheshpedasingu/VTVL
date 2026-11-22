# Trajectory optimisation and MPC for the VTVL-H1 landing (Phase 8d research note)

Status: **Research and evaluation complete** (2026-11-22). Recommendations P8-12 to P8-14 are
**Proposed** and need the user's review (docs/DECISIONS.md). Nothing in this note changes the flight
software; the tools live in `python/vtvl/` (`pdg.py`, `pdg_evaluation.py`, `landing_3dof.py`).

As everywhere in this project, the results are about the **model**: the vehicle is hypothetical and
its engine, aerodynamic and leg data are placeholders (MATHEMATICAL_MODEL.md section 18). They show
how the guidance laws compare on this model, not how a real vehicle would fly.

## 1. Questions

1. How far is the current landing guidance (profile + feedback, decisions P7-06, P8-03) from the
   fuel-optimal landing from the same state?
2. Would a receding-horizon optimal guidance (model predictive control, MPC) be worth building into
   the flight software: how much propellant would it save, how robust is it, and how fast?

## 2. Background (sources checked 2026-11-22)

- **Fuel-optimal soft landing, 1-D.** Meditch (IEEE Trans. Automatic Control 9(4), 1964,
  doi:10.1109/TAC.1964.1105758) showed with Pontryagin's maximum principle that the minimum-fuel
  vertical soft landing is full thrust throughout, or free fall followed by full thrust. With an
  engine that must stay at or above a minimum thrust, the same argument gives minimum thrust then
  maximum thrust: one switch. This is the closed-form check used in section 4.
- **Convex powered-descent guidance.** Açıkmeşe and Ploen (J. Guidance, Control, and Dynamics 30(5),
  1353-1366, 2007, doi:10.2514/1.27553) posed the 3-D minimum-fuel landing, whose thrust lower bound
  makes it non-convex, as a second-order cone programme by relaxing the thrust bounds with a slack
  variable, and proved the relaxation exact ("lossless convexification"). Carson, Açıkmeşe and
  Blackmore (American Control Conference 2011) extended it to thrust-pointing constraints; Açıkmeşe,
  Carson and Blackmore (IEEE Trans. Control Systems Technology 21(6), 2104-2113, 2013,
  doi:10.1109/TCST.2012.2237346) gave the general result.
- **When the target cannot be reached.** Blackmore, Açıkmeşe and Scharf (J. Guidance, Control, and
  Dynamics 33(4), 1161-1171, 2010, doi:10.2514/1.47202): minimise the landing error first, then
  the fuel; the problem stays convex and always has a solution.
- **Flight demonstration.** JPL's G-FOLD (Guidance for Fuel-Optimal Large Diverts), built on these
  results, flew on Masten's Xombie VTVL rocket in 2013, computing diverts in flight (NASA/JPL news,
  2013-2014).
- **6-DoF and real time.** Successive convexification (Szmuk and Açıkmeşe, arXiv:1802.03827, 2018;
  Szmuk, Reynolds and Açıkmeşe, arXiv:1811.10803) solves the non-convex 6-DoF problem as a sequence
  of convex ones.
- **MPC.** Rawlings, Mayne and Diehl, *Model Predictive Control: Theory, Computation, and Design*,
  2nd ed., Nob Hill (2017; 2020 printing), for the theory. For landing reusable launchers,
  Zaragoza Prous, Grustan-Gutierrez and Felicetti (Aerospace 12(2), 111, 2025) study an MPC whose
  horizon shrinks to the touchdown, as here.

## 3. Method

### 3.1 The optimiser (`vtvl.pdg`)

3-DoF point mass, flat ground, uniform gravity, **no aerodynamics**, the engine model M-5 (thrust
T = eta mdot_max c - p A_e, mass flow (T + p A_e)/c), the formulation of Açıkmeşe and Ploen:
z = ln m, u = T/m, slack sigma >= |u|, thrust bounds linearised about a reference mass (iterated to
0.1 %), thrust within 15 deg of vertical, the engine's throttle slew as a thrust-rate limit, the
first interval within that limit of the current thrust, height >= the landing height, terminal
position and velocity (hard, or soft in the minimum-landing-error form). Zero-order-hold
transcription with N intervals, exact for the double integrator. Final time by golden-section search;
ignition time from apogee by scanning the coast time.

**Solver.** No second-order-cone solver is available offline (the project's Python dependencies are
NumPy, SciPy and Matplotlib), so the cone |u| <= sigma is replaced by d_k . u <= sigma for 128 unit
directions covering the thrust cone (an outer polyhedral approximation, every direction within
2.2 deg of a facet) and the problem is solved as a linear programme with SciPy's HiGHS. Afterwards
|u|/sigma is checked: it exceeds 1 by at most 0.07 % in every case here; the relaxation is tight
(sigma = |u| to 0.02 %).

### 3.2 The closed-loop comparison (`vtvl.landing_3dof`)

A 3-DoF plant: point mass with axial and cross-flow drag (model M-6, M-17) from the air-relative
velocity, the engine with its ignition delay, throttle slew and lag, and the thrust direction
following its command through a 0.25 s first-order lag (a stand-in for the attitude loop); perfect
navigation. Two guidance laws fly it from the same apogee state:

- **Current law:** a replica of `HopGuidance`'s landing (ignition test, profile + feedback vertical
  channel with integral, PD horizontal channel, tilt limits and slew, 5 m terminal phase). Checked
  against the C++ 6-DoF simulation with realistic sensors: same propellant to 0.25 % (282.2 kg vs
  281.5 kg) and the same touchdown time (24.76 s after apogee).
- **MPC:** ignition at the instant planned from apogee; then every 0.5 s the convex problem is solved
  again from the current state to a gate 5 m above the ground at 0.8 m/s (the same terminal phase as
  the current law follows), choosing the final time locally (the remaining time x 0.9, 1.0, 1.1, 1.25),
  with the soft terminal condition; a tracking loop around the plan (gains as the current law's).
  The plan keeps margins for the tracking loop: 90 % throttle and 10 deg tilt.

## 4. Verification

| Check | Result |
| --- | --- |
| 1-D landings (400 m at -40 m/s; 200 m at -20 m/s) against the one-switch optimum (rocket equation integrated by DOP853, two unknowns by root finding) | propellant within 0.002 % (N = 80) and 0.1 % (the outer cone lets thrust exceed T_max by 0.04 %); one switch min -> max at the same time |
| The plan flown open loop on the point mass (RK4, 1 ms) | lands within 0.05 m and 0.05 m/s of the target; propellant within 0.2 % |
| Constraints in the solution | tilt <= 15 deg; thrust within its bounds (0.2 %) and its rate limit (0.5 %, reference-mass linearisation) |
| Soft terminal condition | identical to the hard one when that is feasible; solvable (with a miss) when it is not |
| Replica of the current law | 0.25 % propellant, same touchdown time, as the C++ simulation |
| Tests (`python/tests/test_pdg.py`) and mutations | 5 tests; 7 mutations (cone spacing, pointing, rate limit, pressure term, soft slack sign, replica feed-forward, thrust upper bound) all detected |

## 5. Results

### 5.1 Propellant from apogee (still air, no drag on either side, `guided_landing.toml` seed 1)

| Landing | Propellant | vs current |
| --- | --- | --- |
| Current guidance (C++ 6-DoF, realistic sensors) | 290.8 kg (of which the 5 m terminal descent 67.0 kg) | - |
| Fuel-optimal to touchdown (full engine, 15 deg): coast 6.25 s, burn 9.3 s | 176.8 kg | -39 % |
| Fuel-optimal to the 5 m gate + the same constant-speed terminal descent | 176.3 + 72.0 = 248.3 kg | -15 % |
| The same, keeping feedback margins (90 % throttle, 10 deg tilt) | 200.1 + 71.5 = 271.6 kg | -7 % |

The optimum is the textbook one: coast as long as possible, then brake hard (a "suicide burn"). Most
of the gap to the current law is **margin, not inefficiency**: the slow terminal descent (a quarter
of the landing propellant), the 70 % design throttle (30 % kept for feedback) and the early ignition
that the design deceleration implies.

### 5.2 Closed loop and robustness (3-DoF, with drag; perfect navigation)

Touchdown limits: vertical <= 2 m/s, horizontal <= 1 m/s. Entries: (vertical / horizontal speed,
miss), propellant. "Unknown": the guidance law is not told.

| Case | Current law | MPC |
| --- | --- | --- |
| nominal | within (0.78 / 0.09 m/s, 0.22 m), 282.2 kg | within (0.61 / 0.02 m/s, 0.18 m), 274.3 kg (Linux); 293.6 kg on Windows (see below) |
| engine 90 % (unknown) | within (0.74 / 0.05 m/s, 0.13 m), 320.4 kg | **FAIL** (6.03 / 2.55 m/s, 1.04 m), 226.6 kg |
| engine 80 % (unknown) | within (0.82 / 0.14 m/s, 0.48 m), 326.5 kg | **FAIL** (2.27 / 0.63 m/s, 1.58 m), 319.3 kg |
| wind 6 m/s | within (0.79 / 0.13 m/s, 0.77 m), 282.0 kg | within (0.64 / 0.12 m/s, 0.40 m), 279.2 kg |
| wind 9 m/s | within (0.79 / 0.20 m/s, 1.64 m), 281.7 kg | within (0.76 / 0.26 m/s, 1.79 m), 286.6 kg |
| drag x1.5 | within (0.79 / 0.11 m/s, 0.26 m), 279.7 kg | within (0.76 / 0.08 m/s, 0.75 m), 280.0 kg |
| falling 5 m/s faster at apogee | within (0.78 / 0.09 m/s, 0.20 m), 282.4 kg | within (0.79 / 0.11 m/s, 1.02 m), 285.5 kg |
| 20 m farther downrange at apogee | within (0.79 / 0.15 m/s, 0.35 m), 282.4 kg | within (0.81 / 0.12 m/s, 1.12 m), 301.6 kg |

- The MPC's nominal propellant **depends on the platform**: 274.3 kg on Linux (SciPy 1.18.1), 293.6 kg
  on the user's Windows machine (found by the Phase 8d test there), against 282.2 kg for the current
  law on both (identical to 0.01 kg). The LP solver's numerics differ slightly between builds; the
  re-planning loop amplifies that into a different flight. So the MPC ranges from **saving 2.8 % to
  costing 4 %**: no reliable gain, far from the 7-15 % the optimiser promises, and a guidance law
  whose result depends on solver round-off would itself be a verification problem in flight.
  (The robustness table below is from Linux.) Four
  design problems had to be solved to get it to land at all, each a known MPC issue: the engine's
  start (delay and slew) must be in the plan; the plan must not use the actuator limits the tracking
  loop needs (top **and** bottom: a plan that sits on minimum thrust cannot be followed downward); a
  shrinking horizon with a hard terminal condition becomes infeasible and must not be "fixed" by
  re-timing blindly (the minimum-landing-error form fixes it); and the plan's final time must be
  re-chosen in flight.
- The MPC **fails** when the engine is weaker than it believes; the current law does not (its
  ignition test assumes only 70 % throttle and its integral removes the thrust error). Told the true
  thrust ratio (what the Phase 8c monitor measures 0.7 s into the burn), the MPC lands at 90 %
  (297.9 kg) but still not at 80 %: its ignition time, planned at apogee for the nominal engine, is
  too late.
- In the other disturbances the two are comparable; the MPC uses up to 7 % **more** after an apogee
  error (re-planning re-times the burn).

### 5.3 A cheaper saving: the terminal phase

The terminal phase costs 67 kg. With the current law and a lower or faster terminal descent:

| Terminal phase | 3-DoF: nominal / engine 80 % / wind 9 m/s | C++ 6-DoF, realistic sensors: still air (30 flights) / 6 m/s wind (20) |
| --- | --- | --- |
| 5 m at 0.8 m/s (current, P8-03) | 282.2 / 326.5 / 281.7 kg, all within | 30/30, 20/20 within (max horizontal 0.17 m/s) |
| 3 m at 0.8 m/s | 253.6 / 293.2 / 253.1 kg, all within | 30/30, 20/20 within; **+28.6 kg / +27.5 kg** left at touchdown; max horizontal 0.37 m/s |
| 3 m at 1.2 m/s | 240.5 / 282.1 / 240.2 kg, all within | 30/30, 20/20 within; **+41.7 kg / +39.8 kg**; max horizontal 0.55 m/s, vertical 1.20 m/s |
| 2 m at 1.5 m/s | 227.7 / 269.0 / 227.4 kg, all within (vertical up to 1.91 m/s: little margin) | not run |

This saves **10-15 % of the landing propellant**, more than the MPC ever saved, without new software,
at the price of smaller touchdown margins (horizontal 0.37-0.55 m/s against the 1.0 limit, from 0.17).
The 5 m was chosen (P8-03) to stop a navigation-in-the-loop attitude oscillation near hover; the C++
runs above show none at 3 m, but the change needs the user's decision and a fuller campaign
(dispersions, faults).

**Correction (decision review, 2026-11-22).** The fuller campaign changes the conclusion for the
faster options. C++ 6-DoF, realistic sensors, 90 flights per option: 30 still air, 20 at 6 m/s
wind, 20 at 9 m/s, 20 with a weak engine and high drag (`isp_scale = 0.9`, `cd_scale = 1.3`).
Worst values over all 90 flights; propellant is the mean usable propellant left at touchdown.

| Terminal phase | Within limits | Left at touchdown vs 5 m / 0.8 m/s | Worst vertical / horizontal | Max compression |
| --- | --- | --- | --- | --- |
| 5 m at 0.8 m/s (a) | 90/90 | - | 0.79 / 0.49 m/s | 0.102 m |
| 3 m at 0.8 m/s (b) | 90/90 | +27 to +34 kg | 0.78 / 0.79 m/s (weak engine) | 0.103 m |
| 3 m at 1.2 m/s (c) | 72/90 (2/20 weak engine) | +39 to +47 kg | 1.22 / 1.19 m/s | 0.128 m |
| 2 m at 1.5 m/s (d) | 70/90 (0/20 weak engine) | +50 to +60 kg | 1.83 / 1.75 m/s | 0.134 m |

So (c) and (d) are rejected, and (b) keeps every flight within limits but its horizontal margin
with the weak engine falls from 0.70 m/s to 0.21 m/s. Decision P8-13 (approved 2026-11-22): keep
(a) through Phase 9; revisit (b) afterwards against the criteria recorded in DECISIONS.md.

### 5.4 Computation (this sandbox's CPU, Python + HiGHS)

| Task | Time |
| --- | --- |
| One LP solve, N = 20 / 40 / 80 (2 reference-mass iterations) | 0.05 / 0.2-0.3 / 0.7 s (HiGHS itself about half) |
| One MPC re-plan (4 final times, N <= 20) | mean 0.13-0.15 s, max 0.24 s |
| Plan from apogee (coast scan x final-time search, N = 30) | 2-3 s |

A flight implementation would need an embedded convex solver in C++ (second-order cone or LP) with
bounded iteration counts, deterministic timing on the flight computer, and verification of its own;
none is in the project (dependency policy: no unnecessary dependencies).

## 6. Findings and recommendations

1. **Keep the current landing guidance in the flight software** (P8-12). On this vehicle and mission
   the optimal-control alternative saves little in practice (about 3 %) and is less robust to thrust
   errors; it would add an embedded solver and considerable complexity.
2. **Keep `vtvl.pdg` as an offline tool** (P8-14): a propellant lower bound for mission design (the
   39 % figure shows how much margin the design carries), and the basis for later work where it pays:
   large diverts (a landing-site change, the two-stage booster's return in Phase 11+), where
   fuel-optimal guidance has shown its value (G-FOLD).
3. **The cheaper saving is the terminal phase** (P8-13, for the user's decision): 3 m at 0.8 m/s
   (+28 kg) or 3 m at 1.2 m/s (+41 kg), both within limits in every C++ flight run so far.
4. If MPC is revisited: couple it to the fault monitor's thrust estimate (and re-plan the ignition
   with it), keep margins at both throttle limits, use the minimum-landing-error form, choose the
   final time in flight, and validate in the 6-DoF simulation with navigation in the loop.

## 7. Limitations

- 3-DoF throughout (no attitude dynamics in the optimiser; a first-order lag in the comparison plant);
  perfect navigation in the comparison; constant air density and pressure below 500 m.
- The optimiser has no drag (it would make the problem non-convex; successive convexification is the
  known remedy). Drag helps the landing here, so the optimum with drag would be a little lower.
- One mission (a 500 m hop returning about 50 m), one vehicle with placeholder data.
- The LP approximation of the thrust cone (0.07 % thrust excess) and the reference-mass
  linearisation (0.5 % in the rate limit) are small against the effects reported.

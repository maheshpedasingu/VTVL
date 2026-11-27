# Booster recovery investigation, Phases 19 to 21: closure report

**Status: CLOSED (2026-11-27), approved by Mahesh Pedasingu.**
**Finding: INFEASIBLE FOR THE CURRENT VEHICLE CONFIGURATION AND ENTRY-BURN-ONLY GUIDANCE.**

This finding is limited to what was studied: the sized vehicle (expansion_sized), a 3-DoF point
mass, the approved guidance (P19-04 to P19-14, P20-02, P20-05) and the hypothetical, UNRESOLVED
values below. **It does not show that booster recovery is infeasible in general**, nor for every
architecture: aerodynamic steering after the entry burn (grid fins, attitude control), lift, a
re-sized vehicle with its ascent re-flown, a different staging point, other landing-engine
arrangements or an optimised guidance were not studied (section 7).

Nothing has been deleted. Every model, test and configuration stays in the repository; every study
output is archived (section 8); failed and invalid experiments are kept and labelled. The validated
ascent baseline (Phase 18c) is unchanged.

## 1. What was asked

H1 (approved 2026-11-25): a 3-DoF booster return with point-mass dynamics, variable mass, boostback,
a rate-limited thrust reversal, drag, a landing burn to a numerically defined approach gate,
explicit success and failure conditions, an independent Python reference, cross-checks, regression
tests and sensitivity studies. Do not fabricate a recovery; compute the propellant; report
feasibility. Reaching the gate is not capture.

## 2. Capabilities: implemented, tested, verified, independently validated

The levels are the project's (L1 unit, L2 integration, L3 independent implementation, L4 analytical,
L5 convergence). **None of them is physical validation**: the vehicle, engines and aerodynamics are
placeholders with no test data.

| Capability | Implemented | Tested (L1/L2) | Verified (L4/L5) | Independently validated (L3, against the Python reference) |
| --- | --- | --- | --- | --- |
| Point-mass dynamics: J2, USSA-1976, drag on v_rel, Isp(p), variable mass, 4 g cap | yes | yes | short drop against sqrt(2h/g) within 0.1 % | replay of every C++ segment: 2e-8 m (descent), 1.3e-4 m (300 s flight), 1e-4 m with wind and denser air |
| Frames: pad ENU, tower/site frames, ECI-ECEF, Earth rotation | yes | yes (regression: closed-form WGS 84 pad, quarter turn, sidereal day, ground velocity at rest) | closed forms | Python frames (Bowring, independent) |
| Impact predictor, peak q, Sutton-Graves heating | yes | yes | short drop | Python predictor from the replayed boostback end: within 1 m |
| Thrust law (fractions of the computed liftoff thrust, throttle limits) | yes | yes | arithmetic | Python thrust law |
| Boostback predictor-corrector (horizontal, minimum-norm, upward-only loft) | yes | yes (turn-rate limit on every segment) | not applicable (guidance) | the flight it produces replays (the decisions are the C++'s) |
| Landing burn ZEM/ZEV and the ignition search | yes | yes (gate reached with every margin positive in a synthetic case) | no analytical check | replay; gate criteria re-evaluated in Python to 1e-8 |
| Approach-gate criteria with margins | yes | yes | arithmetic | Python criteria |
| Phase-gate feasibility predictions and aborts, zone and keep-out rules | yes | yes (in-zone, out-of-zone, no-propellant, keep-out) | no | replay |
| Downrange sites: natural impact (P20-01), burned trajectory (P21-01) | yes | yes | the site is its own natural impact (1e-3 m) | Python natural site (1e-7 deg); burned site: replay + Python predictor, 4.5 mm |
| Steered entry burn with the protected landing reserve (P20-02, P20-05) | yes | yes (tilt <= limit; stops exactly at the reserve, 1 kg) | no | replay |
| Wind and density dispersions; sampling | yes | yes (reproducible, bounded, positive, zero = nominal) | no | Python replay with wind/density |
| Studies: sweeps, 100-case dispersions, P21 trade | yes | smoke tests; bisection/scan logic tests | no | not applicable |

Not done: no numerical-convergence study (L5) was made for the recovery flights themselves (only the
ascent's Phase 18c convergence test exists); no physical validation of any kind.

## 3. The three concepts and their results

All with the nominal separation state of the ascent baseline: t = 157.25 s, booster 234.3 t
(135.0 t dry + **99.3 t reserve**), about 3.1 km/s inertial. Engines: boostback and entry 30 %,
landing 10 % (P19-13; was 3 %), of the computed liftoff-rated thrust 39.66 MN; throttle 0.40 to 1.0;
4 g; 10 deg/s.

### 3.1 Return to the launch site (Phase 19, 19b, 19c)

- The boostback runs dry after 46.8 s (99.3 t, ideal dv 1837 m/s) with the predicted impact
  391.5 km (horizontal-only; 397.7 km on the local axes) from the tower. Separation phase gate:
  abort; ABORT_FAILED, 386.5 km from the zone. Flown peak q 153 kPa.
- The 3 % landing thrust could not hover (T/W 0.90 at dry mass): superseded by 10 % (P19-13).
- Analysis with extra propellant (aborts off): horizontal-only +300 t completes the boostback (391 t),
  then the entry burn runs dry; minimum-norm vertical steering (P19-11) **dives** (85 % of the thrust
  downward) and flies into the ground with +300 t; upward-only loft (P19-14) saves 18 to 37 t but
  never engages with the reserve. No case returned.

*Correction 2026-11-27 (found in Phase 22; the text above is kept as written).* "386.5 km from the
zone" and "flown peak q 153 kPa" are the values of the first Phase 19 version (archive `sweeps/`,
commit 5ba1819, horizontal-only boostback on the pad axes). The final, approved configuration
(Phase 19c, P19-14 upward-only loft; archive `sweeps3/`, commit cc5598a) gives **392.7 km** from the
zone and a flown peak q of **157.7 kPa**; the current code reproduces those values (Phase 22 D4,
Linux GCC: 392.69 km, 157.74 kPa). The outcome (ABORT_FAILED), the burn (46.8 s, 99.3 t, 1837 m/s)
and the predicted impact on the local axes (397.7 km) are the same in both, and the finding is
unchanged.

### 3.2 Downrange, natural-impact site (Phase 20)

Site 874.2 km E, 37.6 km N of the pad (the no-burn impact). Entry-burn-only steering (15 deg tilt,
50 m, reserve every 1 s). Nominal: the reserve (19.7 t) is reached with predicted peak q 114.7 kPa
and miss 904 m; abort; ABORT_IN_ZONE through 424 kPa (LIMITS EXCEEDED). Eight sensitivity cases
(shortfall, overshoot, heating, tilt 5/30 deg, miss 500/2000 m): all aborts. 100-case dispersions:
0 gate; 100 in the zone; **100 exceeded the q limit** (354 to 554 kPa).

### 3.3 Downrange, burned-trajectory site (P21-01)

Site 30.6 km uprange of the natural impact (843.9 km E). The nominal retrograde burn that defines it
runs dry with predicted peak q 74 kPa (limits_met false). Nominal: reserve (21.3 t) reached at
136 kPa, miss 524 m; abort through 281 kPa. 100-case dispersions: 0 gate; 100 in the zone; **100
exceeded the q limit** (237 to 369 kPa).

## 4. The parameter space

| Parameter | Range studied |
| --- | --- |
| Return propellant at separation | 99.3 (the reserve) to 500 t (scan 99.3, 150, 200, 250, 300, 350, 400, 500 t); 600 t in Phase 19 analysis |
| Dynamic-pressure limit | 60, 80, 100, 120 kPa |
| Entry engine fraction | 0.30, 0.50, 0.70 (0.5 and 0.7 identical: the 4 g cap) |
| Boostback fraction | 0.3, 0.6, 1.0 (identical: the 4 g cap) |
| Landing fraction | 0.03 to 0.15 (synthetic descent: feasible from about 0.08) |
| Minimum throttle, turn rate, gate tolerances, tower and zone geometry | Phase 19 sweeps |
| Entry tilt limit, miss tolerance | 5, 15, 30 deg; 50, 500, 2000 m |
| Separation speed | -100 to -500 m/s along the track |
| Dispersions | 2 x 100 cases (separation 100 m / 1 m/s; density and Cd 10 %; 10 m/s wind below 20 km) |

P21 grid results: no feasible case at either site (2 x 96 flights). Closest: burned site, 150 t,
reserve reached at q 64 kPa with a 1.1 km miss. One case completed its entry (400 t, 100 kPa,
q 96 kPa, miss 50 m) but no landing ignition reached the gate with 159 t aboard.

## 5. Why it is infeasible (physical and numerical reasons)

1. **Energy against propellant.** The booster separates at about 3 km/s. Reversing it (RTLS) takes
   about 4.4 km/s of ideal dv; slowing it on entry enough to keep the peak q near 60 kPa takes more
   than the 99.3 t reserve gives (about 1.84 km/s vacuum) while keeping about 20 t for the landing.
2. **The 4 g cap** (P19-09) caps the useful entry thrust: more engines do not shorten the burn.
3. **Entry-burn-only steering cannot reconcile three objectives at once.** Slowing the booster moves
   the impact uprange by tens of kilometres; a 15 deg tilt cannot win it back (natural-impact site);
   at the burned site, the reserve is reached before the q limit and the 50 m miss are met together.
4. **Long burns reverse the descent.** With 200 t or more, the retrograde burn turns the air-relative
   velocity upward before its objectives are met (P20-05 stop), so the predicted peaks cannot be
   reduced further.
5. **Too much propellant makes the landing infeasible.** Mass still aboard after a complete entry
   leaves the 10 % landing thrust near or below T/W 1 (159 t aboard at 400 t; T/W 0.78 at 700 t).
   Feasibility is therefore **not monotone** in the propellant, which invalidated the first P21 run.
6. **Numerical reasons:** none found. The C++ and Python implementations agree to millimetres, and
   every failure has a physical cause (the reasons above). A convergence study of the recovery
   flights was NOT made (section 2), so a numerical contribution is not excluded, only not seen.

## 6. Unresolved assumptions (all still UNRESOLVED)

S-08 geometry (tower (0, 500), gate 200 m, catch 100 m, zone and keep-out radii) and gate tolerances;
engine fractions (30 % boostback/entry, 10 % landing), throttle 0.40, 4 g, 10 deg/s; Cd 1.0, 9 m
diameter, 4.5 m nose radius; q 60 kPa and heating 1 MW/m^2 limits; the entry interface at 70 km;
guidance constants (P19-03 to P19-08; P20-02 15 deg and 50 m); dispersion sizes (P20-04);
interpretations P20-I1 to P20-I5 and P21-I1 (approved), **P20-I6 still Proposed** (the guidance sees
the true dispersed atmosphere: optimistic). The natural impact and the burned site are computed
simulation targets, not real-world or validated landing sites.

## 7. What was not studied (why this is not a general result)

- 6-DoF: attitude dynamics, aerodynamic moments, grid-fin forces, engine gimbal and actuator limits
  (deferred in H1). Aerodynamic steering after the entry burn is how a real booster corrects its
  impact without propellant, and it is absent here.
- Lift and angle of attack (a point mass with constant Cd).
- A re-sized vehicle with its ascent re-flown (the trade study held the separation state fixed).
- Different staging points, landing-engine arrangements, an entry burn at other altitudes, and an
  optimised guidance (the guidance here is not optimal and is not claimed to be).

## 8. Reproducibility

- Commits: Phase 19 `5ba1819`, Phase 19b (see `git log`), Phase 19c `cc5598a`, Phase 20 `6812789`,
  P21 `3c28741`, P21-01 `2f47859`.
- Configuration SHA-256 (LF line endings, as in the Linux working copy; a Windows checkout with
  line-ending conversion may hash differently):
  - `config/recovery/expansion_recovery.toml` 7401019cc028b2f02cd755854cb1cebd60376083161f956ad4baa64c5708980a
  - `config/recovery/expansion_downrange.toml` bef7f1d4bc8d013716531c030fa32ff5e844ab278c85e2819e4822a154365c9f
  - `config/recovery/downrange_dispersions.toml` 789210a461079cefe63bb75fd9e62a379a8ea361981160826ae9f3715c028a65
  - `config/ascent/expansion_ascent.toml` 87b094f73fa88c07b8d0029a1eb3ac26cebcf8115a72c446a83e90926cb1627d
  - `config/vehicles/expansion_sized.toml` fd49666e4a19cdf152a178a63b4ab6aeef67d9820a86d8c70cf70cc8430e7d00
- Separation state (ECI, t = 157.2533816052359 s; the ascent with `--kick 3.1620727361260257`):
  r = (5667885.605068363, 184412.0826771123, 3065297.363328178) m,
  v = (680.9705197619455, 3071.7520384113436, 549.4003648734437) m/s, m = 234286.90321 kg.
- Dispersion seed 20261126 (both 100-case studies).
- Commands: `python -m vtvl.recovery_sweeps --out DIR [--mission | --downrange-only]`,
  `python -m vtvl.recovery_dispersions --out DIR --exe PATH`, `python -m vtvl.recovery_trade --out DIR --exe PATH`
  (each with `--separation sep.json` to reuse the state above).
- Archived outputs: `VTVL_recovery_outputs_P19_P21.zip`, SHA-256
  4e30d8c8184202c9cf5550c6427944b8098c4ead017c46623a781dcf07c87800, kept outside the repository
  (generated files are not committed); its MANIFEST maps each folder to its commit, and it includes
  the invalid first P21 run, labelled.

## 9. Future research proposal: 6-DoF booster recovery (Proposed; not approved; no work started)

Purpose: test whether aerodynamic steering after a shorter entry burn makes recovery feasible for
this vehicle, without changing the ascent baseline. To be specified and approved separately.

1. **Rigid-body 6-DoF** for the booster alone: attitude kinematics and dynamics, varying inertia with
   propellant (reusing the Phase 4 to 6 rigid-body and actuator models of the hop where they apply).
2. **Aerodynamic forces and moments:** body normal force and moment against angle of attack and Mach
   (placeholder tables, UNRESOLVED), centre of pressure against the centre of mass.
3. **Grid fins:** force and hinge-moment model, deflection and rate limits, transonic effectiveness
   (placeholder), actuator lag and saturation.
4. **Engine gimbal:** deflection and rate limits, actuator dynamics (Phase 6 model).
5. **Guidance and control:** the existing impact predictor driving an aerodynamic divert (angle of
   attack command) after the entry burn; an attitude controller; the ZEM/ZEV landing with gimbal.
6. **Verification:** reduce to the 3-DoF results with the fins fixed and zero angle of attack; a
   Python reference for the new forces; the same gate, zone and keep-out criteria; the same trade
   grid and dispersions so the results compare directly with this report.
7. **Exit question:** does any combination reach the approach gate within all limits, and with how
   much margin? If not, the remaining levers are the vehicle (re-sizing) and the staging.

## 10. Open decisions and dependencies (2026-11-27)

| Item | Status | Depends on |
| --- | --- | --- |
| E6 one flight-software program per vehicle; E7 documents in docs/expansion; E8 December scope | Proposed | E8 sets what must be ready by 31 December |
| F6 cislunar navigation; F7 stack structure; F8 separation stroke; F9 multi-vehicle stepping | Proposed | multi-vehicle 6-DoF (2027 in E8) |
| H3 capture sensing; H4 arm model; H5 capture criteria | Proposed | a feasible approach to the gate (not achieved) |
| H8 requirements and V&V sections as the expansion's requirements | Proposed | none |
| P19-01 to P19-10 (recovery guidance constants) | Proposed, implemented | recovery closed: no action needed now |
| P20-I6 guidance sees the true atmosphere | Proposed, flagged | a navigation/estimator phase |
| CI (GitHub Actions) | ran and passed up to the Phase 9 push (first green run `dfe806f`); **not run on the 22 unpushed commits** (corrected 2026-11-27: an earlier version said "never run") | your decision to push |

Recommendation for the next phase: see the accompanying message (it is a proposal, not a decision).

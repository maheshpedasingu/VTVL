# DC-6: the spacecraft's entry, descent, flip and tower catch (specification)

**Status: APPROVED (2026-11-30), as drafted, with the tower's longitude swept (DC6-02 option B).** Answers
"Approve as drafted (Recommended)" and "Sweep all longitudes"; DECISIONS.md. Programme `docs/specs/DC_DUAL_CATCH.md`
(DC-6, after DC-1 and DC-5; DC-D3: tower capture is the spacecraft's target recovery, landing on legs the
fallback). Hypothetical vehicles (E3). Every value marked UNRESOLVED is a placeholder that needs the owner's
approval.

## 1. The question

Can the spacecraft, returning from the Moon (DC-5's hand-over at 120 km, 11.0 km/s), be brought down to the
tower's approach gate and caught by the arms (DC-1) within every approved limit?

## 2. Fundamental issues (directive section 10: stated before designing)

1. **The free return comes down on the wrong side of the Earth.** DC-5 targeted the entry *angle*, never an entry
   *place*. The error-free entry is at 3.7° S, 177.8° W, heading 120°. The tower, at the pad (28.5° N, longitude
   0° in the model), is **17,269 km away**: 18,775 km behind along the entry track and 2,465 km to the side.
   - The existing entry guidance (Phase 16, L/D 0.3) reaches targets only between about **1,500 and 5,000 km**
     downrange at 11 km/s (measured: misses of 8.5, 0.8, 0.5 and 31 km at 1,500, 2,500, 3,500 and 5,000 km; a
     2,899 km miss at 8,000 km).
   - Reaching the tower needs the **return itself targeted at an entry place**, not only an angle.
2. **The tower's longitude is a placeholder, and the answer depends on it.** The pad sits at longitude 0 of the
   ascent frame (E3). The DC-5a report said a real pad longitude "only shifts the clock time of liftoff". That is
   true for the outbound flight, but it is incomplete. The return comes back at a time set by the Moon, so the
   tower's position relative to the entry point moves one for one with the pad longitude. Either the longitude is
   fixed for the study, or the results are given as a function of it (DC6-02: the owner chose the sweep). A dated correction is proposed for
   the DC-5a report.
3. **The spacecraft's terminal descent does not exist yet** (Part 3 sections 3.4 and 2.5; REC-01 not met). The
   entry model is a 3-DoF point mass at constant trim, not the belly-first attitude, flaps and flip of the
   concept. DC-6 builds the descent at the same fidelity, with the flip as a rate-limited attitude turn (as the
   booster's B1a). The flip's aerodynamics and the vehicle's attitude dynamics are not modelled, and every output
   says so.
4. **The DC-5 hand-over is spread out.** Dispersed entries land up to 1,800 km from the error-free one, and up to
   38 min early or late. After the return is targeted (issue 1), the entry guidance must absorb what remains.

## 3. Proposed decisions

| ID | Proposal | Status |
| --- | --- | --- |
| DC6-01 | **Scope.** As DC-5: an analysis flight on true states, 3-DoF, G3 to the entry interface, then the Phase 15 to 16 entry model (rotating atmosphere, constant trim L/D 0.3, ballistic coefficient 300 kg/m², placeholders) to 25 km, then the terminal descent below, then the DC-1 capture from the gate it reaches. Not flight software. | Approved |
| DC6-02 | **The tower's longitude.** Option A: fix the pad and tower longitude at a stated placeholder, 0° (as now), and find a mission timing that brings the return to it. Option B: give the results as a function of longitude over 0° to 360° in 15° steps (more runs). **Owner's choice.** | Approved |
| DC6-03 | **Site-targeted return (DC-6a).** The return's targets become (1) the entry angle -6.5°, (2) the along-track position, so the tower lies **3,000 km downrange** of the entry point (**UNRESOLVED**: the middle of the measured 1,500 to 5,000 km reach), and (3) the cross-track position, the tower on the entry track. The design's "perilune in the Moon's plane" convention is dropped. The perilune altitude becomes an outcome, which must be ≥ 50 km and unbound (DC5-06). Free choices searched, for the lowest dv: the launch day in January 2027, node a or b, and the TLI revolution 1 to 16. The finite TLI burn and the correction campaign are then re-flown with the DC-5b and DC-5c machinery. **The corrections' targets change to the same three** (MCC-1 to MCC-3), with the allowance, errors and schedule as approved (DC5-04-A1). | Approved |
| DC6-04 | **Entry guidance to the tower (DC-6b).** The Phase 16 predictor-corrector, unchanged, with the tower's ground point as its target, from each DC-6a entry state (error-free and 200 dispersed). Guidance ends at 25 km, as Phase 16. Limits as Phase 16: 10 g placeholder and the heat-flux placeholder. | Approved |
| DC6-05 | **Terminal descent (DC-6c).** From 25 km: (1) a belly-first ballistic fall, with the drag of the broadside body (C_D = 1.0 on length × diameter, **UNRESOLVED**) and steering by the remaining lift ignored; (2) the flip to engines-down, starting at **1,500 m** above the tower base (**UNRESOLVED**) at **20°/s** (**UNRESOLVED**, as B1a's limit), during which the engines light at minimum throttle; (3) the landing burn on the spacecraft's catch engines (1.4 MN, minimum throttle 0.35: DC-1's spacecraft values) with the recovery's ZEM/ZEV guidance to DC-1's approach gate. The divert from the fall's impact point to the gate is part of the burn. | Approved |
| DC6-06 | **Capture (DC-6d).** The gate state reached in DC6-05 is handed to DC-1's spacecraft capture (`vtvl_tower capture`, `capture_spacecraft.toml`, DC1-D3 as amended), unchanged. The outcome is `captured`, `capture_failed`, `aborted` or `tower_strike` with CAP-1 to CAP-8. A spacecraft that cannot reach the gate falls back to landing on legs (DC-D3), which is reported but not built in DC-6. | Approved |
| DC6-07 | **Criteria.** Every DC5-06 criterion for the targeted return; the entry within the Phase 16 limits; the guidance miss at 25 km ≤ **5 km** (**UNRESOLVED**); the gate box of S-08 at the end of the landing burn; propellant ≥ 0 at the gate; then CAP-1 to CAP-8. A failed criterion is named; none is relaxed. | Approved |
| DC6-08 | **Verification.** The site-targeted design reproduces the DC-5 design when given the DC-5 targets. The entry guidance is unchanged code (its Phase 16 tests stand). The terminal fall is checked against an independent Python integration; the flip against its rate limit; the landing burn against the rocket equation and the recovery's own tests. The capture is DC-1's unchanged code. Determinism. Labels. | Approved |
| DC6-09 | **Increments.** DC-6a: site-targeted return, error-free, then the dispersed campaign. DC-6b: entry guidance to the tower. DC-6c: terminal descent to the gate. DC-6d: capture and the end-to-end campaign. Each has its own report and owner check-in. | Approved |

**Amendment DC6-03-A1 (2026-11-30; answer "Adopt D (Recommended)").** The mid-course corrections keep the tower
on the entry track (cross-track 0) and the entry angle, and before the perilune the perilune altitude of the nominal site-targeted return (its own value, 129 to 273 km
by longitude; not the 250 km default). The
along-track position is left free, for the entry guidance to absorb within its measured 1,500 to 5,000 km reach.
The design's site targets, the errors, the schedule, the 50 m/s allowance and every criterion are unchanged.
The reason: at 0°, aiming every correction at the full site passed 170 of 200 (including two lunar impacts); this
strategy passed 185 with no perilune failures (`docs/reports/DC6A_SITE_TARGETED_RETURN.md`, section 4).
DC6-03 above is kept as approved.

**Amendment DC6-04-A1 (2026-12-01; answer "Aim uprange of the tower (Recommended)").** The entry guidance aims at
the point from which the predicted belly-first fall (DC6-05) ends over the tower at the flip height, solved per entry:
one flight aimed at the tower gives the fall's drift, and the guidance is re-aimed at tower − drift. The reason:
aimed at the tower itself, the fall from 25 km carries the spacecraft 4.9 to 9.5 km past it (median 7.6 km) by
1,500 m, far beyond the landing burn's divert.

**Amendment DC6-04-A2 (2026-12-02; answer "45°/s + calibrated aim (Recommended)").** For the spacecraft, the entry
guidance's bank rate is **45°/s (UNRESOLVED placeholder)** instead of Phase 16's 15°/s; Phase 16's code and its own
value are unchanged. The aim also removes the guidance's steady miss: each longitude's error-free entry is flown
once with the DC6-04-A1 aim, and its miss at 25 km (from the aim, tower frame) is subtracted from every run's aim
at that longitude. The reason: under DC6-04-A1 the guidance's miss at 25 km (median 1.3 km) exceeds the landing
burn's divert (about 550 to 750 m), and only 6, 11 and 7 of 200 runs reached the gate. Late bank reversals, turned
through lift-up at 15°/s, add range the predictor does not see; at 45°/s the scatter falls to about 200 m along the
track and 90 m across, around a steady short miss of about 500 m. In a test on 61 runs at 0°, 40 reached the gate
(2 under DC6-04-A1 alone). DC6-04 and DC6-04-A1 above are kept as approved.

**Amendment DC6-06-A1 (2026-12-02; answers "Each run's arriving mass (Recommended)", "Retarget DC-6c to DC-1's gate
(Recommended)", "Add propellant to the capture (Recommended)").** (1) The capture uses each run's mass at the gate,
the placeholder inertias scaled with it and the centre-of-mass station unchanged. (2) The landing burn (DC6-05) ends
at DC-1's spacecraft gate, the centre of mass on the catch axis 12 m from the column and 180.8 m up, with the tower's
catch side facing east (UNRESOLVED placeholder); the S-08 box is kept around it. (3) DC-1's capture burns propellant
(330 s, from what is left at the gate); running out before cut-off is a failure. DC-1's capture is otherwise
unchanged, and with the mass flow off (the default) its results are identical. The reasons: the gate mass is 53.8 to
60.0 t, not DC-1's 69.8 t; the S-08 gate over the tower base is not DC-1's gate; and DC-1's approach uses about 5 t,
which DC-1 did not count.

## 4. What is reported

- DC-6a: the mission timing and its dv cost against DC-5, the perilune that results, and the dispersed campaign
  as in DC-5c.
- DC-6b: the guidance misses, g-loads and heating over the campaign.
- DC-6c: the fall, the flip, and the landing burn's propellant and gate errors.
- DC-6d: the capture outcomes, and the count of end-to-end successes.

Infeasible results are reported as computed. Examples: no timing in January that brings the return to the tower;
entry misses beyond the reach; gates not reached; captures failed.

## 5. Not claimed

DC-6 does not show that the belly-first entry, the flaps or the flip work. They are represented by the constant
trim and a rate-limited turn. Attitude dynamics, flip aerodynamics, propellant settling and the structure's
loads are outside it. Every placeholder is labelled.

**Amendment DC6-01-A1 (2026-12-02, DC-6e; answers "65,702 kg, guidance knows (Recommended)" and "All three, DC-4c per
longitude (Recommended)").** For DC-6e only: the entry's ballistic coefficient is 300 kg/m² × the run's entry mass /
65,702 kg (DC-6's error-free 0° entry mass; UNRESOLVED), used by the vehicle and by the guidance's own model alike
(`guided-state --beta`). DC-6e covers the 0°, 330° and 225° towers, each refuelled by its own DC-4c plan
(`dc4c_campaign --lon`). DC6-01 above is kept as approved; DC-6b to DC-6d keep 300 kg/m².

**Amendment DC6-06-A2 (2026-12-03, the capture hand-over study after DC-6e; answers "Add a final upright segment
(Recommended)" and "Adopt S4, rerun DC-6e (Recommended)").** From DC-6e on, the landing burn aims 30 m above DC-1's
gate (the same ZEM/ZEV law, the same S-08 box there), and a settle segment then brings the spacecraft to rest at the
gate: ZEM/ZEV to the gate at zero velocity with the commanded thrust kept within 2° of vertical, its time to go
searched (2 to 60 s, 0.5 s steps; the most propellant kept among those ending inside its box), the box 0.5 m
horizontal and vertical, 0.2 m/s across, 0.3 m/s vertical and 1° of tilt. A run whose settle cannot end inside the box
has not reached the gate. All values UNRESOLVED placeholders. The reason: the capture succeeds far more often from an
upright hand-over at rest (the study's ideal: 55 of 58 runs, against 30 with the burn's tilted end), and the burn law
alone cannot end upright. DC-6c and DC-6d's official results (without the settle) are kept as reported.

**Amendment DC6-06-A3 (2026-12-03, the settle-miss study; answer "Adopt F1, rerun DC-6e (Recommended)").** The
settle's ZEM/ZEV law uses at least 1 s as its time to go (its gains 6/tgo² and 2/tgo stop growing in the last steps;
UNRESOLVED placeholder). The reason: without it, millimetre residuals in the last 0.1 s step became large sideways
commands, and runs ended at rest on the gate but tilted 1.1° to 2°, outside the 1° box. The same floor on the landing
burn, a wider settle thrust limit (4°) and a tighter burn end speed (1 m/s) were tested and not adopted. DC6-06-A2 is
otherwise kept as approved.

**Amendment DC6-06-A4 (2026-12-05, the catch-rate study; answer "Adopt and rerun (Recommended)").** The landing burn
and the settle fly their laws in the terminal-acceleration form, a = 12 ZEM/tgo² − 6 ZEV/tgo − g (ZEM and ZEV the
kinematic misses), which ends with the total acceleration zero: the thrust vertical. The tilt cap, the time-to-go
floor and the searches of DC6-06-A2/A3 are kept.
- **The reason:** DC-6e caught 539 or 581 of 600 depending on the aim's calibration. Every run whose burn ended
  descending slower than 1.5 m/s failed the settle (53 of 53); no run faster than 2.5 m/s did (0 of 871). The
  ZEM/ZEV settle ends with its thrust at the 2° cap, outside the 1° end box.
- **Tested in both campaigns:** 600 of 600 reach the gate (was 582 and 541) and 583 and 584 are caught. The median
  descent propellant falls from 10.8 to 9.8 t, and the least left after a catch rises from 0.8 to 10.7 t.
- The settle law alone was tested and not adopted: it saved the gate but needed 55 s settles, so the catches failed
  (534 and 575).
- `docs/reports/DC6_CATCH_RATE_STUDY.md`.

**Amendment DC6-03-A2 (2026-12-03, the entry-miss study; answer "Adopt the correction fix only (Recommended)").** In
DC-6e the first mid-course correction (6 h after the TLI) keeps DC-5c's target; the corrections after it aim at the
tower as DC6-03-A1 (cross-track, entry angle, the nominal perilune). The reason: every DC-6e entry miss (35 of 600)
arrived 2 to 4 hours late, the tower 1,700 to 4,900 km behind the entry point. They were the same runs at all three
towers: a TLI over-burn of +0.06 to +0.10 %, for which the first correction, aimed at the tower, converged on an
expensive solution (150 to 158 m/s) with a late arrival. Aimed at DC-5c's target, the same correction costs a few m/s
(6.7 m/s for run 8) and arrives on time. DC6-03-A1 is otherwise kept as approved; DC-6a's own campaign is unchanged.

# DC-6e: the mission at the refuelled mass, end to end (report)

**ANALYSIS, HYPOTHETICAL VEHICLE (E3).** Specification `docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md` (DC-6e, added by
DC4-06-A2; amendment DC6-01-A1 of 2026-12-02 below) and `docs/specs/DC4_ORBITAL_REFUELLING.md` (DC4-06-A3, A4). The
owner's answers of 2026-12-02: "65,702 kg, guidance knows (Recommended)" and "All three, DC-4c per longitude
(Recommended)". True states, 3-DoF, G3 to the entry interface; the Phase 16 entry model and guidance; DC-6c's descent;
DC-1's capture. Every value is an UNRESOLVED placeholder. Linux GCC 13, 2026-12-02; the Windows run is not yet recorded.

## 0f. Update 2026-12-05 (latest): the separation push forward (SEP-01-A2), official

**Captured end to end: 200, 200 and 200 of 200 (600 of 600), and the no-error run at each.** DC-4c's separation now
pushes the tanker forward, out of the TLI burn's path (`docs/reports/DC4_DRAG_AND_TLI_SEPARATION.md`). The TLI states
moved by 9.6, 10.4 and 2.2 km, so every return was flown again.
- All 600 returns pass; the 99th-percentile corrections total is 75.2, 57.5 and 49.7 m/s.
- The least propellant left after a catch is 10.6 t; the median is 15.1 to 15.8 t.

## 0e. Update 2026-12-05: the landing laws end upright (DC6-06-A4) and CAP-8-A1 (superseded by 0f)

**Captured end to end: 200, 200 and 200 of 200 at 0°, 330° and 225° (600 of 600), and the no-error run at each.**
Every run reaches DC-1's gate. The least propellant left after a catch is 10.7 t; the median is 15.8 to 16.0 t.
- **Not a calibration effect any more.** The control campaign, without the separation and with the other
  calibration, also catches 600 of 600. Section 0d's 539-against-581 swing is explained and removed.
- **The cause and the fix:** see `docs/reports/DC6_CATCH_RATE_STUDY.md`. The burn and the settle now end with the
  thrust vertical. CAP-8 passes a late swing at most 0.02 °/s; that accounts for 17 catches.
- **The settle:** median 2.7 to 3.3 t, at most 5.7 t (was up to 10.2 t).

## 0d. Update 2026-12-05: rerun with docking momentum and separation (SEP-04) (superseded by 0e)

**Captured end to end: 195, 197 and 189 of 200 at 0°, 330° and 225° (581 of 600; was 539), and the error-free run
at each.** All 600 returns pass. DC-4c now includes the docking's and the separation's impulses (MOM-01, SEP-01-A1;
`docs/reports/DC4_REFUELLING_LEFTOVERS.md`), which move the TLI state 4.8 to 22 km.

- **Not a margin.** A control run with today's code and no separation gives 539 exactly. The 42 extra captures are
  runs that now reach DC-1's gate: the settle's failures (tilt 1.95 to 2.16° against 2°) fell from 59 to 18, only 2 in
  common. They follow the descent's aim calibration (from each tower's error-free run), which moved 180 to 400 m.
  So the catch rate is sensitive to that calibration by about 7 %; this is open (DC-4 leftovers report, section 6).
- One capture failure: 0° run 187, CAP-8 only. Least propellant after a catch: 804 kg.

## 0c. Update 2026-12-04: CAP-8, the hang damper's rate filtered (DC1-D3-A2), official

**Captured end to end: 185, 176 and 178 of 200 at 0°, 330° and 225° (539 of 600; was 533), and the error-free run
at each.** Only the capture changed. The 544 gate states of section 0b were captured again with DC1-D3-A2; 542 are
captured.

- **What failed before.** All eight DC-6e capture failures broke only CAP-8 ("the swing does not decay"), with
  near-perfect contact: 0.002 to 0.028 m off, 0.4 m/s down, tilt 0.02 to 0.06°. They were the quietest catches,
  with an early swing of 0.017 to 0.028 °/s against 0.07 to 0.13 °/s in passing runs.
- **The cause.** After cut-off the swing does not settle to zero but to a floor of about 0.01 °/s, in passes and
  failures alike. With the sensed rate noise set to zero, the floor drops 10 to 20 times, and all three failures
  re-run that way are captured. The hang damper (DC1-D3, torque −1.5e7 × the measured rate) used the raw 20 Hz rate
  with its 0.05 °/s noise. So it pushed sensor noise into the hanging ship, and a near-motionless catch then failed
  the ratio test (late ≤ 0.5 × early) against that floor.
- **The fix (DC1-D3-A2, approved 2026-12-04).** The damper's rate is low-passed (first order, τ = 1 s, UNRESOLVED;
  `hang_filter_tau_s` in `capture_spacecraft.toml`; the booster's is 0, unchanged).
- **Choosing τ.** A sweep of τ on 11 cases (the eight failures plus three passes) captured 3, 9, 9, 6 and 3 for
  τ = 0, 1, 2, 3 and 5 s. A longer filter lags the swing and damps it less.
- **What is left.** Two failures, both CAP-8 only: 330° run 198 (ratio 0.59) and 225° run 56 (0.53). Their early
  swings (0.025 and 0.017 °/s) are below one standard deviation of the rate sensor's noise.
- **Checks.**
  - DC-1's study: 40 seeds × three clearances all captured for the spacecraft; the failure scenarios keep their
    outcomes.
  - C++ 346 tests and the tower, DC-6d and DC-6e Python tests (`--full`) pass.
  - CAP-8 itself is unchanged.

## 0b. Update 2026-12-03: the first correction on DC-5c's target (DC6-03-A2), official (captures superseded by 0c)

**Captured end to end: 182, 173 and 178 of 200 at 0°, 330° and 225° (533 of 600; with section 0a's settings: 182,
176, 172 = 530), and the error-free run at each. No run misses the tower at entry any more (was 11, 12, 12).**

| tower | return | entry misses | settle misses | burn misses the gate | at the gate | captured | capture fails | corrections (median / max) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0° | 200 | 0 | 14 | 1 | 185 | **182** | 3 | 43 / 79 m/s |
| 330° | 200 | 0 | 22 | 1 | 177 | **173** | 4 | 27 / 62 m/s |
| 225° | 200 | 0 | 19 | 2 | 179 | **178** | 1 | 21 / 82 m/s |

- **Why the entry misses happened.** All 35 arrived 2 to 4 hours late, the tower 1,700 to 4,900 km behind the entry
  point. They were the same runs at all three towers (8, 18, 96, 111, 120, 130, 141, 163, 189, 198 and a few more):
  a TLI over-burn of +0.06 to +0.10 %, for which the first correction, aimed at the tower from the start, converged
  on an expensive solution (150 to 158 m/s) that arrives late. Larger over-burns were corrected cheaply.
- **Adopted (DC6-03-A2, answer "Adopt the correction fix only (Recommended)"):** the first correction keeps DC-5c's
  target; the later ones aim at the tower. For run 8 the first correction then costs 6.7 m/s instead of 156 m/s. The
  largest set of corrections drops from 181 to 79 to 82 m/s; the median rises at 0° (20 to 43 m/s).
- **Why the catch count barely moves:** the rescued runs now reach the gate but many miss at the settle (55 of 600,
  was 26), and the capture swing (CAP-8) fails 8 at the gate.
- **The settle limitation (a finding, not fixed).** The landing burn hands over with the vehicle tilted up to about
  50°. The settle limits the commanded thrust direction to 2°, but the vehicle turns at 20°/s, so for 2 to 3 s it
  keeps thrusting along the old tilted axis: it is thrown about 8 m/s sideways and up to 86 m off the gate, and the
  2° limit then cannot bring it back. Tried on the 14 settle misses at 0° (SENSITIVITIES): a 1 s floor on the burn's
  law (4 fixed), 3 s (0), the burn ending within 25° or 15° of upright (0; 15° also lost 2 good runs), the settle
  starting 60 or 100 m up (0), turning upright at minimum thrust first (5 fixed; on all 200 runs, 185 captured
  against 182, but more propellant, a median 2.3 t, and dips of up to 110 m below the gate). None adopted. Doing this
  properly needs the vehicle's attitude and thrust controlled together: the 6-DoF return and landing (Phase 30).
- **Code:** `dc6e_campaign.SITE_FROM = 1`; `Settle::upright_first` (`descent --settle-upright-first`, the drivers'
  `SETTLE_UPRIGHT_FIRST`), off. **Tests:** `test_first_correction_keeps_dc5c_target`; the full-validation
  `test_late_branch_of_the_first_correction` re-measures run 8's two solutions (needs DC-4c's plan; skipped without it).

## 0a. Update 2026-12-03 (later): the settle law's time-to-go floor (DC6-06-A3) (superseded by 0b)

**Captured end to end: 182, 176 and 172 of 200 at 0°, 330° and 225°** (with the settle of section 0 alone: 181, 156,
152), and the error-free run at each. Settle misses fall from 8, 31, 35 to 3, 11, 12.

| tower | entry misses the tower | settle misses its box | at the gate | captured | capture fails at the gate | settle propellant (median) | left after the catch (median) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0° | 11 | 3 | 186 | **182** | 4 (swing does not decay) | 1.71 t | 15.5 t |
| 330° | 12 | 11 | 177 | **176** | 1 (swing) | 1.73 t | 14.8 t |
| 225° | 12 | 12 | 176 | **172** | 4 (3 swing, 1 flame-out) | 1.72 t | 15.0 t |

- **What was wrong:** the settle's ZEM/ZEV command has gains 6/tgo² and 2/tgo, and nothing stopped tgo from shrinking to
  the last 0.1 s step. Millimetre residuals there became large sideways commands, so runs ended at rest on the gate
  but tilted 1.1° to 2°, outside the 1° box. No settle time could then finish inside it, and the search fell back to
  its longest (60 s, about 11.7 t of hover).
- **Adopted (DC6-06-A3, answer "Adopt F1, rerun DC-6e (Recommended)"):** the law uses at least 1 s as its time to go
  (UNRESOLVED placeholder; `--settle-tgo-floor 1`).
- **New at the gate:** 9 capture failures (8 "CAP-8: the swing does not decay", 1 flame-out) among runs that now reach
  the gate and were settle misses before.
- **What remains:** 26 settle misses, from burns that end about 2 m/s sideways, which a 2° settle cannot stop in time;
  and the entry's 11 to 12 along-track misses per tower.

### The study (SENSITIVITIES, runs 0 to 60)

| variant | 330°: captured / settle misses | 225°: captured / settle misses |
| --- | --- | --- |
| DC6-06-A2 as adopted | 47 / 9 | 49 / 10 |
| **F1: settle law time-to-go floor 1 s (adopted)** | 51 / 5 | 54 / 5 |
| F2: F1 + the same floor on the landing burn | 51 / 3, 2 capture failures | |
| F3: burn floor alone, no settle (burn end tilt still 21.9° median) | 38 (no settle) | |
| F4: F1 + settle thrust within 4° | 52 / 1, 3 capture failures (flame-outs) | 54 / 1, 4 capture failures (flame-outs) |
| F5: F1 + the burn ends at most 1 m/s sideways | 50 / 6, about 2 t more propellant | |
| each run's settle miss handed to the capture as it ended (all 74) | 38 of 74 captured | |

The landing burn's own 20° to 30° end tilt comes from the braking itself, not from its law's gains (F3). The options
`--burn-tgo-floor` and the settle's wider thrust limit stay in the code, off.

## 0. Update 2026-12-03: the final upright settle (DC6-06-A2), official

**(Superseded by section 0a.) With the settle, the spacecraft is caught end to end in 181, 156 and 152 of 200 dispersed runs at 0°, 330° and
225°, and in the error-free run at each. Every run that reaches DC-1's gate is caught except 2 (one tower strike each
at 330° and 225°).** Sections 1 to 7 below are the first DC-6e result (2026-12-02, without the settle: 112, 124, 133).

| tower | return | entry misses the tower | settle misses its box | at the gate | **captured end to end** | capture propellant (median) | left after the catch (median) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0° | 200 | 11 | 8 | 181 | **181** | 5.6 t | 15.3 t |
| 330° | 200 | 12 | 31 | 157 | **156** | 5.5 t | 15.0 t |
| 225° | 200 | 12 | 35 | 153 | **152** | 5.6 t | 15.2 t |

- **What changed (DC6-06-A2, answers "Add a final upright segment (Recommended)" and "Adopt S4, rerun DC-6e
  (Recommended)"):** the landing burn aims 30 m above the gate; a settle segment then brings the spacecraft to rest at
  the gate with the thrust within 2° of vertical, ending within 0.5 m, 0.2 m/s across, 0.3 m/s vertical and 1° of
  tilt (UNRESOLVED placeholders). The settle costs a median 1.9 to 2.1 t (up to 12.1 t when it needs a long time to
  go); the capture then costs 4.8 to 6.3 t, about half of the tilted hand-over's (10.7 to 11.2 t). No flame-outs.
- **The new loss: the settle misses its own box in 74 runs** (8, 31, 35). They end just outside it: tilt 1.01° to
  2.15° (median 1.36°, against the 1° limit) or 0.20 to 0.32 m/s across (against 0.2 m/s), with 4 further from the
  gate. The capture would probably take most of them (its abort tilt is 5°), but by the approved rule they have not
  reached the gate and count as failures. Why 330° and 225° miss more often than 0° is not yet understood.
- The entry's along-track misses are unchanged (11, 12, 12).

### The study (SENSITIVITIES, 0°, runs 0 to 60, DC-6e's returns)

| variant | at the gate | captured |
| --- | --- | --- |
| DC-6e as first run (burn ends tilted, median 23°) | 58 | 30 |
| burn must end slow (≤ 1 m/s down, ≤ 0.5 m/s across) | 58 | 26 |
| burn must end within 5° of vertical | 26 | 15 |
| capture starts 200 m above the seat (not 100 m) | 58 | 32 |
| ideal: each run's hand-over made upright (its motion kept) | 58 | 43 |
| ideal: each run's hand-over brought to rest (its tilt kept) | 58 | 24 |
| ideal: upright and at rest at the gate | 58 | 55 |
| S1: settle 30 m, thrust ≤ 5°, end box 1 m, 0.5/1 m/s, 5° | 58 | 42 |
| S2: thrust ≤ 2°, end box 0.5 m, 0.2/0.3 m/s, 2° | 57 | 51 |
| S3: thrust ≤ 1°, end box 0.5 m, 0.2/0.3 m/s, 1° | 55 | 54 |
| **S4 (adopted): thrust ≤ 2°, end box 0.5 m, 0.2/0.3 m/s, 1°** | 55 | **55** |

- The tilt, not the speed, decides the capture. For tilted hand-overs the result also depends on the sensing noise:
  20 seeds caught one run 3 times, another 13 times, a third never; DC-1's own upright gate state is caught 19 of 20.
- **Code:** `src/orbit/descent.{hpp,cpp}` (`Plan::settle`, `Phase::Settle`; off by default, so DC-6c/6d are unchanged),
  `vtvl_orbit descent --settle HEIGHT TILT --settle-tol ...`, the drivers' `SETTLE` / `--settle`, and
  `dc6e_campaign.py` (DC6-06-A2 on). **Tests:** `DC6Descent.SettleEndsUprightAndAtRestAtTheGate`; in
  `python/tests/test_dc6e.py`, the settle's segments re-flown by the independent reference end at the C++ state.

## 1. Answer

**With the refuelling, the spacecraft is caught end to end in 112, 124 and 133 of 200 dispersed runs at the 0°, 330°
and 225° towers (DC-6d without refuelling: 5, 4 and 11), and in the error-free run at each longitude (DC-6d: none).**

| tower | return (DC5-06) | entry and descent to DC-1's gate | captured end to end | capture outcomes at the gate | error-free run |
| --- | --- | --- | --- | --- | --- |
| 0° | 200 of 200 | 189 of 200 | **112** | captured 112, strike 46, aborted 30, failed 1 | captured |
| 330° | 200 of 200 | 188 of 200 | **124** | captured 124, strike 29, aborted 29, failed 6 | captured |
| 225° | 200 of 200 | 188 of 200 | **133** | captured 133, strike 18, aborted 31, failed 6 | captured |

- **Propellant is no longer what fails.** The spacecraft reaches 25 km with 27.6 to 31.9 t (median 31.5 t, against
  11.9 t in DC-6d) and the gate with 6.7 to 24.9 t (median 22.6, 21.6 and 21.9 t). Flame-outs in the capture: 1, 6 and
  7 runs (DC-6d: 345 of 366 at the gate). After a capture the spacecraft still holds a median 12.7, 10.9 and 10.9 t.
- **The capture is what fails now.** Of the 565 runs at the gate, 196 are not captured: 90 abort before contact (the
  capture's own abort rules), 93 strike the tower (CAP-6: body against an arm or the column; 52 of them after an abort), and
  13 fail otherwise (14 flame-outs, 13 arm overloads and 2 hard contacts appear among all the failed runs' reasons).
- **The entry: 11, 12 and 12 runs per longitude fail**, each the same way: the guidance misses by thousands of
  kilometres (the run does not reach the tower) with the heat flux over 4 MW/m² (up to 4.35). These are the runs whose
  corrections leave the tower beyond the entry guidance's along-track reach, the same class as DC-6b's 13 to 15
  failures per longitude. With the heavier entry the passing runs peak at 3.48 to 3.84 MW/m² (DC-6b's error-free 0° run at 300 kg/m²: 3.29)
  and 7.1 to 8.9 g; the failing runs exceed 4 MW/m², and one at 225° also exceeds the 9.5 g limit.
- **The refuelling plans (DC-4c, per longitude):** N = 1 at each. The spacecraft launches 2027-01-24 (revolutions 61,
  62 and 51), the tanker the next day, and the transfer (47.7 t delivered) ends 19.6, 21.0 and 4.8 h before the TLI.
  The fill is 149.0 t before TLI at each; error-free, 31.92 to 31.93 t at entry against 11.92 to 11.93 t unrefuelled.

## 2. Fundamental issues met, and how

1. **The capture rate is lower than the propellant study's +20 t case** (0°, runs 0 to 60: 30 captured here, against
   46 in the study). The two are not the same flights: the study added 20 t at the entry interface of DC-6a's returns,
   while DC-6e flies a new return (DC-4c's TLI, 3.7 days after an earlier launch) at the heavier mass, so its dispersed
   entry states differ. The heavier ballistic coefficient is not the cause: the same 61 runs flown with 300 kg/m² catch
   33 (a SENSITIVITY, section 4). What differs is the hand-over at the gate: DC-6e's burns end descending faster
   (median 4.2 m/s, against 3.4 m/s in the study; the box allows 5 m/s) with less tilt (median 23°, against 27°). The
   capture's result depends strongly on the hand-over state, which nothing controls beyond DC-1's gate box. This is
   stated, not tuned: changing the burn's end or the capture is the owner's decision (section 5).
2. **The heavier entry heats more.** At 391 kg/m² the error-free entry at 0° peaks at 3.66 MW/m² (3.29 at 300 kg/m²)
   with less deceleration (7.9 against 8.4 g). The 4 MW/m² limit is exceeded only by the runs that already fail by
   missing the tower.

## 3. Method

- **The return** (`python/vtvl/dc6e_campaign.py`): for each longitude, DC-4c's plan (`dc4c_campaign --lon`, new
  option; 0° as in the DC-4c report): its TLI state and its fill mass before TLI (202.85 t at 0°). DC-6a's dispersed
  campaign machinery, unchanged (`dc6a_campaign.nominal_for`, `dc5c_campaign.one_run`: DC-5c's errors and seed, the
  corrections aimed at the site as DC6-03-A1), the error-free run and runs 1 to 200.
- **The entry, descent and capture**: DC-6d's drivers, unchanged (`dc6d_catch` on `dc6c_descent`: 45°/s, the aim
  uprange by the fall's drift and calibrated by each longitude's own error-free run, DC-1's gate, the capture at the
  arriving mass with propellant at 330 s), from the returns' handovers in DC-6a's format. The one change: the entry's
  ballistic coefficient is 300 kg/m² × entry mass / 65,702 kg (DC-6's error-free 0° entry mass), passed to
  `guided-state --beta` (new option), which sets it for the vehicle and for the guidance's own model alike. Here it is
  371.9 to 391.2 kg/m². Without the option, the flight is Phase 16's, unchanged (300 kg/m²).
- **Calibration** (DC6-04-A2), per longitude at the refuelled mass: east/north −591/−246 m (0°), −973/−379 m (330°),
  −1,024/−479 m (225°).
- Outputs (outside the repository): `dc6e_return.json`, `dc6c_descent_dc1_gate.json`, `dc6d_catch.json`,
  `dc6e_campaign.json`.

## 4. Sensitivity

| 0°, runs 0 to 60 | captured | strike | aborted | other at gate | not at gate |
| --- | --- | --- | --- | --- | --- |
| DC-6e (β scaled) | 30 | 18 | 10 | 0 | 3 |
| DC-6e returns, β 300 kg/m² (SENSITIVITY) | 33 | 11 | 14 | 0 | 3 |
| propellant study +20 t (DC-6d report, variant L) | 46 | 3 | 6 | 2 | 4 |

## 5. Verification

- `guided-state --beta 300` gives the identical flight to no option; `--beta 391` changes it (more heating, less
  deceleration); zero or negative values are refused (`python/tests/test_dc6e.py`).
- β scales with the mass only when DC-6e sets it; DC-6b to DC-6d stay at 300 kg/m² (same test).
- Everything else is the unchanged DC-5c, DC-6a and DC-6c/6d code and their tests. All C++ tests and the DC-4 and DC-6
  Python checks pass.

## 6. Open for the owner

- **The capture**: aborts before contact (90) and tower strikes (93) are now the main loss. Options (none chosen):
  study the hand-over state the capture needs (a slower, more upright end of the burn, a tighter gate box), or the
  capture's abort rules and approach. Each would be a SENSITIVITY first, as in DC-6d.
- **The entry's along-track reach** (11 to 12 runs per longitude, carried from DC-6b).
- Carried from DC-4b/4c: the final approach, the J2/G3 difference at docking, separation.

## 7. Not claimed

No real vehicle is shown to refuel, enter, land or be caught. The model is 3-DoF to the gate; every value is an
UNRESOLVED placeholder.

# DC-5c: errors, mid-course corrections and the dispersed campaign (report)

**ANALYSIS, HYPOTHETICAL VEHICLE (E3).** Specification `docs/specs/DC5_LUNAR_MISSION_FLOWN.md` (DC5-04 to DC5-08),
approved 2026-11-30. True states, 3-DoF point mass, G3 gravity (Earth with J2, the JPL Horizons Moon and Sun).
Navigation is a stated knowledge-error model, not a filter. Every error value, the correction schedule, the skip
threshold, the 50 km perilune minimum and the run count are UNRESOLVED placeholders approved for this study.
Linux GCC 13 and Windows MSVC, 2026-11-30.

## 1. Answer

**Amendment DC4-06-A1 (2026-12-01).** The owner raised the mid-course allowance from 50 to 200 m/s at 375 s
(UNRESOLVED). Re-counted under it, DC-5c is unchanged:
200 of 200 (the largest total correction is 46.4 m/s). The criterion's text below says 50 m/s, as first run.

**All 200 dispersed runs pass every criterion under the schedule adopted by the owner (DC5-04-A1: MCC-1 at the
TLI cutoff + 6 h).** No criterion was relaxed.

| criterion (DC5-06) | result over 200 runs (MCC-1 at + 6 h) |
| --- | --- |
| entry inside its own ENT-01 corridor | **200 of 200**: entry angle -6.749° to -6.249° (99th percentile of the error 0.24°) |
| lunar pass unbound | **200 of 200** |
| perilune altitude ≥ 50 km | **200 of 200**: 181 to 324 km |
| total correction dv ≤ 50 m/s | **200 of 200**: mean 16.7, 99th percentile 38.4, max 46.4 m/s |
| propellant at entry ≥ the 3.3 t reserve | **200 of 200**: at least 11.2 t |

**The first result, under the originally approved schedule** (MCC-1 at + 24 h), is kept for the record. There,
186 of 200 passed; the 14 failures (runs 25, 43, 44, 59, 92, 93, 104, 122, 125, 133, 136, 146, 147, 199) were all
over the 50 m/s allowance, at up to 78.8 m/s. Every other criterion passed in all 200 runs. The owner adopted
MCC-1 at + 6 h on that evidence (section 4). The official campaign was then re-run with the new default, and it
reproduced the earlier + 6 h sensitivity run exactly.

The error-free run (run 0) needs no correction: all three are below the 0.1 m/s skip threshold, and it enters at
-6.5000002°, the DC-5b trajectory (DC5-08).

## 2. Method

**Each run** draws its errors from its own random stream (NumPy, seed 20261130 and the run number), so a run
does not depend on the order runs are done in. Run 0 has no errors. Per run:

1. **TLI.** The DC-5b burn vector with execution errors: magnitude 0.1 % and pointing 0.1° per transverse axis
   (1-sigma). It is flown as the finite burn (`vtvl_orbit tliburn --fly`) from the DC-5a coasting state.
2. **Corrections** at the planned times of the error-free run, from the cutoff:
   - MCC-1 at +6 h (DC5-04-A1; first campaign: +24 h);
   - MCC-2 at the nominal perilune + 12 h;
   - MCC-3 at the nominal entry - 12 h.
3. **At each correction:**
   - the *estimated* state is the true state plus knowledge errors of 1 km and 0.1 m/s per axis (1-sigma), drawn
     afresh;
   - the correction is solved from the estimate (`vtvl_orbit mcc`) and skipped below 0.1 m/s;
   - otherwise it is executed impulsively on the *true* state with its own execution errors, and the mass is
     reduced by the rocket equation at 375 s.
4. **The true outcome:**
   - the perilune is evaluated after MCC-1 (no burn between MCC-1 and the perilune);
   - the entry interface is evaluated after MCC-3, with the corridor computed for that entry, as in Phase 15.

**Correction targets: a method choice, open to the owner's review.** The existing free-return corrector targets
three things: the perilune altitude, the perilune in the Moon's plane, and the entry angle. The second is a
convention of the design, not a requirement. A correction that restored it would spend propellant on something
nothing requires. So the corrections target only the requirements, with the smallest dv that meets them (minimum
norm, Gauss-Newton):
- MCC-1: the perilune altitude (250 km) and the entry angle (-6.5°);
- MCC-2 and MCC-3: the entry angle only.

The solver's tolerances are 1 m and 1e-5°. These are numerical settings, far below the effect of the navigation
errors.

**Two solver defects found by the first campaign attempt, fixed before the campaign reported here:**
1. The injection errors (about 8 m/s on average) often leave an uncorrected trajectory that hits the Moon or
   does not return. The first version started from zero correction and gave up when that start could not be
   evaluated: 17 of the first 44 runs "failed" for that reason alone. Also, a trajectory through the Moon (perilune
   -921 km in run 4) was accepted as a flyby by the point-mass analysis.
2. From a far-off but evaluable start, Newton could drift into another solution family: run 23 found 112 m/s and
   a 2,282 km perilune.

**Fixes:**
- A perilune below the Moon's surface now counts as not evaluable.
- When the start from zero cannot be evaluated or does not converge, the solver also starts from an *aim point*:
  the dv that brings the spacecraft to the nominal trajectory's position 12 h before the perilune (MCC-1), at MCC-3
  (MCC-2) or 1 h before entry (MCC-3). That needs only propagation, so it can always be evaluated.
- The converged result with the smaller dv is kept, so a correction that converges from zero is still the
  minimum-norm one.

After the fixes, every one of the 600 corrections converged. MCC-1 used the aim point in 132 runs.

**Numerical floor after the perilune.** The same trajectory evaluated from a state after the perilune, rather
than integrated from the injection, gives an entry angle 1.3e-5° and an entry time 1 ms different. This is the
effect of integrating from a different start. It is 100 times below the navigation errors' effect and well under
the 0.1 m/s skip threshold.

## 3. Results (MCC-1 at + 6 h, the adopted schedule)

| | mean | median | 99th percentile | max |
| --- | --- | --- | --- | --- |
| MCC-1 (m/s) | 11.4 | 8.8 | 31.1 | 34.6 |
| MCC-2 (m/s) | 5.1 | 3.9 | 17.2 | 18.2 |
| MCC-3 (m/s) | 0.22 | 0.19 | 0.83 | 0.99 |
| total (m/s) | 16.7 | 15.4 | 38.4 | 46.4 |
| entry-angle error (deg) | 0.079 | 0.067 | 0.241 | 0.251 |
| propellant at entry (t) | 11.88 | 11.90 | 12.15 (max) | 11.25 (min) |

- MCC-2 was skipped in 2 runs and MCC-3 in 53 (below 0.1 m/s).
- MCC-1 used the aim-point start in 148 runs. All 600 corrections converged.
- MCC-1 still dominates: the injection error is about 8 m/s on average.

## 4. The schedule decision: MCC-1 at + 24 h against + 6 h

The same 200 error draws, with only the MCC-1 time changed:

| | MCC-1 at + 24 h (first campaign) | MCC-1 at + 6 h (adopted) |
| --- | --- | --- |
| runs passing every criterion | 186 of 200 | **200 of 200** |
| total corrections: mean / 99th percentile / max | 23.5 / 70.2 / 78.8 m/s | 16.7 / 38.4 / 46.4 m/s |
| MCC-1: mean / max | 20.0 / 72.3 m/s | 11.4 / 34.6 m/s |
| MCC-2: mean / max | 3.2 / 15.5 m/s | 5.1 / 18.2 m/s |
| entry-angle error, 99th percentile | 0.21° | 0.24° |
| perilune range | 203 to 295 km | 181 to 324 km |
| lowest propellant at entry | 10.9 t | 11.2 t |

An injection error grows the longer it is left: correcting at + 24 h cost about 2.4 times the error, at + 6 h about
1.4 times. MCC-2 takes a little more at + 6 h, because MCC-1's own errors (its 0.1 m/s knowledge error and its execution
error) have longer to grow before MCC-2. The
owner adopted + 6 h on 2026-11-30 (DC5-04-A1). The allowance, the errors and every criterion are unchanged.

## 5. Still open (owner decisions; nothing below is done)

- The error placeholders (0.1 %, 0.1°, 1 km, 0.1 m/s) and the 50 m/s allowance stay UNRESOLVED. They are numbers
  for this study, not properties of any real vehicle or navigation system.

## 6. Hand-over to DC-6 (DC5-07)

**Error-free run:**
- Entry interface on 2027-01-18 at 16:05:35.028 UTC, at 120 km.
- 11,016.08 m/s at -6.5000°.
- 65.99 t, of which 12.18 t is propellant.

**Dispersed runs** (the adopted schedule):
- Entry angle -6.75° to -6.25°, speed 11,013.7 to 11,017.3 m/s.
- Entry time from 36 min early to 38 min late (1st to 99th percentile).
- Entry point from the error-free one: median 111 km, 99th percentile 1,411 km, max 1,800 km over the surface.

DC-6's entry guidance will have to absorb a spread of entry points of this size. Every entry state, time and mass
is in the generated `dc5c_campaign.json` (`handover`).

## 7. Verification

- **C++:**
  - A new module `src/orbit/mcc.{hpp,cpp}`: `evaluate`, and `solve` with the aim-point start.
  - New commands `vtvl_orbit mcc` and `vtvl_orbit evaluate`, and `tliburn --fly`.
  - Tests in `tests/unit/test_dc5_mcc.cpp`:
    - before the perilune, the outcome equals the free-return analysis bit for bit;
    - after it, the entry agrees with the whole flight (1e-4°, 0.01 s);
    - the minimum-norm correction of a small error d is no larger than |d|, and meets the requirements;
    - after the perilune only the entry angle is corrected;
    - no error, no correction.
- **Python:** the driver is `python -m vtvl.dc5c_campaign --exe PATH --dc5b FILE --out DIR [--mcc1-hours H]`.
  The default is the adopted 6 h; another value is labelled a SENSITIVITY in the output.
  DC-5b's output now also carries the coasting state at the injection time. Tests in
  `python/tests/test_dc5c_campaign.py`:
  - the draws are deterministic, and run 0 has no errors;
  - the statistics of 4,000 runs' draws (means within 4 standard errors, sigmas within 5 %);
  - the execution-error geometry;
  - every criterion named on failure;
  - labels and placeholders;
  - the error-free run needs no correction;
  - a dispersed run is corrected and deterministic, with MCC-1 at + 6 h.
- **Determinism across separate runs:** the official + 6 h campaign reproduced the earlier + 6 h sensitivity run
  exactly (equal summaries).
- **Linux GCC 13 (2026-11-30):**
  - pytest fast: 398 passed, 2 skipped;
  - ctest: 3/3.
- **Windows MSVC (2026-11-30, owner's run):** the build was clean and the tests passed; the owner committed DC-5c
  as `3c64eab`.
- **Campaign time:** 201 runs in about 9 minutes on 2 cores.

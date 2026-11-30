# DC-6b: entry guidance to the tower (report)

**ANALYSIS, HYPOTHETICAL VEHICLE (E3).** Specification `docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md` (DC6-04,
DC6-07), approved 2026-11-30. 3-DoF point mass, constant trim L/D 0.3, ballistic coefficient 300 kg/m²
(placeholders), the Phase 16 bank-angle predictor-corrector unchanged. The truth model is the guidance's own
nominal vehicle and atmosphere: **no aerodynamic or density dispersion is flown here**; only the entry states are
dispersed (by DC-6a's errors and corrections). The 5 km miss criterion, the 10 g limit and the 4 MW/m² heat-flux
limit are UNRESOLVED placeholders. Linux GCC 13 and Windows MSVC, 2026-11-30.

## 1. Answer

Every entry that DC-6a delivered inside its criteria is guided to 25 km over the tower inside every DC-6b
criterion. No run that passed DC-6a fails DC-6b.

| case | flown | pass DC-6b | pass DC-6a and DC-6b | miss at 25 km (p50 / p99 / max) | peak g (max) | peak heat flux (max) |
| --- | --- | --- | --- | --- | --- | --- |
| error-free, 24 longitudes | 24 | 24 | 24 | 1.20 / – / 1.58 km | 8.43 | 3.33 MW/m² |
| 0°, 200 dispersed | 200 | 186 | **185** | 1.27 / 2.59 / 2.87 km | 9.32 | 3.44 MW/m² |
| 330°, 200 dispersed | 200 | 185 | **184** | 1.31 / 2.85 / 3.13 km | 9.34 | 3.44 MW/m² |
| 225°, 200 dispersed | 200 | 187 | **187** | 1.16 / 2.72 / 3.05 km | 9.22 | 3.73 MW/m² |

The dispersed statistics are over the runs that passed DC-6a (185, 184 and 187). The end-to-end success to 25 km
is therefore 185, 184 and 187 of 200, unchanged from DC-6a: **the 50 m/s mid-course allowance remains the only
cause of failure.**

The runs DC-6a had already failed (15, 16 and 13) were flown too, for information. They enter thousands of
kilometres from the tower (misses of 2,700 to 10,800 km at 25 km); 3 or 4 of them per longitude also go over the
heat-flux limit (4.004 to 4.008 MW/m²) as the guidance stretches the trajectory. Two of them (run 28 at 0° and
330°) happen to arrive within 1.7 km.

## 2. Fundamental issues stated first

- **The truth is the guidance's model.** Phase 16's own campaign dispersed density, L/D and ballistic coefficient;
  DC-6b does not, because DC6-04 asks for the DC-6a entry states and nothing more. The misses here are therefore
  the guidance's response to entry-state dispersion alone, and are optimistic against a real atmosphere. Phase 16's
  dispersed results remain the reference for that.
- **Reach.** DC-6a placed the tower 3,000 km down the entry track and held the cross-track position with the
  corrections (DC6-03-A1), inside the reach measured at 11 km/s (1,500 to 5,000 km downrange, about 300 km
  sideways). The along-track scatter left by DC6-03-A1 is absorbed here: no passing run lands outside 3.2 km.
- **The deceleration limit.** The guidance enforces 0.95 × the 10 g placeholder, i.e. 9.5 g. The criterion is
  checked against 9.5 g (stricter than DC6-07's 10 g); the highest passing run reaches 9.34 g. The 10 g criterion
  is therefore met with margin as well.
- **25 km is the end of entry guidance, not the catch.** The final states are the hand-over to DC-6c: geodetic
  altitude 25 km (geocentric about 20 km at 28.5°), ground-relative speed 486 to 661 m/s, flight-path angle −27° to
  −38°, mass 64.8 to 65.7 t (unchanged through the unpowered entry).

## 3. Method

- **New command:** `vtvl_orbit guided-state TDB_S --state x y z vx vy vz --target LAT_DEG LON_DEG [--log FILE]`.
  It takes an ECI entry state at a TDB epoch, computes the Earth rotation angle at that epoch (the project's
  convention: rotation angle only, no precession or nutation), and calls the Phase 16 `fly_guided` unchanged with
  the tower's geodetic point as target. It prints the guidance's limits, the result and the final state.
- **Driver:** `python -m vtvl.dc6b_entry --exe PATH --sweep FILE --campaign FILE --out DIR [--jobs N]`.
  - the 24 error-free entries come from the DC-6a sweep (entry time = injection time + burn + coast to entry);
  - the 3 × 201 campaign entries (the error-free run 0 and runs 1 to 200) come from the DC-6a hand-over;
  - per run: reached 25 km; peak g ≤ the printed limit; peak heat flux ≤ the printed limit; miss ≤ 5 km. A failed
    criterion is named. DC-6a's own verdict is carried alongside and never overwritten;
  - output `dc6b_entry.json`: per-run results, the final ECI state, its epoch and the mass (the DC-6c hand-over),
    and per-longitude summaries.
- **Error-free campaign runs (run 0):** misses of 1.58, 1.26 and 1.20 km at 0°, 330° and 225°; 8.40 to 8.41 g;
  3.29 to 3.31 MW/m²; 6 bank reversals; about 516 s from 120 km to 25 km.

## 4. Verification

- **Python, `python/tests/test_dc6b.py`:**
  - `guided-state` at an arbitrary epoch, given the Phase 16 `guided` mode's equatorial entry rotated by the Earth
    rotation angle the command reports, and the same geodetic target, reproduces the `guided` flight (miss within
    1 m; g, heat flux, heat load and duration to 1e-6; same reversals and outcome). This checks the handling of
    the epoch and the target independently of the DC-6 data;
  - incomplete input is refused;
  - the criteria: at the limit passes, above it fails; NaN never passes; the labels carry UNRESOLVED and E3.
- **C++:** no library code changed; `guided-state` is a command-line wrapper over the tested `fly_guided`, and the
  Python test above is its cross-check.
- **A criteria fix before the official numbers:** the first driver checked 10 g; it now reads the limit the
  guidance prints (9.5 g) so the check matches what the guidance enforces. No result changed.
- **Linux GCC 13 (2026-11-30):**
  - pytest fast: 406 passed, 2 skipped;
  - ctest: 3/3.
- **Windows MSVC (2026-11-30, owner's run):** ctest 321 of 321 passed (314 fast, 7 full). The first pytest
  call found no `test_dc6b.py` because the zip had not yet been extracted; after extracting and rebuilding
  (`vtvl_orbit.cpp` recompiled cleanly), `test_dc6b.py` and `test_dc6a.py` passed 8 of 8. The ctest run came
  before the rebuild; no library code changed, and the new command is covered by the pytest cross-check.
- **Run time:** 625 flights in about 8 minutes on 2 cores.

## 5. Open for the owner

- The 50 m/s allowance (from DC-6a): it is the only cause of failure to 25 km. Decide before DC-6c's landing
  budget is drawn from the propellant at entry.
- Whether a later increment should re-fly these entries with Phase 16's aerodynamic and density dispersions.

# DC-6c: the fall, the flip and the landing burn to the approach gate (report)

**ANALYSIS, HYPOTHETICAL VEHICLE (E3).** Specification `docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md` (DC6-05,
DC6-07, DC6-08, with amendments DC6-04-A1 and DC6-04-A2). 3-DoF point mass, J2 gravity, US Standard Atmosphere
1976, rotating Earth. The truth model is the guidance's nominal vehicle and atmosphere: only the entry states are
dispersed (by DC-6a). Every value is an UNRESOLVED placeholder: the fall's C_D 1.0 on 52 × 9 m, the 1,500 m flip at
20°/s, the 1.4 MN catch engines (minimum throttle 0.35, Isp 330 s at sea level, 375 s in vacuum), the 45°/s bank rate,
the S-08 gate box, the 5 km miss criterion. Linux GCC 13, 2026-12-02; Windows MSVC recorded in section 7.

## 1. Answer

**Under the amended entry guidance (45°/s bank rate, aim calibrated uprange), 127, 93 and 133 of 200 dispersed
runs reach the approach gate inside every criterion, at 0°, 330° and 225°.** 21 of the 24 error-free longitudes do.

| case | runs | pass end to end | far-off entries (miss over 5 km) | missed the gate | propellant left at the gate (min / median) |
| --- | --- | --- | --- | --- | --- |
| error-free, 24 longitudes | 24 | **21** | 0 | 3 (135°, 225°, 255°) | 0.44 / 2.56 t |
| 0°, dispersed | 200 | **127** | 14 | 59 | 0.02 / 3.23 t |
| 330°, dispersed | 200 | **93** | 15 | 92 | 0.05 / 3.01 t |
| 225°, dispersed | 200 | **133** | 13 | 54 | 0.13 / 3.57 t |

- **The far-off entries** (14, 15 and 13) are the DC-6a runs whose large corrections leave the tower out of the
  entry guidance's reach (DC-6b report). 1 or 2 of them per longitude also exceed the deceleration or heat-flux limit.
  Every other entry stays within 9.34 g and 3.73 MW/m².
- **Every other failure is the gate:** the landing burn cannot divert from where the fall ends. The pass rate falls
  with the distance of the flip point from the tower:

  | flip point from the tower | runs | gate reached |
  | --- | --- | --- |
  | under 450 m | 263 | 263 |
  | 450 to 550 m | 88 | 72 |
  | 550 to 650 m | 76 | 31 |
  | 650 to 750 m | 55 | 9 |
  | 750 to 900 m | 63 | 1 |
  | over 900 m | 40 | 0 |

  The largest divert that reached the gate was 754 m; the smallest that missed, 483 m. Over the reachable runs the
  flip point lies a median 483 m from the tower (90th percentile 852 m).
- **The 330° error-free entry is one of the misses** (flip point 850 m from the tower). Its calibration offset is
  the largest of the three (1.0 km), and re-aiming by it changed the guided flight enough to move the fall's end.
- **The gate is reached tightly.** The worst passing run is 1.7 m inside the 5 m position box and on the 5 m/s
  vertical-speed limit; the ZEM/ZEV burn is planned to stop at the gate, and its time to go was chosen by the
  prediction search (24.5 to 62.5 s).
- **Mass at the gate: 53.8 to 60.0 t,** of which 0.02 to 6.2 t is propellant. The burn used 4.7 to 10.7 t (ideal dv
  246 to 589 m/s), the flip 0.82 t.

## 2. How the result was reached (the fundamental issues, in order)

1. **The fall carries the spacecraft 4.9 to 9.5 km past the 25 km point** (median 7.6 km): about 500 m/s of
   horizontal speed bleeds off in the belly-first fall. With the guidance aimed at the tower (DC6-04), no run could
   reach it. **Owner decision DC6-04-A1** (2026-12-01): aim uprange by the fall's drift, solved per entry (one flight
   aimed at the tower gives the drift; the guidance is re-aimed at tower − drift). The aim lies about 6.3 km uprange.
2. **The landing burn can divert about 500 to 750 m; the guidance missed by about 1.3 km.** Measured on one run by
   moving the tower: 0 m left 5.8 t, 200 m 4.0 to 4.6 t, 500 m 0.2 to 1.5 t. Under DC6-04-A1 alone (the baseline,
   section 4) only 6, 11 and 7 of 200 runs and 0 of the 24 error-free entries reached the gate.
3. **Why the guidance missed: late bank reversals.** In the last 100 s the guidance flew fully lift-down and was
   still long. The reversals, turned through lift-up at the 15°/s rate, add range its constant-bank predictor does
   not see. As a SENSITIVITY on 27 runs at 0°, a shorter guidance cycle, a more accurate predictor and a different
   reversal deadband did not help; the bank rate did (median miss 1.5 km at 15°/s, 448 m at 30°/s, 527 m at 45°/s,
   with scatter 890 / 630 m, 280 / 160 m and 200 / 90 m along / across the track, around a steady short miss).
   With the steady miss also aimed out, 2, 34 and 40 of 61 runs at 0° reached the gate at 15, 30 and 45°/s.
   **Owner decision DC6-04-A2** (2026-12-02): the spacecraft's bank rate is 45°/s (placeholder; Phase 16's own value
   is unchanged), and the aim also removes the steady miss, measured on each longitude's error-free entry.
4. **What limits the result now: the aim's own noise.** Re-aiming changes the guided flight (its reversals) and so
   the 25 km state the fall starts from: the fall's end moves by a median 386 m between the two flights (90th
   percentile 670 m). The guidance's miss from its aim is a median 576 m (90th percentile 859 m), against 1,240 m
   under DC6-04-A1 alone.

## 3. Method

- **New module `src/orbit/descent.{hpp,cpp}`** and the command `vtvl_orbit descent TDB_S --state ... --mass KG
  --site LAT LON [--fall-only] [--segments FILE]`:
  - **fall:** belly-first, C_D 1.0 on L × D, no lift and no thrust, to 1,500 m geodetic height (the tower base is on
    the ellipsoid);
  - **flip:** the body axis turns toward the reverse of the air velocity at 20°/s (2° per 0.1 s guidance step) with
    the engines at minimum throttle, until within 1°; it takes 5.4 s;
  - **burn:** the recovery's ZEM/ZEV law to the S-08 gate (200 m above the tower base, at rest relative to the
    ground), turn-rate limited; the time to go is chosen by a prediction search, every 0.5 s from 1 to 120 s, the
    feasible one that leaves the most propellant. The recovery's own rule (ground speed over the planned
    deceleration) ignores the divert, so it is not used: **a method choice, open to the owner's review**;
  - **drag area by the angle of attack:** L·D broadside, π D²/4 engines first, A = L·D |sin α| + π D²/4 |cos α| in
    between (a cross-flow placeholder of ours, which only matters during the flip and the burn);
  - outcomes: gate reached, gate missed, propellant depleted, ground impact. A failed run is reported with its
    closest time to go, never forced.
- **Driver `python -m vtvl.dc6c_descent --exe PATH --sweep FILE --campaign FILE --out DIR [--jobs N]`:** per entry,
  the calibrated aim (DC6-04-A1, A2), then the guided entry (`guided-state --bank-rate 45`), then the descent from
  its 25 km state. The criteria of DC6-07 are named on failure. The options `--guidance-sensitivity`,
  `--no-calibrate`, `--runs` and `--lons` exist only for labelled SENSITIVITIES.
- **`guided-state` gained** `--period`, `--predictor-sample`, `--predictor-rtol`, `--deadband-low` and `--bank-rate`,
  which change Phase 16's settings for this command only, and report `settings_changed`. Phase 16's code is
  unchanged.
- **The steady miss used for the calibration** (east, north): 0° −535, −144 m; 330° −900, −403 m; 225° −608,
  −458 m; the 24 sweep longitudes −980 to −211 m east and −495 to +43 m north.

## 4. The record: the baseline under DC6-04-A1 alone (15°/s, aim by the drift only)

| case | pass | flip point from the tower (median) | guidance miss from the aim (median) |
| --- | --- | --- | --- |
| error-free, 24 longitudes | 0 of 24 | 1,198 m | 1,209 m |
| 0° / 330° / 225°, dispersed | 6 / 11 / 7 of 200 | 1,380 / 1,384 / 1,363 m | 1,262 / 1,358 / 1,268 m |

Kept in `/tmp/dc6c` (generated); not part of the official result.

## 5. Verification

- **Independent model (`python/vtvl/descent_ref.py`):** the same equations in Python, integrated with SciPy
  (DOP853, rtol 1e-11). The fall is integrated on its own to the flip height; the flip and the burn are re-flown from
  the C++ segments (each with its body axis and throttle command). On a DC-6b hand-over: fall end time within 6 µs,
  position within 0.05 mm; after the whole descent, position within 0.3 mm and the mass within 0.01 kg.
- **C++ (`tests/unit/test_dc6_descent.cpp`):**
  - the drag area at both ends;
  - the belly-first fall ends within 2 % of its terminal speed, with the horizontal speed bled off and no
    propellant used;
  - with the tower under the end of the fall, the gate is reached within the turn rate; the flip takes a quarter
    turn at 20°/s; the burn's ideal dv lies between the rocket equation at the sea-level and the vacuum Isp;
    the segments are contiguous;
  - a 5 km divert is reported as not reached, not forced;
  - determinism, and refusal of bad inputs.
- **Python (`python/tests/test_dc6c.py`, `test_dc6b.py`):** the fall and the replay against the C++ on a constructed
  hand-over; the gate reached; the flip at minimum throttle; the east/north offset; every criterion named; the
  official settings (45°/s); `guided-state`'s settings change the flight and are reported, and a bad one is refused.
- **Run time:** 627 entries (and 27 calibration flights) in about 30 minutes on 2 cores.

## 6. Open for the owner

- **The aim's noise** now limits the result (section 2, item 4). Options for a later step: iterate the aim with
  averaging, re-plan the aim during the entry, a higher flip for more divert, or lift steering in the fall.
- **The time-to-go search** (section 3) is a method choice of ours.
- **The hand-over to DC-6d:** the mass at the gate is 53.8 to 60.0 t; DC-1's spacecraft capture configuration
  assumes 69.8 t (16 t of residual propellant). DC-6d will have to use the arriving mass, and this changes DC-1's
  capture inputs.
- The truth model has no aerodynamic or density dispersion, as in DC-6b.

## 7. Verification log

- **Linux GCC 13 (2026-12-02):**
  - pytest fast: 412 passed, 2 skipped;
  - ctest: 3/3 (the unit-test program: 325 tests, 0 failed).
- **Windows MSVC (2026-12-02, owner's run):** the build was clean; ctest `-R DC6` passed 8 of 8 and pytest
  `test_dc6b.py` with `test_dc6c.py` 10 of 10; committed as `46f8802`.
- **DC-6d (2026-12-02):** the landing burn now ends at DC-1's gate (the DC-6d report); the results above are for the
  S-08 gate over the tower base.

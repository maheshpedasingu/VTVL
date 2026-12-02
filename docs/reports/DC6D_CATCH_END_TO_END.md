# DC-6d: the tower catch and the end-to-end campaign (report)

**ANALYSIS, HYPOTHETICAL VEHICLE (E3).** Specification `docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md` (DC6-06,
DC6-07, amendment DC6-06-A1). The whole chain, per run: the DC-6a site-targeted return (dispersed), the entry
guidance with the calibrated aim (DC6-04-A1, A2), the fall, the flip and the landing burn (DC-6c) to DC-1's gate,
then DC-1's spacecraft capture (CAP-1 to CAP-8). Every value is an UNRESOLVED placeholder. Linux GCC 13, 2026-12-02;
Windows MSVC recorded in section 5.

## 1. Answer

**End to end, from the dispersed lunar return to a captured spacecraft: 5, 4 and 11 of 200 runs at 0°, 330° and
225°, and 0 of the 24 error-free longitudes. Propellant is what stops it.**

| case | runs | at DC-1's gate | captured end to end | ran out of propellant in the capture | tower strike |
| --- | --- | --- | --- | --- | --- |
| error-free, 24 longitudes | 24 | 18 | **0** | 18 | 1 (after running out) |
| 0°, dispersed | 200 | 123 | **5** | 117 | 9 |
| 330°, dispersed | 200 | 92 | **4** | 88 | 7 |
| 225°, dispersed | 200 | 131 | **11** | 120 | 10 |

- **The capture needs 4.5 to 5.9 t of propellant** (about 26 to 34 s from the gate to cut-off, near hover, at 330 s).
  The spacecraft reaches the gate with a median 3.2 t. Of the 366 runs that reached the gate, 345 ran out before
  cut-off; 26 of them then struck the tower.
- **When the propellant lasts, the capture works:** of the 21 runs that did not run out, 20 were captured (every
  CAP criterion held; contact at 0.39 to 0.40 m/s, 0.02 to 0.13 m off the axis), and 1 struck the column after
  aborting.

  | propellant at the gate | runs | did not run out | captured |
  | --- | --- | --- | --- |
  | under 4.5 t | 259 | 0 | 0 |
  | 4.5 to 5.0 t | 33 | 0 | 0 |
  | 5.0 to 5.5 t | 39 | 3 | 2 |
  | 5.5 to 6.0 t | 30 | 14 | 14 |
  | over 6.0 t | 5 | 4 | 4 |

- **The captured runs keep 0.02 to 1.6 t** after cut-off.
- **The error-free runs fail too:** they reach the gate with 1.0 to 5.7 t. The one with 5.7 t was not among the
  18 at DC-1's gate; the 0° error-free run reached it with 5.16 t and ran out at 29.96 s, about a second before
  cut-off.

## 2. The fundamental issue: the propellant budget does not close

Following one error-free run (0°) through the mission, in tonnes of propellant:

| point | propellant on board |
| --- | --- |
| entry interface (DC-6a site-targeted return, error-free) | 11.9 |
| 25 km (no burn in the entry) | 11.9 |
| after the flip (0.82 t at minimum throttle) | 11.1 |
| at DC-1's gate, after the landing burn (5.9 t here) | 5.2 |
| used by the capture until it ran out, at 29.96 s (cut-off would have come about 1 s later) | 5.2 |

The approach gate is reached at rest, 100 m above the seat, and DC-1's approach then flies about 30 s near hover
(hold, align, a 0.5 m/s final descent). At 54 to 60 t that costs about 5 t: as much as the whole landing burn. The
S-05 reserve that DC-4 carried for the landing (3.3 t: 50 m/s deorbit and 150 m/s landing) was sized before any of
this was flown. DC-4a's margin (13.2 t at the 200 m/s allowance) is what reaches the entry interface: the spacecraft
cannot carry more without a tanker (DC-4b, DC-4c, built as specified but not needed until now).

**Owner decisions this opens** (nothing below is done):
1. **Refuel in orbit** (DC-4b, DC-4c): a tanker's propellant at the start would reach the gate.
2. **A shorter capture approach** for the spacecraft (DC-1's corridor and holds are placeholders tuned for safety,
   not propellant): for example a gate lower or closer to the seat, or the align hold shortened.
3. **A landing burn that ends lower or moving** (DC-1's own gate state moves at 2.5 m/s downward), so the approach
   flies less near hover.
4. **The reserve itself** (S-05): resize it from what DC-6 measured.
5. **The 200 m/s mid-course allowance** (DC4-06-A1) sets aside no propellant in this flight (only what each run
   used is burned); it is not what limits the result.

## 3. The propellant study (SENSITIVITIES, owner's answers "Study the propellant options" and "Test an upright, steady hand-over")

The official chain at 0°, runs 0 to 60 (the same error draws), with one thing changed at a time:

| variant | at DC-1's gate | captured | ran out in the capture | landing burn (median) | capture propellant when it lasts (median) | cut-off (median) |
| --- | --- | --- | --- | --- | --- | --- |
| A: official DC-6d | 38 | **2** | 36 | 7.6 t | 5.3 t | 31 s |
| B: burn ends moving 2.5 m/s down | 33 | 1 | 32 | | 5.2 t | 30 s |
| C: gate 50 m above the seat (not 100) | 35 | 3 | 32 | | 5.0 t | 29 s |
| D: shorter final descent (align at 3 m, 0.6 m/s) | 38 | 2 | 30 (and 6 aborts) | | 4.6 t | 23 s |
| B + C + D | 31 | 2 | 26 (and 3 aborts) | | 4.9 t | 26 s |
| E: +3 t at the entry interface | 57 | 4 | 50 | 7.7 t | 6.2 t | 35 s |
| F: +6 t at the entry interface | 57 | **21** | 26 | 7.4 t | 9.0 t | 50 s |
| K: +12 t at the entry interface | 57 | 31 | 11 (and 12 aborts, 3 strikes) | 8.7 t | 10.3 t | 51 s |
| L: +20 t at the entry interface | 57 | **46** | 2 (and 6 aborts, 3 strikes) | 9.4 t | 11.5 t | 54 s |
| H: burn must end upright (tilt ≤ 4°) and steady (≤ 0.5 m/s across), 0 t | 6 | 2 | 4 | 5.1 t | 5.3 t | 32 s |
| I: as H, +3 t | 7 | 1 | 5 | 9.8 t | 6.2 t | 34 s |
| J: as H, +6 t | 10 | 2 | 7 | 11.5 t | 7.2 t | 35 s |

Findings:
- **The gate's place and velocity and DC-1's final descent (B, C, D) save 0.3 to 0.7 t:** not enough. The burn
  already arrives moving down (median 3.3 m/s, up to 5 m/s, inside the S-08 box), so B changes little.
- **More propellant at entry helps twice:** more runs reach the gate (the divert has more to spend), and more can pay
  for the capture. +6 t catches 21 of 61 (34 %).
- **But the capture costs more as the mass grows** (5.3, 6.2, 9.0 t; 31, 35, 50 s): the heavier spacecraft reaches
  the gate more tilted (median 10°, 14°, 17°, up to 30°) and further off the axis. The burn's time-to-go search keeps
  the most propellant by ending anywhere in the S-08 box; DC-1's approach then settles those errors near hover.
- **Ending the burn upright and steady (H, I, J) does not work with this burn:** the ZEM/ZEV burn rarely ends
  within 4° of vertical; most runs miss the gate on tilt and drift, and those that reach it pay far more in the burn.
  Even upright, the capture costs about 5.3 t: about 30 s is built into DC-1's approach (about 13 s of transit
  from 100 m above the seat, then the alignment and the final descent).
- **At +20 t almost no run runs out;** the remaining failures are aborts and tower strikes in the capture, from
  the heavier spacecraft reaching the gate more tilted (median 28°). That is a hand-over problem, separate from the
  propellant.
- **The budget:** the landing burn (median 7.6 t) and the capture (5.3 t) need about 12.9 t; the spacecraft carries
  about 11.9 t at entry. Only more propellant moved the result. The next step is refuelling (DC-4b, DC-4c), sized from
  these numbers; a faster capture approach designed for the spacecraft would lower the need.

Tools added for the study (all off by default; the official results are unchanged): `vtvl_orbit descent
--gate-velocity VE VN VU` (the burn's target velocity at the gate) and `--gate-tol HPOS VPOS HSPD VSPD TILT` (the end
box, with a tilt check); the drivers' `--gate-velocity`, `--gate-above-seat`, `--extra-propellant`, `--capture-set`,
`--gate-tol` and `--skip-sweep`, each labelled SENSITIVITY in the output. A C++ test checks a burn ending moving down.

## 4. Method

- **Driver `python -m vtvl.dc6d_catch --tower-exe PATH --exe PATH --sweep FILE --campaign FILE --out DIR
  [--jobs N]`:** DC-6c's chain (`dc6c_descent`, with its calibrated aim and the 45°/s bank rate), then the
  capture of every run at the gate. It writes DC-6c's output for the new gate (`dc6c_descent_dc1_gate.json`) and the
  end-to-end result (`dc6d_catch.json`).
- **The gate (DC6-06-A1, "Retarget DC-6c to DC-1's gate"):** the landing burn now ends at DC-1's spacecraft gate,
  the centre of mass 12 m from the column on the catch axis and 180.8 m up (the hardpoint midpoint 100 m above the
  seat), with the tower's catch side facing east (UNRESOLVED placeholder). The S-08 box is kept around it. DC-6c
  with the new gate reaches it in 123, 92 and 131 of 200 runs and 18 of 24 error-free (against 127, 93, 133 and 21 at
  the S-08 gate over the tower base): the same flights, a gate 19 m lower and 12 m east.
- **The hand-over:** position and ground-relative velocity at the end of the burn, in the tower frame; the body axis
  as the burn left it (median 9.8° from vertical, at most 30.9°), with the hardpoints' roll as DC-1's upright
  vehicle; no body rates (the descent is 3-DoF); the arms open.
- **The mass (DC6-06-A1, "Each run's arriving mass"):** the run's mass at the gate; the placeholder inertias scaled
  with it (thin shell); the centre-of-mass station unchanged; `capture_spacecraft.toml` unchanged.
- **The capture's propellant (DC6-06-A1, "Add propellant to the capture"):** DC-1's capture (`fly_capture`) gained a
  mass flow, off by default. With it on, each 1 ms step burns thrust / (g0 Isp) at 330 s from what is left at the
  gate; the mass and both inertias fall with it; when the propellant runs out before cut-off, the engines and
  their attitude control stop (flame-out), and the outcome is `capture_failed` (or `tower_strike`) with the reason
  named. `vtvl_tower capture` takes `--set approach.isp` and `--set approach.propellant` and reports
  `propellant_used_kg`, `flameout_s` and `mass_end_kg`.
- **Sensing seeds:** DC-1's default for the error-free entries; the run number for the dispersed ones.
- **The capture runs 130 s,** as DC-1's scenario runs (room for cut-off and the 30 s hold of CAP-8).

## 5. Verification

- **C++ (`tests/unit/test_dc6_catch.cpp`):**
  - with the mass flow off (`isp 0`, the default), the capture's end state is identical to DC-1's, bit for bit;
  - with it on, the propellant used agrees with the thrust history integrated from the trace (within 1 %), and
    the end mass is the start mass less it;
  - running out is a failure, named in the reasons, never a capture;
  - a negative Isp is refused.
- **Python (`python/tests/test_dc6d.py`):** DC-1's gate as a centre-of-mass point (180.8 m, on the catch axis);
  the hand-over attitude (upright equals DC-1's gate state; a tilt is kept, the hardpoints' roll too); a catch with
  20 t of propellant is captured, with 1 t it runs out and fails; a run not at the gate is not captured.
- **DC-1 unchanged:** the DC-1 C++ tests (7) and the tower Python tests (51) pass with the new code.
- **Linux GCC 13 (2026-12-02):**
  - pytest fast: 416 passed, 2 skipped;
  - ctest: 3/3 (the unit-test program: 329 tests, 0 failed).
- **Windows MSVC (2026-12-02, owner's run):** the first build failed on `test_dc6_catch.cpp`: its helper struct was
  named `Setup`, which clashes with GoogleTest's `Test::Setup` (the offline shim used on Linux has no such member);
  the commit `78c0ca7` went through regardless. Renamed `CatchCase`; then the DC-1 and DC-6 tests passed 19 of 19
  and pytest 47 of 47; committed as `51d701c`.
- **Run time:** 627 entries and their captures in about 30 minutes on 2 cores.

## 6. Open for the owner

- The propellant budget (sections 2 and 3): refuelling adopted for +20 t at entry (DC4-01-A1, DC4-06-A2,
  2026-12-02); DC-4b, DC-4c, then DC-6e.
- The time-to-go search of the landing burn (DC-6c), still a method choice of ours.
- The tower's catch side (east) is a placeholder.

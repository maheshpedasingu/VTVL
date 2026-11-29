# DC-2: the booster landing-engine trade (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).** Specification `docs/specs/DC2_LANDING_ENGINE_TRADE.md`, approved
2026-11-29 as written. The nine identical engines (DC2-01) and every engine value are UNRESOLVED placeholders.
H2 (60 kPa), the S-08 gate box and every approved limit are unchanged. Reaching the approach gate is not capture.
Linux GCC 13 run, 2026-11-29; the DC-2 tests also pass on Windows MSVC (section 7).

## 1. Answer

**No.** None of the 72 landing-engine arrangements gets the booster to the approach gate under the approved limits,
for any of the four designs at either site. Under the stop rule (DC2-06), no new landing-engine placeholder is
proposed, and DC1-D1 stays as it is.

- **Six of the eight design-and-site pairs do not respond to the landing engines at all.** Across the reference
  and all nine arrangements, each pair has the same outcome and the same entry-burn propellant (bit-identical), and
  a peak q that agrees to 12 digits.
- **R2200_S500 run 1 downrange is the only pair that moves, and there the two RB-c blockers trade against each
  other:**
  - With **one engine** (fraction 1/9), the entry burn stops at **60.93 kPa**, 0.93 kPa over H2. The landing
    ignites but cannot reach the gate box.
  - With **two or three engines**, the entry completes **within H2 (59.90 kPa)** with 22.9 t left. Then no
    landing ignition reaches the gate, and the booster hits the ground 356 m from the site.
- **At the launch site**, every case stays blocked by entry q (135 to 151 kPa) or by propellant, as predicted in
  spec §3.

So the landing engines alone cannot rescue the return. The next decision is the owner's: the RB-c §5 levers
(section 5 below).

## 2. Reference: the current values reproduce RB-c

Reference values: landing fraction 0.10, minimum throttle 0.40, H2, entry fraction 0.30.

| design | site | outcome | entry burn | peak q (Pa), DC-2 | peak q (Pa), RB-c part 2 |
| --- | --- | --- | --- | --- | --- |
| baseline | downrange | ground impact | infeasible | 125354.08119691943 | 125354.08119691943 |
| R1800_S750 | downrange | ground impact | infeasible | 68461.83849640103 | 68461.83849640103 |
| R1400_S1250 | downrange | ground impact | infeasible | 81580.74056068325 | 81580.74056068325 |
| R2200_S500_run1 | downrange | ground impact | infeasible | 61210.622036353074 | 61210.622036353074 |
| baseline | launch | propellant depleted (boostback) | not flown | 157792.95306306338 | 157792.95306306338 |
| R1400_S1250 | launch | ground impact | infeasible | 135354.98912584587 | 135354.98912584587 |
| R2200_S500_run1 | launch | ground impact | infeasible | 150878.05411020867 | 150878.05411020867 |
| R1800_S750 | launch | propellant depleted (entry burn) | depleted | 141480.99511106746 | not run in part 2 (part 1: 141.5 kPa, depleted) |

All seven RB-c part 2 values are reproduced exactly, including the outcomes. RB-c part 2 did not run R1800_S750 at
the launch site; its DC-2 reference agrees with RB-c part 1 (`RB_c_GUIDED_PART1.md`, 141.5 kPa, depleted in the
entry burn).

## 3. R2200_S500 run 1, downrange (the only pair that responds)

Column notes:
- *After entry*: propellant left after the entry burn (start minus the entry burn; there is no earlier burn downrange).
- *T/W min*: thrust-to-weight at minimum throttle, at the dry mass and at the end mass (DERIVED).
- *Miss*: horizontal distance from the site at the landing ignition.

| case | fraction | min | peak q kPa | after entry t | left at end t | T/W min dry / end | ignition s | miss at ignition m | result |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| reference | 0.100 | 0.40 | 61.21 | 25.3 | 0.6 | 1.34 / 1.33 | 471.0 | 1,356 | ground impact before the gate time |
| N1_t0.40 | 0.111 | 0.40 | 60.93 | 24.8 | 2.3 | 1.48 / 1.46 | 474.8 | 984 | ground impact 233 m from the site, before the gate time |
| N1_t0.30 | 0.111 | 0.30 | 60.93 | 24.8 | 0.1 | 1.11 / 1.11 | 474.8 | 984 | gate missed: 537 m, 38 m low, 166 m/s horizontal, -11.4 m/s vertical |
| N1_t0.20 | 0.111 | 0.20 | 60.93 | 24.8 | 1.4 | 0.74 / 0.73 | 474.8 | 984 | gate missed: 381 m, 43 m low, 143 m/s horizontal, -9.9 m/s vertical |
| N2_t0.40 | 0.222 | 0.40 | 59.90 | 22.9 | 22.9 | 2.97 / 2.55 | none | — | no landing ignition reaches the gate; impact 356 m |
| N2_t0.30 | 0.222 | 0.30 | 59.90 | 22.9 | 22.9 | 2.23 / 1.91 | none | — | same |
| N2_t0.20 | 0.222 | 0.20 | 59.90 | 22.9 | 22.9 | 1.48 / 1.27 | none | — | same |
| N3_t0.40 | 0.333 | 0.40 | 59.90 | 22.9 | 22.9 | 4.45 / 3.82 | none | — | same |
| N3_t0.30 | 0.333 | 0.30 | 59.90 | 22.9 | 22.9 | 3.34 / 2.87 | none | — | same |
| N3_t0.20 | 0.333 | 0.20 | 59.90 | 22.9 | 22.9 | 2.23 / 1.91 | none | — | same |

The gate box is ≤ 5 m horizontal, |v_up| ≤ 5 m/s and ≤ 2 m/s horizontal, at 200 m. The two "gate missed" runs reach
the gate height, but hundreds of metres and over 140 m/s outside the box. They are not near misses.

What the table measures:

1. **The effect the spec asked about is real but small.** Two or three engines leave 1.96 t more for the entry burn
   than one engine (24.8 t → 22.9 t after the burn), and that is enough to bring peak q from 60.93 to 59.90 kPa,
   inside H2. The minimum throttle has no effect on the entry: the same engine count gives the same entry at every
   minimum.
2. **The same change breaks the landing.** With two or three engines, the landing-ignition search finds no
   ignition that reaches the gate, even where the minimum-throttle thrust is only 1.27 times the end weight (N2,
   0.20). With one engine, the burn ignites but is too weak to remove the speed, which was 984 m from the site at
   ignition.
3. **Lowering the minimum throttle helps one engine only a little.** At 0.30 and 0.20 the one-engine burn reaches
   the gate height instead of the ground. Only N1_t0.20 can hover at the dry mass (T/W 0.74).

## 4. The other seven pairs

Every row below has the same outcome, entry-burn propellant and peak q for the reference and all nine arrangements.
Peak q agrees to 12 digits; the entry-burn propellant is bit-identical. Only the derived thrust-to-weight changes.

| design | site | outcome (all 10 cases) | peak q kPa | after entry t | blockers | T/W min dry, grid range |
| --- | --- | --- | --- | --- | --- | --- |
| baseline | downrange | ground impact, no landing ignition found, 5.4 km away | 125.35 | 18.9 | entry q, landing timing | 0.67 – 3.99 |
| R1800_S750 | downrange | ground impact, no landing ignition found, 9.3 km away | 68.46 | 20.5 | entry q, landing timing | 0.77 – 4.60 |
| R1400_S1250 | downrange | ground impact, no landing ignition found, 11.0 km away | 81.58 | 21.4 | entry q, landing timing | 0.84 – 5.04 |
| baseline | launch | propellant ran out in the boostback | 157.79 | N/A | propellant (boostback) | 0.67 – 3.99 |
| R1800_S750 | launch | propellant ran out in the entry burn | 141.48 | N/A | propellant (entry burn) | 0.77 – 4.60 |
| R1400_S1250 | launch | ground impact, no landing ignition found, 124 m away | 135.35 | N/A | entry q, landing timing | 0.84 – 5.04 |
| R2200_S500_run1 | launch | ground impact, no landing ignition found, 597 m away | 150.88 | N/A | entry q, landing timing | 0.74 – 4.45 |

Why nothing changes here: according to the code (`booster6dof_guided.cpp`, entry burn), the protected reserve is
the planner's landing propellant only when the 3-DoF planner finds a landing that reaches the gate. Otherwise it is
the fixed S-05 reserve (400 m/s ideal from the dry mass), which does not depend on the landing engines. The
identical results fit the second branch. This is a reading of the code, not a measurement: the program does not
output which branch it used (section 6).

At the launch site, "after entry" is N/A. The boostback burn comes before the entry burn, and its propellant is not
in the program's output, so start minus the entry burn would overstate what is left. No estimate is given in its
place.

## 5. What is left (owner decisions; nothing below is done)

DC-2 changed only the landing engines, as approved. The RB-c §5 levers are unchanged and are the owner's:
- lift during entry;
- a different q limit than H2;
- an optimised guidance (for example, a landing-ignition logic for the one-engine case, which comes closest);
- a different mission.

DC-2 adds one measured fact for that decision: downrange, on R2200_S500 run 1, the entry limit and the landing are
each met by some arrangement (two engines for the entry, none for the landing). No single arrangement meets both.
Under DC2-06, no cases beyond the grid were run.

## 6. Findings about the outputs (proposed, not changed)

The guided 6-DoF output does not report three values that DC2-05 would have used:
1. Why the entry burn stopped: the final reason replaces it.
2. The protected landing reserve.
3. The boostback propellant.

Adding them would be a C++ output change outside DC-2 (the spec expected no C++ change). This is offered to the
owner and not done.

## 7. Method and verification

- **Driver:** `python -m vtvl.dc2_engine_trade --exe build/linux-gcc/vtvl_orbit --out DIR --candidates
  /tmp/rbc/R1800_S750 /tmp/rbc/R1400_S1250 /tmp/rbc/R2200_S500_run1`.
  - It reuses `rb_guided_study.run_case` unchanged, apart from a new optional `throttle_min` override.
  - The minimum throttle is global in the model, so it applies to every burn (identical engines).
  - The generated outputs (one JSON per case, a summary JSON and a summary table) stay outside the repository.
- **Tests:** `python/tests/test_dc2_engine_trade.py` (DC2-07).
  - Engine model: thrust N/9, minimum = throttle × thrust; out-of-range N and minimum throttle are rejected.
  - The grid and its labels; blocker classification; derived values.
  - Full test (`--full`): the reference reproduces RB-c part 2 for the baseline downrange, and two runs are
    identical.
- **Linux GCC 13 (2026-11-29):**
  - pytest fast: 370 passed, 2 skipped.
  - pytest `--full` on the DC-2 file: passed.
  - ctest: 3/3.
- **Windows MSVC (2026-11-29, owner's run):**
  - `test_dc2_engine_trade.py` with `test_rb_guided_study.py`: 21 passed.
  - `--full -k reference`: 2 passed. The reference reproduces RB-c part 2 (to 1e-6) and two runs are identical.
  - The 80-run grid itself was run on Linux only.
- **Timing:** 80 runs in about 30 minutes on 2 cores.

## Appendix: every run (generated)


| design | site | case | fraction | min | outcome | entry | peak q kPa | blockers | after entry t | T/W min dry | ignition s | left t |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| baseline | downrange | reference | 0.100 | 0.40 | GROUND_IMPACT | INFEASIBLE | 125.4 | entry q, landing timing | 18.9 | 1.20 | nan | 18.9 |
| baseline | downrange | N1_t0.40 | 0.111 | 0.40 | GROUND_IMPACT | INFEASIBLE | 125.4 | entry q, landing timing | 18.9 | 1.33 | nan | 18.9 |
| baseline | downrange | N1_t0.30 | 0.111 | 0.30 | GROUND_IMPACT | INFEASIBLE | 125.4 | entry q, landing timing | 18.9 | 1.00 | nan | 18.9 |
| baseline | downrange | N1_t0.20 | 0.111 | 0.20 | GROUND_IMPACT | INFEASIBLE | 125.4 | entry q, landing timing | 18.9 | 0.67 | nan | 18.9 |
| baseline | downrange | N2_t0.40 | 0.222 | 0.40 | GROUND_IMPACT | INFEASIBLE | 125.4 | entry q, landing timing | 18.9 | 2.66 | nan | 18.9 |
| baseline | downrange | N2_t0.30 | 0.222 | 0.30 | GROUND_IMPACT | INFEASIBLE | 125.4 | entry q, landing timing | 18.9 | 2.00 | nan | 18.9 |
| baseline | downrange | N2_t0.20 | 0.222 | 0.20 | GROUND_IMPACT | INFEASIBLE | 125.4 | entry q, landing timing | 18.9 | 1.33 | nan | 18.9 |
| baseline | downrange | N3_t0.40 | 0.333 | 0.40 | GROUND_IMPACT | INFEASIBLE | 125.4 | entry q, landing timing | 18.9 | 3.99 | nan | 18.9 |
| baseline | downrange | N3_t0.30 | 0.333 | 0.30 | GROUND_IMPACT | INFEASIBLE | 125.4 | entry q, landing timing | 18.9 | 2.99 | nan | 18.9 |
| baseline | downrange | N3_t0.20 | 0.333 | 0.20 | GROUND_IMPACT | INFEASIBLE | 125.4 | entry q, landing timing | 18.9 | 2.00 | nan | 18.9 |
| baseline | launch | reference | 0.100 | 0.40 | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | propellant (boostback) | nan | 1.20 | nan | 0.0 |
| baseline | launch | N1_t0.40 | 0.111 | 0.40 | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | propellant (boostback) | nan | 1.33 | nan | 0.0 |
| baseline | launch | N1_t0.30 | 0.111 | 0.30 | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | propellant (boostback) | nan | 1.00 | nan | 0.0 |
| baseline | launch | N1_t0.20 | 0.111 | 0.20 | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | propellant (boostback) | nan | 0.67 | nan | 0.0 |
| baseline | launch | N2_t0.40 | 0.222 | 0.40 | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | propellant (boostback) | nan | 2.66 | nan | 0.0 |
| baseline | launch | N2_t0.30 | 0.222 | 0.30 | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | propellant (boostback) | nan | 2.00 | nan | 0.0 |
| baseline | launch | N2_t0.20 | 0.222 | 0.20 | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | propellant (boostback) | nan | 1.33 | nan | 0.0 |
| baseline | launch | N3_t0.40 | 0.333 | 0.40 | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | propellant (boostback) | nan | 3.99 | nan | 0.0 |
| baseline | launch | N3_t0.30 | 0.333 | 0.30 | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | propellant (boostback) | nan | 2.99 | nan | 0.0 |
| baseline | launch | N3_t0.20 | 0.333 | 0.20 | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | propellant (boostback) | nan | 2.00 | nan | 0.0 |
| R1800_S750 | downrange | reference | 0.100 | 0.40 | GROUND_IMPACT | INFEASIBLE | 68.5 | entry q, landing timing | 20.5 | 1.38 | nan | 20.5 |
| R1800_S750 | downrange | N1_t0.40 | 0.111 | 0.40 | GROUND_IMPACT | INFEASIBLE | 68.5 | entry q, landing timing | 20.5 | 1.53 | nan | 20.5 |
| R1800_S750 | downrange | N1_t0.30 | 0.111 | 0.30 | GROUND_IMPACT | INFEASIBLE | 68.5 | entry q, landing timing | 20.5 | 1.15 | nan | 20.5 |
| R1800_S750 | downrange | N1_t0.20 | 0.111 | 0.20 | GROUND_IMPACT | INFEASIBLE | 68.5 | entry q, landing timing | 20.5 | 0.77 | nan | 20.5 |
| R1800_S750 | downrange | N2_t0.40 | 0.222 | 0.40 | GROUND_IMPACT | INFEASIBLE | 68.5 | entry q, landing timing | 20.5 | 3.07 | nan | 20.5 |
| R1800_S750 | downrange | N2_t0.30 | 0.222 | 0.30 | GROUND_IMPACT | INFEASIBLE | 68.5 | entry q, landing timing | 20.5 | 2.30 | nan | 20.5 |
| R1800_S750 | downrange | N2_t0.20 | 0.222 | 0.20 | GROUND_IMPACT | INFEASIBLE | 68.5 | entry q, landing timing | 20.5 | 1.53 | nan | 20.5 |
| R1800_S750 | downrange | N3_t0.40 | 0.333 | 0.40 | GROUND_IMPACT | INFEASIBLE | 68.5 | entry q, landing timing | 20.5 | 4.60 | nan | 20.5 |
| R1800_S750 | downrange | N3_t0.30 | 0.333 | 0.30 | GROUND_IMPACT | INFEASIBLE | 68.5 | entry q, landing timing | 20.5 | 3.45 | nan | 20.5 |
| R1800_S750 | downrange | N3_t0.20 | 0.333 | 0.20 | GROUND_IMPACT | INFEASIBLE | 68.5 | entry q, landing timing | 20.5 | 2.30 | nan | 20.5 |
| R1800_S750 | launch | reference | 0.100 | 0.40 | PROPELLANT_DEPLETED | DEPLETED | 141.5 | propellant (entry burn) | nan | 1.38 | nan | 0.0 |
| R1800_S750 | launch | N1_t0.40 | 0.111 | 0.40 | PROPELLANT_DEPLETED | DEPLETED | 141.5 | propellant (entry burn) | nan | 1.53 | nan | 0.0 |
| R1800_S750 | launch | N1_t0.30 | 0.111 | 0.30 | PROPELLANT_DEPLETED | DEPLETED | 141.5 | propellant (entry burn) | nan | 1.15 | nan | 0.0 |
| R1800_S750 | launch | N1_t0.20 | 0.111 | 0.20 | PROPELLANT_DEPLETED | DEPLETED | 141.5 | propellant (entry burn) | nan | 0.77 | nan | 0.0 |
| R1800_S750 | launch | N2_t0.40 | 0.222 | 0.40 | PROPELLANT_DEPLETED | DEPLETED | 141.5 | propellant (entry burn) | nan | 3.07 | nan | 0.0 |
| R1800_S750 | launch | N2_t0.30 | 0.222 | 0.30 | PROPELLANT_DEPLETED | DEPLETED | 141.5 | propellant (entry burn) | nan | 2.30 | nan | 0.0 |
| R1800_S750 | launch | N2_t0.20 | 0.222 | 0.20 | PROPELLANT_DEPLETED | DEPLETED | 141.5 | propellant (entry burn) | nan | 1.53 | nan | 0.0 |
| R1800_S750 | launch | N3_t0.40 | 0.333 | 0.40 | PROPELLANT_DEPLETED | DEPLETED | 141.5 | propellant (entry burn) | nan | 4.60 | nan | 0.0 |
| R1800_S750 | launch | N3_t0.30 | 0.333 | 0.30 | PROPELLANT_DEPLETED | DEPLETED | 141.5 | propellant (entry burn) | nan | 3.45 | nan | 0.0 |
| R1800_S750 | launch | N3_t0.20 | 0.333 | 0.20 | PROPELLANT_DEPLETED | DEPLETED | 141.5 | propellant (entry burn) | nan | 2.30 | nan | 0.0 |
| R1400_S1250 | downrange | reference | 0.100 | 0.40 | GROUND_IMPACT | INFEASIBLE | 81.6 | entry q, landing timing | 21.4 | 1.51 | nan | 21.4 |
| R1400_S1250 | downrange | N1_t0.40 | 0.111 | 0.40 | GROUND_IMPACT | INFEASIBLE | 81.6 | entry q, landing timing | 21.4 | 1.68 | nan | 21.4 |
| R1400_S1250 | downrange | N1_t0.30 | 0.111 | 0.30 | GROUND_IMPACT | INFEASIBLE | 81.6 | entry q, landing timing | 21.4 | 1.26 | nan | 21.4 |
| R1400_S1250 | downrange | N1_t0.20 | 0.111 | 0.20 | GROUND_IMPACT | INFEASIBLE | 81.6 | entry q, landing timing | 21.4 | 0.84 | nan | 21.4 |
| R1400_S1250 | downrange | N2_t0.40 | 0.222 | 0.40 | GROUND_IMPACT | INFEASIBLE | 81.6 | entry q, landing timing | 21.4 | 3.36 | nan | 21.4 |
| R1400_S1250 | downrange | N2_t0.30 | 0.222 | 0.30 | GROUND_IMPACT | INFEASIBLE | 81.6 | entry q, landing timing | 21.4 | 2.52 | nan | 21.4 |
| R1400_S1250 | downrange | N2_t0.20 | 0.222 | 0.20 | GROUND_IMPACT | INFEASIBLE | 81.6 | entry q, landing timing | 21.4 | 1.68 | nan | 21.4 |
| R1400_S1250 | downrange | N3_t0.40 | 0.333 | 0.40 | GROUND_IMPACT | INFEASIBLE | 81.6 | entry q, landing timing | 21.4 | 5.04 | nan | 21.4 |
| R1400_S1250 | downrange | N3_t0.30 | 0.333 | 0.30 | GROUND_IMPACT | INFEASIBLE | 81.6 | entry q, landing timing | 21.4 | 3.78 | nan | 21.4 |
| R1400_S1250 | downrange | N3_t0.20 | 0.333 | 0.20 | GROUND_IMPACT | INFEASIBLE | 81.6 | entry q, landing timing | 21.4 | 2.52 | nan | 21.4 |
| R1400_S1250 | launch | reference | 0.100 | 0.40 | GROUND_IMPACT | INFEASIBLE | 135.4 | entry q, landing timing | nan | 1.51 | nan | 5.9 |
| R1400_S1250 | launch | N1_t0.40 | 0.111 | 0.40 | GROUND_IMPACT | INFEASIBLE | 135.4 | entry q, landing timing | nan | 1.68 | nan | 5.9 |
| R1400_S1250 | launch | N1_t0.30 | 0.111 | 0.30 | GROUND_IMPACT | INFEASIBLE | 135.4 | entry q, landing timing | nan | 1.26 | nan | 5.9 |
| R1400_S1250 | launch | N1_t0.20 | 0.111 | 0.20 | GROUND_IMPACT | INFEASIBLE | 135.4 | entry q, landing timing | nan | 0.84 | nan | 5.9 |
| R1400_S1250 | launch | N2_t0.40 | 0.222 | 0.40 | GROUND_IMPACT | INFEASIBLE | 135.4 | entry q, landing timing | nan | 3.36 | nan | 5.9 |
| R1400_S1250 | launch | N2_t0.30 | 0.222 | 0.30 | GROUND_IMPACT | INFEASIBLE | 135.4 | entry q, landing timing | nan | 2.52 | nan | 5.9 |
| R1400_S1250 | launch | N2_t0.20 | 0.222 | 0.20 | GROUND_IMPACT | INFEASIBLE | 135.4 | entry q, landing timing | nan | 1.68 | nan | 5.9 |
| R1400_S1250 | launch | N3_t0.40 | 0.333 | 0.40 | GROUND_IMPACT | INFEASIBLE | 135.4 | entry q, landing timing | nan | 5.04 | nan | 5.9 |
| R1400_S1250 | launch | N3_t0.30 | 0.333 | 0.30 | GROUND_IMPACT | INFEASIBLE | 135.4 | entry q, landing timing | nan | 3.78 | nan | 5.9 |
| R1400_S1250 | launch | N3_t0.20 | 0.333 | 0.20 | GROUND_IMPACT | INFEASIBLE | 135.4 | entry q, landing timing | nan | 2.52 | nan | 5.9 |
| R2200_S500_run1 | downrange | reference | 0.100 | 0.40 | GROUND_IMPACT | INFEASIBLE | 61.2 | entry q, landing timing | 25.3 | 1.34 | 471.0 | 0.6 |
| R2200_S500_run1 | downrange | N1_t0.40 | 0.111 | 0.40 | GROUND_IMPACT | INFEASIBLE | 60.9 | entry q, landing timing | 24.8 | 1.48 | 474.8 | 2.3 |
| R2200_S500_run1 | downrange | N1_t0.30 | 0.111 | 0.30 | GATE_MISSED | INFEASIBLE | 60.9 | entry q, gate box | 24.8 | 1.11 | 474.8 | 0.1 |
| R2200_S500_run1 | downrange | N1_t0.20 | 0.111 | 0.20 | GATE_MISSED | INFEASIBLE | 60.9 | entry q, gate box | 24.8 | 0.74 | 474.8 | 1.4 |
| R2200_S500_run1 | downrange | N2_t0.40 | 0.222 | 0.40 | GROUND_IMPACT | COMPLETE | 59.9 | landing timing | 22.9 | 2.97 | nan | 22.9 |
| R2200_S500_run1 | downrange | N2_t0.30 | 0.222 | 0.30 | GROUND_IMPACT | COMPLETE | 59.9 | landing timing | 22.9 | 2.23 | nan | 22.9 |
| R2200_S500_run1 | downrange | N2_t0.20 | 0.222 | 0.20 | GROUND_IMPACT | COMPLETE | 59.9 | landing timing | 22.9 | 1.48 | nan | 22.9 |
| R2200_S500_run1 | downrange | N3_t0.40 | 0.333 | 0.40 | GROUND_IMPACT | COMPLETE | 59.9 | landing timing | 22.9 | 4.45 | nan | 22.9 |
| R2200_S500_run1 | downrange | N3_t0.30 | 0.333 | 0.30 | GROUND_IMPACT | COMPLETE | 59.9 | landing timing | 22.9 | 3.34 | nan | 22.9 |
| R2200_S500_run1 | downrange | N3_t0.20 | 0.333 | 0.20 | GROUND_IMPACT | COMPLETE | 59.9 | landing timing | 22.9 | 2.23 | nan | 22.9 |
| R2200_S500_run1 | launch | reference | 0.100 | 0.40 | GROUND_IMPACT | INFEASIBLE | 150.9 | entry q, landing timing | nan | 1.34 | nan | 10.2 |
| R2200_S500_run1 | launch | N1_t0.40 | 0.111 | 0.40 | GROUND_IMPACT | INFEASIBLE | 150.9 | entry q, landing timing | nan | 1.48 | nan | 10.2 |
| R2200_S500_run1 | launch | N1_t0.30 | 0.111 | 0.30 | GROUND_IMPACT | INFEASIBLE | 150.9 | entry q, landing timing | nan | 1.11 | nan | 10.2 |
| R2200_S500_run1 | launch | N1_t0.20 | 0.111 | 0.20 | GROUND_IMPACT | INFEASIBLE | 150.9 | entry q, landing timing | nan | 0.74 | nan | 10.2 |
| R2200_S500_run1 | launch | N2_t0.40 | 0.222 | 0.40 | GROUND_IMPACT | INFEASIBLE | 150.9 | entry q, landing timing | nan | 2.97 | nan | 10.2 |
| R2200_S500_run1 | launch | N2_t0.30 | 0.222 | 0.30 | GROUND_IMPACT | INFEASIBLE | 150.9 | entry q, landing timing | nan | 2.23 | nan | 10.2 |
| R2200_S500_run1 | launch | N2_t0.20 | 0.222 | 0.20 | GROUND_IMPACT | INFEASIBLE | 150.9 | entry q, landing timing | nan | 1.48 | nan | 10.2 |
| R2200_S500_run1 | launch | N3_t0.40 | 0.333 | 0.40 | GROUND_IMPACT | INFEASIBLE | 150.9 | entry q, landing timing | nan | 4.45 | nan | 10.2 |
| R2200_S500_run1 | launch | N3_t0.30 | 0.333 | 0.30 | GROUND_IMPACT | INFEASIBLE | 150.9 | entry q, landing timing | nan | 3.34 | nan | 10.2 |
| R2200_S500_run1 | launch | N3_t0.20 | 0.333 | 0.20 | GROUND_IMPACT | INFEASIBLE | 150.9 | entry q, landing timing | nan | 2.23 | nan | 10.2 |

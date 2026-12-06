# The dual-catch programme (DC-1 to DC-7): final validation and traceability (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).** The programme is `docs/specs/DC_DUAL_CATCH.md`, approved 2026-11-29.
Every value in it is an UNRESOLVED placeholder. Each step's own report holds the detail; this report states where the
programme ended, how it was verified, and what is open. 2026-12-06.

## 1. Answer

**The objective was one tower catching both stages of a lunar mission. Under the current placeholders, it is met for
the spacecraft and not for the booster.**

- **The spacecraft** flies the whole mission and is caught at all three towers:
  - launch, refuelling in orbit, the lunar flyby, entry, the descent and the tower catch;
  - in one linked run (DC-7), with all 30 joins passing at each tower;
  - 600 of 600 dispersed returns caught (DC-6e).
- **The booster's return reaches the tower's approach gate** (a first, DC-3), but it **cannot be caught**. It arrives
  with 5.3 to 6.9 t of propellant, and the tower's capture needs 14 to 25 t.

## 2. The programme, step by step

| Step | Question | Result (latest, official) | Report |
| --- | --- | --- | --- |
| DC-1 | Tower and capture mechanics | Both vehicles captured from prescribed gate states (CAP-1 to CAP-8). The failure scenarios fail as intended. Amendments: CAP-8-A1 (late-swing floor), DC1-D3-A2 (filtered hang damper). | spec DC1, DC6E (sections 0c, 0e) |
| DC-2 | Booster landing-engine trade | None of 72 arrangements feasible (RB-c's glide). 6 pass the entry within H2, then miss the landing. | DC2_LANDING_ENGINE_TRADE |
| DC-3 | Booster catch end to end | **Return:** after G-A1/G-A2 and the site fix, the margin plan at 481.3 s reaches the S-08 gate in 6-DoF: 0.47 m off, +2.5 m, 1.67 and −2.4 m/s; 5.34 t left. **Catch:** infeasible by propellant. DC-1's capture needs at least 14.1 t, or 21.4 t when the burn ends at the arms. **Closed** 2026-12-06. | DC3_GLIDE_PREDICTOR_STUDY, DC3_CAPTURE_STUDY, DC3_BOOSTER_CLOSURE (superseded in part) |
| DC-4 | Spacecraft propellant: refuelling in orbit | One tanker per mission: 47.7 t delivered, rendezvous in G3 with a final approach. Docking momentum and a forward separation push (SEP-01-A2); the craft 9.5 to 44.7 km apart during the TLI burn (SEP-05). Drag sensitivity: docking still achieved. | DC4A, DC4B (four reports), DC4C, DC4_REFUELLING_LEFTOVERS, DC4_DRAG_AND_TLI_SEPARATION |
| DC-5 | The lunar mission flown | 200 of 200 dispersed runs meet every criterion (corrections at most 46.4 m/s). | DC5A, DC5B, DC5C |
| DC-6 | Spacecraft entry, descent, flip and tower catch | **600 of 600** dispersed runs caught at the three towers; at least 10.6 t left after a catch. The landing laws end with the thrust vertical (DC6-06-A4). | DC6A to DC6E, DC6_CATCH_RATE_STUDY |
| DC-7 | Whole mission in one run, and the preview | All three towers caught (17.6, 13.6 and 18.4 t left), 30 of 30 joins each. The preview draws every phase (PV-01 to PV-07), with joins R1, R2 and D1. | DC7_WHOLE_MISSION, DC7_PREVIEW_COMPLETE |

## 3. Verification (final)

| Suite | Linux (GCC 13, this report) | Windows (MSVC, owner's runs 2026-12-06) |
| --- | --- | --- |
| C++ unit tests | 356 of 356 | ctest 357 of 357 |
| Python fast | (included below) | 452 passed |
| Python full (`--full`, every campaign and sweep) | **521 passed, 2 skipped**, 34.6 min | `test_dc7` full 5 of 5; `test_dc2` full and the DC-7 preview test passed. **The whole `--full` suite has not been recorded on Windows.** |

**The two Linux skips** are the viewer's Three.js tests. Three.js is not vendored in this checkout; the tests run on
the owner's.

**Cross-platform checks (Python against C++, independent references)** are part of the suites:
- the descent replayed by `descent_ref`;
- the refuelling ledger against SciPy;
- the free-return and correction outcomes;
- DC-7's joins, and the preview's R1, R2 and D1.

**Compiler-sensitive comparisons.** Two tests compared numbers bit for bit across compilers (the TLI retry and the
preview's DC-3 flight). They were corrected on 2026-12-06:
- the TLI retry is now forced by a test hook (`--fd-steps`);
- the DC-3 flight is compared to 1e-6, after MSVC differed from GCC by 1.3e-9 m.

No criterion was relaxed.

## 4. Traceability: from each decision to its tests

| Area | Specs / decisions | C++ tests | Python tests |
| --- | --- | --- | --- |
| Tower and capture | DC1, DC1-D3-A2, CAP-8-A1 | `test_dc1_tower` (7), `test_dc6_catch` (4) | `test_tower` (12), `test_tower_capture` (20), `test_tower_sequence` (7) |
| Booster 6-DoF and glide | RB, RB-06-A1 (G-A1, G-A2) | `test_phaseRB_booster6dof` (8) | `test_booster6dof` (18, 3 full), `test_rb_guided_study` (3), `test_dc2_engine_trade` (8, 1 full) |
| Booster landing burn | DC3A, stage 2, 2b, 2c, the site fix, N2_t0.30_arms | `test_dc3a_tracking` (5) | `test_landing_opt` (9, 2 full), `test_dc3a_stage2` (2, 1 full) |
| Refuelling | DC4, DC4B, DC4-leftovers, DRAG, SEP | `test_dc4_refuel` (4), `test_dc4_rendezvous` (11), `test_dc4_freereturn_park` (6) | `test_dc4_budget` (6), `test_dc4b` (11, 1 full), `test_dc4c` (4) |
| Lunar mission | DC5 | `test_dc5_tliburn` (6), `test_dc5_mcc` (5) | `test_dc5a_timing` (6), `test_dc5b_burn` (6), `test_dc5c_campaign` (8) |
| Entry to catch | DC6, DC6-06-A4 | `test_dc6_site` (3), `test_dc6_descent` (10) | `test_dc6a` to `test_dc6e` (24, 1 full) |
| Whole mission and preview | DC7, PV | — | `test_dc7` (3, 2 full), `test_preview_*` (11) |

Every decision is recorded in `docs/DECISIONS.md` with the owner's answer.

## 5. Open (none blocks what is claimed in section 1)

1. **The booster catch.** Two routes were recorded and not pursued:
   - a minimum-time capture guidance (a DC-1 redesign; about 5 to 7 t by estimate, against 6.9 t);
   - a landing burn that ends aligned within about 0.5 m of the catch axis, which needs better 6-DoF tracking.

   More propellant on arrival would be a vehicle question.
2. **The booster return's robustness.** One ignition of the window reaches the gate. No dispersion study exists.
3. **DC-7's booster is not DC-3's design.** DC-7's own booster (the no-payload ascent) has no return. What is drawn
   and recorded is DC-3's RB-c design (R2200_S500).
4. **The aerodynamic feed-forward (G-A2)** assumes the controller knows the vehicle's aerodynamics exactly.
5. **The Windows `--full` suite** has not been recorded (section 3).
6. **Every value is a placeholder.** None is sourced from a real vehicle.

## 6. Not claimed

No real vehicle is shown to fly this mission, to refuel in orbit, or to be caught by a tower. The booster is not
recovered.

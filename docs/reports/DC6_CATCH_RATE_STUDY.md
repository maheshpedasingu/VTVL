# DC-6: why the catch rate depended on the aim's calibration, and the fix (report)

ANALYSIS, HYPOTHETICAL VEHICLE (E3). Requested by the owner on 2026-12-05 ("Catch-rate sensitivity", in "make it
perfect"). Adopted:
- **DC6-06-A4:** the burn and settle laws end with the thrust vertical.
- **CAP-8-A1:** a negligible late swing passes.

Specs: `docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md`, `docs/specs/DC1_TOWER_CAPTURE.md`. Every value is an
UNRESOLVED placeholder.

## 1. Answer

**DC-6e now catches 600 of 600 at the three towers, and the no-error run at each.** Before, it caught 539 or 581,
depending on how the no-error run set the aim.

- **The cause:** a landing burn that ended near a hover left the settle unable to finish within 1° of upright. How
  many burns ended that way followed the aim. With the burn and settle ending upright, every run reaches the gate in
  both campaigns.
- **CAP-8:** the floor accounts for the last 17 catches. These are the stillest catches, and CAP-8's ratio test could
  not pass them.
- **The control campaign** (no separation, the other calibration) under the same rules: also 600 of 600. The
  sensitivity is gone.
- **DC-7** is rerun: all three towers caught, still exactly DC-6e's no-error rows, with more propellant left: 17.1,
  13.5 and 17.8 t (was 15.7, 8.8 and 16.4 t).

## 2. The cause

Measured over the 1,200 runs of the two campaigns (separation and control):

| The burn's vertical speed at its end (30 m above the gate) | Runs | Failed the settle |
| --- | --- | --- |
| −9 to −2.5 m/s | 871 | 0 |
| −2.5 to −1.5 m/s | 282 | 24 (8 %) |
| −1.5 to +6 m/s | 53 | 53 (100 %) |

- **The burn's box is loose.** It must end within ±5 m/s vertically and 2 m/s sideways of its target (at rest, 30 m
  up). The time to go that keeps the most propellant pushes it to the box's edges: every run ends at 1.8 to 2.0 m/s
  sideways, and either still descending at about 3.5 m/s or near a hover.
- **The ZEM/ZEV settle cannot finish upright from a hover.** Its acceleration is linear in time, so it does not end at
  zero. From a hover it needs a long settle, and its thrust swings back to the 2° cap at the end: outside the 1° box,
  at every time to go tried (run 0°/84: closest tilt 2.10° at 60 s).
- **The descending runs pass partly by luck of the model.** For the first second of the settle the vehicle is still
  tilted from the burn, about 24° and pointing against its sideways speed, so it brakes that speed while it turns
  upright.
- **The aim's calibration changes how many burns end near a hover.** It moved by 180 to 400 m between the two
  campaigns, and that alone gave 59 against 18 settle failures, with only 2 runs in both.

## 3. What was tried (the same returns; SENSITIVITIES, then adopted)

| Variant | Separation campaign: at the gate / caught | Control campaign: at the gate / caught | Descent propellant (median, max) | Least left after a catch |
| --- | --- | --- | --- | --- |
| DC-6e as it was (ZEM/ZEV burn and settle) | 582 / 581 | 541 / 539 | 10.8 t, 25.4 t | 0.8 t |
| The settle law ending upright | 600 / 575 | 591 / 534 | | 5 kg |
| **The burn and the settle ending upright (DC6-06-A4)** | **600 / 583** | **600 / 584** | **9.8 t, 15.5 t** | **10.7 t** |
| DC6-06-A4 and CAP-8-A1 (official) | **600 / 600** | **600 / 600** | | 10.7 t (control 9.6 t) |

- **The settle law alone** rescues the gate but needs settles of 53 to 59 s (9 to 11 t). The captures then run out of
  propellant: aborts before contact, CAP-2 overspeed and flame-outs.
- **With both laws** the burns are shorter (median 5.9 t of propellant, against 8.5 t). In the runs examined they end tilted about
  11°, not up to 50°, and the settle takes 10 to 15 s.
- **The law:** with ZEM and ZEV the kinematic misses to the target, the total acceleration is quadratic in time, and
  meeting the position, the velocity and zero total acceleration at the end gives a = 12 ZEM/tgo² − 6 ZEV/tgo − g.
  The tilt cap, the 1 s time-to-go floor and the time-to-go searches are kept.

## 4. CAP-8 (CAP-8-A1)

- With DC6-06-A4, the 17 catches that still failed all failed CAP-8 only ("the swing does not decay"). They had near-
  perfect contact: 0.39 m/s down, 0.001 to 0.024 m off the axis, tilt 0.006 to 0.05°.
- Their early swing was 0.013 to 0.026 °/s and their late swing 0.007 to 0.015 °/s, both below half the rate sensor's
  1σ (0.05 °/s). Passing catches had an early swing of 0.04 to 0.10 °/s.
- **CAP-8 now also passes a late swing at most 0.02 °/s.** The ratio test is kept.
- **DC-1's own study** (40 seeds, three clearances, every scenario) gives identical results with the floor at 0 and at
  0.02 °/s.

## 5. Verification

- **C++:** `DC6Descent.TerminalVerticalLawsEndUprightAndAreOffByDefault`.
  - The option is off by default.
  - It reaches the gate inside the box, within 0.5° of upright, with the last settle command along the vertical.
  - It hands over less tilted than ZEM/ZEV.
- **Python:**
  - `test_dc6e.py::test_terminal_vertical_laws_replay_and_end_upright`: the C++ segments re-flown by the independent
    reference reach the same end (5 cm, 1 mm/s).
  - `test_tower_capture.py::test_cap8_floor_passes_a_negligible_late_swing_only`: a floor below the late swing fails,
    a floor above it passes, and the independent recomputation from the trace agrees, for both vehicles.
  - The criteria test keeps the floor off when it trips CAP-8's ratio.
- **The campaigns:** DC-6e separated (official) 600 of 600; the control campaign 600 of 600; DC-7, 30 of 30 joins
  at each tower and DC-6e's rows exactly.

## 6. Not claimed

This is a 3-DoF descent with placeholder limits; the attitude and thrust are not controlled together (Phase 30's 6-DoF
landing). 600 of 600 is a result of these placeholders, not a margin for a real vehicle.

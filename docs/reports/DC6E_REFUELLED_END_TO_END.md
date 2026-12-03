# DC-6e: the mission at the refuelled mass, end to end (report)

**ANALYSIS, HYPOTHETICAL VEHICLE (E3).** Specification `docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md` (DC-6e, added by
DC4-06-A2; amendment DC6-01-A1 of 2026-12-02 below) and `docs/specs/DC4_ORBITAL_REFUELLING.md` (DC4-06-A3, A4). The
owner's answers of 2026-12-02: "65,702 kg, guidance knows (Recommended)" and "All three, DC-4c per longitude
(Recommended)". True states, 3-DoF, G3 to the entry interface; the Phase 16 entry model and guidance; DC-6c's descent;
DC-1's capture. Every value is an UNRESOLVED placeholder. Linux GCC 13, 2026-12-02; the Windows run is not yet recorded.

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

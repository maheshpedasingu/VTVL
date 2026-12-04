# DC-3a stage 2c: aiming the entry burn (report, stopped at a fundamental issue)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).**
- Spec: `docs/specs/DC3A_STAGE2C_ENTRY_AIM.md`, approved 2026-12-04. Amendment S2c-A1 (predict through the burn's
  end) approved the same day.
- Case: N2_t0.30. Every value is an UNRESOLVED placeholder. Reaching the approach gate is not capture.

## 1. Answer

**Aiming the entry burn makes the miss worse, not better.** Both versions of the law tried tilt the burn by the
full 3° cap from start to end:

| Run | Entry: peak q (H2 60 kPa) | Propellant left after entry | Predicted ballistic miss at burn end | Glide's ground miss |
| --- | --- | --- | --- | --- |
| No aim (RB-c, unchanged) | 59.90 kPa | 22.85 t | 452 m | **356 m** (along track −356, across −8) |
| Aim, coast-from-now miss (S2c-02 as approved) | 59.77 kPa | 27.37 t | 3,793 m | 3,773 m |
| Aim, miss through the burn's end (S2c-A1) | 59.87 kPa | 28.23 t | 5,177 m | 5,151 m (along +4,994, across +1,261) |

H2 holds in every run. The aimed runs end the entry burn 4.5 to 5.4 t earlier, so more propellant is left. No burn
was planned from these glides: their miss is far beyond the landing burn's reach (about 215 m).

## 2. Why: three findings

1. **The miss is along the track, and the entry burn's length sets it.** The unaimed glide lands 356 m short,
   almost exactly along its track (8 m across). The along-track impact depends on when the entry burn stops. The
   burn stops at the first 0.1 s check where the coast prediction's peaks are within H2. One check is about 4 m/s
   of the burn, which is of the order of hundreds of metres at the ground. So **the stop test's granularity alone
   is about as large as the miss being removed**, and the impact jumps from one check to the next.
2. **The miss sensitivity is therefore not smooth.** Finite differences of a quantity that jumps give a poor
   Jacobian, and the law saturates. The approved law's first form had a separate error: at the burn's start the
   coast-from-now miss is 63 km, because the burn itself removes almost all of it.
3. **Along-track aiming fights H2.** Landing farther along the track means less deceleration, so the burn would
   have to stop earlier. But it already stops at the first moment H2 is met (59.90 kPa of 60), so stopping earlier
   breaks H2. Tilting the thrust in the vertical plane changes the flight-path angle, and with it when the burn
   stops. In the aimed runs that moved the impact by kilometres (an overshoot of 5 km), not hundreds of metres.

Finding 1 is a likely cause inferred from the numbers above. It has not been separately measured; that would be the
first step of any next attempt.

## 3. What this means for DC-3a

DC-3a as structured is at its limit for this cell. These are the three pieces of evidence:
- the landing burn with the 6-DoF aerodynamics reaches at best 185 m;
- the glide is on its fin-trim cap;
- the entry burn's along-track aim is set by its own stop test and bounded by H2, with 0.1 kPa of room.

## 4. Options (owner's decision; nothing done)

1. **Measure finding 1, then make the entry cutoff continuous.** Find the exact time the predicted peaks meet H2
   between checks, and cut the thrust there. Then aim only across the track (the lift axis c), leaving the
   along-track impact to the cutoff, and see what along-track miss is left. This changes the approved entry burn.
2. **More glide authority.** Raise the fin area or limit placeholders, or the trim fraction (0.9), so the glide can
   remove a few hundred metres. These are placeholders of RB-a and RB-c-1.
3. **Accept that this cell cannot reach the gate under the current placeholders**, record DC-3a's result, and
   return to the remaining DC programme items (DC1-D1 reconciliation, CAP-8, the DC-4 open items), with DC-3 and
   DC-7 still blocked.

## 5. Verification of what was built

- `--entry-aim [TAU CAP]` is off by default. All existing C++ tests are unchanged.
- Unit test: no tilt without a miss, the expected tilt for a given miss, and the cap holds.
- A run with the cap at 0° reproduces the unaimed glide's miss to 1e-11 m.

## 6. Not claimed

No real booster is shown to land or be caught.

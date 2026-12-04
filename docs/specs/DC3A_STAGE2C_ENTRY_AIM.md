# DC-3a stage 2c: aim the entry burn at the site (specification)

**Status: APPROVED (2026-12-04, "Approve as proposed (Recommended)"); built; S2c-A1 APPROVED (2026-12-04, "Predict
through the burn's end (Recommended)"). Stopped at a fundamental issue: `docs/reports/DC3A_STAGE2C_ENTRY_AIM.md`.**
- Owner's choice of 2026-12-04 for step 2: "Aim the entry burn".
- Follows stage 2b, step 1 (`docs/reports/DC3A_STAGE2B_AERO_PLANNER.md`). With the 6-DoF aerodynamics and the 10°
  angle-of-attack limit, the landing burn can remove at best about 215 m of the glide's ~400 m miss; about 185 m is
  left.
- Analysis of hypothetical vehicles (E3). Every new value is an UNRESOLVED placeholder. Reaching the approach gate
  is not capture.

## 1. The idea

**Today the entry burn fires straight against the air-relative velocity.** It stops when the predicted peaks are
within H2 and the heat limit. Whatever ground miss the coast then carries, the glide has to remove, and its
fin-trim cap (4.1°) leaves about 356 m.

**A small tilt of the entry burn away from retrograde changes the impact point a lot.** The burn ends about 100 s
before the ground, so each m/s of sideways velocity moves the impact by very roughly 100 m (less, once the drag
damps it). Removing 400 m should need a few m/s, which is a tilt of a degree or two over the burn.

## 2. Fundamental issues stated first

1. **H2 has almost no room.** This cell's entry ends at 59.90 kPa against 60 kPa. Tilting the burn takes a little
   of its retrograde effect (1 − cos 2° = 0.06 %), and the burn ends when the predicted peaks are within the limits,
   so it should simply run slightly longer. That costs propellant from the landing: today 22.85 t is left after the
   entry. Whether H2 still holds is checked, never assumed or relaxed.
2. **The entry burn is aimed with a point-mass prediction, as the glide is**: the ballistic impact with no glide
   and no lift (RB-c's predictor, angle of attack 0). The glide then trims what is left, so its cap is spent on the
   residual, not on the whole 400 m.
3. **Changing the entry changes everything after it.** The glide, the hand-over state and the landing windows are
   new, so stage 2b's planner (with the aerodynamics) has to be run again from the new glide.

## 3. What stays fixed

- H2 (60 kPa), the heat limit, 4 g, the 10 °/s turn rate, and the landing reserve rule of the entry burn.
- The glide law and its cap, the 6-DoF model, the vehicles.
- Two of nine engines at 0.30 (DC3a-A2).
- The stage-2 tracking law, and stage 2b's planner with its 10° / 2 kPa limit.
- **With the option off, the approved RB-c entry is unchanged.**

## 4. Proposed decisions

| ID | Proposal |
| --- | --- |
| S2c-01 | **Option `--entry-aim` on `vtvl_orbit recover --guided6`, off by default.** During the entry burn the thrust direction is the retrograde direction tilted by a steering angle; nothing else in the entry changes. |
| S2c-02 | **The steering law.** At every guidance update (0.1 s, the entry's existing prediction period): (1) predict the ballistic impact miss (east, north) with RB-c's predictor (angle of attack 0); (2) its sensitivity to 1 m/s of velocity along the predictor's two lift axes (finite differences); (3) the velocity change that cancels the miss, Δv = −J⁻¹ miss; (4) a sideways acceleration Δv / τ, with **τ = 3 s** (UNRESOLVED), as a tilt from retrograde of atan(a_side / a_thrust), **capped at 3°** (UNRESOLVED). |
| S2c-03 | **Aim point**: the tower's site, the same target the glide uses. |
| S2c-04 | **Cases**: N2_t0.30 only. (1) Fly the guided 6-DoF return with `--entry-aim`. (2) Report the entry (peak q against H2, propellant), the miss at the end of the entry burn and at the glide's end, and the glide's angle of attack against its cap. (3) Rerun stage 2b's planner on the new glide. (4) If a burn exists, fly stage 2 (three ignitions, two plans). |
| S2c-05 | **Success**: as DC3a-06, the full S-08 gate box in the 6-DoF flight with every limit kept, **H2 included**. If the aimed entry breaks H2, the case fails; the limit is not relaxed. |
| S2c-06 | **Verification.** (a) With the option off, RB-c and DC-2 reproduced exactly (existing tests). (b) The steering is zero when the predicted miss is zero, and bounded by the cap (unit test). (c) On a synthetic entry, the aimed burn reduces the predicted miss at the burn's end compared with the unaimed one (unit test). (d) Determinism. |

## 5. Expected result, stated before running (to be checked, not assumed)

The impact miss at the end of the entry burn should fall from hundreds of metres to tens. The glide should then
come off its cap for part of the time, and hand over well within 200 m. Whether stage 2b's planner then finds a
burn, and whether H2 still holds at 59.9 kPa, are open questions.

## 6. Deliverables

- C++: `booster6dof_guided.cpp/.hpp` (`EntryAim`, the steering in the entry loop); `vtvl_orbit.cpp`
  (`--entry-aim [TAU CAP_DEG]`); unit tests.
- Python: `landing_opt.py` flies the track with the option.
- Report `docs/reports/DC3A_STAGE2C_ENTRY_AIM.md`; DECISIONS entries.

## 7. Not claimed

No real booster is shown to land or be caught.

## 8. Amendments

**S2c-A1 (APPROVED 2026-12-04, "Predict through the burn's end (Recommended)").** Found on the first run: S2c-02's
coast-from-now miss is 63 km at the burn's start, because the burn itself removes almost all of it. The miss is now
predicted with the rest of the entry burn flown retrograde (point mass, Ideal mode, 0.1 s steps), testing the
entry's stop condition every 0.5 s (both UNRESOLVED), then the coast. The law still saturates; see the report.

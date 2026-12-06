# DC-4b: the rendezvous in the same gravity as the spacecraft's coast (specification)

**Status: APPROVED (2026-12-04, "Approve and adopt for DC-4c (Recommended)"); built and adopted:
`docs/reports/DC4B_G3_RENDEZVOUS.md`.**
- Owner's direction of 2026-12-04: "J2/G3 docking difference (Recommended)", an open item of the DC-4c report
  (section 2, item 4).
- Analysis of hypothetical vehicles (E3): point masses, impulsive burns, no drag. Every value is an UNRESOLVED
  placeholder.

## 1. The problem

**The tanker docks with a spacecraft that is not where the mission's spacecraft is.**
- DC-4b flies the rendezvous in J2 (DC4-04). The spacecraft's coast from insertion to its TLI is G3: Earth with J2,
  plus the Moon and Sun from the JPL tables (DC-5a).
- At the docking time the two models put the spacecraft 250 to 370 m apart (DC-4c: 356 m at 0°).
- So the tanker meets the J2 spacecraft, while the TLI departs from the G3 one.

## 2. Fundamental issues stated first

1. **One model for both.** The fix is to fly the rendezvous in G3, the model of the coast it interrupts. Then the
   spacecraft at contact is the G3 spacecraft by construction. DC4-04 asked for "the existing J2 propagator". This
   changes it for DC-4b and DC-4c, with the owner's approval; J2 stays the default.
2. **Several J2-only shortcuts in the rendezvous code must become time-aware.** The Moon and Sun terms depend on the
   time, so these have to take the time:
   - the LVLH frame's exact rotation;
   - the "local circular speed" (from the local radial gravity);
   - the node matching before launch (the spacecraft propagated to the tanker's insertion).

   The HCW first guesses stay; the Newton corrections already work on the propagated states.
3. **Docking's momentum is still not modelled.** The tanker arrives at 0.05 m/s, which would change the 155 t
   spacecraft's velocity by about 0.025 m/s. DC-4 has never modelled it, and this spec doesn't either. It is stated,
   as now.
4. **Run time grows.** G3 propagation interpolates the tables, so DC-4b's seven days and DC-4c's plans will take
   several times longer (still minutes).

## 3. Proposed decisions

| ID | Proposal |
| --- | --- |
| G3R-01 | **Option `vtvl_orbit rendezvous --g3 MOON SUN --epoch TDB_S`** (TDB seconds since J2000 at t = 0, the tanker's insertion). Both craft are propagated in G3. The frame rotation and the circular speed take the time. Off by default: J2, as DC-4b. |
| G3R-02 | **The driver** (`dc4b_rendezvous.tanker_day`, option `--g3`): the spacecraft is propagated to the tanker's insertion in G3 from its own insertion epoch, and the rendezvous gets `--g3` and the epoch. The node matching is unchanged in method. |
| G3R-03 | **Adopted for DC-4c** (`dc4c_campaign.G3_RENDEZVOUS = True`). DC-4c's check `j2_vs_g3_at_contact_m` becomes the distance between the rendezvous's spacecraft at contact and the G3 coast's, which should be about zero. |
| G3R-04 | **Consequences.** (a) DC-4b's seven days in G3: dv, propellant, contact and docking, compared with J2. (b) DC-4c per longitude: tanker count, day, fill, timing. (c) DC-6e only if the spacecraft's state at TLI changes. It should not: its coast is already G3, and docking does not change it (G3R issue 3). |
| G3R-05 | **Verification.** (a) The rendezvous's spacecraft at contact equals a separate G3 propagation of it (`propagate g3`) to the millimetre. (b) The C++ burns re-flown in the independent Python G3 model (`orbit.HorizonsTable`, as DC-5a) reach the same contact (tolerance stated with the result). (c) Option off: DC-4b unchanged. (d) Determinism. (e) `--g3` without the epoch, or with unreadable tables, is refused. |

## 4. Expected result, stated before running (to be checked, not assumed)

The Moon and Sun pull both craft almost equally, so the relative motion barely changes. dv and propellant should
move by under 1 %, docking should still pass, and the 250 to 370 m difference should drop to millimetres.

## 5. Not claimed

No real vehicle is shown to rendezvous. Point masses, attitude assumed held, no navigation or execution errors.

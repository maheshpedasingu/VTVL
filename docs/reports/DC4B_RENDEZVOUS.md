# DC-4b: the tanker's rendezvous with the waiting spacecraft (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).** Specification `docs/specs/DC4_ORBITAL_REFUELLING.md` (DC4-03, DC4-04,
DC4-07, DC4-08; amendments DC4-01-A1 and DC4-06-A2). Placeholders chosen by the owner on 2026-12-02 ("170 km,
half-orbit steps"): the phasing orbit at 170 km, the HCW transfer to the hold point and the closing each half an orbit,
one orbit at the hold point. Point masses, impulsive burns, J2 gravity (the existing propagator), no drag, no
navigation or execution errors, attitude assumed held. Every value is an UNRESOLVED placeholder. Linux GCC 13,
2026-12-02; the Windows run is not yet recorded.

## 1. Answer

**The tanker reaches the spacecraft and docks inside every DC4-04 criterion on each of the 7 days tried, for 46 to
68 m/s and 2.1 to 3.0 t of its own propellant.** Its launch margin (9.3 t beyond its reserve, DC4-03) covers this;
the 90 t in the payload tank is untouched.

The spacecraft: the no-payload ascent launched at the DC-6a design for the 0° tower (2027-01-27 21:01:23 UTC),
155.5 t at insertion, waiting in its 200 km, 28.5° orbit. The tanker: the same vehicle with the 100 t payload tank
(Phase 18c), 166.4 t at insertion, launched on the days after it:

| tanker launch (UTC) | phasing wait | contact (UTC) | total dv | propellant | launch shift from the node match | lateral offset at contact | approach speed |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 2027-01-28 20:55:35 | 1.71 d | 2027-01-30 18:59 | 67.1 m/s | 3.01 t | +59 s | 2.0 cm | 0.30 m/s |
| 2027-01-29 20:20:39 | 1.13 d | 2027-01-31 04:32 | 46.3 m/s | 2.08 t | +46 s | 2.4 cm | 0.30 m/s |
| 2027-01-30 19:45:44 | 0.54 d | 2027-01-31 14:05 | 63.1 m/s | 2.83 t | +26 s | 5.7 cm | 0.29 m/s |
| 2027-01-31 19:15:27 | 7.66 d (one lap later) | 2027-02-08 16:15 | 53.1 m/s | 2.39 t | +278 s | 5.3 cm | 0.29 m/s |
| 2027-02-01 18:40:31 | 7.07 d | 2027-02-09 01:06 | 67.5 m/s | 3.03 t | +249 s | 2.3 cm | 0.29 m/s |
| 2027-02-02 18:05:36 | 6.48 d | 2027-02-09 10:40 | 54.0 m/s | 2.42 t | +224 s | 0.0 cm | 0.30 m/s |
| 2027-02-03 17:30:40 | 5.91 d | 2027-02-09 20:13 | 63.1 m/s | 2.83 t | +206 s | 1.1 cm | 0.29 m/s |

- **Docking (DC4-04):** relative speed after the last impulse below 1e-12 m/s (≤ 0.10); lateral offset 0 to 5.7 cm
  (≤ 0.20 m); misalignment not computed (attitude assumed held, as DC4-04 allows).
- **The braking at contact is an idealisation.** DC4-04's two-impulse closing brakes at the moment of contact; just
  before it the tanker approaches at 0.29 to 0.30 m/s, three times the docking criterion. A real closing needs a
  final slow approach (more impulses, or a standoff and a straight-line approach). This is stated, not hidden: the
  criterion passes only because the model brakes at contact. It is open for the owner (section 5).
- **Where the dv goes** (day 1): lowering 8.9 and 12.6 m/s, raising 5.5 and 5.4 m/s, the transfer to the hold point
  16.1 and 17.9 m/s, the plane correction 0.1 m/s, the closing 0.3 and 0.3 m/s. The transfer to the hold point varies
  most (7 to 34 m/s over the days): the raise aims at the spacecraft's instantaneous radius, which the J2 field makes
  oscillate by about 10 km, as it does the phasing orbit's; the tanker arrives 3 to 24 km below the spacecraft, and the
  half-orbit HCW transfer pays for that.

## 2. Fundamental issues met, and how

1. **J2 makes "circular" ambiguous.** The first version set the circular speed from the point-mass formula; in the
   J2 field the phasing orbit then ranged from 136 to 153 km instead of 170 km, and the phasing drift was 2.7 times
   the Kepler estimate. The burns now set the local circular speed from the local radial gravity (J2 included), and the
   phasing drift is measured over one day of the propagated orbit before the wait is solved.
2. **Half-orbit legs cannot move the cross-track position** (z(T) = −z0 whatever the impulse). The phasing orbit
   regresses faster than the spacecraft's (J2), so the planes separate during the phasing (up to about 1° after a
   week). Three things together remove it:
   - the tanker is launched slightly off the node match (26 to 278 s later) so that the two nodes agree when it
     arrives behind the spacecraft (a secant on the launch time, to 1e-7°);
   - in the hold, an out-of-plane impulse at the relative node cancels what is left (0.04 to 0.16 m/s);
   - the closing starts at the next zero of the cross-track offset, so the half-orbit closing ends on it.
3. **The LVLH frame's rotation under J2** includes a turn about the radial axis (the plane's regression); without
   it, the "stop" impulses left 0.1 to 0.4 m of cross-track offset at contact. With the exact rotation: 0 to 5.7 cm.
4. **The phasing wait can jump by a lap** when the launch time moves near a full lap (2027-01-31): the solve is then
   repeated on the next lap's branch (a minimum wait of 3.5 days).

## 3. Method

- **C++ (new module `src/orbit/rendezvous.{hpp,cpp}`, command `vtvl_orbit rendezvous --target ... --tanker ...
  --mass KG [--phasing-alt M] [--rtol X] [--min-wait S] [--pointmass]`):**
  1. lower: a Hohmann transfer down to 170 km (along −v at the current radius; a half transfer period later, the local
     circular velocity);
  2. phase: the wait solved by Newton on the propagated states so that, after
  3. raise: a Hohmann transfer back up to the spacecraft's radius, the tanker arrives 1 km behind it;
  4. to hold: an HCW two-impulse transfer of half an orbit to the hold point (0, −1000, 0) m in the spacecraft's LVLH
     frame, the first impulse corrected by Newton on the propagated relative position (1 mm), the second stopping the
     relative motion;
  5. hold: one orbit, with the plane correction at the relative node, then to the next zero of the cross-track
     offset;
  6. close: an HCW two-impulse closing of half an orbit to contact, corrected the same way; the second impulse stops
     the relative motion at contact.
  Propellant per burn by the rocket equation at 375 s. Integration DOP853 at rtol 1e-11.
- **Python driver `python -m vtvl.dc4b_rendezvous --exe PATH --sweep FILE --out DIR [--days N]`:** the two ascents
  (C++, as DC-4a and Phase 18c), the spacecraft's insertion at the DC-6a launch, and for each day the tanker's launch
  time: the node match at insertion (Newton), then the arrival node match (secant), then the rendezvous.
- **Outside DC-4b:** the mission timeline (the spacecraft must launch earlier and wait so that its TLI is unchanged;
  the tanker interval; the transfer itself) is DC-4c's.

## 4. Verification

- **C++ (`tests/unit/test_dc4_rendezvous.cpp`):** the HCW first impulse reaches its target in the closed-form
  Clohessy–Wiltshire solution (1e-9 m); the LVLH frame (a craft further along the same circle is ahead, at rest in the
  rotating frame); a point-mass rendezvous docks, is deterministic, and its mass follows the rocket equation burn by
  burn; an invalid plan is refused.
- **Python (`python/tests/test_dc4b.py`), independent references:**
  - point mass: the four Hohmann burns equal the closed form (1e-6 m/s), their times the half transfer periods, the
    phasing wait the closed-form angle solution (1 ms), the arrival on the hold point (0.5 m), no plane impulse;
  - J2: the C++ burns re-flown in an independent SciPy integration (DOP853, rtol 1e-12, the project's J2 gravity)
    end at the same contact: the target within 5 cm, the tanker within 25 cm of it and 1 mm/s;
  - a tanker already below the phasing orbit is refused; labels.
- **Linux GCC 13 (2026-12-02):**
  - pytest fast: 419 passed, 2 skipped;
  - ctest: 3/3 (the unit-test program: 334 tests, 0 failed).
- **Run time:** the 7 days in about 8 seconds.

## 5. Open for the owner

- **The final approach (done 2026-12-04: `docs/reports/DC4B_FINAL_APPROACH.md`, a pulsed approach from a 20 m
  standoff at 0.05 m/s, adopted for DC-4c).** The two-impulse closing brakes at contact; the speed just before is 0.3 m/s. Options: keep
  it (as DC4-04 is written), or add a final straight-line approach from a standoff at the docking speed.
- **The transfer to the hold point (done 2026-12-04: `docs/reports/DC4B_TARGETED_RAISE.md`, the targeted raise; the
  rendezvous now 44 to 52 m/s, adopted for DC-4c)** costs up to 34 m/s because of the raise's arrival offset (up to 24 km below); a
  targeted raise (a Lambert or a corrected Hohmann to the hold point) would save most of it.
- **The rendezvous's gravity (done 2026-12-04: `docs/reports/DC4B_G3_RENDEZVOUS.md`).** Flown in G3, the model of
  the spacecraft's coast, as an option; adopted for DC-4c.
- **Drag** at 170 km is not modelled (DC-4 as approved).
- **Next: DC-4c,** the transfer (50 kg/s, 1 % loss) and the campaign (the spacecraft launched early enough to wait,
  the 7-day interval, boil-off), and the tanker count for +20 t at entry (DC4-06-A2).

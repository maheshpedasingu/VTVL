# DC-5a: launch time, parking-orbit coast and the TLI redesigned in G3 (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).** Specification `docs/specs/DC5_LUNAR_MISSION_FLOWN.md` (DC5-02), approved
2026-11-30. True states, 3-DoF point mass. G3 gravity: Earth with J2, and the JPL Horizons Moon and Sun. Impulsive TLI
here; the finite burn is DC-5b. Precession, nutation and polar motion are neglected, as in the project's ECI
convention, and UT1 = UTC. Linux GCC 13, 2026-11-30; the Windows run is not yet recorded.

## 1. Answer

**The spacecraft can reach its injection from its real orbit on every revolution searched.**

- On 2027-01-11, the launch time that sets the orbit's node is found for each of revolutions 1 to 16 after
  insertion. Each converges in 3 or 4 iterations to a node error below 1e-6°.
- At every revolution, the injection redesigned in G3 from the propagated state converges inside the ENT-01
  corridor (174 of 176 designs counted).

**The DC-5a design** (the lowest dv, flown in DC-5b):

| | |
| --- | --- |
| liftoff | 2027-01-11 21:56:09.385 UTC (pad longitude as in the ascent frame, see section 4) |
| insertion | 412.7 s after liftoff: 200 km, 28.53° (the plane at TLI) |
| coast | 16 revolutions, 24.06 h, in G3 |
| TLI | 2027-01-12 22:06:32.519 UTC, 171° before the Moon's first-guess arrival direction |
| dv | **3,151.286 m/s** (DC-4a's G2 design: 3,155.285 m/s) |
| perilune | 250.0 km after 2.98 days; energy relative to the Moon +5.9e5 J/kg (unbound: a flyby) |
| entry interface | -6.500° at 11,016.1 m/s after 5.75 days; corridor -7.13° to -4.86° |

**At the edge of the search.** The dv falls steadily with later injection, by about 0.07 m/s per revolution:
3,152.78 m/s on revolution 1 and 3,151.29 m/s on revolution 16. So the best design lies at the edge of the approved
one-day range (DC5-02, UNRESOLVED), and a longer coast might lower it a little further. Extending the coast is the
owner's decision.

## 2. Method

1. **Insertion.** The C++ ascent with no payload and the same engines, as in DC-4a, gives the insertion state in
   the launch frame: ECI equal to ECEF at liftoff, 412.7 s after liftoff, with 98.4 t of propellant beyond the
   reserve. The Earth rotation angle at the launch time turns it into J2000 axes.
2. **The TLI point.** The insertion state is propagated in G3 with the new `propagate --g3 ... g3:<epoch>`. The TLI
   point on revolution k is where the spacecraft is a given angle (the lead) before the Moon's first-guess arrival
   direction (3 days later) projected on its plane. It is found by a secant search on time.
3. **The launch time.** The node the plane needs is the one whose plane contains that direction (node a, as in
   DC-4a's best). The launch time is moved by node error / Earth rotation rate until the error is below 1e-6°.
4. **The design.** The new `freereturn --tli-state` designs the TLI from the given state, in G3. The rest of the
   Phase 13 design is unchanged. Leads of 166° to 176° in 1° steps are designed at each revolution. The best lead
   is 171° at every revolution, inside the scan.

## 3. Results by revolution (lowest counted dv)

| rev | liftoff UTC | TLI UTC | coast h | node error deg | designs counted | lead | dv m/s |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 2027-01-11 21:25:22 | 2027-01-11 23:28:58 | 1.95 | 4e-07 | 11 of 11 | 171 | 3152.775 |
| 2 | 2027-01-11 21:27:25 | 2027-01-12 00:59:27 | 3.42 | 9e-07 | 11 of 11 | 171 | 3152.649 |
| 3 | 2027-01-11 21:29:27 | 2027-01-12 02:29:57 | 4.89 | 9e-10 | 11 of 11 | 171 | 3152.527 |
| 4 | 2027-01-11 21:31:30 | 2027-01-12 04:00:26 | 6.37 | 6e-10 | 10 of 11 | 171 | 3152.408 |
| 5 | 2027-01-11 21:33:32 | 2027-01-12 05:30:56 | 7.84 | 4e-09 | 11 of 11 | 171 | 3152.292 |
| 6 | 2027-01-11 21:35:35 | 2027-01-12 07:01:26 | 9.32 | 2e-09 | 10 of 11 | 171 | 3152.179 |
| 7 | 2027-01-11 21:37:38 | 2027-01-12 08:31:56 | 10.79 | 2e-09 | 11 of 11 | 171 | 3152.071 |
| 8 | 2027-01-11 21:39:41 | 2027-01-12 10:02:26 | 12.26 | 3e-09 | 11 of 11 | 171 | 3151.966 |
| 9 | 2027-01-11 21:41:44 | 2027-01-12 11:32:56 | 13.74 | 5e-09 | 11 of 11 | 171 | 3151.866 |
| 10 | 2027-01-11 21:43:47 | 2027-01-12 13:03:27 | 15.21 | 6e-09 | 11 of 11 | 171 | 3151.769 |
| 11 | 2027-01-11 21:45:50 | 2027-01-12 14:33:57 | 16.69 | 8e-09 | 11 of 11 | 171 | 3151.677 |
| 12 | 2027-01-11 21:47:54 | 2027-01-12 16:04:28 | 18.16 | 9e-09 | 11 of 11 | 171 | 3151.589 |
| 13 | 2027-01-11 21:49:57 | 2027-01-12 17:34:59 | 19.64 | 7e-09 | 11 of 11 | 171 | 3151.506 |
| 14 | 2027-01-11 21:52:01 | 2027-01-12 19:05:30 | 21.11 | 1e-08 | 11 of 11 | 171 | 3151.428 |
| 15 | 2027-01-11 21:54:05 | 2027-01-12 20:36:01 | 22.58 | 9e-09 | 11 of 11 | 171 | 3151.354 |
| 16 | 2027-01-11 21:56:09 | 2027-01-12 22:06:32 | 24.06 | 1e-08 | 11 of 11 | 171 | 3151.286 |
The two designs not counted (revolutions 4 and 6) stopped on the entry-angle tolerance at the numerical noise floor
recorded on 2026-11-29. They are reported as computed and not counted.

## 4. Stated simplifications

- The pad longitude is that of the ascent frame (ECEF equal to ECI at liftoff). A real pad longitude only shifts
  the clock time of liftoff; the orbit and the TLI are unchanged.
  **Correction (2026-11-30, DC-6 specification; the text above is kept for the record):** this holds for the
  outbound flight only. The return comes back at a time set by the Moon, so the tower's position relative to the
  entry point moves one for one with the pad longitude. Recovery at the tower (DC-6) depends on it directly.
- Precession and nutation are neglected. By 2027, the equinox has moved about 0.35° in right ascension and the pole
  about 0.15°. That would shift the launch time by about 1.5 min and change the inclination in J2000 axes by less
  than 0.15°. This is the project's stated
  convention (`frames.hpp`).
- The node is chosen as node a. Node b was not searched on this day; in DC-4a it gave higher dv near 2027-01-12.
- The injection is impulsive here. DC-5b flies it as a finite, throttled burn.

## 5. Verification

- **C++:**
  - `vtvl_orbit propagate` gains the G3 model;
  - `vtvl_orbit freereturn` gains `--tli-state`, and `design()` gains `state_given` (refused together with
    `park_given`). The other paths are unchanged.
  - Tests in `tests/unit/test_dc4_freereturn_park.cpp`:
    - the Phase 13 parking state given as a state reproduces Phase 13 bit for bit;
    - bad states are refused.
- **Python:** the driver is `python -m vtvl.dc5a_timing --exe PATH --out DIR`. Tests in
  `python/tests/test_dc5a_timing.py`:
  - the time and Earth rotation angle agree with the C++ at three dates, and are refused outside 2017 to 2027-06-28;
  - the node and lead geometry;
  - G3 propagation needs its tables, is deterministic, and differs from J2 alone by under 10 m over 1.5 h (measured
    0.6 m);
  - one revolution from launch to a converged G3 design.
- **Linux GCC 13 (2026-11-30):**
  - pytest fast: 386 passed, 2 skipped;
  - ctest: 3/3.
- **Search time:** 176 designs in 4 min 16 s on 2 cores.

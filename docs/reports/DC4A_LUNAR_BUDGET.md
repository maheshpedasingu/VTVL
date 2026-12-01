# DC-4a: the lunar-mission propellant budget and the TLI from the real orbit (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).** Specification `docs/specs/DC4_ORBITAL_REFUELLING.md`, approved
2026-11-29 with a 0 t payload. Impulsive TLI in gravity G2 (Earth with J2, analytic Moon), as in Phase 13. The
payload tank, the 50 m/s mid-course allowance and the engine values are UNRESOLVED placeholders. Linux GCC 13,
2026-11-29. Windows MSVC: see section 7.

## 1. Answer, and a finding that changes DC-4

**Amendment DC4-06-A1 (2026-12-01).** The owner raised the mid-course allowance from 50 to 200 m/s at 375 s
(UNRESOLVED). Re-computed under it:
the free return needs **85.2 t** before TLI (79.5 t with 50 m/s, below); 98.4 t is on board, so the margin is
13.2 t and **no tanker is needed**. The TLI and the ascent are unchanged.

**For the approved mission (no payload), the spacecraft needs no refuelling.** On the same vehicle with the same
engines, the ascent with no payload reaches the 200 km, 28.5° orbit with **98.4 t** of propellant beyond its 3.3 t
reserve. The free return needs **79.5 t** before TLI: TLI of 3,155.3 m/s plus the 50 m/s mid-course allowance, with
the reserve carried to the return. That leaves **18.9 t** (about 480 m/s), and the tanker count is **0**.

This contradicts the programme spec. `DC_DUAL_CATCH.md` section 3, issue 2, said that "even with no payload the
spacecraft has about 770 m/s". That figure kept the 12.6 t that reaches orbit *with* 100 t of payload and only
removed the payload's mass. Flown without the payload, the spacecraft arrives with far more propellant. The
statement is corrected there, dated, and not silently (section 6).

Under DC4-06 the tanker count "is computed, not chosen". The computation gives 0, so for this mission DC-4b
(rendezvous) and DC-4c (transfer and the campaign) have nothing to deliver. Whether to build them anyway is the
owner's decision (section 5). With 100 t of payload, three tankers would be needed (section 4).

**Correction (2026-11-30; the text above is kept for the record).** "Leaves 18.9 t" is the excess propellant at
departure, beyond what the burns need. Flown with that excess on board, TLI and the mid-course allowance use part of
it: 7.9 t remains after them (155.5 t → 65.1 t, against 57.1 t of dry mass and reserve). The dv margin of 477 m/s
(3,682 m/s available against 3,205 m/s needed) was correct. The conclusion, no tanker needed, is unchanged.

## 2. The TLI from the real insertion orbit (DC4-02)

Phase 13 placed the parking orbit in the Moon's orbital plane (P13-01). The insertion orbit's inclination is fixed
at 28.5°, but its ascending node is set by the launch time. So for an arrival when the Moon's declination is within
±28.5°, a 28.5° plane exists that contains the Moon's arrival direction, and no plane change is needed.

The new mode (`vtvl_orbit freereturn ... --park-orbit INC NODE LEAD`):
- takes the parking orbit as that inclination and node;
- computes the two nodes whose plane contains the Moon's first-guess arrival direction (`a`, `b`);
- puts the TLI point LEAD degrees before the Moon's projection on the plane;
- leaves the rest of the Phase 13 design unchanged: the aim-point scan, the same Newton stages, the same
  tolerances, and the same ENT-01 corridor check.

**Check against Phase 13.** Given the Moon's own plane, the mode reproduces the Phase 13 design: parking state
within 1 mm, dv within 1e-4 m/s (C++ test), and 1.3e-8 m/s from the command line.

**Search.** TLI epochs every 12 h from 2027-01-01 to 2027-01-31 (30 days, one lunar month and a little more), with
both nodes at lead 170°: 122 designs. Then a 1° lead scan from 160° to 180° at the three lowest-dv epochs:
63 designs.
- A design counts only if it converged on the Phase 13 tolerances and its entry is inside the ENT-01 corridor.
- 65 of the 122 coarse designs count. The rest are reported as computed: perigee targeting did not converge (47),
  entry-angle targeting did not converge (6), or no aim point returned toward the Earth (4).
- The lead matters. At 2027-01-10, lead 170° stops 1.4e-7° short of the entry-angle tolerance, while leads 160°,
  175° and 180° converge at 3,262, 3,193 and 3,259 m/s. The tolerance was not loosened.
- **The convergence flag sits at the noise floor.** The final Newton tolerance (1e-7° on the entry angle) is about
  the size of the trajectory's numerical noise floor: the lunar flyby amplifies step-size differences, with rtol
  already 1e-12. This was found when the Windows build reported "not converged" for the Moon-plane check.
  - On Linux, changes of 1e-13° to 1e-9° to the orbit flipped the flag in 2 of 8 runs.
  - Across all 8, the injection agreed to 3e-8 m/s and the entry angle stayed within 2e-7° of the target.
  - The solver and its tolerance are unchanged; this also applies to the existing Phase 13 design.
  - At the owner's choice, the C++ reproduction test reports the flag instead of requiring it. It still checks
    the targets as the Phase 13 test does (perilune within 1 m, entry angle within 1e-6°) and requires Phase 13's
    parking state and dv.
  - The search counts only strictly converged designs, so a Windows run may count a few different near-floor
    designs.

**Best design:** TLI on 2027-01-12 at 12:00 UTC, node a (353.98°), lead 171°.
- **dv 3,155.285 m/s**, 2.4 m/s below the Moon-plane Phase 13 design at 2027-01-10 (3,157.689 m/s).
- Perilune 250.0 km after 2.96 days.
- Entry at -6.500° and 11,014.9 m/s after 5.73 days, inside the corridor (-7.12° to -4.85°).

Lowest counted dv per day (coarse search, lead 170°):

| day | designs counted | lowest dv m/s (node, time) |
| --- | --- | --- |
| 2027-01-01 | 3 of 4 | 3165.42 (b, 12:00) |
| 2027-01-02 | 3 of 4 | 3167.53 (b, 00:00) |
| 2027-01-03 | 2 of 4 | 3177.67 (a, 12:00) |
| 2027-01-04 | 2 of 4 | 3168.24 (a, 12:00) |
| 2027-01-05 | 2 of 4 | 3165.46 (a, 12:00) |
| 2027-01-06 | 2 of 4 | 3163.86 (a, 12:00) |
| 2027-01-07 | 2 of 4 | 3162.40 (a, 12:00) |
| 2027-01-08 | 2 of 4 | 3160.89 (a, 12:00) |
| 2027-01-09 | 2 of 4 | 3159.39 (a, 12:00) |
| 2027-01-10 | 1 of 4 | 3158.12 (a, 12:00) |
| 2027-01-11 | 2 of 4 | 3157.36 (a, 12:00) |
| 2027-01-12 | 2 of 4 | 3157.29 (a, 00:00) |
| 2027-01-13 | 2 of 4 | 3157.93 (a, 00:00) |
| 2027-01-14 | 2 of 4 | 3159.83 (a, 00:00) |
| 2027-01-15 | 2 of 4 | 3163.03 (a, 00:00) |
| 2027-01-16 | 3 of 4 | 3223.82 (a, 00:00) |
| 2027-01-17 | 2 of 4 | 3246.18 (b, 12:00) |
| 2027-01-18 | 1 of 4 | 3179.39 (b, 12:00) |
| 2027-01-19 | 2 of 4 | 3180.55 (b, 00:00) |
| 2027-01-20 | 2 of 4 | 3181.85 (b, 12:00) |
| 2027-01-21 | 2 of 4 | 3180.55 (b, 12:00) |
| 2027-01-22 | 2 of 4 | 3177.90 (b, 12:00) |
| 2027-01-23 | 2 of 4 | 3174.55 (b, 12:00) |
| 2027-01-24 | 2 of 4 | 3171.15 (b, 12:00) |
| 2027-01-25 | 1 of 4 | 3168.23 (b, 12:00) |
| 2027-01-26 | 2 of 4 | 3166.08 (b, 12:00) |
| 2027-01-27 | 2 of 4 | 3164.86 (b, 12:00) |
| 2027-01-28 | 4 of 4 | 3164.67 (b, 00:00) |
| 2027-01-29 | 3 of 4 | 3166.04 (b, 00:00) |
| 2027-01-30 | 4 of 4 | 3178.86 (b, 00:00) |
| 2027-01-31 | 0 of 2 | none |
## 3. Propellant in orbit: the ascent at the mission payload

The ascent inputs give thrust as thrust-to-weight. To fly the same engines without the payload, both ratios are
scaled by the mass ratio, which holds the absolute thrusts (tested). The C++ ascent is otherwise unchanged.

| payload | liftoff | propellant beyond the reserve in orbit | violations | gates AV-1 to AV-3 |
| --- | --- | --- | --- | --- |
| 100 t (Phase 18c) | 2,888.7 t | 9,274 kg (reproduces Phase 18c) | none | pass |
| 0 t (DC4-01) | 2,788.7 t | **98,387 kg** | none | pass |

The 0 t ascent:
- holds 4.0 g by throttling, with a minimum throttle of 0.70 (limit 0.40);
- reaches the orbit within the AV-1 tolerances;
- has a peak q of 42.5 kPa (no limit set, S-06).

## 4. The budget (rocket equation, independent Python)

| | 0 t payload (approved) | 100 t payload (for comparison) |
| --- | --- | --- |
| end mass: dry + payload + reserve | 57.1 t | 157.1 t |
| TLI + mid-course | 3,155.3 + 50 m/s at 375 s | same |
| propellant needed before TLI | **79.5 t** | 218.5 t |
| on board in orbit beyond the reserve | **98.4 t** | 9.3 t |
| left over / short | **+18.9 t** | -209.3 t |
| tanker delivers before losses (90 t from the payload tank + its 9.3 t margin) | 99.3 t | 99.3 t |
| tankers before rendezvous and transfer losses | **0** | 3 (2.11) |

The reserve (S-05: 50 m/s deorbit and 150 m/s landing, 3.3 t) is carried unchanged. The landing and catch budget
is revised by DC-6. The 18.9 t left over is the room that revision has, before any refuelling would be needed.

## 5. What is left (owner decisions; nothing below is done)

1. **Close DC-4 with no tanker** and go on to DC-5, the lunar free return flown by this spacecraft from its own
   insertion orbit. DC-4b and DC-4c stay specified but unbuilt, for a future mission that needs them.
2. **Build DC-4b and DC-4c anyway**, as a capability for a heavier mission. For example, 100 t of payload needs
   three tankers.
3. **Change the payload.** Anything up to the payload the 18.9 t margin allows needs no tanker. That limit is not
   computed here.

## 6. Corrections recorded

- `DC_DUAL_CATCH.md` section 3, issue 2: a dated correction is added under the original text, which is left in
  place. The original is kept for the record.
- The DC-4 spec's first estimate (section 3) used the same 12.6 t on board. It is superseded by this report,
  and a dated note is added there.

## 7. Method and verification

- **C++:** `freereturn` gains the given-orbit geometry (`park_given`, `orbit_normal`, `raans_containing`,
  `moon_first_guess`); `vtvl_orbit freereturn` gains `--park-orbit`. The Moon-plane path is unchanged.
  - Tests in `tests/unit/test_dc4_freereturn_park.cpp`:
    - the normal and node geometry;
    - refusal of a bad orbit;
    - the Moon-plane reproduction of Phase 13.
- **Python:** the driver is `python -m vtvl.dc4_budget --exe PATH --out DIR`.
  - Its independent references are the rocket equation, the node solution, the tanker delivery and the tanker count.
  - It also holds the same engines at another payload.
  - Tests are in `python/tests/test_dc4_budget.py`, including a check of the C++ parking state against the Python
    geometry.
- **Linux GCC 13 (2026-11-29):**
  - pytest fast: 378 passed, 2 skipped;
  - ctest: 3/3.
- **Windows MSVC (2026-11-29, owner's run, before the test change):**
  - ctest: 304 of 305 passed. The failure was `DC4ParkOrbit.MoonPlaneOrbitReproducesPhase13` on the `converged`
    flag, explained in section 2.
  - pytest `test_dc4_budget.py` and `test_orbit.py`: 34 passed.
- **Search time:** 185 designs in about 25 minutes on 2 cores.

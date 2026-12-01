# DC-5b: the TLI as a finite, throttled burn, flown error-free to the entry interface (report)

**ANALYSIS, HYPOTHETICAL VEHICLE (E3).** Specification `docs/specs/DC5_LUNAR_MISSION_FLOWN.md` (DC5-03, DC5-07,
DC5-08), approved 2026-11-30. True states, 3-DoF point mass, G3 gravity (Earth with J2, the JPL Horizons Moon and
Sun). No execution or navigation errors and no mid-course corrections; those are DC-5c. The minimum throttle (0.40)
and the 50 m/s mid-course allowance are UNRESOLVED placeholders. Linux GCC 13, 2026-11-30; the Windows run is not
yet recorded.

## 1. Answer

**Amendment DC4-06-A1 (2026-12-01).** The owner raised the mid-course allowance from 50 to 200 m/s at 375 s
(UNRESOLVED). Re-computed under it: **5.36 t above the
reserve** after the full 200 m/s allowance (7.96 t after 50 m/s, below). The burn and the trajectory are unchanged.

**The injection flies as a real burn, and the trajectory reaches the entry interface inside the corridor with
propellant to spare.**

| | |
| --- | --- |
| start | the DC-5a design: the coasting state at 2027-01-12 22:06:32.519 UTC, 155.53 t, after 16 revolutions |
| burn | 80.67 s, centred on the impulsive time: 7.8 s at full thrust (5.63 MN), then 4.0 g held, throttle 1.00 → 0.46 |
| dv commanded | 3,152.485 m/s, against 3,151.286 m/s impulsive: a **finite-burn loss of 1.20 m/s** |
| mass | 155.53 t → 65.99 t (89.53 t of propellant) |
| perilune | 250.0 km after 2.98 days; energy relative to the Moon +5.9e5 J/kg (a flyby, unbound) |
| entry interface | 2027-01-18 16:05:35 UTC: -6.5000° at 11,016.08 m/s, inside the corridor (-7.13° to -4.86°) |
| propellant at entry | 12.18 t (8.86 t above the 3.32 t reserve); **7.96 t above the reserve** after the full 50 m/s allowance |

The burn was retargeted by Newton in 8 iterations on its three dv components. It ends at the same targets as the
impulsive design: perilune 250 km in the Moon's plane, entry at -6.5°.

## 2. Method

- **The throttle law** is the ascent's (P18-04): hold 4 g, clamped to [0.40, 1.00]. It depends on the mass alone,
  so the mass, the throttle and the achieved dv are closed-form functions of time. There are three phases: full
  thrust, then holding the limit, then the minimum-throttle floor. This burn ends in the second phase, before the
  floor.
- **Burn geometry:** a fixed inertial direction, centred on the impulsive time (ignition at -t/2), with cutoff on
  the achieved dv. The trajectory is integrated with DOP853 in G3 and split at the phase boundaries.
- **Targeting:** in two stages, with freereturn's residuals, tolerances and Newton method. First the return's
  vacuum perigee radius, because the impulsive dv flown as a finite burn misses the atmosphere. Then the entry
  angle. The ignition is re-centred at every evaluation.
- **After cutoff:** the trajectory is analysed by the unchanged free-return analysis.

## 3. Independent check (SciPy, Python)

Python re-flies the burn independently: it integrates the mass as an equation (the throttle from the mass) with the
cutoff as an event on the integrated dv, in G3 from its own table reader and splines. It then re-flies the free
return with `orbit.fly_free_return_g3` (Phase 14).

| quantity | C++ against SciPy |
| --- | --- |
| burn time (no gravity) | 80.673382616 s, agreement 1e-6 s or better |
| cutoff position / velocity | 1.2 µm / 1.5e-9 m/s |
| perilune altitude | 250,000.000 m against 250,000.000 m (0.07 mm) |
| perilune time | 6e-8 s |
| entry angle | -6.5000001° against -6.5000005° |
| entry time | 1.5e-5 s |

The test asserts the Phase 14 re-flight tolerances: perilune 1 m, entry angle 1e-4°, event times 0.01 s.

**Defect found and fixed during this check.** The first version took the throttle from the phase boundaries with
a strict inequality. At a cutoff lying exactly on the end of the hold phase, it returned the 0.40 floor instead of
the 0.46 that holds 4 g, and the integrator evaluates the thrust there. The throttle now comes from the law itself,
from the mass, which is continuous at every boundary. A test covers the case. The result moved by 2e-8 m/s, and the
agreement with SciPy on the entry angle improved from 6e-6° to 5e-7°.

## 4. Hand-over to DC-6 (DC5-07, error-free run)

- Entry interface: 2027-01-18 16:05:35.029 UTC, geodetic altitude 120 km.
- Inertial speed 11,016.08 m/s, flight-path angle -6.5000°.
- Mass 65.99 t, of which 12.18 t is propellant, before any corrections.

The state vector is in the generated `dc5b_burn.json` (`handover`). The dispersed hand-over comes with DC-5c.

## 5. Verification

- **C++:** a new module `src/orbit/tliburn.{hpp,cpp}` (profile, fly, design) and the command
  `vtvl_orbit tliburn ... --tli-state ... --mass ... [--g3] [--csv]`. Tests in `tests/unit/test_dc5_tliburn.cpp`:
  - the phases and the rocket equation;
  - short and long burns;
  - refusal of invalid inputs;
  - a gravity-free burn delivers the commanded vector to 1e-6 m/s;
  - the throttle at a cutoff on a phase boundary;
  - the Phase 13 design flown as a finite burn (G2) meets its targets with a loss of 1.20 m/s.
- **Python:** the driver is `python -m vtvl.dc5b_burn --exe PATH --dc5a FILE --out DIR`. Tests in
  `python/tests/test_dc5b_burn.py`: the throttle law, the mass equation, the budget, labels, and the full chain
  from launch against the SciPy re-flight.
- **Windows MSVC (2026-11-30, owner's first run):** the build stopped on `std::fopen` in the new `--csv` output
  (C4996, warnings are errors). It was replaced by `std::ofstream`, as the file's other CSV writers already do.
  The C++ tests passed against the earlier library (12 of 12, DC4 and DC5); the Python cross-checks were refused
  by the stale-program guard until the rebuild.
- **Windows MSVC (2026-11-30, owner's run after the fix):** the build was clean. ctest `-R "DC4|DC5"` passed 12 of
  12, and pytest `test_dc5b_burn.py` with `test_dc5a_timing.py` passed 13 of 13.
- **Linux GCC 13 (2026-11-30):**
  - pytest fast: 391 passed, 2 skipped (after the throttle fix);
  - ctest: 3/3.

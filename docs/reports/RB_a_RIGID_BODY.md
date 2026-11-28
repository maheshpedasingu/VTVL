# Phase RB, increment RB-a: the booster as a rigid body

**Status: COMPLETE ON LINUX, FOR OWNER CHECK-IN (2026-11-28).** Specification:
`docs/specs/RB_6DOF_BOOSTER_RECOVERY.md` (approved 2026-11-28), RB-02, RB-03, RB-08 (a) to (d).
Windows (MSVC) build and tests not yet run. All body and aerodynamic values are UNRESOLVED
placeholders (`config/recovery/booster_6dof.toml`); nothing here is physical validation.

## 1. What was built

| Item | Where |
| --- | --- |
| 6-DoF model: state r, v, q, omega, m, dv; J2 gravity, USSA-1976 with wind, the P19 throttle law (written again, independently of recovery.cpp); body aerodynamics (axial, normal, moment about the centre of mass); varying mass properties (dry shell + settled propellant); Euler's equations; fixed-step RK4 (E4-A1) | `src/orbit/booster6dof.hpp`, `.cpp` |
| Two modes: **ideal** (attitude = commanded direction, zero angle of attack: the RB-08(a) reduction) and **free** (rigid body under the aerodynamic moment; thrust along the body axis; no gimbal or control yet) | same |
| `vtvl_orbit recover ... --replay6 DT [--replay6-mode ideal\|free] [--replay6-csv FILE] [--body6 L XCG RHO] [--aero6 CA CNA XCP]`: flies the approved 3-DoF return, then replays its command record with the 6-DoF model and reports the end-state differences | `src/apps/vtvl_orbit.cpp` |
| Independent Python reference (from the equations, not the C++) | `python/vtvl/booster6dof.py` |
| Placeholder values | `config/recovery/booster_6dof.toml` |
| Tests: 5 C++ (mass properties, aero, precession, attitude, invalid input), 11 Python (closed forms, cross-checks, one FULL convergence study) | `tests/unit/test_phaseRB_booster6dof.cpp`, `python/tests/test_booster6dof.py` |

## 2. Verification (RB-08)

| Check | Result |
| --- | --- |
| (a) 6-DoF ideal mode against the 3-DoF flight, synthetic descent (36 s, GATE_REACHED), dt 0.05 s | end position 1.9e-8 m, velocity 1.7e-11 m/s, mass 4.7e-10 kg |
| (a) the same, mission return from the separation state (294 s, PROPELLANT_DEPLETED), 3-DoF at rtol 1e-12 | dt 0.1 s: 1.89 cm; dt 0.05 s: 1.24 mm |
| (d) RK4 order from those two runs | error ratio 15.3 (16 expected for fourth order) |
| (b) C++ against the Python reference, ideal and free modes, every segment end | position < 1e-4 m (ideal), < 1e-3 m (free); attitude and rates to rounding |
| (c) torque-free axisymmetric precession (C++ and Python) | rates within 1e-9 rad/s of the closed form after 7.3 s |
| (c) weathervane frequency in a uniform flow (Python) | one small-angle period returns the attitude to within 0.2 % |
| Statically stable engines-first flight with the placeholder centre of pressure | restoring moment (C++ and Python) |

Free mode without control on the synthetic descent ends 1.76 m and 1.5 m/s away from the 3-DoF
flight: expected, because the thrust follows the body axis, which nothing steers yet (RB-b adds the
gimbal and the attitude controller).

## 3. Test runs (Linux GCC 13)

ctest 3/3 passed (unit tests fast and full, FSW isolation); pytest fast 284 passed, 2 skipped;
the new FULL test (mission convergence) passed in 48 s.

## 4. Next: RB-b (after the owner's check-in)

Grid fins (force, hinge moment, deflection and rate limits, actuator lag), engine gimbal (Phase 6
model), the attitude controller and RCS, each with its own tests; then RB-c, the aerodynamic divert
guidance and the cases.

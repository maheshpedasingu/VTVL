# DC-1 increment 1: the catch tower, its two arms and capture contact

**Status: COMPLETE ON LINUX, FOR OWNER CHECK-IN (2026-11-29).** Specification `docs/specs/DC1_TOWER_CAPTURE.md`
(approved 2026-11-29): DC1-01 to DC1-04 and DC1-12. Windows (MSVC) not yet run. Hypothetical tower and vehicles
(E3); every value is an UNRESOLVED placeholder (`config/tower/`).

## 1. What was built

| Item | Where |
| --- | --- |
| Tower frame T, two arms each with its own closing-angle actuator (Phase 6 law), its own vertical shock absorber with a stroke and end stop, and its own load cell; the tower column | `src/tower/tower.hpp`, `.cpp` |
| Contact (M-15 law family): every hardpoint against every arm, the body against each arm and the column (structural strike); regularised Coulomb friction; the arm's swing and stroke motion in the relative velocity | same |
| Vehicle as a rigid body in T with thrust and torque inputs; RK4 fixed step with work accumulators for every loss | same |
| `vtvl_tower run` / `gap`: every value passed from the TOML files, JSON summary, CSV trace | `src/apps/vtvl_tower.cpp` |
| Placeholder files: tower and arms; capture interfaces of the booster (VTVL-B1) and the spacecraft (VTVL-S1), deliberately different (mass, length, pin station, pin size) | `config/tower/*.toml` |
| Independent Python reference (from the header's equations) | `python/vtvl/tower.py` |
| Tests: 4 C++ unit, 13 Python (closed forms, scenarios, cross-check) | `tests/unit/test_dc1_tower.cpp`, `python/tests/test_tower.py` |

## 2. Verification (DC1-12)

| Check | Result |
| --- | --- |
| Static hang (booster and spacecraft): each arm deflects m g / 2k | agreement 1e-9 relative (1e-13 seen); at rest; no strike |
| Free fall to first contact | within 2 ms of sqrt(2 h / g) |
| Energy, lossless, seated and oscillating on the arms | error 0.09 J of 188 J at 1 ms; x32 smaller at 0.5 ms (RK4 order) |
| Energy books with every loss, 0.3 m drop | balance within 1e-3 of the drop energy; most of it dissipated |
| Arm actuator | rate-limited phase exact to 1e-9 rad; lag phase to 2e-6 rad |
| Friction (pins at centre-of-mass height) | creep within 5 % of the regularised law; sliding acceleration within 5 % of (F - mu N)/m |
| One arm late (independent arms) | the booster lands on one arm and rotates off; the open arm carries nothing |
| Arms closed onto the body | structural strike flagged |
| Step size (1 ms against 0.5 ms) | within 1e-5 m |
| C++ against the Python reference, offset and tilted drop, 1.5 s | position < 1e-7 m, arm strokes < 1e-8 m, attitude to rounding |

Finding worth noting: without damping a dropped vehicle bounces and keeps making and breaking contact; each
touchdown costs accuracy (0.4 % of the drop energy at 1 ms, not monotone in the step). The approved dampers remove
this in every realistic case; the lossless energy check is therefore made with the vehicle seated.

Measured on the placeholder tower: a 0.05 m drop of the booster peaks at 2.85 MN per arm (rated 3.0 MN).

## 3. Next: increment 2 (after the owner's check-in)

Relative sensing with noise (DC1-06), the vehicle-specific approach guidance from the gate (DC1-07) and the arm
closing timing (DC1-08). Increment 3: the capture criteria per vehicle (DC1-09), the tower state machine and reset
(DC1-10), every scenario (DC1-11) and the preview (DC1-13).

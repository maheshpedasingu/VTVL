# Phase RB, increment RB-b: grid fins, engine gimbal, RCS and the attitude controller

**Status: COMPLETE ON LINUX, FOR OWNER CHECK-IN (2026-11-28).** Specification:
`docs/specs/RB_6DOF_BOOSTER_RECOVERY.md` (approved), RB-04, RB-05, RB-07, RB-08(b). Windows
(MSVC) not yet run for RB-a or RB-b. Every actuator and controller value is an UNRESOLVED
placeholder (`config/recovery/booster_6dof.toml`, sections [control], [gimbal], [fins]).

## 1. What was built

- **Engine gimbal** (RB-05): two-axis deflection of the thrust direction, applied at the base; the
  Phase 6 actuator law (first-order lag, rate limit, deflection limit). Placeholders 8 deg, 15 deg/s, 0.05 s.
- **Grid fins** (RB-04): a control force per axis pair, qbar S CN_delta delta, at 66 m from the base;
  25 deg, 30 deg/s, 0.1 s; a hinge-moment indicator. Their share of static stability stays inside the
  body centre-of-pressure placeholder of RB-a (not counted twice).
- **RCS**: a torque, 2e6 N m per axis.
- **Attitude controller** (RB-07): sampled at 50 Hz, zero-order hold; PD torque demand on pitch and
  yaw (bandwidth 1.5 rad/s, damping 0.8, scaled by the current inertia), roll-rate damping; allocation
  gimbal (engine lit) -> fins (air) -> RCS, each to its limit; saturation time recorded per actuator.
- `vtvl_orbit recover ... --replay6 0.02 --replay6-mode controlled [--control6 ...] [--gimbal6 ...] [--fins6 ...]`:
  the controller tracks the attitude each 3-DoF command segment asks for; the translational motion
  follows the body (thrust along the gimballed axis, aerodynamics with angle of attack).
- Python reference of the same controller and allocation (`python/vtvl/booster6dof.py`).

## 2. Results

| Case | Tracking | Actuators | Against the 3-DoF flight |
| --- | --- | --- | --- |
| Synthetic descent and landing burn (36 s, GATE_REACHED) | max error 0.21 deg, RMS 0.14 deg (RCS 2e6 N m; the default is now 8e6, RB-D1) | gimbal 0.43 deg, fins 1.7 deg, no saturation | end 0.70 m, 0.16 m/s |
| Mission return from separation (294 s), RCS 2e6 N m | **max error 38 deg during the flip**; boostback within 1.5 deg after 18 s; descent within 0.3 deg | gimbal saturated 1.3 s; RCS 26.9 s; fins 32.4 s (late descent, see below) | end 2.1 km, 10.7 m/s |
| Same, RCS 4e6 N m | max 20.8 deg | RCS saturated 13.0 s | end 101 m, 1.1 m/s |
| Same, RCS 8e6 N m | max 12.1 deg | RCS saturated 1.7 s | end 96 m, 1.1 m/s |

**Finding 1 (the flip).** The 3-DoF guidance assumes the booster turns at 10 deg/s (S-08). With the
placeholder RCS (2e6 N m on a transverse inertia of about 6e7 kg m^2) the flip in vacuum lags the
command by up to 38 deg and the boostback starts misaligned; the end of the flight moves 2.1 km. The
lag shrinks with RCS torque (20.8 deg at 4e6, 12.1 deg at 8e6). In RB-c the guidance runs in closed
loop with the 6-DoF state, so a slower flip costs time and propellant instead of position; the RCS
size and the S-08 turn rate need an owner decision before then (see section 4).

**Finding 2 (late descent).** In the dense air (up to 155 kPa) the fins saturate for about 32 s while
holding the attitude the 3-DoF record commands, which is 0.2 to 1 deg off the airflow: at that dynamic
pressure a small offset needs a large torque. The error stays below 0.3 deg because the RCS helps. In
RB-c the divert guidance commands the angle of attack directly, so this does not carry over as is.

## 3. Verification

| Check | Result |
| --- | --- |
| RB-a unchanged (free mode with zero inputs is the RB-a model) | all RB-a tests pass |
| Actuator law: exact lag, rate limit, deflection limit | Python unit test |
| Gimbal torque sign used by the allocation | C++ unit test |
| C++ against the Python controller, synthetic descent, every segment end | position < 1e-4 m, attitude and rates to rounding; statistics within 1e-6 |
| Mission: limits never exceeded | FULL test |

Test runs (Linux GCC 13): ctest 3/3 passed; pytest fast 287 passed, 2 skipped; the 2 FULL tests of
this phase passed (69 s).

## 4. Decisions to take before RB-c

1. **RCS torque and the flip rate**: keep the 10 deg/s turn of S-08 and size the RCS for it, or keep
   the placeholder RCS and let the 6-DoF guidance fly a slower flip (costing boostback propellant).
2. **RB-c scope** as approved: the aerodynamic divert guidance after a shorter entry burn, then the
   cases (baseline and the Phase A near misses), the P21 grid and dispersions.

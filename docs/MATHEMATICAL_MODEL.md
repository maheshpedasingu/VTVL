# VTVL - Mathematical Model

Living document (D7). Each entry carries a status from the project scale:
Proposed, Researched, Specified, Implemented, Unit-tested, Integration-tested, Verified,
Independently validated.

Last updated: 2026-11-21 (Phase 2).

---

## 1. Conventions

| Item | Convention | Status |
| --- | --- | --- |
| Units | SI everywhere inside code. Degrees only in configuration files and plots, converted at the boundary. | Specified |
| Floating point | IEEE-754 double (64-bit) for all physics. No `-ffast-math`, because it breaks determinism (NUM-05) and IEEE semantics. | Specified |
| Vectors | Column vectors. A variable name ends in its frame: `v_B`, `r_L`. | Implemented (P1-02) |
| Rotations | Unit quaternions, Hamilton algebra, scalar first: `q = [w, x, y, z]`. | Implemented, unit-tested |
| Attitude | `q_LB` = attitude of B relative to L. It maps B coordinates to L coordinates: `v_L = R(q_LB) v_B`. | Implemented, unit-tested |
| Composition | `q_AC = q_AB (x) q_BC`, equivalent to `R_AC = R_AB R_BC`. | Unit-tested |
| Euler angles | Display only, never propagated. See section 3. | Implemented, unit-tested |

### Why Hamilton, and how the convention is protected

Two quaternion conventions are common: Hamilton (`i j = +k`, scalar first) and JPL
(`i j = -k`, scalar last). Solà (2017, arXiv:1711.02508, section 1) catalogues the
differences. Code mixing the two rotates in the wrong direction with no error. The tests
`QuaternionConvention.*` in `tests/unit/test_quaternion.cpp` pin the convention with cases
checked by hand:

- `i (x) j = +k` (Hamilton product).
- A +90 deg rotation about `z_L` maps body `x` onto local `y`.
- A -90 deg rotation about `y` stands VTVL-H1 upright (body `x`, the nose, along local `z`, Up).

A deliberately broken product (sign of the cross term flipped) makes these tests fail; that was
checked on 2026-11-21 (mutation check).

---

## 2. Frame register

| Frame | Symbol | Origin | Axes | Notes | Status |
| --- | --- | --- | --- | --- | --- |
| Local inertial | L | Pad centre at t = 0 | x East, y North, z Up (ENU), right-handed | Flat, non-rotating (D2). Treated as inertial for V1. | Specified |
| Body | B | Vehicle centre of mass (moves as propellant drains) | x_b along the vehicle axis toward the nose; y_b, z_b complete a right-handed set | Upright on the pad: x_b = z_L | Implemented |
| Structural | S | Engine gimbal pivot | Parallel to B | All vehicle geometry is given here (tanks, legs, sensors, nozzle). r_cm is in S. | Specified |
| Engine | E | Gimbal pivot | Rotated from S by gimbal angles delta_y, delta_z | Thrust along +x_e | Specified |
| Sensor k | S_k | Sensor mount | Fixed rotation from B plus a small misalignment | One per sensor | Specified |
| Site | P | Pad (or platform) reference point | Fixed for a ground pad; moving for a platform | LND-03 | Specified |

Transforms implemented in Phase 1: L <-> B (`rotate`, `inverse_rotate`). Round trips are
verified by case V-06 (below). The others are added with the modules that use them.

---

## 3. Display angles and the upright-vehicle singularity

**Finding.** In the common yaw-pitch-roll (3-2-1) Euler sequence, an upright VTVL vehicle
(x_b along z_L) has pitch = +90 deg, which is exactly that sequence's singularity: yaw and roll
are no longer separately defined. So 3-2-1 angles are least reliable at the vehicle's most
important attitude.

**Consequence.** Telemetry and touchdown criteria use angles measured from the vertical:

```
tilt     = atan2(|x_b_L x z_L|, x_b_L . z_L)    in [0, pi]      (0 = upright)
azimuth  = atan2(x_b_L.y, x_b_L.x)               direction the nose leans, from East toward North
```

`atan2(|a x b|, a . b)` is used instead of `acos(a . b)`, because `acos` loses precision near
0 and pi, which is exactly where tilt matters (touchdown limit 5 deg).

3-2-1 angles remain available for completeness. At the singularity, roll is reported as 0
and the whole rotation is put into yaw. The test
`Frames.Euler321AtGimbalLockIsFiniteAndReproducesAttitude` checks this case.

| Function | File | Status |
| --- | --- | --- |
| `tilt_from_vertical`, `tilt_azimuth` | `src/core/frames.hpp` | Unit-tested |
| `to_euler_321`, `from_euler_321` | `src/core/frames.hpp` | Unit-tested |

---

## 4. Model M-3: attitude kinematics

**Equation.** With body angular rate omega_B [rad/s]:

```
d/dt q_LB = 1/2 * q_LB (x) [0, omega_B]
```

| Field | Content |
| --- | --- |
| Variables | q_LB unit quaternion [-]; omega_B body rate [rad/s] |
| Frame | omega_B in B; q_LB maps B to L |
| Assumptions | Rigid body; omega_B piecewise continuous over a step |
| Validity | All attitudes (quaternions have no singularity) |
| Numerical method | Classical RK4 (`src/core/rk4.hpp`), renormalised after every step, with the drift logged |
| Source | Solà (2017), section 4; Markley & Crassidis (2014) (edition to confirm) |
| Verification | V-05 (below) and `Quaternion.KinematicsMatchesFiniteDifference` |
| Status | **Unit-tested** (V-05 passing with GCC 13.3 and Clang 18 via the offline test shim, 2026-11-21). It becomes *Verified* once V-05 passes under real GoogleTest in CI (V&V Plan, "Evidence and status rules"). |

### Verification case V-05: results

Constant omega_B = (0.3, -0.2, 0.5) rad/s for 60 s from the upright attitude. Reference: the
exact solution q(t) = q0 (x) exp(omega_B t). Measured on 2026-11-21:

| Step dt [s] | Final angle error [rad] | Max norm drift per step |
| --- | --- | --- |
| 0.01 | 2.781e-11 | 2.2e-16 |
| 0.005 | 1.740e-12 | 2.2e-16 |
| 0.0025 | 1.100e-13 | 2.2e-16 |
| 0.001 | 1.451e-14 | 2.2e-16 |

The error falls by 16.0x and 15.8x per halving of dt, which is the 2^4 = 16 expected of a
fourth-order method. At the baseline 1 ms step it is 1.5e-14 rad, far inside the
1e-10 rad criterion. For this particular equation RK4 keeps |q| = 1 to round-off; the
renormalisation stays in, because that will not hold once omega varies within a step.

---

## 5. Model M-2: rotational dynamics of a variable-mass body (derivation note)

Status: **Specified, pending cross-check** against Cornelisse et al. (1979) and Zipfel (AIAA)
(R-27, R-15). Neither book was available when this was written. The derivation below is
standard Reynolds-transport reasoning, written out so that the check is against something
concrete.

### Setup

Take a control volume fixed to the vehicle structure and enclosing it. Mass inside: m(t).
Take moments about the instantaneous centre of mass C. Propellant leaves only through the
nozzle exit plane, at position r_e relative to C, with velocity u_e relative to the vehicle
(pointing out of the nozzle) and mass flow rate mdot_e > 0.

### Angular momentum balance

For a control volume, the rate of change of angular momentum inside it, plus the rate at which
angular momentum leaves with the exhaust, equals the external moment:

```
d/dt H_cv  +  mdot_e * r_e x (omega x r_e + u_e)  =  M_ext
```

The exhaust's absolute velocity relative to C is (omega x r_e) from the vehicle's rotation
plus u_e from the nozzle.

With H_cv = J omega, and the derivative taken in the rotating body frame:

```
d/dt H_cv = J omega_dot + J_dot omega + omega x (J omega)
```

J_dot is the rate of change of the inertia tensor as propellant leaves the tanks.

### Result

```
J omega_dot = M_ext + r_e x T_mom - omega x (J omega) - J_dot omega - mdot_e (|r_e|^2 I - r_e r_e^T) omega
```

Here T_mom = -mdot_e u_e is the momentum part of thrust; pressure thrust adds its own moment.
The identity r_e x (omega x r_e) = (|r_e|^2 I - r_e r_e^T) omega was used. This matches the
form written in the Phase 0 baseline (model M-2). Term by term:

| Term | Meaning | Sign effect |
| --- | --- | --- |
| r_e x T_mom | Thrust moment when thrust does not pass through C (gimbal deflection) | The control input |
| -omega x (J omega) | Gyroscopic coupling between axes | Rigid-body term; zero for rotation about a principal axis |
| -J_dot omega | Inertia shrinking as propellant leaves | J_dot is negative, so this term is positive along omega (spin-up) |
| -mdot_e (|r_e|^2 I - r_e r_e^T) omega | **Jet damping**: exhaust leaves carrying the vehicle's rotational velocity at the nozzle | Always opposes pitch and yaw rates |

### Physical sanity check: roll about the axis

For an axisymmetric vehicle with the nozzle on the axis, r_e is parallel to x_b. The jet-damping
matrix then has no roll component (|r_e|^2 - r_e,x^2 = 0), so roll gets no jet damping. But
J_xx falls as propellant drains, and the -J_dot omega term spins the roll rate **up**.

Is that physical? Propellant in the tanks rotates with the vehicle, at radius up to 0.55 m. If
it flows to the axis before leaving, its angular momentum must go somewhere. Through
wall friction, it is handed to the structure, the same way a skater spins faster when pulling
in their arms. Real propellant flow can instead keep part of that momentum as swirl and carry
it out of the nozzle. The equation above assumes it does not. That assumption goes in
LIMITATIONS.md, and this case becomes the spin-up test required by DYN-03 (Phase 4).

### Assumptions to record

1. Relative flow of propellant inside the vehicle is neglected (no internal swirl or
   Coriolis terms from flowing propellant).
2. Moments are taken about the instantaneous CoM. The CoM moves through the structure as
   tanks drain; the extra terms this creates are neglected and must be bounded in Phase 4.
3. Exhaust properties are uniform over the exit plane.

### For VTVL-H1

The jet-damping coefficient mdot_e |r_e|^2 is 381 kg m^2/s at liftoff and 570 kg m^2/s near
landing (baseline Vehicle Definition), 1.8% to 3.6% of the transverse inertia per second.
That is small but not negligible, so it stays in the model.

---

## 6. Numerical integration (Phase 1 survey)

`python/scripts/compare_integrators.py` compares explicit Euler, semi-implicit (symplectic)
Euler, classical RK4, and SciPy's adaptive DOP853 on two problems with exact solutions: a
harmonic oscillator and free fall. Results and the observed convergence orders are in
`docs/learning/PHASE1_WALKTHROUGH.md`. The decision that follows from them (RK4 fixed-step as
the physics default, DOP853 as the independent reference) is unchanged from the Phase 0
baseline.

---

## 7. Phase 2: 3-DOF point-mass model

### Model M-1 (3-DOF form): translational motion of a variable-mass point

```
dr_L/dt = v_L
dv_L/dt = F_T / m + g(z)          (F_T = thrust force in L, held constant over a tick)
dm/dt   = -mdot
g(z)    = -g0 (r0 / (r0 + z))^2 z_hat_L      ("inverse_square")
          -g0 z_hat_L                         ("constant", verification only)
          0                                   ("none", verification only)
```

| Field | Content |
| --- | --- |
| Variables | r_L [m], v_L [m/s], m [kg], F_T [N], mdot [kg/s], g0 = 9.80665 m/s^2 (defined), r0 = 6 356 766 m (USSA-1976) |
| Frame | L (ENU, flat, non-rotating; decision D2) |
| Assumptions | Point mass (no attitude); flat Earth, gravity along -z_L only; no atmosphere; commands held over each tick |
| Why no "v dm/dt" term | Control-volume form (baseline audit A-P2). The momentum carried away by the exhaust is already inside F_T. Adding the term is a classic error. It was injected deliberately once and V-03 caught it (mutation check, 2026-11-21). |
| Numerical method | RK4, fixed tick (default 1 ms), integer clock; events located inside the step |
| Source | Newton's second law for a control volume; Sutton & Biblarz (R-14, edition to confirm) for thrust |
| Status | Implemented, unit-tested, validated against an independent reference (below) |

### Model M-4 (Phase 2 form): engine

```
mdot = throttle * mdot_max         (throttle = 0, or in [throttle_min, throttle_max])
T    = mdot * Isp_vac * g0         (vacuum: no -p_a A_e term until Phase 3)
```

Thrust and mass depletion come from the same `mdot`, so they cannot disagree. The engine stops
when usable propellant reaches zero (mass = dry mass + residual). Phase 2 limitations: no
pressure term (sea-level thrust about 6 kN too high), instant throttle, and no start or stop
transients. All three are recorded in every `run.json` under `model_fidelity`.

### Pad constraint, events and clock

- **Pad:** while on the pad, acceleration is zero until thrust + weight > 0. This is decided
  at the start of each tick, so liftoff time is resolved to one tick.
- **Flameout:** mass is linear in time within a tick, so the exact flameout time is
  `t + (m - m_empty) / mdot`. The step is split there.
- **Ground contact:** bisection on the sub-step until the bracket is shorter than
  `event_time_tolerance_s` (default 1e-9 s). The run ends there; Phase 2 has no landing model.
- **Clock:** `t = tick * tick_us / 1e6`, using an integer product and one division. A
  million ticks give exactly 1000 s, with no accumulated drift (test
  `Phase2.ClockHasNoAccumulatedDrift`).

### Phase 2 verification and validation results (2026-11-21)

Measured with GCC 13.3 and Clang 18 (Linux, workspace) through the offline test shim. Pending
on the owner's machine: the same tests under GoogleTest with MSVC.

| Case | Criterion | Result |
| --- | --- | --- |
| V-01 free fall, constant g | position < 1e-9 m; contact time < 1e-8 s | Pass |
| V-02 3D projectile | position < 1e-9 m on every axis | Pass |
| V-03 Tsiolkovsky, zero g | delta-v relative error < 1e-6; mass exact; flameout at 2400/22 s | Pass |
| V-12 convergence (steps 2, 1, 0.5 s vs 1 ms) | observed order 3.7 to 4.3 | Pass; probe showed ratios 15.99 and 16.03, so order 4.00 |
| V-13 determinism | two runs byte-identical | Pass |
| V-14 flight-software isolation | no world/sim/sensors includes in src/fsw | Pass; an injected include fails it |
| Validation vs independent Python reference (tomllib + DOP853) | position < 1e-6 m, velocity < 1e-7 m/s, mass < 1e-7 kg, contact time < 1e-6 s | Pass. Actual differences: 2.1e-9 m, 4.8e-11 m/s, 1.2e-9 kg, 7.7e-11 s (hop) |
| Validation sensitivity | A 0.03 % error (g = 9.81 in the engine) must be detected | Detected |

Benchmark (workspace Xeon 2.1 GHz, not the Aspire 3): 2.25e7 ticks/s for the hop, which is
about 23,000x real time. The Aspire 3 figure is still to be measured (PER-01).

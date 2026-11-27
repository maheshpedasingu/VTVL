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
| Local inertial | L | Pad centre, on the pad surface (P7-01) | x East, y North, z Up (ENU), right-handed | Flat, non-rotating (D2). Treated as inertial for V1. The ground is z = 0. | Implemented |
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
| Status | **Verified** (V-05 passes under GoogleTest v1.17.0 in CI on GCC, Clang, sanitizers and MSVC, commit dfe806f, 2026-11-21). |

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

Status: **Implemented, Unit-tested (Phase 4); cross-checked against one published source.**
Nanjangud & Eke, "Geometry of motion and nutation stability of free axisymmetric variable mass
systems", arXiv:1807.01575, eq. (1)-(2): their general attitude equation reduces to the result
below under the same assumptions (steady, axisymmetric, non-whirling internal flow), and adds
a finite exit-plane term that Phase 4 now includes (see "Exit-plane correction"). The second
cross-check planned at Phase 0, against Cornelisse et al. (1979) or Zipfel (R-27, R-15), is
still open: neither book has been available. The derivation below is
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

### Exit-plane correction (added in Phase 4)

Treating the exhaust as leaving from a point ignores the size of the exit plane. Integrating the
exhaust's angular momentum flux over a uniform circular exit of radius R_e (Nanjangud & Eke,
eqs. 1-2) adds, for a nozzle on the axis,

```
mdot R_e^2 / 2   about the roll axis,      mdot R_e^2 / 4   about each transverse axis
```

so the jet-damping matrix becomes
`D = mdot [ |r_e|^2 I - r_e r_e^T + (R_e^2/4)(I + x_b x_b^T) ]`. For VTVL-H1, R_e^2 = A_e/pi =
0.019 m^2: under 0.1 % of the transverse term, but it is the ONLY jet damping about the roll axis.
The tilt of the exit plane under gimbal deflection is neglected in this small term.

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

## 7. Phase 2: 3-DOF point-mass model (superseded by section 9 in Phase 4)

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

Benchmark (workspace Xeon 2.1 GHz): 2.25e7 ticks/s for the hop, about 23,000x real time.
Aspire 3 (i5-1334U): 2.01e7 ticks/s, measured by the owner (PER-01). Status of V-01, V-02,
V-03, V-12, V-13, V-14 and the validation: **Verified** (all pass under GoogleTest in CI,
commit dfe806f).

## 8. Phase 3: atmosphere, engine dynamics, drag

Status of every model in this section: **Implemented, Unit-tested** (GCC 13.3, Clang 18,
ASan/UBSan, offline shim; 2026-11-21). They become *Verified* when CI passes on the Phase 3
commit.

### Model M-5: U.S. Standard Atmosphere 1976 (0 to 86 km)

Source: U.S. Standard Atmosphere, 1976 (NOAA/NASA/USAF). Identical to the 1962 standard at and
below 51 km.

```
H = r0 z / (r0 + z)                         geopotential altitude, r0 = 6 356 766 m
T = T_b + L_b (H - H_b)                     linear temperature within each layer
p = p_b (T_b / T)^(g0 M0 / (R* L_b))        L_b != 0
p = p_b exp(-g0 M0 (H - H_b) / (R* T_b))    L_b = 0 (isothermal)
rho = p M0 / (R* T),   a = sqrt(gamma R* T / M0)
R* = 8.31432 J/(mol K), M0 = 0.0289644 kg/mol, gamma = 1.40, g0 = 9.80665 m/s^2
```

Layer bases H_b [km]: 0, 11, 20, 32, 47, 51, 71, with lapse rates -6.5, 0, +1.0, +2.8, 0,
-2.8, -2.0 K/km. The C++ stores the published base pressures; the Python reference chains them
from 101 325 Pa with the equations above. **Limitations:** above 86 km the model returns
vacuum (p = rho = 0); no humidity, weather, day/night or latitude effects; no wind (ENV-03,
Phase 8).

### Model M-4 (Phase 3 form): engine

```
mdot  = eta * mdot_max
T     = max(0, mdot * Isp_vac * g0 - p_a * A_e)
d eta/dt = clamp((eta_target - eta) / tau, -slew, +slew)    first_order engine
```

`eta` is the actual throttle (a state, integrated with RK4), `eta_target` the sequencer's
target. VTVL-H1: tau = 0.15 s, slew = 0.5 /s, ignition delay 0.5 s, A_e = 0.06 m^2.
Sea-level full thrust 56.5 kN (vacuum 62.6 kN).

Engine sequencer (decided once per tick, after the flight software):

| Mode | Target | Leaves when |
| --- | --- | --- |
| Off | 0 | command > 0 -> Starting (event `start_sequence`) |
| Starting | 0 | delay elapsed -> Running (`ignition`); command 0 -> Off (`start_aborted`) |
| Running | command | command 0 -> ShuttingDown (`shutdown`) |
| ShuttingDown | 0 | eta <= 1e-6 at a tick -> Off, eta set to 0 (`engine_off`) |
| Failed | 0 | reserved for Phase 8 failure injection |

**The thrust clamp.** At low throttle near sea level, `p_a A_e` exceeds momentum thrust (at
5 % throttle: 3.1 kN against 6.1 kN). A real nozzle would separate; the model instead clamps
thrust to zero while propellant still flows. Flow separation is not modelled.
`engine_model.dynamics = "instant"` keeps the Phase 2 ideal engine for verification cases.

### Model M-6: aerodynamic drag (3-DOF; Phase 4 replaces it with the body-axis form in section 9)

```
F_D = -1/2 rho |v| v C_D(M) S,    M = |v| / a,    S = pi r^2 (outer radius)
```

`C_D(M)` is linear interpolation in the `[aero]` table of `h1.toml`, held constant beyond its
ends. **The table is a PLACEHOLDER** with a plausible shape (transonic rise to 1.2 at
Mach 1.1), not derived from any geometry or data; drag results are illustrative until it is
replaced (Phase 4 aerodynamics work). No wind, no lift, no base-drag change with the plume.

### Pad and events with engine dynamics

Liftoff is decided at the start of each tick: the pad releases the vehicle when
`T + D_z - m g > 0`. With the first-order engine, thrust ramps up after ignition, so liftoff
comes about 1.45 s after ignition for the hop (at 2.951 s), not at ignition.

### Phase 3 verification and validation results (2026-11-21)

| Case | Criterion | Result |
| --- | --- | --- |
| V-07 atmosphere: published bases | T exact; p within 5e-6 relative of the published 6-digit values at 0, 11, 20, 32, 47, 51 km | Pass |
| V-07 layer consistency | each layer's equations reach the next base pressure within 2e-6 | Pass |
| V-07 sea level | rho = 1.2250 kg/m^3, a = 340.294 m/s (tabulated) | Pass |
| V-07 monotonic, vacuum above 86 km | p strictly falls every 50 m | Pass |
| Pressure thrust | sea-level full thrust = 22 c - 101325 x 0.06; clamp at 5 % | Pass |
| V-08 drag fall vs tanh solution | v < 1e-8 m/s, z < 1e-6 m over 300 s; reaches v_t within 1e-4 | Pass |
| V-10 throttle response | slew ramp then exponential, < 1e-8; ignition 0.5 s; engine_off within one tick of analytic 8.5336 s | Pass |
| V-03 with engine dynamics, vacuum | delta-v = c ln(m0/m1) within 1e-9 for any throttle history | Pass |
| Validation vs Python reference (now with atmosphere, drag, engine dynamics) | position < 2e-5 m, velocity < 1e-6 m/s, mass < 1e-7 kg, throttle < 1e-7, events < 1e-9 s | Pass. Actual: 5.2e-6 m, 2.8e-7 m/s, 1.5e-9 kg, 3.8e-10 |
| Error shrinks with tick | halving the tick must at least halve the error | Pass: 5.2e-6, 3.4e-7, 1.4e-7 m at 1, 0.5, 0.25 ms |

**Why the validation tolerance was loosened (from 1e-6 m to 2e-5 m).** The Phase 3 dynamics
have kinks: the throttle switches from the slew limit to the exponential, and thrust hits the
zero clamp during tail-off. RK4 is fourth order only for smooth right-hand sides; in the one
step containing a kink its error is O(h^2). The study above shows the residual comes from
there (it shrinks with the step, and the largest jump is at the thrust clamp, t = 20.84 s).
The two implementations still agree to 5 micrometres over a 950 m flight. Locating kinks as
events would restore fourth order; not needed at this accuracy (recorded as P3-06).

**Mutation checks** (each injected bug must fail a test): pressure term removed; drag doubled;
slew limit removed; geometric altitude used instead of geopotential; base pressure typo
22632.06 -> 22630.06. All five detected (the last only by V-07, since the hop stays below 1 km).

**Hop result (hypothetical VTVL-H1, open loop):** start command 1.0 s, ignition 1.5 s,
liftoff 2.951 s, cut-off 19.0 s, engine off 22.534 s, apogee 949.4 m, ground contact at
41.999 s and 127.7 m/s. Nothing lands yet.

**Benchmark:** the hop now runs at 3.4e6 ticks/s in the workspace (was 2.25e7), about 3,400x
real time. The cost is the atmosphere's `pow`/`exp` in every RK4 stage. Still far above the
real-time requirement; caching or tabulation is possible later if 6-DOF needs it.

## 9. Phase 4: 6-DOF rigid-body dynamics

Status of every model in this section: **Implemented, Unit-tested** (GCC 13.3, Clang 18,
ASan/UBSan, offline shim; 2026-11-21); validated against the independent Python reference.
*Verified* once CI passes on the Phase 4 commit. Code: `src/world/rigid_body.hpp`,
`mass_properties.hpp`, `aero.hpp`.

### State and equations (models M-1, M-2, M-3)

State: CoM position r_L and velocity v_L, attitude q_LB, body rates w_B, mass m, throttle eta.

```
dr/dt   = v
dv/dt   = R(q) (F_T + F_A) / m + g(z)
dq/dt   = 1/2 q (x) [0, w]
J dw/dt = M - w x (J w) - (dJ/dt) w - D w
dm/dt   = -mdot,   deta/dt as in M-4
```

- **Thrust** acts at the gimbal pivot (structural x = 0) along the nozzle axis
  `d_B = Rz(dy) Ry(dp) x_b = (cos dy cos dp, sin dy cos dp, -sin dp)`.
  Moment about the CoM: `(-x_cm x_b) x T d_B`, so a positive pitch deflection gives a
  **negative** pitch moment, `-T x_cm sin dp`. Gimbal angles are applied instantly: actuator
  lag and rate limits arrive with the controller in Phase 6.
- **J** = diag(J_roll, J_t, J_t) about the CoM, from M-7; dJ/dt = (dJ/dm_p)(-mdot), exact.
- **D** = jet damping with the exit-plane correction (section 5); r_e = -x_cm x_b + x_e d_B.
- After every RK4 step the quaternion is renormalised.
- **Pad:** the vehicle cannot move or rotate until net upward force > 0 (as before).
- **Ground:** the run ends when the CoM reaches z = 0. Legs and contact geometry arrive in
  Phase 7; until then "ground contact" is a CoM-altitude event, not a touchdown.

### Model M-7: mass properties

Fixed parts (thin-shell structure, solid-cylinder engine, thin-shell stowed legs,
solid-cylinder RCS gas) plus two liquid cylinders (oxidiser, fuel) of radius r_t that drain
from the top in the mixture ratio. Totals by the parallel-axis theorem:
`x_cm = S1/m`, `J_t = Q - m x_cm^2`, with `S1 = sum m_i x_i`, `Q = sum (J_t,i + m_i x_i^2)`.

Exact derivatives (removing dm removes a thin disc at the liquid's top surface x_top = b + h):

```
d(m_k x_k)/dm_k          = x_top,k
d(J_t,k + m_k x_k^2)/dm_k = r_t^2/4 + x_top,k^2
dJ_roll/dm_p             = r_t^2 / 2
dJ_t/dm_p                = dQ/dm_p - 2 x_cm dS1/dm_p + x_cm^2
```

Derivation of the second line, with h = m_k/k and k = rho pi r_t^2:
`f = m(r_t^2/4) + m^3/(12k^2) + m(b + m/2k)^2`, so
`f' = r_t^2/4 + h^2/4 + (b + h/2)^2 + h(b + h/2) = r_t^2/4 + (b + h)^2`.
**Assumptions:** liquid moves rigidly with its tank (no slosh, no swirl); the CoM's drift
through the structure (|dx_cm/dt| < 0.02 m/s) adds no terms.

### Model M-6 (Phase 4 form): body-axis aerodynamics

```
F_B = -1/2 rho |v_B| S [ C_A(M) u x_b + C_Na (0, v, w) ],   v_B = (u, v, w) = R(q)^T v_L
moment about the CoM = ((x_cp - x_cm) x_b) x F_B
```

Along the axis this equals the Phase 3 drag exactly (test `AxialFlightReducesToThePhase3Drag`).
**PLACEHOLDERS:** C_Na = 2 /rad and x_cp = 5.0 m, one value for all Mach numbers and for
nose-first and tail-first flight. No aerodynamic damping (pitch-rate) term. With x_cp above the
CoM, VTVL-H1 is statically unstable nose-first and stable tail-first under these placeholders.

### Phase 4 verification and validation results (2026-11-21)

| Case | Criterion | Result |
| --- | --- | --- |
| V-04 torque-free axisymmetric body, 60 s | w error < 1e-8 rad/s; energy and |H_L| drift < 1e-9 | Pass: 3.9e-12 rad/s, 1.4e-14, 1.4e-12 |
| V-09 mass properties vs `vehicle_h1.py` (11 loads, 0 to 2500 kg) | < 1e-9 relative | Pass |
| V-09 exact derivatives | vs central differences (C++) and vs numerical derivatives of the Python model | Pass |
| DYN-03 roll of a burning vehicle | w = w0 (J/J0)^(R_e^2/r_t^2 - 1), < 1e-10 | Pass: 7e-13; roll rate +28 % after 60 s |
| Jet damping, pure pitch, 30 s | vs quadrature of d(Bw)/dt = -mdot((x_cm - x_e)^2 + R_e^2/4) w, < 1e-9 | Pass: 1.3e-13; pitch rate falls to 60 % |
| Gimbal moment | M = -T x_cm sin(delta) about the deflection axis | Pass |
| Pad holds attitude until liftoff | q and w unchanged on the pad | Pass |
| Validation vs Python reference, 4 scenarios incl. a 3-D tumble with roll | attitude < 1e-7 rad, rates < 5e-8 rad/s (plus Phase 3 limits) | Pass: worst 1.4e-8 rad, 1.0e-8 rad/s; falls to 5.4e-10 rad at 0.25 ms (kink error, as in Phase 3) |

**Mutation checks** (each must fail a test): jet damping removed; dJ/dt sign flipped;
gyroscopic term removed; quaternion product order swapped; exit-plane term removed;
centre-of-pressure arm reversed; tank derivative taken at the centroid instead of the top
surface. All seven detected. The gyroscopic and product-order bugs were first caught only by the
C++ analytic tests: the planar hop scenarios cannot see them. The 3-D tumble scenario was added
so that the independent validation catches them too, and it does.

**Not yet done for the Phase 4 gate:** comparison with selected NASA 6-DOF check cases (R-01).
Their published data must be downloaded and their assumptions matched (most use a rotating,
round Earth, so they need the planned WGS-84 test mode). That is Phase 4b.

**Benchmark** (workspace): 1.3e6 to 1.7e6 ticks/s, about 1,300 to 1,700x real time (was 3.4e6
for 3-DOF). The cost is the mass-property and moment evaluation in each RK4 stage.

**Example runs (hypothetical VTVL-H1, open loop, no attitude control):**
`hop_open_loop` is unchanged from Phase 3 (no rotation is excited). `hop_gimbal_pulse`
(0.5 deg for 0.5 s) tilts 112 deg by impact and lands 78 m west of the pad at 108 m/s, a
demonstration of why Phase 6 needs attitude control.

## 10. Phase 5a: sensor models

Status: **Implemented, Unit-tested** (GCC 13.3, Clang 18, ASan/UBSan, offline shim; 2026-11-21).
Code: `src/sensors/sensor_suite.*`, `src/core/random.hpp`. *Verified* once CI passes on the
Phase 5a commit. The navigation filter that uses these measurements is Phase 5b.

### Random numbers (NUM-05)

SplitMix64 seeding, xoshiro256** generator, 53-bit uniforms, Box-Muller normals, all written out
in `core/random.hpp` because `std::normal_distribution` is not the same across compilers. Each
sensor has its own stream `Rng(seed, sensor_id)`. The integer and uniform outputs match an
independent Python implementation bit for bit (`test_random_crosscheck.py`). Normals use
`std::log`/`std::cos`, so they are reproducible per build; across C libraries they may differ in
the last bit.

### Model M-10: IMU

The accelerometer measures **specific force** at the CoM, f_B = R(q)^T (dv/dt - g_L); at rest on
the pad it reads +g along the vehicle axis. Per sample (100 Hz, equal to the flight-software rate,
delivered 2 ms later):

```
dv     = (I + S_a) M_a dv_true     + b_a T + n_a,   n_a ~ N(0, VRW^2 T)
dtheta = (I + S_g) M_g dtheta_true + b_g T + n_g,   n_g ~ N(0, ARW^2 T)
b_k+1  = b_k + N(0, K^2 T)                          bias random walk
```

dv_true and dtheta_true are sums over the 1 ms physics ticks (rectangle rule). S (scale factor),
M (misalignment, non-orthogonal off-diagonal terms) and the initial biases are drawn once per run.
**Limitations:** IMU at the CoM (no lever arm), no coning or sculling correction, no vibration,
temperature, quantisation or bias instability.

### Model M-11: barometer, altimeter, GNSS-like, propellant gauge

| Sensor | Rate, delay | Model |
| --- | --- | --- |
| Barometer | 20 Hz, 20 ms | p_atm(z_cm) + b_p + N(0, 5 Pa^2); b_p ~ N(0, 20 Pa^2) fixed per run |
| Altimeter | 20 Hz, 10 ms | range along -x_b from the mount (x = -1.0 m) to z = 0, + N(0, (0.05 + 0.005 r)^2); invalid beyond 150 m or 30 deg from nadir |
| GNSS-like | 5 Hz, 100 ms | CoM r_L + N(0, diag(1.5, 1.5, 3.0 m)^2), v_L + N(0, 0.1 m/s^2) |
| Propellant gauge | 100 Hz, none | usable propellant + N(0, 5 kg^2) |

All values are **assumptions** (vehicle file comments), not datasheet values. Measurements carry
their measurement time; the delay is a whole number of physics ticks. **Limitations:** the
barometer sees the standard atmosphere (no weather, no position error from airflow); GNSS errors
are white (no multipath, no slowly varying errors); the ground is the plane z = 0 where the CoM
starts, so the altimeter mount is below "ground" on the pad and the altimeter reads invalid
until the CoM is about 4.4 m up. The leg and contact geometry of Phase 7 fixes this.

### Flight-computer boundary

With `sensors.mode = "realistic"` the flight software receives only these measurements, and
`truth_access` must be false. With `"ideal"` it receives the truth copy and `truth_access`
must be true. Any other combination is rejected (FSW-02). Truth (telemetry.csv), measurements
(measurements.csv) and, from Phase 5b, estimates are logged separately (SEN-06).

### Phase 5a verification results (2026-11-21)

| Case | Criterion | Result |
| --- | --- | --- |
| V-15 IMU white noise, 1-hour static record, overlapping Allan deviation (Python) | N within 10 % on all 6 axes | Pass: worst 1.6 % |
| IMU bias random walk, 10-hour record | K within 20 % | Pass: worst 13 % (1 hour gives up to 38 %: too few long intervals) |
| Accelerometer on the pad | reads +g along x_b | Pass (exact with errors off; within 0.5 % with errors on) |
| Scale factor, misalignment, bias | output = (I+S)M true + b T exactly (noise off) | Pass |
| Delays and rates | sample measured at 0.01 s arrives in the 0.02 s packet (2 ms delay) | Pass |
| Barometer, altimeter geometry and limits, GNSS statistics | exact or within 3 % (sigma from 20,000 samples) | Pass |
| Determinism | same seed: identical measurements; different seed: different | Pass |
| Open-loop truth unchanged by sensors | bit-identical trajectory | Pass |
| RNG cross-language | bit-identical to independent Python | Pass |

**Mutation checks:** accelerometer reading acceleration instead of specific force; white noise
not scaled by sqrt(T); bias random-walk step not scaled by sqrt(T); altimeter ignoring beam
angle; delay ignored; barometer bias dropped. All six detected.

**Benchmark:** 1.0e6 ticks/s with realistic sensors (1.7e6 without), about 1,000x real time.

## 11. Phase 5b: navigation filter (model M-12)

Status: **Implemented, Unit-tested**; NAV-02 consistency gate passing (GCC 13.3, Clang 18,
ASan/UBSan, offline shim; 2026-11-22). *Verified* once CI passes on the Phase 5b commit.
Code: `src/fsw/navigation.*`, `src/fsw/std_atmosphere.hpp`, `src/core/matrix.hpp`.

### Formulation

Error-state EKF after Sola, *Quaternion kinematics for the error-state Kalman filter*
(arXiv:1711.02508), attitude error in body axes, q_true = q_hat (x) Exp(dtheta).
**16 error states:** dr, dv, dtheta, db_a, db_g (15, as planned) **plus the barometer bias**
(decision P5-08). Equations in `navigation.hpp`; summary:

```
propagation (per IMU sample, 100 Hz):
  w = dtheta/T - b_g,  f = dv/T - b_a,  q <- q (x) Exp(w T)
  a = (R0 + R1) f / 2 + g(z),  r <- r + v T + a T^2/2,  v <- v + a T
  F = I + A T: dr/dv = I, dv/dtheta = -R0[f]x, dv/db_a = -R0, dtheta/dtheta = Exp(wT)^T, dtheta/db_g = -I
  Q = diag(0, VRW^2 T, ARW^2 T, K_a^2 T, K_g^2 T, 0)
updates (Joseph form, then attitude reset G = I - [dtheta/2]x):
  barometer  p_std(z) + b_p          H: dp/dz on dz, 1 on db_p
  altimeter  z/c + (x_s - x_cm)      H: 1/c on dz, (z/c^2) e_z^T R [x_b]x on dtheta
  GNSS       r_L, v_L                H: identity blocks
gate: NIS > chi-square 99.9 % (10.828 for 1 dof, 22.458 for 6) -> rejected (NAV-03)
```

The flight software has its **own** standard atmosphere (`fsw/std_atmosphere.hpp`), checked
against the world model (pressure within 3e-6, slope equal to the numerical derivative).
x_cm comes from a centre-of-mass table indexed by the propellant gauge (interpolation error
< 0.016 m). **Initialisation:** a pad-alignment measurement (survey of r, v, q with errors,
delivered once).

**Delayed measurements.** Each measurement is predicted from the stored nominal state at its
own time, and mapped to the present through H Psi_j with Psi_j = Phi(now, t_j)^-1, kept for
the last 40 filter steps. After each correction the stored states are shifted by Psi_j dx.
Process noise between t_j and now is ignored in this mapping.

### Neglected (limitations)

Gravity gradient in F; the IMU lever arm (the IMU is at the CoM in the sensor model);
coning and sculling; IMU scale factor and misalignment (see the full-error result below);
heading is unobservable in vertical flight (its uncertainty stays at the alignment value).

### A sensor-model fix found by the filter

The first campaign showed ANEES 21.9 during engine shutdown (bound 17.1). The cause was in the
**truth** IMU model: increments were summed with the rectangle rule on 1 ms ticks, which is
biased while thrust changes quickly. The IMU now uses the integrated motion itself,
dv = R(q_mid)^T (v_end - v_start - g h), and dtheta by the trapezoid rule. Shutdown ANEES fell to
15.9. (P5-02 amended.)

### Phase 5b results (2026-11-22)

NAV-02 campaign: `nav_consistency.toml`, 100 runs (seeds 1-100), IMU scale factor and
misalignment off (the filter does not model them). Bounds: chi-square two-sided, Sidak
level 99.57 % per statistic for 12 statistics (overall 95 %).

| Statistic | Result | Bounds |
| --- | --- | --- |
| ANEES full (16 dof), time-mean | 15.95 | 14.43 - 17.66 |
| ANEES position / velocity / attitude (3 dof) | 2.97 / 2.97 / 3.19 | 2.35 - 3.75 |
| ANEES full by segment: pad, burn, shutdown, coast, descent | 16.29, 15.82, 15.88, 16.11, 15.85 | 14.43 - 17.66 |
| Mean NIS barometer (1 dof, n = 84,000) | 0.9900 | 0.9861 - 1.0140 |
| Mean NIS altimeter (1 dof, n = 16,300) | 1.0197 | 0.9686 - 1.0319 |
| Mean NIS GNSS (6 dof, n = 21,000) | 6.0294 | 5.9319 - 6.0685 |
| Gate rejections | 0.09 % / 0.13 % / 0.11 % | nominal 0.1 % |

**How the criterion was chosen (disclosed).** A first criterion, "95 % of time points inside plain
95 % bounds", gave 71 %, 94 % and 70 % on three seed sets (1-100, 101-200, 201-300) for the
same filter, because the ANEES points of one campaign are strongly correlated in time. The
barometer NIS of seeds 1-100 (0.9900) was just below a plain 95 % bound (0.9905); pooled over
300 runs it is 0.999. The criterion above was then chosen, with a stated multiple-comparison
correction, and checked on all three seed sets: all pass.

**Accuracy (RMS over 100 runs, whole flight):** horizontal 0.31 m, vertical 0.15 m, velocity
0.036 m/s, attitude 0.32 deg (mostly heading, which is unobservable in vertical flight).

**With all IMU errors on (`hop_realistic_sensors`, 100 runs, reported, not gated):** with the
16-state filter, accuracy was almost unchanged (vertical 0.16 m, velocity 0.040 m/s), but the
filter was **overconfident**: ANEES 104 (ideal 16), velocity 9.8 (ideal 3), worst during shutdown
(217). Under 15 m/s^2 of thrust a 300 ppm scale factor looks like a 0.0045 m/s^2 bias; the filter
learned a false bias and too much confidence in it (decision P5-10). Fixed in Phase 6b, see
"Accelerometer axial coupling" below.

### Accelerometer axial coupling (Phase 6b, decision P6-06)

The true accelerometer output is f_meas = (I + S) M f + b_a + noise. On this vehicle the specific
force is almost entirely axial (body x), so the scale and misalignment error reduces to its first
column times f_x:

    f_meas ~= f + b_a + k_a f_x,   k_a = ((I+S)M)[:,0] - e_x = (s_x, m_yx, m_zx)  (to first order)

Three states k_a (constant, no process noise, initial sigma 300 ppm and 0.5 mrad) are added:

    correction:  f = dv/T - b_a - k_a (dv_x/T)
    Jacobian:    dv/dk_a = -T f_x R0,   Q_k = 0

19 states in all. The truth for the NEES is the first column of the simulated (I + S)M minus e_x,
so the new states are checked against the truth like the others. The other six terms of (I+S)M
multiply the lateral specific force (aerodynamic, below 0.1 m/s^2) and are left unmodelled; the
gyro scale and misalignment are also unmodelled: in this flight the body rates are near zero, and
switching them on or off changes the errors by 1e-16 (checked). They will matter once the vehicle
manoeuvres (Phase 6c onward): to be rechecked then.

**Results (2026-11-22, 100 runs each):**

| Campaign | ANEES full (19 dof) | position / velocity / attitude | Gated? |
| --- | --- | --- | --- |
| `nav_consistency` (gyro scale/misalignment off) | 18.75 in [17.29, 20.81] | 2.96 / 2.94 / 3.18 | Yes, all 17 tests pass |
| `hop_realistic_sensors` (every IMU error on) | 18.75 (was 104 with 16 states) | 2.96 / 2.94 / 3.18 | Reported |

Accuracy is unchanged: horizontal 0.31 m, vertical 0.16 m, velocity 0.037 m/s, attitude 0.32 deg.
The covariance can now be relied upon by the controller and guidance.

### Tests and mutation checks

Unit: Jacobians of barometer and altimeter vs finite differences (at 20 deg tilt); F vs finite
differences of the nominal propagation; delayed updates equal on-time updates (no process noise,
two delayed measurements, states within 1e-7, covariance within 2e-5 of scale); outlier
rejected with the estimate untouched; GNSS dropout grows and then recovers the uncertainty;
matrix library; flight-software atmosphere vs world atmosphere.

Mutations (each must fail a test): dv/dk_a Jacobian block removed (Phase 6b; F vs finite
differences fails, rows 3-5, column 16); delay mapping ignored; dv/dtheta sign; accelerometer bias
random walk missing from Q; barometer bias missing from H; altimeter attitude Jacobian dropped;
stored history not corrected. **All six detected.** Three of them (delay mapping, altimeter
attitude term, history correction) were invisible to the 100-run campaign, because their effect
in a vertical hop is far below the sensor noise; the direct unit tests were added for them.

**Benchmark:** 3.3e5 ticks/s with the filter running (330x real time); the cost is the
40-step delay history.

## 12. Phase 6a: actuators (model M-8) and command validation

Status: **Implemented, Unit-tested** (GCC 13.3, Clang 18, ASan/UBSan, FMA build, offline shim;
2026-11-22). *Verified* once CI passes on the Phase 6a commit.

### Gimbal actuator (PRP-05)

Each axis follows its command with a first-order lag and a rate limit; the thrust uses the
**actual** angle (now part of the integrated state):

```
d(delta)/dt = clamp((delta_cmd - delta) / tau_g, -rate_g, +rate_g)
tau_g = 0.05 s, rate_g = 20 deg/s, |delta_cmd| <= 6 deg      (Vehicle Definition)
```

Active with `engine_model.dynamics = "first_order"`; the `instant` model keeps the ideal gimbal
for analytic verification cases. **Limitations:** no backlash, no gimbal inertia or load-dependent
rate, no coupling between axes, angle limit applied per axis (square, not a cone).

### RCS roll thrusters (PRP-06)

Two pairs of 50 N cold-gas thrusters at 0.6 m produce a pure roll couple of +/- 60 N m. Each
flight-software cycle commands a signed on-time; the valves open for whole 1 ms ticks from the
start of the cycle, and a request shorter than the 5 ms minimum on-time does not open them
(minimum impulse bit 0.25 N s per thruster, 0.30 N m s of roll impulse). Gas flow while firing:
2F / (Isp g0) = 0.146 kg/s with the **assumed** Isp = 70 s. The gas is a state of its own (so
it is not mistaken for propellant); the RCS-gas part of the mass model scales with it. When the
gas runs out, the torque stops. **Limitations:** no valve opening or closing transients, no
plume impingement, no thrust on other axes, RCS-gas dJ/dt neglected.

### Command validation (FSW-03, V-16)

Rejected: non-finite values; throttle not 0 and outside [0.40, 1.00]; gimbal beyond +/- 6 deg;
a gimbal step larger than rate x period (0.2 deg per 10 ms cycle); an RCS on-time longer than one
cycle. A rejected command is replaced by the **last valid command** (P6-01). Every rejection is
logged as an event and counted.

**Found while adding the rate check:** the open-loop program commanded its gimbal pulse as a step,
and in one test the first command combined ignition with a 1 deg step. The step was rejected,
the last valid command was "engine off", and the vehicle never lifted off. The program now ramps
its gimbal command at the rate limit. The flight software must always do this.

### Results (2026-11-22)

| Case | Criterion | Result |
| --- | --- | --- |
| V-10 gimbal: 2 deg step | rate-limited ramp to 1 deg at 0.05 s, then 2 - exp(-(t - 0.05)/0.05) deg; error < 1e-9 deg | Pass |
| V-16: NaN, infinity, range, over-rate (both axes), RCS too long | 100 % rejected, last valid command held, reason logged | Pass (9 of 9) |
| RCS pulses, 100 x 5 ms | roll impulse 30 N m s, roll rate = impulse/J to 1e-4, gas = flow x 0.5 s to 1e-12 kg, no other axis, no translation | Pass |
| RCS minimum on-time, through the executive | 4 ms requests: no firing and no gas used; 5 ms requests: 50 pulses as predicted | Pass |
| RCS gas exhausted | gas never negative; torque stops | Pass |
| Open-loop gimbal pulse | no rejected commands; actuator lags (< 0.2 deg 10 ms after the first command) | Pass |
| Validation vs Python reference (now with the command ramp and gimbal lag) | gimbal angle < 1e-9 rad; previous limits | Pass: 1.0e-10 rad; attitude 2.0e-8 rad |

**Mutation checks:** thrust from the commanded instead of the actual gimbal; gimbal rate limit
ignored; RCS gas not removed from the total mass; RCS firing with an empty tank; minimum on-time
ignored; over-rate commands accepted. **All six detected.**

## 13. Phase 6b: attitude control and allocation (model M-13)

Status: **Implemented, Unit-tested** (GCC 13.3, Clang 18, ASan/UBSan, FMA build; 2026-11-22).
*Verified* once CI passes on the Phase 6b commit. Requirements: CTL-01 (attitude control on the
quaternion error), CTL-02 (margins), CTL-03 (allocation with saturation priority), CTL-04
(set-point interface).

### Set-point interface (CTL-04)

Guidance gives control an `AttitudeSetpoint` each cycle: reference attitude q_ref (body -> local),
reference body rate, throttle, and an `engaged` flag. Control never chooses the trajectory and
guidance never touches an actuator. Until Phase 6c, a stand-in program (`attitude_hold_hop`)
supplies the set-point: the open-loop throttle schedule, upright attitude, and an optional test
step about one body axis.

### Control law (CTL-01)

```
q_e     = conj(q_ref) (x) q_hat                      body attitude error
theta_e = rotation vector of q_e (short way, w_e >= 0)
alpha   = -Kp theta_e - Kd (w_hat - w_ref)            per axis
Kp = wn^2, Kd = 2 zeta wn;   pitch/yaw wn = 4 rad/s, zeta = 0.7;  roll wn = 2 rad/s, zeta = 0.7
M_cmd   = J_hat alpha,  J_hat = diag(J_roll, J_t, J_t) from the flight-software table
```

The gains are in angular-acceleration units, so they stay constant while the inertia falls by
27 %. Estimates used: q_hat from the navigation filter; w_hat = dtheta/T - b_g_hat from the latest
IMU increment; f_x = (dv_x/T)(1 - k_x_hat) - b_ax_hat. In the ideal test mode (truth access,
flagged) the packet's truth fields are used instead. A test checks that in realistic mode the
controller's output does not change when the packet's truth fields are filled with nonsense
(FSW-01).

### Allocation (CTL-03)

Pitch and yaw use the engine gimbal. With the convention of `world/rigid_body.hpp`:

```
M_y = -T x_cm sin(d_p),   M_z = -T x_cm sin(d_y) cos(d_p)
sin(d_p) = -M_y / (T_hat x_cm_hat),   sin(d_y) = -M_z / (T_hat x_cm_hat cos d_p)
T_hat = m_hat f_x, low-pass filtered (tau = 0.05 s)
```

Saturation priority: (1) if either axis would exceed the 6 deg limit, both are scaled by one
factor, so the moment keeps its direction and loses size; (2) the step from the previous command
is limited to one cycle of the 20 deg/s rate, again by one common factor, so the command always
passes the rate check of FSW-03 (P6-02) and still points the right way. When no thrust is
expected, or T_hat is below 5 kN, the gimbal returns to centre: the accelerometer measures drag
too (falling tail-first, drag points along +x_b), and must not be mistaken for thrust. (Phase 7b:
thrust is expected while the engine is commanded on *and* through its tail-off after a cutoff,
last throttle / slew + 5 tau, about 2.75 s from full; before that change the vehicle lost attitude
control during the tail-off and coasted to apogee rotating.)

Roll uses the RCS, pulse-width modulated inside each 10 ms cycle:
`on = clamp(M_x / 60 N m * T, -T, T)`, and no firing if |on| < 5 ms (dead band). The dead band in
roll angle is (60 N m * 5 ms / 10 ms) / (J_roll Kp_roll): **0.50 deg full, 0.85 deg empty**.

### Linearised model and margins (CTL-02)

Single transverse axis, loop broken at the gimbal command (python/vtvl/control_model.py, which
reads only the vehicle file):

```
L(s) = kappa (Kd s + Kp) e^(-s tau) / [(tau_g s + 1)(s^2 + d s - a)]
```

| Term | Value and source |
| --- | --- |
| kappa = (T x_cm/J)_true / (T_hat x_cm_hat/J_hat) | Allocation gain error. T_hat = m f_x includes drag: kappa = T/(T - D) nose-first, T/(T + D) tail-first |
| tau = 12 ms | IMU delay 2 ms + half the 10 ms IMU integration window + half the 10 ms command hold |
| tau_g = 0.05 s | Gimbal lag (small signal; the rate limit is checked in the time domain) |
| a = +-q S C_Na (x_cp - x_cm)/J_t | Aerodynamic stiffness: destabilising nose-first (cp ahead of the CoM), stabilising tail-first. PLACEHOLDER coefficients |
| d = mdot (r_e^2 + R_e^2/4)/J_t | Jet damping (M-2) |

Neglected: lateral thrust moving the CoM, gimbal inertia ("tail-wags-dog"), aerodynamic damping,
slosh, bending, axis coupling. Margins are computed on a 200,001-point frequency grid; closed-loop
stability is confirmed by the roots of 1 + L with a [3/3] Pade delay.

Results (2026-11-22; `python scripts/control_margins.py`):

| Condition | T x_cm/J [1/s^2] | kappa | a [1/s^2] | crossover [rad/s] | PM [deg] | GM [dB] | lower GM [dB] | delay margin [ms] |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Liftoff, full tank | 8.83 | 1.000 | 0 | 5.95 | 43.9 | 22.3 | - | 129 |
| Max-q ascent (burnout of the reference hop, 3350 Pa) | 9.06 | 1.053 | +0.586 | 6.12 | 43.9 | 21.9 | 29.2 | 125 |
| Minimum throttle, full tank | 2.96 | 1.000 | 0 | 5.95 | 43.8 | 22.3 | - | 128 |
| Landing burn start, tail-first, 300 kg, 9000 Pa | 12.87 | 0.882 | -1.225 | 5.57 | 43.8 | 23.4 | - | 137 |
| Landing, minimum throttle, near-empty | 4.80 | 0.998 | -0.006 | 5.94 | 43.8 | 22.4 | - | 129 |
| Roll (RCS, average moment) | - | 1 | 0 | 3.09 | 63.0 | 33.3 | - | 357 |

All meet CTL-02 (>= 6 dB, >= 30 deg). "Lower GM" is the gain reduction that would destabilise the
aerodynamically unstable plant (Kp kappa / a). The margins barely change between conditions
because the gains are scheduled through J_hat and T_hat; what changes is the authority:
the largest angular acceleration is T x_cm sin 6 deg / J = 0.31 rad/s^2 at minimum throttle with a
full tank, so an attitude error above about 1 deg saturates the gimbal there.

### Closed-loop results (2026-11-22)

| Case | Criterion | Result |
| --- | --- | --- |
| 2 deg pitch step, ideal sensor (`attitude_step_ideal`) vs the independent Python discrete-time loop (100 Hz, ZOH, gimbal lag and rate limit) | peak within 0.01 deg, time of peak within 0.03 s, 90 % rise time within 0.02 s | C++ 2.104 deg at 1.030 s, t90 0.680 s; Python 2.102 deg at 1.032 s, t90 0.680 s. Pass |
| Same run | settled within 0.03 deg of 2 deg (8-10 s), back within 0.1 deg (12-19 s), no rejected commands | Pass. Residual 0.04 deg: the PD has no integral, and the aero moment at the 1.9 deg angle of attack left by the step needs a small trim |
| 2 deg pitch step on realistic sensors (`attitude_step_realistic`) | within 0.3 deg of the reference (navigation tilt error ~0.1 deg plus the trim), no rejected commands | Pass |
| 5 deg roll step with the RCS | within dead band + 0.9 deg (3 sigma heading) on the step and after it; gas used < 1 kg | Pass; 0.58 kg for both steps |

**Not covered yet:** pitch and yaw control without thrust. After engine cutoff the vehicle has
no pitch/yaw authority (the RCS acts in roll only), so the aerodynamic moment tilts it during the
unpowered descent (6-8 deg at ground contact in these runs). Phase 7's landing burn restores
authority; whether that is soon enough is a Phase 7 question.

Mutations (each must fail a test): allocation sign flipped (3 tests fail, including the closed
loop); per-axis clipping instead of direction-preserving scaling; no throttle gate on the thrust
estimate; truth fields used in realistic mode; rate limit removed. **All five detected.**

**Run time:** with telemetry written, `attitude_step_realistic` runs at 1.1e5 ticks/s (110x
real time), `hop_realistic_sensors` at 1.4e5 ticks/s, the ideal closed loop at 4.7e5 ticks/s.
The 19-state filter costs more than the 16-state one (matrix work grows as n^2 to n^3).

## 14. Phase 6c: hop guidance (model M-14)

Status: **Implemented, Unit-tested** (GCC 13.3, Clang 18, ASan/UBSan, FMA build; 2026-11-22).
*Verified* once CI passes on the Phase 6c commit. Requirements: GDN-01 (state machine with logged
guards), GDN-02 (vertical rise plus pitch program, apogee within +/- 5 %).

**Interpretation of GDN-02 (disclosed):** the target is a mission parameter (500 m in
`guided_hop.toml`); the criterion is applied to the TRUE apogee of runs flown on realistic sensors,
over a 30-run campaign, and again with the true vehicle deliberately different from the flight
software's design data.

### State machine (GDN-01)

| From | To | Guard (logged with the measured value and the threshold) |
| --- | --- | --- |
| PadHold | Ignition | t >= ignition time **and** navigation valid (otherwise held, logged once) |
| Ignition | VerticalRise | estimated vertical speed >= 0.5 m/s (liftoff) |
| Ignition | Abort | no liftoff 4 s after the ignition command (engine off, control off) |
| VerticalRise | PitchOver | estimated altitude >= 30 m |
| PitchOver | PoweredAscent | reference tilt has reached the pitch angle (5 deg) |
| VerticalRise, PitchOver, PoweredAscent | Coast (cutoff) | usable propellant <= reserve (1200 kg, checked first), or predicted apogee >= target |
| Coast | Descent | estimated vertical speed < 0 |

Transitions are returned by the flight software as text events and written to `run.json`, e.g.
`guidance PoweredAscent -> Coast: predicted apogee 500.62 m >= target 500.00 m (cutoff)`. Phases
are also in every telemetry row (`phase` column: 3 Ignition ... 8 Abort). Attitude control is
engaged from VerticalRise on (not on the pad); throttle is the mission value while the engine
phase lasts.

### Pitch program

```
phi(t) = min(pitch_angle, pitch_rate (t - t_pitch_start))          (1 deg/s to 5 deg)
q_ref  = q(a, phi) (x) q_upright,   a = (-sin psi, cos psi, 0)        (local axis; psi = azimuth)
w_ref  = phi_dot R(q_ref)^T a                                         (body axes, during the ramp)
```

The body axis then points at (sin phi cos psi, sin phi sin psi, cos phi) in the local frame.

### Apogee predictor (cutoff decision)

Point-mass integration of "cut the engine now", with the flight software's own design data
(engine, C_A table, reference area, its own USSA-1976, inverse-square gravity), never the truth:

```
dr/dt = v
dv/dt = (T(eta, p) d - 1/2 rho |v| v S C_A(Mach)) / m - g0 (r0/(r0+z))^2 e_z
dm/dt = -eta mdot_max                              (until eta <= 1e-6)
d eta/dt = clamp(-eta / tau, -slew, +slew)         (the engine's tail-off law, tau 0.15 s, 0.5/s)
```

Start: navigation r and v, d = estimated body x axis (held), m = table mass at the gauge reading,
eta = commanded throttle. RK4, 0.02 s steps during tail-off and 0.1 s afterwards; the apogee is
located by linear interpolation of v_z. The tail-off matters: from full throttle the slew limit
keeps thrust on for about 2 s after the cutoff command. The predictor runs only once
z + v_z^2/(2g) passes 70 % of the target (about 230 steps per call). Neglected: lift and normal
force, attitude motion after cutoff, wind.

### Results (2026-11-22)

| Case | Criterion | Result |
| --- | --- | --- |
| Predictor vs the simulation (true state at the open-loop cutoff, 19.0 s) | within 0.01 m | 949.4423 vs 949.4421 m (0.2 mm: the predictor uses the same models as the truth here) |
| Predictor step size (default vs 10x finer) | within 0.02 m | 0.4 mm |
| Guided hop, ideal sensor: transitions | the six expected, in order, once each | Pass; apogee 500.7 m |
| Same: pitch program on truth | 5 +/- 0.3 deg toward +x while holding; vertical rise tilt < 0.05 deg | Pass |
| No liftoff (throttle 0.4, thrust below weight) | Abort logged, cutoff commanded, vehicle never leaves the pad | Pass |
| Reserve 2300 kg | cutoff on the reserve guard, before the apogee guard | Pass |
| **GDN-02**, realistic sensors, 30 runs | true apogee within +/- 5 % of 500 m; all cutoffs on the apogee guard; no rejected command | Pass: error +0.13 to +0.34 % (mean +0.25 %, sd 0.09 %) |
| Navigation in the guided (tilting) flight, every IMU error on, 100 runs (reported, not gated) | ANEES near 19 (bounds 17.29-20.81) | 19.61; position / velocity / attitude 2.95 / 2.90 / 3.07. The unmodelled gyro errors still do not matter at 5 deg of tilt |
| Model errors in the true vehicle: C_A x0.7 / x1.3, Isp x0.97 / x1.03, C_A x1.3 with Isp x0.97 | within 5 % | Pass: +0.55, -0.08, -0.28, +0.93, -0.68 % |

The small positive bias comes from taking the cutoff on the first cycle where the prediction
reaches the target (at most one 10 ms cycle late, about 1.5 m of apogee) plus navigation and
attitude errors. The apogee is insensitive to drag errors because this hop is slow (q below 1.8 kPa on the way up);
an Isp error matters more because the tail-off impulse scales with it.

Mutations (each must fail a test): tail-off left out of the predictor (two ways); drag left out;
abort guard removed; reserve guard removed; pitch reference rate sign; pitch axis wrong. **All seven
detected.**

**Not covered yet:** after cutoff the vehicle still has no pitch/yaw authority, and it tilts to
about 14 deg by ground contact in these runs; Phase 7 (landing burn, legs, touchdown) must start
its burn early enough to recover. `[truth_dispersion]` currently covers only C_A and Isp.

## 15. Phase 7a: landing legs and ground contact (model M-15)

Status: **Implemented, Unit-tested** (GCC 13.3, Clang 18, ASan/UBSan, FMA build; 2026-11-22).
*Verified* once CI passes on the Phase 7a commit. Landing guidance is Phase 7b.

### Ground and origin (decision P7-01)

The local frame's origin is now on the pad surface: the ground is the plane z = 0, and z is height
above it. Before Phase 7a the CoM of a vehicle on the pad was at z = 0 (P2-07), which put its feet
4.4 m underground. Now a vehicle on the pad stands on its feet: the loader sets its CoM at
`x_cm - x_foot` (4.36 m with a full load), and the lowest foot is at z = 0 to 1e-12 m. All
trajectories move up by that height; altitudes, apogees and the altimeter now refer to the ground.
The Python reference (`reference_6dof.py`) applies the same rule, and its ground event is the lowest
foot reaching z = 0, so the Phase 4 validation compares like with like (17/17 still pass).
Outside the pad, `position_m` is the CoM; `foot_height_m` places the lowest foot instead (drop tests).

### Leg model

Feet on a circle of radius 2.5 m at structural station x_foot = -1.0 m, at 45, 135, 225 and 315 deg
about the body axis. Relative to the CoM, `p_i = (x_foot - x_cm, R cos th_i, R sin th_i)`.

```
foot position   r_i = r + R_LB p_i        velocity  v_i = v + R_LB (w x p_i)
compression     d_i = max(0, -r_i,z)
normal force    N_i = k d_i + c min(1, d_i / 5 mm) (-v_i,z) + 100 k max(0, d_i - stroke),   N_i >= 0
friction        F_t,i = -mu N_i u_i / sqrt(|u_i|^2 + v_eps^2)      (u_i: horizontal foot velocity)
moment          M = sum p_i x (R_LB^T F_i)
```

| Parameter | Value (PLACEHOLDER, P7-02) | Reason |
| --- | --- | --- |
| k | 100 kN/m per leg | 7 cm static compression at a 2900 kg landing mass |
| c | 12 kN s/m per leg | about 0.7 of critical damping at that mass |
| stroke | 0.35 m | vehicle file |
| damping ramp | 5 mm | the force is continuous at first contact (20 N at 1 um, 2 m/s) |
| mu, v_eps | 0.6, 0.2 m/s | regularised Coulomb friction; v_eps keeps the stiffest friction mode (yaw, feet at 2.5 m) within RK4's stability limit at 1 ms |
| bump stop | 100 k past the stroke | the leg bottoms out; reported as a failure |

The contact force is part of the force the accelerometer senses (at rest on the legs it reads
+g along the body axis, like on the pad). Leg and foot dynamics, and a sloped or soft ground, are
not modelled. The pad keeps its rigid hold until liftoff (P2-07); the legs only act after it.

### Collision geometry (Phase 8b, condition C4.1)

Ground contact uses the lowest point of the whole collision geometry, not just the feet. Besides the
feet, the structure is a chain of coaxial frusta (`[collision]` in the vehicle file, PLACEHOLDER
shapes): engine and nozzle from the nozzle exit (x = -0.8 m, radius 0.138 m) to x = 0.5 m (radius
0.2 m), and the body cylinder from x = 0.5 m to the nose (x = 10 m, radius 0.6 m). With
e = R_LB (1, 0, 0) the body axis in local axes, the lowest point of the rim at station x, radius r is

```
z_rim = r_z + (x - x_cm) e_z - r sqrt(1 - e_z^2)
```

This is linear in (x, r) along a frustum, so the lowest point of each frustum is on one of its
end rims (checked against 180 000 sampled surface points per attitude). Any structure point
reaching the ground is a crash: in flight, if the structure touches before a foot; on the legs, if
the legs compress far enough for the structure to reach the ground (event `structure_strike`).
Nozzle gimbal deflection is ignored (6 deg moves the exit 0.08 m sideways).

**Design finding:** the nozzle exit is 0.2 m above the feet, less than the 0.35 m leg stroke. A
landing that compresses a leg by more than 0.2 m now strikes the nozzle before the leg bottoms
out (a 10 m/s drop does). The normal landings compress the legs about 0.07 m.

### How a run ends (decision P7-04)

`[simulation] landing_contact = false` (the default): the first foot to reach the ground ends the run
("ground_contact"), located by bisection to 1 ns, as before. `true`: the legs take over and the run
continues until the vehicle has been at rest on all legs for 1 s (|v| < 0.05 m/s, |w| < 0.02 rad/s:
"landed"), or tilts past 45 deg ("tipped_over"), or the time limit ("not_settled"). Either way the
touchdown is recorded in `run.json`: time, descent and horizontal speed, tilt, body rate, position
(the miss distance from the pad), largest leg compression, bottoming out, outcome, and the verdict.

### Touchdown limits (LND-01, PROPOSED, decision P7-03)

| Quantity at first contact | Limit |
| --- | --- |
| Descent speed | <= 2.0 m/s |
| Horizontal speed | <= 1.0 m/s |
| Tilt | <= 5 deg |
| Body rate | <= 5 deg/s |
| Afterwards | no leg bottoms out; the vehicle settles ("landed") |

Hypothetical values for a hypothetical vehicle; they set the target for Phase 7b's guidance.

### Results (2026-11-22)

| Test | Criterion | Result |
| --- | --- | --- |
| Upright drop (`drop_test.toml`: 2820 kg, vacuum, feet 5 cm up at 1.5 m/s) vs an independent one-degree-of-freedom solution (SciPy DOP853, split at every change of the force law) | z within 1e-5 m, v_z within 3e-4 m/s | 5.1e-6 m, 1.3e-4 m/s |
| Same, step halved | error falls (discretisation, not a model mismatch) | 5.1e-6 -> 1.3e-6 m. RK4 drops to about 2nd order at the kinks of the force law (first contact, end of the ramp, unloading) |
| Same: touchdown speed | sqrt(1.5^2 + 2 g 0.05) within 1e-5 m/s | Pass (1.80 m/s); landed and within limits; peak 2.1 g, peak leg load 87 kN in total |
| Same: rest | compression m g / (4 k) within 0.1 mm; no rotation or sideways motion (1e-12) | Pass |
| Single foot in contact | force and moment p x F by hand | Pass (1e-9) |
| Friction | opposite the sliding direction; below and within 3 % of mu N at 1.1 m/s; zero at rest | Pass |
| 0.8 m/s sideways at touchdown | stops; slides less than v^2/(2 mu g) because impact loads exceed the weight | 1.9 cm, tilt 0.07 deg |
| 4 deg tilt, 0.5 m/s drift | lands within limits | Pass |
| 20 deg tilt, 3 m/s toward it | tips over | Pass |
| 10 m/s drop; and a 1.8 m/s drop with a 5 cm stroke | bottoms out; outside limits | Pass (the second isolates the bottoming check) |
| Earlier phases | all earlier tests still pass with the new origin | 112/112 C++, 94/94 Python |

Mutations: friction sign; contact moment left out of the dynamics; damping ramp removed; the foot
allowed to pull on the ground; bottoming ignored in the verdict. **All five detected** (the second
by the Python tilted-touchdown tests). Run time is unchanged (the foot geometry is only evaluated
within reach of the ground).

## 16. Phase 7b: landing guidance (model M-16)

Status: **Implemented, Unit-tested** (GCC 13.3, Clang 18, ASan/UBSan, FMA build; 2026-11-22).
*Verified* once CI passes on the Phase 7b commit.

### Mission and phases

`guided_landing.toml`: the Phase 6c ascent (vertical rise, 5 deg pitch toward +x, cutoff on a
predicted 500 m apogee) with 1600 kg of propellant, then back to the pad. New guidance phases,
each entered on a logged guard (GDN-01):

| From | To | Guard |
| --- | --- | --- |
| Descent | LandingBurn | predicted required deceleration >= design deceleration (ignition) |
| LandingBurn | TerminalDescent | estimated foot height <= 3 m |
| LandingBurn, TerminalDescent | Landed | leg touchdown switches closed (cutoff) |

Leg touchdown switches (new sensor, both sensor modes): close and latch when any leg is
compressed 1 cm; the flight software sees them 10 ms later. With the contact model on, a vehicle
on the pad stands on its legs compressed by its weight (P7-05); it is airborne when no leg
touches, and only then can a touchdown be detected.

### Guidance law

```
h    = z - (x_cm - x_foot)                              estimated foot height (table x_cm)
a_d  = (eta_d mdot_max c - p0 A_e) / m - g               design deceleration, eta_d = 0.75
v_ref(h) = -sqrt(v_f^2 + 2 a_d (h - h_f))                h_f = 3 m, v_f = 0.8 m/s
Ignition: free-fall the estimate over t_L = 0.5 s delay + eta_d / slew (2.0 s in all), then
          ignite when (v'^2 - v_f^2) / (2 (h' - h_f)) >= a_d
Vertical: a_z = taper a_d clamp(v_z / v_ref, 0, 2) + K_v (v_ref - v_z) + K_i int(v_ref - v_z)
          K_v = 1.5 /s, K_i = 0.4 /s^2 (limit 3 m/s^2; frozen while the throttle saturates and
          during the start lead time); taper = clamp((h - h_f) / s_t, 0, 1), s_t = the distance
          the throttle needs to come down to hover at its slew rate
Terminal: a_z = K_v (-v_f - v_z) + integral
Horizontal: a_h = -K_p (r - r_site) - K_d v,  K_p = 0.25 /s^2, K_d = 1.0 /s
          |a_h| <= (a_z + g) tan(15 deg)  (3 deg in the terminal phase)
          the commanded tilt changes at most 15 deg/s, starting from upright at ignition
Thrust:   f = (a_h, a_z + g); throttle = (m |f| + p A_e) / (mdot_max c), clamped to [0.4, 1];
          reference attitude: body x along f, the smallest rotation from upright (no roll)
```

The horizontal loop's bandwidth (0.5 rad/s) is an order of magnitude below the attitude loop's
(about 6 rad/s), so the attitude loop can be treated as a fast actuator. A zero-effort-miss /
zero-effort-velocity law was tried first and dropped: with the 15 deg tilt limit it was saturated
for almost all of the burn and its gains grow without bound as the time to go shrinks (P7-06).

### Controller change for large errors (P7-07)

The engine relights with the vehicle tilted up to about 10 deg, and the guidance then commands
15 deg reversals. With the gimbal saturated, the linear PD of Phase 6b overshot into a growing
oscillation (tilt to 110 deg in the first trial). The control law is now written as a rate
loop, alpha = Kd (w_c + w_ref - w), w_c = -(Kp/Kd) theta_e, and |w_c| is limited (direction
kept) to sqrt(2 beta alpha_max |theta_e|), the rate the available angular acceleration can still
stop: alpha_max = T_hat x_cm sin(6 deg) / J_t (pitch/yaw), M_rcs / J_roll (roll), beta = 0.25.
For small errors nothing changes: the Phase 6b step test still matches the Python model and the
CTL-02 margins still apply.

### Results (2026-11-22)

| Case | Criterion | Result |
| --- | --- | --- |
| Ideal sensor (`guided_landing_ideal`) | the eight transitions in order; landed within limits; miss < 2 m; feet touch, then switches, then cutoff in the next cycle | Pass: 0.71 m/s down, 0.37 m/s across, tilt 0.9 deg, rate 1.1 deg/s, miss 1.06 m |
| Realistic sensors, 30-run campaign (50 run during development) | all land within limits, no bottoming, no rejected command, miss < 3 m, reserve untouched | 30/30 (and 50/50). Maxima: descent 0.73 m/s (limit 2), horizontal 0.48 m/s (1), tilt 1.3 deg (5), rate 2.4 deg/s (5), miss 1.7 m; leg compression 7.5 cm of 35; 1072 kg of usable propellant left |
| True drag x0.7 and x1.3; Isp x0.90 and x1.10; drag x1.3 with Isp x0.90 | landed within limits, miss < 3 m | Pass (worst: Isp x0.90, horizontal 0.79 m/s, tilt 3.0 deg) |
| Beyond the tested range | reported, not gated | Isp x0.85: lands, but at 1.64 m/s sideways (outside limits) |
| Pad stand | stands on its legs at static compression; without enough thrust it never lifts off | Pass |
| Ignition guard | switches within +/- 1 m of the height given by the formula | Pass |
| Reference | body x along the commanded thrust (1e-12); tilt within limit; changes at most 15 deg/s; leans toward the site | Pass |
| Large-error limit | alpha = Kd sqrt(2 beta alpha_max e) from rest at 40 deg; unchanged at 0.5 deg | Pass |
| Earlier phases | all earlier tests | 119/119 C++, 101/101 Python (with --runslow) |

Mutations (each must fail a test): start lead time ignored; vertical integral removed (caught by
the Isp x0.90 cases); divert sign; tilt slew removed; large-error rate limit removed; gimbal
authority during tail-off removed; leg switches ignored. **All seven detected.** Run time:
1.1e5 ticks/s for the realistic landing (43 s of flight in 0.4 s).

**Updated in Phase 8a** (section 17): the cross-flow drag term changed the aerodynamics, so the
landing was re-tuned (design throttle 0.70, terminal height 5 m, terminal-phase horizontal loop at
half bandwidth). Current 30-run results: all within limits; maxima descent 0.79 m/s, horizontal
0.17 m/s, tilt 0.41 deg, rate 0.31 deg/s, miss 1.14 m; 1022 kg of usable propellant left. The
numbers in the table above are the Phase 7b ones.

**Not covered yet (Phase 8 candidates):** wind and gusts (added in Phase 8a); a failed leg switch
(guidance has no backup touchdown detection); engine-out or ignition failure on the landing
burn; a landing site other than flat ground at z = 0; fuel-optimal guidance (D8: convex
guidance is a later phase).

## 17. Phase 8a: wind, cross-flow drag, and keeping the engine lit (model M-17)

Status: **Implemented, Unit-tested** (GCC 13.3, Clang 18, ASan/UBSan, FMA build; 2026-11-22).
*Verified* once CI passes on the Phase 8a commit.

### Wind model (M-17)

```
mean:        W(z) = W_ref (max(z, z_min) / z_ref)^alpha,   toward azimuth psi,  w_mean = W (cos psi, sin psi, 0)
turbulence:  three first-order Gauss-Markov processes, x_{k+1} = phi x_k + sigma sqrt(1 - phi^2) n_k,
             phi = exp(-h / tau), stationary start; sigma_h (x, y), sigma_v (z)
gust:        w_g = A/2 (1 - cos(2 pi (t - t0) / T)) for t0 <= t <= t0 + T, toward azimuth psi_g
aero:        forces from the air-relative velocity v - (w_mean(z) + turbulence + gust)
```

The power law with alpha about 1/7 is the usual form for open, neutral conditions; every value
is a scenario parameter. The turbulence is temporal, not the spatial Dryden or von Karman spectra:
those assume the vehicle flies through frozen turbulence much faster than the gusts, which a
hovering lander does not (P8-01). It has its own random stream (id 100), so a seed reproduces
it. Turbulence and gust are held over each 1 ms tick (**defect fixed in Phase 8b:** the 8a code
advanced the turbulence only in the flameout branch of the event loop, so in every 8a flight it
stayed at its first random value; the 8a wind results were with a constant random offset, not
turbulence); the mean profile is evaluated at every RK4
stage. The wind at the CoM is logged (`wind_x_m_s` and so on). The flight software is not told
about the wind.

### Cross-flow drag (M-6 extended)

```
F_B = -1/2 rho V S [C_A u, C_Na v, C_Na w] - 1/2 rho C_dc A_p V_c (0, v, w),   V_c = |(v, w)|,  A_p = 2 R L = 12 m^2
```

C_dc = 0.8 (PLACEHOLDER: about 1.2 for a cylinder side-on, times about 0.65 for its finite
length). Without this term a 5 m/s breeze on the upright vehicle pushed with 34 N; with it,
about 200 N. The Python reference (`reference_6dof.py`) has the same term; the Phase 4
validation still passes. Its integrator tolerance was tightened (atol 1e-10 -> 1e-12,
max_step 0.05 -> 0.01 s) after it turned out to be limiting the comparison. The tumbling
case's body-rate tolerance is now 2e-7 rad/s (was 5e-8): the difference falls 4x when the tick
is halved, so it is RK4 error.

### Nose-first impact

A tumbling vehicle can reach the ground nose first. In Phase 8a the ground check used the lowest of
the feet and the nose tip; Phase 8b replaces that with the full collision geometry (section 15).
With the contact model on, any structure contact ends the run as "crashed".

### Why the engine must stay lit in wind (P8-02)

The first flight in a 6 m/s wind tipped over 74 m from the pad. After engine cutoff the vehicle
has no pitch or yaw control. Near apogee the air-relative velocity is mostly the crosswind, and
the aerodynamic moment turned the vehicle over (tilt 115 deg, then 170 deg). New mission option
`keep_engine_lit`:

- at "cutoff" the throttle goes to its minimum (0.4) instead of zero, and stays there until
  touchdown;
- the apogee predictor uses that thrust (vertical, minimum throttle) after the cutoff;
- guidance keeps steering toward the site through the climb and the fall. It holds the
  **vertical** thrust at its minimum-throttle value and tilts by raising the throttle (by
  1/cos(tilt) at most), so the predictor stays right. Phase 8b: the 1/cos uses the
  ESTIMATED tilt of the body axis, not the commanded one (P8-05, proposed). Sizing on the command
  left the vertical thrust up to 2.2 % short for a few seconds after the cutoff, while the
  vehicle turned to the new reference; While climbing it uses a gentle loop
  (half bandwidth, 8 deg): the full loop overshot at minimum thrust (tilt 22 deg, apogee 6 %
  low);
- the landing-burn lead time is only the throttle-up from 0.4 (0.6 s), and the minimum thrust
  is counted during it.

The cost is propellant: about 600 kg used instead of 477 kg for the same hop (Phase 8b check,
section 18: 122.9 kg more on average, still air, three seeds).

### Landing re-tuning (P8-03)

With cross-flow drag the Phase 7b tuning lost margin (2 of 30 outside limits). Two changes fixed
it. The landing burn now starts at design throttle 0.70 (was 0.75) and the terminal phase at 5 m
(was 3 m). The horizontal loop runs at half bandwidth in the terminal phase (K_p/4, K_d/2): near
hover thrust with navigation in the loop, the full gains drove a growing 4 rad/s attitude
oscillation (touchdown rate 5.0 deg/s with a 10 % strong engine). An integral term on the
horizontal position was tried, to remove the steady wind offset; it made the 9 m/s case worse
(0/20) and was removed.

### Results (2026-11-22)

| Test | Criterion | Result |
| --- | --- | --- |
| Profile, gust, turbulence (unit) | power law and direction; 1 - cos shape; sigma and exp(-1) correlation at lag tau over 20 000 s | Pass (sigma within 3 %, correlation within 0.03) |
| Cross-flow (unit) | side-on force = q (S C_Na + C_dc A_p); under 5 % of the linear force at 0.6 deg | Pass |
| Air-relative aerodynamics (unit) | pushed downwind at rest; no force when drifting with the wind | Pass |
| Logged wind (Python, independent) | mean profile to 1e-9 m/s; gust shape to 0.01 m/s | Pass |
| Engine kept lit, still air, ideal sensor | apogee within 2 % of 500 m; no shutdown before the leg switches; landed within limits | Pass |
| Nose-first drop | "crashed" | Pass |
| **Landing in wind**, 20 realistic runs (6 m/s at 10 m toward +y, sigma 1.0 / 0.5 m/s, tau 2 s, 3 m/s gust across) | all within limits; miss < 5 m; apogee within 5 % | 20/20; maxima horizontal 0.25 m/s, tilt 1.3 deg, rate 0.19 deg/s, miss 2.5 m; apogee 497-502 m |
| Wind envelope, 20 runs each (turbulence 0.15 W + 0.1, gust W/2) | reported; >= 18/20 gated at 9 m/s | 0 m/s 20/20 (miss 0.7 m); 6 m/s 20/20 (2.6 m); 9 m/s 19/20 (miss up to 15 m); 12 m/s 1/20 |
| Still air, engine shut down (`guided_landing`), 30 runs | as Phase 7b | 30/30; see the update note in section 16 |
| Earlier phases | everything | 127/127 C++, 104/104 Python (--runslow) |

**Demonstrated wind limit (8a numbers, superseded by section 18):** 6 m/s mean at 10 m with
moderate turbulence and a gust half the mean wind: every flight lands within the touchdown limits.
At 9 m/s the landing held on 95 % of flights, but misses grew to 15 m. At 12 m/s it failed. These
runs had the frozen-turbulence defect.

Mutations: aerodynamics from the ground velocity; cross-flow sign; Gauss-Markov decay factor;
gust shape; apogee predictor ignoring the lit engine. **All five detected.**

**Not covered:** wind-aware guidance (the flight software could estimate the wind from the
accelerometer and lean into it); stronger winds; the effect of wind on the plume and legs at
touchdown; a placeholder C_dc.

## 18. Phase 8b: conditions of acceptance of P8-01 to P8-04

Status: **Implemented, Unit-tested** (GCC 13.3, Clang 18, ASan/UBSan, FMA build; 2026-11-22).
*Verified* once CI passes on the Phase 8b commit. The conditions are in `docs/DECISIONS.md`.

Two acceptance criteria are kept apart (condition G2):

- **Software tests** show that the code computes what the model in this document says, that it
  is reproducible, and that the guidance does what it is meant to on the model.
- **Physical-model validation** would show that the model matches a real vehicle and real air.
  It has **not** been done and cannot be with this project's data: the vehicle is hypothetical
  and its aerodynamic, engine, leg and geometry values are placeholders. Passing the software
  tests says nothing about it.

### Changes in Phase 8b

| Change | Why |
| --- | --- |
| Turbulence advanced once per tick | Defect: it was advanced only after a flameout (section 17) |
| Collision geometry: feet + engine/nozzle and body frusta; structure contact = crash, also on the legs | C4.1 (section 15) |
| `[truth_dispersion] crossflow_scale` (truth only) | C1.3 sensitivity runs |
| Lit-coast throttle sized on the estimated tilt (P8-05, proposed) | C2.6 found the vertical thrust 2.2 % short after cutoff |
| `python/vtvl/flight_budget.py` | C2.2-C2.7: engine and propellant checks from telemetry |

### Acceptance 1: software tests (results)

| Test | Criterion | Result |
| --- | --- | --- |
| Collision geometry (C++) | closed form = sampled surface to 1e-5 m (6 attitudes x 2 azimuths); reach bounds every point | Pass |
| Nose-low impact (C++) | crash at the instant the nose RIM reaches the ground (the axis tip is 0.52 m up) | Pass |
| Nozzle strike on the legs (C++, Python) | 10 m/s drop: "crashed", event `structure_strike`, feet compressed 0.2 m (to 1e-6) | Pass |
| keep_engine_lit default (C++) | off in the config default and in every scenario but `guided_landing_wind` | Pass |
| Reproducibility (C++) | same seed: bit-identical flight and events in wind; another seed: another flight | Pass |
| Turbulence stream and gust (C++, Python) | same seed same sequence; ideal and realistic sensors see the same turbulence; gust a function of time only | Pass |
| Turbulence stepping (Python) | 1 ms increments sigma sqrt(1 - e^-0.001) = 0.0316 m/s, within 3 % | Pass |
| `crossflow_scale` (C++) | scales C_dc only; A_p = 12 m^2; axial drag unchanged | Pass |
| Propellant bookkeeping (Python, C2.3) | integral of (T + p A_e)/(Isp g0) = logged mass change within 1.5 kg | Pass (0.5 kg lit, 1.1 kg shutdown) |
| Throttle floor (C2.2) | throttle_actual >= 0.4 from liftoff to the leg switches, engine lit | Pass (minimum 0.4000) |
| Vertical thrust in the lit coast (C2.6) | T e_z / T_min(p) within 1 % once the throttle has settled | Pass (0.9926 to 1.0088) |
| Landing reserve (C2.4) | usable propellant at touchdown >= the 900 kg reserve, still air, engine lit | Pass (904.6 to 906.9 kg) |
| Extra propellant (C2.7) | lit minus shutdown, same seeds, still air | 122.9 kg (8a reported 125 kg) |
| Mutations | turbulence on flameout only; strike check off; rim radius ignored; throttle on the reference tilt; crossflow_scale ignored; geometry not parsed | **All six detected** |

Campaigns (realistic sensors, 20 runs each unless noted; after the turbulence fix):

| Case | Within limits | Miss max | Other maxima | Apogee |
| --- | --- | --- | --- | --- |
| Still air, engine shut down (`guided_landing`), 30 runs | 30/30 | 1.14 m | horizontal 0.17 m/s, tilt 0.41 deg | 501.9-503.2 m |
| Still air, engine lit (wind 0, sigma 0.1 m/s) | 20/20 | 0.65 m | horizontal 0.09 m/s | 492.0-498.7 m |
| 6 m/s (`guided_landing_wind`) | 20/20 | 2.11 m | horizontal 0.24 m/s, tilt 1.3 deg | 495.0-501.7 m |
| 9 m/s, sigma 1.45, gust 4.5 | 20/20 | 4.35 m | horizontal 0.49 m/s, tilt 2.8 deg | 495.9-501.8 m |
| 12 m/s, sigma 2.0, gust 6 | 0/20 (all tipped over) | 105 m | | 498.0-503.8 m |

C_dc sensitivity (C1.3), `crossflow_scale` on the truth only:

| C_dc scale | 6 m/s | 9 m/s |
| --- | --- | --- |
| 0.5 (C_dc 0.4) | 20/20, miss 1.5 m | 20/20, miss 2.6 m |
| 1.0 (0.8) | 20/20, miss 2.1 m | 20/20, miss 4.4 m |
| 1.5 (1.2) | 20/20, miss 2.8 m | 13/20 (2 tipped over), miss up to 21 m |
| 2.0 (1.6) | 20/20, miss 3.9 m | 0/20 (16 tipped over) |

The wind force scales with C_dc W^2, so these tables measure one quantity: the landing holds up to
about C_dc W^2 = 65 (m/s)^2 and fails beyond about 100. **The 6 m/s result does not depend on the
placeholder within a factor of 2; the 9 m/s result does,** and should not be quoted as a capability
of the design without a sourced C_dc.

### Acceptance 2: physical-model validation (status)

| Model element | Status | What would validate it |
| --- | --- | --- |
| Wind profile, turbulence, gust (M-17) | Not validated. Standard forms; parameters are scenario inputs | Site wind data for the intended pad |
| Cross-flow drag C_dc = 0.8 on A_p = 12 m^2 | **Not validated (placeholder, C1.1)**. Sensitivity above | Wind-tunnel or CFD data for the vehicle shape, or published data for finite cylinders at the right Reynolds number |
| Axial and normal aerodynamics (M-6) | Not validated (placeholders since Phase 3/4) | As above |
| Engine at minimum throttle: Isp, mass flow, stability, response | Not validated: one Isp at all throttles; no combustion-stability model | Engine test data at 40 % throttle |
| Engine thermal limits (C2.5) | **Not modelled and not validatable here.** Proxies reported: burn time 51.5-51.7 s per lit hop (32.2 s shutdown), of which 27.3-27.6 s at minimum throttle | An engine thermal model or a qualified duty cycle |
| Legs and ground (M-15) | Not validated (placeholders) | Drop tests of the real legs |
| Collision geometry | Placeholder shapes (C4.1 implemented in the software only) | The vehicle's drawings |

### Outstanding

- C2.5 thermal limits: no engine thermal model; the proxies above are the only evidence.
- The nozzle clearance (0.2 m) is less than the leg stroke (0.35 m): a design question for the
  hypothetical vehicle (section 15).
- P8-05 (throttle on the estimated tilt) needs the user's review.
- The lit-engine apogee is 0.3-1.6 % below the 500 m target in still air (the shutdown profile
  is 0.4-0.6 % above). Within GDN-02's 5 %, not explained in detail.

## 19. Phase 8c: fault injection, detection and response (model M-18)

Status: **Implemented, Unit-tested** (GCC 13.3, Clang 18, ASan/UBSan, FMA build; 2026-11-22).
*Verified* once CI passes on the Phase 8c commit. Directive section 15. Decisions P8-07 to P8-11
(proposed).

As in section 18, these are **software** results: they show that the faults are injected as
specified, that the flight software detects, classifies and responds to them, and what happens to
the mission **on this model**. They do not show how a real vehicle would fare: the fault sizes,
thresholds and vehicle data are placeholders.

### Injection (world side, `sim/faults.hpp`)

One fault per scenario, from an optional `[fault]` table (type, start, duration, and the type's
parameters). Everything except one type is injected outside the flight computer, on what it receives
or on the hardware it commands:

| Directive item | Fault type | Injected as |
| --- | --- | --- |
| Sensor faults, dropout | `sensor_dropout` | the sensor's samples are not delivered |
| Sensor bias growth | `sensor_bias` | GNSS position offset, barometer offset + ramp, altimeter offset, accelerometer or gyro bias step |
| Numerical failures | `sensor_nan` | NaN in a sensor's samples |
| Engine underperformance | `engine_underperformance` | thrust per unit of propellant x k (effective exhaust velocity) |
| Actuator malfunction | `gimbal_stuck`, `gimbal_slow` | one gimbal axis frozen, or its rate limit x k |
| Delayed commands | `command_delay` | validated commands reach the actuators d seconds late |
| Communication failure | `packet_loss` | the flight computer receives no packets and does not run; actuators hold the last command |
| Software state errors | `leg_switch_spurious` | the leg touchdown switches read closed in flight |
| Estimator divergence | `nav_corruption` | **test hook inside the flight software**: the estimate is moved by dr, dv once |

A new sensor crosses the boundary: the gimbal actuators' position readback (assumed exact). The
flight software never reads the fault configuration (except the flagged test hook).

### Detection and classification (flight software, `fsw/fault_monitor.hpp`)

| Check | Criterion | Class |
| --- | --- | --- |
| Numerical | a sample with a non-finite value; it is replaced by the last good one, marked not fresh | `numerical` |
| Freshness | no fresh sample for 3 sample periods + 1 FSW period | `dropout` |
| Data gap | on return, an IMU sample gap the flight computer could not see while it happened | `data_gap` |
| Innovations | a sensor rejected by the 99.9 % innovation gate N times in a row (GNSS 3, barometer 5, altimeter 5) while another sensor has accepted since the streak began; GNSS only if its velocity part passed the 3-dof gate through the whole streak | `sensor_inconsistent` |
| | GNSS and barometer both rejected N times, or GNSS velocity rejected | `estimator_divergence` |
| Engine | thrust estimate T^ = m f_x + 1/2 rho V S C_A u (drag removed as modelled) over the expected thrust of the engine replica (ignition delay, slew, lag), 0.5 s low-pass, below 0.92 for 0.5 s, airborne and 1 s after ignition | `engine_underperformance` |
| Gimbal | readback differs from the actuator replica (rate limit, lag) by more than 0.5 deg for 0.2 s | `actuator_stuck` (readback not moving) or `actuator_degraded` |
| Leg switches | closed with the estimated feet more than 1 m above the ground | `leg_switch_implausible` |

The engine replica in the monitor is

```
eta_k+1 = eta_k + clamp((u_k - eta_k) / tau, -s, +s) dt        (u = 0 until the ignition delay has passed)
T_exp   = eta mdot_max Isp g0 - p(z) A_e
```

### Responses

| Class | Response |
| --- | --- |
| `numerical` | the bad sample is discarded (replaced by the last good one) |
| `dropout` (aiding sensor) | none needed: navigation continues on the others |
| `dropout` (IMU), `data_gap` | navigation holds its estimate; when samples return, the gap is propagated with the last sample's specific force and rate |
| `sensor_inconsistent` | the sensor is isolated for the rest of the flight |
| `estimator_divergence` | position and velocity reset to the latest GNSS fix (its sigmas), all correlations dropped, attitude and IMU-bias uncertainty re-opened to their pad values (at most 3 resets) |
| `engine_underperformance` | guidance's engine model x k (k = the filtered thrust ratio, kept updated), and the landing re-planned: design throttle eta_d / k (at most 0.9) |
| `actuator_*` | **none available** (one gimbal actuator per axis) |
| `leg_switch_implausible` | switches ignored; touchdown taken from the arrested descent (estimated feet < 0.5 m, \|v_z\| < 0.25 m/s for 0.1 s) |

The executive also catches an exception thrown by the flight software (a crashed flight computer:
event `flight_software_failed`, nothing runs afterwards, the actuators hold the last command), so a
fault test without the monitor ends in a recorded outcome rather than aborting the simulation.

### Record (`run.json` "fault", `runs.csv`)

Injection time and end, whether and when it was detected, the latency, the classification, the
responses, false alarms (detections before the fault, or in a run without one), and the outcome.

### Guidance fixes found by the campaign (P8-11)

- With a 20 % weak engine the design deceleration a_d of the landing profile went to about zero,
  then negative; v_ref = -sqrt(v_f^2 + 2 a_d (h - h_f)) became NaN, and std::max(0.1 g, NaN)
  silently returned 0.1 g: guidance commanded an 85 deg tilt. a_d is now floored at 0.2 m/s^2 (the
  re-planning response keeps it from getting there).
- **Phase 7b bug:** the tilt slew limit works on the previous horizontal command; when the vertical
  thrust command drops suddenly, that command can exceed the tilt limit. The limit is now re-applied
  after the slew.

### Results (realistic sensors, still air, `guided_landing.toml`, 10 seeds per case)

`python -m vtvl.fault_campaign <vtvl_sim> 10`. "Within limits" = landed within the touchdown limits.

| Fault | Detected (latency) | Classification | Response | Within limits, monitor on | off |
| --- | --- | --- | --- | --- | --- |
| GNSS dropout 10 s (landing burn) | 10/10 (0.52 s) | dropout | none needed | 10/10 | 10/10 |
| GNSS dropout, permanent | 10/10 (0.52 s) | dropout | none needed | 10/10 | 10/10 |
| Barometer dropout, permanent | 10/10 (0.14 s) | dropout | none needed | 10/10 | 10/10 |
| Altimeter dropout, permanent | 10/10 (0.13 s) | dropout | none needed | 10/10 | 10/10 |
| IMU dropout 0.5 s | 10/10 (0.04 s) | dropout | hold, bridge the gap | **10/10** | 0/10 |
| IMU dropout, permanent | 10/10 (0.04 s) | dropout | none (single IMU) | 0/10 (crashed) | 0/10 |
| GNSS bias 20 m horizontal | 10/10 (0.50 s) | sensor_inconsistent | GNSS isolated | 10/10 | 10/10 |
| GNSS bias 15 m vertical | 10/10 (0.50-1.90 s) | sensor_inconsistent | GNSS isolated | 10/10 | 10/10 |
| Barometer bias ramp 50 Pa/s | 10/10 (0.52-0.72 s) | sensor_inconsistent | barometer isolated | 10/10 | 10/10 |
| Altimeter bias +3 m | 10/10 (0.21-0.31 s) | sensor_inconsistent | altimeter isolated | 10/10 | 10/10 |
| Accelerometer bias step 0.2 m/s^2 | 10/10 (1.3-2.7 s) | estimator_divergence | reset to GNSS | **10/10** | 0/10 |
| Gyro bias step 0.1 deg/s | 10/10 (8.1-12.5 s) | estimator_divergence | reset to GNSS | **10/10** | 0/10 |
| IMU NaN 0.2 s | 10/10 (0.00 s) | numerical | discard, bridge | **10/10** | 0/10 (flight software exception) |
| Barometer NaN, permanent | 10/10 (0.02 s) | numerical | discard | 10/10 | 10/10 |
| Propellant gauge NaN, permanent | 10/10 (0.00 s) | numerical | discard | **10/10** | 0/10 |
| Engine 80 % from launch | 10/10 (4.8 s) | engine_underperformance | rescale, re-plan | 0/10 (lands; 1.2-1.3 m/s sideways > 1.0) | 0/10 (tipped over) |
| Engine 80 % from the landing burn | 10/10 (0.70 s) | engine_underperformance | rescale, re-plan | 10/10 | 10/10 |
| Engine 90 % from launch | 10/10 (4.6 s) | engine_underperformance | rescale, re-plan | 10/10 | 10/10 |
| Gimbal pitch stuck (landing burn) | 10/10 (0.25-1.5 s) | actuator_stuck | none available | 0/10 | 0/10 |
| Gimbal pitch at 25 % rate | 10/10 (17 s) | actuator_degraded | none available | 0/10 | 0/10 |
| Commands 50 ms late | 10/10 (22 s) | actuator_degraded (latency, misnamed) | none available | 10/10 | 10/10 |
| Commands 200 ms late | 10/10 (4.4-5.7 s) | actuator_degraded (latency, misnamed) | none available | 0/10 | 0/10 |
| Sensor packets lost 0.2 s | 10/10 (0.20 s) | data_gap | bridge the gap | **10/10** | 7/10 |
| Sensor packets lost 1 s | 10/10 (1.00 s) | data_gap | bridge the gap | **10/10** | 0/10 |
| Leg switch closes in flight | 10/10 (0.00 s) | leg_switch_implausible | ignore, arrested descent | **10/10** | 0/10 |
| Navigation corrupted 10 m (test hook) | 10/10 (0.50 s) | estimator_divergence | reset to GNSS | **10/10** | 0/10 |

**False alarms:** none in the campaign (no detection before a fault), and none in 110 fault-free
flights: 30 still air, 20 at 6 m/s and 20 at 9 m/s wind (section 18), 40 with the true engine 5 %
weak or strong and 30 % more drag. With the true engine 10 % weak (a real underperformance) the
monitor fires in every flight (ratio about 0.89 < 0.92) and all 20 still land within limits.

**What the monitor does and does not do:**
- The responses save every flight in 8 cases that are lost in every flight without them, and 3 of
  10 in a ninth (packets lost 0.2 s); bold in the table.
- Faults it detects but **cannot tolerate** on this vehicle: loss of the only IMU, a stuck or slow
  gimbal (one actuator per axis), commands 200 ms late, and a 20 % weak engine from launch (it
  lands, but the longer ascent carries it farther and the return is not finished at touchdown).
- Command latency is detected only through the gimbal check and named "actuator_degraded": the
  monitor cannot tell a slow actuator from late commands.
- Horizontal estimator divergence with GNSS velocity still consistent looks like a GNSS position
  fault: GNSS is the only absolute horizontal sensor, so the monitor cannot tell them apart (it
  isolates GNSS).
- A leg switch failing closed in the last metre is indistinguishable from touchdown.

Tests: 14 C++ (`test_phase8c_faults.cpp`: each check and response, parsing, the fault record, end to
end), 4 Python (`test_faults.py`: the campaign above at 3 seeds with the expected class and outcome
per case; responses vs no responses; no false alarm in 30 flights). Mutations: twelve (bad samples
kept; dropout threshold; GNSS velocity not checked; agreement by recency; landing not re-planned;
tilt not re-capped; gaps not bridged; leg switch obeyed; reset keeps bias covariance; engine
threshold; stuck called degraded; false alarms not counted). **All twelve detected.**

## 20. Phase 8d: trajectory optimisation and MPC (research; model M-19)

Status: **research and evaluation complete**, recommendations P8-12 to P8-14 proposed. No change to
the flight software. Full note: `docs/research/TRAJECTORY_OPTIMIZATION_AND_MPC.md`.

**M-19 (offline tool, `python/vtvl/pdg.py`):** 3-DoF minimum-propellant landing by lossless
convexification (Açıkmeşe and Ploen 2007): z = ln m, u = T/m, slack sigma >= |u|, thrust bounds
linearised about a reference mass, 15 deg pointing limit, thrust-rate limit from the throttle slew,
first interval within that limit of the current thrust, hard or soft (minimum-landing-error)
terminal condition; zero-order-hold transcription; solved as an LP (HiGHS) with the thrust cone
approximated by facets (thrust excess <= 0.07 %); final time by golden-section search. Verified
against the one-switch (minimum then maximum thrust) 1-D optimum to 0.1 %, by flying its plans open
loop (0.05 m, 0.05 m/s), and by 7 mutations.

**Results:** from the same apogee state the current guidance uses 290.8 kg; the optimum 176.8 kg
(-39 %); with the same 5 m terminal descent 248.3 kg (-15 %); with feedback margins 271.6 kg (-7 %).
A shrinking-horizon MPC built on it gives -2.8 % (Linux) to +4 % (Windows) propellant in closed loop
(3-DoF; the spread comes from the LP solver's numerics) and fails with an unknown 10-20 % thrust loss
that the current law tolerates. A lower or faster terminal phase (3 m at 0.8 or 1.2 m/s)
saves 28-42 kg (10-15 %) in the C++ 6-DoF simulation with every flight within limits.


## 21. Phase 9a: messages across the flight-computer boundary, and link checks (model M-20)

Phase 9 moves the flight software into its own process (software in the loop, SIL). Phase 9a
prepares that move inside the existing program: everything that crosses the boundary is now a
numbered message in a fixed byte format, and the flight software checks the link (requirement
FM-07, decision record of 2026-11-22). Decisions P9-01 to P9-05.

### Message format (`src/interfaces/wire.hpp`)

One frame per message: magic `VTVL`, format version (1), type (1 sensor packet, 2 actuator
command), payload length n, the payload, and a CRC-32 (IEEE 802.3 polynomial, as zlib) over
everything before it. Integers are little-endian whatever the host; a double travels as its
IEEE-754 bit pattern, so -0.0, NaN payloads and infinities arrive bit for bit. Fields are written
in declaration order. A sensor packet frame is 468 bytes, a command frame 68.

A receiver rejects, with a reason, a frame that is too short, has the wrong magic, version, type or
length, fails the CRC, holds a bool other than 0 or 1, has bytes left over, or names an unknown
flight phase. It never reads past the buffer.

In this phase the executive encodes every sensor packet and decodes it before the flight software
sees it, and does the same with every command on the way back (a loopback). With seq numbers added,
the outputs of five reference scenarios (`hop_open_loop`, `hop_realistic_sensors`, `guided_hop`,
`guided_landing`, `guided_landing_engine_fault`) are **byte-identical** to Phase 8 (telemetry,
navigation, NIS, measurements and run.json apart from the commit id): the wire format adds nothing
and loses nothing (precondition of FM-12).

### Link data and checks (FM-07)

| Field | Set by | Meaning |
| --- | --- | --- |
| `SensorPacket.seq` | sensor side | 1, 2, 3 ... per flight-software cycle; a lost packet keeps its number |
| `SensorPacket.applied_command_seq` | actuator side | last command the actuators applied (0: none yet) |
| `ActuatorCommand.seq` | flight software | 1, 2, 3 ... per command sent |
| `ActuatorCommand.sensor_seq` | flight software | the packet the command was computed from |

The flight software, before anything else in a cycle:

- seq <= last seq received: **duplicate or out of order**. `link_order` detected; the packet is
  discarded and the last command repeated with its own number, so the actuators hold it.
- seq > last + 1: **lost packets**. `link_loss: N sensor packets lost before seq` (N = gap - 1).
  The IMU gap that follows is bridged as before (P8-09) and no longer reported separately as
  `data_gap`.
- Latency: lag = (last command sent) - (applied_command_seq). Nominally 0, because the actuators
  apply a command in the cycle it is sent and the next packet reports it. Lag >= 1 for 3 cycles in a
  row: `command_latency`, reported once with the lag in commands and seconds; lag back to 0:
  `fault_cleared: command_latency`. While latency is declared the engine and gimbal checks are
  held, because both compare the vehicle's response with commands they assume are prompt.

A command the validator rejects is still the actuator side's answer to that command: it keeps the
command's numbers (with the last valid values, as before).

### Results (realistic sensors, still air, `guided_landing.toml`, 10 seeds per case)

Only the link cases changed; every other case of section 19 is unchanged (the link checks are
silent without a link fault: no link event in any fault-free flight).

| Fault | Detected (latency) | Classification | Within limits, monitor on | off |
| --- | --- | --- | --- | --- |
| Commands 50 ms late | 10/10 (0.08 s) | command_latency (was actuator_degraded at 22 s) | 10/10 | 10/10 |
| Commands 200 ms late | 10/10 (0.23 s) | command_latency (was actuator_degraded at 4.4-5.7 s) | 0/10 | 0/10 |
| Sensor packets lost 0.2 s | 10/10 (0.20 s) | link_loss (was data_gap) | 10/10 | 7/10 |
| Sensor packets lost 1 s | 10/10 (1.00 s) | link_loss (was data_gap) | 10/10 | 0/10 |

The command-latency detection time counts from the fault's start at t = 0: the first late command
reaches the actuators after the delay, and 3 cycles later the lag is declared (0.05 + 0.03 s).
Commands 200 ms late are still not tolerated: detecting latency does not remove it.

**Limitation (removed in Phase 9c, section 23).** With the engine and gimbal checks held during latency, an engine or gimbal fault
that starts while commands are late is not detected. One fault per scenario (P8-07) keeps this out
of the campaign; comparing the response with the command actually applied (the actuators report
which one) would remove the limitation and is left for Phase 9c.

Tests: 10 C++ (`test_phase9a_link.cpp`: CRC check value; bit-exact round trip of a packet with
-0.0, a NaN payload, infinity and denormals; the fixed byte layout of a command; nine kinds of
malformed frame (every truncation among them); rejected command keeps its numbers; numbering, discarding and loss in the flight
software; latency from the applied sequence; end-to-end latency at 50 and 200 ms; no link event
without a fault), 1 C++ updated (packet loss now `link_loss`), Python campaign expectations updated.
Mutations: eight (lost packets not numbered; old packets not discarded; gimbal or engine check not
held; a decoded field lost; CRC not checked; latency threshold 1 cycle; validator drops the
numbers). **All eight detected.**

## 22. Phase 9b: the flight software as its own process (software in the loop)

The flight software can now run as a separate program, `vtvl_fsw`, that the simulator starts and
talks to only through the messages of section 21 (decisions P9-06 to P9-09). Nothing in the flight
software changed: the same `FlightSoftware` object runs, built from the same three parts of the
scenario.

```
vtvl_sim (simulator)                                   vtvl_fsw (flight computer)
  world, sensors, actuators, logging                     FlightSoftware (navigation, guidance,
                                                          control, fault monitor)
        |  start: vtvl_fsw <scenario.toml>                     |
        |  <-------------------------------- Hello (file hashes)
        |  Sensor packet (seq n) ------------------------------>|
        |  <------------- Reply (command n, telemetry, events)  |   once per cycle (100 Hz)
        |  ...                                                  |
        |  end of input ---------------------------------------> exit 0
```

### Messages added to the format

| Type | Direction | Content |
| --- | --- | --- |
| Hello (4) | flight computer -> simulator, once | FNV-1a 64 hashes of the scenario and vehicle files it loaded |
| Reply (3) | flight computer -> simulator, each cycle | the command, then navigation telemetry (state, biases, k_a, the 19 x 19 covariance, NIS records), control telemetry, attitude setpoint, predicted apogee, and the cycle's events (strings) |
| Failure (5) | flight computer -> simulator | the text of the error that stopped it, instead of a reply |

A reply is about 3.3 kB, most of it the covariance. Strings are at most 4096 bytes, lists at most
1024 items and a payload at most 1 MiB, so a corrupt length cannot make the receiver allocate
without bound. NIS records carry their sensor as a code (baro, altimeter, gnss); an unknown sensor
is a bad reply.

### The simulator side

The executive asks a `FlightComputer` for each cycle's reply. `InProcessComputer` runs the flight
software in the simulator's process (with the loopback of section 21); `ProcessComputer` writes the
packet to `vtvl_fsw`'s standard input and reads the reply from its standard output. Either way a
flight-software error becomes the event `flight_software_failed: <error text>` and the flight
computer is not asked again; the actuators hold the last command (P6-01, P8-10).

`ProcessComputer` adds:

- **Startup**: the Hello must arrive within 20 s and name the same file hashes as the simulator's
  scenario, otherwise the run does not start (an error, not a flight outcome).
- **Command deadline (FM-08)**: no complete, valid reply within `fsw_deadline_s` of wall-clock time
  (default 2 s, `--fsw-deadline`) is a failure: `flight_software_failed: no reply within the 2.000 s
  command deadline (process stopped)`, and the process is killed. A process that ends without a
  reply: `... ended without a reply (exit code N)`. A malformed reply: `... bad reply: <reason>`.

The simulator waits for each reply (lock-step), so simulated time does not depend on how fast the
flight computer answers; the deadline is about a flight computer that stops answering, not about
real-time performance (that belongs to a real-time or hardware-in-the-loop phase).

### Results

- **FM-12, bit for bit.** `guided_landing` and `guided_landing_engine_fault` (realistic sensors;
  the second with the fault monitor detecting and responding) give identical telemetry, NIS and
  NEES records, events with their times, and touchdown values in-process and in SIL; the same for
  the command-line files (`telemetry.csv`, `measurements.csv`, `navigation.csv`, `nis.csv`,
  `nav_errors.csv`, and `run.json` apart from its new `flight_computer` field) and for a 3-run
  Monte Carlo campaign (`runs.csv`, `nis.csv`, `nees.csv`).
- **FM-08.** A flight computer that stops answering at packet 1500 (t = 14.99 s) is recorded at
  exactly 14.99 s after the 0.3 s deadline, once; no flight-software event follows. One that exits
  is recorded with its exit code (4); one that throws sends its error text.
- **Cost.** A guided landing (about 4,500 cycles) takes 0.52 s in-process and 0.89 s in SIL on the
  Linux build machine: about 80 microseconds per exchange.

Test hooks of `vtvl_fsw` only (never reaching the flight software): `--test-hang-at N`,
`--test-exit-at N`, `--test-throw-at N`.

Tests: 8 C++ (`test_phase9b_sil.cpp`), 3 Python (`test_sil.py`; one marked slow). Also clean under
ThreadSanitizer (the reader thread). Mutations: seven (a reply field altered; the command deadline
replaced by the startup limit; the Hello check removed; the failure text lost; the exit code not
collected; the failure not latched; reply events dropped). **All seven detected.** One equivalent
mutant noted: the in-process computer stepping the original packet instead of the decoded copy
cannot be detected, because the round trip is exact.

## 23. Phase 9c: the remaining fault requirements, and the fault campaign in SIL

Phase 9c closes the fault-management requirements adopted on 2026-11-22 (decisions P9-10 to
P9-13). With it every requirement FM-01 to FM-12 is implemented and tested.

### FM-06: leg switches that never close

With the fault monitor on, the arrested-descent test of P8-09 (estimated foot height below 0.5 m,
|v_z| < 0.25 m/s for 0.1 s, in the terminal phase) now also backs up switches that have **not**
been found faulty. A nominal landing never reaches it: the switches close 13 ms after touchdown and
the engine is cut 18 ms later, while the test needs 0.1 s of arrested descent. When the switches
never close, it fires about 0.17 s after touchdown: `fault_detected: leg_switch_failed_open`, the
engine is cut off, and the vehicle lands within limits.

The run's verdict now requires the engine to be cut off (P7-03 as amended): a vehicle that settles
on its legs with the engine still starting or running ends as `landed_engine_running`, outside the
touchdown limits. (Shutting down counts as cut off: the command has been given.) Before this, the
failed-open case reported "landed, within limits" while the engine burned 33 kg on the pad.

New fault `leg_switch_open` (the switches read open for the whole run). Campaign, 5 seeds: detected
5/5 (at 42.74-42.80 s, about 0.17 s after touchdown); within limits 5/5 with the monitor, 0/5 without
(`landed_engine_running`).

### FM-09: bad input never stops the flight software

Already true since Phase 8c with the monitor on; now tested for non-finite samples of every
sensor (IMU, barometer, altimeter, GNSS, propellant gauge), the IMU case with the flight software
in its own process: no `flight_software_failed`, a `numerical` detection each time.

### FM-10: guidance reports limits that hide a model error

Two limits keep guidance numerically safe but would hide an engine model that is wrong. Guidance
now reports each when it starts acting and when it stops:

| Limit | Event |
| --- | --- |
| Design deceleration floored at 0.2 m/s^2 (P8-11) | `guidance_limit: design-deceleration floor (0.2 m/s^2) in use: the engine model gives a m/s^2` |
| Lit-coast cosine floored at the 15 deg tilt limit (P8-05) | `guidance_limit: lit-coast cosine floor (P8-05) in use: estimated tilt x deg beyond 15.0 deg` |

and `guidance_limit_cleared: <limit>`. Neither appears in any of the 15 shipped scenarios; tests
provoke them (design throttle 0.30, below hover; tilt limit 2 deg in the windy lit coast).

### FM-11: fault injection inside the flight software only by test command

The Phase 8c hook (`nav_corruption` set through the flight-software options) is gone. A fault
inside the flight software is now a **test command**, a message of its own (type 6, answered by a
TestAck, type 7, carrying the events it caused). The simulator sends it once, at the fault's start,
before that cycle's sensor packet. The flight software:

- applies it only if the scenario turned its test mode on (`[flight_software] test_mode = true`;
  default off), otherwise logs `test_command_refused: test mode is off` and ignores it;
- in a **flight build** (`cmake -DVTVL_FLIGHT_BUILD=ON`) has the handler compiled out and always
  refuses (`test_command_refused: flight build`); the whole C++ suite passes in that build too.

The effect in test mode is the same as the old hook, at the same cycle: the campaign outcomes of
section 19 for this case are unchanged. New scenario `guided_landing_nav_test.toml`.

### The monitor compares the response with the command actually applied (P9-04 alternative)

The flight software keeps the last 256 commands it sent. With the actuators `lag` commands behind
(their report, FM-07), the engine check uses the command sent `lag` cycles before this one, and the
gimbal check the one sent `lag` cycles before the last. With lag 0 these are the old references, so
fault-free runs are bit-for-bit unchanged. The checks are no longer held while commands are late
(Phase 9a): with commands 200 ms late neither reports an engine or gimbal fault, and a real engine or
gimbal fault during latency would now be seen. (Beyond 256 commands, about 2.5 s, both wait.)

### The fault campaign in SIL (FM-02, FM-03, FM-05)

All 27 cases (26 of section 19 plus the failed-open switches), monitor on and off, 5 seeds: 270
flights in-process and 270 with the flight software as its own process. **Every flight is
identical** in both: detection, detection time, classification, responses, termination, touchdown
verdict. So the detection latencies (FM-02) and outcomes (FM-03) of Phase 8c hold in SIL exactly.

| Fault (changed since section 19) | Detected (latency) | Classification | Within limits, monitor on | off |
| --- | --- | --- | --- | --- |
| Commands 50 ms late | 5/5 (0.08 s) | command_latency | 5/5 | 5/5 |
| Commands 200 ms late | 5/5 (0.23 s) | command_latency | 0/5 | 0/5 |
| Sensor packets lost 0.2 s | 5/5 (0.20 s) | link_loss | 5/5 | 4/5 |
| Sensor packets lost 1 s | 5/5 (1.00 s) | link_loss | 5/5 | 0/5 |
| Leg switches fail open (new) | 5/5 (about 0.17 s after touchdown) | leg_switch_failed_open | 5/5 | 0/5 |
| Navigation corrupted 10 m (test command) | 5/5 (0.50 s) | estimator_divergence | 5/5 | 0/5 |

Every other case: as section 19. False alarms in the campaign: 0.

**FM-05 in SIL:** 110 fault-free flights with the flight software as its own process (30 still
air, 20 at 6 m/s and 20 at 9 m/s wind, 20 with the true engine 5 % weak and 20 with it 5 % strong,
both with 30 % more drag): no false alarm, no dispersion detection, all 110 within limits.

Tests: 8 C++ (`test_phase9c_faults.cpp`), 1 Python (a fault subset compared flight by flight in
SIL). Mutations: seven (backup off; verdict ignores the engine; test mode not checked; limits never
reported; no lag shift; `vtvl_fsw` ignores test commands; the test command never sent). **All seven
detected.**

## 24. Phase 10a: the replay file for the viewer

`vtvl_sim <scenario> --out DIR` now also writes `DIR/replay.json` (decision P10-02), and
`telemetry.csv` gains four columns, `leg1_compression_m` to `leg4_compression_m` (P10-03; the largest
of them is the existing `max_leg_compression_m`). Nothing else in any output changed. The replay
file is recorded by `ReplayRecorder`, which sits between the executive and the CSV writers and
forwards every row unchanged (tested: the CSV text is identical with and without it).

### Schema `vtvl-replay`, version 1

| Key | Content |
| --- | --- |
| `schema`, `version` | `"vtvl-replay"`, `1`. A reader refuses any other |
| `scenario`, `vehicle`, `flight_computer` | names; `flight_computer` is `in_process` or the SIL program |
| `frame` | the convention, in words: L is East-North-Up from the pad centre; q_LB (w, x, y, z) rotates body vectors into L; body x along the vehicle axis |
| `geometry` | `segments` (the collision frusta: stations x_a, x_b and radii, m), `nozzle_exit_x_m`, `legs` (count, footprint radius, foot station, stroke, `azimuth_deg` of each foot from body y toward body z: 45, 135, 225, 315). Stations are structural (origin at the gimbal pivot); a point at station s, body (y, z), is at r_L + R_LB (s - x_cm, y, z) |
| `site_L`, `termination`, `t_end_s` | landing site, how the run ended, when |
| `phase_names`, `engine_mode_names` | the names of the integer codes, by number |
| `events` | every event: `t_s`, `name` (as run.json) |
| `touchdown` | occurred, time, outcome, within limits, speeds, tilt, largest compression |
| `samples` | number of samples n (the telemetry rate, 50 Hz) |
| `series` | one array of n values per quantity: `t_s`, `phase`, position and velocity (`x_m` ... `vz_m_s`), `qw qx qy qz`, `tilt_deg`, `x_cm_m`, `throttle_actual`, `engine_mode`, `thrust_n`, `gimbal_pitch_actual_rad`, `gimbal_yaw_actual_rad`, `usable_propellant_kg`, wind (3), `legs_in_contact`, `legN_compression_m` for each leg, and the navigation estimate `est_x_m est_y_m est_z_m est_qw est_qx est_qy est_qz` (null before navigation is valid and in ideal-sensor runs) |

Every value is written with 17 significant digits, as in the CSV files, so the replay holds the
logged numbers exactly. A 45 s landing gives a 1.2 MB file.

The estimate at a sample is the latest valid navigation frame at or before the sample's time
(navigation runs at 100 Hz, the samples at 50 Hz, so it is the frame of the same instant).

### What the viewer may compute (VIS-01), in reference form

`python/vtvl/replay.py` holds the Python reference of the viewer's only two calculations, tested
here and copied into the viewer's JavaScript in Phase 10b:

- **Interpolation** between the two samples around time t, with u = (t - t_i) / (t_i+1 - t_i):
  position, velocity and every other scalar linearly; attitude by spherical linear interpolation
  q(u) = [sin((1 - u) th) q_i + sin(u th) q_i+1] / sin th, cos th = q_i . q_i+1 (after flipping
  q_i+1 if the dot product is negative, since q and -q are the same attitude; linear and normalised
  when th is tiny). Integer codes (phase, engine mode, legs in contact) take the earlier sample.
  Outside the run, the first or last sample.
- **Frame map** to Three.js (y up): three = (x_E, z_U, -y_N). Its matrix has determinant +1, a
  rotation, so an attitude maps by the same rotation: q_three = (w, x, z, -y). Checked: a vehicle
  tilted 5 deg toward North leans toward -z in Three.js, and rotating body x by q_three gives the
  mapped L axis.

Tests: 2 C++ (`test_phase10a_replay.cpp`), 10 Python (`test_replay.py`). Mutations: five
(navigation not forwarded; the estimate one frame late; the leg columns shifted; yaw written as
pitch; leg azimuths off by 45 deg). **All five detected.**

## 25. Phase 10b: the replay viewer

`python -m vtvl.viewer <run folder>` checks the run's `replay.json` and the vendored Three.js
files, serves the viewer from `127.0.0.1` and opens the browser (decisions P10-04, P10-05).

### Files

| File | Role |
| --- | --- |
| `viewer/index.html`, `viewer/viewer.css` | the page: scene, HUD, event list, playback controls; an import map resolves `three` to the vendored file |
| `viewer/viewer.js` | builds the scene from the replay's geometry and places everything at each frame |
| `viewer/replay_math.js` | the only calculations (VIS-01): `locate`, `slerp`, `sampleAt`, the frame map, `rotate`, `nozzleAxisB`, `stationToL`, `footL`. No imports |
| `viewer/vendor/` | Three.js 0.187.0 (`three.module.min.js`, `three.core.js`, `OrbitControls.js`, licence), with `SHA256SUMS` |
| `python/vtvl/viewer.py` | the server; refuses to start if a vendored file is missing or differs from its hash, or if the replay fails its schema check |

### What is drawn, and from what

| Element | Source |
| --- | --- |
| Body and engine | the collision frusta of `geometry.segments`; the segment starting at the nozzle exit is the engine, rotated about the gimbal pivot (station 0) to the nozzle axis d_B = (cos dy cos dp, sin dy cos dp, -sin dp) of the **actual** gimbal angles (as `world::nozzle_axis_B`) |
| Position, attitude | CoM r_L and q_LB, interpolated (section 24); the structure is offset by -x_cm so stations land where the model puts them |
| Plume | shown when thrust > 1 N and the engine is not off; its length is 1 + 9 T/T_max m (a display choice, not a physical plume) |
| Legs, feet | foot k at station foot_x, radius R, azimuth theta_k, **raised by its logged compression**; a line from the lowest body station at body radius to the foot. Tested: after landing every drawn foot is at z = 0 (to 1e-9 m), so the drawing agrees with the contact model |
| Ghost | the navigation estimate (position and attitude), translucent; off in ideal-sensor runs |
| Trace | the whole CoM path faint, the flown part bright |
| Ground | pad (5 m disc), landing site ring, grids at 10 m (200 m square) and 100 m (2 km square), a North arrow |
| HUD | time, phase, CoM altitude, vertical and horizontal speed, tilt, throttle, engine mode, propellant, wind (speed and direction it blows toward), legs in contact, estimate error; touchdown verdict once touched down |

Body-frame geometry is laid out in mapped body axes (bodyToThree) because the attitude is mapped
by the same rotation (toThreeQuaternion): a point p_B is drawn at M R_LB p_B = (M R_LB M^T)(M p_B).

Controls: play/pause (space), one sample back/forward (arrows), scrub bar, speed 0.1x to 10x,
cameras chase / pad / free (keys 1, 2, 3; the free camera orbits and travels with the vehicle),
estimate on/off, clicking an event jumps to it. Pixel ratio capped at 1.5, no shadows, about 2,000
triangles for the vehicle.

### Verification

Automatic (`python/tests/test_viewer.py`): the JavaScript calculations run in Node and agree with
the Python reference to 1e-12 at nine times (before the run, at and between samples, at touchdown,
after the run), including the foot positions and the quaternion map; the drawn feet rest on the
ground after landing; the server binds 127.0.0.1, serves the page, scripts, vendored files and the
replay, and answers 404 to the hash file, `..` paths, other run files and unknown names; an altered
or missing vendored file and a bad or missing replay stop it; the page contains no network URL;
the real vendored files match their hashes (where downloaded). Mutations of the calculations:
four of five detected (quaternion map sign, no shortest arc, phase interpolated, compression
ignored); the fifth (`<` for `<=` in `locate`) is equivalent: at an exact sample time it picks
the previous interval with u = 1, the same state.

By hand (not testable without a screen): the check list in `docs/learning/PHASE10B_WALKTHROUGH.md`.

## 26. Phase 10c: the live stream

`python -m vtvl.live <scenario.toml> [--speed 1] [--out DIR]` runs the simulation and shows it in
the viewer while it flies, paced at `speed` times real time (decisions P10-06, P10-07, P10-12 to
P10-14).

```
vtvl_sim <scenario> --stream [--out DIR]  --stdout, one JSON object per line-->  python -m vtvl.live
   (the simulation, unchanged)                                                  (paces, keeps the history)
                                                                                       |
                                              browser  <--Server-Sent Events, /live----+
                                              (viewer.js, ?live)                 127.0.0.1 only
```

### The stream (`vtvl-stream`, version 1)

One JSON object per line on the simulator's standard output (the summary moves to standard error):

| Record | Content |
| --- | --- |
| `header` | as replay.json without events, touchdown and series (scenario, vehicle, frame, geometry, site, flight computer, phase and engine-mode names), plus `columns` (the series names, in order), `sample_period_s`, `max_time_s`, `thrust_vacuum_max_n` |
| `sample` | `v`: one value per column, in that order (the same numbers as the replay file; null for no estimate) |
| `event` | `t_s`, `name`, written when the event is recorded |
| `end` | `termination`, `t_end_s`, `touchdown` (as replay.json) |

A sample is written when the next telemetry row arrives (or at the end), 20 ms of simulated time
later, so that every navigation frame up to its time has arrived and its estimate is the one the
replay file holds. Consequence: an event can appear up to one sample before the sample of its own
time; the viewer orders by time, so nothing shows.

`vtvl_sim <scenario> --stream` alone writes no files; with `--out DIR` it writes the usual files
too. The stream writer forwards everything to the file writers unchanged.

### Pacing and the no-influence rule (VIS-07)

The bridge reads the stream line by line and holds each sample until the wall clock reaches
wall_0 + (t - t_0) / speed, where wall_0 and t_0 belong to the first sample. While it holds a
sample it reads nothing, so the pipe fills and the simulator waits at its next write. Waiting
cannot change a deterministic computation, and nothing travels back from the bridge or the browser
to the simulator, so:

- the files of a streamed run are byte-identical to those of a plain run (tested for
  telemetry, measurements, navigation, NIS, navigation errors, replay.json and run.json), also when
  paced by the bridge;
- the stream's samples equal the replay file's series exactly, events and touchdown included.

By default the bridge starts the simulation when the browser connects (`--start-now` does not wait).
It keeps every message, so a browser that connects late, or reloads, receives the run from the start.

### The viewer in live mode

Opened as `/?live`, the viewer builds the scene from the header and appends samples and events as
they arrive. "Play" means "follow the stream": its clock advances at the live speed, never past the
latest sample, and jumps to 0.05 s behind it if it falls more than 0.3 s behind (only logged samples
are ever shown, VIS-01). Pause lets you look back through what has arrived; play returns to the
latest sample. When the end record arrives the run becomes an ordinary replay, with the verdict.

### Verification

`python/tests/test_live.py` (6 tests) and two Node tests in `test_viewer.py`, which run viewer.js
itself against stand-ins for Three.js and the page: in replay mode it plays, scrubs, steps,
switches cameras and jumps to an event without an error; in live mode it follows a whole streamed
landing to the end and becomes a replay with the green verdict. Measured: a landing at 20x takes
t_end / 20 of wall time to within 0.6 s. Mutations: seven (sample not held back; event hook not
called; summary on standard output; pacing ignoring the speed; a late browser missing the history;
live samples not stored; the end record ignored). **All seven detected.**

## 27. Phase 12: orbital mechanics (expansion; decisions E1, E4, E5, F1)

The hop simulation (sections 1 to 26) is unchanged: flat Earth, constant gravity, fixed-step
RK4 (E1). Phase 12 adds a separate library, `vtvl_orbit` (`src/orbit/`), for the coast phases of
the expansion missions. It depends only on `core`; nothing in the hop uses it yet.

### State, frames and constants

The state is position r and velocity v in an Earth-centred inertial frame with J2000 axes (ECI).
Earth constants (`orbit/constants.hpp`): mu = 3.986004418e14 m^3/s^2, equatorial radius
R = 6378137 m and flattening f = 1/298.257223563 (WGS 84), J2 = 1.0826267e-3,
omega_E = 7.292115e-5 rad/s.

ECI to Earth-fixed (ECEF) is a uniform rotation about z by theta(t) = theta_0 + omega_E t:

    r_ecef = R3(theta) r_eci,   v_ecef = R3(theta) v_eci - omega_E z x r_ecef

Precession, nutation and polar motion are neglected (a stated simplification; precession is about
1e-4 rad per decade). Geodetic latitude, longitude and height on the WGS 84 ellipsoid: direct by the
prime-vertical radius N = a / sqrt(1 - e^2 sin^2 lat); inverse by fixed-point iteration
lat = atan2(z + e^2 N sin lat, p), p = sqrt(x^2 + y^2), to 1e-14 rad, with the height formula chosen
by latitude so that it is well conditioned at the equator and at the poles.

### Gravity (fidelity levels G0 and G1)

    G0:  a = -mu r / r^3
    G1:  a += -(3/2) J2 mu R^2 / r^5 [x (1 - 5 z^2/r^2), y (1 - 5 z^2/r^2), z (3 - 5 z^2/r^2)]

G1 is the gradient of U = -(mu/r) [1 - J2 (R/r)^2 (3 sin^2 phi - 1)/2], phi the geocentric latitude.
It is conservative and symmetric about z, so the energy v^2/2 + U and h_z are constants of motion;
the tests use both. First-order secular theory gives the drifts the tests compare against:

    dRAAN/dt  = -(3/2) n J2 (R/p)^2 cos i
    domega/dt =  (3/4) n J2 (R/p)^2 (5 cos^2 i - 1)

### Integration (F1)

Dormand–Prince 8(5,3) (`orbit/dop853.hpp`), coefficients copied with full precision from SciPy
1.18.1 (`dop853_coefficients.hpp`, generated). The step control is SciPy's: the error norm
`|h| e5^2 / sqrt((e5^2 + 0.01 e3^2) N)` with scale atol + rtol max(|y_n|, |y_n+1|), the step accepted
if it is below 1, new step h clamp(0.9 err^(-1/8), 0.2, 10) (no growth straight after a rejection),
Hairer's initial step, and the last step shortened to land exactly on t1. Defaults rtol = 1e-12,
atol = 1e-9 (metres and metres per second share one atol; at LEO scale rtol dominates).

### Exact two-body reference

`kepler_propagate` solves Kepler's problem by the universal variable chi (Vallado, Algorithm 8),
with alpha = 2/r0 - v0^2/mu, psi = alpha chi^2 and the Stumpff functions

    c2(psi) = (1 - cos sqrt psi)/psi,   c3(psi) = (sqrt psi - sin sqrt psi)/psi^(3/2)

(hyperbolic forms for psi < 0). For |psi| < 0.1 they are evaluated by their Taylor series (ten
terms): the closed forms lose up to five digits to cancellation there, which a test found at the
first switch point tried (1e-6). Beyond it c2 is written 2 sin^2(sqrt(psi)/2)/psi. Then
r = f r0 + g v0, v = fdot r0 + gdot v0 with the Lagrange coefficients. An elliptic dt is reduced
modulo the period first.

### Classical elements

`state_to_elements` and `elements_to_state` follow Vallado, Algorithm 9, with the singular cases
(tolerance 1e-11 on e and on sin i): circular inclined orbits use the argument of latitude,
elliptic equatorial orbits the longitude of periapsis, circular equatorial orbits the true longitude.
Parabolic elements, an a of the wrong sign for e, and a true anomaly beyond a hyperbola's asymptote
are refused.

### Verification (ORB-V1 to ORB-V6, ORB-V10)

C++ (`tests/unit/test_phase12_orbit.cpp`, 14 tests):
- integrator on closed-form problems (oscillator over 10 periods to 1e-10, exponential decay),
  backward integration, zero span, step limit;
- ORB-V1: point-mass propagation against Kepler for LEO (10 orbits, < 5 cm), GTO (3 orbits) and a
  hyperbola (< 0.5 m); the Kepler solver advances the mean anomaly by n dt to 1e-11 rad;
- ORB-V2: energy and angular momentum over 100 orbits (relative 1e-10); with J2, energy including
  the J2 potential and h_z over one day (1e-10);
- ORB-V3: RAAN drift over 30 days at 700 km, 63 deg, against secular theory, orbit-averaged at both
  ends: within 1 %; no secular change in inclination; the drift changes sign beyond 90 deg; the J2
  acceleration equals minus the numerical gradient of U;
- ORB-V4: element round trips for general, circular, equatorial, retrograde, hyperbolic and
  near-singular orbits; invalid elements refused;
- ORB-V5: ECI/ECEF round trips, a point on the equator moving at omega_E R (465.1 m/s) in ECI,
  geodetic round trips from -90 to +90 deg and -100 m to 35 786 km (1e-12 rad, 1 um);
- ORB-V6: Stumpff functions against a 40-term long-double series and continuous across the switch.

Python (`python/tests/test_orbit.py`, 6 tests) against `python/vtvl/orbit.py`, written from the
textbook formulas: the C++ program `vtvl_orbit` and SciPy's DOP853, given the same problem and
tolerances, take the same steps (identical function-evaluation counts in 11 of 12 segments tried;
one segment differed by one step whose acceptance sat within round-off of the limit, so one step
is allowed) and agree to 1 mm after a day; the C++ universal-variable solver agrees with a
Python eccentric/hyperbolic-anomaly solver to 0.1 mm; elements agree to 1e-10 rad.

Mutations (ten): J2 sign; J2 z factor; c3 series sign; fdot using c2; wrong period reduction;
ECEF transport term sign; geodetic z without (1 - e^2); step safety factor 0.95; step exponent
-1/7 (the last two found by the SciPy step-count check). **All ten detected.**

## 28. Phase 12b: transfers and the restricted three-body problem (decisions F2, F10)

### Hohmann transfer (ORB-V7)

Between coplanar circular orbits r1 and r2, two tangential impulses on an ellipse with
a_t = (r1 + r2)/2:

    dv1 = sqrt(mu/r1) (sqrt(2 r2/(r1 + r2)) - 1),   dv2 = sqrt(mu/r2) (1 - sqrt(2 r1/(r1 + r2))),
    t   = pi sqrt(a_t^3 / mu)

Signed: a downward transfer gives two negative (retrograde) burns. Impulsive, for design and tests;
finite burns come with the engine model (Phase 18). Example: 400 km to geostationary radius costs
2397.5 + 1456.5 m/s over 5.29 h.

### Lambert's problem (ORB-V8)

The conic from r1 to r2 in time t, by universal variables with bisection on psi (Vallado,
Algorithm 58):

    A = d sqrt(r1 r2 (1 + cos dnu)),   y = r1 + r2 + A (psi c3 - 1)/sqrt(c2),
    t(psi) = ((y/c2)^(3/2) c3 + A sqrt(y)) / sqrt(mu),
    f = 1 - y/r1,  g = A sqrt(y/mu),  gdot = 1 - y/r2,
    v1 = (r2 - f r1)/g,  v2 = (gdot r2 - r1)/g

d = +1 for a transfer angle below 180 deg and -1 above; the angle is measured in the requested
sense of motion (prograde: positive z angular momentum). On the zero-revolution branch t(psi)
increases monotonically up to psi = 4 pi^2, so bisection between a lower bound (extended until
t(psi_low) < t) and 4 pi^2 is safe; points with y < 0 count as "too short". Converged when t
matches to 1e-12 relative.

Limits: zero-revolution solutions only. For a time longer than one period the solver returns the
zero-revolution arc (a larger orbit), which is a correct transfer but not the multi-revolution
one; a test documents this (the flag required by ORB-V8). Transfer angles within 1e-8 rad of 0 or
180 deg are refused, because the transfer plane is then undefined.

### Circular restricted three-body problem (ORB-V9)

Rotating Earth–Moon frame, non-dimensional (length: Earth–Moon distance; time: 1/mean motion),
mu = GM_Moon/(GM_Earth + GM_Moon) = 4.9028e12/(3.986004418e14 + 4.9028e12) = 0.0121505839
(provisional, until the ephemeris constants of F3). Earth at (-mu, 0, 0), Moon at (1 - mu, 0, 0),
U = (x^2 + y^2)/2 + (1 - mu)/r1 + mu/r2:

    x'' - 2 y' = U_x,   y'' + 2 x' = U_y,   z'' = U_z,   Jacobi C = 2U - |v|^2 (conserved)

Lagrange points: L4, L5 = (1/2 - mu, +-sqrt(3)/2) exactly; L1, L2, L3 by Newton on U_x(x, 0, 0) = 0,
each kept inside the interval holding exactly one root, started from the Hill-sphere values
1 - mu -+ (mu/3)^(1/3) and -1 - 5 mu/12. For the Earth–Moon mu: x(L1) = 0.836915134,
x(L2) = 1.155682159, x(L3) = -1.005062645.

A verification model and an aid to understanding free returns; mission propagation uses the
Moon on its own orbit (G2 and later), not this model. Integrated with the same DOP853.

### Verification

C++ (`tests/unit/test_phase12b_transfer.cpp`, 10 tests):
- ORB-V7: Hohmann against vis-viva at both apsides (1e-9) and half the transfer period (1e-12);
  the transfer flown numerically from an inclined orbit arrives at r2 to 1e-6, with the velocity
  horizontal to 1e-8, and the second burn leaves e < 1e-7 in the original plane;
- ORB-V8: Lambert recovers the velocities of Kepler-propagated arcs to 1 um/s (short and long way,
  GTO through perigee, hyperbola, retrograde orbit, circular equatorial); a Lambert arc flown
  numerically reaches its target within 1 cm; the multi-revolution case is flagged; degenerate
  inputs are refused;
- ORB-V9: Jacobi constant over 43 days to 1e-10 relative for a planar and a 3-D state; all five
  Lagrange points have zero derivative to 2e-15; L1, L2, L3 agree with the Hill expansions to their
  next order; L4 stays within 1e-12 for 20 time units; the mirror symmetry
  (x, -y, z, -vx, vy, -vz, -t) holds to 1e-9; with mu = 0 a circular orbit turns at r^(-3/2) - 1
  in the rotating frame (1e-11).

Python (F10, `python/tests/test_orbit.py`, 4 more tests): Hohmann by vis-viva (1e-12); Lambert by
shooting through the numerically integrated arc (SciPy fsolve, started 3 % away; agreement
1e-5 m/s, and the requested direction of motion); L1, L2, L3 against the roots of the classical
quintics for four values of mu (1e-12); CR3BP against SciPy's DOP853 (same steps, 1e-8, Jacobi
1e-10).

Mutations (eight): Hohmann dv2; Lambert long-way sign; Lambert direction; Lambert gdot; Coriolis
sign; Jacobi mu term; Lagrange equation sign; Moon's z attraction dropped. **All eight detected by
the C++ tests.** The Python checks first missed the two Lambert direction mutations (shooting
accepts an arc that arrives on time going the other way round); after adding a check of the
sense of motion they detect all eight as well.

## 29. Phase 12c: time scales, the analytic Moon and gravity level G2 (decisions F2, F3, F4)

### Time (F4)

Mission time is TT seconds since J2000.0 (2000-01-01 12:00:00 TT), a double. From UTC:

    TT = UTC + (TAI - UTC) + 32.184 s

(TAI - UTC) is the IERS leap-second table, copied from IANA `leap-seconds.list` (updated through
Bulletin C 72, which announced no leap second for the end of 2026; the list expires 2027-06-28).
28 entries from 10 s (1972-01-01) to 37 s (2017-01-01). Dates before 1972, or on or after the
expiry, are refused unless extrapolation is asked for. A leap second (23:59:60.x) is accepted on
input and produced on output; the day containing one is 86 401 s long. Days are counted in the
proleptic Gregorian calendar (Hinnant's days-from-civil algorithm).

TDB is taken equal to TT. The difference is periodic with an amplitude of about 1.7 ms; the
analytic Moon moves about 2 m in that time, a millionth of its own error. It is to be added with the
JPL ephemeris.

Earth rotation angle, with UT1 approximated by UTC (|UT1 - UTC| < 0.9 s, so at most 0.004 deg):

    ERA = 2 pi (0.7790572732640 + 1.00273781191135448 Du),   Du = days since J2000.0 (UT1)

(Astronomical Almanac constants, IERS 2003). This gives theta_0 for ECI/ECEF (section 27) at a date.
Its rate agrees with omega_E = 7.292115e-5 rad/s to 1.2e-7 relative.

### The analytic Moon (F3: "analytic Moon now, labelled")

A precessing ellipse with JPL's mean ecliptic elements of the Moon at 2000-01-01.5 TDB, fitted to
DE405/LE405 (JPL Solar System Dynamics, Planetary Satellite Mean Elements):
a = 384 400 km, e = 0.0554, omega = 318.15 deg, M = 135.27 deg, i = 5.16 deg, node = 125.08 deg,
sidereal period 27.322 d, period of omega 5.997 yr, nodal period 18.600 yr (Julian years).

    dOmega/dt = -2 pi / 18.600 yr (regression),  domega/dt = +2 pi / 5.997 yr,
    dM/dt = 2 pi / 27.322 d - dOmega/dt - domega/dt   (anomalistic period: 27.55 d, derived)

Positions are rotated from the J2000 ecliptic to the J2000 equator by epsilon_0 = 84 381.406 arcsec
(IAU 2006). The velocity is the exact time derivative of the precessing ellipse.

**This is not an ephemeris.** JPL notes that mean elements are not meant for computing
ephemerides. Against JPL Horizons (DE441, geocentric, ICRF), the error measured at three dates is:

| TDB | Position error | Distance error | Direction error |
| --- | --- | --- | --- |
| 2000-01-01 12:00 | 4 432 km | -2 368 km | 0.53 deg |
| 2025-01-01 00:00 | 19 401 km | +1 317 km | 2.90 deg |
| 2026-11-23 00:00 | 13 093 km | +6 629 km | 1.75 deg |

The error comes from the missing periodic terms and from the 5-digit period, which alone drifts by
about 2 deg over 25 years. Every output that uses this Moon is labelled "ANALYTIC".

### Gravity level G2 (F2)

G1 plus the Moon as a point mass, mu_M = 4.9028e12 m^3/s^2. The frame is centred on the Earth,
which the Moon also accelerates, so the indirect term appears:

    a = a_G1(r) - mu_M [ (r - r_M)/|r - r_M|^3 + r_M/|r_M|^3 ],   r_M = r_M(epoch_TDB + t)

### Verification

C++ (`tests/unit/test_phase12c_moon_time.cpp`, 10 tests):
- J2000.0 = 11:58:55.816 UTC; leap years 2000 and 2100; the table's steps (1972, 2016/2017) and
  limits; the 2016 leap second (three instants, two SI seconds); TT - UTC = 69.184 s now; UTC round
  trips, including inside the leap second; invalid dates refused; ERA at J2000.0 and its daily gain.
- Moon: equal distance one anomalistic period apart; perigee and apogee bounds; velocity
  against a central difference.
- Moon, independent check: the lunar standstills. The node passes the equinox every 18.6 years.
  The Moon's declination reaches beyond 28.3 deg in 2006 and 2025 (major standstills) and stays
  below 18.7 deg in 2015 (minor standstill). This checks the node's epoch value, its rate, its sign
  and the obliquity rotation together.
- GRAV-V2 (bounded): within 3.5 deg in direction and 10 000 km in distance of the three Horizons
  vectors above.
- GRAV-V1: the Moon's term equals the tidal approximation near the Earth, to O(r/d); 2000 km above
  the Moon it equals mu_M/d^2 to 1 %.
- GRAV-V4: with the Moon on a circle (e = 0, no precession, n^2 = (mu_E + mu_M)/a^3), G0 + Moon
  reproduces the CR3BP (section 28). The comparison maps a 3-D state at half the lunar distance into
  ECI and flies it for 8.7 days in both models: they agree within 50 m and 0.1 mm/s.
- G2 against G1: a day in GEO differs by 1 to 50 km; one LEO orbit differs by less than 20 m.

Python (`python/tests/test_orbit.py`, 3 more tests):
- TT from UTC with the standard library's calendar, for 45 dates including the leap second;
- the analytic Moon, written independently with rotation matrices and a numerical derivative,
  agrees to 1 mm and 10 um/s;
- G2 for a GEO satellite over two days against SciPy's DOP853: within 1 cm, and within two steps.

Mutations (seven): obliquity sign; node advancing instead of regressing; indirect term dropped;
TT - TAI = 32 s; the 2017 leap second missing; velocity without the apsidal rate; a wrong ERA epoch
value. **All seven are detected by the C++ tests.** Python detects six: it has no ERA reference.

## 30. Phase 13: the P3 free return (decisions E2, F5; ORB-03, TRF-V1)

### Problem

From a 200 km circular parking orbit, one impulsive translunar injection (TLI) dv (3 components)
is chosen. The spacecraft must then pass the Moon at a target perilune altitude (above the lunar
reference sphere of 1737.4 km, IAU WGCCRE, Archinal et al. 2018), with the perilune in the Moon's
orbital plane, and come back to the Earth's entry interface (120 km geodetic) at a target inertial
flight-path angle, with no other burn. Gravity G2 (section 29): Earth with J2 and the ANALYTIC Moon.
The defaults are perilune 250 km and entry -6.5 deg. Both are hypothetical inputs. The entry angle
is a placeholder until the entry corridor of Part 3 exists (ENT-01: a return is accepted only
inside the corridor, which is not yet computed).

### Analysis of one trajectory

The trajectory is flown in 30-minute pieces. Events are the zeros of smooth functions, found by
the Illinois method (regula falsi with halving) to 1 us:
- perilune: the zero of the range rate to the Moon, (r - r_M).(v - v_M), going from - to +;
- vacuum perigee of the return: the zero of r.v going from - to + (flown through the atmosphere,
  which is not modelled here);
- entry interface: the geodetic altitude crossing 120 km downward, searched between the start of
  the piece and the perigee when the perigee falls inside it.

A return can dip below 120 km and climb out again within one 30-minute piece. This was found during
the work: five of nine launch dates failed before the fix.

Reported for the perilune: altitude, its offset from the Moon's orbital plane, speed and specific
energy relative to the Moon, E = v^2/2 - mu_M/r. E > 0 is an unbound flyby (P3 is logged as a
flyby, never an orbit). Reported for the entry: time, inertial flight-path angle
gamma = asin(r.v / (|r||v|)) and speed.

### Design (Part 2 section 3.2)

0. Geometry. The parking orbit lies in the Moon's orbital plane at the first-guess arrival time
   (TLI + 3 days). The TLI point is 170 deg before the Moon's arrival position, in the direction of
   motion.
1. Aim points. Points around the Moon in its orbital plane, every 15 deg at the perilune radius. For
   each, a Lambert arc (two-body Earth, section 28) is the first guess. Newton on the dv vector then
   makes the G2 trajectory pass through the aim point at the arrival time. The aim point whose
   trajectory returns closest to the target perigee is kept.
2. Newton on dv to three targets: perilune altitude, perilune out-of-plane offset = 0, and vacuum
   return perigee radius = r_EI cos^2(gamma_target). That is the perigee of a parabolic return
   through the entry interface r_EI at angle gamma: from h = r_EI v cos(gamma) and
   v^2 = 2 mu / r_EI, r_p = h^2/(2 mu).
3. Newton on dv with the perigee replaced by the entry flight-path angle itself: the final design.

Newton uses central-difference Jacobians (steps 1e-3, 1e-4 and 1e-5 m/s for stages 1 to 3), a 3x3
solve and step halving. Residual units are 1000 km for distances and 1 deg for the angle.
Tolerances are 1e-6 (stages 1 and 2) and 1e-7 (stage 3). A trial trajectory that needs more than
20 000 integration steps for one piece counts as failed. That happens when it passes through the
Moon's centre, and Newton then halves its step.

### Results (2027 TLI dates, defaults)

Nine dates from 3 January to 30 May 2027 all converge, in 2 to 5 s each:

| Quantity | Range |
| --- | --- |
| TLI dv | 3156 to 3180 m/s |
| Perilune | 250.0 km after 2.9 to 3.1 days, flyby energy +0.55 to +0.63 km^2/s^2 |
| Entry | -6.5000 deg at 11.006 to 11.019 km/s, 5.4 to 6.2 days after TLI |

Other targets also converge: perilune 120 km with entry -5.5 deg, and perilune 3000 km with
entry -7.5 deg. In the rotating Earth–Moon frame the trajectory is the figure eight of a
circumlunar free return (`python -m vtvl.freereturn_plot`).

### Verification (TRF-V1)

C++ (`tests/unit/test_phase13_freereturn.cpp`, 5 tests):
- **Targets:** met to 1 m and 1e-6 deg.
- **Physics:**
  - the energy is unbound and equals v^2/2 - mu_M/r;
  - the speed at perilune is above lunar escape speed;
  - TLI dv is between 3.05 and 3.25 km/s and the entry speed between 10.8 and 11.2 km/s;
  - perilune comes after 2.5 to 3.5 days and entry after 5 to 7 days;
  - the parking orbit is circular.
- **One uninterrupted flight:** a single propagation from TLI to each event lands on the analysis's
  states (perilune altitude within 1 m, entry altitude within 50 m, angle within 1e-3 deg). A
  60-second brute-force scan finds nothing closer than the reported perilune.
- **Computed, not stored:** another date and other targets give another converged design (ORB-03).
- **Regressions:** an entry crossing inside one piece, and a trajectory without an entry.

Python (`python/tests/test_orbit.py`, 2 tests):
- **Independent re-flight:** SciPy (DOP853, the independent analytic Moon, Bowring geodetic
  height, solve_ivp's own event location) re-flies the C++ design. It agrees within 0.1 mm at
  perilune and 1.5e-6 deg in entry angle; times agree within 1e-7 s and 8e-5 s.
- **CSV and plot:** the trajectory CSV ends at the entry interface and the plot renders.

Mutations (four):
- the old entry bug (crossing searched only at the ends of a piece);
- the flyby energy sign;
- the entry-angle residual sign;
- perilune measured from the Moon's centre.

**All four are detected by the C++ tests.** Python detects three; the energy formula is not
visible to it.

## 31. Phase 14: the JPL ephemeris and gravity level G3 (decisions F2, F3)

### The tables (F3, second half)

The vendored files are JPL Horizons vector tables of the Moon (every 2 h) and of the Sun (every
12 h) relative to the Earth's centre. They use ephemeris DE441, the ICRF frame and TDB, and run
from 2026-11-01 to 2028-01-01. Source, request, GM values and SHA-256 are in
`data/ephemeris/README.md` and `SHA256SUMS`.

The reader:
- checks the header: Horizons, a DE ephemeris named, centre Earth (399), ICRF, TDB, KM-S,
  geometric states;
- takes each record's time from the calendar column, which is exact as printed. The Julian date
  is printed to 9 decimals (about 0.1 ms) and must agree with the calendar time to 1 ms;
- requires a uniform step;
- takes the body's GM from the header;
- refuses any time outside the table.

The ICRF and the J2000 axes used elsewhere differ by about 0.02 arcsec (Horizons footer), which
is negligible here.

Between records the state is a cubic Hermite interpolation of position with velocity:

    p(x) = h00 p_i + h10 h v_i + h01 p_i+1 + h11 h v_i+1,   x = (t - t_i)/h,
    h00 = 2x^3 - 3x^2 + 1, h10 = x^3 - 2x^2 + x, h01 = -2x^3 + 3x^2, h11 = x^3 - x^2

The velocity is p'(x)/h. Position and velocity are both continuous at the records.

Accuracy is measured by leaving out every other record and predicting it. The error is fourth
order, so it divides by 16 when the step halves:

| Body | Double-step error | At the table step |
| --- | --- | --- |
| Moon | 3.9 m (4 h) | about 0.25 m |
| Sun | 91 m (24 h) | about 6 m of 1.5e11 m |

### Gravity level G3 (F2)

    a = a_G1(r) + sum over b in {Moon, Sun} of  -mu_b [ (r - r_b)/|r - r_b|^3 + r_b/|r_b|^3 ]

Here r_b comes from the tables at TDB = epoch + t, and mu_b from their headers. At GEO the Sun's
tide is about 3.5e-6 m/s^2, roughly half the Moon's. The free-return designer takes G3 when it is
given both tables (`--g3`), and every result says which level it used.

### What it changes

**GRAV-V2 over the whole table.** The ANALYTIC Moon (section 29), compared with DE441 hourly for
14 months, is off by up to 24 809 km in position, 3.90 deg in direction and 7310 km in distance.
The three-date check of section 29 had seen at most 2.9 deg.

**The free return of section 30 (TLI 2027-01-10 00:00 UTC) in G3:**

| Quantity | G3 result | Change from G2 |
| --- | --- | --- |
| TLI dv | 3158.635 m/s | +0.95 m/s |
| Perilune | 250.000 km | 48 min later |
| Entry | -6.5000 deg at 11.018 km/s | 1.7 h later |

**The G2 design flown in G3:** its perilune altitude is -946 km, so it **hits the Moon**. The
analytic Moon finds the shape of a design; only the ephemeris can fly one.

### Verification

C++ (`tests/unit/test_phase14_ephemeris.cpp`, 7 tests):
- **Headers and data:** the tables load with the expected headers, GM values, record counts,
  steps and span.
- **Independent queries:** the table agrees with two separate Horizons queries (1 mm and 1 m).
- **Interpolation:** exact at the records; leave-one-out bounds as above; the velocity is the
  derivative of the position and is continuous across a record.
- **Refusals:** times outside the table, a missing file, a wrong frame, a wrong centre, a calendar
  date that disagrees with its Julian date, and a truncated data block.
- **GRAV-V2:** the full-span bound above.
- **G3 gravity:** the Sun's term equals its tidal approximation to 1e-3; G3 uses the ephemeris
  Moon; G3 without tables is refused.
- **Free return:** the G3 design closes; the G2 burn is within 5 m/s of it; the G2 design flown
  in G3 has a negative perilune altitude.

Python (`python/tests/test_orbit.py`, 3 tests):
- **Hashes:** the SHA-256 of both tables matches `SHA256SUMS` (F3).
- **Independent reader:** times from the Julian-date column and a SciPy CubicHermiteSpline agree
  with the C++ reader to 7e-8 m over 50 samples.
- **SciPy G3 re-flight:** of the C++ G3 design, within 0.06 mm at perilune and 1.4e-6 deg in entry
  angle.

Mutations (five):
- the Sun left out of G3;
- Hermite without the step factor;
- GM read in the wrong unit;
- the frame check removed;
- times taken from the rounded Julian dates.

**All five are detected by the C++ tests.** Python detects four; the frame check is only
exercised in C++.

Not yet: GRAV-V3, G3 against a published spacecraft trajectory segment. It needs public
spacecraft data and comes later.

## 32. Phase 15: atmospheric entry and the entry corridor (H2, H7, P15-01 to P15-03; ENT-01)

### Entry dynamics

The spacecraft is a point mass with lift and drag at constant trim (3 degrees of freedom), flown
in ECI from the 120 km interface:

    r'' = g_G1(r) + (q / beta) ( -v_hat_rel + (L/D) l_hat ),   q = rho |v_rel|^2 / 2,
    v_rel = v - omega_E z x r

Terms:
- beta = m/(C_D A) is the ballistic coefficient.
- l_hat is perpendicular to v_rel, rotated by the bank angle sigma from the "up" side:
  sigma = 0 is full lift up, sigma = 180 deg is full lift down.
- The sensed deceleration is |aerodynamic acceleration| / g0.
- Integration uses DOP853 (rtol 1e-10, atol 1e-6) in 0.5 s pieces. Loads are sampled every 0.5 s,
  and the peak is refined by the parabola through the largest sample and its neighbours.

A flight ends as captured below 25 km, or as skipped out at the first sample back above 120 km
while climbing.

The spacecraft values are **labelled placeholders** (P15-02) until vehicle sizing (E3):

| Value | Placeholder |
| --- | --- |
| L/D | 0.3 |
| beta | 300 kg/m^2 |
| nose radius | 1 m |
| deceleration limit | 10 g |

### Heating indicator (H2)

Sutton and Graves (NASA TR R-376, 1971, Table II) give, for air,
q_dot = K sqrt(p_s/R_N) (H_s - H_w) with K = 0.1112 kg/(s m^1.5 atm^0.5). With p_s ~ rho V^2
(Newtonian, in atm) and H_s - H_w ~ V^2/2 (cold wall):

    q_dot = k sqrt(rho / R_N) V^3,   k = K / (2 sqrt(101325)) = 1.7467e-4 (SI)

This is within 0.4 % of the commonly quoted 1.74e-4. The heat load is the integral of q_dot over
the flight. Radiative heating is not modelled (H7). That is a stated limitation for lunar return.

### Atmosphere above 86 km (P15-03, a deviation from Part 3 section 3.2)

USSA-1976 ends at 86 km. Above it, the code uses either vacuum, or the isothermal continuation
rho(86 km) exp(-(z - 86 km)/H), with H the scale height at 86 km (about 5.6 km). The density is
then continuous at 86 km. For the lunar-return corridor below, the two treatments move the edges
by 0.009 deg (steep) and 0.015 deg (shallow). A sourced 86 to 1000 km table replaces both later.

### The corridor (P15-01, ENT-01)

For the position, speed and heading of an entry state, the inertial flight-path angle is varied
and each edge is found by bisection to 1e-5 deg:
- **Shallow (overshoot) edge, full lift down:** the shallowest angle that is still captured.
  Below orbital speed (LEO return) a lift-down entry is captured at every angle searched, so
  there is no skip-out edge.
- **Steep (undershoot) edge, full lift up:** the angle at which the peak deceleration equals the
  limit.

The edge trajectories hold their bank for the whole flight, as the classical definition does.
They are not flyable profiles: the lift-down edge dives to over 20 g. Guidance (H6, later) flies
inside the corridor by modulating the bank.

**Lunar return** (11 km/s, equatorial and eastward, placeholder vehicle): **-7.123 to -4.833 deg**
(2.29 deg wide). At the steep edge: 10.0 g, 3.55 MW/m^2, 289 MJ/m^2. An entry at -6.5 deg with
full lift up skips out, so the vehicle must modulate its lift.

**LEO return** (7.8 km/s): the steep edge is -6.59 deg, with no skip-out edge.

**Corridor over L/D and beta** (steep to shallow edge, width; inertial flight-path angle in deg):

At 11.0 km/s (equatorial, eastward):

| L/D | beta 200 | beta 300 | beta 500 |
| --- | --- | --- | --- |
| 0.2 | -6.65 to -4.80 (1.85) | -6.82 to -4.94 (1.88) | -6.98 to -5.12 (1.86) |
| 0.3 | -6.95 to -4.69 (2.26) | -7.12 to -4.83 (2.29) | -7.29 to -5.01 (2.28) |
| 0.4 | -7.19 to -4.61 (2.59) | -7.37 to -4.75 (2.62) | -7.55 to -4.93 (2.62) |

At 7.8 km/s there is no skip-out edge; the steep edge is:

| L/D | beta 200 | beta 300 | beta 500 |
| --- | --- | --- | --- |
| 0.2 | -5.95 | -5.80 | -5.62 |
| 0.3 | -6.69 | -6.59 | -6.40 |
| 0.4 | -7.26 | -7.20 | -7.00 |

**ENT-01 in the free return.** `vtvl_orbit freereturn` computes the corridor for the design's own
entry-interface state and reports `"accepted"` only if the entry angle lies inside it. The
2027-01-10 design enters at -6.50 deg within -7.09 to -4.81 deg and is accepted. The same date
designed for -4.0 deg converges as a trajectory but is rejected.

### Verification

C++ (`tests/unit/test_phase15_entry.cpp`, 9 tests):
- **Allen–Eggers** (NACA Report 1381): a ballistic entry at 30 deg into rho0 exp(-z/H) peaks at
  V^2 sin|gamma| / (2 e H) and at the matching heat flux, both within 2 %.
- **Heating constant:** k derived from K = 0.1112.
- **Atmosphere:** continuous at 86 km; the vacuum option above it.
- **ENT-V1:** 1e-3 deg beyond each edge flips the outcome: skip-out or capture at the shallow
  edge, over or under the limit at the steep edge.
- **Physics:**
  - more lift widens the corridor;
  - a stricter g limit moves only the steep edge;
  - LEO has no skip-out edge;
  - the turning atmosphere makes an eastward entry gentler than a westward one (9.42 g against
    10.06 g at -7 deg);
  - a skip-out is declared within one sample of climbing through 120 km.
- **P15-03:** the two upper-air treatments differ by less than 0.05 deg.
- **ENT-01:** free return accepted at -6.5 deg and rejected at -4.0 deg.

Python (`python/tests/test_orbit.py`, 6 tests):
- **Independent re-flights:** SciPy re-flies four entries with the independent Python USSA-1976 and
  event location. Outcome, peak g (1e-3), peak heat flux (1e-4) and heat load (2e-3) agree.
- **Corridor edges:** SciPy brentq root-finding agrees to 4e-7 deg (steep) and 4e-6 deg
  (shallow). The reference integrates the heat load as an extra state and finds peaks on a 0.5 s
  grid refined by a bounded optimiser, about 0.1 s per entry. A first version sampled every
  0.01 s and took the full suite from 9 to 25 minutes on Windows.
- **ENT-01 in the free-return output.**

Mutations (four):
- lift up and down swapped;
- the atmosphere turning the wrong way;
- heat flux with V^2;
- skip-out declared 50 km too high.

**All four are detected by the C++ tests and by Python.** The C++ tests first missed the second
and the fourth, so two tests were added. While writing the
tests, the heating-constant test also caught 2 sqrt(101325) typed as 317.317 instead of 318.316.
The constant is now computed.

## 33. Phase 16: entry guidance (decision H6; ENT-02, ENT-V2)

### Guidance law (src/orbit/entry_guidance.hpp)

Bank-angle modulation by a numerical predictor-corrector, every 2 s:

1. **Density estimate.** The ratio of the sensed aerodynamic acceleration (what an accelerometer
   measures) to the model's at the same state is filtered, K <- K + 0.3 (ratio - K), whenever the
   sensed deceleration is above 0.05 g. K scales the predictor's density, so it absorbs density
   and drag errors together. The guidance never sees the true atmosphere or vehicle.
2. **Predictor.** The rest of the entry is flown to 25 km with the guidance's model at a constant
   bank magnitude |sigma| and the current sign (load sampling 4 s, rtol 1e-6). The downrange miss
   is measured Earth-fixed along the great circle from the current position:
   R (angle(u, end) - angle(u, target)). A prediction that skips out counts as far too long.
3. **Corrector.** It finds c = cos|sigma| in [-1, 1] with zero predicted miss: a secant search
   from the last cycle's answer, saturating at an end of the range when the miss doesn't change
   sign there.
4. **Limits first.** If the predicted peak deceleration exceeds 0.95 x 10 g, or the predicted peak
   heat flux exceeds 4 MW/m^2 (placeholder), c is raised by bisection (8 steps) to the smallest
   value that keeps both. The vehicle lands long rather than exceed a limit.
5. **Lateral.** psi is the heading error: the azimuth to the target minus the heading of the
   air-relative velocity, positive to the right. The bank sign is reversed when
   |psi| > 0.5 + 3.5 (V/V_entry) deg and the lift points away from the target.
6. **Actuation.** The bank is rate limited to 15 deg/s and held over each 0.5 s step of the truth
   simulation, so a logged flight can be replayed exactly. A reversal turns through lift up.

The truth is the 3-DoF model of section 32, with its own dispersed density, L/D and ballistic
coefficient.

### Tuning measured along the way

| Change | Effect |
| --- | --- |
| Without the density estimate | air 15 % thinner sent a 2500 km entry 128 km long; air 15 % thicker reached 10.49 g at a short target |
| With it | K converges to the true ratio (0.850, 1.150) and misses stay under 5 km |
| Deadband 6/1 deg | worst miss 26 km over nine cases |
| Deadband 4/0.5 deg (adopted) | worst miss 3.5 km |
| Deadband 3/0.3 and 2/0.2 deg | worst miss 8 and 12 km: too many reversals |
| Corrector warm start, predictor sampling 4 s | about 1100 predictions and 1.3 s per entry, without loss of accuracy |

**Reach** from -6.5 deg at 11 km/s, placeholder vehicle, nominal air:

| Target | Result |
| --- | --- |
| 1500 km | lands within 8 km |
| 2000 to 2500 km | lands within 0.3 to 4 km |
| 3000 km | lands within about 1.3 km |
| 1300 km | 240 km long: the 9.5 g limit governs |
| 1100 km | 535 km long: the 9.5 g limit governs |

### ENT-V2 campaign

Dispersions (placeholders, P16), all unknown to the guidance:
- entry angle -6.5 +- 0.25 deg;
- density x(1 +- 0.15);
- L/D and ballistic coefficient x(1 +- 0.05);

all uniform, with one random stream per run. The target is 2500 km downrange.

Results:
- **30 runs (seed 2026):** all reach the end of entry guidance; miss at most 4.9 km (mean 2.3 km);
  peak deceleration at most 9.505 g (under the 10 g limit); peak heat flux at most 3.43 MW/m^2
  (under 4 MW/m^2); heat load 282 to 306 MJ/m^2. The largest misses are the steepest entries,
  where the limit governs.
- **The C++ test runs 12:** all reached, miss < 10 km (placeholder acceptance), peak below 10 g,
  heat flux below 4 MW/m^2, and K matching the true density over ballistic-coefficient ratio.

`vtvl_orbit entry-campaign N SEED` runs any number.

### Verification

C++ (`tests/unit/test_phase16_entry_guidance.cpp`, 5 tests):
- **Target geometry:** the target lies at the requested ground distance.
- **Nominal entry:** within 2 km and within the limits; the logged bank respects the rate limit.
- **Density estimate:** for x0.85 and x1.15 it converges to 1e-3, and the miss stays below 3 km.
- **Limits before range:** 1100 km is out of reach, so it lands long under 9.55 g; 1500 km with
  thick air lands.
- **ENT-V2 campaign:** 12 runs within the acceptance above, deterministic for a seed.

Python (`python/tests/test_orbit.py`, 3 tests):
- **Replay:** the logged bank angles, re-flown by SciPy with the independent USSA-1976 and the
  same dispersed density, end within 2 cm and 3e-5 m/s of the C++ flight after 425 s. The peak
  deceleration agrees to 2e-8, and the rate limit holds.
- **Campaign command:** dispersed runs, all within the acceptance.

Mutations (four):
- density estimate off;
- bank reversal toward the wrong side;
- limits ignored;
- no bank rate limit.

**All four are detected by the C++ tests.** Python detects three: the limit logic is not visible
in a replay.

Limitations: 3-DoF (bank changes instantly within its rate limit, with no attitude dynamics),
placeholder vehicle and limits, one target geometry (equatorial, eastward). Skip entries are not
guided (direct entries only); radiative heating is not modelled (H7).

## 34. Phase 17: vehicle sizing (decision E3; assumptions S-01 to S-04)

`python -m vtvl.sizing` sizes the two-stage reusable vehicle from the requirement and the stated
assumptions. No real vehicle's numbers are used.

### Model

Per stage, with structural fraction eps = dry / (dry + all propellant), f = eps/(1 - eps),
k_a = exp(dv_ascent/(Isp_a g0)) - 1 and k_r = exp(dv_reserve/(Isp_r g0)) - 1:

    P = m_above k_a / (1 - f (1 + k_r) k_a - f k_r),   D = f P,   reserve = D k_r

Here m_above is the payload for the spacecraft, and the payload plus the whole spacecraft for the
booster. The reserve is burned with the stage dry: for the booster, its return to the launch
site; for the spacecraft, deorbit and landing after it has released its payload. A denominator
<= 0 means the stage can't be built (`InfeasibleStage`).

The ideal velocity to orbit is v_circ(200 km) - omega_E R_E cos(28.5 deg) + losses
= 7784.3 - 408.6 + 1600 = 8975.5 m/s. The split between the stages minimises the liftoff mass (a
coarse grid, then a bounded search to 0.01 m/s).

Two modelling choices are not among the approved assumptions and are recorded as **Proposed**:
- P17-01: the booster's ascent burns at the mean of its sea-level and vacuum Isp (325.5 s).
- P17-02: reserves burn at vacuum Isp.

### Result (S-01 to S-04)

| | Booster | Spacecraft |
| --- | --- | --- |
| Ascent dv | 3826 m/s | 5149 m/s |
| Propellant (all) | 2097.0 t | 481.1 t |
| of it reserve | 95.8 t | 3.0 t |
| Dry mass | 133.9 t | 53.5 t |
| Stage gross | 2230.9 t | 534.5 t |

**Liftoff mass 2865.4 t** with the 100 t payload. `config/vehicles/expansion_sized.toml` holds
these values with their assumptions. It is generated by `python -m vtvl.sizing --write` and is
never edited by hand; a test fails if the committed file differs from what the tool writes.

### Lunar profiles (E2)

The propellant needed in LEO is (spacecraft dry + mission payload) (exp(dv/(375 g0)) - 1), with
dv 3.3 km/s for P3 and 5.0 km/s for P4. The spacecraft launched with the mission payload instead
of the 100 t design payload reaches LEO with (P - (D + m_p) k_a)/(1 + k_a) of propellant left.
Tanker flights are the same vehicle carrying 100 t of propellant each; transfer losses are not
modelled (P17-03).

| Profile | Mission payload | Needs in LEO | Arrives with | Tanker flights |
| --- | --- | --- | --- | --- |
| P3 flyby | 0 t | 77.7 t | 78.3 t | 0 |
| P3 flyby | 10 t | 92.2 t | 70.8 t | 1 |
| P3 flyby | 20 t | 106.7 t | 63.3 t | 1 |
| P4 lunar orbit | 0 t | 154.7 t | 78.3 t | 1 |
| P4 lunar orbit | 10 t | 183.7 t | 70.8 t | 2 |
| P4 lunar orbit | 20 t | 212.6 t | 63.3 t | 2 |

A P3 flyby without payload is a single launch with only 0.6 t to spare. Any useful payload needs
one tanker. This makes the E2 assumption ("propellant loaded in LEO: N t") concrete.

### Sensitivity

Liftoff mass at the low and high value of each assumption, the others held:

| Assumption | Low | High |
| --- | --- | --- |
| payload 80 / 120 t | 2292 t | 3439 t |
| booster Isp sea level 300 / 320 s | 2956 t | 2795 t |
| booster Isp vacuum 330 / 350 s | 2967 t | 2770 t |
| booster eps 0.05 / 0.07 | 2675 t | 3061 t |
| booster reserve 1.5 / 2.1 km/s | 2767 t | 2975 t |
| ship Isp 360 / 380 s | 3170 t | 2773 t |
| ship eps 0.09 / 0.12 | 2688 t | 3241 t |
| ship reserve 0.1 / 0.4 km/s | 2817 t | 2968 t |
| losses 1.4 / 1.8 km/s | 2608 t | 3154 t |

The P3 tanker count (10 t mission payload) stays at 1 across all of these.

### What it does not give

Thrust, engine count, dimensions, aerodynamic shape and therefore the entry L/D and ballistic
coefficient, and centre-of-mass and inertia properties. The entry values of sections 32 and 33
stay placeholders until a shape is defined. The sized masses give the entry mass, but the
ballistic coefficient also needs C_D and a reference area.

### Verification (`python/tests/test_sizing.py`, 9 tests)

- **Ideal velocity:** against its formula.
- **Rocket equation:** the sized masses, flown back through it, deliver each stage's ascent and
  reserve dv to 1e-12, and the structural fractions are as assumed.
- **Optimal split:** the split is a minimum (±10 and ±100 m/s both heavier; flat to 1 kg over
  1 m/s).
- **Scaling:** every mass scales exactly with the payload.
- **Refusals:** infeasible structures are refused.
- **Sensitivity signs:** every sensitivity has the physical sign.
- **Lunar propellant:** the Part 1 section 3.2 table is reproduced.
- **Propellant left in LEO:** checked by the rocket equation; the tanker counts follow from it.
- **Vehicle file:** generated and identical to the committed file.

Mutations (three):
- the reserve term left out of the stage formula;
- the propellant left in LEO without its (1 + k_a) factor;
- the booster ascent at vacuum Isp.

**All three are detected.**

**Correction found by these tests:** Part 1 section 3.2 gave the P4 mass ratio as 3.92 and the
propellant as 175 / 292 / 437 t. The exact values are 3.8947 and 173.7 / 289.5 / 434.2 t (written
3.89 and 174 / 289 / 434 t). Part 1 is corrected with a dated note, in the repository and in the
claude.ai project; its conclusions are unchanged.

### 34.1 Revision after review (2026-11-24): P17-01 and P17-02 changed, S-05 added

**Reserve burns.** A reserve is now a sequence of burns, each at the Isp of its operating condition
(S-05 table in DECISIONS). The reserve factor becomes k_r = exp(sum_i dv_i / (Isp_i g0)) - 1. The
stage formula is otherwise unchanged.

**Ascent Isp.** The booster's ascent Isp of 325.5 s stays in the sizing only as a preliminary
approximation, and is labelled so wherever it appears. For a fixed nozzle at constant mass flow,
F = F_vac - p_a A_e, so

    Isp(p_a) = Isp_vac - (Isp_vac - Isp_SL) p_a / 101325 Pa

(`isp_at_pressure`; nozzle flow separation is not modelled). The ascent phase uses this formula.
The 325.5 s mean equals Isp at half sea-level pressure.

**Revised result** (it supersedes the table, the lunar profiles and the sensitivities above):

| | Booster | Spacecraft |
| --- | --- | --- |
| Ascent dv | 3822 m/s | 5154 m/s |
| Propellant (all) | 2115.5 t | 484.3 t |
| of it reserve | 99.3 t | 3.3 t |
| Dry mass | 135.0 t | 53.8 t |
| Stage gross | 2250.5 t | 538.1 t |

**Liftoff mass 2888.7 t** (was 2865.4 t).

**Lunar profiles (revised):**
- P3 with no payload: needs 78.2 t and arrives with 78.7 t, so 0 tankers (margin 0.5 t).
- P3 with 10 t: needs 92.7 t, arrives with 71.2 t, 1 tanker.
- P4 with 10 t: needs 184.7 t, 2 tankers.
The tanker counts are unchanged in every case.

**Sensitivities (new ones):**
- Booster landing dv, 300 to 500 m/s: 2851 to 2928 t.
- Spacecraft sea-level Isp, 320 to 340 s: 2891 to 2886 t.
- Spacecraft landing dv, 75 to 300 m/s: 2847 to 2977 t.
The ranges of the other sensitivities are as before, shifted by about +20 t.

**Tests:** now 11, with two added.
- Isp against ambient pressure.
- Every burn's condition and Isp, the S-05 totals, and the burn list in the vehicle file.
The rocket-equation test flies the reserve burns in order.

**Mutations:** two more, both detected:
- the booster's landing at vacuum Isp;
- only the first reserve burn counted.

## 35. Phase 18: ascent to orbit (decisions E3, S-06, S-07, P17-01, P18-01 to P18-07)

`src/orbit/ascent.{hpp,cpp}` (CLI `vtvl_orbit ascent`) is the production model.
`python/vtvl/ascent.py` is an independent reference: written from this section, never calling
the C++. The vehicle is the sized one, read from `config/vehicles/expansion_sized.toml`. The C++
program has no built-in vehicle: its masses are required arguments, and
`vtvl.ascent.cpp_args` builds them from the file.

### Frames, units, state

- **Frame:** SI units throughout. Earth-centred inertial (ECI), equal to ECEF at t = 0 (pad at
  longitude 0, geodetic latitude 28.5 deg, height 0, WGS 84). The Earth turns at
  omega_E = 7.292115e-5 rad/s about z.
- **State:** y = (r, v, m, I_dv, L_g, L_d, L_s), 11 numbers. The last four are integrals: ideal
  dv and the gravity, drag and steering losses.

### Equations of motion

    r'' = g_J2(r) + (F/m) u + a_D,   a_D = -rho |v_rel| v_rel Cd(M) A / (2 m),   v_rel = v - omega_E z x r
    m'  = -tau mdot_max,   F = tau mdot_max g0 Isp(p),   Isp(p) = Isp_vac - (Isp_vac - Isp_SL) p / 101325

- **Gravity:** g_J2 is the G1 model (section 27).
- **Atmosphere:** p, rho and the speed of sound a come from USSA-1976 at the geodetic altitude,
  vacuum above 86 km. M = |v_rel| / a.
- **Isp(p) (P17-01):** for a fixed nozzle at constant mass flow, F = F_vac - p A_e. Flow
  separation is not modelled.

### Thrust and throttle (S-06)

- **Booster:** mdot_max = 1.4 m_liftoff / Isp_SL, i.e. thrust-to-weight 1.4 on the pad.
- **Spacecraft:** mdot_max = 0.9 (m_ship + m_payload) / Isp_vac, i.e. 0.9 at ignition in vacuum.
- **Throttle:** tau = min(1, 4 g0 m / F_full), so the thrust acceleration never exceeds 4 g0.
  The limit is on thrust acceleration, not sensed acceleration (P18-04), and no minimum throttle
  is modelled (P18-04).

### Drag (S-07, LABELLED PLACEHOLDER)

Cd(M) is piecewise linear in Mach from a table and clamped at its ends. The default is a
constant 0.5; the reference area is that of a 9 m diameter. No sourced curve exists yet, so the
table is the hook for one: `--cd-table M:CD,...` in the CLI, `cd_mach` in both codes.

### Guidance (P18-02, P18-03)

1. **Vertical rise:** along the pad's geodetic vertical (fixed in ECEF) until |v_rel| = 50 m/s.
2. **Pitch-over:** thrust held at the kick angle delta from that vertical, toward the launch
   azimuth, until the angle between v_rel and the vertical reaches delta.
3. **Gravity turn:** thrust along v_rel (zero angle of attack) until m = booster dry + booster
   reserve + spacecraft stack.
4. **Staging:** the booster's mass is removed, then a 3 s coast.
5. **Spacecraft:** tan(theta) = a + b tau and a constant yaw psi, with
   u = cos(theta) [cos(psi) e_h + sin(psi) n] + sin(theta) r_hat. Here n = (r x v)/|r x v| and
   e_h = n x r_hat. Cutoff is at tau = t_cut.

**Launch azimuth.** sin Az_i = cos(i) / cos(phi_c) at the pad's geocentric latitude phi_c
(northbound). It is rotated to the Earth-relative frame:
tan Az = (v_orb sin Az_i - v_eq) / (v_orb cos Az_i), with v_orb the target circular speed. The
spacecraft's yaw removes what is left.

**Target.** Circular, radius R_E + 200 km = 6,578,137 m (as in the sizing), inclination 28.5 deg,
ascending node free.

**Solution.**
- Newton with a damped, finite-difference Jacobian on (a, b, psi, t_cut) drives the cutoff errors
  below the tolerances: radius 0.1 m, flight-path angle 1e-6 deg, speed 1e-4 m/s, inclination
  1e-6 deg.
- The kick angle maximises the spacecraft's propellant left beyond its reserve. The C++ uses a
  grid from 1 to 6 deg, then golden section to 1e-4 deg. The Python scans from 6 deg down, then
  uses Brent. Different searches, same answer.
- A trial burn longer than the propellant allows is refused before it is flown, and running dry
  mid-burn ends the flight with an error.

### Losses (AV-3)

Along the inertial velocity direction v_hat:

    L_g = int -g.v_hat dt,   L_d = int -a_D.v_hat dt,   L_s = int (F/m)(1 - u.v_hat) dt

and therefore, exactly, I_dv - (L_g + L_d + L_s) = |v_cutoff| - |v_pad|, with
|v_pad| = omega_E rho_pad. This is the same split as the sizing's
dv = v_circ - v_rot + losses (S-04), so L_g + L_d + L_s is directly comparable with its 1600 m/s.
The steering loss includes turning the pad's eastward 409 m/s during the vertical rise.

### Numerical method

- **Integrator:** DOP853 (section 27) with rtol 1e-10 and atol 1e-6, in 1 s intervals.
- **Phase ends:** bracketed at the interval ends and located to 1e-10 s by the Illinois method,
  re-integrating from the interval start.
- **Max-q:** each phase's largest sampled q is refined by golden section between its neighbours.
- **Reference:** the Python uses SciPy's `solve_ivp` (DOP853, same tolerances) with its own event
  location, and refines max-q with Brent on the dense solution.

### Results (sized vehicle, S-01 to S-07)

| Quantity | Value |
| --- | --- |
| Kick angle | 3.16 deg |
| Vertical rise | 0 to 11.6 s |
| Pitch-over ends | 16.8 s |
| Booster burnout | 157.3 s, 73 km |
| Spacecraft ignition | 160.3 s |
| Cutoff | 468.3 s |
| Max-q | 38.6 kPa at Mach 1.5 (64 s) |
| Acceleration limit | reached late in the booster burn (throttled) |
| Orbit errors | under 1 cm, 1e-7 deg, 1e-4 m/s, 1e-9 deg |
| **Spacecraft propellant beyond its 3.3 t reserve** | **9.26 t** |
| Losses | gravity 869, drag 31, steering 588, total **1488 m/s** (sizing assumed 1600) |

**Exit gates:**
- AV-1 (orbit reached): passed.
- AV-2 (sized propellant suffices): passed, 9.26 t to spare.
- AV-3: the sizing's 1600 m/s is about 7 % conservative for these assumptions.

### Sensitivity (each changed alone, guidance re-solved)

| Case | Kick (deg) | Margin (t) | Gravity | Drag | Steering | Total (m/s) | Max-q (kPa) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| nominal | 3.16 | 9.26 | 869 | 31 | 588 | 1488 | 38.6 |
| booster T/W 1.3 | 1.90 | 3.43 | 914 | 26 | 677 | 1618 | 31.9 |
| booster T/W 1.5 | 4.79 | 13.94 | 831 | 36 | 520 | 1387 | 46.0 |
| spacecraft T/W 0.8 | 3.13 | 7.54 | 883 | 31 | 613 | 1527 | 38.4 |
| spacecraft T/W 1.0 | 3.17 | 10.03 | 862 | 31 | 579 | 1472 | 38.6 |
| limit 3.5 g | 3.13 | 8.67 | 878 | 30 | 593 | 1502 | 38.4 |
| limit 5 g | 3.18 | 9.55 | 865 | 31 | 586 | 1482 | 38.6 |
| diameter 8 m | 3.21 | 9.78 | 867 | 25 | 586 | 1477 | 39.0 |
| diameter 10 m | 3.11 | 8.69 | 872 | 38 | 591 | 1501 | 38.1 |
| Cd 0.3 | 3.25 | 10.26 | 864 | 19 | 583 | 1467 | 39.4 |
| Cd 0.8 | 3.03 | 7.81 | 876 | 48 | 596 | 1520 | 37.4 |

- Every case reaches orbit.
- A booster thrust-to-weight of 1.3 is the only case where the losses exceed the sizing's
  1600 m/s; it still reaches orbit with 3.4 t to spare.
- Drag is small for a vehicle this heavy, so the drag placeholder moves the margin by only about
  ±1.5 t.

### Verification

**C++ (`tests/unit/test_phase18_ascent.cpp`, 12 tests):**
- Isp against pressure.
- The Cd table, and refusal of bad vehicles.
- Phase ends exactly on their events, and the burnout and staging masses.
- The loss identity (to 1e-4 m/s).
- The rocket equation for the spacecraft burn at constant Isp.
- The throttle holding 4 g.
- The booster's Isp going from 311 to 340 s.
- The solved ascent reaching orbit, with a margin that falls half a degree either side of the
  kick.
- Higher spacecraft thrust solving and leaving more.
- Determinism, and running dry being reported.

**Python (`python/tests/test_ascent.py`, 9 tests):**
- The reference on its own: the USSA-1976 layer pressures against the published table, Isp, the
  vehicle file, and the loss identity.
- Same steering, two codes:
  - event times within 1e-6 s;
  - burnout and cutoff positions within 1 m (measured 3 cm);
  - velocities within 1 mm/s;
  - masses within 1 g;
  - losses within 1 mm/s;
  - margin within 1 kg;
  - max-q within 1e-5 relative.
- The Python reference, flying the C++ steering, reaches the target orbit, and its own Newton
  solution from a different first guess finds the same steering.
- (slow) The Python's own kick search finds the same angle (within 0.01 deg) and margin (within
  1 kg).
- The CLI refuses a run without a vehicle, writes CSV telemetry in phase order, and is
  reproducible.
- The drag-placeholder sweep.

**Mutations:** six deliberate bugs in the C++, each caught by the cross-checks:
- Isp always at vacuum;
- the drag sign flipped;
- no throttle limit;
- the steering-loss sign flipped;
- the yaw sign flipped;
- no Earth rotation in the air velocity.

A missing or stale `vtvl_orbit` FAILS these tests (conftest `require_exe`); it never skips them.

### Limitations

- Point mass: no attitude dynamics, no angle-of-attack limits beyond the gravity turn's zero.
- No engine-out cases, no wind.
- Drag is a placeholder, and nozzle flow separation is not modelled.
- The booster's return (boost-back, entry, landing) is not flown here; its reserve is carried.
- The upper atmosphere above 86 km is vacuum: the booster stages at 73 km, so this barely
  matters.
- The 4 g limit is on thrust acceleration; drag would add to the sensed load during the booster
  burn, by under 0.01 g near burnout.

## 36. Phase 18b: ascent revised after review (P18-02, P18-03, P18-04, P18-06 changed; P18-08 to P18-11)

This section revises section 35 where they differ. The scenario values live in
`config/ascent/expansion_ascent.toml`, which is hand-maintained. `python/vtvl/ascent.py` reads
it and passes every value to `vtvl_orbit ascent` (P18-07).

### Staging as explicit events (P18-02, P18-08)

1. **MECO:** the booster's ascent propellant is used (event on the mass, as before).
2. **Separation:** at MECO + separation_delay (0 s). The stages part with relative speed
   separation_dv = 1 m/s (UNRESOLVED) along the vehicle axis, taken as v_rel at zero angle of
   attack. Momentum is conserved:
   - spacecraft dv = +separation_dv m_b / (m_s + m_b);
   - booster dv = -separation_dv m_s / (m_s + m_b);
   - m_b = booster dry + return reserve.

   From here the booster is flown as its own point mass, with the same drag model, coasting. The
   change of the spacecraft's |v| is added to its ideal-dv integral, so the loss identity stays
   exact.
3. **Planned ignition:** at MECO + staging_coast (3 s, preliminary).
4. **Ignition** needs both:
   - the stages at least min_clearance = 2 m apart (centre to centre, UNRESOLVED);
   - the dynamic pressure at most ignition_max_q = 1 kPa (UNRESOLVED).

   If either fails at the planned time, the spacecraft keeps coasting (phase "ignition-wait"),
   and ignition is the first moment both hold. This is an event, located to 1e-10 s on
   max((d_min - d)/max(d_min, 1 m), (q - q_max)/q_max). If the conditions do not hold within
   max_ignition_wait = 10 s, the flight fails with both values in the message. Ignition is never
   forced.

**Nominal flight:**
- MECO at 157.25 s, and separation at the same moment.
- Ignition at 160.25 s, on time: clearance 3.07 m, q 137 Pa.

### Throttle range and limits (P18-04)

- **Throttle law:** tau = clamp(4 g0 m / F_full, throttle_min, throttle_max), with
  throttle_min = 0.40 (UNRESOLVED engine assumption) and throttle_max = 1.0.
- **Thrust-to-weight:** S-06's values are at throttle 1, so throttle_max < 1 lowers the liftoff
  thrust. Fewer than 1 g at full throttle is refused.
- **Shortfalls are reported:** if the clamp stops the throttle from holding 4 g, the flight
  completes and records the violation.
- **Dynamic-pressure limit:** q_limit is optional (S-06: none) and is checked, not flown to. No
  throttle bucket is modelled, so a binding q limit is reported as a violation.

The nominal booster throttles down to 0.789 at MECO. Measured feasibility against the minimum
throttle:

| throttle_min | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 | 0.9 |
| --- | --- | --- | --- | --- | --- | --- |
| feasible | yes | yes | yes | yes | no (4 g exceeded) | no |

### Kick search among feasible trajectories (P18-03, P18-09)

The kick angle is configurable: fixed (`--kick`) or searched (`--kick-range`). The default
search is deterministic:
1. A grid from 1 to 10 deg in 0.5 deg steps, each kick warm-started from the last converged one.
2. Continuation: a kick whose guidance failed is retried from a converged neighbour, sweeping up
   then down, until nothing changes.
3. Golden section to 1e-4 deg around the best feasible grid point.

**Feasibility.** A candidate is feasible if:
- the guidance converged to the AV-1 tolerances;
- no constraint is violated;
- the margin is at least zero.

Only feasible candidates compete. Every candidate is reported, with its reason if infeasible. If
none is feasible, the program says so and exits with status 1. A best grid kick on the edge of
the range is reported as a warning (widen the range).

**Nominal candidates:**

| Kicks (deg) | Outcome |
| --- | --- |
| 1 to 2 | the guidance does not converge |
| 2.5 to 3.5 | feasible |
| 4 to 6.5 | infeasible: staged too low, so q is still above 1 kPa 10 s after the planned ignition |
| 7 to 10 | the booster hits the ground |

Best: 3.162 deg, margin **9.27 t**.

**Failed flights stop (P18-10):**
- A trajectory that reaches the ground fails at that moment; it is never integrated on below it.
- Each 1 s interval may take at most 200,000 integration steps, so a runaway flight fails
  instead of crawling.

### Sensitivity to the preliminary trigger and coast (P18-02)

Each case is re-solved:

| Case | Best kick (deg) | Margin (t) |
| --- | --- | --- |
| trigger 30 m/s | 1.11 | 9.28 |
| trigger 50 m/s (nominal) | 3.16 | 9.27 |
| trigger 80 m/s | 7.69 | 9.24 |
| coast 1 s | 3.17 | 9.39 |
| coast 3 s (nominal) | 3.16 | 9.27 |
| coast 6 s | 3.15 | 8.94 |

- **Trigger:** with the kick re-chosen, the margin hardly depends on it. At 30 m/s the best grid
  kick is on the range's 1 deg edge, which is reported as a warning.
- **Coast:** a longer unpowered coast costs about 0.12 t per second. At 1 s, ignition waits
  about 1 s more for the 2 m clearance.

### Exit gates (P18-06)

Each gate has a measurable pass condition, a failure condition, its tests and its level:
- **unit:** one function or property, in C++;
- **integration:** the solved flight through the CLI or `solve`;
- **independent validation:** the separately written Python reference agrees.

The program evaluates the gates from its own flight (`evaluate_gates`, JSON "gates"). The Python
evaluates them separately (`ascent.gates`). **The phase is verified only when all three gates
pass in both codes AND the full-validation run (`ctest` all labels, `pytest --full`) passes on
Windows and in CI.** A completed simulation, or a passing fast run, is not verification.

#### AV-1: orbit insertion

- **Pass:** at cutoff, all four of:
  - |r - (R_E + 200 km)| <= 0.1 m;
  - |flight-path angle| <= 1e-6 deg;
  - |v - v_circ| <= 1e-4 m/s;
  - |i - 28.5 deg| <= 1e-6 deg.
- **Expected behaviour:** a continuous climb to 200 km; the spacecraft's pitch falls through
  zero; the mass is above the empty mass at cutoff.
- **Fails if:** the guidance does not converge, the flight fails (ground, depletion, ignition
  conditions), or any tolerance is exceeded.
- **Tests:**
  - unit: `PhasesEndExactlyOnTheirEvents`, `SpacecraftBurnFollowsTheRocketEquationInVacuumIsp`;
  - integration: `SizedVehicleReachesTheTargetOrbitWithPropellantToSpare`,
    `ExitGatesAreMeasuredNotAssumed`;
  - independent validation: `test_python_confirms_the_cpp_guidance_solution` (the Python, flying
    the C++ steering, reaches the orbit within 1 m, 1e-5 deg, 1e-2 m/s and 1e-6 deg, and finds
    the same steering itself) and `test_gates_agree_between_the_codes`.

#### AV-2: the sized vehicle, within every constraint

- **Pass:** AV-1 passes, and all of:
  - the spacecraft's propellant at cutoff is at least its 3.3 t reserve (margin >= 0);
  - the thrust acceleration is <= 4 g at every sample and event;
  - the throttle stays within [0.40, 1.00];
  - q <= q_limit, if one is set;
  - ignition happened with clearance >= 2 m and q <= 1 kPa.
- **Expected behaviour:**
  - the booster's Isp rises from 311 to 340 s;
  - the 4 g limit is reached late in the booster burn and held by throttling;
  - momentum is conserved at separation;
  - more spacecraft thrust gives more margin, and a longer coast gives less.
- **Fails if:** any of the above is not met. Every violation is listed.
- **Tests:**
  - unit: `ThrottleHoldsTheAccelerationLimit`, `ThrottleRangeIsHonouredAndShortfallsAreReported`,
    `SeparationConservesMomentumAndPartsTheStages`,
    `IgnitionWaitsForItsConditionsAndIsNeverForced`, `TooLittlePropellantIsReportedNotHidden`;
  - integration: `EveryCandidateIsReportedAndOnlyFeasibleOnesWin`, and the full tests
    `Full_MinimumThrottleSweep`, `Full_PitchOverTriggerAndStagingCoastSensitivity`,
    `Full_MoreSpacecraftThrustSolvesAndLeavesMore`;
  - independent validation: `test_cpp_and_python_fly_the_same_trajectory`,
    `test_separation_conserves_momentum_in_both_codes`,
    `test_ignition_waits_for_its_conditions_in_both_codes`,
    `test_throttle_shortfall_is_reported_by_both_codes`,
    `test_infeasible_searches_are_reported_not_hidden`, the full
    `test_pitchover_and_coast_sensitivity_in_both_codes`, and
    `test_python_finds_the_same_kick_angle_independently`.
- **Tolerances between the codes:**
  - events within 1e-6 s;
  - positions within 1 m (measured 2 cm);
  - velocities within 1 mm/s;
  - masses within 1 g;
  - margin within 1 kg;
  - clearance within 1e-6 m;
  - max-q within 1e-5 relative;
  - thrust acceleration within 1e-9 g;
  - minimum throttle within 1e-6.

#### AV-3: loss accounting, and the sizing's assumption

- **Pass:** AV-1 passes, and all of:
  - |ideal dv - (gravity + drag + steering) - (|v_cutoff| - |v_pad|)| <= 1e-4 m/s;
  - gravity loss > 0, drag loss >= 0, steering loss >= 0;
  - total flown losses <= the sizing's S-04 (1600 m/s).
- **Expected behaviour:** gravity is the largest loss; drag is small for this heavy vehicle;
  steering includes turning the pad's 409 m/s.
- **Fails if:** the identity does not close (an accounting error), or the flown losses exceed
  S-04 (the sizing is then not conservative and must be redone). AV-3 cannot pass without the
  sizing's value (`--sizing-losses`).
- **Tests:**
  - unit: `LossesAddUpToTheSpeedGained`;
  - integration: `ExitGatesAreMeasuredNotAssumed` (fails at an assumed 1400 m/s);
  - independent validation: the losses compared within 1 mm/s in
    `test_cpp_and_python_fly_the_same_trajectory`, the identity in the reference
    (`test_reference_losses_add_up...`), and `test_gates_agree_between_the_codes` (both fail at
    1400 m/s).

**Status in this workspace (Linux, gcc and clang):** all three gates pass in both codes for the
nominal scenario: AV-1 to 6 mm, AV-2 with 9.27 t of margin, AV-3 at 1488 m/s against 1600. The
full run passes. The gates are not yet confirmed on the Windows laptop or in CI.

**Mutations (18b):** six more deliberate bugs, each caught by the fast Python tests:
- the momentum split wrong;
- ignition forced;
- the minimum throttle ignored;
- an acceleration violation not reported;
- an infeasible candidate accepted;
- AV-3 ignoring the sizing.

## 37. Phase 18c: approved P18-06, P18-10 and P18-11 implemented

The specification is `docs/specs/P18_06_10_11_REVISION.md`, approved 2026-11-25. This section
records what was built and measured. **The validated nominal result is unchanged bit for bit:**
kick 3.1620727361260257 deg, margin 9,274.183551168724 kg, losses 1,488.4163189526232 m/s,
max-q 38,565.33351324778 Pa.

### Exit gates (P18-06)

**Library:** `evaluate_gates` returns a `GateReport`:
- **AV-1:** the four insertion errors, defined in specification 2.1, with tolerances times
  `tolerance_scale`.
- **AV-2:** the eight constraints C1 to C8, each with its measured value, limit, applicability
  and result.
- **AV-3:** the loss identity and its sign checks.
- **Allowance finding:** WITHIN, EXCEEDS or NOT_GIVEN, with the ratio.
- **Orbit:** the osculating perigee and apogee altitudes.

**The CLI** prints all of these, and its exit status is 0 only when all three gates pass.

**Nominal flight:**
- every constraint passes, and C2 is not applicable (no q limit);
- losses are 0.930 of the 1600 m/s allowance (WITHIN);
- the osculating perigee is at 199,999.93 m and the apogee at 200,000.0004 m. This is the J2
  eccentricity, at the insertion tolerances.

**Peaks:** the largest thrust acceleration is now refined between samples, as max-q was.

### Ground contact, step limit and termination record (P18-10)

**Ground contact:**
- **Event:** h - h_ref = 0, with h the geodetic height of the centre of mass. The terrain is the
  WGS 84 ellipsoid (stand-in), and h_ref = 0 m (UNRESOLVED placeholder).
- **Location:** found in every interval by the Illinois method to 1e-10 s, and the state there is
  re-integrated.
- **Armed** in the pitch-over, gravity turn, coast, ignition wait and spacecraft phases; not in the
  vertical rise from the pad, and never in a landing phase (`ground_rule_applies`).
- **Already below when armed:** the flight ends at once.

**Termination reasons.** Every flight ends with exactly one, recorded with the time, phase,
state, height and integration counts (accepted, rejected, right-hand-side evaluations):
- CUTOFF;
- GROUND_IMPACT;
- STEP_LIMIT_EXCEEDED;
- PROPELLANT_DEPLETED;
- IGNITION_CONDITIONS_NOT_MET;
- PHASE_EVENT_NOT_REACHED, which also covers the booster using its ascent propellant before the
  vertical rise or pitch-over ends;
- INTEGRATION_FAILED (any other integrator failure; not expected);
- INVALID_INPUT.

**Step limit:** ceil(200,000 dt) per integration, at least 3. The nominal flight uses about 3.5
accepted steps per second.

### Scenario configuration (P18-11)

**The scenario file:** `config/ascent/expansion_ascent.toml` gained the tables `[safety]`
(ground_ref_offset_m, max_steps_per_second) and `[numerics]` (rtol, atol, sample_s,
tolerance_scale), so every value the C++ uses has one documented source.

**Python** (`validate_scenario`):
- every key is required;
- unknown tables and keys are refused, and a wrong unit suffix is named with the expected key;
- values are range-checked;
- consistency is checked: the throttle range, liftoff thrust, the kick range, coast against
  separation, and the Cd table.

The dataclasses have no defaults.

**C++:**
- every scenario option is required, and a missing one is refused by name;
- the C++ validates the inputs itself;
- invalid input gives INVALID_INPUT, on stderr and as JSON;
- the model switches need `--test-model`.

The library's struct defaults equal the scenario file, which a test checks.

**Effective configuration:** 43 sorted `key=value` lines, values in "%.17g". The C++ and the
Python each compute the SHA-256, the C++ with `src/core/sha256.hpp`, checked against the FIPS
180-4 vectors. The two hashes are equal. The source files' SHA-256s are recorded as provenance.

**One clarification from the specification:** values are written in "%.17g", which both
languages produce identically, rather than as the "shortest round-trip". Both forms round-trip
exactly.

### Verification added

**C++** (`tests/unit/test_phase18c_config.cpp`, 12 tests, one of them full):
- SHA-256 vectors, including the padding boundaries;
- the defaults against the file;
- canonical text and hash;
- library validation;
- contact located between samples at h = h_ref to 1e-6 m, and earlier for h_ref = 100 m;
- arming and the boundaries just below and above;
- the landing exemption;
- the step limit;
- every termination reason produced.

**L4 analytical:**
- a gravity-free vacuum burn: rocket equation to 1e-9 and zero losses;
- a vertical vacuum burn: no steering loss, and the identity closes;
- after insertion, a two-body coast for one period stays within 1 m of circular and matches Kepler
  propagation to 1 mm.

**L5:** rtol 1e-8 to 1e-12, sample 0.5 and 2 s, and tolerance scale 0.1 and 10 change the margin by
under 1 kg, the losses by under 0.01 m/s, and the peaks by under 1e-6 relative.

**Existing tests updated:** `ExitGatesAreMeasuredNotAssumed` now checks the report: an allowance of
1400 m/s gives EXCEEDS with AV-3 passing, and a broken identity fails AV-3.

**Python** (`tests/test_ascent_config.py`):
- the schema: each of the 28 fields missing, unknown keys and wrong suffixes, 23 range cases,
  7 inconsistencies;
- no defaults;
- each of the 27 required CLI options missing;
- the C++ validating its own inputs;
- the model switches needing test mode;
- the hash agreeing and following a change;
- provenance;
- GROUND_IMPACT found by both codes at the same time (1e-6 s) and position (1 m), also with
  h_ref = 100 m;
- STEP_LIMIT_EXCEEDED with its counts;
- the unchanged baseline.

**`test_ascent.py`:** the gates test now checks the WITHIN and EXCEEDS findings in both codes.

**Verification level reached here:** L1 to L5 on Linux (gcc and clang). L6 (the Windows full run
and CI) is still to be done. No level establishes physical validity (specification section 1).

## 38. Phase 19: booster return to the launch site, 3-DoF (H1, H2, S-08, P19-01 to P19-10)

Code: `src/orbit/recovery.hpp/.cpp`, `vtvl_orbit recover`; independent reference
`python/vtvl/recovery.py`; studies `python/vtvl/recovery_sweeps.py`; scenario
`config/recovery/expansion_recovery.toml`. **All geometry is hypothetical test geometry
(UNRESOLVED). Reaching the approach gate is NOT tower capture.**

### Dynamics

Point mass in ECI (ECI = ECEF at t = 0, as the ascent), state y = (r, v, m, ideal dv):

    r'' = g_J2(r) + (F/m) u - rho |v_rel| v_rel Cd A / (2 m),   v_rel = v - omega_E z x r
    m'  = -F / (g0 Isp(p)),    Isp(p) = Isp_vac - (Isp_vac - Isp_SL) p / 101325

USSA-1976 (vacuum above 86 km); Cd = 1.0, A = pi 9^2 / 4 (S-08 / H2 placeholders). Thrust:
F_avail = fraction x (liftoff-rated thrust / (g0 Isp_SL)) x g0 Isp(p); the liftoff-rated thrust is
**computed** as booster_tw x liftoff mass x g0 = 39.66 MN (sized vehicle), never typed in. Throttle
tau = clamp(a_cmd m / F_avail, 0.40, 1.0), then F <= 4 g x m (P19-09). Mass flow stops at the dry
mass (the event is located to 1e-9 s and the flight reports PROPELLANT_DEPLETED). DOP853, rtol 1e-9,
atol 1e-6, step limit 2e5 per second.

*Added 2026-11-27 (Phase 22, E4-A1-G1):* every `vtvl_orbit recover` result, including an
INTEGRATION_FAILED one, carries a `numerical` block with the settings actually used: integrator
(DOP853), rtol, atol, maximum steps per second, and the event-location method and tolerance
(bisection on re-integration, `kEventLocationTolerance` = 1e-9 s, for depletion, ground and the
reserve floor). Output only: 31 recovery runs (descent, zone, launch-site and downrange nominal
cases) gave identical results and command records before and after (Linux GCC). Tests:
`Phase19Config.EventLocationToleranceIsTheDocumentedValue`,
`test_output_reports_the_effective_solver_settings` (both configuration files, with and without
overrides). The boostback cut-off's golden-section search (1e-6 s) is a guidance tolerance, not an
integration event, and is not in the block. No event-location accuracy test or convergence study
exists for the recovery (E4-A1-G2, G3: deferred to Phase 25).

### Frames and transforms (S-08)

- ECI -> ECEF: r_ECEF = R_z(-omega_E t) r_ECI; ground-relative velocity
  w_ECEF = R_z(-omega_E t) (v - omega_E z x r).
- WGS 84 geodetic <-> ECEF: `frames.hpp` (C++, fixed-point); Bowring + 3 refinements (Python,
  independent).
- Pad ENU: origin at the pad on the ellipsoid (28.5 deg N, lon 0, h 0); e = (-sin lon, cos lon, 0),
  u = geodetic up, n = u x e.
- Tower frame: ENU at the ellipsoid point below pad ENU (tower_e, tower_n, 0) = (0, 500, 0); the
  approach gate is the point 200 m above it (geodetic height), on the tower axis. Gate errors and
  ground-relative velocities are expressed in this frame.
- Zone: the circle of radius 1000 m about the ellipsoid point below pad ENU (5000, 0), distances in
  its local horizontal plane. Keep-out: horizontal distance from the tower axis >= 2000 m at any
  height (P19-07), measured along chords between samples so a sampled trajectory cannot step over it.
- Impact: geodetic height 0 (P19-10).

Regression tests: pad on the ellipsoid against the closed-form WGS 84 point; right-handed ENU; tower
and zone where the site says (curvature: the zone's pad-ENU east is 1.5 mm short of 5000 m); a
quarter turn maps ECI +x to ECEF -y; one sidereal day returns the frame; a point at rest on the Earth
has zero ground velocity at any time; a due-east ground velocity at the pad appears along e.

### Guidance (what it is, and its limits)

| Phase | Method | Horizon / solver | Update | Tolerances |
| --- | --- | --- | --- | --- |
| Flip (P19-03) | turn toward the boostback aim at 10 deg/s, engines off | - | 0.1 s | engines on within 1 deg |
| Boostback (P19-04) | impact-point predictor-corrector: Newton step on the predicted impact through a finite-difference 2x2 Jacobian (1 m/s perturbations of the inertial velocity along local east and north); thrust along that horizontal direction | ballistic prediction with J2 + drag to h = 0, up to 2000 s | 0.1 s (3 predictions per step) | cut-off when the predicted miss is <= 50 m or passes its minimum; the minimum inside the last step is located by golden section to 1e-6 s |
| Coast | engines first (attitude retrograde to v_rel) | - | 0.1 s | entry interface at 70 km, descending |
| Entry burn (P19-02) | retrograde, 30 % subset | predicted peak q and heating | 0.1 s | until both predicted peaks are within 60 kPa and 1 MW/m^2 |
| Landing (P19-05) | ZEM/ZEV in the tower frame, a = 6 ZEM / t_go^2 - 2 ZEV / t_go, flat local effective gravity; t_go at ignition = ground speed / (0.8 F_avail / m - g) | ignition candidates every 0.5 s of the descent, each flown in full by prediction | 0.1 s | the gate criteria; the feasible candidate with the most propellant left |
| Abort (P19-06) | impact-point burn (30 % subset) toward the zone centre, then ballistic | as boostback | 0.1 s | until the predicted impact is within 0.5 R or the propellant is gone |

Phase gates (P19-01): at separation, after the boostback and at the entry interface the whole
remaining guided flight is **predicted**; at the landing-ignition plan every candidate is flown (same dynamics, no abort); if it does
not reach the approach gate within every criterion the booster aborts, and the reason and state are
recorded (`predicted` in the JSON). An abort succeeds (ABORT_IN_ZONE) only if the predicted impact
and the actual impact are both inside the zone and neither the predicted nor the flown abort
trajectory enters the keep-out; otherwise ABORT_FAILED, with the distances. Executing an abort is not
arriving in the zone.

**Limitations (not optimal; not claimed to be).** The boostback burns horizontally only (no
lofting); the landing guidance assumes flat gravity and no drag (feedback corrects them); the
ignition search is a grid, not an optimiser; the turn is a rate limit on a point mass (no attitude
dynamics, no gimbal, no grid fins, no capture: deferred to 6-DoF); aerodynamics are a constant Cd.

### Results (Linux, gcc; the sized vehicle, the nominal ascent's separation state)

Booster at separation: t = 157.25 s, 234.3 t (135.0 t dry + 99.3 t reserve), ~3.1 km/s inertial.

- **The approved return is infeasible, and is reported so.** The separation phase gate predicts the
  boostback running dry after 46.8 s of burning (99.26 t, ideal dv 1837 m/s, 4 g-limited) with the
  impact still 391.5 km from the tower. The booster aborts at separation; the abort burn also runs
  dry; impact 386.5 km from the zone centre: **ABORT_FAILED**. Flown peak q 153 kPa (limit 60 kPa,
  margin -93 kPa); no propellant was left for an entry burn.
- **The approved landing thrust cannot hover.** 3 % of 39.66 MN = 1.19 MN (sea level); at the dry
  mass T/W = 0.90. No landing ignition reaches the gate; the descent studies below find the landing
  first feasible between 6 % and 8 % (T/W at dry mass 1.8 to 2.4) in the synthetic case.
- **More propellant alone does not make this return feasible with this guidance** (analysis,
  `--no-abort`, separation state held fixed, the ascent NOT re-flown with the heavier booster): extra
  150 t -> boostback-end impact 114.5 km from the tower; 300 t -> 16.7 km; 450 t -> 17.2 km;
  600 t -> 80.8 km. The long horizontal-only burn of a heavier booster sinks into the atmosphere;
  the boostback fraction does not help (30 % already exceeds the 4 g cap at these masses: 0.6 and
  1.0 give the same flight). The ascent margin is 9.27 t, so the vehicle could not carry such
  propellant anyway.
- **Synthetic descent** (6 km above the tower, 300 m east, -220 m/s, 25 t propellant; hypothetical)
  with 10 % landing thrust: GATE_REACHED, margins 4.99 m, 3.95 m, 1.97 m/s, 2.35 m/s; 18.2 t used.

Sensitivity (`python -m vtvl.recovery_sweeps --out DIR --mission`; one value changed at a time):

| Study | Values | Finding |
| --- | --- | --- |
| landing fraction | 0.03 to 0.15 | gate missed up to 0.06; reached from 0.08 (margins shown in the report) |
| minimum throttle (landing 10 %) | 0.2 to 0.8 | reached at 0.2 and 0.4; missed at 0.6 and 0.8 (cannot throttle down enough) |
| turn rate (landing 10 %) | 2 to 20 deg/s | no effect in the descent case (already retrograde) |
| gate tolerances (landing 10 %) | x0.1 to x2 | reached at every scale (0.5 m / 0.2 m/s at x0.1) |
| tower position (landing 10 %) | four positions | same result: the state is placed relative to the tower (frame consistency) |
| zone location (landing 3 %, abort from 5 km) | five zones | in zone at (5000, 0), (4000, 0), (3000, 0); fails at (5000, 3000) and (2500, 0) |
| boostback fraction (mission) | 0.3, 0.6, 1.0 | identical (4 g cap) |
| return propellant (mission) | +0 to +450 t | never reaches the tower (above) |

### Verification

- L1/L2 (C++, `test_phase19_recovery.cpp`, 11 tests): frames and Earth rotation, thrust law, the
  predictor, outcomes (gate reached with every margin, the 3 % landing aborting, abort in and out of
  the zone), the turn-rate limit on every logged segment, invalid input, library defaults equal to
  the scenario file.
- L3 (Python): replay of every C++ segment with the independent dynamics: end-state agreement
  2e-8 m (descent) and 1.3e-4 m (the 300 s mission flight); gate criteria re-evaluated from the
  replayed state agree to 1e-8; the Python predictor from the replayed boostback end agrees with the
  C++ prediction within 1 m.
- L4: a 1 km drop against sqrt(2h/g) (0.1 %).
None of this establishes physical validity: the vehicle, aerodynamics and engines are placeholders.

### 38b. P19-11 lofted boostback and P19-13 10 % landing thrust (approved 2026-11-25)

- **P19-13:** landing fraction 10 % (T/W 3.0 at the dry mass). The scenario default and the library
  default changed; the tests that need an infeasible landing (aborts) now set the former 3 %
  explicitly. The synthetic descent reaches the gate with the default configuration.
- **P19-11:** `guidance.boostback_vertical = 1` (default). The impact-point Newton step uses the
  inertial velocity along the booster's **local** geodetic east, north and up (the horizontal-only
  option, `= 0`, now also uses the local east and north instead of the pad's axes; this changed its
  numbers slightly from section 38), and takes the minimum-norm velocity change dv = J^T (J J^T)^-1 e.

Mission results (separation state from the nominal ascent; `--no-abort` rows are analysis):

| Boostback guidance | Return propellant | Result |
| --- | --- | --- |
| vertical (default) | 99.3 t (reserve) | runs dry; impact 344.2 km from the tower (horizontal-only: 397.7 km); abort -> ABORT_FAILED, 339 km from the zone |
| vertical | +150 t | runs dry; 292.3 km |
| vertical | +300 t, +450 t | **flies into the ground during the boostback** (peak q 408 and 550 kPa) |
| horizontal only | +150 t | runs dry; 99.5 km |
| horizontal only | +300 t | boostback reaches the tower (391 t used, ideal dv 4393 m/s); the entry burn then runs dry |
| horizontal only | +450 t | boostback complete (527 t); the entry burn runs dry |

**Finding:** the minimum-norm step is not a loft. It shortens the predicted range most cheaply by
thrusting **downward** (the thrust's up component stays near -0.85 for most of the burn), so with
enough propellant it drives the booster into the ground. With the reserve it gets 53 km closer than
horizontal-only, but neither returns. No return was feasible in any case; the closest analysis case
(horizontal only, +300 t, four times the reserve) completes the boostback but not the entry burn.

### 38c. P19-14 upward-only loft (approved 2026-11-26)

The vertical steering of P19-11 is constrained to upward or level: the minimum-norm change
dv = J^T (J J^T)^-1 e over local east, north and up is used when its up component is >= 0;
otherwise the constrained minimum-norm solution lies on the boundary up = 0, which is the
horizontal-only solution. `guidance.boostback_vertical = 1` (default) is now this loft; `0` is
horizontal only.

| Return propellant (analysis, `--no-abort`) | Upward-only loft | Horizontal only |
| --- | --- | --- |
| 99.3 t (reserve) | runs dry, 397.7 km from the tower (identical: the unconstrained step pointed down throughout, so the loft never engaged) | same |
| +150 t | runs dry, 83.9 km | runs dry, 99.5 km |
| +300 t | boostback complete with 372.8 t; entry burn runs dry (26.5 t) | boostback 391.2 t; entry burn runs dry (8.1 t) |
| +450 t | boostback 490.6 t; entry burn runs dry (58.6 t) | boostback 527.2 t; entry burn runs dry (22.1 t) |

The loft saves 18 to 37 t of boostback propellant when there is propellant to spare, and does
nothing with the actual reserve. **No case returns the booster**; with the nominal reserve the
approved profile still ends ABORT_FAILED (397.7 km from the tower). The nominal-mission result is the
same as horizontal-only.

## 39. Phase 20: downrange booster recovery, 3-DoF (P20-01 to P20-05)

Code: `recovery.hpp/.cpp` (`downrange_site`, `Environment`, the steered entry burn), `vtvl_orbit
recover --downrange UPRANGE` or `--downrange-site LAT LON ZONE_E ZONE_N`; Python reference
`python/vtvl/recovery.py` (`downrange_site`, `Environment`, `v_air`); studies
`python/vtvl/recovery_dispersions.py` and `recovery_sweeps.py --downrange-only`; scenario
`config/recovery/expansion_downrange.toml`, dispersions `config/recovery/downrange_dispersions.toml`.
**HYPOTHETICAL, UNRESOLVED. The natural impact is a simulation target, not a real-world landing
site. Reaching the approach gate is not capture.**

### Site and frames (P20-01, P20-03)

- Site: the natural impact of the separation state (no thrust, J2, USSA-1976, drag on v_rel, the
  NOMINAL atmosphere: a dispersed case never moves the site), at geodetic height 0. Its geodetic
  latitude and longitude define the site frame (local geodetic ENU), the gate (200 m above it) and
  the keep-out (2 km from its vertical axis).
- Abort zone: centre at the ellipsoid point below site-ENU (zone_e, zone_n) = -5000 m x (unit
  horizontal ground velocity at the natural impact), i.e. 5 km uprange (P20-I1); radius 1 km. The
  validation refuses a zone not wholly outside the keep-out (5 - 1 > 2 km here).
- Misses (impact to target) are measured in the target's own horizontal plane (a target 874 km
  away is not distorted by the pad's tangent plane; this also applies to the Phase 19 targets, a
  sub-metre change there).
- Current site (regression reference only): pad ENU (874.233 km E, 37.631 km N), 28.5443 deg N,
  8.9698 deg E; natural impact 476.8 s after liftoff; ground track azimuth 92.6 deg.

### Atmosphere as flown (P20-04)

rho = density_scale x rho_USSA; v_rel = v - omega x r - w, where w = wind_east e_local +
wind_north n_local below the ceiling (20 km) and zero above. The guidance predicts with the same
atmosphere (no estimator, P20-I6), so dispersion results are optimistic for the guidance.

### Entry burn (P20-02, P20-05)

Engines first from separation (no boostback; the flight starts at the coast). At the 70 km entry
interface, if the predicted flight exceeds the limits or misses the site by more than 50 m:
thrust u = the retrograde direction (-v_rel) turned toward the impact-correction direction (the
P19-14 upward-only Newton step) by at most 15 deg, rate-limited at 10 deg/s, every 0.1 s. Every 1 s
the landing plan (P19-05) is solved from the current state ("if cut off now"): its propellant is
the reserve. The burn stops:
- COMPLETE: predicted peak q <= 60 kPa, peak heating <= 1 MW/m^2 and predicted miss <= 50 m;
- INFEASIBLE: the reserve is reached first (the cut-off is located exactly at it, so the reserve
  is never used), or the air-relative velocity turns upward (P20-05);
- DEPLETED: the propellant runs out while no landing is feasible (no reserve to protect, P20-I5).
INFEASIBLE / DEPLETED are reported as such and trigger the abort to the zone (P19-01). The report
records the commanded and flown steering angles, the predicted miss and peaks at the start and the
end, the propellant used and the reserve.

### Results (Linux, gcc; the nominal separation state)

**No downrange recovery reaches the approach gate.** The entry-interface phase gate predicts: the
steered entry burn uses 79.6 t (ideal dv 1383 m/s) and reaches the 19.7 t landing reserve with the
predicted peak q still 114.7 kPa (limit 60 kPa, the binding constraint) and the predicted miss
904 m. The booster aborts; its impact is 485 m from the zone centre and its flown path never comes
within 4.5 km of the site (keep-out 2 km), BUT it flies through **424 kPa** (7 x the limit) with no
entry burn: ABORT_IN_ZONE, with "LIMITS EXCEEDED" in the reason. This is not a safe abort.

| Case (aborts on; the nominal site) | Outcome | Entry predicted at the interface | Flown peak q |
| --- | --- | --- | --- |
| nominal | ABORT_IN_ZONE | reserve reached: peak q 114.7 kPa, miss 904 m | 424 kPa |
| separation -20 m/s along track (shortfall) | ABORT_IN_ZONE | propellant ran out (no feasible landing to protect) | 435 kPa |
| separation +20 m/s (overshoot) | ABORT_IN_ZONE | reserve reached: 114.2 kPa, miss 333 m | 394 kPa |
| heating limit 0.2 MW/m^2 | ABORT_IN_ZONE | as nominal (heating is not binding) | 424 kPa |
| tilt limit 5 deg | ABORT_IN_ZONE | propellant ran out | 424 kPa |
| tilt limit 30 deg | ABORT_IN_ZONE | reserve reached: 114.8 kPa, miss 321 m | 424 kPa |
| miss tolerance 500 m | ABORT_IN_ZONE | reserve reached: 117.6 kPa, miss 1235 m | 424 kPa |
| miss tolerance 2000 m | ABORT_IN_ZONE | propellant ran out | 424 kPa |

**Dispersion study** (100 cases, seed 20261126, the approved moderate set; all cases included):
0 reached the gate; 100 aborted at the entry interface (93 predicted to reach the reserve first,
7 predicted to run out with no feasible landing); 100 ended in the zone (4.50 to 4.73 km from the
site) and **100 exceeded the q limit in flight** (354 to 554 kPa, median 417 kPa); none exceeded the
heating limit (330 to 405 kW/m^2). 100 cases are a study, not a certification.

**Finding:** with the 99.3 t reserve and the 30 % entry engines, the entry burn cannot bring the
predicted peak dynamic pressure down to 60 kPa while keeping the landing reserve; the miss
tolerance and the tilt limit are not the binding constraints.

### Verification

C++ `test_phase20_downrange.cpp` (5 tests: wind drift and ceiling, density, the site is its own
natural impact and the zone is 5 km uprange, the site ignores a dispersed atmosphere, inconsistent
geometry refused; Full_: the commanded tilt never exceeds 15 deg and an infeasible entry is reported).
Python `test_downrange.py`: files, sampling (reproducible, bounded, positive, zero dispersion =
nominal, wind convention), the Python site, the C++ site against the Python site (1e-7 deg), a
flight in wind and denser air replayed by the Python dynamics (1e-4 m); FULL: the mission flight
stops exactly at the landing reserve (1 kg), and a 3-case dispersion smoke run.

## 40. P21: recovery trade study (analysis only)

Spec: docs/specs/P21_RECOVERY_TRADE_STUDY.md (approved 2026-11-26). Driver
`python -m vtvl.recovery_trade`. **ANALYSIS, HYPOTHETICAL: the ascent is NOT re-flown; results bound
the need and are not a design; the guidance is the approved P19/P20 guidance, not an optimum.**
Feasible = with aborts off, the entry burn COMPLETE (or not needed) and GATE_REACHED.

Method note: the first run used bisection from a 700 t upper end and was invalid (feasibility is not
monotone: at 700 t the entry completed but the booster was too heavy for the landing thrust, T/W
0.78). It was replaced by a scan of 99.3, 150, 200, 250, 300, 350, 400 and 500 t.

### T1: propellant at separation x q limit (60, 80, 100, 120 kPa) x entry fraction (0.3, 0.5, 0.7)

**No feasible case on the grid** (96 flights). The failure modes, identical for all four q limits:

| Propellant | What fails | Predicted at the end of the entry burn |
| --- | --- | --- |
| 99.3 t (reserve) | the landing reserve is reached | peak q 115 kPa, miss 0.9 km |
| 150, 200 t | propellant runs out (no feasible landing to protect) | q 37 to 43 kPa, miss 14 to 35 km |
| 250 to 500 t | the burn turns the air-relative velocity upward (P20-05) | q 40 to 67 kPa, miss 9 to 39 km |

- From 150 t upward the entry burn meets 60 kPa (or nearly): **q is not the binding limit there; the
  miss is.** A retrograde entry burn shortens the range by tens of kilometres; the 15 deg steering
  tilt cannot win it back.
- 0.5 and 0.7 give identical flights: both are held at the 4 g cap (P19-09).
- The q limit only binds at the 99.3 t reserve, where the miss is small.

### T2: slower separation (99.3 t, 60 kPa, 30 %), the nominal site held

-100 to -500 m/s along the track: all PROPELLANT_DEPLETED, peak q 58 to 65 kPa, miss 37 to 177 km
(the slower booster falls short of the fixed site).

### Finding

With entry-burn-only steering, the cause of infeasibility is **the site definition (P20-01: the
no-burn natural impact)**, not the propellant or the q limit: every entry burn that reduces the
dynamic pressure moves the impact tens of kilometres uprange of that site. A site at the impact of
the nominal *burned* trajectory (where a real recovery vessel would be placed) has not been studied:
proposed as P21-01.

### 40b. P21-01: the nominal burned-trajectory site (approved 2026-11-26)

Site (computed once from the nominal reference; regression reference only): 843.9 km E, 36.6 km N of
the pad, **30.6 km uprange** of the natural impact (azimuth -87.7 deg from it, i.e. west). The
nominal retrograde burn that defines it **runs dry** (99.3 t) with the predicted peak q still 74 kPa
(limits_met = false). Independent check: the C++ burn replayed by the Python dynamics, then the
Python predictor, falls 4.5 mm from the site.

- **Nominal flight:** at the entry interface the steered burn is predicted to reach the 21.3 t landing
  reserve with peak q 136 kPa and a 524 m miss: abort; ABORT_IN_ZONE (423 m from the centre, never
  within 4.5 km of the site) through **281 kPa** in flight (LIMITS EXCEEDED). Not a safe abort.
- **Dispersions** (100 cases, seed 20261126): 0 reached the gate; 100 ABORT_IN_ZONE (4.50 to 4.63 km
  from the site); **100 exceeded the q limit in flight** (237 to 369 kPa, median 277 kPa); none
  exceeded the heating limit. 83 were predicted to reach the reserve first, 17 to run dry.
- **P21 grid against the burned site: still no feasible case** (96 flights). The failure modes:

| Propellant at separation | What fails | Predicted at the end of the entry burn |
| --- | --- | --- |
| 99.3 t | landing reserve reached | q 136 kPa, miss 0.5 km |
| 150 t | landing reserve reached | q 64 kPa, miss 1.1 km (the closest case: miss binding for every q limit >= 64 kPa) |
| 200 to 400 t (30 %) | the burn turns the velocity upward (P20-05) | q 28 to 38 kPa, miss 4 to 16 km |
| 400 t, 100 kPa, 30 % | entry COMPLETE (q 96 kPa, miss 50 m), then **no landing ignition reaches the gate** with 159 t still aboard | |
| 500 t (30 %) | the booster reaches the ground during the entry burn | |
| 50 % and 70 % | identical to each other (the 4 g cap); miss 13 to 16 km from 200 t | |

- T2 (slower separations): all run dry; the miss grows from 6.5 km (-100 m/s) to 147 km (-500 m/s).

**Finding:** moving the site to the burned trajectory removes the large misses at the reserve and at
150 t, but the entry burn then reaches the landing reserve before meeting the q limit and the
50 m miss together; heavier boosters burn so long that the retrograde burn reverses the descent;
and a heavy booster that does complete its entry cannot land on the 10 % landing thrust. With the
approved entry-burn-only guidance and this vehicle, **no studied combination recovers the booster.**

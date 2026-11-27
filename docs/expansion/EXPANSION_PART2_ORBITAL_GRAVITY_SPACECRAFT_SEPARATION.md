# VTVL expansion, Part 2: orbital mechanics, Earth–Moon gravity, spacecraft mission, stage separation

Status: **approved by the owner on 2026-11-27** (tracker #16; DECISIONS 2026-11-27), as revised that
day. Written 2026-11-23 as Proposed; **revised 2026-11-27** with status notes for the results of
Phases 12 to 21 (sections 1 to 5; the plan text is kept as written, the earlier version is in the
Git history). Addendum deliverables 5, 6, 4 and 7. Status words follow Part 3 section 6.4.

Physical constants below are the published values the implementation will use; each is re-checked
against its source document when the code is written (Phase 12), and recorded with that source in
the vehicle and environment files.

## 1. Orbital mechanics research plan (deliverable 5)

> **Status 2026-11-27: implemented, unit-tested, verified and independently cross-checked**
> (Phases 12, 12b, 12c; MATHEMATICAL_MODEL 27 to 29): ECI/ECEF/geodetic frames, two-body and J2,
> DOP853 adaptive integration with error control, orbital elements, Hohmann, Lambert, the CR3BP,
> time scales with the leap-second table. Each C++ routine has a NumPy/SciPy reference (F10).
> F1 amended (F1-A1, approved 2026-11-27, section 5): the relative tolerance is set per use and
> documented in each run's output or configuration (1e-10 in the ascent, 1e-9 in the recovery,
> 1e-12 in the verification tests); 1e-12 stays the coast default. In the ascent's L5 study, 1e-8 to
> 1e-12 change the margin by under 1 kg (no such study was made for the recovery: E4-A1-G3,
> deferred). Powered flight in `vtvl_orbit` also uses DOP853, which 1.2 below did not foresee:
> E4 amended by E4-A1 (2026-11-27, Part 1 section 5); the hop and future 6-DoF keep fixed-step RK4.

### 1.1 What must be computed

*Note (2026-11-27): the "Needed from" column uses the original Part 1 roadmap numbering, superseded by Part 1 section 5 (phases done, and Phases 23 to 31 still to do).*

| Quantity | Method | Needed from |
| --- | --- | --- |
| Orbit propagation (state at time t) | Numerical integration of the equations of motion with the force models of section 2; analytic Kepler propagation as the reference for tests | Phase 12 |
| Orbital elements (a, e, i, RAAN, argument of periapsis, true anomaly), period, periapsis and apoapsis altitude, specific energy, angular momentum | Closed-form conversion from position and velocity, with the singular cases (circular, equatorial) handled explicitly | Phase 12 |
| Frames: ECI (J2000 axes), ECEF, pad ENU, Moon-centred inertial | Rotation by Earth's angle (ECI to ECEF, constant rotation rate, precession and nutation neglected at first and bounded), geodetic latitude and longitude on the WGS 84 ellipsoid | Phase 12 (Earth), 19 (Moon) |
| Impulsive and finite manoeuvres | Impulsive dv for design; finite burns with the engine model for flight | 12 (impulsive), 18 (finite) |
| Transfer design | Hohmann and plane change (tests); Lambert's problem for two-point transfers; patched conics for Earth–Moon; differential correction in the numerical model | 19 |
| Restricted three-body problem | Circular restricted three-body problem (CR3BP) in the rotating Earth–Moon frame, as a verification model (Jacobi constant) and for free-return understanding | 19 |
| Lunar flyby and capture | Hyperbolic excess speed, B-plane targeting, periselene, energy relative to the Moon (bound or not) | 20 |
| Entry interface conditions | Speed, flight-path angle and heading at 120 km from the propagated state | 21 |

### 1.2 Time integration (decision E4, refined)

- **Coast:** Dormand–Prince 8(5,3), an embedded explicit Runge–Kutta method with step-size control
  (Hairer, Nørsett and Wanner, *Solving Ordinary Differential Equations I*), relative tolerance
  1e-12 by default. Steps of seconds to minutes in Earth orbit, longer in cislunar space.
- **Powered, separation, contact:** the existing fixed-step RK4 at the vehicle's tick (1 ms or a
  coarser tick per vehicle where its dynamics allow, decided per phase with a convergence test).
- **Switching:** at events (engine start or stop, separation, sphere-of-influence crossing for
  logging only), located to within the event tolerance by the adaptive integrator's dense output.
- **Time:** simulation time as seconds from the mission epoch (double precision keeps about 1e-10 s
  resolution over a 30-day mission; checked by a test). Epoch as a UTC/TDB date for the ephemeris,
  with the conversion documented and the difference (about 69 s) applied explicitly.

### 1.3 Verification of the orbital module (Phase 12)

| ID | Test | Expected |
| --- | --- | --- |
| ORB-V1 | Two-body orbit vs the analytic Kepler solution (universal-variable propagation), circular, elliptic (e = 0.7) and hyperbolic | Position error below 1 m after 10 orbits at tolerance 1e-12 |
| ORB-V2 | Two-body: specific energy and angular momentum | Relative drift below 1e-10 over 100 orbits |
| ORB-V3 | J2 secular nodal regression and apsidal rotation | Mean rates within 1 % of the first-order formulas (Vallado, *Fundamentals of Astrodynamics and Applications*) |
| ORB-V4 | Elements to state and back | Round trip to 1e-9 relative, all singular cases defined |
| ORB-V5 | ECI to ECEF to geodetic and back | 1 mm round trip; known points (equator, poles, launch site) |
| ORB-V6 | Integrator order and step control | Observed order 8 on a smooth problem; tolerance proportionality |
| ORB-V7 | Hohmann transfer between circular orbits | dv and transfer time to 1e-6 relative vs closed form |
| ORB-V8 | Lambert solver | Recovers the state of a propagated arc; multi-revolution cases flagged |
| ORB-V9 | CR3BP | Jacobi constant conserved to 1e-10; collinear Lagrange points vs published values |
| ORB-V10 | Independent implementation | Python reference (SciPy DOP853) vs the C++ module on the same cases |

## 2. Earth–Moon gravitational model plan (deliverable 6)

> **Status 2026-11-27:** G1 (J2), G2 (analytic Moon) and G3 (JPL DE441 Moon and Sun tables,
> 2026-11-01 to 2028-01-01, vendored with SHA-256) **implemented and verified** (Phases 12c, 14;
> GRAV-V1 to V4). G4 not implemented.

### 2.1 Fidelity ladder

| Level | Model | Use |
| --- | --- | --- |
| G0 | Point-mass Earth, mu = 3.986004418e14 m^3/s^2 (WGS 84) | Tests; first orbit propagation |
| G1 | G0 + J2 = 1.0826e-3, equatorial radius 6378.137 km (WGS 84 / EGM2008 C20) | Earth orbit operations, ascent to orbit |
| G2 | G1 + Moon as a point mass, mu = 4.9028e12 m^3/s^2 (JPL planetary ephemeris), on an analytic mean-element orbit (mean distance about 384,400 km, sidereal period 27.32 days, inclination about 5.1 deg to the ecliptic) | First Earth–Moon transfers, free return |
| G3 | G1 + Moon and Sun as point masses, positions from a JPL development ephemeris (DE440 or later), third-body accelerations written in the indirect form | Mission design and final verification |
| G4 | G3 + lunar gravity field terms (J2 of the Moon at least) in lunar orbit | Low lunar orbit lifetime and accuracy, when lunar orbit operations need it |

Third-body perturbation (body B on the spacecraft, both seen from Earth):
a_B = mu_B [ (r_B - r) / |r_B - r|^3 - r_B / |r_B|^3 ], the second term being the acceleration of
Earth itself. Near the Moon the same equations are integrated in Moon-centred coordinates to keep
precision (switch of central body at the sphere of influence, about 66,000 km from the Moon).

### 2.2 Ephemeris data

JPL's planetary ephemerides are published for public use; the implementation reads a small
Chebyshev-coefficient extract for the mission's time span, stored in the repository with its source,
version and hash (as the Three.js files are). Checked against JPL Horizons positions at test epochs.
Until then, G2's analytic Moon is used and every result says so.

### 2.3 Verification

GRAV-V1: G0/G1 accelerations against hand-computed values. GRAV-V2: G2 Moon position against the
ephemeris (error budget stated, expected thousands of km over a month). GRAV-V3: G3 against JPL
Horizons for a published spacecraft trajectory segment where data are public. GRAV-V4: CR3BP limit
(circular Moon, no Sun, no J2) reproduces the CR3BP integrator.

## 3. Spacecraft Earth–Moon mission architecture (deliverable 4)

> **Status 2026-11-27:** the P3 free-return **design** is implemented and verified (Phase 13, at G2
> and G3: one impulsive TLI from a 200 km parking orbit closing on perilune and entry angle,
> re-flown by SciPy, accepted inside the entry corridor). Entry (3.4) is in Part 3 section 3. **Not implemented:** spacecraft flight software and navigation (3.3, F6), midcourse corrections,
> P4 (LOI, TEI, the refuelling assumption). Everything is analysis on true states.

### 3.1 Profiles (from Part 1)

**P3, free-return flyby (first).** LEO parking orbit (for example 200 km circular), TLI about
3.1 km/s onto a figure-eight trajectory that passes behind the Moon and returns to Earth without a
major burn; midcourse corrections; Earth entry at about 11 km/s. The lunar pass is **unbound** (the
spacecraft's energy relative to the Moon stays positive): logged and displayed as a flyby, never as
an orbit.

**P4, lunar orbit (later).** Same departure; LOI about 0.82 km/s into a 100 km circular lunar orbit
(bound: negative energy relative to the Moon, checked); N revolutions; TEI about 0.85 km/s; return
as P3. Propellant in LEO assumed loaded by an explicit event (E2), its amount from the sizing tool.

### 3.2 Manoeuvre design chain

1. Patched conics: Earth-centred transfer to the Moon's sphere of influence, Moon-centred
   hyperbola, matched at the boundary. Gives first-guess TLI time, dv and perilune.
2. Numerical refinement in G2 then G3: differential correction (shooting) of TLI time and dv to
   hit the target perilune altitude and inclination, and for P3 the target Earth entry
   flight-path angle.
3. Midcourse corrections computed in flight from the navigation estimate, by the same corrector.

### 3.3 Spacecraft guidance, navigation and mission management

| Function | First implementation |
| --- | --- |
| Ascent guidance (C1) | Linear-tangent / powered explicit guidance class steering law to orbit insertion conditions; decision in Part 3 |
| Orbital manoeuvres | Finite burns along the planned dv with closed-loop cutoff on achieved dv |
| Navigation in Earth orbit | GNSS (with altitude-dependent availability) + IMU + star tracker |
| Navigation in cislunar space | Ground tracking (range and range-rate from modelled stations, with visibility and noise), star tracker, IMU; an orbit-determination filter (EKF over position, velocity, clock) |
| Attitude | Star tracker + gyro, RCS control (existing control structure extended to three axes) |
| Mission manager | A state machine with the phase transitions of Part 1 section 2.2, every transition logged with its guard (as the hop's guidance does) |

### 3.4 Entry targeting (from Part 3 for detail)

Return from the Moon reaches the atmosphere at about 11 km/s. The entry corridor (flight-path
angle range between skip-out and excessive deceleration or heating) is computed from the entry
model in Part 3; the return trajectory is only accepted if its predicted flight-path angle lies in
that corridor (addendum: return toward Earth does not guarantee a successful entry).

## 4. Stage separation and multi-vehicle dynamics (deliverable 7)

> **Status 2026-11-27:** the Phase 18 ascent has a separation **impulse** that conserves momentum,
> with ignition conditions (clearance, dynamic pressure, wait), implemented and tested. That is
> F8's *alternative* (instant impulse), not the recommended stroke, which stays Proposed. The mated
> stack (4.1, F7), the full recontact check (4.3) and the multi-vehicle executive (4.4, F9) are **not implemented**
> (2027 under E8).

### 4.1 Mated stack

Before separation the stack is **one rigid body**: mass, centre of mass and inertia are the sums of
both stages' (their propellant states included), with the booster's engines providing thrust. The
interface load (axial force and bending moment at the interstage) is computed from the booster's
side as an internal force for the structural limit check, without making the joint flexible
(decision F7). Rigid-stack assumption bounded later by a bending-mode analysis if loads approach
limits.

### 4.2 Separation sequence

1. Booster engines cut off (command from the stack's guidance at the staging condition).
2. Coast gap (configurable, e.g. 1-3 s) for thrust tail-off.
3. Separation mechanism: equal and opposite impulse or force profile between the stages along the
   stack axis, through the interface, for its stroke (spring or pusher model, Part 2 option F8);
   attitude disturbance from interface offsets as a stated dispersion.
4. From the separation instant: **two independent rigid bodies**, each with its own state,
   integrator, sensors and flight computer, starting from the stack's state split exactly
   (positions of each centre of mass from the stack's attitude, velocities including rotation).
5. Spacecraft ignition after a clearance distance; the booster begins its flip for boostback.

### 4.3 Conservation and recontact checks

- **SEP-V1 Mass:** total mass before = booster + spacecraft after, to rounding.
- **SEP-V2 Momentum:** the separation force is internal, so total linear and angular momentum of
  the two bodies equal the stack's at the instant of separation and evolve only by external forces
  (gravity, aero, thrust) afterwards; tested with external forces off (exact) and on (budget).
- **SEP-V3 Recontact:** the minimum distance between the two collision geometries is computed every
  step until clearance; contact is a failure event, never ignored.
- **SEP-V4 Split state:** each stage's state after the split equals the stack's rigid-body motion
  evaluated at that stage's centre of mass.

### 4.4 Multi-vehicle executive

- One mission clock; vehicles step in lock-step at their phase's step (the coarser vehicle's step
  a multiple of the finer one's), events ordered by time across vehicles.
- Each vehicle: its own state, environment queries (shared Earth, atmosphere, Moon), sensor suite,
  flight-computer program (Phase 9 interface, E6), fault record, telemetry stream with a vehicle id.
- A vehicle is created at separation from the stack and removed at its terminal event (captured,
  landed, crashed, or end of interest), with its record kept.
- Determinism: same seeds, same results, whatever the number of vehicles or the order they are
  stepped in within a step (tested by permuting the order).

## 5. Decisions to approve

Status 2026-11-27: F1 to F5 and F10 approved; F6 to F9 still Proposed (2027). **F1 amended by
F1-A1** (approved 2026-11-27): a per-use relative tolerance is permitted when it is documented in
each run's output or configuration; 1e-12 stays the coast default. The F1 row below is kept as
approved on 2026-11-23. See DECISIONS.md.

| ID | Decision | Recommended | Alternatives |
| --- | --- | --- | --- |
| F1 | Coast integrator | Dormand–Prince 8(5,3), relative tolerance 1e-12 default, dense output for events | RKF45 (cheaper, needs smaller steps); symplectic (excellent for pure two-body, awkward with drag and thrust) |
| F2 | Gravity fidelity order | G0 to G4 as in 2.1, each a configuration choice, each with its own tests | Start directly at G3 |
| F3 | Ephemeris | JPL DE440 (or later) extract vendored with source and hash; analytic Moon (G2) until then, labelled | Analytic Moon only |
| F4 | Time scales | Mission time in seconds from an epoch; UTC for display, TDB for the ephemeris, conversion explicit | UTC only (wrong by about a minute for the ephemeris) |
| F5 | First lunar profile | P3 free return (from E2), targeting perilune altitude and Earth entry flight-path angle | P4 first |
| F6 | Cislunar navigation | Modelled ground tracking (range, range-rate) + star tracker + IMU, orbit-determination EKF | Truth-fed navigation (not allowed outside the flagged test mode) |
| F7 | Stack structure | Rigid mated stack with computed interface loads | Flexible joint model now |
| F8 | Separation mechanism | Force profile over a stroke between the stages (spring-like), parameters in the vehicle files | Instant impulse (simpler, hides the stroke time) |
| F9 | Multi-vehicle stepping | Lock-step with integer step ratios; order-independence tested | Independent asynchronous clocks |
| F10 | Reference implementations | Every orbital routine gets a Python reference (NumPy/SciPy) compared with the C++ code, as for the 6-DoF model | C++ only |

## 6. Main references (to be checked against the documents themselves in Phase 12)

- D. A. Vallado, *Fundamentals of Astrodynamics and Applications* (orbital elements, Kepler
  propagation, J2 secular rates, frames).
- R. H. Battin, *An Introduction to the Mathematics and Methods of Astrodynamics* (Lambert, patched
  conics).
- E. Hairer, S. P. Nørsett, G. Wanner, *Solving Ordinary Differential Equations I* (DOP853).
- National Geospatial-Intelligence Agency, WGS 84 and EGM2008 (Earth constants).
- JPL Solar System Dynamics: planetary ephemerides DE440 and Horizons (Moon and Sun positions,
  gravitational parameters).
- NASA COMPASS lunar lander study values for TLI and LOI, as used in Part 1.

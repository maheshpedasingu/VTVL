# VTVL expansion, Part 3: booster recovery, tower capture, entry, requirements, traceability, V&V

Status: **Proposed** (2026-11-23). Addendum deliverables 3, 8, 9, 10, 11 and 12. Builds on Parts 1
and 2 (decisions E1 to E8 and F1 to F10). Decisions H1 to H8 (section 7) need the owner's review.
With this part all 13 addendum deliverables exist. Nothing in the code changes with this document.

## 1. Booster recovery architecture (deliverable 3)

### 1.1 Return profile

| Phase | What happens | Guidance | Control |
| --- | --- | --- | --- |
| B1a Flip | After separation the booster turns its engines toward the launch site | Attitude target from the boostback plan | Engine gimbal (a subset of engines lit), RCS or cold-gas thrusters |
| B1b Boostback burn | Cancels downrange velocity and sets a ballistic arc to the tower area | Predictor-corrector on the impact point: burn until the predicted impact point (with drag) reaches the target, minus a bias for the entry phase | Gimballed engines |
| B1c Coast | Ballistic coast above the atmosphere, engines first | Attitude hold for entry | RCS |
| B2a Entry | Dense atmosphere, possible entry burn to limit heating and loads | Entry burn if predicted peak dynamic pressure or heating exceed limits | Grid fins (aerodynamic), engines during the burn |
| B2b Aerodynamic descent | Grid fins steer the impact point toward the approach gate | Cross-range and down-range correction from the predicted impact point | Grid fins |
| B2c Landing burn | Engine relight; deceleration toward the tower approach gate | The existing landing law extended to a moving target point (the gate), or convex guidance (P8-12 foresaw large diverts) | Gimbal + throttle, grid fins until low speed |
| B3 Approach and capture | Final lateral translation into the arms, vertical descent onto them | Relative guidance in the tower frame (section 2) | Gimbal + throttle |

### 1.2 Fidelity

Aerodynamics: axial and normal force coefficients versus Mach and angle of attack as tables,
grid-fin forces and hinge moments as a simple lifting-surface model (normal force proportional to
local angle of attack up to stall, with Mach correction); all tables placeholder values derived and
labelled as assumptions until better sources exist. Heating: stagnation-point convective heating
by the Sutton–Graves relation q = k sqrt(rho / R_n) V^3 (k about 1.74e-4 in SI units for Earth's
air) as a **limit indicator**, not a thermal analysis. Navigation: GNSS + IMU + radar altimeter
(existing EKF structure on the round Earth), plus a relative sensor near the tower (section 2.3).

### 1.3 Abort logic

At each phase gate (boostback complete, entry interface, landing burn start, approach gate) the
booster's predicted state is compared with the gate's corridor; outside it, the booster diverts to
a designated safe zone away from the tower (a ground or sea impact area), logged as an abort with
its reason. Never into the tower.

## 2. Tower capture engineering specification (deliverable 8)

A **hypothetical** mechanical catching system, inspired by the published concept of catching a
booster with tower arms. Its success is decided by simulated relative motion and contact forces,
never by the booster reaching the tower (addendum section 2B).

### 2.1 Geometry and frames

- **Tower frame T:** origin at the tower base, z up, x toward the catch side. Tower structure as
  collision primitives (boxes, cylinders).
- **Arms:** two arms on a carriage at a configurable height, each a rigid beam with a contact
  surface (a capsule); arm closing angle and carriage height are actuators with rate limits, set
  before the catch (closed to a pre-catch gap) and optionally moving during it.
- **Booster interfaces:** two catch points (hardpoints) near the top of the booster, at a station
  and azimuth from the vehicle file, each modelled as a short cylinder that must land on an arm.

### 2.2 Capture mechanics

- Contact between each hardpoint and each arm surface: penalty spring-damper normal force with a
  regularised Coulomb friction (the same model family as the landing legs, M-15), plus contacts of
  the booster's collision geometry with the arms and tower (any other contact = structural strike).
- **Arm compliance:** each arm carries a vertical spring-damper (shock absorber) with a stroke, so
  the arrest load is finite and computed.
- After both hardpoints rest on the arms the booster hangs from them; the run continues until the
  booster is at rest or a failure occurs.

### 2.3 Relative navigation and guidance

- Relative sensors (assumption, Part 3 option H3): tower-mounted ranging giving booster position
  relative to T with stated noise, plus the booster's own navigation.
- Approach guidance: drive the booster's hardpoints to a target point above the arms (gate), then a
  vertical descent at a set speed with lateral error control; engine cutoff when both hardpoints
  are supported (load sensed on the arms, sent to the booster as a message), or abort upward if the
  lateral error or tilt leaves the corridor before contact.

### 2.4 Capture criteria (all must hold)

| ID | Criterion | Placeholder limit (to be set by analysis in Phase 17) |
| --- | --- | --- |
| CAP-1 | Hardpoint lateral position error at first contact, in T | 0.5 m |
| CAP-2 | Vertical speed at first contact | 1.0 m/s |
| CAP-3 | Lateral speed at first contact | 0.5 m/s |
| CAP-4 | Tilt and tilt rate at first contact | 2 deg, 2 deg/s |
| CAP-5 | Peak arm load and arm stroke | within the arm's rated load and stroke |
| CAP-6 | No contact of any other booster structure with the tower or arms | none |
| CAP-7 | Engines cut off after support; booster at rest on both arms within 5 s; no slip off an arm | settled |
| CAP-8 | Post-capture stability: residual swing decays; hardpoints stay on the arms for 30 s | stable |

Outcomes: `captured` (all), `capture_failed` (contact made, a criterion broken), `aborted` (abort
before contact), `tower_strike` (structural contact). Each with the measured values in run.json.

### 2.5 Spacecraft tower capture

Studied as a **separate hypothetical concept** with its own feasibility assessment (entry
attitude, flip manoeuvre, hardpoint loads), not presented as an existing capability. The default
spacecraft recovery is landing on legs (section 3).

## 3. Atmospheric entry and recovery specification (deliverable 9)

### 3.1 Spacecraft entry from low Earth orbit and from the Moon

| Item | LEO return | Lunar return |
| --- | --- | --- |
| Entry interface | 120 km | 120 km |
| Entry speed | about 7.8 km/s | about 11 km/s |
| Corridor | flight-path angle range between skip-out (too shallow) and the deceleration or heating limit (too steep), computed by the entry model for the vehicle's lift and drag | same, narrower; computed |
| Attitude | belly-first, high angle of attack, flaps controlling pitch and roll | same |

### 3.2 Models

- Atmosphere: US Standard Atmosphere 1976 extended to 1000 km (the published table) for entry.
- Aerodynamics: lift and drag coefficients versus angle of attack and Mach as tables, flap
  effectiveness as moment coefficients; placeholder values, labelled.
- Heating: Sutton–Graves convective stagnation heating and its integral (heat load) as indicators
  against stated limits; radiative heating noted as significant above about 10 km/s and not
  modelled in the first version (stated limitation for lunar return).
- Loads: sensed deceleration (g-load) and dynamic pressure.

### 3.3 Entry guidance

First implementation: bank-angle modulation of the lift vector with a predictor-corrector on the
range to the landing site (numerical prediction of the remaining trajectory), constrained by
g-load and heating limits; for lunar return, a skip or direct entry chosen by the corridor analysis.

### 3.4 Terminal descent and landing

Belly-first fall to subsonic speed, flip manoeuvre to engines-down, engine relight, landing burn
with the existing landing law, leg deployment as an event before touchdown, touchdown and settling
with the existing contact model and touchdown criteria (P7-03 family, per vehicle).

## 4. System requirements additions (deliverable 10)

New requirement families, added to the existing specification (which keeps every current
requirement for VTVL-H1). "Shall" statements in short form; each is verified by the IDs in section 6.

| ID | Requirement |
| --- | --- |
| ENV-10 | The simulation shall model a round, rotating Earth (WGS 84) with J2 for expansion missions |
| ENV-11 | The simulation shall model the Moon's gravity and position at fidelity G2 or higher in cislunar phases |
| ENV-12 | The atmosphere shall extend to at least 1000 km altitude for entry |
| ORB-01 | The simulation shall propagate orbits with an adaptive integrator in coast phases and report its error control |
| ORB-02 | The simulation shall compute and log orbital elements, periapsis, apoapsis, period, energy and angular momentum |
| ORB-03 | Transfer and manoeuvre design shall be computed by algorithms (patched conics, Lambert, differential correction), never hand-entered trajectories |
| MV-01 | The executive shall run several vehicles on one mission clock, each with its own state, sensors, flight computer and telemetry |
| MV-02 | Results shall not depend on the order in which vehicles are stepped |
| SEP-01 | Stage separation shall conserve mass and momentum (internal forces only) and shall be checked for recontact |
| BST-01 | The booster shall return autonomously from separation to the tower approach gate or a safe abort zone |
| BST-02 | The booster shall abort to a safe zone whenever its predicted state leaves a gate corridor |
| TWR-01 | Capture shall be decided by the criteria CAP-1 to CAP-8 from simulated relative motion and contact forces |
| SC-01 | The spacecraft shall reach a configurable Earth orbit under its own guidance after separation |
| SC-02 | The spacecraft shall execute TLI, midcourse corrections, and (P4) LOI and TEI computed in flight |
| SC-03 | A lunar flyby shall be classified by the spacecraft's energy relative to the Moon; a bound orbit shall only be reported after LOI with negative lunar energy |
| ENT-01 | A return trajectory shall be accepted only if its predicted entry flight-path angle lies inside the computed corridor |
| ENT-02 | Entry guidance shall respect stated g-load and heating-indicator limits and report them |
| REC-01 | The spacecraft shall land on legs with touchdown criteria of the P7-03 family; tower capture of the spacecraft is a separate, labelled concept |
| MIS-01 | Every mission phase transition shall be an event from a guidance algorithm or physical condition, logged with its reason |
| MIS-02 | Assumptions that stand in for unsimulated operations (for example propellant loaded in orbit, E2) shall be explicit events and shown wherever results are shown |
| TLM-10 | Telemetry and replay shall carry several vehicles and celestial bodies (schema versions 2) |
| FSW-10 | Each vehicle's flight software shall use only its own sensors and messages; no ground truth outside the flagged test mode |

## 5. Traceability matrix (deliverable 11)

| Requirement | Design (where) | Verification | Phase |
| --- | --- | --- | --- |
| ENV-10 | Part 2 section 1.1 frames; 2.1 G1 | ORB-V3, ORB-V5, GRAV-V1 | 12, 14 |
| ENV-11 | Part 2 section 2.1 G2/G3 | GRAV-V2, GRAV-V3, GRAV-V4 | 19 |
| ENV-12 | Part 3 section 3.2 | ATM-V1 (US76 table to 1000 km) | 21 |
| ORB-01 | Part 2 section 1.2 | ORB-V1, ORB-V2, ORB-V6, ORB-V10 | 12 |
| ORB-02 | Part 2 section 1.1 | ORB-V4 | 12 |
| ORB-03 | Part 2 section 3.2 | ORB-V7, ORB-V8, TRF-V1 (free return closes on target) | 12, 19 |
| MV-01 | Part 2 section 4.4 | MV-V1 (two vehicles, independent FSW processes, SIL equality per vehicle) | 14 |
| MV-02 | Part 2 section 4.4 | MV-V2 (permuted stepping order, identical output) | 14 |
| SEP-01 | Part 2 sections 4.2, 4.3 | SEP-V1 to SEP-V4 | 15 |
| BST-01 | Part 3 section 1.1 | BST-V1 (campaign: reaches the gate within corridor) | 16 |
| BST-02 | Part 3 section 1.3 | BST-V2 (dispersed and faulted runs abort to the safe zone, never the tower) | 16 |
| TWR-01 | Part 3 section 2 | TWR-V1 (contact model by hand), TWR-V2 (capture campaign vs CAP-1 to 8), TWR-V3 (failed captures detected) | 17 |
| SC-01 | Part 2 section 3.3 | SC-V1 (insertion accuracy campaign) | 18 |
| SC-02 | Part 2 section 3.2 | TRF-V1, TRF-V2 (midcourse correction convergence) | 19, 20 |
| SC-03 | Part 2 section 3.1 | LUN-V1 (flyby energy positive, LOI energy negative, logged correctly) | 20 |
| ENT-01 | Part 3 section 3.1 | ENT-V1 (corridor edges reproduce skip-out and limit violation) | 21 |
| ENT-02 | Part 3 section 3.3 | ENT-V2 (guided entry campaign within limits) | 21 |
| REC-01 | Part 3 section 3.4 | REC-V1 (landing campaign, criteria) | 21 |
| MIS-01 | Part 1 section 2.2 | MIS-V1 (every transition has a logged guard; inspection + test) | 14 onward |
| MIS-02 | Part 1 section 3.2 | MIS-V2 (assumption events present in run.json and viewer) | 20 |
| TLM-10 | Part 2 section 4.4 | TLM-V10 (schema v2 round trip, replay equals stream) | 14 |
| FSW-10 | Part 1 E6 | V-14 extended per vehicle | 14 |

## 6. Verification and validation plan (deliverable 12)

### 6.1 Levels

| Level | What | Examples |
| --- | --- | --- |
| L1 Unit | One function against a known answer | Elements conversion, Kepler solver, contact force by hand |
| L2 Model verification | A model against an analytic solution, a published value or an independent implementation | ORB-V1 to V10, GRAV-V1 to V4, SEP-V1 to V4 |
| L3 Integration | Several models and the flight software together, in-process and SIL | MV-V1, BST-V1, SC-V1 |
| L4 Mission campaigns | Monte Carlo over dispersions and faults, per profile | P1 to P4 campaigns with success rates and margins |
| L5 Validation | Comparison with published flight data or authoritative analyses where they exist | Apollo-era free-return and entry values; published ascent and entry profiles; always labelled as comparison of a hypothetical vehicle |

### 6.2 Rules carried over from the baseline

Decisions recorded before acceptance; every requirement traced; each verification test reviewed
with a mutation check (break the code, the test must fail); Windows and Linux; SIL equality for
every vehicle's flight software; results stated as properties of the model, not of a real vehicle.
"A visually successful mission is not evidence of physical accuracy" (addendum section 6): the
viewer is never a verification method.

### 6.3 Acceptance per phase

A phase is accepted when its requirements' verification tests pass on both platforms, its campaign
results and limitations are documented in MATHEMATICAL_MODEL.md, and the owner approves its
decisions (as for Phases 1 to 10).

## 7. Decisions to approve

| ID | Decision | Recommended | Alternatives |
| --- | --- | --- | --- |
| H1 | Booster return profile | Boostback to the launch site, grid-fin descent, landing burn to an approach gate (1.1) | Downrange recovery on a moving platform |
| H2 | Booster heating | Sutton–Graves indicator with stated limits, no thermal model | Thermal model of the structure |
| H3 | Capture sensing | Tower ranging (stated noise) + booster navigation; arm load sensing as a message to the booster | Vision-based relative navigation (later) |
| H4 | Arm model | Rigid arms with vertical spring-damper compliance and actuated closing angle; penalty contact as for the legs | Flexible arms (later, if loads demand) |
| H5 | Capture criteria | CAP-1 to CAP-8, placeholder limits set by analysis in Phase 17 | Fewer criteria |
| H6 | Entry guidance | Bank-angle modulation, predictor-corrector, g and heating constraints | Reference-trajectory tracking (Apollo style) |
| H7 | Radiative heating | Not modelled in the first version, stated as a limitation for lunar return | Simple radiative correlation now |
| H8 | Requirements and V&V | Sections 4 to 6 as the expansion's requirements, matrix and plan, added to the existing set | Separate specification |

## 8. References (checked against the documents in the phase that uses them)

- K. Sutton and R. A. Graves, "A general stagnation-point convective heating equation for arbitrary
  gas mixtures", NASA TR R-376, 1971 (heating indicator).
- U.S. Standard Atmosphere, 1976 (NOAA/NASA/USAF), tables to 1000 km.
- F. J. Regan and S. M. Anandakrishnan, *Dynamics of Atmospheric Re-Entry*, AIAA (entry corridor,
  guidance).
- Apollo entry and free-return mission reports (NASA technical notes) for L5 comparisons.

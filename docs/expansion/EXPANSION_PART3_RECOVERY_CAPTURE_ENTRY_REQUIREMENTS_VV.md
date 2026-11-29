# VTVL expansion, Part 3: booster recovery, tower capture, entry, requirements, traceability, V&V

Status: **approved by the owner on 2026-11-27** (tracker #16; DECISIONS 2026-11-27), as revised that
day. Written 2026-11-23 as Proposed; **revised 2026-11-27** for the results of Phases 12 to 21
and the H8 amendments (sections 4 to 6 rewritten; status notes added to sections 1 to 3 and 7).
Addendum deliverables 3, 8, 9, 10, 11 and 12. Builds on Parts 1 and 2. The earlier text is in the
Git history. Status words follow section 6.4; nothing here makes a hypothetical value a verified one.

## 1. Booster recovery architecture (deliverable 3)

> **Status 2026-11-27: investigated and CLOSED, infeasible for the current vehicle configuration
> and entry-burn-only guidance** (docs/reports/RECOVERY_CLOSURE_P19_P21.md). What was built differs
> from this plan: H1 was approved as **3-DoF only** (point mass; no grid fins, no attitude dynamics,
> no gimbal, no capture); B2b aerodynamic descent was therefore not modelled. Implemented, unit-
> and integration-tested, verified against closed forms where they exist, and independently
> cross-checked against a Python reference: B1a flip (rate-limited turn), B1b boostback
> (predictor-corrector, horizontal / minimum-norm / upward-only loft), B1c coast, B2a entry burn
> (retrograde, later steered with a protected landing reserve), B2c ZEM/ZEV landing burn to an
> approach gate (not B3 capture), the phase-gate aborts of 1.3, and a downrange variant (Phase 20,
> P21-01). No case reached the approach gate within the limits. The plan below is kept as written.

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

> **Status 2026-11-27: Proposed only; not implemented.** H3 to H5 stay Proposed and are blocked: no
> booster reached the approach gate (section 1), so capture has nothing to start from.
>
> **Update 2026-11-29:** H3 to H5 **approved as amended** by `docs/specs/DC1_TOWER_CAPTURE.md` (DC1-02: two
> independently controlled arms; DC1-03: vehicle-specific capture interfaces; DC1-09: CAP-1 to CAP-8 per vehicle).
> The tower is built first and tested from prescribed approach states (DC-D2); section 2.5 is promoted to the
> target spacecraft recovery (DC-D3). Programme: `docs/specs/DC_DUAL_CATCH.md`.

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

| ID | Criterion | Placeholder limit (to be set by analysis in the tower-capture phase, Phase 26) |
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

> **Status 2026-11-27:** 3.1 and 3.3 **implemented, tested and verified** in Phases 15 and 16 for a
> 3-DoF point mass at constant trim (not the belly-first attitude, flaps or flip of the plan): the
> entry corridor (ENT-01) and bank-angle predictor-corrector guidance (ENT-02, ENT-V2 campaign).
> 3.2: Sutton-Graves heating and its integral and g-load are implemented; the atmosphere above
> 86 km is a vacuum or an isothermal placeholder, **not** the 1000 km table (ENV-12 not met);
> aerodynamic tables are constant placeholders. 3.4 terminal descent and landing for the
> spacecraft: **not implemented** (REC-01).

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

Revised 2026-11-27 under H8 (amended): a numerical acceptance criterion and its source for each
requirement, a status, and the requirements for the ascent and the sizing (ASC, SZ) added. The
hop's requirements are unchanged. "Met (analysis)" means met by an implemented and tested model
whose guidance or inputs are truth-fed or placeholder values: a property of the model, not of a
vehicle. Status words: section 6.4.

| ID | Requirement | Acceptance criterion (source) | Status 2026-11-27 |
| --- | --- | --- | --- |
| ENV-10 | Round, rotating Earth (WGS 84) with J2 for expansion missions | Frames round trip and J2 secular drift within the stated tolerances (MATHEMATICAL_MODEL 27; ORB-V3, ORB-V5) | **Met (analysis)**: implemented, unit-tested, verified (L4), cross-checked (L3). The hop keeps its flat Earth (E1) |
| ENV-11 | Moon gravity and position at G2 or higher in cislunar phases | G2 analytic Moon within its stated bound of JPL Horizons; G3 from DE441 tables (MATHEMATICAL_MODEL 29, 31; GRAV-V1 to V4) | **Met (analysis)**: G2 and G3 implemented and verified |
| ENV-12 | Atmosphere to at least 1000 km for entry | The sourced US76 table to 1000 km reproduced (ATM-V1) | **Not met**: vacuum or isothermal placeholder above 86 km (P15-03) |
| ORB-01 | Adaptive integration in coast phases, error control reported | DOP853 with rtol/atol stated per run; energy and momentum conservation and Kepler agreement (MATHEMATICAL_MODEL 27; ORB-V1, V2, V6) | **Met (analysis)** |
| ORB-02 | Orbital elements, periapsis, apoapsis, period, energy, angular momentum computed and logged | Round trip incl. singular cases (ORB-V4) | **Met (analysis)** |
| ORB-03 | Transfers computed by algorithms, never hand-entered | Hohmann vs vis-viva, Lambert recovers the arc, free return closes on its targets (ORB-V7, V8, TRF-V1) | **Met (analysis)** |
| MV-01 | Several vehicles on one mission clock, each with its own sensors, flight computer, telemetry | MV-V1 | **Not implemented** (2027; E6, F9) |
| MV-02 | Results independent of vehicle stepping order | MV-V2 | **Not implemented** (2027) |
| SEP-01 | Separation conserves mass and momentum; recontact checked | Momentum conserved to rounding; ignition clearance >= 2 m (Phase 18 spec) | **Partly met (analysis)**: impulsive separation conserving momentum, a clearance condition; no stroke (F8), no full recontact check |
| ASC-01 | The two-stage vehicle reaches the target orbit under its ascent guidance, with measured exit gates | AV-1 insertion errors (radius 0.1 m, flight-path angle 1e-6 deg, speed 1e-4 m/s, inclination 1e-6 deg, x tolerance_scale), AV-2 constraints C1 to C8, AV-3 loss identity (docs/specs P18; MATHEMATICAL_MODEL 35 to 37) | **Met (analysis)**: implemented, tested, verified (L4, L5 convergence), cross-checked (L3). Guidance truth-fed; vehicle values hypothetical |
| SZ-01 | The vehicle is sized by a tool from stated assumptions, never from a real vehicle's numbers | Closed-form sizing reproduced by tests; every assumption labelled (S-01 to S-04; MATHEMATICAL_MODEL 34) | **Met (analysis)** |
| SZ-02 | The P3 and P4 propellant needs are computed | The P3/P4 table of Part 1 section 3.2 recomputed by the tool (Phase 17) | **Met (analysis)** |
| BST-01 | The booster returns autonomously from separation to the tower approach gate or a safe abort zone | Gate: horizontal <= 5 m, vertical +-5 m, horizontal speed <= 2 m/s, vertical speed 0 +- 5 m/s (S-08); every margin reported | **Not met**: implemented and tested; no case reached the gate within the limits (closure report) |
| BST-02 | Abort to a safe zone whenever the predicted state leaves a gate corridor | Predicted AND actual impact in the zone; predicted and flown abort trajectories outside the keep-out (P19-07, P20-03) | **Not met:** logic met, outcome not safe: aborts executed and evaluated as specified; every abort that reached the zone exceeded the q limit in flight |
| TWR-01 | Capture decided by CAP-1 to CAP-8 | TWR-V1 to V3 | **Not implemented** (blocked, section 2) |
| SC-01 | The spacecraft reaches a configurable Earth orbit under its own guidance | AV-1 (as ASC-01) | **Met (analysis)** through ASC-01; guidance truth-fed, not flight software |
| SC-02 | TLI, midcourse corrections and (P4) LOI and TEI computed in flight | TRF-V1, TRF-V2 | **Partly**: TLI designed by differential correction (impulsive, on the ground, Phase 13); no midcourse, LOI, TEI; nothing computed in flight |
| SC-03 | A flyby classified by lunar energy; a bound orbit only after LOI | LUN-V1 | **Partly**: lunar energy computed and the P3 flyby classified (MATHEMATICAL_MODEL 30); no LOI |
| ENT-01 | A return accepted only inside the computed corridor | ENT-V1: corridor edges reproduce skip-out and the limit | **Met (analysis)** (Phase 15) |
| ENT-02 | Entry guidance respects stated g-load and heating limits and reports them | ENT-V2 campaign within the acceptance (Phase 16) | **Met (analysis)**: guidance uses an onboard density estimate, not the true atmosphere |
| REC-01 | The spacecraft lands on legs (P7-03 family) | REC-V1 | **Not implemented** |
| MIS-01 | Every phase transition is an event with a logged reason | MIS-V1 | **Partly**: ascent and recovery phases end on located events with logged reasons; no mission executive |
| MIS-02 | Assumptions standing in for unsimulated operations are explicit events | MIS-V2 | **Not implemented** (P4 not flown) |
| TLM-10 | Telemetry and replay carry several vehicles and bodies (schema v2) | TLM-V10 | **Not implemented** |
| FSW-10 | Each vehicle's flight software uses only its own sensors; no truth outside the test mode | V-14 per vehicle | **Not met for the expansion vehicles**: their guidance runs in `vtvl_orbit` on true states (E6 note); met for the hop (V-14) |

## 5. Traceability matrix (deliverable 11)

Revised 2026-11-27 (H8): the phases are the ones that actually did the work; test files added.
C++ tests are in `tests/unit/`, Python tests in `python/tests/`.

| Requirement | Design (where) | Verification | Test files | Phase (actual) |
| --- | --- | --- | --- | --- |
| ENV-10 | Part 2 1.1; MATHEMATICAL_MODEL 27 | ORB-V3, ORB-V5 | `test_phase12_orbit.cpp`, `test_orbit.py` | 12 |
| ENV-11 | Part 2 2.1; MATHEMATICAL_MODEL 29, 31 | GRAV-V1 to V4 | `test_phase12c_moon_time.cpp`, `test_phase14_ephemeris.cpp`, `test_orbit.py` | 12c, 14 |
| ENV-12 | Part 3 3.2 | ATM-V1 (not yet possible) | `test_phase15_entry.cpp` (the placeholder only) | 15 (placeholder) |
| ORB-01, ORB-02 | Part 2 1.1, 1.2 | ORB-V1, V2, V4, V6 | `test_phase12_orbit.cpp`, `test_integrators.py`, `test_orbit.py` | 12 |
| ORB-03 | Part 2 3.2 | ORB-V7, V8, TRF-V1 | `test_phase12b_transfer.cpp`, `test_phase13_freereturn.cpp`, `test_orbit.py` | 12b, 13 |
| SEP-01 | Part 2 4.2 | Phase 18 separation test | `test_phase18_ascent.cpp` (`SeparationConservesMomentumAndPartsTheStages`) | 18 |
| ASC-01 | docs/specs (P18); MATHEMATICAL_MODEL 35 to 37 | AV-1 to AV-3, L5 convergence | `test_phase18_ascent.cpp`, `test_phase18c_config.cpp`, `test_ascent.py`, `test_ascent_config.py` | 18, 18b, 18c |
| SZ-01, SZ-02 | MATHEMATICAL_MODEL 34 | sizing tests | `test_sizing.py` | 17 |
| BST-01, BST-02 | Part 3 1; MATHEMATICAL_MODEL 38 to 40 | gate and abort checks, cross-checks, campaigns | `test_phase19_recovery.cpp`, `test_phase20_downrange.cpp`, `test_recovery.py`, `test_downrange.py`, `test_recovery_trade.py` | 19, 20, 21 |
| SC-01 | as ASC-01 | AV-1 | as ASC-01 | 18 |
| SC-02, SC-03 | Part 2 3.1, 3.2; MATHEMATICAL_MODEL 30 | TRF-V1 (TLI only); lunar energy | `test_phase13_freereturn.cpp`, `test_orbit.py` | 13 |
| ENT-01 | Part 3 3.1; MATHEMATICAL_MODEL 32 | ENT-V1 | `test_phase15_entry.cpp`, `test_orbit.py` | 15 |
| ENT-02 | Part 3 3.3; MATHEMATICAL_MODEL 33 | ENT-V2 | `test_phase16_entry_guidance.cpp`, `test_orbit.py` | 16 |
| MIS-01 | Part 1 2.2 | event and reason tests | `test_phase18c_config.cpp` (`EveryTerminationReasonIsProduced`), `test_phase19_recovery.cpp` | 18c, 19 (partly) |
| FSW-10 | Part 1 E6 | V-14 | V-14 ctest (`V14_fsw_isolation`) | hop only |
| MV-01, MV-02, TWR-01, REC-01, MIS-02, TLM-10 | Parts 1 to 3 | MV-V1/V2, TWR-V1 to V3, REC-V1, MIS-V2, TLM-V10 | none | not done |
| E4-A1 (integration of the 3-DoF analysis programs; a decision, traced here for its evidence) | Part 1 section 5; DECISIONS 2026-11-27 | Ascent: events located (L1), convergence (L5); orbit propagation: ORB-V6; recovery: indirect only (E4-A1-G1 a Phase 22 exit gate; E4-A1-G2, G3 deferred to Phase 25) | `test_phase18_ascent.cpp` (`PhasesEndExactlyOnTheirEvents`), `test_phase18c_config.cpp` (`ContactIsAnEventLocatedOnTheTerrain`, `Full_ResultsDoNotDependOnTheNumericalSettings`), `test_phase12_orbit.cpp`, `test_phase19_recovery.cpp` (`ShortDropMatchesTheFallTime`) | 12, 18c; E4-A1-G1 at 22; E4-A1-G2, G3 at 25 |

## 6. Verification and validation plan (deliverable 12)

### 6.1 Levels (one scheme, H8 amendment 1)

The project's levels, as used since Phase 18 (they replace the five levels first written here):

| Level | What | Example |
| --- | --- | --- |
| L1 Unit | One function against a known answer | Kepler solver, contact force by hand |
| L2 Integration | Several models (and the flight software where it exists) together | ascent with staging; recovery phases in sequence; SIL |
| L3 Independent implementation | The same quantity from an independent implementation | the Python references (replay of the C++ segments, re-flown designs) |
| L4 Analytical | Against a closed form or a published value | J2 secular drift, Allen-Eggers, sqrt(2h/g) |
| L5 Convergence | Results unchanged under tighter numerical settings | ascent margin vs rtol 1e-8 to 1e-12 |
| L6 Platform | The same results on Windows (MSVC) and Linux (GCC, Clang), and in CI | ctest and pytest on both |
| Campaign | Monte Carlo over dispersions and faults, with every case reported | ENT-V2, the 100-case recovery dispersions |
| External validation | Against published flight data or authoritative analyses, labelled as a comparison of a hypothetical vehicle | **none done yet** (R-01, P4-08, is the first planned) |

None of L1 to L6 or a campaign is physical validation.

### 6.2 Rules carried over from the baseline

Decisions recorded before acceptance; every requirement traced; each verification test reviewed
with a mutation check (break the code, the test must fail); Windows and Linux; SIL equality for
every vehicle's flight software; results stated as properties of the model, not of a real vehicle.
"A visually successful mission is not evidence of physical accuracy" (addendum section 6): the
viewer is never a verification method.

### 6.3 Acceptance per phase

A phase is accepted when its requirements' verification tests pass on both platforms, its campaign
results and limitations are documented in MATHEMATICAL_MODEL.md, and the owner approves its
decisions (as for Phases 1 to 10). A requirement may be "Not met" at acceptance when the finding is
the result (as BST-01): acceptance is of the evidence, not of a success.

### 6.4 Status words (used in Parts 1 to 3 from 2026-11-27)

| Word | Meaning |
| --- | --- |
| Proposed | Written for the owner's decision; nothing built |
| Researched | Studied and written up (methods, sources); nothing built |
| Specified | A specification approved; nothing built |
| Implemented | Code exists |
| Unit-tested | L1 tests pass |
| Integration-tested | L2 tests pass |
| Verified | L4 and, where applicable, L5 and L6 pass |
| Independently cross-checked | L3: agrees with an independent implementation. **Not** physical validation. (Named "Independently validated" until 2026-11-27; MATHEMATICAL_MODEL.md and the recovery closure report keep that older name with this meaning) |
| Met / Partly met / Not met | Against the acceptance criterion of section 4 |

## 7. Decisions to approve

Status 2026-11-27: H1 approved (amended to 3-DoF), H2, H6, H7 and H8 (amended) approved; H3 to H5
still Proposed (blocked). H5 and section 2.4 first read "Phase 17", a number of the superseded
roadmap (actual Phase 17 was vehicle sizing); amended 2026-11-27. See DECISIONS.md.

| ID | Decision | Recommended | Alternatives |
| --- | --- | --- | --- |
| H1 | Booster return profile | Boostback to the launch site, grid-fin descent, landing burn to an approach gate (1.1) | Downrange recovery on a moving platform |
| H2 | Booster heating | Sutton–Graves indicator with stated limits, no thermal model | Thermal model of the structure |
| H3 | Capture sensing | Tower ranging (stated noise) + booster navigation; arm load sensing as a message to the booster | Vision-based relative navigation (later) |
| H4 | Arm model | Rigid arms with vertical spring-damper compliance and actuated closing angle; penalty contact as for the legs | Flexible arms (later, if loads demand) |
| H5 | Capture criteria | CAP-1 to CAP-8, placeholder limits set by analysis in the tower-capture phase (Phase 26) | Fewer criteria |
| H6 | Entry guidance | Bank-angle modulation, predictor-corrector, g and heating constraints | Reference-trajectory tracking (Apollo style) |
| H7 | Radiative heating | Not modelled in the first version, stated as a limitation for lunar return | Simple radiative correlation now |
| H8 | Requirements and V&V | Sections 4 to 6 as the expansion's requirements, matrix and plan, added to the existing set | Separate specification |

## 8. References (checked against the documents in the phase that uses them)

- K. Sutton and R. A. Graves, "A general stagnation-point convective heating equation for arbitrary
  gas mixtures", NASA TR R-376, 1971 (heating indicator).
- U.S. Standard Atmosphere, 1976 (NOAA/NASA/USAF), tables to 1000 km.
- F. J. Regan and S. M. Anandakrishnan, *Dynamics of Atmospheric Re-Entry*, AIAA (entry corridor,
  guidance).
- Apollo entry and free-return mission reports (NASA technical notes) for external validation
  comparisons (section 6.1; none made yet).

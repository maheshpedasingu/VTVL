# VTVL expansion, Part 1: audit, concept of operations, two-stage architecture, roadmap

Status: **approved by the owner on 2026-11-27** (tracker #16; DECISIONS 2026-11-27), as revised that
day. Written 2026-11-23 as Proposed; **revised 2026-11-27** for the results of Phases 12 to 21
(status notes in sections 1 and 3; section 4 replaced by the approved, amended E8 scope; section 5
gains the actual phases; section 6 gains a status line). The earlier text is in the Git history.
Answers section 7 of the Mission Expansion Addendum (`docs/directives/MISSION_EXPANSION_ADDENDUM.md`).
Status words follow Part 3 section 6.4.

The addendum asks for 13 deliverables. They are delivered in three parts, each reviewed before the
next is written, because later ones depend on decisions made here:

| Part | Deliverables (addendum numbering) |
| --- | --- |
| **1 (this)** | Architecture audit; 1 Concept of operations; 2 Two-stage vehicle architecture; 13 Roadmap; the decisions that shape everything else |
| 2 | 5 Orbital mechanics research plan; 6 Earth–Moon gravitational model plan; 4 Spacecraft Earth–Moon mission architecture; 7 Stage separation and multi-vehicle dynamics |
| 3 | 3 Booster recovery architecture; 8 Tower capture specification; 9 Atmospheric entry and recovery; 10 System requirements; 11 Traceability matrix; 12 Verification and validation plan |

As everywhere in VTVL, the vehicles are **hypothetical**: inspired by the general architecture of a
reusable super-heavy booster and spacecraft, never a reproduction of a real vehicle's
specifications, software or performance.

## 1. Architecture audit: what the existing VTVL supports

> **Status 2026-11-27:** the table below is the audit of 23 November (Phases 1 to 10). Since then a
> separate library and program, `vtvl_orbit`, provide the round rotating Earth, J2, the Moon (G2,
> G3), transfers, the free return, entry, the ascent to orbit and the recovery analysis. **The hop
> (VTVL-H1) and its executive, flight software and tests are unchanged (E1).** The expansion work
> does not yet use the Phase 9 flight-software interface: its guidance runs inside `vtvl_orbit` on
> true states (E6 note; FSW-10 not met for the expansion vehicles).

| Area | Today (Phases 1 to 10) | Needed for the expansion | Reuse |
| --- | --- | --- | --- |
| Earth model | Flat, non-rotating local frame (ENU at the pad), inverse-square gravity (decision D2) | Round, rotating Earth; inertial (ECI) and Earth-fixed (ECEF) frames; J2 at least; launch-site latitude and Earth rotation in the ascent | Frame and quaternion code (V-05, V-06); D2 stays for VTVL-H1 |
| Atmosphere | US Standard Atmosphere 1976 to 86 km, vacuum above (V-07) | Same for ascent and booster return; entry needs density to 120-150 km | The model, extended upward |
| Vehicle | One rigid body, one gimballed engine, cold-gas roll RCS, mass model fixed + one propellant load, axial drag + cross-flow | Two vehicles, mated then separate; engine clusters with engine-out; aerodynamic control surfaces (grid fins, flaps); heat shield; several propellant tanks | Rigid-body dynamics, engine model, mass-property derivatives, jet damping, actuator models |
| Integration | RK4, fixed 1 ms tick (V-12) | Days of coast (3 days = 2.6e8 ticks at 1 ms: impractical); stiff contact at tower capture | RK4 for powered and contact phases; a new step strategy for coast (decision E4) |
| Simulation executive | One vehicle, one flight computer | Several vehicles, each with its own flight computer, sensors and events; coordinated mission time | The Phase 9 interface: one `vtvl_fsw` process per vehicle fits as it is |
| Navigation | 19-state EKF: IMU, GNSS, barometer, radar altimeter, local frame | Ascent and booster return as today but on a round Earth; orbit determination; deep-space navigation (ground tracking or optical) | EKF structure, delayed measurements, fault monitor |
| Guidance | Hop ascent, landing profile with feedback; offline convex landing tool (P8-14) | Two-stage ascent to orbit, boostback, booster entry and landing burn to a tower, orbital manoeuvres, TLI, LOI, TEI, entry guidance | The convex tool for booster landing studies (P8-12 foresaw this) |
| Contact | Four spring-damper legs, collision frusta | Ship legs (as today); booster catch on tower arms (new contact geometry) | The contact model and its verification pattern |
| Fault management | FM-01 to FM-12 for one vehicle | Per vehicle; engine-out in clusters; separation and capture aborts | All of it, per vehicle |
| Telemetry, viewer | One vehicle per run (replay v1, stream v1) | Several vehicles, celestial bodies, frames | New schema versions (Part 2) |
| Process | Decisions, verification by analysis and tests, mutation checks, SIL equality | Same discipline | All of it |

**Findings that change the plan.**
1. **The fixed 1 ms step cannot carry an Earth–Moon mission.** A three-day coast is 2.6e8 steps:
   about 40 minutes per run at the hop's measured 1.1e5 steps/s (MATHEMATICAL_MODEL.md, run-time note), for no
   accuracy gain, and every Monte Carlo run would pay it. Coast phases
   need an adaptive integrator; powered and contact phases keep the fixed step (decision E4).
2. **D2 (flat Earth) holds for the hop only.** The expansion needs a round, rotating Earth; D2 is
   kept for VTVL-H1 and superseded for expansion missions only (E1).
3. **A single-launch lunar orbit mission is not feasible for a fully reusable two-stage vehicle**
   without orbital refuelling (section 3.2). This shapes the whole mission design (E2).
4. **The Phase 9 process architecture already scales to several vehicles**: each vehicle's flight
   software is its own program behind the same messages, which is what the addendum requires
   ("independent flight computers").

## 2. Concept of operations

### 2.1 Entities

Launch vehicle stack (booster + spacecraft, mated), booster, spacecraft, Earth, Moon, launch pad,
booster recovery tower, spacecraft landing site (or a separate hypothetical spacecraft tower).
Each vehicle has its own dynamics, propulsion, sensors, flight computer, events and telemetry; the
executive owns time and the environment.

### 2.2 Mission phases

| Phase | Vehicles | Starts when | Ends when | Main frame | Integration |
| --- | --- | --- | --- | --- | --- |
| A1 Pad and ignition | Stack | Countdown T-10 s | Liftoff (thrust > weight, hold-downs released) | ECEF / pad ENU | Fixed step |
| A2 Powered ascent | Stack | Liftoff | Booster cutoff (guidance) | ECI | Fixed step |
| A3 Stage separation | Booster + spacecraft | Separation command | Clearance distance reached | ECI | Fixed step, both bodies |
| B1 Boostback and coast | Booster | Clearance | Entry interface (about 70 km) | ECEF | Fixed step |
| B2 Entry, descent, landing burn | Booster | Entry interface | Tower approach gate | ECEF | Fixed step |
| B3 Tower approach and capture | Booster + tower | Approach gate | Captured and stable, or abort | Tower frame | Fixed step, contact |
| C1 Spacecraft ascent | Spacecraft | Clearance | Orbit insertion cutoff | ECI | Fixed step |
| C2 Earth orbit coast | Spacecraft | Cutoff | TLI ignition (or deorbit) | ECI | Adaptive |
| D TLI and transfer | Spacecraft | TLI ignition | Lunar sphere of influence (or periselene approach) | ECI, then Earth–Moon | Fixed during burn, adaptive in coast |
| E1 Lunar flyby | Spacecraft | Approach | Leaves the Moon's vicinity (unbound) | Moon-centred inertial | Adaptive |
| E2 Lunar orbit operations | Spacecraft | LOI ignition | TEI ignition | Moon-centred inertial | Adaptive, fixed for burns |
| F Return | Spacecraft | TEI (or flyby exit) | Entry interface (about 120 km) | ECI | Adaptive |
| G Entry and recovery | Spacecraft | Entry interface | Landed (or captured) and settled | ECEF / site ENU | Fixed step, contact |

Every transition is an event produced by a guidance algorithm or a physical condition, logged with
its reason (as the hop's state machine does today), never by a timer in the visualization.

### 2.3 Mission profiles

| Profile | Phases | Purpose |
| --- | --- | --- |
| P0 Hop (existing) | VTVL-H1 | Baseline, regression |
| P1 Suborbital stack test | A, B (booster only) | Staging and booster recovery without orbit |
| P2 Orbital | A, B, C, then deorbit and G | Two-stage to orbit, both recovered |
| P3 Lunar flyby (free return) | P2 + D, E1, F, G | First Earth–Moon mission |
| P4 Lunar orbit | P2 + propellant loaded in orbit (E2) + D, E2, F, G | Full mission |

## 3. Two-stage vehicle architecture

> **Status 2026-11-27:** sized by the Phase 17 tool (E3; assumptions S-01 to S-04, all
> hypothetical): liftoff mass 2888.7 t for a 100 t payload (`config/vehicles/expansion_sized.toml`).
> The Phase 18 ascent flies it to a 200 km, 28.5 deg orbit with a 9.27 t propellant margin; its exit
> gates AV-1 to AV-3 pass (analysis, truth-fed guidance). The booster's 99.3 t return reserve does
> not allow any studied recovery (Part 3 section 1). The P3/P4 table below was recomputed by the
> tool (the 2026-11-24 correction).

### 3.1 Configuration

- **Booster (working name VTVL-B1).** Cylindrical tank stack, engine cluster with central gimballed
  engines, grid fins for entry and approach control, catch interfaces near the top for the tower
  arms, no landing legs.
- **Spacecraft (VTVL-S1).** Cylindrical tank stack with nose section, forward and aft flaps for
  belly-first entry, heat shield on the windward side, sea-level and vacuum engines, landing legs
  (capture interfaces studied separately, as a hypothetical concept only).
- **Interstage.** Separation by booster cutoff and spacecraft ignition after a coast gap, or a
  mechanical push; the separation mechanism is a Part 2 trade.

Dimensions and masses are **not** copied from any real vehicle. They come from a sizing study
(Part 2, decision E3) driven by mission requirements, and live in vehicle files like `h1.toml`.

### 3.2 Why the mission design must include refuelling or stay a flyby

The spacecraft's propellant needs beyond low Earth orbit follow from the rocket equation,
m_propellant = m_dry (exp(dv / (Isp g0)) - 1). Representative values: TLI about 3.1 km/s from LEO
(NASA's COMPASS study uses 3.107 km/s), LOI to a 100 km lunar orbit about 0.82 km/s, TEI about
0.85 km/s, plus 0.15 km/s corrections and 0.1 km/s for the final landing after aerobraking. With a
hypothetical vacuum Isp of 375 s:

| Profile | dv beyond LEO | Mass ratio | Propellant in LEO, dry 60 t | dry 100 t | dry 150 t |
| --- | --- | --- | --- | --- | --- |
| P3 free-return flyby | 3.3 km/s | 2.45 | 87 t | 145 t | 218 t |
| P4 lunar orbit and return | 5.0 km/s | 3.89 | 174 t | 289 t | 434 t |

*Caveat (2026-11-27): the table assumes zero lunar payload and no cryogenic boil-off.*

*Correction 2026-11-24 (Phase 17): the P4 row first read 3.92 / 175 t / 292 t / 437 t. The exact
values are exp(5000 / (375 x 9.80665)) = 3.8947 and 173.7 / 289.5 / 434.2 t; the sizing tool's
test (`python/tests/test_sizing.py`) found the difference. The conclusions are unchanged.*

A fully reusable spacecraft reaches orbit with little propellant left, because its own dry mass
and heat shield must climb with it. A flyby is within reach of a single launch; a lunar orbit and
return needs roughly three times the spacecraft's dry mass in propellant **in orbit**. So either:

- **(a)** P3 flyby only; or
- **(b)** propellant transfer in orbit (tanker launches, rendezvous, transfer); or
- **(c)** an expendable or partly expendable configuration; or
- **(d)** a much smaller dry mass fraction than reusability allows.

Recommended (E2): **P3 first (no refuelling), then P4 with the refuelling represented as a
documented, explicit event** ("propellant loaded in LEO: N t") whose feasibility rests on the
tanker count computed by the sizing tool, not on a simulated rendezvous. Rendezvous and transfer
remain a later, separate domain. The simulation must say this assumption wherever P4 results are
shown.

## 4. What can honestly be ready by 31 December 2026

**Revised 2026-11-27 to the approved, amended E8.** The 31 December date is no longer mandatory
(owner, 2026-11-27): the scope below stands, and no step is shortened to meet a date. The scope first written here (documents,
orbital module, sizing tool, a demonstration of "hop + orbit propagation") is superseded; the
original text is in the Git history.

| By 31 Dec 2026 (E8 amended) | State on 2026-11-27 |
| --- | --- |
| Expansion documents (Parts 1 to 3) updated for Phases 12 to 21 and reviewed by the owner | Updated (this revision); review pending |
| Orbital mechanics module: frames, two-body and J2, adaptive integration, elements, verified | **Implemented and verified** (Phases 12 to 12c), extended by Phases 13 to 16 |
| Python sizing tool with the P3/P4 propellant analysis | **Implemented and tested** (Phase 17) |
| One reproducible demonstration of four components: the hop, the ascent to orbit, orbit propagation, the Phase 19 to 21 recovery finding (infeasible) | **Not built**: Phase 22 specification to be approved first |

| Not before 2027 (Phases 23 to 31, section 5) |
| --- |
| Multi-vehicle 6-DoF ascent and separation (MV-01, F7 to F9); flight software for the booster and spacecraft (E6) |
| 6-DoF booster recovery (closure report section 9) and tower capture (H3 to H5) |
| Earth-Moon operations beyond the P3 design: midcourse, LOI, TEI, P4 (SC-02, SC-03) |
| Spacecraft landing (REC-01); orbital and lunar visualization |

No new capability is added for the demonstration: it packages what is implemented and tested.

## 5. Roadmap

**Original plan (2026-11-23), superseded.** Kept as written. Its phase numbers are **not** the
phases done: those are in the second table below, and the work still to do is renumbered from
Phase 23 in the third table, so that no number means two things.

| Phase | Content | Depends on | Target |
| --- | --- | --- | --- |
| 11 | Expansion documents, Parts 1 to 3; visualization audit (directive section 20) | This review | 6 Dec 2026 |
| 12 | Orbital mechanics module (frames, propagation, elements, adaptive integration), Python reference and C++ core | 11 | 20 Dec 2026 |
| 13 | Vehicle sizing tool; reproducible demonstration and documentation | 11, 12 | 31 Dec 2026 |
| 14 | Round rotating Earth in the executive; multi-vehicle executive (one flight computer process per vehicle); telemetry and replay schema v2 | 12 | Q1 2027 |
| 15 | Two-stage ascent and stage separation (Mission A), 6-DoF | 13, 14 | Q1 2027 |
| 16 | Booster return, entry, landing burn (Mission B without capture) | 15 | Q2 2027 |
| 17 | Tower and capture mechanics (Mission B complete) | 16 | Q2 2027 |
| 18 | Spacecraft orbit insertion and orbital navigation (Mission C) | 15, 12 | Q2 2027 |
| 19 | Earth–Moon transfer: patched conics, then numerical Earth–Moon gravity with an ephemeris (Mission D) | 18 | Q3 2027 |
| 20 | Lunar flyby and lunar orbit operations (Mission E) | 19 | Q3 2027 |
| 21 | Return and atmospheric entry (Missions F, G), spacecraft landing | 20, 16 (entry methods) | Q4 2027 |
| 22 | Visualization expansion, scene by scene as each mission phase exists (directive) | 14 onward | Continuous from Q1 2027 |

Each phase keeps the project's exit gates: decisions recorded, verification by analysis and
tests, mutation checks, Windows and Linux passing, the owner's approval.

**The phases actually done (2026-11-27).** The numbering above was the plan; the work took a
different order, as analysis in `vtvl_orbit` rather than in the 6-DoF executive:

| Phase | Content | Status |
| --- | --- | --- |
| 11 | Expansion documents Parts 1 to 3 | Written 2026-11-23; revised 2026-11-27 |
| 12, 12b, 12c | Orbital module; transfers and CR3BP; time, analytic Moon, G2 | Implemented, verified |
| 13 | P3 free-return design | Implemented, verified |
| 14 | JPL ephemeris, G3 | Implemented, verified |
| 15, 16 | Entry corridor; entry guidance (3-DoF) | Implemented, verified |
| 17 | Vehicle sizing | Implemented, tested |
| 18, 18b, 18c | Ascent to orbit (3-DoF point mass), exit gates, provenance | Implemented, verified (analysis) |
| 19, 20, 21 | Booster recovery: return to launch site, downrange, trade study (3-DoF) | Implemented, tested; **closed, infeasible** |
| 22 | The reproducible demonstration (E8 amended; the 31 December date no longer mandatory) | Specification approved in part, amended 2026-11-27, awaiting approval of the amended text; **not built** |

**Remaining roadmap (renumbered 2026-11-27; replaces Phases 14 to 22 of the original plan).** Six
degrees of freedom and flight software, as the original plan intended; the 3-DoF analysis already
done is a reference for each, not a substitute. Targets are the original plan's, indicative only:
none is a commitment, and none starts before its specification is approved.

| Phase | Content | Original plan phase | Done so far (3-DoF analysis, truth-fed) | Depends on | Indicative target |
| --- | --- | --- | --- | --- | --- |
| 23 | Round rotating Earth in the 6-DoF executive; multi-vehicle executive (one flight-software program per vehicle, E6); telemetry and replay schema v2 | 14 | Frames and gravity in `vtvl_orbit` (12 to 12c) | 22 | Q1 2027 |
| 24 | Two-stage 6-DoF ascent and stage separation with the stroke (Mission A; F7, F8) | 15 | Ascent to orbit, separation impulse (18 to 18c) | 23 | Q1 2027 |
| 25 | 6-DoF booster return, entry and landing burn (Mission B without capture), only after its own specification is approved (closure report section 9) | 16 | Recovery closed as infeasible (19 to 21) | 24; that approval | Q2 2027 |
| 26 | Tower and capture mechanics (Mission B complete; H3 to H5, CAP-1 to CAP-8) | 17 | None | 25 with a feasible recovery | Q2 2027 |
| 27 | Spacecraft orbit insertion and orbital navigation as flight software (Mission C; F6) | 18 | Insertion on true states (18) | 24 | Q2 2027 |
| 28 | Earth–Moon transfer flown with navigation and midcourse corrections (Mission D) | 19 | P3 free-return design at G2 and G3 (12b, 12c, 13, 14) | 27 | Q3 2027 |
| 29 | Lunar flyby and lunar orbit operations (Mission E; P4 LOI and TEI) | 20 | None | 28 | Q3 2027 |
| 30 | Return, entry and spacecraft landing (Missions F and G; REC-01, ENV-12) | 21 | Entry corridor and guidance (15, 16) | 29; 25 (entry methods) | Q4 2027 |
| 31 | Visualization expansion, scene by scene (Phase 10 expansion directive) | 22 | None | 23 onward | Continuous from Q1 2027 |

**E4 amended (E4-A1, approved 2026-11-27).** The deviation found in this revision (Phase 18 to 21
powered flight integrated with adaptive DOP853, rtol 1e-10 ascent and 1e-9 recovery, events
located, while E4 said fixed-step RK4) is now a scoped amendment: the hop keeps fixed-step RK4;
`vtvl_orbit`'s 3-DoF analysis programs may use DOP853 with documented relative and absolute
tolerances and event-location settings; future 6-DoF simulation keeps RK4 unless a separate decision
changes it. Evidence (DECISIONS 2026-11-27): the ascent records its solver settings, locates its
events to 1e-10 s with tests, and has an L5 convergence study (rtol 1e-8 to 1e-12 change the margin
by under 1 kg and the losses by under 0.01 m/s). The recovery does not record its solver settings,
has no dedicated event-location test and no convergence study (E4-A1-G1 to G3). **Disposition
(owner, 2026-11-27):** E4-A1-G1, the recovery output recording its effective solver settings (rtol, atol,
step limit, event-location tolerance), is an **exit gate of Phase 22**; E4-A1-G2, a dedicated
event-location accuracy test, and E4-A1-G3, a recovery convergence study, are **formally deferred** to the
6-DoF recovery specification (Phase 25), because recovery is closed as infeasible, Phase 22 only
reproduces that finding, and every studied case misses its limits by wide margins, not at a
numerical boundary. Until then the recovery results carry these two gaps as stated limitations.
Tolerances bound integration error only; they are not evidence of physical accuracy.

## 6. Decisions to approve

Status 2026-11-27: E1 to E5 approved; E6 and E7 approved with notes, E8 approved amended (the
31 December date no longer mandatory); E4 amended by E4-A1 (section 5), the row below kept as
approved on 2026-11-23. See DECISIONS.md.

| ID | Decision | Recommended | Alternatives |
| --- | --- | --- | --- |
| E1 | Relation to the baseline | VTVL-H1 and every existing test stay as they are; D2 (flat Earth) stays for the hop and is superseded for expansion missions only | Migrate the hop to the round Earth now |
| E2 | Lunar mission and propellant | P3 free-return flyby first; P4 lunar orbit later, with propellant loaded in LEO as an explicit, documented assumption sized by the tanker analysis | P4 without refuelling (needs a non-reusable design); simulate rendezvous and transfer |
| E3 | Vehicle size | Sized by our own tool from mission requirements (payload, Isp, structural fractions as stated assumptions); no real vehicle's numbers | Adopt published dimensions of a real vehicle (must be sourced, and risks implying a reproduction) |
| E4 | Time integration | Fixed-step RK4 (as now) for powered, separation and contact phases; adaptive (embedded Runge-Kutta, e.g. Dormand-Prince 8(5,3)) for coast, switching at events | Fixed step everywhere (too slow); adaptive everywhere (contact and actuator dynamics suffer) |
| E5 | Frames and ephemeris | ECI (Earth-centred inertial, J2000 axes), ECEF (rotating), pad ENU, Moon-centred inertial; Moon position first from an analytic mean-element model, later from a published JPL ephemeris file (checked licence) | Circular Moon orbit only |
| E6 | Flight computers | One flight-software program per vehicle, each behind the Phase 9 interface; the booster and spacecraft never share software state | One program with two instances inside |
| E7 | Documents | `docs/expansion/` in the repository, Markdown, versioned with the code; copies in the claude.ai project | Separate document tool |
| E8 | Scope by 31 Dec 2026 | Section 4: documents, orbital module, sizing tool, demonstration. The Earth–Moon mission is a 2027 objective and is not claimed before it is tested | Start multi-vehicle 6-DoF in December |

## Sources

- NASA COMPASS lunar lander study values for TLI (3.107 km/s) and LOI (0.819 km/s) to a 100 km
  lunar orbit, as quoted in a course project using them as representative estimates:
  https://obraitsch.github.io/assets/files/462ProjectPaper.pdf
- Delta-v to low Earth orbit of about 9.4 km/s including 1.5 to 2 km/s of drag and gravity
  losses: https://en.wikipedia.org/wiki/Delta-v_budget
- The rocket equation and the propellant table in section 3.2 are computed here; Isp 375 s and
  the dry masses are stated assumptions, not data.

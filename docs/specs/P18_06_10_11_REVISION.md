# Revised P18-06, P18-10 and P18-11: specification for review (PROPOSED)

**Status:** Approved 2026-11-25 and implemented (MATHEMATICAL_MODEL section 37). Proposed earlier on 2026-11-25. Written from Mahesh Pedasingu's review instructions of the
same date; recorded by Claude (AI assistant).

**When it was proposed, nothing here was implemented.** The current code (commit 774b2cf, validated on
Windows: 258 C++ tests and 212 Python tests) is the baseline. It stays unchanged until this
specification is approved. After approval, implementation must keep every existing test passing
and must not change any validated result unless this document says so.

The items that were open were decided on 2026-11-25 (section 6).

---

## 1. Verification levels (used by all three decisions)

| Level | Name | What it shows | What it does NOT show |
| --- | --- | --- | --- |
| L1 | Unit | One function or property behaves as specified (C++, GoogleTest) | That the parts work together |
| L2 | Integration | A representative solved ascent, through `solve` and the CLI, meets the gate | That the equations are right |
| L3 | Independent implementation | The separately written Python reference gives the same numbers | Physical validity: two codes can share a wrong assumption |
| L4 | Analytical | Cases with a closed-form answer (section 2.4) are reproduced | Behaviour outside those cases |
| L5 | Numerical convergence | Results do not depend on integrator tolerance, sample interval or solver tolerance beyond stated bounds | That the model is physically right |
| L6 | Platform | L1 to L5 pass on the Windows laptop (MSVC) and in CI (gcc, clang) | Anything not covered by L1 to L5 |

**No level here establishes physical validity.** That needs comparison with measured flight
data or a qualified independent tool, and there is none. The ascent model's stated limitations
remain: point mass, placeholder drag and staging values, no winds, no engine dynamics. A gate
that passes means "the code does what this document specifies, verified at the listed levels."
It does not mean "a real vehicle would do this."

**A phase is verified** only when every gate passes at L1 to L5 and the L6 runs (Windows full
run, CI) pass.

---

## 2. P18-06 revised: exit gates

### 2.1 AV-1: orbital insertion

**Frame.** The model's Earth-centred inertial frame (ECI):
- origin at the Earth's centre, z along the rotation axis;
- x through the pad's meridian at t = 0;
- the frame does not rotate, and it is not J2000.

**Units:** SI (m, m/s, s). Angles are reported in degrees.

**Evaluated** on the integrator's state (r, v) at the cutoff time t_cut, the spacecraft's
commanded burn end. Nothing is interpolated or propagated after cutoff.

| Quantity | Definition | Target | Provisional tolerance |
| --- | --- | --- | --- |
| Radius error | e_r = abs(r) - r_T: geocentric radius magnitude minus target radius (NOT a 3-D position error; the along-orbit position is free) | r_T = 6,378,137 + 200,000 = 6,578,137 m | abs(e_r) <= 0.1 m |
| Flight-path angle | gamma = asin(r.v / (abs(r) abs(v))): inertial velocity's angle above the local horizontal | 0 | abs(gamma) <= 1e-6 deg (1.7e-8 rad) |
| Speed error | e_v = abs(v) - sqrt(mu / r_T): inertial speed minus the two-body circular speed at the TARGET radius | 7,784.26 m/s | abs(e_v) <= 1e-4 m/s |
| Inclination error | e_i = acos(h_z / abs(h)) - i_T, h = r x v | i_T = 28.5 deg | abs(e_i) <= 1e-6 deg |

The right ascension of the ascending node, the argument of latitude and the time of insertion
are free (not targeted).

**What the tolerances are.** They are the convergence tolerances of the Newton guidance solve:
the numerical precision to which the commanded orbit is hit within the model. They are not
physical requirements, nor a claim about real insertion accuracy. They are provisional until
L5 (section 2.5) shows that the margin and losses do not depend on them.

**Two-body note.** The targets are two-body (circular) conditions, but the model has J2. The
osculating orbit at cutoff is therefore slightly eccentric. The osculating perigee and apogee
altitudes at cutoff are REPORTED (from `elements.hpp`), not gated.

**Fails if:**
- the guidance does not converge;
- the flight terminates before cutoff (any reason in section 3.3);
- any of the four errors exceeds its tolerance.

### 2.2 AV-2: flight constraints

A trajectory passes AV-2 only if AV-1 passes, EVERY applicable constraint below holds, and the
margin is >= 0. Every violated constraint is listed with its measured value. None is hidden or
rounded away.

| # | Constraint | Definition | Limit (status) | How it is checked |
| --- | --- | --- | --- | --- |
| C1 | Thrust acceleration | a_T = F / (m g0) | <= 4.0 g (S-06, approved) | Every 1 s sample and every event; the sampled maximum refined between samples by golden section (as max-q is now); tolerance 1e-9 relative |
| C2 | Dynamic pressure | q = rho abs(v_rel)^2 / 2 | q_limit: none set (S-06: recorded, not limited); applies when set | Refined maximum as now |
| C3 | Throttle feasibility | tau within [tau_min, tau_max] while thrusting | [0.40 UNRESOLVED, 1.00] (P18-04, approved) | Every sample; and C1 must hold with tau inside the range (a clamp that cannot hold 4 g is a C1 violation, reported with the throttle at its bound) |
| C4 | Separation | momentum conserved; relative speed = separation_dv | 1 m/s (P18-08, approved, UNRESOLVED) | abs(m_s dv_s + m_b dv_b) <= 1e-6 kg m/s; relative speed within 1e-9 m/s |
| C5 | Ignition conditions | stage clearance d (centre to centre) and q at ignition | d >= 2 m, q <= 1 kPa, within 10 s of MECO + 3 s (P18-08, approved, UNRESOLVED) | At the ignition event |
| C6 | Booster reserve kept | booster mass at MECO = booster dry + return reserve | from the sizing file (P17-04) | Within 1e-4 kg (event on the mass) |
| C7 | Spacecraft reserve kept | margin = m(t_cut) - payload - ship dry - ship reserve | margin >= 0 kg | At cutoff |
| C8 | No ground contact | section 3 | none during ascent | Event (section 3) |

**Reported for every trajectory:** each constraint's measured extreme, its limit, and pass or
fail.

### 2.3 AV-3: loss accounting

**Definitions and sign convention.** Losses are positive when they reduce the inertial speed
gained. With v_hat = v / abs(v) (inertial), u the unit thrust direction, F the thrust, g the
gravitational acceleration (J2) and a_D the drag acceleration:

    I   = integral over thrusting time of F/m dt  +  sum over separations of delta-abs(v)   (ideal dv, >= 0)
    L_g = - integral of g . v_hat dt          (gravity loss: positive while climbing)
    L_D = - integral of a_D . v_hat dt        (drag loss: >= 0 by construction)
    L_S =   integral of (F/m)(1 - u . v_hat) dt   (steering loss: >= 0, zero when thrust is along v)

**Identity.** It follows exactly from d abs(v)/dt = (F/m) u.v_hat + g.v_hat + a_D.v_hat:

    I - (L_g + L_D + L_S) = abs(v(t_cut)) - abs(v(0)),   abs(v(0)) = omega_E rho_pad (pad's inertial speed)

**AV-3 passes** if all of:
- abs(residual) <= 1e-4 m/s;
- L_D >= 0 and L_S >= 0;
- L_g > 0 for an ascent to orbit.

The sign conditions also catch accounting errors.

**Comparison with the sizing allowance.** S-04 assumed 1600 m/s, a preliminary allowance. The
flown total L = L_g + L_D + L_S is REPORTED against it as WITHIN or EXCEEDS, with the ratio:
- EXCEEDS is a **sizing finding** to review (the sizing may not be conservative). It does not
  fail AV-3.
- Nothing in the simulation is adjusted to meet 1600 m/s.
- **This changes the current behaviour**, where AV-3 fails when L > 1600 m/s.

### 2.4 Verification required per gate

| Gate | L1 unit | L2 integration | L3 independent | L4 analytical | L5 convergence |
| --- | --- | --- | --- | --- | --- |
| AV-1 | `orbit_errors` on hand-built states (circular, radial, polar, retrograde) with known answers | nominal solve, and 3 off-nominal scenarios (trigger 30 and 80 m/s, coast 6 s) | Python flies the C++ steering into the orbit and solves its own steering | after cutoff, coasting with J2 off, the orbit stays circular to 1e-6 relative (Kepler, `kepler.hpp`) | margin and losses change by under 1 kg and 0.01 m/s when the tolerances are tightened or loosened 10x |
| AV-2 | each constraint C1 to C8 with a case that passes and one that fails | the same scenarios; the infeasible-search case | measured extremes agree (tolerances as now) | vacuum, no rotation, gravity-free, constant Isp: rocket equation to 1e-9 relative; separation momentum exact | max acceleration and max-q change by under 1e-6 relative for sample intervals of 0.5, 1 and 2 s and rtol 1e-8 to 1e-12 |
| AV-3 | identity on short hand-built flights; sign checks | nominal and off-nominal scenarios | losses agree within 1 mm/s | gravity-free and drag-free: all losses 0; a pure vertical vacuum burn: L_S = 0 and L_g = integral of g dt | residual and losses converge over rtol 1e-8 to 1e-12 |

**L4 analytical cases** need model switches that the ascent model does not have yet: gravity
off, atmosphere off, Earth rotation off, J2 off. These are for tests only, OFF in every
scenario, and the CLI rejects them unless `--test-model` is given.

**L5 and L6:** the convergence tests are full-validation tests (T-01); L6 is the Windows full
run and CI.

---

## 3. P18-10 revised: ground contact and integration safety

### 3.1 Contact definition

**Terrain surface:**
- the WGS 84 ellipsoid at the pad's height (0 m), with no terrain model;
- a terrain model, if one is ever added, replaces this surface;
- decided: the ellipsoid until then (section 6).

**Reference geometry:**
- contact is the vehicle's lowest point reaching the terrain, i.e. the geodetic height of the
  centre of mass, minus a configured offset h_ref along the local vertical, falls to zero;
- the vehicle has no shape yet (S-07), so h_ref = 0 m (the centre of mass), an UNRESOLVED
  placeholder (decided, section 6).

**Arming:**
- the vehicle stands on the pad at t = 0, so detection is disarmed until the vertical rise ends
  (the first pitch-over event);
- by then the vehicle is about 290 m up, and no ascent case comes near the ground before it.

**Detection:**
- contact is an event, h(t) - h_ref = 0 falling, bracketed at every integration interval;
- it is located to 1e-10 s by the same Illinois method as the other events, so a crossing within
  an interval is found;
- the state at contact is interpolated by re-integration, not taken from a sample.

### 3.2 Scope

- **Ascent phases:** ground contact in the ascent phases (pitch-over, gravity turn, coast,
  ignition wait, spacecraft) ends the trajectory with **GROUND_IMPACT**.
- **Landings excluded:** intentional landing phases are not covered by this rule. The landing
  simulator (`vtvl_sim`) keeps its touchdown model (LND-01), and its tests stay as they are. If
  ascent and landing are ever joined in one run, the rule is armed only in ascent phases. A test
  checks that a phase marked as landing does not raise GROUND_IMPACT.

### 3.3 Termination record

Every flight ends with exactly one reason:

| Reason | Meaning |
| --- | --- |
| CUTOFF | the commanded spacecraft cutoff (normal end) |
| GROUND_IMPACT | unintended terrain contact (section 3.1) |
| STEP_LIMIT_EXCEEDED | an interval needed more integration steps than allowed (section 3.4) |
| PROPELLANT_DEPLETED | the spacecraft ran dry before cutoff |
| IGNITION_CONDITIONS_NOT_MET | C5 not met within the wait |
| PHASE_EVENT_NOT_REACHED | a phase's ending event did not occur within its time limit |
| INVALID_INPUT | rejected before flight (section 4) |

**Recorded with it, in the JSON and the library:**
- the simulation time and the phase;
- the full state (r, v, m and the loss integrals);
- the geodetic height;
- the integration counts for the whole flight: accepted steps, rejected steps, right-hand-side
  evaluations;
- the human-readable message.

### 3.4 Step limit

- **Limit:** max_steps_per_second = 200,000, configurable, recorded in the effective
  configuration.
- **How it is applied:** per 1 s interval it is 200,000; for an interval of length dt it is
  ceil(200,000 dt), and at least 3 (one accepted step and two rejections, so the very short
  integrations of event location can always complete; clarified during implementation).
- **When exceeded:** the flight ends with STEP_LIMIT_EXCEEDED at the interval's start state,
  with the counts.

### 3.5 Tests (to add)

1. **Ground crossing:** a kick that flies into the ground ends with GROUND_IMPACT, with h at
   contact = 0 within 1e-6 m and the time located to 1e-9 s.
2. **Inside one interval:** a crossing between two 1 s samples is still found.
3. **Contact boundaries:** a trajectory skimming above the terrain by 1 m does not trigger.
   h_ref > 0 triggers earlier, by the expected amount. On the pad (before arming), nothing
   triggers.
4. **Intentional landing:** a phase marked as landing does not raise GROUND_IMPACT, and the
   landing simulator's touchdown tests are unchanged.
5. **Step limit:** a limit set very low (e.g. 10) ends with STEP_LIMIT_EXCEEDED and the counts;
   the default limit is never reached in the nominal or sweep scenarios.
6. **Record:** every termination reason above is produced by a test, and the JSON carries the
   time, state, counts and reason.
7. **L3:** the Python reference produces the same reason, the same contact time within 1e-6 s,
   and the same state within the existing tolerances.

---

## 4. P18-11 revised: scenario configuration

### 4.1 Authority

- **The scenario file:** `config/ascent/expansion_ascent.toml` is the single authoritative,
  hand-maintained ascent scenario.
- **The vehicle file:** `config/vehicles/expansion_sized.toml` stays the generated vehicle
  (P17-04).
- **No C++ TOML parsing** at this stage.

### 4.2 Python: read and validate

- **Required fields:** every field in the scenario file is required. A missing field is an
  error naming the table and key. An unknown key is also an error, so a misspelled key is never
  silently ignored.
- **Units:** each field has a stated unit in its key name (`_m`, `_s`, `_pa`, `_mps`, `_deg`) or
  is dimensionless. The validator checks the unit suffix against a schema, and a value given with
  the wrong suffix (e.g. `staging_coast_ms`) is refused.
- **Ranges and consistency:** checked, with the field named:
  - staging_coast >= separation_delay;
  - 0 <= throttle_min <= throttle_max <= 1;
  - booster_tw x throttle_max > 1;
  - kick_min < kick_max;
  - kick_step > 0;
  - the Cd table's Mach numbers increasing.
- **No hidden defaults:** the Python dataclasses keep NO default values for scenario fields.
  Every value comes from the file. A test builds the dataclasses only from the file.

### 4.3 C++: validate independently

- **Every scenario value is required:** the CLI REQUIRES every scenario option. A missing option
  is an error naming it, and the CLI has no scenario defaults.
- **Library structs:** the library's structs keep their defaults only for the C++ unit tests.
  These are built from the same file by the test reader (as now). A test checks that the struct
  defaults equal the file, so the two cannot drift apart unnoticed.
- **Validation:** the C++ repeats the range and consistency checks of 4.2 itself, without relying
  on Python's.

### 4.4 Effective configuration and hash

The program's JSON carries an `effective_configuration` object: every value it flew with, after
parsing, in SI units.

**Hash:**
- Python computes the SHA-256 of a canonical text of that configuration:
  - sorted `key=value` lines;
  - values written as "%.17g" decimals (clarified during implementation: identical in C and
    Python and exactly round-trip; the shortest round-trip forms differ between the languages,
    e.g. "1" against "1.0").
- The C++ computes the SHA-256 of the same canonical text itself, using a SHA-256 routine to be
  added to `src/core` and tested against the FIPS 180-4 example vectors.
- Both hashes are in the JSON; a test checks that they are equal.

**Provenance:** the SHA-256 of the two source files (scenario and vehicle) is also recorded, so
any result can be traced back to the exact files. It is computed by Python and passed through to
the JSON.

### 4.5 Tests (to add)

1. **Missing field:** each missing field, one at a time, is refused by Python (by name).
2. **Unknown key:** refused.
3. **Wrong unit suffix:** refused.
4. **Out of range:** each range check, with one failing value each, in Python and in the C++
   (CLI exit status and message).
5. **Inconsistent values:** coast < separation delay; throttle_min > throttle_max; liftoff
   thrust below weight.
6. **CLI missing option:** each required option missing is refused, naming the option.
7. **Defaults:** the C++ library defaults equal the file; the Python has none.
8. **Hash:** the C++ and Python hashes of the effective configuration are equal. Changing any one
   value changes the hash. The SHA-256 matches the FIPS 180-4 test vectors.
9. **Baseline:** the nominal result (kick 3.162 deg, margin 9,274.18 kg, losses 1,488.42 m/s) is
   unchanged by this restructuring, to 1e-9 relative.

---

## 5. Changes to existing behaviour, if approved

- **AV-3:** flown losses above the 1600 m/s allowance become a reported sizing finding, not a
  gate failure (2.3).
- **AV-1:** osculating perigee and apogee are reported (2.1).
- **C1:** the maximum acceleration is refined between samples (2.2).
- **Ground contact:** now uses an h_ref offset and an event (3.1). With h_ref = 0, the nominal
  results are unchanged.
- **CLI inputs:** the CLI requires every scenario option (4.3), and the Python wrapper already
  passes them all.
- **Validated results:** all nominal and sweep results are expected to stay identical. Any change
  will be reported with its size before acceptance.

## 6. Decided 2026-11-25 (Mahesh Pedasingu, AskUserQuestion)

1. **Terrain:** the WGS 84 ellipsoid at 0 m, labelled as the stand-in until a terrain model exists.
2. **h_ref:** 0 m (the centre of mass). An UNRESOLVED placeholder; the validated results are
   unchanged.
3. **AV-3:** flown losses against the 1600 m/s allowance are a reported finding (WITHIN or
   EXCEEDS, with the ratio). AV-3 passes or fails on the identity and its sign checks only.
4. **Model switches:** added for tests only (gravity, atmosphere, Earth rotation, J2), refused by
   the CLI without `--test-model`.

The specification as a whole stays **Proposed** until it is explicitly approved.

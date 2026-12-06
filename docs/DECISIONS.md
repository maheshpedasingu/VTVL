# VTVL decision record

Each entry records what was decided, when, by whom, and why. A decision changes only by a new
entry that supersedes it; old entries are never edited away.

Status words follow the project scale: Proposed, Approved, Superseded.

## 2026-11-21 - Phase 0 baseline decisions D1-D8

**Approved by:** Mahesh Pedasingu ("start the project", 2026-11-21), accepting the recommended
option for each decision in the Phase 0 Engineering Baseline V1.0.
**Recorded by:** Claude (AI assistant). If any of these was not what you meant to approve,
supersede it with a new entry before Phase 2 starts.

| ID | Decision | Approved option | Reason (short) |
| --- | --- | --- | --- |
| D1 | Mission class | (c) Hop vehicle VTVL-H1 as V1; booster/two-stage later | All core VTVL problems appear in a hop without hypersonics. Confirmed by the expansion addendum (2026-11-21). |
| D2 | Earth model | (b) Flat, non-rotating local frame with inverse-square gravity for V1; frames written so a rotating ellipsoid can be added | Error over a 3 km hop is small and will be bounded by calculation. Expansion uses a round Earth (ENV-02a). |
| D3 | Roll control | (a) Cold-gas RCS thrusters | One gimballed engine cannot produce a roll moment. |
| D4 | C++ to visualiser | (a) Replay files first; live stream in Phase 10 | Deterministic, testable, and the viewer cannot compute motion. |
| D5 | Windows toolchain | (a) MSVC (Visual Studio 2022 Build Tools) + CMake locally; GCC and Clang in Linux CI | Three compilers catch more portability bugs than one. |
| D6 | Configuration format | (a) TOML for human-edited files; JSON for machine-written metadata | Comments allowed, typed values. |
| D7 | Documentation set | (b) 12 merged living documents | Fewer documents to keep consistent with the code. |
| D8 | First guidance algorithm | (a) Classical landing-burn law with feedback; convex guidance in Phase 8 | A baseline must exist before an advanced method. |

## 2026-11-21 - Phase 1 implementation decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P1-01 | Linear algebra for core math | Hand-written `Vec3`, `Mat3`, `Quaternion` (header-only, no dependency) | Eigen now | These types are small, and writing them is part of learning the mathematics. Eigen is still planned for the 15x15 EKF matrices in Phase 5. |
| P1-02 | Frame safety | Naming convention (`q_LB`, `v_B`) checked by review and tests | Compile-time frame tags (`Vec3<Frame::L>`) | Tags catch frame bugs at compile time but make every equation heavier to write while learning. Revisit at Phase 4, when frames multiply. |
| P1-03 | GoogleTest version | v1.17.0, fetched by CMake | System package; older pinned release | Latest tagged release when Phase 1 started. Add a `URL_HASH` after the first successful download. |
| P1-04 | Offline test shim | `tests/support/mini_gtest` used only when `VTVL_USE_TEST_SHIM=ON` | None offline | The workspace that wrote Phase 1 had no network. Real builds use GoogleTest; the shim must never be the only test run. |
| P1-05 | LICENSE file | **Not created** | MIT, Apache-2.0, GPL-3.0, all rights reserved | The license is the owner's decision, not an engineering default. Choose one before the repository is made public. |

## 2026-11-21 - D5 amended

Local toolchain is Visual Studio Build Tools 2026 (MSVC 19.51), CMake 4.4.4; CMakePresets.json uses the 'Visual Studio 18 2026' generator. All 28 unit tests passed under GoogleTest v1.17.0 on this machine, 2026-11-21. Supersedes the 'Visual Studio 2022' wording in D5.

## 2026-11-21 - Phase 2 implementation decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P2-01 | Scenario file reader | Own strict reader for a small TOML subset (`src/sim/toml_subset.*`), cross-checked value by value against Python's `tomllib` | toml++ library | No dependency, strict errors with line numbers, and every accepted file is valid TOML (test_toml_crosscheck.py). Switch to toml++ if the subset becomes limiting. |
| P2-02 | Gravity radius | r0 = 6 356 766 m, the USSA-1976 effective radius, given in the scenario file | Mean Earth radius 6 371 km | Keeps gravity consistent with the Phase 3 atmosphere's geopotential altitude. |
| P2-03 | Phase 2 engine | Vacuum thrust, instant throttle, no transients | Full M-4 now | Atmosphere arrives in Phase 3; the pressure term needs it. Every run.json says so in `model_fidelity`. |
| P2-04 | Sensors in Phase 2 | Ideal truth-copying sensor, allowed only with `truth_access = true`, recorded in every run.json | Let fsw read the state directly | Keeps the flight-software boundary real from day one (baseline A-C1) without pretending sensors exist. |
| P2-05 | Executive order per tick | Flight software, then engine and pad check, then telemetry, then physics; commands held for the whole tick | Physics first | A command computed from the state at t acts over [t, t+dt): causal, deterministic, and the latency is explicit. |
| P2-06 | Event location | Flameout: exact time (mass is linear within a step). Ground contact: bisection to 1e-9 s. | Fixed-step only (event error up to dt) | NUM-03; V-01 shows contact time correct to about 1e-9 s. |
| P2-07 | Pad model | Rigid constraint: no motion until net upward force > 0; decided per tick | Contact springs now | Legs and contact are Phase 7. Liftoff time is resolved to one tick (1 ms). (Phase 7a: the hold stays; the CoM-at-z = 0 convention is replaced by P7-01.) |
| P2-08 | 3-DOF thrust direction | Commanded directly as a unit vector in L | Attitude + gimbal | A point mass has no attitude; Phase 4 replaces this field. **Superseded by P4-04.** |
| P2-09 | CI | GitHub Actions: Linux GCC and Clang, sanitizers, Windows MSVC | None until later | Moves tests from "Unit-tested" to "Verified" once a push runs them. First fully green run: commit dfe806f, 2026-11-21. |

## 2026-11-21 - Phase 3 implementation decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P3-01 | Atmosphere | USSA-1976, 0-86 km, header-only; vacuum above 86 km | NRLMSISE-00; exponential atmosphere | The standard reference for this altitude range, with published tables to verify against (V-07). The hop stays below 1 km; Starship-class work above 86 km may need more later. |
| P3-02 | Base pressures | Stored published values in C++; chained from sea level in the Python reference | Chain in both | Two different routes to the same numbers make V-07 and the validation meaningful. They agree to 2e-6. |
| P3-03 | Engine response | First-order lag with slew limit, ignition delay, throttle as an RK4 state | Rate-only limit; second-order | Simplest model that has both a time constant and a rate limit. Values are hypothetical. |
| P3-04 | Thrust below zero | Clamp to zero; propellant keeps flowing | Model flow separation | Separation is out of scope; the clamp only matters in start-up and tail-off near sea level. |
| P3-05 | Drag coefficient | Placeholder `C_D(M)` table in h1.toml, clearly labelled | Wait for real aerodynamics | Lets the drag code and V-08 exist now; results are illustrative until the table is replaced. |
| P3-06 | Kinks in the right-hand side | Not located as events; validation tolerance raised to 2e-5 m with a convergence check | Event-locate every kink | Measured residual is 5 micrometres; locating kinks costs complexity for no visible benefit at this stage. |
| P3-07 | Ideal engine kept | `engine_model.dynamics = "instant"` for verification cases (V-01, V-03, V-12) | Remove | Analytic solutions need the ideal engine. |

## 2026-11-21 - Phase 4 implementation decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P4-01 | One dynamics model | 6-DOF only; the 3-DOF point mass is removed | Keep both | A vehicle at rest and flying along its axis reproduces every 3-DOF result exactly (all Phase 2-3 tests pass unchanged), so a second model would only be a second thing to keep correct. |
| P4-02 | Reference point | State is the CoM; the CoM moves through the structure as tanks drain | Track a fixed structural point | Translational equations are simplest at the CoM. The drift (< 0.02 m/s) adds terms that are neglected and documented. |
| P4-03 | dJ/dt | Exact formulas from the tank geometry (C++); numerical derivative in the Python reference | Numerical in both | Exact is cheaper and has no step-size choice; using the other method in the reference makes the check independent. |
| P4-04 | Flight-software command | Gimbal pitch and yaw angles; validation rejects non-finite or out-of-limit angles and centres the gimbal | Thrust direction vector | Matches the real actuator. The sign convention is in rigid_body.hpp and section 9. |
| P4-05 | Gimbal actuator | Ideal (instant) in Phase 4 | Lag and rate limit now | The roadmap puts actuator models with the controller (Phase 6), where their effect on stability can be tested. |
| P4-06 | Aerodynamic moments | Body-axis C_A(M) and constant C_Na at a fixed x_cp, all placeholders; no damping term | Wait for sourced data | Attitude makes angle of attack unavoidable; a clearly labelled model is better than silently omitting normal force. |
| P4-07 | Exit-plane jet damping | Included (R_e^2 terms of Nanjangud & Eke) | Point-exit only | It is the only roll jet damping, and it costs one line. |
| P4-08 | NASA check cases (R-01) | Deferred to Phase 4b | Do now | Needs their data files and a WGS-84 mode; the Phase 4 gate stays open until done. |

## 2026-11-21 - Phase 5a implementation decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P5-01 | Random numbers | Own xoshiro256** + SplitMix64 + Box-Muller; one stream per sensor | `<random>` engines and distributions | Standard distributions differ between compilers; reproducible seeds are a requirement (NUM-05). |
| P5-02 | IMU output | Integrated increments (delta-v, delta-theta) at 100 Hz, equal to the flight-software rate | Instantaneous rates at a higher rate | This is what real strapdown IMUs deliver, it is exact for the noise model, and it keeps one sample per filter step. **Amended in 5b:** increments are computed from the integrated motion of each tick, not the rectangle rule, which was biased during fast thrust changes. |
| P5-03 | Sensor values | Assumed tactical-MEMS-class values in h1.toml, labelled as assumptions | Copy a product datasheet | The project uses hypothetical vehicles and no proprietary data; a datasheet would also need a source. |
| P5-04 | Truth access rule | `truth_access` must be true exactly when `sensors.mode = "ideal"` | Allow mixed | Makes it impossible to run "realistic" flight with a hidden truth path, or to use the truth copy without the flag. |
| P5-05 | V-15 scope | White noise from 1 hour within 10 % (the V&V criterion); bias random walk from 10 hours within 20 % (added) | Check both from 1 hour | One hour cannot determine the random walk well (measured 38 % on one axis); the longer record shows the model is right. |
| P5-06 | Split of Phase 5 | 5a sensors (SEN-01..06), 5b filter (NAV-01..03, NEES/NIS gate) | One delivery | Smaller reviewable steps; the sensor logs from 5a are the filter's test input. |

## 2026-11-22 - Phase 5b implementation decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P5-07 | Flight-software outputs | Actuator command **plus** a navigation telemetry frame (estimate, covariance, NIS), logged by the simulation and never fed back | Command only (FSW-01 wording) | Estimates must be logged (SEN-06) and NEES needs them. **Needs your approval:** FSW-01 says "output only actuator commands"; this adds a downlink channel. |
| P5-08 | Filter states | 16: the planned 15 plus the barometer bias | 15, with the bias left out | The bias (about 1.7 m) is several times the barometer noise; leaving it out makes the altitude overconfident. |
| P5-09 | Delayed measurements | Stored nominal history with Psi = Phi^-1 (40 steps), history shifted after each correction | Ignore delays; full state augmentation | Exact for no process noise (unit test), cheap enough, no extra states. |
| P5-10 | IMU scale factor and misalignment | Not estimated; the consistency gate runs with them off; full-error runs reported (filter overconfident, ANEES 104) | Estimate them now (+12 states); inflate Q | Recorded as a known limitation, to be resolved before a controller trusts the covariance (Phase 6-7). **Resolved by P6-06.** |
| P5-11 | NAV-02 acceptance criterion | Time-mean ANEES (full, position, velocity, attitude), full ANEES per flight segment, mean NIS per sensor; 12 statistics at Sidak 99.57 % each | "95 % of time points inside 95 % bounds" | The time-point fraction swung between 70 % and 100 % across seed sets for the same filter (correlated samples). Chosen after that observation, disclosed, and checked on three seed sets. |

## 2026-11-22 - CI fix: floating-point contraction (Proposed, needs review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P5-12 | Fused multiply-add | `-ffp-contract=off` (GCC, Clang) and `/fp:precise` (MSVC) on every target that uses the core | Leave it to the compiler | CI failed from Phase 4 to 5b: the CI machine fused a*b + c into FMA instructions, so `conj(q) q` was not exactly the identity and two exact tests saw 2.0e-17 rad. Reproduced locally with `-mfma -ffp-contract=fast`. Turning contraction off makes results independent of the CPU features a compiler targets (NUM-05). The two tests were also too strict: the pad test now allows 1e-15 rad of attitude change (rates must still be exactly zero), and the outlier test compares the filter states component by component. |

## 2026-11-22 - Phase 6a implementation decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P6-01 | Response to a rejected command | Hold the last valid command (log and count the rejection) | Engine off, gimbal centred (Phase 2 rule) | Shutting down the engine in flight because of one bad command would turn a software fault into a crash. Before the first valid command, "last valid" is still engine off. |
| P6-02 | Gimbal rate check | Reject a step larger than rate limit x flight-software period | Clip the step instead | Clipping would hide a controller bug; the flight software ramps its own commands. |
| P6-03 | Gimbal and RCS as states | Actual gimbal angles and RCS gas are integrated with the vehicle state | Instant actuators | Required by PRP-05/06; the lag is what limits control bandwidth in Phase 6b. |
| P6-04 | RCS Isp and minimum on-time | 70 s and 5 ms, labelled assumptions | Leave them out | PRP-06 requires a minimum impulse bit and a gas supply; values are typical of cold-gas nitrogen, not from a datasheet. |
| P6-05 | RCS test firing in the open-loop program | Optional `rcs_on_time_s` during the gimbal window | Test-only executive hook | Exercises the full path (flight software, validation, executive, dynamics) without a back door. |

## 2026-11-22 - Phase 6b implementation decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P6-06 | Accelerometer scale factor and misalignment in the filter (fixes P5-10) | 3 constant states k_a: the error per unit of AXIAL specific force (first column of (I+S)M minus e_x). 19 states | All 12 scale/misalignment states (accelerometer and gyro); inflate Q | The thrust is almost purely axial, so only that column is observable and only it matters; it is checked against the truth like every other state. Inflating Q would hide a known, structured error. Gyro terms left out: rates near zero in this flight (effect 1e-16, checked); to be rechecked when the vehicle manoeuvres. Consistency scenario now runs with the accelerometer errors on. |
| P6-07 | Attitude control law and gains | PD on the quaternion error in angular-acceleration units, scheduled through the table inertia and the measured thrust; pitch/yaw wn = 4 rad/s, roll wn = 2 rad/s, zeta = 0.7 | Fixed gains in moment units; LQR; PID | Constant closed-loop behaviour as mass changes (inertia -27 %, thrust 2.5x across throttle). 4 rad/s leaves 44 deg of phase margin with the 50 ms gimbal lag and 12 ms delay, and keeps gyro noise on the gimbal at 2e-4 to 8e-4 rad (1-sigma per cycle; largest at minimum throttle). No integral yet: the aero trim error is 0.04 deg; guidance (6c) will decide whether it needs removing. Roll wn = 2 rad/s puts the RCS dead band at 0.5-0.85 deg. |
| P6-08 | Allocation saturation priority | Direction-preserving: one common scale for the gimbal magnitude limit, then one common scale for the rate limit | Clip each axis | Clipping each axis turns the moment, coupling pitch into yaw exactly when the vehicle is in trouble. |
| P6-09 | Thrust estimate for the allocation | T_hat = m_table f_x (accelerometer), low-pass 0.05 s; gimbal centred when the engine is commanded off or T_hat < 5 kN | Engine model from the throttle command | Measured thrust follows the real engine (lag, ignition, tail-off) without a second model. Drag biases it by up to 13 % (kappa 0.88-1.05 in the margin table), well inside the 22 dB gain margin. |
| P6-10 | Mass properties in the flight software | A table vs usable propellant generated from M-7, in the vehicle file `[control]` | Call the simulation's mass model | The flight computer must not run the truth model (FSW-01); a table is what a real one would carry. RCS gas use (<= 20 kg) and gauge noise neglected. |

## 2026-11-22 - Phase 6c implementation decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P6-11 | Cutoff law | Cut off when an onboard point-mass prediction of "cut off now" (with the engine tail-off and drag) reaches the target apogee | Timed burn; vacuum formula z + v^2/2g; closed-form with a fixed tail-off allowance | The tail-off (slew-limited, about 2 s) and drag together are worth several percent of apogee; a prediction with the flight software's own models captures both and adapts to the actual trajectory. Cost is bounded by running it only near the target. |
| P6-12 | Interpretation of GDN-02 | True apogee within 5 % of a mission target, on realistic sensors, over 30 runs, plus five cases with model errors in the true vehicle | Predicted apogee only; one run | The requirement is about the vehicle, not the estimate; a campaign shows it does not depend on one noise draw; model errors show it does not depend on the predictor sharing the truth's models. |
| P6-13 | Guard values | Liftoff: estimated v_z >= 0.5 m/s; abort if none within 4 s; pitch start 30 m; landing reserve 1200 kg checked before the apogee guard | Liftoff from the accelerometer; no abort | 0.5 m/s is 50 sigma of the pad velocity estimate yet reached 0.36 s after true liftoff. A start that never lifts off must not burn propellant on the pad indefinitely. The reserve protects Phase 7's landing burn. All are scenario values, not constants. |
| P6-14 | `[truth_dispersion]` scenario table | Optional C_A and Isp scale factors applied to the TRUE vehicle only, after the flight software's design data is copied | Edit the vehicle file | Makes "the flight software's model is wrong" an explicit, hashed, testable scenario input. |

## 2026-11-22 - Phase 7a implementation decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P7-01 | Origin of the local frame | The pad surface: z is height above the ground; a vehicle on the pad has its CoM at x_cm - x_foot; supersedes the CoM-at-z=0 convention of P2-07 (the rigid pad hold itself stays) | Keep z = 0 at the CoM and put the ground at -4.4 m | Altitude, the altimeter, apogee and landing all mean "above the ground" without an offset; the feet can never start underground. Every trajectory moves up by 4.36 m; all earlier tests still pass. |
| P7-02 | Leg contact model | Per-leg vertical spring-damper with a 5 mm damping ramp and a bump stop, regularised Coulomb friction, rigid flat ground | Hunt-Crossley; full leg kinematics; event-switched stick/slip | Captures what landing needs (energy absorption, stroke, tipping, sliding) with a smooth force RK4 can integrate at 1 ms. Values are placeholders sized for the hypothetical vehicle. |
| P7-03 | Touchdown limits (LND-01) | Descent <= 2 m/s, horizontal <= 1 m/s, tilt <= 5 deg, rate <= 5 deg/s, no bottoming, settles | None stated | Needed as a target for 7b and as an automatic verdict in every run. Hypothetical; please confirm or change. |
| P7-04 | How runs end | Default unchanged (first foot ends the run); `landing_contact = true` runs on to landed / tipped_over / not_settled; touchdown always reported | Always simulate contact | Keeps every earlier scenario and its Python cross-check unchanged in meaning, and makes contact an explicit choice per scenario. |
| P7-05 | The pad in contact runs | With `landing_contact = true`, the vehicle stands on its legs (compressed by its weight) instead of the rigid pad hold; airborne when no leg touches | Keep the rigid hold and switch to legs at liftoff | The rigid hold keeps the CoM still while propellant drains, so the structure (and feet) sink a few mm; switching to legs at liftoff then showed a false "touchdown" a second later. Standing on the legs is also simply what happens. Scenarios without contact keep the hold (P2-07) and their Python cross-check. |
| P7-06 | Landing guidance law | Profile-tracking vertical channel (design deceleration from throttle 0.75, feed-forward + P + I) and a saturated horizontal PD (0.5 rad/s) with a 15 deg tilt limit and 15 deg/s tilt slew; slow terminal descent; cutoff on leg switches | ZEM/ZEV divert; polynomial guidance; convex (Phase 8, D8) | ZEM/ZEV was implemented first: saturated nearly all the burn and its gains blow up near the end. The PD is simple, bounded, and lands every case tested. The integral absorbs thrust model errors (+/-10 % Isp tested). |
| P7-07 | Attitude control for large errors | Rate-loop form of the Phase 6b law with the commanded rate limited to sqrt(2 beta alpha_max |e|), beta = 0.25; gimbal authority kept through the engine tail-off | Lower gains; gain scheduling on error | Without it a 45 deg error oscillated to 110 deg. Small errors are unchanged, so the Phase 6b margins and step test still hold. |
| P7-08 | Leg touchdown switches | New sensor: latching switch at 1 cm of leg compression, 10 ms delay, in both sensor modes | Detect touchdown from navigation or the accelerometer | Navigation height near the ground is good to decimetres, not centimetres; cutting off 0.3 m up at 0.8 m/s would land at 2.6 m/s. Switches are what landers use. A failed switch is not handled yet. |

## 2026-11-22 - Phase 8a decisions (ACCEPTED by the user on 2026-11-22, with conditions)

Reviewed and approved by the user, subject to the conditions below. Software tests and
physical-model validation are separate acceptance criteria. Passing the software tests shows the
code does what the model says. It does NOT validate the model against real aerodynamics or a
real engine; for that this project has no data (hypothetical vehicle, placeholder coefficients).

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P8-01 | Wind model | Power-law mean profile, temporal Gauss-Markov turbulence (own random stream), 1 - cosine discrete gust; cross-flow drag added to the aerodynamics (C_dc 0.8 placeholder) | Dryden or von Karman spatial spectra; logarithmic profile | The spatial spectra assume frozen turbulence swept past a fast vehicle; a lander hovers. The temporal model gives the right intensity and time scale and is exactly reproducible. Without cross-flow drag the wind had almost no effect on an upright vehicle. |
| P8-02 | Flying in wind | Mission option `keep_engine_lit`: minimum throttle instead of shutdown; steering toward the site through the climb (gentle) and fall (full), holding the vertical thrust constant so the apogee predictor stays right | Pitch/yaw RCS; shorter hop | Without it the vehicle tumbled in a 6 m/s crosswind. Pitch/yaw RCS of the size this vehicle could carry gives about the same moment as the wind, which is not enough. Cost: about 125 kg more propellant per hop (to be verified independently, condition C2.6). Off by default (the still-air scenarios keep the Phase 7b profile). |
| P8-03 | Landing re-tune | Design throttle 0.70, terminal height 5 m, terminal horizontal loop at half bandwidth; no horizontal integral | Keep 7b values; add an integral | The cross-flow term cost the 7b tuning its margin. The half-bandwidth terminal loop removed a nav-in-the-loop attitude oscillation. The integral destabilised the 9 m/s case. |
| P8-04 | Nose-first impact | The lowest point of feet and nose decides ground contact; nose first ends the run as "crashed" | Feet only | A tumbling vehicle can hit nose first; before this the CoM could go underground with the feet still in the air (found by the Phase 4 validation). |

### Conditions of acceptance (user, 2026-11-22)

| ID | Condition | Status |
| --- | --- | --- |
| C1.1 | C_dc = 0.8 is a PROVISIONAL PLACEHOLDER, not a validated aerodynamic coefficient; say so wherever it is used | Done: stated in `h1.toml`, `aero.hpp`, M-6 and MATHEMATICAL_MODEL.md section 18 (physical validation table) |
| C1.2 | Document the reference area of C_dc | Done: A_p = 2 R L = 12 m^2, the side projection of the body cylinder, computed from `[geometry]`; documented in `h1.toml`, `aero.hpp`, M-6 |
| C1.3 | Coefficient sensitivity testing of C_dc | Done (software): `[truth_dispersion] crossflow_scale`; 6 m/s holds from 0.5x to 2x (20/20); 9 m/s does not (20/20 at 1x, 13/20 at 1.5x, 0/20 at 2x). The 9 m/s result depends on the placeholder. Test: `test_phase8_conditions.py` |
| C2.1 | `keep_engine_lit` is optional and disabled by default | Done: default false; only `guided_landing_wind.toml` sets it. Test: `KeepEngineLitIsOffByDefault` |
| C2.2 | Validate the minimum engine throttle in flight | Done (software): throttle_actual >= 0.4000 from liftoff to the leg switches (3 seeds) |
| C2.3 | Validate propellant consumption | Done (software): propellant recomputed from thrust and pressure matches the logged mass change within 0.5 kg (lit) and 1.1 kg (shutdown). Not validated against a real engine |
| C2.4 | Validate the remaining landing reserve | Done (software): 904.6-906.9 kg usable at touchdown in still air with the engine lit (reserve 900 kg); 895-899 kg at the end of the wind campaigns. Note: the reserve is enforced at the ascent cutoff only; the landing burn is not limited by it |
| C2.5 | Validate thermal limits | **Outstanding: not modelled, cannot be validated here.** Proxies: burn time 51.5-51.7 s per lit hop (32.2 s shutdown), 27.3-27.6 s of it at minimum throttle. Needs an engine thermal model or a qualified duty cycle |
| C2.6 | Validate the vertical thrust compensation during tilt | Done (software), with a change: sizing the throttle on the commanded tilt left the vertical thrust 2.2 % short after cutoff; now sized on the estimated tilt (P8-05, proposed): within 0.9926-1.0088 of the minimum-throttle thrust once settled |
| C2.7 | Verify the reported 125 kg of additional propellant independently | Done (software): 122.9 kg more on average than the shutdown profile, same seeds, still air (Phase 8a reported 125 kg) |
| C3.1 | Integral control (horizontal) stays disabled until a stability analysis shows a genuine need | Done (not in the code; no change) |
| C4.1 | Ground contact uses the actual lowest point of the vehicle collision geometry; nose first is a crash | Done (software): feet + engine/nozzle and body frusta (`[collision]`, placeholder shapes); structure contact is a crash in flight and on the legs. Finding: nozzle clearance 0.2 m < leg stroke 0.35 m (see P8-06) |
| G1 | Before Phase 8 is complete: still-air regression, 6 and 9 m/s crosswind cases, gust reproducibility, fuel-budget verification, collision tests | Done: still air 30/30; 6 m/s 20/20; 9 m/s 20/20; 12 m/s 0/20; reproducibility, fuel-budget and collision tests pass (MATHEMATICAL_MODEL.md section 18). Phase 8 is complete in software; physical validation is not done (G2) |
| G2 | Do not claim aerodynamic validation from software tests; keep physical-model validation and software testing as separate acceptance criteria | Done: MATHEMATICAL_MODEL.md section 18 has separate "software tests" and "physical-model validation" acceptance tables |

### Defect found while checking the conditions (2026-11-22)

The Phase 8a executive advanced the turbulence only in the flameout branch of its event loop, so in
every 8a flight the turbulence stayed at its first random value: each run had a constant random
wind offset, not turbulence. Found while writing the gust reproducibility tests; fixed (once per
tick) and covered by `test_turbulence_advances_every_tick`. All wind results above are from the
fixed code. With real turbulence: 9 m/s 20/20 (8a: 19/20), 12 m/s 0/20 (8a: 1/20).

## 2026-11-22 - Phase 8b decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P8-05 | Lit-coast throttle | Raise the minimum throttle by 1/cos of the ESTIMATED tilt of the body axis (navigation attitude; cosine floored at the 15 deg landing tilt limit) instead of the commanded tilt | Keep the commanded tilt; command the attitude more slowly | C2.6 check: right after the ascent cutoff the vehicle turns toward the new reference for a few seconds, and sizing on the command left the vertical thrust 2.2 % short (apogee about 1.3 m lower). Now within 1 %; overshoots up to 0.9 % because the estimate leads the thrust response |
| P8-06 | Collision geometry | Feet + two coaxial frusta (engine/nozzle, body), PLACEHOLDER shapes in `[collision]`; any structure contact is a crash | Keep feet + nose tip; a detailed mesh | Required by C4.1. The frusta give the exact lowest point in closed form. **Open design question:** the nozzle exit is 0.2 m above the feet but the leg stroke is 0.35 m, so a hard landing hits the nozzle before the legs bottom out. Options: longer legs (feet lower), a shorter stroke, or accept it as a crash criterion |

## 2026-11-22 - Phase 8c decisions: fault injection (Proposed, need review)

Directive section 15. Software tests and physical validation are kept apart as in Phase 8b (G2):
the results in MATHEMATICAL_MODEL.md section 19 are about this model, with placeholder fault sizes
and thresholds.

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P8-07 | Fault injection | One fault per scenario (`[fault]`), injected on the world side of the flight-computer boundary (sensor packets, engine, gimbal, command path, packet delivery). Estimator divergence by a flagged test hook inside the flight software (`nav_corruption`), recorded in run.json. New sensor: gimbal position readback (exact) | Several faults per run; inject inside the flight software | One fault gives a clean cause-and-effect record; combined faults can come later. Outside injection keeps the flight software unaware of the test. A diverged estimator cannot be produced from outside on demand, hence the hook |
| P8-08 | Fault monitor checks and thresholds | Numerical screen; dropout after 3 sample periods; innovation streaks (GNSS 3, barometer 5, altimeter 5) with cross-sensor agreement and a separate GNSS velocity test; engine thrust ratio < 0.92 for 0.5 s (0.5 s filter); gimbal 0.5 deg for 0.2 s; leg switch closed > 1 m up | Chi-square tests over windows; a bank of filters (one per sensor subset); analytical redundancy for the IMU | Simple, explainable, and enough to classify every injected fault but command latency. Thresholds set against 110 fault-free flights (no false alarm) |
| P8-09 | Responses | Isolate an inconsistent sensor (for good); reset position/velocity to GNSS and re-open attitude and IMU-bias uncertainty on divergence (at most 3 times); bridge IMU gaps with the last sample; rescale guidance's engine model and re-plan the landing (design throttle / k, at most 0.9); ignore implausible leg switches and take touchdown from the arrested descent; no response for gimbal or IMU loss (no redundancy) | Re-admit isolated sensors; abort on detection | Each response measured with the monitor on and off (section 19): they save every flight in 8 fault cases that are lost without them. Aborting a hop vehicle in flight is not a safe state |
| P8-10 | Flight-software exception | The executive catches it: event `flight_software_failed`, the flight computer stops, the actuators hold the last command | Let the simulation abort | A crashed flight computer is a mission outcome to record, not a simulator error. Found when a NaN IMU sample (monitor off) made the filter throw |
| P8-11 | Guidance fixes | Design deceleration floored at 0.2 m/s^2; tilt limit re-applied after the slew limit | - | Found by the campaign: a NaN landing profile commanded an 85 deg tilt; the slew limit could carry a command past the tilt limit when the vertical thrust dropped (a Phase 7b bug) |

### Findings (2026-11-22)

- **Not tolerated on this vehicle**, though detected: loss of the only IMU; a stuck or slow gimbal
  axis (one actuator per axis); commands 200 ms late; a 20 % weak engine from launch (lands at
  1.2-1.3 m/s sideways, limit 1.0). Redundancy (a second IMU, a redundant gimbal actuator) is a
  vehicle design question for the user.
- **Ambiguities the monitor cannot resolve:** command latency is reported as "actuator_degraded";
  horizontal estimator drift with consistent GNSS velocity looks like a GNSS position fault (GNSS is
  the only absolute horizontal sensor); a leg switch failing closed in the last metre looks like
  touchdown.
- Engine 10 % weak (true dispersion, not an injected fault) is detected as underperformance in every
  flight, correctly; the landing stays within limits.

## 2026-11-22 - Phase 8d decisions: trajectory optimisation and MPC (Proposed, need review)

Research note: `docs/research/TRAJECTORY_OPTIMIZATION_AND_MPC.md`. All results on the model (3-DoF for
the optimiser and the closed-loop comparison; C++ 6-DoF for the terminal-phase check).

| ID | Decision | Choice proposed | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P8-12 | Landing guidance in flight | Keep the current law (profile + feedback, P7-06/P8-03); no convex guidance or MPC in the flight software now | Convex guidance at ignition (open loop); shrinking-horizon MPC | In closed loop the MPC gave -2.8 % (Linux) to +4 % (Windows) propellant, depending on the LP solver's numerics, and failed with an unknown 10-20 % thrust loss that the current law lands through; it would need an embedded solver. Revisit for large diverts (Phase 11+) |
| P8-13 | Terminal descent (for the user to choose) | (a) keep 5 m at 0.8 m/s; (b) 3 m at 0.8 m/s: +28 kg left at touchdown; (c) 3 m at 1.2 m/s: +41 kg | 2 m at 1.5 m/s (vertical touchdown up to 1.9 m/s of the 2.0 limit: too little margin) | The terminal phase is a quarter of the landing propellant. (b) and (c) landed within limits in every C++ flight run (30 still air, 20 at 6 m/s each), horizontal margin smaller (0.37 / 0.55 m/s of 1.0). Needs a fuller campaign before adoption; it changes accepted P8-03 values |
| P8-14 | Offline optimal-landing tool | `vtvl.pdg` (LP with a polyhedral thrust cone, SciPy HiGHS) kept as a research and mission-design tool, with its tests | Add a second-order cone solver (e.g. as a Python dependency) | No new dependency; the approximation error (0.07 % thrust) is far below the effects studied. A cone solver can replace the LP if the tool goes beyond research |


## 2026-11-22 - Decision review before Phase 9 (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-22 ("Approve all as written"; license: MIT), on the
decision review "VTVL decision review: closing Phase 8 before Phase 9" (Claude Docs). **Recorded
by:** Claude (AI assistant). This entry supersedes the status of the entries listed below; their
original text above is kept unchanged. Numbers come from the model, with placeholder vehicle data.

### Status

| IDs | New status | Conditions or amendments |
| --- | --- | --- |
| P8-05 | Approved | Requirement FM-10 (event when the cosine floor is active) |
| P8-06 | Approved | Keep the leg and nozzle geometry; clearance criteria CG-1, CG-2 below; landing-mass envelope added to P7-03 |
| P8-07 to P8-11 | Approved | Phase 9 requirements FM-01 to FM-12 below are conditions of approval |
| P8-12 | Approved | No convex guidance or MPC in the flight software; revisit for large diverts (Phase 11+) |
| P8-13 | Approved: option (a) | Keep 5 m at 0.8 m/s through Phase 9. (c) and (d) rejected. (b) to be revisited after Phase 9 against criterion TD-1 below. The P8-13 row's statement that (b) and (c) always landed within limits is **corrected**: over 90 flights (c) landed 72/90 and (d) 70/90 (research note section 5.3, correction) |
| P8-14 | Approved | - |
| P5-07 | Approved | FSW-01 now reads: the flight software outputs actuator commands and a one-way telemetry message that the simulation logs and never feeds back |
| P6-06 to P6-12, P6-14 | Approved | P6-06: re-check gyro scale terms when a manoeuvring mission appears |
| P6-13 | Approved, amended | The landing reserve is a scenario value (1200 kg in the hop scenarios, 900 kg in the landing scenarios), enforced at ascent cutoff |
| P7-01, P7-02, P7-04, P7-05, P7-07 | Approved | - |
| P7-03 | Approved, amended | Touchdown limits apply within a landing-mass envelope of at most 1400 kg usable propellant at touchdown (the limit corner bottoms out the legs from about 1600 kg); a landing verdict also requires engine cutoff (FM-06) |
| P7-06 | Superseded in part | By P8-03 (design throttle 0.70, 5 m terminal phase, half bandwidth near the ground) and P8-11 (deceleration floor, tilt re-cap) |
| P7-08 | Approved, amended | A switch closing in flight is handled (P8-09); a switch that never closes is not yet handled: FM-06 |
| P1-05 | Approved: MIT | `LICENSE` added, copyright Mahesh Pedasingu |

### Phase 9 fault-management requirements (conditions of P8-07 to P8-11)

| ID | Requirement | Verification |
| --- | --- | --- |
| FM-01 | The fault monitor runs inside the flight software and uses only interface messages (sensor packets, its own commands, actuator readback) and design data; never truth or the fault configuration | Isolation test (as V-14) extended to the monitor |
| FM-02 | Detection classes and criteria as P8-08, with measured latencies as the bound: dropout within 3 sample periods + one FSW period (0.04 s IMU, 0.13 to 0.14 s baro and altimeter, 0.52 s GNSS); numerical at once; engine underperformance within 0.75 s of a settled burn | Fault campaign in SIL: latency per case within 10 % of the Phase 8c values |
| FM-03 | Responses as P8-09; no abort in flight on any detection | Same campaign: outcome per case identical to Phase 8c |
| FM-04 | Every detection, response and clearance is a timestamped event in the one-way telemetry (P5-07) | Events present in telemetry; run.json fault record reproduces |
| FM-05 | No false alarm in fault-free flights: at least 110 flights covering still air, 6 and 9 m/s wind, engine +/-5 %, drag x1.3. A truly weak engine (10 %) is a correct detection and is recorded as such | Campaign; the fault record compares detections with truth (`dispersion_detections`, below) |
| FM-06 | Touchdown when the leg switches never close (failed open): detect it (descent arrested near the ground, no switch) and cut off; a run must not report "landed" while the engine runs | New fault case; the run verdict requires engine cutoff |
| FM-07 | Sensor packets and commands carry timestamps and sequence numbers; the flight software detects lost, late and out-of-order packets; the actuator side reports which command it applied, so command latency is classified as latency | Packet loss and command delay cases classified correctly |
| FM-08 | If no valid command arrives within one FSW period plus a set margin, the simulator records `flight_software_failed` and holds the last valid command (P6-01) | A killed or hung flight-software process gives that event and outcome |
| FM-09 | The flight software never terminates on bad input: non-finite values are screened before navigation | NaN cases with the monitor on: no failure event |
| FM-10 | Guidance reports an event when a floor or limit that hides a model error is active (design-deceleration floor, P8-05 cosine floor) | Unit tests |
| FM-11 | Fault injection inside the flight software only through a test-mode message, refused and logged when test mode is off, excluded from a flight build | Test with test mode off: message refused, no effect |
| FM-12 | Same seeds give bit-identical monitor decisions in-process and in SIL | Comparison test across both executions |

### Acceptance criteria

- **CG-1** Every nominal campaign: structure clearance at least 0.10 m in every flight.
- **CG-2** Each touchdown-limit corner within the mass envelope: no bottoming, and structure clearance
  at least 0.05 m after subtracting the 0.019 m gimbal allowance.
- **TD-1** (for adopting P8-13 (b) later): the 90-flight campaign at 90/90; the fault campaign
  outcomes no worse than with (a); worst horizontal speed at most 0.8 m/s; CG-1 and CG-2.

### Record fix made with this approval

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P9-00 | Fault record: dispersed engine | A detection before any injected fault is counted in `dispersion_detections`, not `false_alarms`, when it is an engine-underperformance detection and the TRUE thrust ratio (true / design vacuum Isp) is below the monitor threshold. New field in run.json `fault` and new last column in runs.csv | Keep one count | The 8d/review campaigns counted 20 correct detections of a 10 % weak engine as false alarms. Scoring only: the flight software never sees the truth ratio. Covered by `DispersedEngineDetectionIsNotAFalseAlarm` and `test_weak_engine_detection_is_not_a_false_alarm` |

## 2026-11-22 - Phase 9a decisions: messages and link checks (Proposed, need review)

Phase 9 (software in the loop) in three steps: **9a** this entry (byte format, numbering, link
checks, all still in one process); **9b** the flight software as a separate process behind the
same messages, with the command deadline (FM-08), the telemetry downlink (FM-04) and the
in-process/SIL comparison (FM-12); **9c** the remaining requirements (FM-06 failed-open leg switch,
FM-09 to FM-11) and the fault campaign in SIL (FM-02, FM-03, FM-05). Results:
MATHEMATICAL_MODEL.md section 21.

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P9-01 | Message format | Own fixed binary frame (`src/interfaces/wire.hpp`): magic, version, type, length, fields in declaration order little-endian, doubles as IEEE-754 bits, CRC-32. Header-only, no dependency | Protocol Buffers or FlatBuffers; text (JSON) | Bit-exact doubles (FM-12) with no dependency and a layout fixed by a test. Text loses or bloats doubles; a schema library adds a dependency and a generator for two small messages. Revisit if messages multiply |
| P9-02 | Loopback before the process split | Every in-process exchange is encoded and decoded; a failed round trip is a simulator error (exception) | Keep direct calls until 9b | Proves the format loses nothing before a process boundary can hide a difference: five reference scenarios byte-identical to Phase 8 |
| P9-03 | Link data | Sensor packets and commands numbered from 1; a lost packet keeps its number; commands carry the packet they answer; the actuator side reports the last command applied. Duplicate or out-of-order packets discarded, last command repeated | Timestamps only; acknowledge every command | Numbers make loss, reordering and latency measurable (FM-07) instead of inferred; one number in each direction is enough in a lock-step simulation |
| P9-04 | Command latency check | Declared when the applied command is at least one behind for 3 cycles; cleared when up to date. The engine and gimbal checks are held while it is declared | Compare the response with the command actually applied (from a history of sent commands) | Simplest correct classification; the held checks stop late commands from being reported as an engine or gimbal fault (200 ms case: guidance's engine model was wrongly rescaled to 0.84). Limitation: an engine or gimbal fault during latency is missed; the alternative removes it and is proposed for 9c |
| P9-05 | Fault classes | New: `link_loss`, `link_order`, `command_latency` (with `fault_cleared`). `data_gap` remains for a gap the link does not explain | Keep data_gap and actuator_degraded | The record should name the cause. Changes the expected classes of four campaign cases; outcomes unchanged |

## 2026-11-23 - Phase 9b decisions: the flight software as its own process (Proposed, need review)

Results: MATHEMATICAL_MODEL.md section 22. Requirements now implemented: FM-04 (events reach the
simulator only in the reply), FM-08, FM-12; FM-07 in Phase 9a. Remaining for 9c: FM-06, FM-09 to
FM-11, the SIL fault campaign (FM-02, FM-03, FM-05), and the P9-04 alternative.

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P9-06 | Flight-computer configuration | `vtvl_fsw` loads the same scenario file and passes only its flight-software parts to `FlightSoftware` (the same call as in-process); a Hello with the file hashes lets the simulator refuse different files. A scenario changed in memory (as some tests do) cannot be detected and is not supported in SIL | A configuration message carrying the flight-software settings | No second copy of ~150 settings to keep in step; identical construction guarantees FM-12. The loader parses the whole file in the flight-computer program, but the flight software receives only its parts (V-14 still holds for `src/fsw`). Revisit with FM-11 (9c) or a separate flight computer |
| P9-07 | Transport | Anonymous pipes on the child's standard input and output; one reply per packet (lock-step); a reader thread so reads can wait with a deadline. POSIX `posix_spawn`, Windows `CreateProcessW` | TCP or UDP sockets; shared memory | No dependency, the same on both platforms, enough for one computer. Sockets would allow a second machine (hardware in the loop) and can replace the pipes behind the same `FlightComputer` interface |
| P9-08 | Command deadline (FM-08) | Wall-clock deadline per reply, default 2 s (`--fsw-deadline`), 20 s at startup. Missed: failure event, process killed, last command held, not asked again | One flight-software period plus a margin, as FM-08 is worded | SIL is lock-step, not real time: the simulator waits, so a deadline of 10 ms would only measure the host's speed. **Proposed amendment of FM-08:** "within the command deadline: wall clock in SIL, one period plus margin when running in real time" |
| P9-09 | Reply content | One Reply per cycle: the command and all telemetry the simulator logs (navigation with covariance and NIS, control, setpoint, apogee, events). Hello and Failure messages; test hooks `--test-hang-at`, `--test-exit-at`, `--test-throw-at` in `vtvl_fsw` only | Separate command and telemetry messages; telemetry at a lower rate | One message keeps the cycle atomic and the logs identical to in-process (FM-12). About 3.3 kB at 100 Hz is no burden on a pipe; a lower telemetry rate can come with a real link |

## 2026-11-23 - Phase 9c decisions: remaining fault requirements (Proposed, need review)

Results: MATHEMATICAL_MODEL.md section 23. With 9c every requirement FM-01 to FM-12 is implemented
and tested; the fault campaign gives identical results in-process and in SIL (270 flights each).

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P9-10 | Failed-open leg switches (FM-06) | With the monitor on, the P8-09 arrested-descent test also backs up switches not known to be faulty: `leg_switch_failed_open` detected, engine cut off. The run verdict requires the engine cut off (starting or running at the settle check: `landed_engine_running`, outside limits). New fault `leg_switch_open` | Cut off on a timer after the expected touchdown; a second touchdown sensor | Reuses a test already verified in 8c; cannot fire in a nominal landing (switches close in 13 ms, the test needs 0.1 s). A timer depends on the trajectory; a second sensor is a vehicle change |
| P9-11 | Guidance limit reports (FM-10) | Events when the design-deceleration floor or the lit-coast cosine floor starts and stops acting (`guidance_limit`, `guidance_limit_cleared`) | A counter in telemetry only | An event is visible in run.json and the campaign record; neither fires in any shipped scenario, so any occurrence points at a model error |
| P9-12 | Fault injection inside the flight software (FM-11) | A TestCommand message (types 6 and 7), sent once at the fault's start; applied only with `[flight_software] test_mode = true`, refused and logged otherwise; compiled out with `-DVTVL_FLIGHT_BUILD=ON` (always refused). Replaces the 8c option hook | Keep the option hook; a separate test-only executable | A message is the only way into a flight computer in its own process, and makes the injection visible in the log. The flight build gives a binary in which it cannot happen; the C++ suite passes in it too |
| P9-13 | Monitor references under latency (P9-04 alternative) | Keep the last 256 commands; the engine and gimbal checks compare with the command applied `lag` cycles earlier; no longer held during latency | Keep holding the checks (P9-04) | Removes the 9a limitation (a fault during latency was missed) with no change at lag 0: fault-free runs are bit-for-bit unchanged. Beyond 256 commands (2.5 s) the checks wait |

**Proposed amendment of FM-08** (from P9-08) still awaits review. Phase 9 exit gate: all FM
requirements implemented and tested; SIL identical to in-process; Windows and Linux builds passing.

## 2026-11-23 - Phase 9 exit gate (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-23, after the Windows run of Phase 9c (178/178 C++
tests, 123 Python tests; pushed as 8d7a44e). **Recorded by:** Claude (AI assistant).

| IDs | New status | Notes |
| --- | --- | --- |
| P9-01 to P9-07, P9-09 to P9-13 | Approved | As recorded above |
| P9-08 | Approved, as a recorded deviation | The proposed amendment of FM-08 is **not** adopted: FM-08 keeps its wording ("within one FSW period plus a set margin"). The SIL command deadline (wall clock, default 2 s) is a recorded deviation from FM-08, justified by lock-step SIL (the simulator waits for each reply). FM-08 as worded applies when the flight software runs in real time and must be verified then |

Phase 9 (software in the loop) is complete: FM-01 to FM-12 implemented and tested (FM-08 in SIL
with the deviation above); the fault campaign identical in-process and in SIL.

## 2026-11-23 - Phase 10 plan (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-23 ("good to go"), on
`docs/research/VISUALISATION_AND_LIVE_STREAM.md`. **Recorded by:** Claude (AI assistant).

| ID | Decision | Approved choice |
| --- | --- | --- |
| P10-01 | Viewer requirements | VIS-01 to VIS-09 as in the research note, section 1 |
| P10-02 | Replay format | `replay.json` written by `vtvl_sim --out` (schema with a version number, geometry included) |
| P10-03 | Per-leg compression | Added to the telemetry record and to replay.json |
| P10-04 | Viewer technology | Three.js, one pinned release vendored into the repository, plain ES modules, no build step |
| P10-05 | Serving | Python standard-library server bound to 127.0.0.1 only |
| P10-06 | Live transport | `vtvl_sim --stream` frames on standard output; Python bridge with Server-Sent Events |
| P10-07 | Pacing | In the bridge; the simulator only waits on a full pipe, so its results do not change |
| P10-08 | Sub-phases | 10a replay export, 10b viewer, 10c live stream |

## 2026-11-23 - Phase 10b decisions: viewer display choices (Proposed, need review)

Display only: none of these changes a number in any output. Results: MATHEMATICAL_MODEL.md
section 25.

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P10-09 | Leg drawing | A straight line from the lowest body station at body radius to the foot; the foot raised by its logged compression | Model the leg strut geometry | The vehicle file has no strut geometry (legs are springs at the feet, M-15); the foot position is the meaningful part and is exact |
| P10-10 | Plume | A translucent cone, length 1 + 9 T/T_max m, when thrust > 1 N and the engine is not off | No plume; a physical plume model | Shows throttle and gimbal at a glance; labelled a display choice so nobody reads it as a plume model |
| P10-11 | Three.js files | 0.187.0 from jsDelivr, four files vendored with SHA-256 in `viewer/vendor/SHA256SUMS`, checked by the server before serving | Check only at download | A file changed by accident (an editor, a merge) is caught every time the viewer starts |

## 2026-11-23 - Phase 10c decisions: live stream details (Proposed, need review)

Results: MATHEMATICAL_MODEL.md section 26. With 10c the approved Phase 10 plan is implemented.

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P10-12 | Stream format | `vtvl-stream` v1: JSON, one object per line (header, sample, event, end); samples as value arrays in the header's column order | The binary frames of Phase 9 | Text passes straight into Server-Sent Events and can be read in a terminal; the numbers are the replay file's exactly. About 0.6 kB per sample at 50 Hz is nothing for a pipe |
| P10-13 | Sample timing | Each sample written one sample period (20 ms simulated) late, when the next row arrives | Write at once, estimate from the frame before | The stream then carries exactly the replay's estimate, which a test can check; 20 ms of delay is invisible |
| P10-14 | Start and history | The bridge waits for the browser before starting the run (`--start-now` to skip) and keeps every message for browsers that connect late or reload | Start at once; send only new messages | The flight is seen from the beginning; a reload does not lose the run |

## 2026-11-23 - Expansion Part 1 decisions E1 to E8 (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-23 ("next", in answer to the request to approve E1 to E8
as written or name changes). **Recorded by:** Claude (AI assistant). As proposed in
`docs/expansion/EXPANSION_PART1_AUDIT_CONOPS_ARCHITECTURE_ROADMAP.md`, section 6: E1 baseline kept
(D2 superseded for expansion missions only), E2 P3 flyby first and P4 with propellant loaded in LEO
as an explicit assumption, E3 own sizing, E4 fixed step for powered and contact phases with
adaptive integration in coast, E5 frames and ephemeris, E6 one flight-software program per vehicle,
E7 documents in `docs/expansion/`, E8 December scope. If "next" was not meant as approval,
supersede this entry.

Expansion Part 2 decisions F1 to F10: Proposed (see Part 2, section 5).

## 2026-11-23 - Correction: expansion decisions are not yet approved

The entry "Expansion Part 1 decisions E1 to E8 (APPROVED)" above was recorded from the word "next"
and was wrong: asked explicitly on 2026-11-23, Mahesh Pedasingu answered "Not yet". That entry is
superseded by this one. **E1 to E8, F1 to F10 and H1 to H8 are all Proposed**; implementation of the
expansion (Phase 12 onward) waits for their approval. **Recorded by:** Claude (AI assistant).

## 2026-11-23 - Expansion decisions E1, E4, E5, F1 (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-23, by explicit choice ("Approve E1, E4, E5, F1") when
asked for the four decisions Phase 12 needs. **Recorded by:** Claude (AI assistant).

| ID | Approved |
| --- | --- |
| E1 | VTVL-H1 and every existing test stay as they are; D2 (flat Earth) stays for the hop and is superseded for expansion missions only |
| E4 | Fixed-step RK4 for powered, separation and contact phases; adaptive integration in coast, switching at events |
| E5 | Frames: ECI (J2000 axes), ECEF (rotating), pad ENU, Moon-centred inertial; Moon position first analytic, later from a published JPL ephemeris with checked licence |
| F1 | Coast integrator: Dormand–Prince 8(5,3), default relative tolerance 1e-12 |

All other expansion decisions (E2, E3, E6 to E8, F2 to F10, H1 to H8) remain **Proposed**.

## 2026-11-23 - Phase 12a: orbital module implementation choices (PROPOSED)

Implementation of the approved E1, E4, E5 and F1. **Status: Proposed**, for review.
**Recorded by:** Claude (AI assistant).

| ID | Proposed |
| --- | --- |
| P12-01 | Orbital code is its own library `vtvl_orbit`, depending on `core` only; the hop and its tests are untouched (E1) |
| P12-02 | DOP853 step control copied from SciPy (error norm, factors 0.9 / 0.2 / 10, exponent -1/8, initial step), so the C++ and SciPy integrators can be compared step for step (ORB-V10); defaults rtol 1e-12, atol 1e-9 |
| P12-03 | Earth constants: mu 3.986004418e14, WGS 84 a and f, J2 1.0826267e-3, omega_E 7.292115e-5 rad/s |
| P12-04 | ECI/ECEF by uniform rotation theta_0 + omega_E t; precession, nutation and polar motion neglected until a phase needs them |
| P12-05 | Exact two-body reference by universal variables (Vallado Alg. 8), Stumpff functions by series for abs(psi) < 0.1 |
| P12-06 | Command-line program `vtvl_orbit` (propagate, kepler, elements; JSON out with 17 significant digits) for cross-checks and demonstrations |

## 2026-11-23 - Expansion decisions F2, F10 (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-23, by explicit choice ("Approve F2 and F10") when asked
before Phase 12b. **Recorded by:** Claude (AI assistant).

| ID | Approved |
| --- | --- |
| F2 | Gravity fidelity G0 to G4 as in Part 2 section 2.1, each a configuration choice with its own tests |
| F10 | Every orbital routine gets a Python reference (NumPy/SciPy) compared with the C++ code |

E2, E3, E6 to E8, F3 to F9 and H1 to H8 remain **Proposed**.

## 2026-11-23 - Phase 12b: transfer and three-body implementation choices (PROPOSED)

**Status: Proposed**, for review. **Recorded by:** Claude (AI assistant).

| ID | Proposed |
| --- | --- |
| P12-07 | Lambert: universal variables with bisection on psi (Vallado Alg. 58), zero-revolution only; multi-revolution transfers flagged, not solved; 0 and 180 deg refused |
| P12-08 | CR3BP mass parameter from GM_Moon 4.9028e12 and GM_Earth 3.986004418e14 (0.0121505839), provisional until the ephemeris constants (F3) |
| P12-09 | Lagrange points by guarded Newton from Hill-sphere starting values; Python reference by the classical quintics |
| P12-10 | `vtvl_orbit` gains hohmann, lambert, lagrange and cr3bp commands |

## 2026-11-23 - Expansion decisions F3, F4 (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-23, by explicit choice ("Approve F3 as proposed",
"Approve F4 as proposed") when asked before Phase 12c. **Recorded by:** Claude (AI assistant).

| ID | Approved |
| --- | --- |
| F3 | Ephemeris: analytic Moon (G2) first, labelled as such in every result; later a JPL DE440 (or later) extract vendored with source and hash |
| F4 | Time: mission time in seconds from an epoch; UTC for display, TDB for the ephemeris, the conversion explicit and tested |

E2, E3, E6 to E8, F5 to F9 and H1 to H8 remain **Proposed**.

## 2026-11-23 - Phase 12c: time, analytic Moon and G2 implementation choices (PROPOSED)

**Status: Proposed**, for review. **Recorded by:** Claude (AI assistant).

| ID | Proposed |
| --- | --- |
| P12-11 | Mission time = TT seconds since J2000.0 (double); TDB taken equal to TT (difference below 2 ms, bounded and documented) until the JPL ephemeris |
| P12-12 | Leap-second table copied from IANA leap-seconds.list (through Bulletin C 72, expires 2027-06-28); outside 1972 to the expiry, conversions refuse unless extrapolation is requested |
| P12-13 | UT1 approximated by UTC for the Earth rotation angle (error below 0.004 deg) |
| P12-14 | Analytic Moon = JPL mean ecliptic elements (DE405/LE405 fit, J2000) as a precessing ellipse, ecliptic to equator by 84381.406 arcsec; outputs labelled ANALYTIC; measured error vs Horizons DE441 0.5 to 2.9 deg kept as a bounded regression test |
| P12-15 | G2 adds the Moon as a point mass with the indirect term (Earth-centred frame); epoch given as TDB seconds; G0/G1 unchanged |

## 2026-11-24 - Expansion decisions E2, F5 (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-24, by explicit choice ("Approve E2 as proposed",
"Approve F5 as proposed") when asked before the free-return work. **Recorded by:** Claude (AI assistant).

| ID | Approved |
| --- | --- |
| E2 | P3 free-return flyby first; P4 lunar orbit later, with propellant loaded in LEO as an explicit, documented assumption sized by the tanker analysis |
| F5 | First lunar profile: P3 free return, targeting perilune altitude and Earth entry flight-path angle |

E3, E6 to E8, F6 to F9 and H1 to H8 remain **Proposed**.

## 2026-11-24 - Phase 13: free-return design choices (PROPOSED)

**Status: Proposed**, for review. **Recorded by:** Claude (AI assistant).

| ID | Proposed |
| --- | --- |
| P13-01 | Impulsive TLI from a 200 km circular parking orbit placed in the Moon's orbital plane (launch-site and parking-orbit constraints are not yet modelled); finite burns come with the engine model |
| P13-02 | Design chain: Lambert first guess over aim points every 15 deg, then Newton on the dv vector to (perilune altitude, out-of-plane offset, vacuum return perigee), then to (perilune altitude, out-of-plane offset, entry flight-path angle) |
| P13-03 | Defaults: perilune 250 km above the 1737.4 km lunar reference sphere; entry interface 120 km geodetic; entry angle -6.5 deg inertial as a placeholder until the entry corridor (ENT-01) |
| P13-04 | Events by the Illinois method on smooth functions (range rate to the Moon, r.v, geodetic altitude) to 1 us; trial trajectories over 20 000 steps per 30-minute piece count as failed |
| P13-05 | `vtvl_orbit freereturn` command (JSON summary, optional CSV) and `python -m vtvl.freereturn_plot` (inertial and rotating views) |

## 2026-11-24 - Phase 14: JPL ephemeris tables and G3 implementation choices (PROPOSED)

Completes F3 (approved): the JPL ephemeris is vendored with source and hash. **Status of the
choices below: Proposed**, for review. **Recorded by:** Claude (AI assistant).

| ID | Proposed |
| --- | --- |
| P14-01 | Ephemeris = JPL Horizons vector tables (DE441), Moon every 2 h and Sun every 12 h, geocentric ICRF TDB, 2026-11-01 to 2028-01-01, downloaded by the user, SHA-256 a2ce81da...27bd (Moon) and b65660a7...c621 (Sun) in data/ephemeris/SHA256SUMS; a new period or download is a new file and a new entry |
| P14-02 | Cubic Hermite interpolation of position with velocity; no extrapolation outside the table |
| P14-03 | Record times from the calendar column (exact); the 9-decimal Julian date must agree to 1 ms |
| P14-04 | GM of the Moon and Sun read from the table headers (4902.800066 and 132712440041.93938 km^3/s^2); G2 keeps 4.9028e12 m^3/s^2 for the Moon |
| P14-05 | G3 = G1 + Moon + Sun in the indirect form; ICRF used as J2000 axes (0.02 arcsec apart) |
| P14-06 | `.gitattributes` stores data/ephemeris byte for byte (no line-ending conversion) |

## 2026-11-24 - Hardening: tests fail on missing or stale C++ programs (PROPOSED)

**Status: Proposed**, for review. **Recorded by:** Claude (AI assistant).
Context: in Phase 13, `vtvl_orbit` failed to compile on MSVC, and 13 Python cross-checks were
skipped quietly ("s") instead of failing.

| ID | Proposed |
| --- | --- |
| H-T1 | A Python test that needs a C++ program fails when the program is missing; `VTVL_ALLOW_MISSING_PROGRAMS=1` skips instead, with the reason shown |
| H-T2 | A Python test also fails when the program is older than any file in the source folders it is built from (2 s tolerance), since a failed build without `--clean-first` leaves the old program in place; `VTVL_ALLOW_STALE_PROGRAMS=1` turns this off |
| H-T3 | The long statistical campaigns keep their size: the run time (about 7 to 9 minutes with `--runslow`) is theirs, and shortening them would weaken what they verify. Running tests in parallel (pytest-xdist) is an option for the user's machine, not adopted here |

## 2026-11-24 - Expansion decisions H2, H7 and the entry-corridor approach (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-24, by explicit choice when asked before the entry
work ("Approve H2 and H7", "Bound it, table later", "Yes, as proposed").
**Recorded by:** Claude (AI assistant).

| ID | Approved |
| --- | --- |
| H2 | Heating as an indicator: Sutton–Graves convective stagnation heat flux and its integral (heat load) against stated limits; no thermal model of the structure |
| H7 | Radiative heating not modelled in the first version; stated as a limitation for lunar return (about 11 km/s) |
| P15-01 | Classical corridor: shallow edge = skip-out boundary flown with full lift down (bank 180 deg); steep edge = peak sensed deceleration at the limit flown with full lift up (bank 0); entry interface 120 km |
| P15-02 | Spacecraft entry inputs as LABELLED placeholders until vehicle sizing (E3): L/D 0.3, ballistic coefficient m/(C_D A) 300 kg/m^2, nose radius 1 m, deceleration limit 10 g; the corridor is also tabulated over ranges of L/D and ballistic coefficient |
| P15-03 | **Deviation from Part 3 section 3.2** (US76 to 1000 km): the US76 model ends at 86 km. Until a sourced 86–1000 km table is vendored, the corridor is computed both with vacuum above 86 km and with an exponential continuation as a bound, and the movement of its edges is reported |

E3, E6 to E8, F6 to F9, H1, H3 to H6 and H8 remain **Proposed**.

## 2026-11-24 - Phase 15: entry implementation choices (PROPOSED)

**Status: Proposed**, for review. **Recorded by:** Claude (AI assistant).

| ID | Proposed |
| --- | --- |
| P15-04 | 3-DoF point-mass entry with constant L/D and ballistic coefficient (trim), bank angle about the air-relative velocity, atmosphere turning with the Earth, gravity G1 |
| P15-05 | Sutton–Graves k = 0.1112 / (2 sqrt(101325)) = 1.7467e-4 SI, derived from TR R-376 Table II with p_s = rho V^2 and H_s - H_w = V^2/2 |
| P15-06 | Flight ends captured below 25 km, or skipped out at the first sample above 120 km while climbing; loads sampled every 0.5 s with parabolic peak refinement |
| P15-07 | Corridor edges by bisection to 1e-5 deg in -30 to -0.2 deg; without a skip-out edge (below orbital speed) the shallow side is reported as "no skip-out boundary" |
| P15-08 | ENT-01 applied in `vtvl_orbit freereturn`: corridor computed at the design's own entry-interface state; `"accepted"` only inside it |

## 2026-11-24 - Expansion decision H6 (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-24, by explicit choice ("Approve H6 and start").
**Recorded by:** Claude (AI assistant).

| ID | Approved |
| --- | --- |
| H6 | Entry guidance: bank-angle modulation of the lift vector, numerical predictor-corrector on the range to the landing site, constrained by g-load and heating limits |

E3, E6 to E8, F6 to F9, H1, H3 to H5 and H8 remain **Proposed**.

## 2026-11-24 - Phase 16: entry guidance implementation choices (PROPOSED)

Implements the approved H6. **Status of the choices below: Proposed**, for review.
**Recorded by:** Claude (AI assistant).

| ID | Proposed |
| --- | --- |
| P16-01 | Predictor-corrector every 2 s: constant-|bank| prediction to 25 km with the guidance model; secant corrector in cos|bank| from the last answer |
| P16-02 | Limits before range: predicted peak deceleration <= 0.95 x limit and peak heat flux <= 4 MW/m^2 (placeholder), by raising the lift |
| P16-03 | Density estimate from the sensed deceleration (filter gain 0.3 per cycle, active above 0.05 g), scaling the predictor's density |
| P16-04 | Bank reversals on a heading-error deadband of 0.5 + 3.5 (V/V_entry) deg; bank rate 15 deg/s, held over 0.5 s steps |
| P16-05 | ENT-V2 dispersions (placeholders): entry angle +-0.25 deg, density +-15 %, L/D and ballistic coefficient +-5 %, uniform; acceptance (placeholder): reach the end of guidance, miss < 10 km, peak below the g and heat-flux limits |
| P16-06 | `vtvl_orbit guided` and `vtvl_orbit entry-campaign` commands; the guided log is replayable (bank held per 0.5 s) |

## 2026-11-24 - Expansion decision E3 and the sizing assumptions (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-24, by explicit choice ("Approve E3", payload "100 t",
assumptions "Yes, start with these"). **Recorded by:** Claude (AI assistant).

| ID | Approved |
| --- | --- |
| E3 | Vehicle size from our own sizing tool, driven by mission requirements, with payload, Isp and structural fractions as stated assumptions; no real vehicle's numbers |
| S-01 | Requirement: 100 t payload to a 200 km circular orbit at 28.5 deg, both stages reusable |
| S-02 | Booster (stated assumption): Isp 311 s at sea level and 340 s in vacuum; structural fraction 0.06; return-to-launch-site reserve 1.8 km/s |
| S-03 | Spacecraft (stated assumption): Isp 375 s in vacuum; structural fraction 0.10 including the heat shield; deorbit and landing reserve 0.2 km/s |
| S-04 | Ascent losses (gravity, drag, steering), stated assumption: 1.6 km/s |

Structural fraction = dry mass / (dry mass + all propellant of that stage, reserves included).
Every result of the sizing tool carries these assumptions and their sensitivities.

E6 to E8, F6 to F9, H1, H3 to H5 and H8 remain **Proposed**.

## 2026-11-24 - Phase 17: sizing modelling choices (PROPOSED)

Implements the approved E3 with S-01 to S-04. **Status of the choices below: Proposed**, for review.
**Recorded by:** Claude (AI assistant).

| ID | Proposed |
| --- | --- |
| P17-01 | The booster's ascent burns at the mean of its sea-level and vacuum Isp (325.5 s); the losses (S-04) carry the rest of the ascent effects |
| P17-02 | Reserves (booster return, spacecraft deorbit and landing) burn at vacuum Isp |
| P17-03 | Tankers are the same vehicle carrying their 100 t payload as propellant; transfer losses, boil-off and the rendezvous itself are not modelled (E2: a documented, explicit event) |
| P17-04 | `config/vehicles/expansion_sized.toml` is generated by the tool, never edited by hand; a test fails if the committed file differs from the tool's output |

**Correction recorded:** Part 1 section 3.2, P4 row: 3.92 / 175 / 292 / 437 t corrected to
3.89 / 174 / 289 / 434 t (exact 3.8947 / 173.7 / 289.5 / 434.2 t), found by the sizing tests.

## 2026-11-24 - Phase 17 decisions: user review

**Decided by:** Mahesh Pedasingu (AskUserQuestion). **Recorded by:** Claude (AI assistant).
The Proposed entries above stay as written; this entry supersedes them where it differs.

| ID | Status | Decision |
| --- | --- | --- |
| P17-01 | **Approved, changed** | The 325.5 s mean is NOT the booster's ascent performance. It is kept only as a preliminary sizing approximation, labelled as such in the tool's output and the vehicle file. The ascent simulation computes Isp from the engine model and the ambient pressure at every instant (`isp_at_pressure`: fixed nozzle, Isp falls linearly with ambient pressure from vacuum Isp to sea-level Isp at 101325 Pa). |
| P17-02 | **Approved, changed** | Reserve burns are no longer all at vacuum Isp. Each burn states its operating condition and uses the Isp for it: vacuum burns at vacuum Isp, burns near sea level (landings) at sea-level Isp. |
| P17-03 | **Approved as written** | Tankers carry 100 t of propellant, with zero transfer losses and zero boil-off. These are idealised assumptions, documented as such; the model stays open to adding losses later. |
| P17-04 | **Approved as written** | `config/vehicles/expansion_sized.toml` is generated by the tool only and never hand-edited; generation is deterministic and a test checks the committed file. |

**New assumption S-05 (approved by the user with P17-02):** the reserve burns.

| Stage | Burn | dv | Isp | Condition |
| --- | --- | --- | --- | --- |
| Booster | boost-back and entry | 1400 m/s | 340 s | high altitude, vacuum |
| Booster | landing | 400 m/s | 311 s | near sea level |
| Spacecraft | deorbit | 50 m/s | 375 s | vacuum |
| Spacecraft | landing | 150 m/s | 330 s (new: spacecraft sea-level Isp) | near sea level |

The totals stay as S-02 (1800 m/s) and S-03 (200 m/s). The spacecraft's 375 s (S-03) is its vacuum Isp.

**Effect:** liftoff mass 2865.4 t → 2888.7 t (+23.3 t). The P3 flyby with no payload is still a
single launch, with a 0.5 t margin (was 0.6 t). The tanker counts are unchanged.

## 2026-11-24 - Phase 18: ascent to orbit

**Decided by:** Mahesh Pedasingu (AskUserQuestion): ascent trajectory as the next phase; booster
thrust-to-weight 1.4 and spacecraft 0.9; a 4 g limit by throttling and no q limit; a
Mach-dependent Cd capability with a constant Cd until a sourced table exists (TR R-100 has only
plots); C++ production code with an independent Python reference and cross-checks, which fail
when the program is missing. **Recorded by:** Claude (AI assistant).

| ID | Status | Decision |
| --- | --- | --- |
| S-06 | **Approved** | Booster thrust-to-weight 1.4 at liftoff (sea-level thrust); spacecraft 0.9 at ignition (vacuum thrust); thrust acceleration at most 4 g0, by throttling; dynamic pressure recorded, not limited |
| S-07 | **Approved (placeholder)** | Drag Cd(Mach) from a table; until a sourced table exists, a constant Cd 0.5, LABELLED PLACEHOLDER, swept 0.3 to 0.8 |
| P18-01 | Proposed | Drag reference diameter 9 m (placeholder with S-07; swept 8 to 10 m) |
| P18-02 | Proposed | Vertical rise to 50 m/s air-relative, pitch-over at a constant kick angle, gravity turn at zero angle of attack, 3 s staging coast |
| P18-03 | Proposed | Spacecraft guidance: linear-tangent pitch with a constant yaw, solved by Newton for a circular 200 km orbit at 28.5 deg (ascending node free); kick angle chosen for the most propellant left |
| P18-04 | Proposed | The 4 g limit applies to thrust acceleration; no minimum throttle |
| P18-05 | Proposed | Losses measured along the inertial velocity, so their sum is directly the sizing's "losses" term (S-04) |
| P18-06 | Proposed | Exit gates: AV-1 orbit reached (tolerances in MATHEMATICAL_MODEL section 35); AV-2 spacecraft propellant at cutoff above its reserve; AV-3 flown losses reported against S-04 |
| P18-07 | Proposed | The C++ program takes the vehicle only as arguments, with no built-in copy; the Python wrapper reads the generated vehicle file (the C++ TOML subset does not read its `[[...]]` tables) |

**Result:** AV-1 and AV-2 pass. The spacecraft keeps 9.26 t beyond its reserve, and the flown
losses are 1488 m/s against the 1600 m/s assumed.

**Also changed:** CI's Windows job now passes `VTVL_ORBIT_EXE`. Its build folder is not one of
the folders the tests search, so the existing orbit cross-checks would have failed there.

## 2026-11-24 - T-01: fast runs and full validation

**Asked by:** Mahesh Pedasingu. Separate fast everyday tests from full validation without
deleting or weakening any test; clear commands; CI keeps running everything; counts, times,
failures and skips reported separately; the fast run about two minutes on the laptop where
practical; a passing fast run is not called validation. **Recorded by:** Claude (AI assistant).

| ID | Status | Decision |
| --- | --- | --- |
| T-01 | Proposed | The two workflows and the list of full-validation tests in docs/TESTING.md. C++: `Full_` test names, ctest label `full`, the presets `*-fast` (label excluded, 4 jobs) and `windows-msvc-full`. Python: marker `full` (was `slow`), deselected (not skipped) unless `--full`, plus an automatic `crosscheck` marker and a per-group summary. CI runs everything. |

Three C++ tests were renamed with the `Full_` prefix; their contents are unchanged. The Python
`slow` marker was renamed `full`, and `--runslow` still works. Five more Python tests or cases
were marked `full`, as listed in docs/TESTING.md.

## 2026-11-24 - Phase 18 review and Phase 18b changes

**Decided by:** Mahesh Pedasingu (AskUserQuestion). **Recorded by:** Claude (AI assistant).
The Phase 18 entry above stays as written; this entry supersedes it where it differs.

| ID | Status | Decision |
| --- | --- | --- |
| P18-01 | **Approved** | 9 m drag diameter, preliminary |
| P18-05 | **Approved** | Losses along the inertial velocity, with the force projections documented (MATHEMATICAL_MODEL sections 35 and 36) |
| P18-07 | **Approved** | The vehicle, and now the whole scenario, reach the C++ program only as command-line arguments |
| P18-02 | Proposed (modified) | Vertical rise, pitch-over, gravity turn kept. The 50 m/s trigger and the 3 s coast are preliminary and configurable (`config/ascent/expansion_ascent.toml`, CLI), with sensitivity tests. MECO, separation and spacecraft ignition are explicit events; ignition is never forced (P18-08) |
| P18-03 | Proposed (modified) | Linear-tangent steering kept. The kick is configurable (fixed or searched); the search is deterministic (grid, continuation, golden section, P18-09); the margin is maximised only among feasible trajectories; every candidate is reported with its reason; no feasible trajectory means none is offered |
| P18-04 | Proposed (modified) | The 4 g limit kept; throttle range [throttle_min, throttle_max] = [0.40 (UNRESOLVED engine assumption), 1.0]; shortfalls (the acceleration limit, an optional q limit) are reported as violations, never hidden |
| P18-06 | Proposed (modified) | AV-1 to AV-3 with tolerances, tests, expected behaviour, failure conditions and level (MATHEMATICAL_MODEL section 36). Verified only when all gates pass in both codes and the full-validation run passes on Windows and in CI |
| P18-08 | Proposed | Separation at MECO + 0 s with a 1 m/s relative impulse (momentum conserved); ignition needs at least 2 m of clearance and at most 1 kPa of q, waiting up to 10 s after MECO + 3 s, else the flight fails. Values chosen by the user as UNRESOLVED placeholders |
| P18-09 | Proposed | Kick search 1 to 10 deg in 0.5 deg steps (was 1 to 6: an 80 m/s trigger needs 7.7 deg), continuation for kicks whose guidance failed, and a warning when the best grid kick is on the range's edge |
| P18-10 | Proposed | A trajectory that reaches the ground fails at once; at most 200,000 integration steps per 1 s interval |
| P18-11 | Proposed | `config/ascent/expansion_ascent.toml`: the hand-maintained ascent scenario (mission, engine, aero, guidance search, staging), read by the Python wrapper |

**Found while doing this:**
- With the kick range widened, the solver crawled through trajectories that had gone below
  ground (P18-10).
- A C++ test case had always been flying underground before running dry; it now climbs, and a
  separate test checks the ground failure.
- A Python closure bug put the booster at its separation state when measuring clearance; caught
  by the cross-check.

## 2026-11-25 - Review of the Phase 18b decisions

**Decided by:** Mahesh Pedasingu (AskUserQuestion). **Recorded by:** Claude (AI assistant).

| ID | Status | Note |
| --- | --- | --- |
| P18-02 | **Approved** | As in the 2026-11-24 entry |
| P18-03 | **Approved** | As in the 2026-11-24 entry |
| P18-04 | **Approved** | throttle_min 0.40 stays labelled UNRESOLVED |
| P18-08 | **Approved** | The staging values stay labelled UNRESOLVED placeholders |
| P18-09 | **Approved** | As in the 2026-11-24 entry |
| T-01 | **Approved** | As in the 2026-11-24 entry |
| P18-06 | Proposed (revised again) | Gates strengthened: exact quantities, frames, units and comparison methods; every constraint numeric; the loss identity and its sign convention; 1600 m/s compared, not enforced; verification levels L1 to L6, with C++/Python agreement explicitly not physical validity. Specification: docs/specs/P18_06_10_11_REVISION.md |
| P18-10 | Proposed (revised) | Contact by event and interpolation against the terrain surface with a configured reference offset; GROUND_IMPACT only in ascent phases; configurable step limit with STEP_LIMIT_EXCEEDED; the termination record; tests. Same specification |
| P18-11 | Proposed (revised) | The TOML stays the single authority; Python validates; the C++ validates independently; effective configuration and a SHA-256 recorded; no undocumented defaults; tests; no C++ TOML parsing. Same specification |

**Not implemented:** P18-06, P18-10 and P18-11 as revised wait for approval of the specification
and its four TO DECIDE items. The code stays at the validated baseline 774b2cf.

| ID | Status (2026-11-25, later) | Decision |
| --- | --- | --- |
| P18-06 | **Approved** | As in docs/specs/P18_06_10_11_REVISION.md section 2, with the section 6 choices (AV-3: the allowance comparison is a reported finding; test-only model switches for L4) |
| P18-10 | **Approved** | As in section 3: terrain = WGS 84 ellipsoid at 0 m (stand-in); h_ref = 0 m (UNRESOLVED placeholder) |
| P18-11 | **Approved** | As in section 4 |

**Decided by:** Mahesh Pedasingu ("Approve and implement"). Implementation keeps the validated
baseline: nominal results must stay identical, and any change is reported before acceptance.

**2026-11-25, implementation of P18-06, P18-10 and P18-11:** built as specified (MATHEMATICAL_MODEL
section 37). The nominal result is unchanged bit for bit. Two clarifications were made during
implementation and recorded in the specification:
- the step limit has a floor of 3 per integration;
- the canonical values are written in "%.17g" (identical in both languages) instead of shortest
  round-trip.

Verified L1 to L5 on Linux. L6 (Windows full run, CI) is pending.

## 2026-11-25 - H-T4: staleness judged by content (supersedes H-T2)

**Decided by:** Mahesh Pedasingu (AskUserQuestion: "Content manifest"). **Recorded by:** Claude
(AI assistant).

| ID | Status | Decision |
| --- | --- | --- |
| H-T4 | **Approved** (approach) | Replaces H-T2's timestamp comparison, which failed both ways: unzipped files with older times hid real changes (the 2026-11-24 Windows run tested old programs), and new files a program does not use flagged it (`src/core/sha256.hpp` and `vtvl_sim`, 2026-11-25). |

**How H-T4 works:**
- **Writing the manifest:** after each link, a POST_BUILD step (`tools/cmake/source_manifest.cmake`)
  writes `<program>.sources` for `vtvl_sim`, `vtvl_fsw`, `vtvl_orbit` and `vtvl_core_crosscheck`.
  - It starts from the program's own .cpp files and those of the project libraries it links.
  - It follows every quoted include recursively, conditional ones too, so the set can only be
    larger than what was compiled.
  - A configure-time generated header counts as its template.
  - An unresolved quoted include stops the build.
  - Each line is `<sha256>  <path>`, sorted by path.
- **Checking it:** `conftest.check_fresh` re-hashes every listed file and fails, naming up to five
  changed or deleted files. A missing manifest also fails ("rebuild with CMake").
  `VTVL_ALLOW_STALE_PROGRAMS=1` still turns the check off on purpose.
- **Tests** (`tests/test_harness.py`):
  - every program's manifest matches the current sources;
  - a changed file fails even when the program is dated in the future;
  - an old program date alone does not fail;
  - a deleted file and a missing manifest fail;
  - an independent Python include scan finds exactly the manifest's files, with the same SHA-256s.

**Mutations:**
- the hash comparison disabled: caught;
- the scan not following includes (34 files down to 14 for `vtvl_orbit`): caught.

A third mutation, dropping the include resolution relative to the including file, changed
nothing, because every project include resolves under `src/`. It is an equivalent mutation.

**Limits:**
- Files outside `src/` that a program reads at run time (scenarios, ephemerides) are inputs, not
  sources, and are not in the manifest.
- The check says whether a program matches the current sources. It does not rebuild them.

## 2026-11-25 - Phase 19: booster return (H1 approved; S-08 recovery-site and engine placeholders)

**Decided by:** Mahesh Pedasingu (AskUserQuestion). **Recorded by:** Claude (AI assistant).

| ID | Status | Decision |
| --- | --- | --- |
| H1 | **Approved** | Boostback to the launch site, atmospheric descent and a landing burn to a tower approach gate. This phase is **3-DoF**: point-mass translation; variable mass; boostback guidance to the launch site; a rate-limited thrust-direction reversal; drag from documented assumptions; a controlled landing burn; a numerically defined approach gate; explicit success and failure conditions; an independent Python reference; C++/Python cross-checks, regression tests and sensitivity studies. **Deferred to the 6-DoF phase:** grid-fin forces, attitude dynamics, gimbal dynamics and physical tower capture. **No recovery is assumed:** the actual propellant use is computed and its feasibility reported, and the 1800 m/s reserve (S-05) is not assumed sufficient. The ascent and hop baselines are kept. |
| H2 | **Approved** (indicator) | Sutton-Graves heating as a limit indicator (Part 3 section 1.2). |
| S-08 | **Approved, all UNRESOLVED placeholders** (hypothetical test geometry, not a real site or tower) | **Frame:** pad ENU (+x east, +y north, +z up), origin at the pad reference point on the WGS 84 ellipsoid. Positions and tolerances are configurable. |

**S-08 values.** These are hypothetical test geometry, not a real site or tower:

- **Tower:** reference at pad ENU (0, +500, 0) m. Catch point 100 m above the local ground.
- **Approach gate:** 200 m above the local ground at the tower. Every criterion is reported
  separately, with its margin, in the tower frame:
  - horizontal position error <= 5 m;
  - vertical position error within +/-5 m;
  - horizontal speed <= 2 m/s;
  - vertical speed 0 +/-5 m/s.
- **Velocities:** relative to the ground (Earth-fixed), in ENU.
- **Reaching the gate is not capture.** Capture needs a separate, validated contact and
  relative-motion model.
- **Abort safe zone:** a circle of radius 1000 m centred at pad ENU (+5000, 0). Acceptance needs
  all of:
  - the predicted abort impact is inside the circle;
  - the actual impact is inside the circle;
  - neither the predicted nor the actual post-abort trajectory enters the tower keep-out region
    (radius 2000 m around the tower).

  An abort that is carried out is not the same as an arrival in the safe zone.
- **Engines:**
  - boostback thrust is 30 % of the total liftoff-rated thrust;
  - landing thrust is 3 %;
  - the minimum throttle is 0.40 for both;
  - the thrust direction turns at most 10 deg/s, in every phase.

  The thrust in newtons and the thrust-to-weight come from the configured vehicle at each moment;
  nothing is hard-coded.
- **Aerodynamics and limits:**
  - booster Cd 1.0 (engines first) on a 9 m diameter;
  - an entry burn if the predicted peak dynamic pressure exceeds 60 kPa or the predicted
    Sutton-Graves heating exceeds 1 MW/m2, with a nose radius of 4.5 m.

**Guidance (approved approach: predictor-corrector):**
- **Boostback:** the impact point is predicted with gravity and drag, and the thrust direction and
  burn duration are corrected toward the target. The prediction is redone as the state changes.
- **Landing burn:** the ignition time and throttle are solved so the booster reaches the gate.
  Infeasible solutions are rejected.
- **Abort:** gate feasibility is evaluated continuously, and the predicted reason and state are
  recorded.

**Correction recorded:** the option text gave a landing thrust-to-weight of about 1.7. That was
wrong. With the sized vehicle, 3 % of 39.66 MN is 1.19 MN, against about 1.33 MN of weight near the
booster's 135 t dry mass, so the thrust-to-weight is about 0.9. The model computes this and reports
the consequence.

**Proposed** (guidance and model parameters this phase needs that the approved values do not set;
all configurable, for review):

| ID | Proposed |
| --- | --- |
| P19-01 | The gate "corridor" is defined by feasibility, not new numbers: at each phase gate (boostback complete, entry interface, landing ignition) the remaining guided flight is predicted; if it cannot reach the approach gate within every criterion with the propellant left, the booster aborts |
| P19-02 | The entry burn uses the boostback engine subset (30 %), retrograde to the ground-relative velocity, starting at the entry interface (70 km, Part 1 section 2.2), until the predicted peaks are within the limits |
| P19-03 | The flip is complete (engines may light) when the thrust direction is within 1 deg of the commanded direction; the attitude turns at the same 10 deg/s limit with the engines off |
| P19-04 | The boostback ends when the predicted ballistic impact point is within 50 m of its target (the tower reference); the residual is for the landing burn |
| P19-05 | The landing burn uses zero-effort-miss / zero-effort-velocity (ZEM/ZEV) guidance in the tower frame; its time to go at ignition is set by a planning throttle of 0.8; the ignition time is the one, among those found feasible by prediction on a 0.5 s grid, that leaves the most propellant |
| P19-06 | Abort: an impact-point burn (boostback engine subset) aimed at the zone centre until the predicted impact is within half the zone radius, or the propellant runs out; then ballistic |
| P19-07 | The tower keep-out is a vertical cylinder of unlimited height (the conservative reading of "region of radius 2000 m") |
| P19-08 | Guidance runs every 0.1 s, with commands held between updates; predictions use the same dynamics (J2, USSA-1976, drag) as the flight |
| P19-09 | The vehicle's 4 g thrust-acceleration limit (S-06) also applies to the return burns |
| P19-10 | Impact means geodetic height 0 (the WGS 84 ellipsoid; no terrain or sea-surface model) |

## 2026-11-25 - Phase 19 implemented (3-DoF); findings and new proposals

Implemented as approved (H1, H2, S-08) with the P19-01 to P19-10 proposals as written. Those stay
**Proposed** (configurable; MATHEMATICAL_MODEL section 38 describes each). Nothing in the approved
values was changed.

**Findings (computed, not assumed):**
1. The approved return is **infeasible**: the boostback needs more than the 99.3 t reserve (it runs
   dry with the predicted impact 391.5 km from the tower); the separation phase gate aborts, and the
   abort cannot reach the zone either (ABORT_FAILED, 386.5 km).
2. The approved 3 % landing thrust (T/W 0.90 at the dry mass) cannot reach the gate from any
   ignition time.
3. With the proposed horizontal-only boostback guidance, extra return propellant (analysis, up to
   +600 t) never brings the impact to the tower; the ascent margin (9.27 t) could not carry it.
4. The boostback fraction above 30 % changes nothing while the 4 g cap (P19-09) applies.

**Proposed (for review; not implemented):**

| ID | Proposed |
| --- | --- |
| P19-11 | Boostback guidance may also steer the vertical component (a lofted boostback); to be compared with the horizontal-only P19-04 on the same cases, without a claim of optimality |
| P19-12 | Record the H1 return-to-launch-site profile as infeasible for the sized vehicle and choose what to study next: a downrange landing (no boostback), a larger reserve with a re-sized vehicle, or a different staging point |
| P19-13 | Revisit the 3 % landing fraction (S-08): the descent study needs about 8 % with this guidance |

## 2026-11-25 - P19-11 approved, P19-12 deferred to its results, P19-13 approved (10 %)

- **P19-11 Approved:** the boostback guidance may also steer the vertical component (lofted
  boostback). Implemented as an option beside the horizontal-only P19-04, so the two are compared
  on the same cases; no claim of optimality. Method: the Newton step uses the 2x3 Jacobian of the
  predicted impact (east, north) with respect to the inertial velocity along local east, north and
  up (1 m/s perturbations), solved for the minimum-norm velocity change. Scenario key
  `guidance.boostback_vertical` (1: lofted, the default as approved; 0: horizontal only, kept for
  the comparison). The abort's impact-point burn (P19-06) uses the same setting.
- **P19-12 Deferred:** the choice of the next recovery profile waits for the P19-11 results (the
  propellant a lofted return needs).
- **P19-13 Approved:** the landing engine fraction becomes **10 %** of the liftoff-rated thrust,
  superseding the 3 % of S-08 (S-08's other values are unchanged). Still an UNRESOLVED placeholder
  (no engine data). Thrust-to-weight at the dry mass about 3.0 (computed, not assumed).

## 2026-11-25 - P19-11 / P19-13 implemented; finding; P19-14 proposed

Implemented as approved (MATHEMATICAL_MODEL section 38b). Finding: the approved vertical steering,
taken as the minimum-norm Newton step, thrusts mostly downward (a dive, not a loft): 53 km closer
than horizontal-only with the 99.3 t reserve, but with +300 t or more it flies into the ground during
the boostback. No case returns the booster. The horizontal-only option was also moved to the
booster's local axes (it had used the pad's axes); with +300 t it now completes the boostback, then
the entry burn runs dry.

**Proposed (for review; not implemented):**

| ID | Proposed |
| --- | --- |
| P19-14 | Constrain the vertical steering of P19-11 to upward only (the thrust's local up component >= 0, a true loft); otherwise make horizontal-only the default again. To be compared on the same cases |

## 2026-11-26 - P19-14 approved and implemented: upward-only loft

**P19-14 Approved:** the vertical steering of P19-11 is limited to upward or level (the thrust's
local up component >= 0), as the default; horizontal-only stays available for comparison
(`guidance.boostback_vertical` 1 / 0). Results in MATHEMATICAL_MODEL section 38c: with the 99.3 t
reserve the loft never engages (same as horizontal-only, 397.7 km short, ABORT_FAILED); with extra
propellant it saves 18 to 37 t of boostback propellant, but no case returns the booster (the entry
burn runs dry). **P19-12 is now due:** choose the next recovery profile.

## 2026-11-26 - P19-12 decided: downrange recovery (Phase 20); P20-01 to P20-04 approved

**P19-12 Approved:** the next recovery profile is a downrange landing with no boostback.

All values below are hypothetical, **UNRESOLVED** simulation assumptions, not real-world safety
limits. The natural impact is a simulation target, not a suitable real-world landing site, until
terrain, maritime safety and recovery-site constraints are modelled.

- **P20-01 Approved (site):** the recovery site is the computed ballistic (no-burn) impact of the
  nominal booster separation state, with the documented gravity (J2) and drag model and the NOMINAL
  atmosphere; expressed in pad ENU; recomputed whenever the ascent or the separation state changes
  (never stored). The current value (about 874 km downrange, 38 km north) is a regression reference
  only. Report the distance between the natural impact and the actual end point. Validated
  independently in Python.
- **P20-02 Approved (entry-burn-only steering):** no boostback or divert burn. Thrust retrograde to
  the air-relative velocity, tilted toward the impact correction (the P19-14 Newton step) by at most
  15 deg. The burn ends successfully only when the predicted peak q and heating are within their
  limits AND the predicted miss is <= 50 m. The landing reserve and feasibility are recomputed every
  1 s from the current state; the reserve is never used; reaching it first is reported INFEASIBLE.
  The landing burn (ZEM/ZEV, P19-05) stays a separate phase. 15 deg and 50 m are configurable,
  not validated, and swept.
- **P20-03 Approved (rules):** the S-08 gate (catch point 100 m, gate 200 m above the ellipsoid
  ground reference; 5 m, +-5 m, 2 m/s, 0 +- 5 m/s), abort zone radius 1 km centred 5 km **uprange**
  of the site, keep-out 2 km around the site; recomputed with the site; checked for consistency
  (zone wholly outside the keep-out); predicted and actual impacts and the whole predicted and flown
  abort trajectories evaluated; an abort in the zone is not declared safe on its impact point alone.
- **P20-04 Approved (dispersions):** separation position 100 m and velocity 1 m/s (1 sigma per ECI
  axis), density and Cd 10 % (relative, 1 sigma), wind 10 m/s from a random direction below 20 km,
  100 cases, a fixed recorded seed (config/recovery/downrange_dispersions.toml).

**Interpretations made in implementing (Proposed; for review):**

| ID | Proposed |
| --- | --- |
| P20-I1 | "Uprange" = opposite the horizontal ground velocity at the natural impact (in the site's local ENU) |
| P20-I2 | Wind: fixed 10 m/s speed (not a sampled speed), direction uniform; "from" azimuth convention |
| P20-I3 | Density and Cd scale = 1 + sigma z, z ~ N(0, 1) clipped at +-3 sigma (positive); all parameters independent |
| P20-I4 | Sampling is done in Python (the recorded seed); the C++ flies each case; the dispersion cases fly to the NOMINAL site |
| P20-I5 | While the landing is predicted infeasible from the current state, no reserve exists to protect; the entry burn continues and the later landing plan decides |
| P20-I6 | The guidance predicts with the same (dispersed) atmosphere as the truth (no estimator): the dispersion results are optimistic for the guidance |
| P20-05 | The steered entry burn stops (INFEASIBLE) if the air-relative velocity turns upward: a retrograde burn that has reversed the descent cannot lower the predicted peaks (seen on slow synthetic entries) |
| P20-06 | The site validation now also requires the launch-site zone to lie wholly outside the keep-out; the Phase 19 zone-sweep case (2500, 0) violated it and was replaced by (3500, 0) |

## 2026-11-26 - Phase 20 items reviewed; P21 trade study approved

- **Approved:** P20-I1 to P20-I5, P20-05 and P20-06 as implemented (values still UNRESOLVED).
- **P20-I6 flagged (stays Proposed):** the guidance predicting with the true dispersed atmosphere is
  optimistic; to be revisited in a later navigation/estimator phase. Dispersion results stay
  labelled optimistic for the guidance.
- **P21 Approved:** the recovery trade study (docs/specs/P21_RECOVERY_TRADE_STUDY.md), analysis
  only; no model, baseline or approved value changes.

## 2026-11-26 - P21 trade study results; P21-01 proposed

Results in MATHEMATICAL_MODEL section 40. The first run (bisection) was invalid and was not used;
the scan found no feasible case for propellant 99.3 to 500 t, q limits 60 to 120 kPa and entry
fractions 0.3 to 0.7. Above 150 t the binding failure is the impact miss (9 to 39 km), caused by the
site being the no-burn natural impact; the q limit binds only at the 99.3 t reserve.

| ID | Proposed |
| --- | --- |
| P21-01 | Redefine the downrange site (superseding P20-01's no-burn natural impact) as the impact of the nominal guided trajectory: a retrograde entry burn that stops when the predicted peaks are within the limits, then the descent, all computed (never stored); then re-run the Phase 20 nominal case, the dispersions and the P21 grid |

## 2026-11-26 - P21-01 approved (supersedes P20-01's site definition)

**P21-01 Approved:** the downrange recovery-site reference is the impact of the nominal burned
trajectory, computed once from the declared nominal reference (the nominal separation state from the
ascent, the downrange scenario file, the nominal atmosphere), never stored as configuration. The
P20-01 natural impact is kept as the comparison baseline; the distance and direction between them
are reported. Every dispersed and trade case targets that same nominal site. P20-02, P20-03 and
P20-04 are unchanged. The site is a computed reference, NOT a validated safe landing location.
Scenario key `downrange.burned_site` (1: P21-01, the default; 0: P20-01 for comparison).

**Interpretation (Proposed, for review):**

| ID | Proposed |
| --- | --- |
| P21-I1 | The nominal burned trajectory is: coast from separation, the P19-02 retrograde entry burn (no steering, no landing reserve) until the predicted peaks are within the limits or the propellant runs out, then ballistic to the ground. The landing burn is not part of it (the landing burn targets the site). If the burn cannot meet the limits, the site is still computed and labelled limits_met = false |

## 2026-11-27 - P21-01 results

MATHEMATICAL_MODEL section 40b. The burned-trajectory site is 30.6 km uprange of the natural impact;
the nominal burn defining it runs dry (limits_met false). Nominal flight: infeasible, abort through
281 kPa. Dispersions: 0/100 reach the gate, 100/100 exceed the q limit in flight. P21 grid: no
feasible case; the closest is 150 t (q 64 kPa, miss 1.1 km at the landing reserve). With the
approved entry-burn-only guidance and this vehicle, no studied combination recovers the booster.

## 2026-11-27 - P21-I1 approved; booster recovery closed (Phases 19 to 21)

- **P21-I1 Approved** as written.
- **Recovery CLOSED:** INFEASIBLE FOR THE CURRENT VEHICLE CONFIGURATION AND ENTRY-BURN-ONLY
  GUIDANCE (closure report docs/reports/RECOVERY_CLOSURE_P19_P21.md). Not a claim that every
  booster-recovery architecture is infeasible. All code, tests, configurations and archived outputs
  are kept; no historical result was changed; the ascent baseline is unchanged.
- **Proposed (not approved, no work started):** 6-DoF booster recovery research (report section 9),
  to be specified and approved separately before any implementation.

## 2026-11-27 - Expansion decisions E6, E7, E8 and H8 (APPROVED)

**Approved by:** Mahesh Pedasingu, 2026-11-27 (AskUserQuestion, on the briefing in
docs/reports/AUDIT_AND_BRIEFING_2026-11-27.md section 4). **Recorded by:** Claude (AI assistant).

| ID | Status | Decision |
| --- | --- | --- |
| E6 | **Approved, with a note** | One flight-software program per vehicle, each behind the Phase 9 interface; no shared software state. **Note:** no booster or spacecraft flight software exists yet; the Phase 18 to 21 ascent and recovery guidance runs inside `vtvl_orbit` on the true state and atmosphere (truth-fed analysis), so FSW-10 is not met for the expansion vehicles |
| E7 | **Approved, with a note** | Expansion documents in `docs/expansion/` (Markdown, versioned with the code), copies in the claude.ai project. **Note:** the repository is authoritative; project copies are refreshed when a document changes. The "13 documents" are the 13 deliverables inside the three Part files |
| E8 | **Approved, amended** | By 31 December 2026: the expansion documents updated for Phases 12 to 21 and reviewed; the orbital module (exists, verified); the sizing tool (exists); one reproducible demonstration of **four components: the hop, the ascent to orbit, orbit propagation, and the Phase 19 to 21 recovery finding**. No new capability. Not before 2027: as in Part 1 section 4 |
| H8 | **Approved, amended** | Part 3 sections 4 to 6 adopted as the expansion's requirements, traceability matrix and V&V plan, with six amendments made in the document update (tracker #15): one verification-level scheme; actual phase numbers; ascent and sizing requirements added; numerical acceptance criteria traced to the phase specs; a status column per requirement; traceability to test files |

Still Proposed from the expansion set: F6 to F9, H3 to H5.

## 2026-11-27 - Expansion documents revised (tracker #15); E4 deviation found (Proposed)

Parts 1 to 3 revised for Phases 12 to 21 with the six H8 amendments (Part 3 sections 4 to 6), under
E7 and E8 (amended). The documents now carry a status per requirement; their review by the owner is
tracker #16. No approved value or baseline was changed.

| ID | Proposed |
| --- | --- |
| E4-D1 | **Deviation found:** E4 (approved 2026-11-23) prescribes fixed-step RK4 for powered, separation and contact phases; Phases 18 to 21 integrate powered flight with adaptive DOP853 and located events, and no decision recorded the change. The hop still uses RK4. To decide: amend E4 for the 3-DoF analysis programs (`vtvl_orbit`), or record the deviation as is. Nothing is changed until then |

## 2026-11-27 - E4 amended (E4-A1); Phase 22 decisions; deadline

**Decided by:** Mahesh Pedasingu (owner), through AskUserQuestion on 2026-11-27. **Recorded by:**
Claude (AI assistant).

**Deadline.** The 31 December 2026 date in E8 is no longer mandatory (owner). E8's scope (four
demonstration components, documents, orbital module, sizing tool) is unchanged; no step is shortened
to meet a date.

| ID | Status | Decision |
| --- | --- | --- |
| E4-D1 | **Resolved by E4-A1** | The deviation of 2026-11-27 is recorded as a scoped amendment, not left as an undocumented deviation |
| E4-A1 | **Approved** (scoped amendment of E4; E4 as approved on 2026-11-23 is kept as the historical decision) | 1. The VTVL hop keeps its approved fixed-step RK4 integration. 2. The 3-DoF orbital and powered-flight analysis programs (`vtvl_orbit`) may use adaptive DOP853 integration with explicitly documented relative tolerance, absolute tolerance and event-location settings. 3. Future 6-DoF simulation keeps fixed-step RK4 under E4 unless a separate engineering decision approves a change. Integration error is distinguished from physical-model accuracy wherever results are stated |
| P22-01 | **Approved** | The demonstration driver is a Python module (`vtvl.demo`) calling the existing programs and functions |
| P22-02 | **Approved** | The hop component flies `guided_landing.toml` with the flight software in its own process (SIL) |
| P22-03 | **Approved, amended** | Orbit propagation over 10 orbital periods, 60 s output sampling, requested rtol 1e-12. Amendments: the integration method (DOP853) and the absolute tolerance documented explicitly; numerical convergence validation added; the relevant conservation errors reported; solver tolerance not treated as proof of physical accuracy |
| P22-04 | **Approved conditionally** | The recovery numerical tolerance stays UNRESOLVED until identical deterministic cases are measured on Windows and Linux; the actual differences are recorded and the final tolerance justified from them; categorical outcome classifications must agree exactly; classification checks are never weakened for numerical variation |
| P22-05 | **Approved** | SIL equality in the hop component |
| P22-06 | **Approved** | Exit codes 0 / 1 / 2; SKIPPED alone does not fail |
| P22-07 | **Approved** | The recovery cases are re-flown from the live ascent separation state |

The specification (docs/specs/P22_DEMONSTRATION.md) is amended accordingly and awaits the owner's
approval of the amended text; no build before it.

| ID | Proposed |
| --- | --- |
| P22-06A | Found while amending the specification: P22-06 does not say what a component whose check is UNRESOLVED reports, or its exit code. Recommended: UNRESOLVED is not PASS, so exit code 1 |

**E4-A1 verification, as checked on 2026-11-27 (no code changed):**

| Item asked | Finding |
| --- | --- |
| The hop's integration method and baseline unchanged | No source, configuration or test of the hop was changed by this decision or by Phases 12 to 22; the hop's run (`guided_landing.toml`) on the Linux build lands within the touchdown limits, and its SIL run gives an identical touchdown block. Test evidence: ctest on the Linux GCC build, 2026-11-27: fast, full and V14_fsw_isolation, 3 of 3 passed (60 s); Windows ctest for the current commits is still due (tracker #1) |
| `vtvl_orbit` records its effective solver configuration | **Ascent: yes** (`effective_configuration`: rtol, atol, max steps per second, sample; plus step, rejected-step and evaluation counts). **Recovery: no**: the JSON does not echo rtol, atol or max steps per second (they come from the configuration file on the command line). **propagate: partly**: tolerances are arguments, not echoed; step counts are printed |
| Event detection and event-location accuracy tested | **Ascent: yes**, events located to 1e-10 s by the Illinois method; tests `Phase18Ascent.PhasesEndExactlyOnTheirEvents`, `Phase18cGround.ContactIsAnEventLocatedOnTheTerrain`. **Recovery: partly**: events (depletion, ground, reserve) located by bisection on re-integration to 1e-9 s; tested only indirectly (`Phase19Predictor.ShortDropMatchesTheFallTime` against sqrt(2h/g)); no dedicated location-accuracy test |
| Numerical convergence assessed | **Ascent: yes**, `Phase18cConvergence.Full_ResultsDoNotDependOnTheNumericalSettings` (rtol 1e-8 to 1e-12; sample interval). **Recovery: no** (closure report section 2; tracker #26). **Orbit propagation:** order and tolerance proportionality (ORB-V6); D3 adds a convergence check |
| C++/Python reference checks remain independent | Yes: the ascent's Python reference re-solves the kick independently (`test_python_finds_the_same_kick_angle_independently`); orbit propagation is compared with SciPy DOP853 step for step; the recovery is replayed by Python with its own dynamics from the C++ command record |
| Documentation distinguishes integration error from model accuracy | Part 1 section 5, Part 2 section 1, Part 3 section 5 and the Phase 22 specification state it; MATHEMATICAL_MODEL is unchanged |

The three recovery gaps (solver settings not recorded, no dedicated event-location test, no
convergence study) are **Proposed actions** (E4-A1-G1 to G3, tracker), not done: closing them
changes code and tests and needs the owner's approval.

## 2026-11-27 - F1-A1; E4-A1-G1 to G3 disposition; expansion documents: review fixes

**Decided by:** Mahesh Pedasingu (owner), through AskUserQuestion on 2026-11-27, after his review of
Parts 1 to 3. **Recorded by:** Claude (AI assistant).

| ID | Status | Decision |
| --- | --- | --- |
| F1-A1 | **Approved** (scoped amendment of F1; F1 as approved on 2026-11-23 is kept as the historical decision) | A per-use relative tolerance is permitted when it is documented in each run's output or configuration (today: 1e-10 ascent, 1e-9 recovery, 1e-12 in the verification tests); 1e-12 stays the coast default. Resolves the F1 deviation noted in Part 2 section 1 |
| E4-A1-G1 | **Approved: exit gate of Phase 22** | `vtvl_orbit recover` reports its effective solver settings (rtol, atol, maximum steps per second, event-location tolerance) in its JSON, with tests; output only, results identical before and after |
| E4-A1-G2 | **Formally deferred** to the 6-DoF recovery specification (Phase 25) | A dedicated test of recovery event-location accuracy. Reason: recovery is closed as infeasible; Phase 22 only reproduces the finding, whose cases miss their limits by wide margins, not at a numerical boundary. Stated as a limitation of the recovery results until then |
| E4-A1-G3 | **Formally deferred** to the 6-DoF recovery specification (Phase 25) | A recovery convergence study (also tracker #26). Same reason and same limitation statement |

This entry supersedes the words "Proposed actions" for G1 to G3 in the E4-A1 entry above.

**Document changes for the owner's review (no decision changed by them):**

| Where | Change |
| --- | --- |
| Part 1 section 5 | The first roadmap table labelled "Original plan (2026-11-23), superseded", kept as written; the remaining 6-DoF and flight-software work renumbered as **Phases 23 to 31** (23 executive and multi-vehicle, 24 6-DoF ascent and separation, 25 6-DoF booster recovery, 26 tower capture, 27 spacecraft insertion and navigation, 28 Earth–Moon transfer flown, 29 lunar operations, 30 return, entry and landing, 31 visualization), each mapped to its original plan number; targets indicative only. The E4-A1 paragraph states the G1 to G3 disposition. Phase 22's row updated |
| Part 1 sections 3.2, 4 | Caveat: the P3/P4 table assumes zero lunar payload and no cryogenic boil-off. "Not before 2027" points to Phases 23 to 31 |
| Part 2 sections 1, 1.1, 5 | The F1 deviation note replaced by F1-A1; note that 1.1's "Needed from" column uses the superseded numbering; section 5 status line records F1-A1 (F1 row kept) |
| Part 3 sections 2.4, 7 (H5) | "Phase 17" (a superseded-plan number; actual Phase 17 was vehicle sizing) replaced by "the tower-capture phase (Phase 26)". H5 is Proposed, so no approved text changed; the change is noted in section 7 |
| Part 3 section 6.4 | Status word "Independently validated" renamed "Independently cross-checked" (L3; not physical validation), matching Parts 1 to 3. MATHEMATICAL_MODEL.md and the recovery closure report keep the older name with the same meaning |
| Part 3 section 4 | BST-02 status now "Not met: logic met, outcome not safe", in the section 6.4 vocabulary |
| Part 3 section 8 | The Apollo references are for external validation comparisons (section 6.1), not L5 (now Convergence) |
| Part 3 section 5 | E4-A1 traceability row shows the G1 to G3 disposition |
| Parts 2 and 3 | Four quoted status notes rewrapped so that no line starts with Markdown emphasis or code after a word (they rendered as "invtvl_orbit", "section 3.Not", "arenot", "spacecraft:not") |
| docs/specs/P22_DEMONSTRATION.md | E4-A1-G1 added as an exit gate (section 1, D4 check (e), checklist); G2 and G3 deferred (section 10); "gravity level G1" spelled out where it could be confused with the gap G1 |

## 2026-11-27 - Expansion Parts 1 to 3 approved; Phase 22 specification approved; P22-06A

**Decided by:** Mahesh Pedasingu (owner), through AskUserQuestion on 2026-11-27. **Recorded by:**
Claude (AI assistant).

| ID | Status | Decision |
| --- | --- | --- |
| Expansion Parts 1 to 3 (tracker #16) | **Approved** | The three documents as revised on 2026-11-27 (Phases 12 to 21 status notes, the six review fixes and cleanups). This approves the documents as the current record; decisions inside them keep their own statuses (for example F6 to F9 and H3 to H5 stay Proposed) |
| Phase 22 specification (tracker #18) | **Approved, as amended** | docs/specs/P22_DEMONSTRATION.md: the four components (hop, ascent, orbit propagation, recovery finding), P22-01 to P22-07 as recorded above, E4-A1-G1 an exit gate, E4-A1-G2 and G3 deferred to Phase 25. The build may start |
| P22-06A | **Approved** | A component with an UNRESOLVED check reports UNRESOLVED, which is not PASS; the exit code is 1 |

Still open within Phase 22: the P22-04 numerical tolerance (UNRESOLVED until measured on Windows and
Linux, then a separate approval).

## 2026-11-27 - Phase 22 build: P22-08; findings of the first demonstration runs

**Decided by:** Mahesh Pedasingu (owner), through AskUserQuestion on 2026-11-27 (P22-08).
**Recorded by:** Claude (AI assistant).

| ID | Status | Decision |
| --- | --- | --- |
| P22-08 | **Approved** | `--full-studies` must re-run both 100-case dispersion campaigns, but `recovery_dispersions` and `recovery_trade` only target the site of `expansion_downrange.toml` (now the P21-01 burned site). They gain a `--site natural|burned` option (default `burned`, today's behaviour); no physics change. Both campaigns and grids are then re-run and checked against the closure report |

**Findings (no decision changed by them):**

| Finding | Handling |
| --- | --- |
| The closure report section 3.1 quoted "386.5 km from the zone" and "flown peak q 153 kPa" for the launch-site return: values of the first Phase 19 version (archive `sweeps/`, commit 5ba1819). The approved Phase 19c configuration (archive `sweeps3/`) gives 392.7 km and 157.7 kPa, and the current code reproduces them exactly | Correction note added to the closure report, original text kept; `config/demo/demo.toml` expects the corrected values and cites the note. Outcome and finding unchanged |
| The C++ prints the entry-burn prediction at the reserve (peak q, miss) only in its reason text; `predicted.peak_q` is a different quantity | The demonstration reads them from the text with a strict pattern and fails if the text changes, rather than guessing |
| Linux GCC and Clang give bit-identical D4 numbers and identical classes (first P22-04 measurement) | The P22-04 tolerance needs the Windows MSVC run before it can be proposed |
| Until P22-04 is approved, the demonstration exits 1 with D4 UNRESOLVED (P22-06A), even though the finding is reproduced | Expected; `test_full_end_to_end` asserts that state and changes when the tolerance is approved |

## 2026-11-27 - P22-04 approved: two-part number check, 1e-6 (measured Windows/Linux differences)

**Decided by:** Mahesh Pedasingu (owner), through AskUserQuestion on 2026-11-27. **Recorded by:**
Claude (AI assistant).

**Measurement (identical deterministic cases):** the Phase 22 demonstration on Linux GCC 13 Release
(reference), Linux Clang Release and Windows MSVC Release, from the live ascent state. Outcome
classes identical on all three. Clang: every number bit-identical to GCC. Windows against GCC:

| Case | Quantity | Linux GCC | Windows MSVC | Relative difference |
| --- | --- | --- | --- | --- |
| R1 | propellant_used_kg | 99255.13251516008 | 99255.13251515932 | 7.6e-15 |
| R1 | burn_duration_s | 46.83809036165212 | 46.83809036165215 | 6.1e-16 |
| R1 | burn_ideal_dv_mps | 1837.2990353803814 | 1837.2990353803782 | 1.7e-15 |
| R1 | predicted_impact_tower_km | 397.7 | 397.7 | 0.0e+00 |
| R1 | impact_zone_distance_km | 392.69090726082266 | 392.6909072608552 | 8.3e-14 |
| R1 | flown_peak_q_kpa | 157.7437433437253 | 157.74374334368437 | 2.6e-13 |
| R2 | site_pad_e_km | 874.232800288632 | 874.2328002886507 | 2.1e-14 |
| R2 | site_pad_n_km | 37.63069636610146 | 37.63069636611613 | 3.9e-13 |
| R2 | reserve_t | 19.686541154153993 | 19.686541116178763 | 1.9e-09 |
| R2 | predicted_peak_q_kpa | 114.685 | 114.685 | 0.0e+00 |
| R2 | predicted_miss_m | 904.0 | 904.0 | 0.0e+00 |
| R2 | flown_peak_q_kpa | 424.15221127130894 | 424.1522112709266 | 9.0e-13 |
| R3 | site_pad_e_km | 843.9031399515856 | 843.9031399516148 | 3.5e-14 |
| R3 | reserve_t | 21.282301825609903 | 21.282301820126857 | 2.6e-10 |
| R3 | predicted_peak_q_kpa | 136.227 | 136.227 | 0.0e+00 |
| R3 | predicted_miss_m | 524.0 | 524.0 | 0.0e+00 |
| R3 | flown_peak_q_kpa | 281.1043552474306 | 281.1043552474403 | 3.5e-14 |

Largest: 1.9e-9 (R2 reserve, 0.04 g of 19.7 t); six values identical.

**Root cause found while measuring:** the closure report prints rounded figures (for example "99.3 t"
against 99,255 kg, 4.5e-4), so a tolerance justified from cross-platform differences cannot be
applied to them; one check was serving two purposes.

| ID | Status | Decision |
| --- | --- | --- |
| P22-04 | **Approved** (was conditional) | Check (c) has two parts: (i) each number agrees with the closure report to the digits it prints; (ii) each agrees with its full-precision reference (the Linux GCC values above, stored in `config/demo/demo.toml`) within **1e-6 relative**, 500 times the measured 1.9e-9, a margin for other compilers and library versions. Outcome classes stay exact. A number without a reference, or no approved tolerance, makes (c) UNRESOLVED |

With it, the demonstration passes on Linux GCC and Clang (all components PASS, exit 0); Windows to be
re-run with the change.

## 2026-11-27 - Phase 22 step 3: --full-studies built (P22-08 implemented)

**Recorded by:** Claude (AI assistant). No decision; implementation of P22-08 and the spec's
`--full-studies` mode.

- `recovery_dispersions` and `recovery_trade` take `--site natural|burned` (default `burned`, the
  former behaviour; every existing caller unchanged). `nominal_site` records the option in its output.
- `python -m vtvl.demo ... --full-studies [--jobs N]` adds component D4S: from the live D2 separation
  state, the eight P20 sensitivity cases (natural site), both 100-case dispersion campaigns and both
  P21 trade grids, run by the existing scripts and functions; checked against the closure report
  (counts exactly; the printed peak-q ranges by the P22-04 two-part check, references from the
  archive). A study reaching the gate FAILS as a changed finding.
- Evidence: the check logic applied to the archived outputs (archive `drs/`, `disp100/`, `disp_b/`,
  `trade2/`, `trade_b/`) gives PASS on all seven checks; a live two-case natural-site run gives the
  R2 site exactly and matches the archive's first two cases to about 1e-9; 7 new tests; 4 mutation
  checks caught; fast suite 260 passed.
- Run time: about 50 s per flight on a 2-core machine (several hundred flights: hours); the full
  run is part of final validation (tracker #21), once per platform.

## 2026-11-28 - Phase 22 accepted

**Decided by:** Mahesh Pedasingu (owner), through AskUserQuestion on 2026-11-28. **Recorded by:**
Claude (AI assistant).

| ID | Status | Decision |
| --- | --- | --- |
| Phase 22 (tracker #18 to #21) | **Accepted** | The reproducible demonstration meets its approved specification on Windows (MSVC Release: ctest 288/288, pytest --full 322 passed, `vtvl.demo --archive --full-studies` PASS, exit 0) and Linux (GCC 13 and Clang 18 Release: ctest 3/3 each, pytest --full 320 passed and 2 skipped for missing Three.js files, demonstration PASS, exit 0). The finding reproduced on both: INFEASIBLE FOR THE CURRENT VEHICLE CONFIGURATION AND ENTRY-BURN-ONLY GUIDANCE |
| P22-A1 | **Accepted deviation** | On Linux, `--full-studies` was run as five stages with the same scripts and check function, not as the single command (about four hours on two cores, beyond what the environment keeps alive); all seven study checks PASS, matching Windows within 1.9e-12 and the archive. This is the accepted form of the checklist item "`--full-studies` run once on each platform" for Linux |

Report: `docs/reports/P22_FINAL_VALIDATION.md`. Still open (owner's decisions, none part of
Phase 22): tracker #4, #5, #10, #11, #14, #28 to #32.

## 2026-11-28 - Two-stage Earth-Moon preview (part of tracker #27 started)

**Decided by:** Mahesh Pedasingu (owner), through AskUserQuestion on 2026-11-28 ("Quick 3D preview
now"). **Recorded by:** Claude (AI assistant).

| ID | Status | Decision |
| --- | --- | --- |
| V27-P1 | **Approved** | A browser preview of the expansion trajectories, ahead of the Phase 31 viewer: `python -m vtvl.preview_earth_moon --build-dir DIR --out FILE.html` writes one self-contained page (no network, no libraries) from trajectories computed when it runs: the C++ ascent (positions from the Python reference re-flight of its steering), the C++ R1 recovery flight (positions from the Python replay of its command record), C++ J2 propagation of one orbit, and the C++ Phase 13 free-return design (`freereturn 2027 1 10 0 0 0`, gravity G2, its own parking orbit: a separate analysis, labelled). Labelled PREVIEW: 3-DoF point masses, no attitudes, no Earth rotation or texture. Not the Phase 31 viewer, which still needs its own specification; no visualization physics (the page interpolates samples only: linear, or cubic Hermite where the C++ gives velocities) |

Checked in a headless browser (no page errors): liftoff 0 km and 409 m/s; staging T+157 s at
73 km, 3,183 m/s; insertion 7,783 m/s; perilune 249 km against the design's 250 km (the last km is
the linear interpolation of the Moon's samples); entry 120.0 km at 11,017 m/s.

**V27-P1 update (2026-11-28, owner's request for full separation detail):** the preview now draws
the vehicles close up with their computed attitude axis: the stack's steering law (vertical rise,
kick, gravity turn along the air-relative velocity), the booster's commanded thrust direction from
its C++ command record (0.1 s segments: flip, boostback burn, coast) and the spacecraft's
linear-tangent law; throttle, Mach, dynamic pressure, acceleration and mass from the C++ ascent
log; every event at its computed time (kick, gravity turn, max-Q 38.5 kPa at T+63.8 s, MECO and
separation T+157.25 s, spacecraft ignition 3.00 s later at 3.07 m clearance, boostback start and
propellant depletion, impact, SECO); the Earth drawn with the ellipsoid radius under the camera
and turning at its rate. **Illustrative only, labelled on the page:** vehicle shapes and lengths
(the model defines only the 9 m diameter), flames, the separation puff, sky colour and lighting.
Headless-browser check: no page errors; Moon-relative perilune speed 2,463 m/s against the C++
2,464.6 m/s (Hermite derivative).

**V27-P1 update 2 (2026-11-28, owner's request "it should be in 3d, make the 2nd stage also"):**
the preview page is now true 3D, rendered with WebGL 2 written in the page (no libraries, no network).
The Earth (WGS 84 ellipsoid) and the Moon are ray-traced per pixel; the two vehicles are original
3D models built in code: VTVL-B1 booster (nine engines, grid fins, tower-catch hardpoints) and
VTVL-S1 spacecraft (windward heat shield, flaps, two sea-level and four vacuum engines), oriented
by the computed attitude axis. The owner's uploaded third-party model was **not used** (real-vehicle
likeness, no licence; E3). Data contract unchanged: `preview_earth_moon.py` was not modified.
**Illustrative only, labelled on the page:** shapes and lengths (only the 9 m diameter is a model
value), the launch pad, flames, the separation puff, sky and lighting; roll is not modelled (3-DoF),
so the heat shield is drawn facing the Earth; at the pad the stack is drawn with its engines on the
computed point and that draw offset fades out over the first 15 s. Headless check (Chromium,
SwiftShader WebGL 2) at pad, ascent, MECO, separation, ignition, flip, boostback, orbit and the lunar
flyby: no page errors; HUD values unchanged from the previous version.

## 2026-11-28 — Booster recovery: new direction

**RA-D1 (Approved by the owner, 2026-11-28):** pursue a feasible booster recovery in two phases:
Phase A, re-size the vehicle and move the staging point with the ascent re-flown (the levers the
P19–P21 closure report lists as not studied, section 7); then Phase B, 6-DoF grid-fin steering
(closure report section 9; roadmap Phase 25). The closure finding stays as recorded for the current
vehicle. Phase A specification: `docs/specs/RA_RESIZE_RESTAGE.md`, **Proposed**; no implementation
before its approval.

**RA-01 to RA-10 (Approved as written by the owner, 2026-11-28):** the Phase A specification
`docs/specs/RA_RESIZE_RESTAGE.md`. No liftoff-mass cap until the owner has seen the trade map (RA-06).

**Phase RA run 1 (2026-11-28):** results in `docs/reports/RA_RESIZE_RESTAGE.md`. 1 of 63 candidates
reaches the downrange approach gate (R2200_S500: 2,200 m/s reserve, staging 500 m/s earlier, liftoff
x1.15, spacecraft margin 748 kg); none returns to the launch site; 49 fail the ascent because the
sizing keeps the S-04 loss allowance fixed. **RA-I1 (Proposed):** re-size each candidate with its own
flown losses, iterated to convergence, and re-run the undecided region. No candidate chosen.

**RA-I1 (Approved by the owner, 2026-11-28)**, applied as: loss allowance = flown losses + 111.6 m/s
(the baseline's own pad), never below S-04's 1,600 m/s, iterated to 1 m/s. **Phase RA run 2
(2026-11-28):** 0 of 63 candidates feasible (45 recovery-infeasible, 18 cannot be sized); no ascent
failures. Near misses downrange only; the launch-site return is infeasible everywhere; the run-1
success R2200_S500 does not survive re-sizing with RA-I1 (still a valid vehicle under AV-1 to AV-3).
Finding: within the entry-burn-only 3-DoF guidance, re-sizing alone does not give a robust recovery.
Outputs archive VTVL_RA_outputs_run2.zip, SHA-256 73e5263bfd1bdb365a00977766612c7ef9dbb9b652cd4136c7db00aa5dee56f3. Report: docs/reports/RA_RESIZE_RESTAGE.md.

**RA-C1 (Approved by the owner, 2026-11-28):** Phase A is closed with its finding: within the
entry-burn-only 3-DoF guidance, re-sizing and re-staging give no robust booster recovery (run 2:
0 of 63; one fragile downrange success in run 1). No candidate is chosen and no baseline changes.
Phase B specification: `docs/specs/RB_6DOF_BOOSTER_RECOVERY.md`, **Proposed**; no implementation
before its approval.

## 2026-11-28 — E3 amended for the preview's visuals only (E3-A1)

**E3-A1 (Approved by the owner, 2026-11-28; scoped amendment of E3, which stays in force for every
vehicle value):** the browser preview may draw an optional, credited visual stand-in model of a real
vehicle. Applied to the owner-supplied "Spacex Starship Ship 24 & Booster 7 V4" by clarence365
(Sketchfab), CC BY 4.0. Conditions: (1) visual only, nothing computed depends on it; every number on
the page remains the hypothetical VTVL vehicle; (2) the page states on screen and in "About" that the
numbers are not Starship's or SpaceX's and that the page is not affiliated with or endorsed by SpaceX
or the author; (3) CC BY attribution on screen (title, author, licence link, source, "modified");
(4) the "Logo" and "Serial_Number" materials are removed; (5) the .glb is not stored in the
repository: `python -m vtvl.preview_earth_moon ... --glb FILE` converts it when the page is built
(`python/vtvl/preview_model.py`: scaled to the 9 m diameter, simplified by vertex clustering at
0.2 m, no textures). Without `--glb` the page draws the original models (V27-P1 update 2).

**RB-01 to RB-12 (Approved as written by the owner, 2026-11-28):** the Phase B specification
`docs/specs/RB_6DOF_BOOSTER_RECOVERY.md`, including the roadmap amendment in RB-01 (the booster-alone
6-DoF study may run before roadmap Phases 23 and 24). Work starts with increment RB-a.

**RB-a complete on Linux (2026-11-28):** the 6-DoF rigid-body booster model, ideal and free modes,
`--replay6` on `vtvl_orbit recover`, the Python reference and the placeholder file
`config/recovery/booster_6dof.toml` (all values UNRESOLVED). RB-08(a) to (d) pass: the ideal mode
reproduces the 3-DoF flights (1.9e-8 m on the synthetic descent; 1.24 mm on the mission return at
dt 0.05 s, fourth-order convergence ratio 15.3). Report: `docs/reports/RB_a_RIGID_BODY.md`.
Windows build not yet run. RB-b waits for the owner's check-in (RB-12).

**RB-b complete on Linux (2026-11-28):** grid fins, engine gimbal, RCS and a 50 Hz attitude
controller (placeholders in `config/recovery/booster_6dof.toml`), `--replay6-mode controlled`, and the
Python reference. The synthetic descent is tracked within 0.21 deg; on the mission return the 10 deg/s
flip of S-08 outruns the placeholder RCS (lag up to 38 deg; 12 deg with 4x the torque). Report:
`docs/reports/RB_b_CONTROL.md`. Open for the owner before RB-c: the RCS size against the S-08 flip rate.

**RB-D1 (Approved by the owner, 2026-11-28):** keep the 10 deg/s turn rate of S-08 and raise the RCS
torque placeholder from 2e6 to 8e6 N m per axis (still UNRESOLVED), where the mission flip lags the
command by at most 12.1 deg (RB-b report, section 2). Applied in `config/recovery/booster_6dof.toml`
and the C++ and Python defaults.

**RB-c-1 (Approved by the owner, 2026-11-28): the glide guidance is a predictor-corrector.** Every
guidance update the impact point is predicted with the current angle-of-attack command (point mass with
the RB-03 normal force as lift), and the angle and its direction are corrected by a Newton step to null
the predicted miss at the recovery site, capped at 10 deg (UNRESOLVED) and at 90 % of the angle the
fins can trim. Design choices made with it, labelled in the RB-c report: the entry burn ends on the
P19-02 objectives (predicted peak q and heating within the limits; the glide, not the burn, removes
the miss); the landing ignition comes from the approved 3-DoF planner run from the 6-DoF state; the
landing burn is the approved P19-05 ZEM/ZEV law evaluated on the 6-DoF state.

**RB-c part 1 (2026-11-28):** the guided 6-DoF return with the RB-c-1 glide is built and runs closed loop
(`--guided6`). Design detail added (labelled in the report): when the approved planner finds no landing
during the entry burn, the protected reserve is the S-05 sizing landing reserve (400 m/s at sea-level Isp).
Results for the baseline and the three Phase A near misses, both sites, glide on and off: **no case
feasible**; the glide moves the impact by 0.1 to 0.4 km, capped by the placeholder fins' trim angle
(4.0 to 4.8 deg); every entry burn reaches the landing reserve before the predicted peak q is within
60 kPa. Closest: R2200_S500 downrange (peak q 61.2 kPa; ground 140 m from the site before the gate time).
Report: `docs/reports/RB_c_GUIDED_PART1.md`. Remaining RB-c items: the P21 grid, placeholder sensitivities,
dispersions (only for a feasible case).

**RB-c part 2 (2026-11-29):** the P21 grid (4 q limits x 3 entry fractions) for the baseline and the three Phase A
near misses at the downrange site and for the two near misses that reach the descent at the launch site, and seven
one-at-a-time placeholder sensitivities on the three closest cases: **105 guided 6-DoF runs, none feasible.** Two
blockers measured: the entry q under H2 (closest 61.2 kPa) and the landing-engine arrangement (10 % fraction: the
burn runs out of altitude; 20 to 30 %: the 40 % minimum throttle gives a thrust-to-weight near 2.4 at the dry mass, so
no ignition reaches the gate). The glide works (0.1 to 0.4 km; up to 10 deg with larger fins) but is not the limit.
The entry fraction has no effect because the 4 g limit caps the burn. Report: docs/reports/RB_c_GUIDED_PART2.md;
outputs VTVL_RBc2_outputs.zip, SHA-256 281a3b21754a49472239fd091b90ff431474aa2703bdad8fe6a685746bda3df7. Phase B is complete pending the owner's acceptance; the
remaining levers (RB-11) are listed for the owner.

## 2026-11-29 — Owner request: dual-stage tower catch and full reusability

**Request (owner, 2026-11-29, recorded verbatim in substance):** both stages return and are caught by the same
launch tower with two independently controlled arms; the booster after separation, boostback, reorientation,
landing burns, controlled vertical descent and alignment with the capture zone; the spacecraft after orbit, the
Earth–Moon mission, lunar departure, return, entry, controlled descent, alignment and vertical approach; one tower
with defined capture geometry per vehicle, vehicle-specific approaches, relative position, velocity and attitude
sensing, capture timing and contact detection, mechanical constraints, success and failed-capture scenarios; two
separate recovery events; the tower prepared for the spacecraft after the booster catch; the vehicles not assumed
identical. Final objective: launch both stages, catch the booster, fly the lunar mission, return and catch the
spacecraft on the same tower.

**Response:** specification `docs/specs/DC_DUAL_CATCH.md`, **Proposed**, with decisions DC-D1 to DC-D5 and three
fundamental issues raised before any design (directive section 10): the booster recovery is infeasible today
(RB-c part 2); the spacecraft as sized has about 290 m/s left in orbit against about 3,160 m/s for the
trans-lunar injection; the lunar-return entry at about 11 km/s needs a spacecraft entry model. Phase B is not yet
marked accepted (the owner answered with this request instead).

**DC-D2, DC-D3, DC-D4, DC-D5 (Approved by the owner, 2026-11-29):** build the tower and capture mechanics first
(DC-1) and test them with prescribed approach states; roadmap 26 is amended accordingly, while the end-to-end
booster catch (DC-3) keeps its dependency on a feasible return. Spacecraft capture by the tower becomes the target
recovery (Part 3 section 2.5 promoted; landing on legs kept as the fallback). The spacecraft gets its lunar-mission
propellant by refuelling in orbit (tanker flights). DC-D1 needs no new decision (E3, E3-A1). Each step DC-1 to DC-7
needs its own approved specification. H3 to H5 (Part 3) must be approved before DC-1 is built.

**DC1-01 to DC1-13 (Approved as written by the owner, 2026-11-29):** the DC-1 tower and capture specification
`docs/specs/DC1_TOWER_CAPTURE.md`. With it **H3, H4 and H5 are approved as amended** (two independently controlled
arms; vehicle-specific capture interfaces; CAP-1 to CAP-8 per vehicle with separate placeholder limits). Part 3
section 2 carries a dated note. DC-1 is built in increments with a check-in after each.

**DC-1 increment 1 complete on Linux (2026-11-29):** the tower, two independent arms (actuator, shock absorber,
load cell each), hardpoint and structural contact with friction, the placeholder files for the tower and both capture
interfaces, `vtvl_tower`, and an independent Python reference. Every DC1-12 check passes (static hang to 1e-9,
lossless energy at RK4 order, friction laws within 5 %, independent arms, strike, C++ against Python to 1e-7 m).
Report: `docs/reports/DC1_INC1_TOWER_MECHANICS.md`. Windows build not yet run. Increment 2 waits for the owner.

**Preview update (2026-11-29):** (1) the catch tower at the S-08 site with its two arms and the approach-gate
marker, and a "Pad & tower" camera (illustrative shapes; values from `config/recovery/expansion_recovery.toml`);
(2) the launch-scene camera now measures yaw and pitch about the local vertical, so the horizon is level near the
ground (the other scenes are unchanged); (3) optional owner-supplied Earth and Moon surface pictures
(`--earth-glb`, `--moon-glb`, `python/vtvl/preview_planets.py`: resampled from the models' cube-cross textures to
equirectangular maps, tested on a synthetic sphere). **The three models the owner supplied on 2026-11-29 (Earth,
Moon, a catch-tower model) carry no source or licence: they are used only in local builds and are not in the
published page until their source and licence are recorded.** The tower model is Draco-compressed and cannot be
decoded here; an uncompressed export was requested, and its use as a visual stand-in needs the owner's decision
on extending E3-A1 to the tower.

**DC1-D1 (Approved by the owner, 2026-11-29, via the question "catch engines": "Min throttle 30% (Recommended)"):**
for the tower catch only, the booster's landing-subset minimum throttle is 0.30 (UNRESOLVED placeholder;
`config/tower/capture_booster.toml`). Reason: at the S-08 minimum 0.40 the minimum thrust is 1.08 x the catch weight
(150,031.77 kg), so the booster cannot hover at the gate. At 0.30 it is 0.81 x. The catch thrust is the landing subset,
0.10 (P19-13) x the liftoff-rated 39,659,531.56 N. S-08's 0.40 stays in force everywhere else. DC-2 trades the
landing engines properly. The spacecraft gets its own placeholder catch engines (1.4 MN, minimum 0.35).

**DC-1 increment 2 complete on Linux (2026-11-29):** relative sensing, vehicle-specific approach guidance and arm
timing (DC1-05 to DC1-08), `vtvl_tower capture`, and 2 C++ and 17 Python tests. Both vehicles reach contact from their
nominal gate states with the arms at the gap before the pins arrive. Report: `docs/reports/DC1_INC2_CAPTURE_GUIDANCE.md`.
Findings are recorded there and not hidden: 3 of 40 booster seeds abort at the 0.1 m pre-catch clearance; corners of
the S-08 gate give booster strikes; a ranging bias gives a strike before the abort; the caught vehicle swings about
its pin axis. The new guidance, engine, arm and gate values are UNRESOLVED placeholders. Windows build not yet run.

**DC1-D2 (Proposed, 2026-11-29; NOT applied):** booster pre-catch clearance 0.2 m, with corridor 0.10 m and abort limit
0.18 m (now 0.1 / 0.05 / 0.09 m). With 40 seeds this gives 40 of 40 contact instead of 37 (report section 4). It waits for
the owner.

**DC-1 increment 2 on Windows (2026-11-29):** MSVC Release, 300 of 300 C++ tests and 327 Python tests pass (owner's log).

**DC1-D2 (Approved by the owner, 2026-11-29, via the question "DC1-D2": "0.2 m gap (Recommended)"):** booster pre-catch
clearance 0.2 m (was 0.1 m), corridor 0.10 m (was 0.05 m), abort limit 0.18 m (was 0.09 m), all UNRESOLVED placeholders in
`config/tower/capture_booster.toml`. The spacecraft keeps 0.1 / 0.05 / 0.09 m. Result: 40 of 40 booster seeds reach contact.
The bias test now uses a bias 0.05 m beyond each vehicle's clearance. Report updated.

**DC1-D3 (Approved by the owner, 2026-11-29, via the question "Swing fix": "Thrusters damp it (Recommended)"):**
after engine cut-off, the vehicle's thrusters damp its swing about the pin axis: torque -c x the measured transverse
rate, limited. Booster c = 7.0e7 N·m·s, limit 0.5 MN·m (its catch control torque is 8 MN·m). UNRESOLVED placeholders.
Reason: two pins make a hinge, and only pin friction damps it, so the booster failed CAP-7 and CAP-8. The tower-side
clamp alternative was not chosen.

**DC1-D3 amended (Approved by the owner, 2026-11-29, via the question "DC1-D3 fix": "Amend DC1-D3 (Recommended)"):**
booster c = 1.0e8 N·m·s (limit unchanged, 0.5 MN·m). The spacecraft gets its own damping: c = 1.5e7 N·m·s, limit
0.2 MN·m. Reason: a 40-seed check found 2 booster failures of CAP-7 at 7e7, and 33 spacecraft failures of CAP-8
without damping. The earlier statement that the spacecraft passed every check had rested on one seed only, and was
corrected to the owner. With the amendment both vehicles are captured in 40 of 40 seeds.

**DC-1 increment 3 complete on Linux (2026-11-29):** CAP-1 to CAP-8 per vehicle with the four DC1-09 outcomes
(`[criteria]` in each capture file: booster CAP-1 to CAP-4 as Part 3's placeholders, the spacecraft's tighter;
CAP-7 and CAP-8 made measurable by new placeholders). The tower state machine and reset (DC1-10,
`config/tower/sequence.toml`; lowering, release and carriage return are a kinematic timeline). Every DC1-11
scenario. The preview's "Tower catch" scene (DC1-13). An independent Python recomputation of the criteria from the
trace. Nominal sequence: booster captured, tower ready again at 191.7 s, spacecraft captured. A spacecraft early, a
failed first catch, or a reset that cannot finish: refused. Report: `docs/reports/DC1_INC3_CRITERIA_SEQUENCE.md`.
Windows build not yet run.

**Earth and Moon models: provenance stated by the owner (2026-11-29).** The owner states that the Earth model
(`Earth_1_12756.glb`) is from NASA, and that the Moon (`moon.glb`) and catch-tower (`mechazilla_t1.glb`) models are from
GitHub, all free to use (shared with him by a friend). On this statement the Earth and Moon pictures (`--earth-glb`,
`--moon-glb`) are no longer limited to local builds. The page credits "Earth surface: NASA 3D model" and "Moon surface:
open-source model (GitHub)". The exact source pages and licence texts have not been seen: this is recorded as the
owner's statement, not as a verified licence. The tower model is not used: E3-A1 covers the vehicles only, and the file is
Draco-compressed, which cannot be decoded here.

**E3-A1 extended to the catch tower (Approved by the owner, 2026-11-29, via the question "Tower model": "Yes, use it
(Recommended)"):** the owner's Mechazilla tower model (`mechazilla_t1.glb`, from GitHub as stated by the owner) may
replace the drawn tower in the preview as a credited visual stand-in. It is only a picture: the arms, the hardpoints and
every number stay the simulation's. Waiting on an export without Draco compression (the supplied file requires
KHR_draco_mesh_compression, which cannot be decoded here).

**DC-1 increment 3 on Windows (2026-11-29):** MSVC Release, 301 of 301 C++ tests and 350 Python tests pass (owner's
log). DC-1 is complete on both platforms.

**Housekeeping (2026-11-29):** (1) `preview_planets.py`: numpy's divide warnings from degenerate triangles are silenced
inside the barycentric lookup; those values were already rejected by the inside test, so no result changes (the 12
test warnings). (2) CI's Windows job now also passes `VTVL_FSW_EXE` and `VTVL_TOWER_EXE`: its build folder is not one the
tests search, so the tower tests would have failed there (as with `VTVL_ORBIT_EXE` in Phase 18). (3) The CI text in
`ci.yml` and the README no longer claims a result either way ("not yet run" in one, "green" in the other); the Actions
page is the record. (4) README: a short status section for the work since v0.10.

**Preview: re-entry scene (2026-11-29, the owner's request "add the reentry also").** A "Re-entry" tab shows the
Phase 16 guided entry (`vtvl_orbit guided`) flown at the free return's entry speed and flight-path angle (11,017 m/s,
-6.50 deg) toward a target 2,500 km away (the ENT-V2 campaign range), from the program's own equatorial entry point at
120 km. Computed: path, speed, deceleration, bank angle and the nose heat-flux indicator (peak 3.30 MW/m² at 72 s;
peak 8.9 g; end of entry guidance at 25 km, 0.93 km from the target). Illustrative and labelled so: the plasma's
look (its brightness follows the computed heat flux), and the belly-first attitude (60 deg to the flow, rolled by the
computed bank; the model is a 3-DoF point mass at constant L/D). The flip, landing burn and tower catch after 25 km are
DC-6 and are not shown. To feed the scene, the guided entry's `--log` gains columns: inertial position and velocity
and the heat flux at each step (the logged peak equals the reported peak, tested). The existing columns are unchanged.

**Preview mission-control redesign (2026-11-29; the owner's brief; answers "Redesign the preview (Recommended)" and "Show
'not available' (Recommended)").** The Earth–Moon preview keeps its WebGL engine and gains:
- a seven-stage mission bar with honest status dots (simulated / fails here / separate start);
- a broadcast strip of gauges, an event arc and a clock;
- telemetry tagged SIM, DERIVED or N/A;
- a playback console (step, restart, 0.1× to 10×, clickable markers) and an event log;
- eased camera transitions and presets, and a highlight on the followed vehicle;
- phone and tablet layouts, a clean view, keyboard help, and loading and error screens.

It remains a presentation layer only. No physics, simulation output or data interface changed.

Two display errors were found and fixed. The panel showed T+0 values (1.40 g, engine burning) before liftoff, which is
not simulated; those rows are now N/A. The 409 m/s inertial speed on the pad is correct (ωR cos φ). It is now shown with
the ground-relative speed and explained, and the value is unchanged. Report: `docs/reports/PREVIEW_REDESIGN.md`.

**Phase B accepted; DC-2 specification approved; DC-2 first (2026-11-29; answers "Accept Phase B (Recommended)",
"Approve as written (Recommended)", "DC-2 first (Recommended)").** (1) Phase B (RB-a to RB-c) is accepted as reported:
no booster return reaches the approach gate under H2, for the two measured blockers of `RB_c_GUIDED_PART2.md`.
(2) `docs/specs/DC2_LANDING_ENGINE_TRADE.md` is approved as written, DC2-01 to DC2-07, including the new placeholder of
nine identical booster engines (UNRESOLVED; landing on N engines = fraction N/9). (3) DC-2 is done before the other
DC increments. Nothing else changes: H2, the gate box and every approved limit stand.

**DC-2 result: the landing-engine trade (2026-11-29; run as approved, no new decision).**
- None of the 72 arrangements reaches the approach gate (N = 1, 2, 3 of nine engines × minimum throttle 0.40, 0.30,
  0.20; four designs; both sites). The reference reproduces RB-c part 2 exactly.
- Under DC2-06, no new placeholder is proposed and DC1-D1 is unchanged.
- Six of the eight design-and-site pairs do not respond to the landing engines.
- On R2200_S500 run 1 downrange, two or three engines bring the entry inside H2 (59.90 kPa), but then no landing
  ignition reaches the gate. One engine ignites the landing, but the entry is 0.93 kPa over H2 and the gate is
  missed by hundreds of metres.
- The remaining levers (RB-c §5) are the owner's.
- Code change: `rb_guided_study.run_case` gains an optional `throttle_min` override; nothing else changes.
- Report: `docs/reports/DC2_LANDING_ENGINE_TRADE.md`.

**DC-4 specification approved; payload 0 t (2026-11-29; answers "Other DC increments (Recommended)", "Approve as
drafted (Recommended)", "0 t (Recommended)").**
- After DC-2, the owner chose to continue with the other DC increments. DC-3 stays blocked, because it needs a
  feasible booster return.
- `docs/specs/DC4_ORBITAL_REFUELLING.md` is approved as drafted, DC4-01 to DC4-08, with its UNRESOLVED placeholders:
  - payload tank 10 % of loaded mass;
  - docking at ≤ 0.10 m/s, ≤ 0.20 m and ≤ 2°;
  - transfer at 50 kg/s with 1 % loss;
  - boil-off 0.1 %/day;
  - tankers every 7 days;
  - a 50 m/s mid-course allowance.
- The lunar free return carries no payload. The first estimate is about 67 t to transfer, one tanker.
- Two fundamental issues are recorded in the spec:
  - the Phase 13 TLI assumed a parking orbit in the Moon's plane, not the 28.5° insertion orbit, so DC4-02
    redesigns it from the real orbit;
  - a tanker's main tanks are full at liftoff, so it delivers from a payload tank.
- P13-01 is unchanged; the new TLI design is a separate mode.

**DC-4a result: the lunar budget; no tanker needed for the approved mission (2026-11-29; no new decision, the
owner is asked how to continue).**
- The TLI from the real 28.5°, 200 km orbit costs no plane change: its node is set by the launch time. The best
  design over 30 days is 3,155.285 m/s, on 2027-01-12 at 12:00 UTC (node 353.98°, lead 171°), inside the ENT-01
  corridor. The Phase 13 Moon-plane design is 3,157.689 m/s, and the new mode reproduces it.
- Flown without a payload on the same engines, the spacecraft reaches orbit with 98.4 t beyond its reserve. It
  needs 79.5 t, leaving 18.9 t, so it needs 0 tankers.
- This corrects `DC_DUAL_CATCH.md` issue 2 ("about 770 m/s with no payload"), with a dated correction note.
- Code:
  - `freereturn` gains the given parking-orbit geometry; `vtvl_orbit freereturn` gains `--park-orbit`;
  - `python/vtvl/dc4_budget.py` is new;
  - tests: C++ `test_dc4_freereturn_park.cpp` and Python `test_dc4_budget.py`.
- Report: `docs/reports/DC4A_LUNAR_BUDGET.md`.

**DC-4 closed with no tanker; DC-5 next (2026-11-29; answer "Close DC-4, go to DC-5 (Recommended)").**
- The approved mission (no payload) needs no propellant transfer (DC-4a), so DC-4 closes at DC-4a.
- DC-4b (rendezvous) and DC-4c (transfer and the campaign) stay specified and approved but unbuilt, for a future
  mission with a payload.
- DC-D4 (refuelling in orbit) stands as the method for such a mission.
- DC-5 (the lunar free return flown by this spacecraft from its own insertion orbit) is next. It needs its own
  approved specification.

**Free-return convergence flag at the noise floor; DC-4a test changed, solver unchanged (2026-11-29; answer "Fix
the test only (Recommended)").**
- On Windows MSVC, `DC4ParkOrbit.MoonPlaneOrbitReproducesPhase13` failed on `converged`. Measured on Linux, the
  Phase 13 Newton tolerance (1e-7° on the entry angle) is at the trajectory's numerical noise floor:
  - changes of 1e-13° to the orbit flip the flag;
  - the injection agrees to 3e-8 m/s, and the entry angle stays within 2e-7° of the target.
- The solver, its tolerance and the integrator settings are unchanged.
- The test reports the flag instead of requiring it. It still checks the targets as the Phase 13 test does
  (perilune within 1 m, entry angle within 1e-6°) and requires Phase 13's parking state and dv.
- The DC-4a search still counts only strictly converged designs.
- This applies equally to the existing Phase 13 design. It is recorded here and not changed.

**Correction to the DC-4a result (2026-11-30).** The DC-4a entry said the budget leaves "18.9 t". That is the
excess at departure. Flown with it on board, 7.9 t remains after TLI and the 50 m/s mid-course allowance. The dv
margin of 477 m/s, and the conclusion of no tanker, are unchanged. A dated correction is in
`docs/reports/DC4A_LUNAR_BUDGET.md`.

**DC-5 specification approved: an analysis flight (2026-11-30; answers "DC-5 spec (Recommended)", "Analysis
flight (Recommended)", "Approve as drafted (Recommended)").**
- `docs/specs/DC5_LUNAR_MISSION_FLOWN.md` is approved as drafted, DC5-01 to DC5-09.
- Scope: DC-5 is a 3-DoF analysis flight in `vtvl_orbit` on true states, in G3 gravity, from insertion to the
  120 km entry interface, with a stated navigation-error model. It is not flight software. Roadmap Phases 27 to 29
  (which need Phases 23 and 24) are unchanged.
- UNRESOLVED placeholders approved:
  - TLI errors: 0.1 % and 0.1° (1-sigma);
  - navigation knowledge: 1 km and 0.1 m/s (1-sigma per axis);
  - corrections at TLI + 24 h, perilune + 12 h and entry - 12 h, skipped below 0.1 m/s;
  - 200 dispersed runs; perilune ≥ 50 km;
  - TLI on revolutions 1 to 16 after insertion.
- The TLI is redesigned in G3, because Phase 14 showed that G2 designs miss when flown in G3.

**DC-5a result: launch, coast and the TLI from the real orbit in G3 (2026-11-30; run as approved, no new decision).**
- On 2027-01-11, every revolution from 1 to 16 after insertion has a launch time that sets the node, converged to
  within 1e-6°, and a G3 TLI designed from the propagated state, inside the corridor.
- The lowest is revolution 16: liftoff at 21:56:09.385 UTC, TLI on 2027-01-12 at 22:06:32.519 UTC after a 24.06 h
  coast, 3,151.286 m/s at lead 171°. Perilune 250 km, unbound; entry -6.500° at 11,016 m/s.
- The dv falls by about 0.07 m/s per revolution, so the best is at the edge of the approved one-day range.
  Extending it is the owner's decision.
- Code:
  - C++: `propagate` gains the G3 model; `freereturn` gains `--tli-state` and `Spec::state_given`;
  - Python: `dc5a_timing.py` is new;
  - tests: C++ `DC5GivenState` (in `test_dc4_freereturn_park.cpp`) and Python `test_dc5a_timing.py`.
- Report: `docs/reports/DC5A_LAUNCH_COAST_TLI.md`.

**DC-5b result: the finite TLI burn and the error-free flight to the entry interface (2026-11-30; run as
approved, no new decision).**
- The DC-5a TLI flown as a burn: 80.67 s, 7.8 s at full thrust then 4 g held, retargeted to the same targets.
- dv 3,152.485 m/s, a finite-burn loss of 1.20 m/s. Mass 155.53 t → 65.99 t.
- Perilune 250 km, unbound. Entry on 2027-01-18 at 16:05:35 UTC, at -6.5000° and 11,016.08 m/s, inside the
  corridor.
- 7.96 t remains above the reserve after the full 50 m/s allowance.
- An independent SciPy re-flight (mass as a state, cutoff as an event, G3) agrees: cutoff within 1.2 µm, entry
  angle within 5e-7°.
- A throttle defect at a cutoff on a phase boundary was found by this check, fixed and tested.
- Code:
  - C++: `src/orbit/tliburn.{hpp,cpp}` and `vtvl_orbit tliburn` are new;
  - Python: `dc5b_burn.py` is new;
  - tests: `test_dc5_tliburn.cpp` and `test_dc5b_burn.py`.
- Report: `docs/reports/DC5B_FINITE_TLI_BURN.md`.

**DC-5c result: the dispersed campaign (2026-11-30; run as approved; the owner is asked about the correction
schedule and the allowance).**
- 186 of 200 dispersed runs pass every DC5-06 criterion. The 14 failures are all on the 50 m/s correction
  allowance: total mean 23.5, 99th percentile 70.2, max 78.8 m/s.
- Every run enters inside its corridor (angle error 99th percentile 0.21°), has an unbound perilune at 203 to
  295 km, and keeps at least 10.9 t of propellant at entry, against the 3.3 t reserve. No criterion was relaxed.
- The corrections target the requirements only, with the minimum norm. The design's "perilune in the Moon's
  plane" is not targeted, a method choice stated in the report.
- Two solver defects found by the first campaign attempt were fixed before the reported campaign:
  - a trajectory through the Moon was accepted as a flyby;
  - there was no fallback when the uncorrected trajectory could not be evaluated. An aim-point start was added,
    and the smaller converged dv is kept.
- SENSITIVITY (not the result): with MCC-1 at cutoff + 6 h, all 200 pass (max 46.4 m/s).
- Hand-over: the dispersed entry points lie up to 2,141 km from the error-free one, and the entry times within
  about ±35 min.
- Code:
  - C++: `src/orbit/mcc.{hpp,cpp}`, `vtvl_orbit mcc` and `evaluate`, and `tliburn --fly`;
  - Python: `dc5c_campaign.py`; `dc5b_burn.py` outputs the TLI state;
  - tests: `test_dc5_mcc.cpp` and `test_dc5c_campaign.py`.
- Report: `docs/reports/DC5C_DISPERSED_CAMPAIGN.md`.

**DC5-04-A1: MCC-1 at the TLI cutoff + 6 h; DC-5 complete (2026-11-30; answer "MCC-1 at +6 h (Recommended)").**
- With MCC-1 at + 24 h, 186 of 200 dispersed runs passed; the 14 failures were all over the 50 m/s allowance. The
  same draws with MCC-1 at + 6 h all passed.
- The owner adopted + 6 h. The errors, MCC-2 and MCC-3, the skip threshold, the allowance and every criterion
  are unchanged.
- The official campaign was re-run with the new default and reproduced the sensitivity run exactly: 200 of 200
  pass; total corrections mean 16.7, 99th percentile 38.4, max 46.4 m/s; propellant at entry at least 11.2 t.
- DC-5 (5a to 5c) is complete. Next in the programme: DC-6, the spacecraft's entry, descent, flip and tower catch.

**DC-6 specification approved; the tower's longitude swept (2026-11-30; answers "Approve as drafted
(Recommended)", "Sweep all longitudes").**
- `docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md` is approved as drafted, DC6-01 to DC6-09.
- DC6-02: option B, the results as a function of the pad and tower longitude, 0° to 360° in 15° steps.
- Fundamental issues recorded in the spec:
  - the DC-5 free return enters 17,269 km from the tower, while the Phase 16 guidance reaches only about 1,500 to
    5,000 km, so the return is site-targeted in DC-6a;
  - the tower's longitude is a placeholder that decides the answer;
  - the spacecraft's terminal descent is built at 3-DoF with a rate-limited flip.
- UNRESOLVED placeholders approved:
  - the tower 3,000 km downrange of the entry point;
  - a 1,500 m flip start at 20°/s;
  - C_D 1.0 broadside;
  - a 5 km guidance miss at 25 km.
- A dated correction is added to the DC-5a report: its pad-longitude sentence holds for the outbound flight only.

**DC-6a result: the site-targeted return (2026-11-30; run as approved; the owner is asked about the correction
strategy). Campaign scope: answer "200 runs at 3 longitudes (Recommended)".**
- Error-free: all 24 tower longitudes are reachable. Launch on 27 January 2027 (node b), injection 3,167.8 to
  3,169.3 m/s as a finite burn, the tower exactly 3,000 km down the entry track, perilune 129 to 273 km.
- Dispersed, under DC6-03 (every correction aimed at the site): 170, 175 and 170 of 200 at 0°, 330° and 225°.
  The failures are over the allowance (max 250 m/s) and 2 to 3 low perilunes, two through the Moon.
- Sensitivities at 0°:
  - site aiming from MCC-2 only: 68;
  - no site aiming: 200 by the DC-5 criteria, but only 77 within the guidance's measured 300 km sideways reach;
  - cross-track only with the perilune kept: 185, the best.
- The guidance's reach at 11 km/s was measured: 1,500 to 5,000 km downrange, about 300 km sideways.
- Code:
  - C++: `freereturn` gains the site stage with continuation; `tliburn --site`; `mcc --site` and
    `--site-cross-only` (three-condition step); `guided --cross`;
  - Python: `dc6a_sweep.py` and `dc6a_campaign.py`; DC-5a's `launch_for` gains node and reference date
    (defaults unchanged); DC-5c's `one_run` gains the site options (defaults unchanged; its runs reproduce bit
    for bit);
  - tests: `test_dc6_site.cpp` and `test_dc6a.py`.
- Report: `docs/reports/DC6A_SITE_TARGETED_RETURN.md`.

**DC6-03-A1: the corrections keep the tower on the entry track (2026-11-30; answer "Adopt D (Recommended)").**
- The mid-course corrections keep the cross-track position, the entry angle and, before the perilune, the nominal
  site-targeted return's own perilune altitude. The along-track position is left to the entry guidance.
- The design's site targets, errors, schedule, allowance and criteria are unchanged.
- Official campaigns: 185, 184 and 187 of 200 at 0°, 330° and 225°. All failures are over the 50 m/s allowance
  (max 187 m/s), with at least 8.57 t of propellant at entry. No lunar impacts.
- Fixed before the official numbers: the corrections first held the perilune at the 250 km default instead of the
  nominal return's value (157 of 200 at 225°).
- The allowance itself stays open for the owner.
- The DC-6a report was rewritten whole after a shell error had cut its first sections.

**DC-6b result: entry guidance to the tower (2026-11-30; run as approved under DC6-04 and DC6-07).**
- New command `vtvl_orbit guided-state` (the Phase 16 guidance unchanged, from an ECI entry state at an epoch to a
  geodetic target) and driver `python/vtvl/dc6b_entry.py`.
- Error-free: all 24 tower longitudes reach 25 km within 1.58 km of the tower, at most 8.43 g and 3.33 MW/m².
- Dispersed (the DC-6a hand-overs): every run that passed DC-6a passes DC-6b; worst miss 3.13 km, 9.34 g,
  3.73 MW/m². End to end to 25 km: 185, 184 and 187 of 200 at 0°, 330° and 225°, unchanged; the 50 m/s allowance
  is still the only cause of failure.
- The truth model is the guidance's nominal vehicle and atmosphere; no aerodynamic or density dispersion is flown.
- The deceleration is checked against the 9.5 g the guidance enforces (stricter than the 10 g criterion).
- Tests: `python/tests/test_dc6b.py`. Report: `docs/reports/DC6B_ENTRY_GUIDANCE.md`.
- Windows MSVC runs recorded for DC-5c (`3c64eab`) and DC-6a (`8fa45bf`) in their reports.

**DC4-06-A1: the mid-course allowance is 200 m/s (2026-12-01; answer "Raise to 200 m/s anyway").**
- Replaces 50 m/s at 375 s (still UNRESOLVED). Everything else in DC4-06 is unchanged; the spec carries the amendment.
- The allowance is a pass or fail criterion only. Every correction is flown in full, so no flight changes.
- The owner was first asked on 2026-11-30 with an option that predicted 200 of 200 to 25 km. That prediction was
  wrong, so the answer was not applied. The question was asked again with the correct numbers: the raise gains one
  run, because the runs with large corrections end with the tower beyond the guidance's along-track reach.
- Re-computed:
  - DC-4a: 85.2 t needed before TLI (was 79.5 t); 98.4 t on board; margin 13.2 t; still no tanker;
  - DC-5b: 5.36 t above the reserve after the full allowance (was 7.96 t);
  - DC-5c: 200 of 200, unchanged;
  - DC-6a: 200 of 200 at 0°, 330° and 225° (was 185, 184 and 187);
  - DC-6b, end to end to 25 km: 186, 185 and 187 of 200 (was 185, 184 and 187). The failures are now misses
    of 2,700 to 10,800 km, with 3 or 4 per longitude also over the heat-flux limit.
- Code: the allowance constants in `dc4_budget.py`, `dc5b_burn.py` and `dc5c_campaign.py`; the failure text names the
  value. DC-5c's and DC-6a's drivers re-derive the verdict of a stored flight from the current criteria. Tests updated.
- Still open: aiming the corrections at the full site when the along-track error exceeds the guidance's reach.

**DC6-04-A1: entry guidance aimed uprange of the tower (2026-12-01; answer "Aim uprange of the tower (Recommended)").**
- The guidance aims at tower − the belly-first fall's drift, solved per entry (one flight aimed at the tower gives the
  drift). Aimed at the tower, the fall carried the spacecraft 4.9 to 9.5 km past it by the 1,500 m flip.
- Under it alone (bank 15°/s), DC-6c reached the gate in 6, 11 and 7 of 200 runs and 0 of 24 error-free entries:
  the guidance's miss (median 1.3 km) exceeds the landing burn's divert (about 500 to 750 m).
- The owner then chose "Run baseline, then study (Recommended)"; the study is recorded in the DC-6c report.

**DC6-04-A2: bank rate 45°/s and a calibrated aim (2026-12-02; answer "45°/s + calibrated aim (Recommended)").**
- The spacecraft's entry guidance banks at 45°/s (UNRESOLVED); Phase 16's code and its own 15°/s are unchanged.
- The aim also removes the guidance's steady miss, measured once per longitude on its error-free entry.
- Evidence (SENSITIVITY, 61 runs at 0°): 2, 34 and 40 reached the gate at 15, 30 and 45°/s with the calibrated aim.

**DC-6c result: terminal descent to the approach gate (2026-12-02).**
- New module `src/orbit/descent.{hpp,cpp}` (fall, flip, ZEM/ZEV burn), command `vtvl_orbit descent`, independent
  reference `python/vtvl/descent_ref.py`, driver `python/vtvl/dc6c_descent.py`; `guided-state` gained setting
  options (`--bank-rate` and others) that report `settings_changed`.
- End to end to the gate: 127, 93 and 133 of 200 at 0°, 330° and 225°; 21 of 24 error-free longitudes.
- The failures: the 14, 15 and 13 far-off entries, and runs whose flip point is too far from the tower for the
  burn's divert (all passed below 450 m; none above 900 m). The aim's own noise (median 386 m) now limits it.
- The time to go of the landing burn is chosen by a prediction search: a method choice, open to review.
- Mass at the gate 53.8 to 60.0 t; DC-1's capture configuration assumes 69.8 t: to be resolved in DC-6d.
- Tests: `tests/unit/test_dc6_descent.cpp`, `python/tests/test_dc6c.py`, additions to `test_dc6b.py`.
  Report: `docs/reports/DC6C_TERMINAL_DESCENT.md`. Spec: amendments DC6-04-A1 and A2.
- Windows MSVC run of DC4-06-A1 recorded: 28 of 28 passed, committed as `ceff78c`.

**DC6-06-A1: the catch at the arriving mass, at DC-1's gate, paying for its propellant (2026-12-02).**
- Answers: "Each run's arriving mass (Recommended)"; "Retarget DC-6c to DC-1's gate (Recommended)"; "Add propellant
  to the capture (Recommended)".
- The capture uses the run's gate mass, the inertias scaled with it; the landing burn ends at DC-1's gate (centre of
  mass 12 m east of the column, 180.8 m up; catch side east, UNRESOLVED); DC-1's capture gained a mass flow (off by
  default, identical results), flame-out before cut-off is a failure.

**DC-6d result: end to end, from the dispersed lunar return to a captured spacecraft (2026-12-02).**
- 5, 4 and 11 of 200 at 0°, 330° and 225°; 0 of 24 error-free.
- At DC-1's gate: 123, 92, 131 of 200 and 18 of 24. Of the 366 runs at the gate, 345 ran out of propellant during
  the capture (it needs 4.5 to 5.9 t; the gate is reached with a median 3.2 t); 20 of the other 21 were captured.
- The propellant budget does not close: an owner decision (refuelling, a shorter capture approach, a burn ending
  lower or moving, the reserve), recorded in the DC-6d report, section 2. Nothing is changed.
- Code: `src/tower/capture.{hpp,cpp}` (mass flow), `src/apps/vtvl_tower.cpp`, `src/orbit/descent.{hpp,cpp}` and
  `src/apps/vtvl_orbit.cpp` (`--gate`, the body axis at the end), `python/vtvl/dc6c_descent.py` (the DC-1 gate by
  default, a post-step), `python/vtvl/dc6d_catch.py`. Tests: `tests/unit/test_dc6_catch.cpp`,
  `python/tests/test_dc6d.py`. Report: `docs/reports/DC6D_CATCH_END_TO_END.md`.
- Windows MSVC run of DC-6c recorded: 18 of 18 passed, committed as `46f8802`.

**Propellant study after DC-6d (2026-12-02; answers "Study the propellant options (Recommended)" with refuelling to
follow, then "Test an upright, steady hand-over (Recommended)", then "go").** SENSITIVITIES only; nothing official
changed. On 61 runs at 0°: a moving or lower gate and a shorter final descent save 0.3 to 0.7 t; +6 t at entry
catches 21 of 61; an upright, steady end of the burn mostly misses the gate. The burn and the capture need about
12.9 t against about 11.9 t at entry. Next: refuelling (DC-4b, DC-4c), sized from the study (DC-6d report, section 3).
Windows MSVC run of DC-6d recorded (the `Setup` name clash, fixed in `51d701c`; 19 of 19 and 47 of 47).

**DC4-01-A1 and DC4-06-A2: refuelling for +20 t at the entry interface (2026-12-02; answers "Measure +12 and +20 t
first (Recommended)", then "Approve, scale β with mass (Recommended)").**
- Study (61 runs at 0°): +12 t caught 31, +20 t caught 46 (+6 t: 21; 0 t: 2).
- The spacecraft must reach the entry interface with 20 t more propellant (UNRESOLVED); N tankers computed for it
  (about +48 t before TLI). DC-4b and DC-4c as approved; then DC-6e flies the mission at the refuelled mass, with the
  entry's ballistic coefficient scaled with the entry mass.

**DC-4b placeholders and result (2026-12-02; answer "170 km, half-orbit steps (Recommended)").**
- Phasing at 170 km; the HCW transfer to the hold point (1 km behind) and the closing each half an orbit; one orbit
  at the hold point. UNRESOLVED.
- New module `src/orbit/rendezvous.{hpp,cpp}`, command `vtvl_orbit rendezvous`, driver
  `python/vtvl/dc4b_rendezvous.py`. Tests: `tests/unit/test_dc4_rendezvous.cpp`, `python/tests/test_dc4b.py`.
- Result: on each of 7 launch days after the spacecraft, the tanker docks inside DC4-04's criteria for 46 to 68 m/s
  (2.1 to 3.0 t of its 9.3 t margin). The two-impulse closing brakes at contact (0.3 m/s just before): an idealisation
  of DC4-04, open for the owner. Report: `docs/reports/DC4B_RENDEZVOUS.md`.

**DC-4c timeline, fill target and masses only (2026-12-02; answers "Launch the spacecraft earlier (Recommended)",
"Only what is needed (Recommended)", then, after the option text was corrected, "Match the +20 t study
(Recommended)", and "Masses only, CoM deferred (Recommended)").**
- DC4-06-A4: DC-6a's TLI date kept; the spacecraft launches earlier (DC-5a's launch-time search on earlier days).
- DC4-06-A3: filled only to DC-6's own arrival plus 20 t at the entry interface (the study's +20 t case), about 149 t
  before TLI. The first option text said "only what is needed" matched the study; it did not (DC4-06-A2 as approved
  measures from DC-4a's design, about 135 t). The error was stated and the question asked again.
- DC4-05-A1: the centre of mass is not computed (no tank or docking geometry); masses only.

**DC-4c result (2026-12-02).**
- N = 1. The spacecraft launches 2027-01-24 22:45:43 UTC (revolution 61), the tanker the next day; docking
  2027-01-27 20:43:34 (DC-4b's rendezvous, 67.1 m/s); a 16.1 min transfer delivers 47.74 t (0.48 t lost); TLI
  2027-01-28 16:32:51 (21 min after DC-6a's design, the return designed again) with 149.03 t of propellant.
  Boil-off: 0.42 t (spacecraft), 0.20 t (tanker). The tanker keeps 51.17 t. Error-free to the entry interface: 31.92 t,
  against 11.92 t unrefuelled (+20.00 t).
- Found: the rendezvous (J2) and the spacecraft's coast (G3) put the spacecraft 49 m apart at docking; reported, not
  corrected (relative navigation is not modelled).
- New module `src/orbit/refuel.{hpp,cpp}`, command `vtvl_orbit refuel`, driver `python/vtvl/dc4c_campaign.py`,
  independent reference `python/vtvl/refuel_ref.py`. Tests: `tests/unit/test_dc4_refuel.cpp`,
  `python/tests/test_dc4c.py`. Report: `docs/reports/DC4C_REFUELLING_CAMPAIGN.md`.
- Windows MSVC run of DC-4b recorded: 335 of 335 and 3 of 3 passed (`git status` clean after extracting: already committed).

**DC6-01-A1: DC-6e's entry ballistic coefficient and scope (2026-12-02; answers "65,702 kg, guidance knows
(Recommended)" and "All three, DC-4c per longitude (Recommended)").**
- β = 300 kg/m² × entry mass / 65,702 kg (DC-6's error-free 0° entry mass), for the vehicle and the guidance alike;
  DC-6b to DC-6d unchanged (300).
- DC-6e at 0°, 330° and 225°, each from its own DC-4c plan (new option `dc4c_campaign --lon`).

**DC-6e result (2026-12-02).**
- DC-4c per longitude: N = 1 at each; spacecraft launch 2027-01-24, transfer ending 19.6, 21.0 and 4.8 h before TLI;
  149.0 t before TLI; +20 t at entry (error-free).
- Captured end to end: 112, 124 and 133 of 200 at 0°, 330° and 225° (DC-6d: 5, 4, 11), and the error-free run at
  each. Returns 200 of 200; at DC-1's gate 189, 188, 188.
- The loss is now the capture (90 aborts before contact, 93 tower strikes, 13 other of 565 at the gate) and the
  entry's along-track reach (11 to 12 runs per longitude, as DC-6b). Fewer captures than the propellant study's +20 t
  case (30 against 46 on 0°'s runs 0 to 60): different returns, faster hand-overs at the gate; not the heavier β (33
  with 300 kg/m², SENSITIVITY). Reported, nothing tuned; the capture's hand-over is open for the owner.
- Code: `src/apps/vtvl_orbit.cpp` (`guided-state --beta`), `python/vtvl/dc6c_descent.py` (β by mass, off unless set),
  `python/vtvl/dc4c_campaign.py` (`--lon`), `python/vtvl/dc6e_campaign.py`. Test: `python/tests/test_dc6e.py`.
  Report: `docs/reports/DC6E_REFUELLED_END_TO_END.md`.
- Windows MSVC run of DC-4c recorded: 339 of 339 and 3 of 3 passed.

**DC6-06-A2: the final upright settle (2026-12-03; answers "Add a final upright segment (Recommended)", then "Adopt
S4, rerun DC-6e (Recommended)").**
- The study (0°, runs 0 to 60): the hand-over's tilt decides the capture (upright and at rest: 55 of 58; as flown: 30).
  Ending the burn slow, upright, or higher up did not help (26, 15, 32).
- Adopted: the burn aims 30 m above DC-1's gate; a settle segment to rest at the gate, thrust within 2° of vertical,
  ending within 0.5 m, 0.2/0.3 m/s and 1° (UNRESOLVED). Off by default in the C++ and the DC-6c/6d drivers; on in
  DC-6e.
- DC-6e rerun: captured end to end 181, 156, 152 of 200 at 0°, 330°, 225° (was 112, 124, 133); of the runs at the
  gate, all but 2 caught. New loss: 74 runs whose settle ends just outside its box (tilt up to 2.15°, 0.32 m/s).
- Windows MSVC run of DC-6e recorded: 339 of 339 and 10 of 10 passed; committed as 4acbad6.

**DC6-06-A3: the settle law's time-to-go floor (2026-12-03; answer "Adopt F1, rerun DC-6e (Recommended)").**
- Found: the settle misses ended at rest on the gate but tilted 1.1° to 2°; the ZEM/ZEV gains (6/tgo², 2/tgo) grew
  without bound in the last 0.1 s step. Adopted: the settle law's time to go is at least 1 s (UNRESOLVED).
- Not adopted (study, runs 0 to 60): the same floor on the landing burn, a 4° settle (flame-outs), a 1 m/s burn end
  speed, handing settle misses to the capture as they ended (38 of 74 caught).
- DC-6e rerun: captured end to end 182, 176, 172 of 200 at 0°, 330°, 225° (was 181, 156, 152); settle misses 3, 11, 12
  (was 8, 31, 35); 9 new capture failures at the gate (8 swing does not decay, 1 flame-out).
- Code: `Settle::tgo_floor_s`, `Plan::burn_tgo_floor_s` (off), `descent --settle-tgo-floor S --burn-tgo-floor S`, the
  drivers' `SETTLE_TGO_FLOOR_S` / `BURN_TGO_FLOOR_S` and `dc6d_catch --settle-tgo-floor --burn-tgo-floor`;
  `dc6e_campaign.SETTLE_TGO_FLOOR_S = 1.0`. Test: `DC6Descent.TimeToGoFloor...`; `test_dc6e.py` replays the settle with
  the floor.
- Windows MSVC run of DC6-06-A2 recorded: 340 of 340 and 12 of 12 passed.

**DC6-03-A2: DC-6e's first correction keeps DC-5c's target (2026-12-03; answers "Study the settle next, then adopt
both (Recommended)", "Turn upright at minimum thrust first (Recommended)", then "Adopt the correction fix only
(Recommended)").**
- Found: all 35 DC-6e entry misses arrived 2 to 4 h late (same runs at every tower, TLI over-burn +0.06 to +0.10 %);
  the first correction, aimed at the tower, took an expensive late branch (150 to 158 m/s).
- Adopted: the first correction keeps DC-5c's target; the later ones aim at the tower (DC6-03-A1).
- DC-6e rerun: captured 182, 173, 178 of 200 at 0°, 330°, 225° (was 182, 176, 172); no entry misses; settle misses
  14, 22, 19; capture failures 3, 4, 1; the largest set of corrections 79, 62, 82 m/s.
- Not adopted, recorded: the settle's limitation (the burn hands over tilted up to 50°; a 3-DoF thrust-direction
  limit cannot recover the sideways throw), and the sensitivities tried on it (burn floor, burn-end tilt limits,
  higher settle start, upright-first: 185 at 0° with more propellant and deep dips). For the 6-DoF Phase 30.
- Code: `dc6e_campaign.SITE_FROM`; `Settle::upright_first` with `--settle-upright-first` (off). Tests in
  `test_dc6e.py`.
- Windows MSVC run of DC6-06-A3 recorded: 341 of 341 and 12 of 12 passed.

**DC-3a: optimised landing guidance for the booster (2026-12-03; answers "Optimised landing guidance study
(Recommended)", then "Two stages, as proposed (Recommended)", "Six H2 cells + 2 diagnostics (Recommended)", "Accept
as UNRESOLVED placeholders (Recommended)").**
- Spec `docs/specs/DC3A_OPTIMISED_LANDING_GUIDANCE.md` approved: stage 1 plans the landing burn offline (Python,
  SciPy collocation) from the flown 6-DoF glide; stage 2 (6-DoF flight in C++) only if a burn exists, after a
  check-in. Placeholders (UNRESOLVED): thrust cone 30 deg, glide slope 5 deg, N = 40.
- Stage 1 result (`docs/reports/DC3A_LANDING_OPTIMISATION.md`): a burn to the gate exists for five of the six H2
  cells (N2 at 0.40, 0.30, 0.20; N3 at 0.30, 0.20): ignition 1.4 to 2 km above the gate, 11 to 12.5 s, 4.7 to 5.3 t
  left at the gate, every plan replayed inside the full box. None found for N3 at 0.40 (its minimum thrust reaches
  4 g after 7 t) nor for the two diagnostics outside H2 (solver only). Every plan bounds the 30 deg cone: at 15 deg
  N2 at 0.40 has none, N2 at 0.30 still has one.
- Not met, reported: the mesh criterion (0.5 %) for N2 at 0.40 (0.78 % at 2N, 1.25 % at 4N) and N3 at 0.30
  (0.98 %); 4N run on one cell only; trust-constr confirms feasibility but stops at its evaluation limit.
- DC3a-A1 (how stage 1 was carried out, including the new planning-box placeholder at half the S-08 box) PROPOSED.
- Found (fundamental, for DC-3): with two engines the minimum thrust is 2.1 times the weight at the gate, so DC-1's
  hovering capture does not apply as it stands (DC1-D1 to be reconciled, DC3a-09).
- Code: `python/vtvl/landing_opt.py` (new), `python/tests/test_landing_opt.py` (5 tests, 2 of them `full`). No
  existing code changed.

**DC3a-A1 and DC3a-A2: the DC-3a stage-1 check-in (2026-12-03; answers "2 engines, min 0.30 (Recommended)", "Approve
DC3a-A1 (Recommended)", "Accept, report the 2N value (Recommended)").**
- DC3a-A1 approved: stage 1 as carried out (planning box at half the S-08 box, UNRESOLVED; ignition at samples of the
  flown glide; turn rate as a constraint; minimum throttle and 4 g both hard; the 1-D reference; bounds for
  infeasibility).
- Mesh shortfall accepted: propellant reported at 2N, uncertain by about 1 %.
- DC3a-A2 approved: stage 2 flies two of nine engines at minimum throttle 0.30 (DC-2 cell N2_t0.30) as the booster's
  landing-engine placeholder (UNRESOLVED). DC1-D1 still to be reconciled before DC-3.

**DC3a-A3: stage 2 tracks the plan, no re-solve (2026-12-03; answer "Track the plan, no re-solve (Recommended)").**
- Fundamental issue: the C++ code has no optimiser and no solver library is available. Stage 2 flies the stage-1
  plan (Python, once) in the 6-DoF model: attitude and throttle follow the plan, with feedback on the deviation from
  the planned trajectory (gains to be proposed, UNRESOLVED). DC3a-02's in-flight re-solve is replaced; no C++ solver.

**DC-3a stage 2: the plan flown in 6-DoF (2026-12-03; answers "Both plans, margins as proposed (Recommended)", "wp
0.5, ζp 0.8 (Recommended)", "Approve S2-01, S2-04 to S2-07 (Recommended)").**
- Spec `docs/specs/DC3A_STAGE2_PLAN_TRACKING.md` approved and built.
- Code: `--landing-plan FILE`, `--landing-plan-gains WP ZETA` and `--landing-plan-ideal` on `vtvl_orbit recover
  --guided6`; `LandingPlan`, `track`, `fly_plan_ideal` in `booster6dof_guided`. The feed-forward is taken at the
  middle of each control period. `landing_opt.py --stage2`. Tests: `test_dc3a_tracking.cpp` (4),
  `test_dc3a_stage2.py` (2, one `full`).
- Corrected (my error): the DC-3a spec and stage-1 report said the 6-DoF model has a 0.2 s throttle lag; it has none.
- Result: no flight reaches the gate (N2_t0.30, three ignitions × two plans). Stage-1 plans miss by 75 to 423 m or
  run out of propellant. Margin plans exist only at the best ignition, and that flight loses control.
- Found (fundamental): the plan is a point mass with drag only. In 6-DoF its 30° thrust tilt at 200 to 300 m/s is
  an angle of attack of up to 41°, about 2 MN of normal force that the plan doesn't have. The linear,
  no-stall normal force is outside its range there (the glide is capped at 10°). Ways forward proposed in the
  report, section 4; nothing decided.

**DC-3a stage 2b, step 1: plan with the 6-DoF aerodynamics (2026-12-04; answers "Both: aero planner, then re-aim
glide (Recommended)", then "Change the limits" → "10° (proposed)", "2 kPa (proposed)"; step-2 preference "Aim the
entry burn").**
- Corrected (my error): the stage-2 report said the glide ends short because of its aim. It aims at the site, but
  its angle of attack sits on the fin-trim cap (4.11°) for the whole glide, so the 356 m miss is a limit of
  authority. "Re-aim the glide" is withdrawn; the owner chose to aim the entry burn instead.
- Spec `docs/specs/DC3A_STAGE2B_AERO_PLANNER.md` approved and built: `landing_opt.py --aero` (the RB-a axial and
  normal force with the body axis along the thrust, the angle of attack ≤ 10° while q ≥ 2 kPa, UNRESOLVED), the
  trim report, and a closest-miss diagnostic. Test: the planner force against `booster6dof.aero_load`.
- Result: no burn for N2_t0.30 (41 samples: 38 solver-only, 3 proven too low). The smallest reachable miss is
  about 185 m (ignition 1.8 km above the gate). Stage 2 was not flown again.
- Proposed next: `docs/specs/DC3A_STAGE2C_ENTRY_AIM.md` (aim the entry burn; PROPOSED).

**DC-3a stage 2c: aim the entry burn (2026-12-04; answers "Approve as proposed (Recommended)", then "Predict through
the burn's end (Recommended)").**
- Built: `--entry-aim [TAU CAP]` (off by default), `EntryAim`, `entry_aim_command`, and the through-burn predictor
  (S2c-A1). Unit test `DC3aEntryAim.NoMissNoTiltAndTheCapHolds`.
- Result: aiming makes it worse. The glide's miss is 3.8 km (first law) and 5.2 km (S2c-A1) against 356 m unaimed.
  The tilt sits on its 3° cap throughout; H2 holds (59.77 and 59.87 kPa).
- Found (fundamental): the unaimed miss is along the track (−356 m, 8 m across). The along-track impact is set by
  when the entry burn stops, which is checked every 0.1 s (about 4 m/s, likely hundreds of metres at the ground;
  inferred, not yet measured). Landing farther needs an earlier stop, which H2 (59.90 of 60 kPa) does not allow.
  Options in the report, section 4; nothing decided.

**DC3a-CLOSE: DC-3a closed (2026-12-04; answer "Close DC-3a, move on (Recommended)").**
- No feasible booster return for N2_t0.30 under the current placeholders. DC-3 and DC-7 remain BLOCKED.
- The stage 2/2b/2c options (`--landing-plan`, `--entry-aim`, `landing_opt.py --aero/--stage2`) stay in the code,
  off by default, with their tests.
- Open levers, not decided: a continuous entry cutoff with cross-track aim; more glide authority (fin
  placeholders). Next work: the other DC programme items (DC1-D1 reconciliation, CAP-8, the DC-4b/4c open items).

**DC1-D3-A2: the hang damper's rate filtered (2026-12-04; answers "CAP-8 swing failures (Recommended)", then "Low-pass
the damper's rate (Recommended)").**
- Found: all eight DC-6e capture failures broke only CAP-8. The hang damper used the raw sensed rate (0.05 °/s noise)
  and pushed the noise into the hanging ship, leaving a ~0.01 °/s floor. The quietest catches then failed the
  ratio test. With zero rate noise, the failures are captured.
- Change: `Approach::hang_filter_tau_s` (first-order low-pass of the damper's rate over the sensing samples; 0 = the
  raw rate, as before). Spacecraft 1.0 s (UNRESOLVED), booster 0 (unchanged). CLI `--set approach.hang_filter_tau`.
  CAP-8 unchanged.
- Result: DC-6e captures 542 of 544 gate states; end to end 539 of 600 (was 533). Two CAP-8 failures remain, with
  early swings below the rate sensor's 1σ. τ sweep (11 cases): 0/1/2/3/5 s → 3/9/9/6/3 captured. DC-1's
  spacecraft seeds and scenarios unchanged in outcome. All tests pass.

**DC-4b FA: the final approach to docking (2026-12-04; answers "DC-4b final approach (Recommended)", then "20 m, 0.05
m/s, 10 s pulses (Recommended)" and "Yes, adopt and recheck DC-4c (Recommended)").**
- Spec `docs/specs/DC4B_FINAL_APPROACH.md` approved, built and adopted. The closing stops at a standoff 20 m
  behind. A pulsed straight-line approach (a pulse every 10 s, each aiming at the next waypoint, Newton-corrected)
  then reaches contact at 0.05 m/s, unbraked. All three values UNRESOLVED; DC4-04 unchanged.
- Result: all 7 DC-4b days dock at 0.05 m/s, under 1 mm lateral, for +0.09 m/s, +3.8 to 4.0 kg and +400 s. DC-4c at
  0°/330°/225°: N = 1, the same launch day and 149.0 t fill, the hand-over to DC-6 identical. DC-6e not rerun
  (FA-05 c).
- Code: `rendezvous::Plan::{standoff, approach_speed, pulse_s}`, `vtvl_orbit rendezvous --final-approach`,
  `dc4b_rendezvous --final-approach`, `dc4c_campaign.FINAL_APPROACH`. Tests: 2 C++, 1 Python.

**DC-4b TR: the targeted raise (2026-12-04; answers "Targeted raise (Recommended)", "Approve and adopt
(Recommended)", then "Adopt the corrected Hohmann (Recommended)").**
- TR-01 as first approved (the raise burn corrected to arrive on the hold point at the Hohmann time) was built and
  gave mixed results: 0.36 to 0.56 t saved on four days, up to 2 t lost on three. Replaced by TR-A1.
- Found: the 3 to 24 km shortfall comes from J2 shrinking the Hohmann transfer. Aiming at the arrival radius did not
  help (tried, removed).
- TR-A1 adopted: the wait and the raise size are solved together so the apogee is on the hold point (arrival time
  free); circularise; the transfer to the hold point is kept as a clean-up (3 to 6 m/s).
- Result: DC-4b 44 to 52 m/s (was 46 to 68), 88 to 852 kg saved per day. DC-4c: rendezvous 2.32 t (was 3.01 t),
  N = 1, the same day, fill and hand-over; DC-6e not rerun.
- Code: `rendezvous::Plan::targeted_raise`, `vtvl_orbit rendezvous --targeted-raise`, `dc4b_rendezvous
  --targeted-raise`, `dc4c_campaign.TARGETED_RAISE`. Tests: 1 C++, 1 Python.

**DC-4b G3R: the rendezvous flown in G3 (2026-12-04; answers "J2/G3 docking difference (Recommended)", then "Approve
and adopt for DC-4c (Recommended)").**
- Spec `docs/specs/DC4B_G3_RENDEZVOUS.md` approved, built and adopted. Both craft are propagated in G3 (Earth J2,
  JPL Moon and Sun) when asked; J2 stays the default (DC4-04). The LVLH rotation and the circular speed take the
  time; the driver propagates the spacecraft in G3.
- Result: DC-4b's dv changes by −0.51 to +0.10 m/s, and every day docks. DC-4c: the rendezvous's spacecraft equals
  the G3 coast's to 2 mm (J2 was 36 to 109 m on the chosen days); N = 1, the same day, fill and hand-over; DC-6e not
  rerun. Docking momentum (about 0.025 m/s) is still not modelled.
- Code: `vtvl_orbit rendezvous --g3 MOON SUN --epoch TDB_S`, `dc4b_rendezvous --g3`, `dc4c_campaign.G3_RENDEZVOUS`.
  Tests: 2 Python (one `full`).

**DC-3 closed (2026-12-05; answers "Verified close-out (Recommended)", "Exact entry cutoff + sideways aim
(Recommended)", then "Close DC-3, go to close-out (Recommended)").**
- Day 1: the entry's stop test every 0.02 s (instead of 0.1 s) cuts the glide's miss from 356 to 152 m (peak q 59.98
  kPa, within H2). The landing burn planned with the 6-DoF aerodynamics gets no nearer than 141 m; no burn.
  The miss is along the track (6 m across), so sideways aim cannot help.
- DC-3 is closed as infeasible under the current placeholders (`docs/reports/DC3_BOOSTER_CLOSURE.md`). DC-7 runs
  with the booster stated as blocked.
- Not tried, recorded: the downrange site defined from the 6-DoF return (offered, not chosen); more glide
  authority; DC1-D1's reconciliation.
- Code: `landing_opt.STAGE2D` (case `N2_t0.30_cut`, `guidance_dt_s` 0.02 for that case only), `--stage2-case`. No
  approved default changed.

**DC-4 leftovers: docking momentum, separation, drag at 170 km (2026-12-05; answers "Separation after the transfer
(Recommended)", "Docking momentum (Recommended)", "Drag at 170 km", then "Approve as proposed (Recommended)" and
"Sensitivity only, as proposed (Recommended)", then "Push 0.20 m/s, keep checks (Recommended)").**
- Spec `docs/specs/DC4_REFUELLING_LEFTOVERS.md` approved. MOM-01 and SEP-01 adopted for DC-4c (SEP-03).
- SEP-01-A1: my spec's 0.10 m/s push could not meet its own 100 m-at-600 s check (57.4 m); the push is now 0.20 m/s,
  the checks unchanged. Both pass at every tower (114.8 m at 600 s; 9.6 to 44.7 km at TLI).
- DC-4c: the TLI state moves 4.8 to 22 km at the fixed epoch (mostly 0.4 to 2.9 s of timing; my expected "tens to
  hundreds of metres" was wrong). N = 1, same day, +20 t at entry; fill −1.7 to −3.0 kg.
- SEP-04 triggered: DC-6e rerun in full. 581 of 600 captured (was 539). A control run (same code, no separation)
  gives 539 exactly. The gain comes from the descent's aim calibration moving 180 to 400 m, which cuts the settle's
  2° tilt failures from 59 to 18: a sensitivity of the catch rate, recorded as open, not a margin.
- Drag (sensitivity, not adopted): the short-wait tanker days change by −1.0 to +2.6 m/s; the 5.9 to 7.7-day waits
  decay below 100 km and are infeasible. One ballistic coefficient for both craft (stated).
- Code: `GravityModel::drag_*`, `drag_acceleration`, `vtvl_orbit rendezvous --drag`, `dc4b_rendezvous --drag`,
  `dc4c_campaign.SEPARATION`, `momentum_and_separation`. Tests: 3 C++, 2 Python.

**DC-7: the whole mission, linked (2026-12-05; answers "No-error runs, 3 towers (Recommended)", "Fly to separation,
then mark BLOCKED (Recommended)", "Rebuild from DC-7's run (Recommended)", then "Approve as drafted (Recommended)").**
- Spec `docs/specs/DC7_WHOLE_MISSION.md` approved and built. It states three issues: the chain links separately
  verified models; DC-3's drawn booster attempt is a different design; there are no dispersions (DC-6e has them).
- Result: the spacecraft is caught at 0°, 330° and 225°. All 30 joins pass at each tower, and each run equals DC-6e's
  error-free row exactly. The booster's return is BLOCKED; the tower's booster catch is NOT ATTEMPTED.
- J5's tolerance was set after a measurement. Re-flying the return with sampled output differs by up to 4.6 m at
  entry, because the propagator restarts at sample times. So J5 checks the return's own one-call coasts, which match
  exactly; the drawn samples are labelled as such.
- The preview has a `--dc7` mode: every scene from DC-7's 0° run, with DC-3's attempt drawn as a labelled separate
  start, its clock shifted +25.1 s. The refuelling and the descent are shown as events and facts. Without `--dc7` the
  page is as before.
- Changes to existing code (behaviour unchanged unless used):
  - `guided-state --log` gains the inertial state and heat-flux columns, appended;
  - `dc4c_campaign.campaign()`;
  - `dc5c_campaign.one_run` records each correction's state and impulse;
  - `dc6d_catch.catch(csv=)`, `dc6c_descent.guided(log=)`, `preview_earth_moon.ascent_tracks(veh=)`.
- `preview_mission.py` (2026-12-02) was never wired in and does not run. It is superseded and left for the owner to
  decide.

**"Make it perfect" (2026-12-05): the order, then the catch-rate study; DC6-06-A4 and CAP-8-A1 (answers "Catch-rate
sensitivity", "Preview: draw everything (Recommended)", "Booster return: reopen DC-3", "Smaller open items", then
"Adopt and rerun (Recommended)" and "Add a floor: late ≤ 0.02 °/s passes (Recommended)").**
- The owner lifted the four-day limit. Order: the catch rate, the smaller items, DC-3, then the preview.
- **The cause of 539 against 581:** burns that ended near a hover (descending slower than 1.5 m/s: 53 of 53 failed;
  faster than 2.5 m/s: 0 of 871) left the ZEM/ZEV settle unable to end within 1° of upright. Its thrust always ends
  back at the 2° cap. The aim's calibration changed how many burns ended that way.
- **DC6-06-A4:** the burn and settle laws in the terminal-acceleration form, a = 12 ZEM/tgo² − 6 ZEV/tgo − g, which
  ends with the thrust vertical. Options `descent --burn-terminal-vertical --settle-terminal-vertical`, off by
  default; DC-6e and DC-7 set them.
  - The settle law alone was tested and not adopted: 600 at the gate, but 534 and 575 caught.
- **CAP-8-A1:** CAP-8 also passes a late swing at most `swing_floor_deg_s` = 0.02 °/s (both vehicles; 0 = off).
  - The 17 catches that still failed were the stillest: late swing 0.007 to 0.015 °/s, below half the sensor's 1σ.
  - DC-1's own study gives identical results with the floor at 0 and at 0.02 °/s.
- **Official:** DC-6e 600 of 600 (the control campaign, with the other calibration, also 600 of 600). DC-7 is
  captured at all three towers, 30 of 30 joins, with 17.1, 13.5 and 17.8 t left.
- **Tests:**
  - C++ `DC6Descent.TerminalVerticalLawsEndUprightAndAreOffByDefault`;
  - Python: the terminal laws' segments replayed by the independent reference, and the CAP-8 floor for both vehicles
    (the trace recomputation agrees);
  - the criteria test keeps the floor off when it trips CAP-8's ratio.
- Report `docs/reports/DC6_CATCH_RATE_STUDY.md`.

**DC-4: drag per craft, the coast in drag, SEP-05; SEP-01-A2 and the TLI design's retry (2026-12-05; answers "Approve
as drafted (Recommended)", "Keep the drawn tower", then "Push forward + fix the solver (Recommended)").**
- Spec `docs/specs/DC4_DRAG_AND_TLI_SEPARATION.md` approved and built.
  - DRAG-04: `rendezvous --drag-target-mass`.
  - DRAG-05: `propagate --drag`, `dc4c_campaign.DRAG`, `dc4_drag_sensitivity.py`.
  - SEP-05: `tliburn --fly-trace`, `dc4c_campaign.separation_during_tli`.
- **SEP-05 found the backward push unsafe:** the tanker drifted into the TLI burn's path, 0.46 km at 225° (limit
  1 km).
- **SEP-01-A2:** the tanker is pushed along +V-bar. Closest during the burn: 41.5, 44.7 and 9.5 km. Same day; the TLI
  state moves 9.6, 10.4 and 2.2 km.
- **The TLI design's retry:** the finite TLI design's site stage stalled from that state at 225°. It now retries the
  stage with a 1e-4, then a 1e-6 m/s difference step; a first attempt that converges is unchanged.
- **Rerun, official:** DC-4c (N = 1, 01-24, +20 t), DC-6e 600 of 600, and DC-7 captured at all three towers with
  17.6, 13.6 and 18.4 t left.
- **Drag (sensitivity, not adopted):** still docks (+0.74 m/s); the TLI is reached 111 to 164 s early and 4.0 to
  4.7 km lower; with the forward push the craft are 1.5 to 1.8 km apart at the TLI at 0° and 330°.
- **Tests:**
  - C++ `DC4Drag.TargetHasItsOwnBallisticCoefficient`;
  - Python: the per-craft SciPy replay, `propagate --drag` against SciPy, the burn trace, the solver's retry on the
    225° case, and the momentum and separation test updated for the forward push.
- The tower model stays the drawn one.

**DC-3: the glide predictor (G-A1, G-A2) adopted, the site bug fixed, and the margin plan reaches the gate
(2026-12-05/06; answers "Find and fix the predictor error (Recommended)", then "Make them defaults (Recommended)" and
"Find the margin plan (Recommended)").**
- **The glide missed by 152 m because of three modelling errors:**
  - the predictor counted twice the lift (the axial force along the tilted axis opposes it);
  - it ignored the grid-fin trim force (about a third of the normal force);
  - the PD controller flew about 70% of the commanded angle (no aerodynamic-moment term).
- **G-A1 and G-A2 are the guided 6-DoF defaults** (spec amendment RB-06-A1). The glide's miss goes from 152 m to
  0.13 m. `--glide6-original` reproduces RB-c exactly (151.97889071439502 m).
- **Bug fixed: `landing_opt` computed the site without the case's overrides.** For N2_t0.30_cut (entry stop test
  0.02 s), its site lay 160 m from the flown one. DC-3's day-1 screening of that case planned to that point.
- **The margin plan (S2-03 b), searched over the landing window.**
  - Seven first guesses at 20 nodes, refined to 40: `dc3_margin_study.py`.
  - Plans were found at 481.3 to 483.8 s. Flown in 6-DoF, **the one at 481.3 s reaches the gate**:
    - 0.47 m off and 2.5 m high;
    - 1.67 m/s sideways and 2.4 m/s down;
    - peak q 59.8 kPa, with 5.34 t left.
  - The flight's feasibility verdict is true. This is **the first DC-3 return to reach the S-08 approach gate**.
  - **It is not robust:** the five neighbouring margin plans miss (2.8 to 25 m off, 2.1 to 21 m/s sideways).
- **Not adopted:** `--fd-steps` is a test hook only. Damping relative to the command's turn rate (G-A3) was tried and
  was worse, so it is removed.
- **Still open:**
  - reaching the gate is not a catch, so the tower's capture of a booster that cannot hover (DC1-D1) is needed;
  - DC-7 and the preview still show DC-3's earlier attempt.
- **Tests:**
  - C++ `GlideCorrectionsAreTheGuidedDefaultsAndTheControllerDefaultIsUnchanged` and
    `AeroFeedForwardCancelsTheModelledMomentAndIsOffByDefault`;
  - Python: the site and the flights share the overrides, and `--glide-original` reaches every flight;
  - DC-2's record check flies `--glide6-original`.
- **Windows fixes:**
  - `propagate --times-file` (WinError 206 in SEP-05's 7,000-time check; the samples are bit-identical);
  - the TLI retry test forces a failing first step, so it does not depend on the compiler.
- Report `docs/reports/DC3_GLIDE_PREDICTOR_STUDY.md`.

**DC-3: the booster's tower capture, studied; the catch is infeasible by propellant (2026-12-06; answers "1 engine, min
throttle 0.25 (Recommended)", "Study a faster capture (Recommended)", "End the burn at the arms (Recommended)").**
- **Nothing adopted.** DC1-D1 is not reconciled. Report `docs/reports/DC3_CAPTURE_STUDY.md`.
- **The 0.25 minimum (my recommendation) fails DC-1's cut-off.** The engine waits for the arms to carry their share,
  and at 0.25 they never do. The study uses 0.22 (minimum thrust 0.79 of the weight).
- **DC-1 never counted the booster's propellant.** Counted (Isp 311 s), its own nominal capture uses 13.4 t.
- **From S-08's gate:** 5.34 t on arrival. The capture needs 18.7 t (DC-1's settings), or 14.1 t at best over 54
  approach variants.
- **Ending the burn at DC-1's alignment height** (case N2_t0.30_arms, 135.37 m): the margin plan at 484.3 s gets there
  in 6-DoF with 6.88 t. The capture needs 24.5 t, or 21.4 t at best: DC-1 holds the booster, 3.1 m off the axis,
  above the arms until it is aligned.
- **Every capture on the real propellant flames out before contact.**
- **Code:** `dc3_capture_study.py`, `dc3_margin_study --case`, the landing_opt case N2_t0.30_arms, `base_site`.

**DC-3 closed (2026-12-06; answer "Record it, go to the preview (Recommended)").** Under the current placeholders:
- **The booster return reaches the S-08 approach gate:** the margin plan at 481.3 s, with G-A1/G-A2.
- **The booster catch is infeasible by propellant:** 5.3 to 6.9 t on arrival, against 14 to 25 t for DC-1's capture.
- **Not pursued, recorded in the capture report:** a minimum-time booster capture (a DC-1 redesign, marginal) and a
  landing burn that ends aligned.
- **DC-7 and the preview** are to show the return reaching the gate, with the catch infeasible.

**DC-7 preview completed: spec approved (2026-12-06; answer "Approve as drafted (Recommended)").**
- Spec `docs/specs/DC7_PREVIEW_COMPLETE.md`, PV-01 to PV-07:
  - the booster's return that reaches the gate;
  - a refuelling scene;
  - the spacecraft's descent before the catch;
  - mass on the lunar scene;
  - `preview_mission.py` removed;
  - the joins R1, R2 and D1.

**DC-7 preview completed, built (2026-12-06).** Report `docs/reports/DC7_PREVIEW_COMPLETE.md`.
- **PV-01:** DC-3's return that reaches the gate. DC-7's booster record now reads "REACHES THE GATE (DC-3, a different
  design)", with its catch "INFEASIBLE (propellant)".
- **PV-02:** the refuelling scene.
  - R1: the tanker at contact 2.4 mm from DC-4c's state.
  - R2: the distance at the TLI equal to SEP-05's record to 0.04 mm.
- **PV-03:** the descent in the catch scene. D1: 0.87 mm from DC-7's gate state.
- **PV-04:** mass on the lunar scene.
- **PV-05:** `preview_mission.py` removed.
- **Checks:** a headless render check of every scene; `test_dc7` (full) passes with the new assertions.

**Final validation of the dual-catch programme (2026-12-06).** Report `docs/reports/DC_FINAL_VALIDATION.md`.
- **Linux:** C++ 356 of 356; Python `--full` 521 passed, 2 skipped (Three.js not vendored).
- **Windows:** ctest 357 of 357; Python fast 452; `test_dc7` full 5 of 5. The whole `--full` suite is not yet recorded
  on Windows.
- **Outcome:** the spacecraft is caught end to end (600 of 600; DC-7 at all three towers). The booster reaches the
  gate, but its catch is infeasible by propellant.

**Windows full validation recorded (2026-12-06):** Python `--full` 522 passed, 1 skipped (84.1 min), on the owner's
machine; committed as `3b55528`. The programme is validated on both platforms.

**Open-source readiness (2026-12-06; owner: "make a perfect read me ... where user can easly run this project").**
- **README rewritten for newcomers:** the live preview, quick start (Windows and Linux), things to run, tests,
  troubleshooting, the models' sources and licences. The former phase-by-phase status moved to `docs/STATUS.md`.
- **The preview's DC-3 inputs moved from the ignored `runs/` to the tracked `data/dc3/`** (4 small files), so a fresh
  clone can build the page. The defaults in `preview_dc7` point there. Verified: the preview test passes with `runs/`
  hidden.
- **`tools/make_preview.ps1`:** the 3D models are optional (a missing one is left out with a warning). `-Publish`
  copies the page to `preview/vtvl_preview.html`, the copy kept in the repository. The owner chose local only: "there
  is no live link, i think it should run localy". There is no GitHub Pages site.
- **`.gitignore`:** ignores the root `vtvl_preview.html` (generated) and keeps `data/dc3/*.csv`. The repository's
  copy, `preview/vtvl_preview.html`, is tracked.

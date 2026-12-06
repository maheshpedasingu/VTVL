# VTVL: status of every part, phase by phase

Moved from the README on 2026-12-06 (the README now covers getting started). The dual-catch programme's final result
is in `docs/reports/DC_FINAL_VALIDATION.md`; the booster rows below are updated there (the booster return now reaches
the approach gate, its catch is infeasible by propellant).

## Phase-by-phase status (v0.10, Phase 10 complete)

| Area | Status |
| --- | --- |
| Core math: vectors, matrices, quaternions, frames, RK4 | Verified (CI: GCC, Clang, sanitizers, MSVC) |
| 6-DOF rigid body: attitude, variable inertia (M-7), jet damping, gimbal geometry, aero moments | Implemented, unit-tested (V-04, V-09, spin-up, jet damping); validated against an independent Python reference, including a 3-D tumble. NASA check cases (R-01): not yet done |
| Gravity, variable mass, pad, events | Verified (CI) |
| Atmosphere (USSA-1976), pressure thrust, throttle lag and ignition delay, drag | Implemented, unit-tested (V-07, V-08, V-10); validated against the Python reference to 5e-6 m. Aerodynamic coefficients (C_A table, C_N_alpha, centre of pressure) are **placeholders** |
| Integer clock, determinism, scenario files, telemetry, headless runner | Implemented, tested (V-13 byte-identical runs) |
| Flight-computer boundary (packets only; isolation check V-14) | Implemented, tested |
| Sensors | Realistic IMU, barometer, altimeter, GNSS-like and propellant gauge (V-15 passed); flight software runs without truth access in `hop_realistic_sensors`. The ideal truth copy remains for verification runs, always flagged |
| Navigation filter: 19-state error-state EKF (incl. accelerometer axial coupling) with delayed-measurement handling and innovation gating | Implemented, unit-tested; consistency gate (NEES/NIS over 100 runs) passing, also with every IMU error on (ANEES 18.75 for 19 dof) |
| Gimbal actuator (lag, rate limit) and RCS roll thrusters (minimum impulse bit, gas supply); command validation with rate checks (V-16) | Implemented, unit-tested |
| Attitude control (quaternion-error PD, gimbal and RCS allocation with direction-preserving saturation) | Implemented, unit-tested; margins >= 21 dB and 43 deg at five flight conditions (CTL-02); closed-loop step matches an independent Python model. No pitch/yaw authority without thrust |
| Hop guidance: state machine with logged guards (GDN-01), vertical rise and pitch program, cutoff on an onboard apogee prediction | Implemented, unit-tested; GDN-02: true apogee within +0.13 to +0.34 % of target over 30 realistic runs, within 1 % with C_A and Isp errors in the true vehicle |
| Landing legs and ground contact (spring-damper legs, friction, bottoming, tip-over); touchdown report and verdict in every run; ground at z = 0 | Implemented, unit-tested; drop test matches an independent solution to 5 um |
| Landing guidance: landing-burn ignition from a predicted required deceleration, profile tracking with integral, return to the pad, slow terminal descent, cutoff on leg touchdown switches | Implemented, unit-tested; 30/30 realistic Monte Carlo landings within the touchdown limits (miss <= 1.2 m), and with +/-30 % drag and +/-10 % Isp errors |
| Wind: sheared mean wind, turbulence, gusts; cross-flow drag; engine kept lit in flight so the gimbal keeps authority | Implemented, unit-tested (accepted with conditions, P8-01 to P8-04); lands within limits in 6 m/s wind with turbulence and a gust (20/20, also with the cross-flow coefficient 0.5x to 2x), 9 m/s 20/20 at the placeholder coefficient only. **Software-tested, not physically validated:** the cross-flow coefficient is a placeholder; no engine thermal model |
| Collision geometry: feet, engine/nozzle and body; structure contact is a crash | Implemented, unit-tested (C4.1). Placeholder shapes |
| Trajectory optimisation and MPC (research, offline Python tools): fuel-optimal landing by convex optimisation, compared with the current guidance in closed loop | Research complete (docs/research); the current guidance is kept (proposed P8-12): the optimum is 39 % below it from apogee, mostly margin; an MPC gave no reliable saving (-2.8 % to +4 % depending on the platform's solver numerics) and was less robust to thrust loss |
| Fault injection (sensor dropout, bias, NaN; engine underperformance; gimbal stuck/slow; command delay; packet loss; spurious leg switch; corrupted estimate) and a flight-software fault monitor with responses | Implemented, unit-tested; every injected fault detected and classified (26 cases x 10 flights), no false alarm in 110 fault-free flights; the responses save 8 fault cases that are lost without them. Not tolerated: IMU loss, gimbal faults, 200 ms command delay (no redundancy) |
| Flight-computer messages (Phase 9a): fixed byte format with CRC, numbered packets and commands, link checks (lost, duplicate or out-of-order packets, command latency) | Implemented, unit-tested (FM-07); every exchange goes through the format, and five reference runs are byte-identical to before. |
| Software in the loop (Phase 9b): the flight software as its own program `vtvl_fsw`, fed through pipes; Hello, Reply and Failure messages; command deadline | Implemented, unit-tested (FM-04, FM-08, FM-12): runs are bit-for-bit identical to in-process. `vtvl_sim <scenario> --fsw-process <path to vtvl_fsw> --out <dir>` |
| Fault requirements complete (Phase 9c): engine cutoff when the leg switches never close; a landing verdict that requires the engine off; guidance limit reports; fault injection inside the flight software only by test command in test mode (compiled out with `-DVTVL_FLIGHT_BUILD=ON`); monitor checks against the command actually applied | Implemented, unit-tested (FM-01 to FM-12). The 27-case fault campaign gives identical results in-process and in SIL |
| Replay file for the viewer (Phase 10a): `replay.json` beside every single run's CSV files (schema `vtvl-replay` v1: geometry, events, touchdown, states, navigation estimate); per-leg compression in telemetry.csv | Implemented, unit-tested |
| Replay viewer (Phase 10b): Three.js page (vendored 0.187.0) served on 127.0.0.1 by `python -m vtvl.viewer <run folder>`: vehicle with gimbal, plume and compressing legs, navigation ghost, trace, HUD, events, playback and cameras | Implemented; calculations and server unit-tested; appearance and frame rate checked by hand (PHASE10B_WALKTHROUGH.md). |
| Live stream (Phase 10c): `python -m vtvl.live <scenario> [--speed S] [--out DIR]` shows the flight in the viewer while it is simulated (`vtvl_sim --stream`, Server-Sent Events, paced at S x real time) | Implemented, tested: the stream equals the replay file and changes no output file; viewer code run in Node in replay and live mode |
| CI (GitHub Actions) | Configured (`.github/workflows/ci.yml`: Linux GCC/Clang, sanitizers, Windows MSVC, full validation). Its current result is on the repository's Actions page; local Windows and Linux runs are recorded in `docs/DECISIONS.md` |

### Since v0.10 (expansion: a hypothetical two-stage Earth-Moon mission)

Each item has its report in `docs/reports/` (or `docs/MATHEMATICAL_MODEL.md`); every vehicle value is an UNRESOLVED
placeholder.

| Area | Status |
| --- | --- |
| Orbits, Earth-Moon transfer, free return, entry corridor and entry guidance (Phases 12 to 16) | Implemented and tested (3-DoF analysis) |
| Two-stage sizing and ascent to orbit (Phases 17, 18; RA re-size and re-stage) | Implemented and tested; the orbit is reached with margin |
| Booster return to the tower (Phases 19 to 21, 3-DoF; RB-a to RB-c, 6-DoF) | Implemented and tested; **no case reaches the approach gate** (entry dynamic pressure and the landing engines' minimum throttle): `RECOVERY_CLOSURE_P19_P21.md`, `RB_c_GUIDED_PART2.md` |
| Catch tower with two independent arms (DC-1): capture guidance, CAP-1 to CAP-8 for booster and spacecraft, the reset between the two catches, every failure scenario | Implemented and tested on Linux and Windows, **from prescribed approach states** (no flown return reaches the gate yet): `DC1_INC1_TOWER_MECHANICS.md` to `DC1_INC3_CRITERIA_SEQUENCE.md` |
| 3D preview (`python -m vtvl.preview_earth_moon`): launch, Moon flyby, tower catch | Positions, attitudes and events computed; shapes, flames, pad and smoke illustrative |

Software tests and physical-model validation are separate: every result here is from the model,
whose vehicle data are placeholders (`docs/MATHEMATICAL_MODEL.md` section 18). See `docs/DECISIONS.md` for every decision and `docs/MATHEMATICAL_MODEL.md` for
every equation and result.


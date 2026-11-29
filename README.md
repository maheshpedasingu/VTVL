# VTVL — Vertical Take-Off and Vertical Landing simulation

A scientifically grounded simulation of an autonomous reusable rocket, built progressively,
with every claim backed by a test. The vehicle is the **hypothetical** VTVL-H1 hop vehicle;
no parameter is taken from any real vehicle.

## Status (v0.10, Phase 10 complete)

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

## Build and test on Windows (PowerShell)

After unpacking updated files from a zip, always **reconfigure, then rebuild clean**:
`cmake --preset windows-msvc`, then `cmake --build --preset windows-msvc-release --clean-first`.
`Expand-Archive` keeps the zip's timestamps, which can make new files look older than the
last build: without the clean rebuild, old compiled code is silently reused, and without
the reconfigure, new source or test files are silently left out.

Requirements: Visual Studio Build Tools 2026 (C++ workload), CMake ≥ 3.25, Git, Python 3.12.

```powershell
cmake --preset windows-msvc
cmake --build --preset windows-msvc-release
ctest --preset windows-msvc-release
```

## Run a simulation

```powershell
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\hop_open_loop.toml --out runs\hop
python python\scripts\plot_run.py runs\hop          # writes runs\hop\run_overview.png
.\build\windows-msvc\Release\vtvl_bench.exe config\scenarios\hop_open_loop.toml 5

# Realistic sensors (no truth access): also writes measurements.csv
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\hop_realistic_sensors.toml --out runs\sensors
python python\scripts\plot_measurements.py runs\sensors   # writes measurements_overview.png
python python\scripts\plot_navigation.py runs\sensors     # estimate error vs filter 3-sigma

# Navigation consistency campaign (100 seeded runs): writes nees.csv and nis.csv
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\nav_consistency.toml --monte-carlo 100 --out runs\mc

# Closed-loop attitude control: a 2 deg pitch step, flown on the navigation estimate
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\attitude_step_realistic.toml --out runs\step
python python\scripts\plot_run.py runs\step
python python\scripts\control_margins.py --out runs\margins   # margin table, Bode and step plots

# Guided hop (Phase 6c): transitions and guards are listed in runs\guided\run.json
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_hop.toml --out runs\guided
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_hop.toml --monte-carlo 30 --out runs\guided_mc   # runs.csv: apogee per run

# Landing legs (Phase 7a): drop the vehicle onto its legs; see "touchdown" in run.json
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\drop_test.toml --out runs\drop

# Hop and land back on the pad (Phase 7b); runs.csv in the campaign has every touchdown
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing.toml --out runs\landing
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing.toml --monte-carlo 30 --out runs\landing_mc

# The same in wind (Phase 8a); telemetry has the wind at the vehicle (wind_x_m_s ...)
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing_wind.toml --out runs\wind

# A fault and the flight software's response (Phase 8c); see "fault" in run.json
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing_engine_fault.toml --out runs\fault
# Fuel-optimal landing from each run's apogee, against the current guidance (Phase 8d)
cd python; python -m vtvl.pdg_evaluation ..\runs\landing; cd ..
# Every fault case, monitor on and off (prints the results table)
cd python; python -m vtvl.fault_campaign ..\build\windows-msvc\Release\vtvl_sim.exe 10; cd ..
```

Each run writes `telemetry.csv` (50 Hz, full precision) and `run.json`. The JSON records the
commit, file hashes, seed, the truth-access flag and the model fidelity, so every result can
be traced and reproduced.

## Python analysis, reference models and tests

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r python\requirements.txt
cd python
python -m pytest                  # FAST (about 2 min): not full validation (finds build\windows-msvc\Release)
python -m pytest --full           # FULL VALIDATION: everything, as CI runs it (about 12 min on a laptop)
```

Fast and full runs, for both C++ and Python, are described in [docs/TESTING.md](docs/TESTING.md).
A fast run that passes is **not** full validation.

The Python tests call the C++ programs (`vtvl_sim`, `vtvl_fsw`, `vtvl_orbit`,
`vtvl_core_crosscheck`), so build first. A test that needs a program **fails** if it is missing,
or if it was not built from the current sources. That is judged by **content**, not by file
times (decision H-T4): after each link, CMake writes `<program>.sources` next to the program, with
the SHA-256 of every project source and header the program includes. The tests re-hash those
files and name any that changed. Unrelated files never count, and unzipped files with old times
cannot hide a change. Two switches allow it on purpose:

| Variable | Effect |
| --- | --- |
| `VTVL_ALLOW_MISSING_PROGRAMS=1` | skip, with the reason, instead of failing when a program is missing (Python-only work) |
| `VTVL_ALLOW_STALE_PROGRAMS=1` | run against a program not built from the current sources |
| `VTVL_SIM_EXE`, `VTVL_ORBIT_EXE`, `VTVL_CROSSCHECK_EXE` | use a program at this path instead of `build\...` |

## Layout

```
config/vehicles/       vehicle inputs (assumptions only)
config/scenarios/      runnable scenarios
docs/                  DECISIONS, MATHEMATICAL_MODEL, learning walkthroughs
src/core/              math library (header-only, no dependencies)
src/interfaces/        packets crossing the flight-computer boundary
src/world/             physics: gravity, engine, point-mass dynamics
src/sensors/           sensor models (Phase 2: ideal test-mode only)
src/fsw/               flight software: sees only interfaces/ and core/
src/sim/               executive, scenario loader, telemetry
src/apps/              vtvl_sim (runner), vtvl_core_crosscheck
benchmarks/            vtvl_bench
tests/                 C++ unit and verification tests, V-14 isolation check
python/                analysis, independent reference models, pytest suite
.github/workflows/     CI
```

## License

MIT, see `LICENSE` (decision P1-05, approved 2026-11-22). Dependencies keep their own licences
(GoogleTest: BSD-3-Clause, fetched at build time; NumPy, SciPy, Matplotlib: BSD-style).

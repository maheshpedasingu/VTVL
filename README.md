# VTVL — Vertical Take-Off and Vertical Landing simulation

A scientifically grounded simulation of an autonomous reusable rocket, built progressively,
with every claim backed by a test. The vehicle is the **hypothetical** VTVL-H1 hop vehicle;
no parameter is taken from any real vehicle.

## Status (v0.1-dev, Phase 1)

| Area | Status |
| --- | --- |
| Core math: `Vec3`, `Mat3`, `Quaternion`, frames, RK4 step | Implemented, unit-tested (GCC 13, Clang 18) |
| V-05 attitude kinematics vs closed form | Passing: 1.5e-14 rad error after 60 s at 1 ms (criterion 1e-10) |
| V-06 frame round trips | Passing |
| C++ vs independent Python reference | Passing (cross-language check) |
| Integrator comparison (Euler, semi-implicit Euler, RK4, DOP853) | Done; RK4 measured at order 4.00 |
| Rotational dynamics with variable mass (M-2) | Derived; cross-check against two textbooks pending |
| Physics simulation, propulsion, atmosphere, guidance, landing | **Not started** (Phases 2–7) |

Nothing listed as "not started" exists yet, and nothing here is validated against real flight
data. See `docs/DECISIONS.md` for every decision made so far.

## Build and test on Windows (PowerShell)

Requirements: Visual Studio 2022 Build Tools (C++ workload), CMake ≥ 3.25, Git, Python 3.12.

```powershell
cmake --preset windows-msvc
cmake --build --preset windows-msvc-release
ctest --preset windows-msvc-release
```

The first configure downloads GoogleTest v1.17.0, so it needs an internet connection.

## Build and test on Linux

```bash
cmake --preset linux-gcc && cmake --build --preset linux-gcc && ctest --preset linux-gcc
```

## Python analysis and reference models

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r python\requirements.txt
cd python
python -m vtvl.vehicle_h1                 # derived VTVL-H1 values
python scripts\compare_integrators.py     # numerical-methods comparison
python -m pytest                          # includes the C++ cross-check once C++ is built
```

## Layout

```
config/vehicles/h1.toml     vehicle inputs (assumptions only)
docs/                       DECISIONS, MATHEMATICAL_MODEL, learning walkthroughs
src/core/                   math library (header-only, no dependencies)
src/apps/                   small programs (cross-check output)
tests/unit/                 C++ unit tests (GoogleTest)
python/vtvl/                analysis and independent reference models
python/tests/               pytest suite
```

## Rules this project follows

Physics before graphics. Every equation is documented with its frame, units and assumptions.
The flight computer will never see ground truth outside a labelled test mode. A result counts
only when a test that can fail has passed. The full directive and Phase 0 baseline live in
the project's planning documents.

## License

Not yet chosen (see `docs/DECISIONS.md`, P1-05). Until a license is added, all rights are
reserved by the author.

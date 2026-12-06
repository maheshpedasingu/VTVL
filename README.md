<p align="center">
  <img src="docs/images/vtvl_banner.jpg" alt="VTVL: vertical takeoff, vertical landing. From Earth to the Moon and back, again." width="100%">
</p>

# VTVL: a reusable-rocket mission simulator

> [!CAUTION]
> **A Note on Curiosity and Imagination**
>
> You won't find preview images or screenshots of this project here. That is intentional.
>
> I believe the real beauty of engineering is not just in what we see, but in what we imagine, question, explore, and
> eventually create.
>
> I want you to open this project with curiosity. Imagine what it could become. Explore its architecture, understand
> its systems, challenge its limitations, and discover what happens beneath the surface.
>
> Because we are human. Our curiosity drives us to ask questions, our imagination allows us to envision possibilities,
> and our determination turns those possibilities into reality.
>
> Don't just look at what has been built. Discover why it was built, understand how it works, and imagine what could
> come next.
>
> *The greatest innovations begin not with a picture, but with a question.*

![C++](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-3.25%2B-064F8C?logo=cmake&logoColor=white)
![NumPy · SciPy](https://img.shields.io/badge/NumPy%20%C2%B7%20SciPy-analysis-013243?logo=numpy&logoColor=white)
![Three.js](https://img.shields.io/badge/Three.js-viewer-000000?logo=threedotjs&logoColor=white)
![Platforms](https://img.shields.io/badge/platform-Windows%20%7C%20Linux-555555)
![Tests](https://img.shields.io/badge/tests-880%20passing-2ea44f)
![License](https://img.shields.io/badge/license-MIT-97ca00)
![Status](https://img.shields.io/badge/status-complete-blue)

A simulation of a **hypothetical** two-stage reusable rocket, from a small vertical hop up to a full lunar mission:
launch, refuelling in orbit, a trip around the Moon, re-entry, and a tower built to catch both stages (the spacecraft
is caught; the booster reaches the tower but cannot be caught, see **What the simulation shows**).
- **The core:** a C++ physics and flight-software core (6-DoF dynamics, sensors, navigation, guidance and control).
- **The analysis:** Python tools, with independent reference models that check the C++.
- **The tests:** about 880 of them.

**No value comes from a real vehicle.** Every vehicle number is a labelled placeholder (UNRESOLVED). The results show
what this model does, not what any real rocket can do.

## ▶ See it first: the mission preview (runs locally)

After cloning (or downloading the ZIP from GitHub), open **`preview\vtvl_preview.html`**: double-click it, or drag it
into a browser. It runs on your own computer, offline, with nothing to install or build. The 3D models are inside the
file.

It replays the whole simulated mission in eight stages:

| Stage | What you see |
| --- | --- |
| 1. Launch | liftoff, max-q, stage separation |
| 2. Booster return | the booster's guided flight back to the tower's approach point |
| 3. Orbit | the spacecraft's insertion and coast |
| 4. Refuelling | a tanker's rendezvous, docking, propellant transfer and separation |
| 5. To the Moon | the trans-lunar burn and the flyby |
| 6. Return | corrections and the way home |
| 7. Entry | guided re-entry at 11 km/s |
| 8. Tower catch | fall, flip, landing burn, and the tower's arms catching the spacecraft |

**Controls:** press Play, change the speed, and drag to rotate the view. **Telemetry** shows the numbers, labelled
**SIM** (computed), **DERIVED** or **N/A**; **About** explains each scene.

## What the simulation shows

| Question | Result (placeholders) |
| --- | --- |
| Does the spacecraft fly the whole mission and get caught by the tower? | **Yes**, at all three tower locations in one linked run. Also 600 of 600 runs with random errors. |
| Does the booster get back to the tower? | **It reaches the tower's approach point.** It **cannot be caught**: it arrives with 5.3 to 6.9 t of propellant, and the catch needs 14 to 25 t. |
| Does the small hop vehicle land? | **Yes**: 30 of 30 runs with realistic sensors, also with wind, drag and engine errors. |

The final report is [docs/reports/DC_FINAL_VALIDATION.md](docs/reports/DC_FINAL_VALIDATION.md).

---

## Quick start (Windows)

### 1. Install the tools (once)

| Tool | Version | Install (PowerShell) |
| --- | --- | --- |
| Git | any | `winget install --id Git.Git` |
| CMake | 3.25 or newer | `winget install --id Kitware.CMake` |
| Visual Studio Build Tools | 2026 (or 2022), with the "Desktop development with C++" workload | download "Build Tools for Visual Studio" from https://visualstudio.microsoft.com/downloads/ and tick that workload |
| Python | 3.12 | `winget install --id Python.Python.3.12` |

Close and reopen PowerShell after installing.

### 2. Get the code and build it

```powershell
git clone https://github.com/maheshpedasingu/VTVL.git
cd VTVL
cmake --preset windows-msvc
cmake --build --preset windows-msvc-release
```

The programs land in `build\windows-msvc\Release\`:
- `vtvl_sim`: the hop vehicle;
- `vtvl_orbit`: orbits, the mission, the booster;
- `vtvl_tower`: the catch tower;
- `vtvl_fsw`: the flight software as its own process.

> **Visual Studio 2022 instead of 2026?** Configure with
> `cmake -S . -B build\windows-msvc -G "Visual Studio 17 2022"`, then build with
> `cmake --build build\windows-msvc --config Release`.

### 3. Set up Python

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r python\requirements.txt
```

If PowerShell refuses to run the activation script, run
`Set-ExecutionPolicy -Scope Process -ExecutionPolicy RemoteSigned` first. That setting lasts only for this window.

### 4. Check that everything works

```powershell
ctest --preset windows-msvc-fast      # C++ tests, a few minutes
cd python
python -m pytest                      # Python tests, about 10 to 15 minutes
cd ..
```

Both should end with everything passed. That's the fast check; the full validation is under **Tests** below.

## Quick start (Linux)

You need GCC 13+ (or Clang), CMake 3.25+, Ninja and Python 3.12.

```bash
git clone https://github.com/maheshpedasingu/VTVL.git
cd VTVL
cmake --preset linux-gcc
cmake --build --preset linux-gcc
ctest --preset linux-gcc-fast
python3 -m venv .venv && source .venv/bin/activate
pip install -r python/requirements.txt
cd python && python -m pytest
```

The programs are in `build/linux-gcc/`. Where the commands below say `build\windows-msvc\Release\X.exe`, use
`build/linux-gcc/X` instead.

---

## Things to run

### Watch a hop and landing

A single flight, then the 3D replay viewer in your browser:

```powershell
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing.toml --out runs\landing
cd python
python -m vtvl.viewer ..\runs\landing
```

Other scenarios in `config\scenarios\` work the same way. For example:
- `guided_landing_wind.toml`: landing in wind;
- `guided_landing_engine_fault.toml`: an engine fault and the flight software's response;
- `drop_test.toml`: the landing legs.

Every run writes:
- `telemetry.csv` (50 Hz);
- `run.json`: the result, plus the commit, file hashes and seed, so it can be reproduced.

**Many runs with random errors (Monte Carlo):**

```powershell
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing.toml --monte-carlo 30 --out runs\landing_mc
```

### Fly the whole lunar mission (DC-7)

```powershell
cd python
python -m vtvl.dc7_mission --exe ..\build\windows-msvc\Release\vtvl_orbit.exe --tower-exe ..\build\windows-msvc\Release\vtvl_tower.exe --out ..\runs\dc7
```

Launch to tower catch at three tower locations, with every hand-over between the phases checked. It takes about 5 to
20 minutes (add `--lons 0` for one tower, about a third of that), and the result is written to
`runs\dc7\dc7_mission.json`.

### Build the preview yourself

```powershell
powershell -File tools\make_preview.ps1            # writes vtvl_preview.html in the project folder
powershell -File tools\make_preview.ps1 -Publish   # also replaces preview\vtvl_preview.html (the copy in the repository)
```

It re-runs the mission first, which takes a few minutes. The 3D models are **optional**:
- the script looks for them in your Downloads folder (see **3D models** below);
- any that are missing are left out, and the page draws a simple shape instead.

On Linux, run the same build directly:
`cd python && python -m vtvl.preview_earth_moon --build-dir ../build/linux-gcc --out ../vtvl_preview.html --dc7`,
adding `--glb`, `--earth-glb` and `--moon-glb` for the models.

---

## Tests

| Run | Command (from the project folder) | Time (laptop) |
| --- | --- | --- |
| C++, fast | `ctest --preset windows-msvc-fast` | minutes |
| C++, everything | `ctest --preset windows-msvc-release` | about 8 min |
| Python, fast | `cd python; python -m pytest` | about 13 min |
| Python, full validation | `cd python; python -m pytest --full` | about 1.5 h |

**A passing fast run is not full validation.** The full run adds every campaign and sweep. The last recorded results
(2026-12-06):
- **Windows:** 357 C++ tests; Python full 522 passed, 1 skipped.
- **Linux:** 356 C++ tests; Python full 521 passed, 2 skipped.

**How the Python tests find the programs.** They call the C++ programs, so build first. A test **fails** if a program
is missing, or was not built from the current sources. This is checked by file content, not by dates, so rebuild after
changing code.

| Variable | Effect |
| --- | --- |
| `VTVL_ALLOW_MISSING_PROGRAMS=1` | skip, instead of fail, when a program is missing (Python-only work) |
| `VTVL_SIM_EXE`, `VTVL_ORBIT_EXE`, `VTVL_TOWER_EXE` | use a program at this path |

More in [docs/TESTING.md](docs/TESTING.md).

## Troubleshooting

| Problem | Fix |
| --- | --- |
| `Activate.ps1 cannot be loaded` | `Set-ExecutionPolicy -Scope Process -ExecutionPolicy RemoteSigned`, then activate again |
| CMake: generator "Visual Studio 18 2026" not found | You have VS 2022: use the commands in the note under step 2 |
| Tests fail with "not built from the current sources" | Rebuild: `cmake --build --preset windows-msvc-release` |
| `No module named vtvl...` | Run Python commands from the `python` folder, with the venv active |
| The viewer says `viewer/vendor/...js is missing` | Download Three.js 0.187.0 into `viewer\vendor` (the viewer checks the files against `viewer\vendor\SHA256SUMS`):<br>`$b = "https://cdn.jsdelivr.net/npm/three@0.187.0"`<br>`foreach ($f in "build/three.module.min.js", "build/three.core.js", "examples/jsm/controls/OrbitControls.js") { Invoke-WebRequest "$b/$f" -OutFile ("viewer\vendor\" + (Split-Path $f -Leaf)) }`<br>`Invoke-WebRequest "$b/LICENSE" -OutFile viewer\vendor\THREE_LICENSE.txt` |
| After unzipping new files over an old copy, changes don't show | `cmake --preset windows-msvc`, then `cmake --build --preset windows-msvc-release --clean-first` |

## 3D models (optional, for the preview only)

The preview's look uses three free models. The simulation never uses them.

| Model | Source and licence | File name the build script looks for |
| --- | --- | --- |
| Starship (ship and booster, a visual stand-in) | "SpaceX Starship Ship 24 & Booster 7 v4" by clarence365, CC BY 4.0, modified | `spacex_starship_ship_24__booster_7_v4.glb` |
| Earth | NASA 3D model | `Earth_1_12756.glb` |
| Moon | an open-source model from GitHub | `moon.glb` |

Download them into your Downloads folder, or pass `-Ship`, `-Earth` and `-Moon` with their paths. The built page
holds simplified copies (no model files are needed to view it) and shows these credits.

## Where to read more

| Document | What's in it |
| --- | --- |
| [docs/reports/DC_FINAL_VALIDATION.md](docs/reports/DC_FINAL_VALIDATION.md) | The mission programme's final results, what was tested, what is open |
| [docs/DECISIONS.md](docs/DECISIONS.md) | Every design decision, in order, with its reason |
| [docs/MATHEMATICAL_MODEL.md](docs/MATHEMATICAL_MODEL.md) | Every equation and model assumption |
| [docs/STATUS.md](docs/STATUS.md) | The status of each part, phase by phase |
| `docs/reports/` and `docs/specs/` | One report and one specification per step |
| `docs/learning/` | Walkthroughs for learning how the pieces work |

## Project layout

```
config/          vehicles, scenarios, tower and recovery settings (all placeholders)
data/            ephemeris (Moon, Sun) and the small inputs the preview needs (data/dc3)
src/core/        math: vectors, matrices, quaternions, frames, integrators
src/world/       physics: gravity, atmosphere, engines, dynamics
src/sensors/     IMU, barometer, altimeter, GNSS-like
src/interfaces/  the packets that cross the flight-computer boundary
src/fsw/         flight software (sees only interfaces/ and core/)
src/sim/         the simulation executive, scenario loader, telemetry
src/orbit/       orbits, lunar transfer, entry, descent, refuelling, booster 6-DoF
src/tower/       the catch tower and its arms
src/apps/        the programs: vtvl_sim, vtvl_orbit, vtvl_tower, vtvl_fsw
tests/           C++ tests
python/vtvl/     analysis, independent reference models, mission drivers, preview
python/tests/    Python tests
viewer/          the replay viewer for single flights
tools/           make_preview.ps1
docs/            reports, specifications, decisions
preview/         vtvl_preview.html: the ready-made mission preview, opens in a browser
```

## Licence

**Code:** MIT, see [LICENSE](LICENSE).

**Dependencies keep their own licences:**
- GoogleTest: BSD-3-Clause, fetched at build time;
- NumPy, SciPy, Matplotlib: BSD-style;
- Three.js: MIT, vendored for the viewer.

**The 3D models** keep their licences above.

**Not affiliated with any company.** The vehicles are hypothetical. The Starship model is only a visual stand-in.

---

## About the Author

**Mahesh Pedasingu**
*Independent Developer | Aspiring Aerospace Engineer*

I am an aspiring engineer driven by curiosity about science, technology, space exploration, and the engineering
systems that make seemingly impossible things possible.

My interests include rocket propulsion, orbital mechanics, spacecraft, reusable launch vehicles, robotics, artificial
intelligence, and computational physics.

VTVL is more than a software project to me. It is an opportunity to explore engineering principles, transform
theoretical knowledge into computational models, investigate technical limitations, and understand the complexity of
reusable space transportation.

I believe that engineering begins with curiosity, grows through experimentation, and advances through the courage to
question what already exists.

I am building this project not simply to create something impressive, but to learn, experiment, make mistakes, solve
problems, and continuously improve.

**My philosophy:**

> *"We are humans. We imagine what does not yet exist, question what we do not understand, and build what once seemed
> impossible."*

The journey is as important as the destination.

— Mahesh Pedasingu

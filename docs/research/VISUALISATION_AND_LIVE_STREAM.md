# Visualisation and live stream (Phase 10 research note and plan)

Status: **Proposed** (2026-11-23). Decisions P10-01 to P10-08 below need the user's review before
implementation starts. Scope as confirmed by the user on 2026-11-23: a Three.js viewer of replay
files, then a live telemetry stream (decision D4: "replay files first; live stream in Phase 10").

## 1. Requirements for the viewer

| ID | Requirement | Why |
| --- | --- | --- |
| VIS-01 | The viewer never computes motion. It shows logged states, interpolated only between two logged samples (linear for position, spherical-linear for attitude) | D4: the simulation is the only source of truth; a viewer that integrated or "smoothed" would show a flight that did not happen |
| VIS-02 | Replay: open a run folder written by `vtvl_sim --out` and play it with play, pause, speed (0.1x to 10x), scrub and step | The main use: understand a flight after it ran |
| VIS-03 | Show the vehicle (body, engine and nozzle, four legs with their compression), engine plume scaled by throttle, gimbal deflection, pad and ground, trajectory trace, and the navigation estimate as a ghost next to the true vehicle | These are the quantities the project reasons about: attitude, thrust vector, leg stroke, estimation error |
| VIS-04 | HUD: time, flight phase, altitude, vertical and horizontal speed, tilt, throttle, propellant, wind; the event list with the current event highlighted; touchdown verdict | Numbers next to the picture, so the picture can be checked |
| VIS-05 | Cameras: chase (follows the vehicle), pad (fixed on the ground), free (orbit) | Different questions need different views (attitude vs trajectory vs touchdown) |
| VIS-06 | Live: watch a run while it is being simulated, paced at real time (or a chosen factor), with the same scene and HUD | D4, Phase 10 |
| VIS-07 | The live stream cannot change the simulation: outputs with and without it are byte-identical | Same rule as SIL (FM-12): an observer must not alter what it observes |
| VIS-08 | Runs on the development laptop (Intel integrated graphics, i5-1334U) at 60 frames/s in Chrome or Edge, offline, with no installation beyond Python already used | The project is CPU-only and local |
| VIS-09 | No network service reachable from outside the laptop | A local tool must not open the machine to the network |

## 2. Data the viewer needs, and where it is today

`telemetry.csv` (50 Hz, 52 columns; 1.6 MB for a 45 s landing) already holds position, velocity,
quaternion q_LB, body rates, throttle (commanded and actual), engine mode, thrust, gimbal angles
(commanded and actual), legs in contact, the **largest** leg compression, wind, phase and
propellant. `navigation.csv` holds the estimate (100 Hz); `run.json` holds events, touchdown and
fault records; the vehicle file holds the geometry (`[collision]` frusta, `[legs]` footprint, foot
station, stroke).

Missing: the **compression of each leg** (only the maximum is logged) and the geometry in a form the
viewer can read without a TOML parser in JavaScript.

## 3. Options

### 3.1 Replay format

| Option | For | Against |
| --- | --- | --- |
| (a) Viewer reads the existing CSV and run.json directly | Nothing new in C++ | CSV parsing in the browser; per-leg compression and geometry still missing; the viewer depends on 52 column names |
| (b) **New `replay.json` written by `vtvl_sim` beside the other files** (header: schema version, scenario, vehicle geometry, events, touchdown; then columns of numbers at the telemetry rate) | One file, one schema with a version number, geometry included; testable in Python (schema and values compared with telemetry.csv) | A new output to maintain |
| (c) Binary replay (the Phase 9 frame format) | Small, exact | Needs a decoder in JavaScript; not human-readable |

Recommendation: **(b)**. Size estimate: about 25 values per sample at 50 Hz, 45 s, written with
the precision the CSV already uses: about 0.8 MB, which a browser parses in tens of milliseconds.

### 3.2 Viewer technology

| Option | For | Against |
| --- | --- | --- |
| (a) **Three.js, one pinned release vendored into the repository** (`viewer/vendor/three.module.min.js` and `OrbitControls.js`, MIT licence, file hash recorded), plain ES modules, no build step | Standard WebGL library; works offline; nothing to install; the version cannot change under us | About 0.7 MB of vendored code in the repository |
| (b) Three.js from a CDN through an import map | Nothing vendored | Needs internet every time; the version could change |
| (c) npm + bundler (Vite) | Usual web workflow, tests with Node | Adds Node.js to the toolchain for a ~1,000-line viewer |
| (d) Python plotting (Matplotlib 3-D, already used) | No new technology | Not interactive enough for attitude and touchdown at 60 frames/s |

Recommendation: **(a)**. The current release is in the 0.18x series (r18x); the exact release and its
SHA-256 are recorded when it is vendored. You download the two files once (my workspace has no
network); the viewer then works offline.

Browsers refuse ES modules from `file://`, so the viewer is served from `127.0.0.1` by a small
Python program using only the standard library (`python -m vtvl.viewer <run folder>`).

### 3.3 Live stream

| Option | For | Against |
| --- | --- | --- |
| (a) **`vtvl_sim --stream` writes replay frames to standard output; a Python bridge (standard library) reads them and pushes them to the browser with Server-Sent Events (SSE)** | No networking code in C++; SSE is plain HTTP, built into every browser, one-way (the viewer cannot send anything back, which suits VIS-07); pacing happens in the bridge, and a full pipe simply blocks the simulator, which cannot change its results | One more process; a little latency (milliseconds) |
| (b) WebSocket server inside `vtvl_sim` | One process | Socket code on two platforms plus the WebSocket handshake (SHA-1, Base64) in C++; two-way by nature |
| (c) SSE server inside `vtvl_sim` | One process, one-way | Socket code on two platforms in the simulator, for a debugging aid |
| (d) The viewer polls a growing replay file | Simplest | File locking on Windows; polling latency; partial reads |

Recommendation: **(a)**. Pacing: the bridge releases frames when the wall clock reaches their
simulated time divided by the speed factor. Because the simulator only waits on a full pipe, its
results are the same as without the stream (test: VIS-07).

### 3.4 Frames

The local frame L is East-North-Up (x East, y North, z Up). Three.js uses y up. The mapping
three = (x_E, z_U, -y_N) is a proper rotation (determinant +1), so attitudes map by the same rotation:
q_three = (w, q_x, q_z, -q_y). The vehicle is drawn along the body x axis (up when upright). A unit
test in JavaScript-free form checks the mapping in Python: a known attitude (5 deg toward North)
must tilt the drawn axis toward -z_three.

## 4. Drawing the vehicle (low-poly, for integrated graphics)

From the vehicle file only, so the drawing matches the collision model (P8-06): the engine and
nozzle frustum and the body frustum as cylinders (32 segments), four legs as lines from the body to
the feet (footprint radius 2.5 m, foot station -1.0 m), each foot moved up by its logged
compression; the gimbal rotates the nozzle; the plume is a translucent cone whose length scales
with actual throttle (off when the engine is off). The pad is a disc, the ground a grid with 10 m
and 100 m lines. Budget: under 20,000 triangles, pixel ratio capped at 1.5, no shadows by default.

## 5. Plan

| Step | Content | Exit criterion |
| --- | --- | --- |
| **10a** Replay export | `replay.json` from `vtvl_sim --out` (schema v1), per-leg compression added to the telemetry record; schema documented | Python tests: schema, sample count, values equal telemetry.csv, geometry equals the vehicle file; existing outputs unchanged |
| **10b** Viewer | `viewer/` (index.html, viewer.js, vendored Three.js), `python -m vtvl.viewer <run>` serving on 127.0.0.1; VIS-01 to VIS-05, VIS-08, VIS-09 | Python tests: server binds 127.0.0.1 only and serves the files; interpolation and frame-mapping functions tested in Python mirrors; a manual check list on your laptop (frame rate, every scenario opens) |
| **10c** Live stream | `vtvl_sim --stream`, the bridge with pacing and SSE, the viewer's live mode; VIS-06, VIS-07 | Byte-identical outputs with and without streaming; frames arrive in order with no gap at 1x; manual check |

Each step is delivered as a zip with tests and documentation, like Phase 9.

## 6. Decisions to approve

| ID | Decision | Recommended |
| --- | --- | --- |
| P10-01 | Viewer requirements VIS-01 to VIS-09 | As in section 1 |
| P10-02 | Replay format | `replay.json` written by `vtvl_sim` (3.1 b) |
| P10-03 | Per-leg compression | Added to the telemetry record and to replay.json |
| P10-04 | Viewer technology | Three.js, one pinned release vendored (3.2 a); you download two files once |
| P10-05 | Serving | Python standard-library server on 127.0.0.1 only |
| P10-06 | Live transport | stdout frames + Python SSE bridge (3.3 a) |
| P10-07 | Pacing | In the bridge; the simulator only waits on a full pipe |
| P10-08 | Sub-phases | 10a export, 10b viewer, 10c live stream |

**Testing limits to be aware of.** I cannot open a browser or see the rendering in my workspace.
Everything that can be checked without a screen will be tested automatically (data, server,
interpolation, frame mapping, stream ordering and pacing, byte-identical outputs). How the scene
looks and how fast it renders can only be checked on your laptop; each delivery will come with a
short check list for that.

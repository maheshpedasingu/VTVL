# Phase 10b walkthrough: watching a flight

## 1. Run it

```powershell
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing.toml --out runs\gl
cd python; python -m vtvl.viewer ..\runs\gl; cd ..
```

The browser opens at `http://127.0.0.1:8765/`. Stop the server with Ctrl+C. Any run folder written
with `--out` works; `--port` picks another port, `--no-browser` skips opening the browser.

If the server reports a missing or changed file in `viewer\vendor`, download Three.js again as in
section 6.

## 2. What you are looking at

- **The vehicle**, drawn from the same shapes the simulator uses for collisions: the grey body and
  the dark engine, which swivels with the logged gimbal angles. The orange cone is the plume; its
  length follows the thrust (a display choice, not a plume model).
- **The legs**: four lines to the feet. Each foot is placed where the contact model put it, so
  when a leg compresses on touchdown you see the foot stay on the ground while the body sinks.
- **The blue ghost**: where the flight software *thinks* the vehicle is (its navigation estimate).
  It sits almost exactly on the vehicle; the HUD's "estimate error" says by how much. Try
  `guided_landing_nav_test.toml`: at 25 s the ghost jumps 14 m, then snaps back when the fault
  monitor resets navigation to GNSS.
- **The trace**: the whole path faint, the part flown so far yellow.

## 3. Why a local server

Browsers refuse to load JavaScript modules from `file://` addresses, for security. So a tiny
Python server (standard library only) serves the viewer. It listens on `127.0.0.1`, the address
that means "this computer only": nothing on your network can reach it. It serves exactly the
viewer's files and the run's `replay.json`, nothing else; the tests check that `../` tricks get a
404.

## 4. Why hashes

The Three.js files are checked against the SHA-256 fingerprints you sent me. A hash changes
completely if a single byte changes, so the server will not run with a file that was edited by
accident or replaced.

## 5. Check list (please run once and tell me what you see)

1. `guided_landing`: the vehicle stands on the pad, lifts off at about 2.8 s, tilts slightly
   during pitch-over, coasts with the engine off from about 13.6 s, turns its nozzle down,
   relights at 21.3 s, descends and lands at about 42.6 s; the verdict turns green.
2. The legs: at touchdown the feet stay on the ground and the body drops a few centimetres.
3. Gimbal: during the landing burn, step with the arrow keys and watch the nozzle angle change
   slightly against the body.
4. Cameras: keys 1 (chase), 2 (pad), 3 (free: drag to orbit, wheel to zoom).
5. Speed 10x, then the scrub bar: the picture follows without stutter.
6. The frame rate in the bottom bar: 60 fps expected on your laptop (report the number).
7. `guided_landing_wind`: the HUD shows the wind, and the trace bends with it during the descent.
8. `hop_open_loop` (ideal sensors): the "estimate" box is greyed out, no ghost.
9. Resize the window: the picture rescales.

## 6. Re-downloading Three.js

```powershell
$base = "https://cdn.jsdelivr.net/npm/three@0.187.0"
foreach ($f in "build/three.module.min.js", "build/three.core.js", "examples/jsm/controls/OrbitControls.js") {
    Invoke-WebRequest "$base/$f" -OutFile ("viewer\vendor\" + (Split-Path $f -Leaf))
}
Invoke-WebRequest "$base/LICENSE" -OutFile viewer\vendor\THREE_LICENSE.txt
```

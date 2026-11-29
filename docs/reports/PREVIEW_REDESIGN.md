# 3D preview: mission-control redesign

**Status: COMPLETE ON LINUX (2026-11-29).** This answers the owner's redesign brief of 2026-11-29. Decisions from that
brief:

- Redesign the existing preview page, keeping its WebGL engine. No Three.js port, no TypeScript, no build step.
- Telemetry the model does not compute is shown as N/A. No C++ output changes were made for the redesign.

The preview is a presentation layer only. No equation, simulation program or data interface was changed. Every motion
and number on the page still comes from the C++ programs' outputs, read by `python/vtvl/preview_earth_moon.py`.

## 1. What changed

| Area | Now |
| --- | --- |
| Look | Dark graphite panels with thin borders and small radii. Monospace tabular numbers. One restrained blue for the active control. Green, amber and red only for status. |
| Navigation | A top bar with seven mission stages: Launch, Booster return, Orbit, To the Moon, Return, Entry, Tower catch. Each stage has a status dot: green = simulated; red = simulated, and the mission fails there (booster return, ABORT_FAILED); amber = simulated from its own separate or prescribed start. Clicking a stage jumps to it. Keys 1–7 do the same. |
| Broadcast strip | Along the bottom: gauges per scene, an arc of the scene's events (past events filled, future hollow, each clickable), and a large T± clock. The left gauge shows throttle, because the model has no per-engine state. |
| Telemetry | Grouped into Flight / Propulsion / Status, or Approach / Tower in the catch scene. Every row is tagged SIM (a simulation output), DERIVED (computed on the page from simulated states, with the method in a tooltip) or N/A (not computed). The inertial and ground speeds sit side by side, with the 409 m/s on the pad explained. |
| Playback | Restart, step back and forward (1 s; 10 min in the Moon scene), play and pause. A time readout with the scene length. Speeds 0.1× to 10×, plus 30× and 100× for the launch scene's orbit coast; the Moon scene keeps its hours-per-second speeds. Clickable event markers on the timeline. Controls fade while playing and return on any input. |
| Event log | The scene's computed events in console style ("T+00:02:37 · MECO AND STAGE SEPARATION"). Past, current and future events are styled differently. Clicking an event jumps to it. |
| Cameras | Eased transitions of 0.9 s: direction, target and log-distance together. Dragging cancels a transition, and reduced-motion preferences are honoured. New presets: Rocket follow, Booster view, Spacecraft view, Launch pad, Orbit view, Earth–Moon view, Tower catch view. Corner brackets mark the followed vehicle when it is small on screen. |
| Vehicle choice | A vehicle bar at the top of the telemetry. It switches the telemetry, the camera target and the highlight together. |
| Responsive | Desktop has the full console. Tablet (≤ 900 px): a compact strip with one gauge each side, 40 px touch targets, and no event log by default. Phone (≤ 600 px): numbers in the phase bar, telemetry folded by default (one tap opens it as a sheet), and a compact console. |
| Other | Clean view (C) hides every panel but keeps the model credit, which its CC BY licence requires. A keyboard help card (?). A loading screen. A styled error screen. An empty state for scenes without events. |

## 2. Accuracy fixes found during the redesign

1. **Values before liftoff.** The old panel showed 1.40 g and a burning engine at T−5. Those were the T+0 values: the
   ascent program starts at T+0 with the engines lit, so nothing before T+0 is computed. Those rows are now N/A, with a
   note saying so.
2. **Inertial speed on the pad.** The 409 m/s is correct: it is ωR cos φ, the Earth's rotation at latitude 28.5° in the
   Earth-centred inertial frame. It is now shown beside the ground-relative speed (0 m/s) with that explanation. The
   value itself was not changed.

## 3. Derived quantities (DERIVED tag)

- **Ground-relative velocity:** v − ω×r, from the simulated inertial state. It is split into vertical and horizontal
  speed and a flight-path angle above the local horizon.
- **Moon scene:** distances to the Earth and Moon surfaces, the Moon-relative speed, and the radial speed.
- **Tower catch:** pin height above the seat and offset from the axis (simulated state plus hardpoint geometry),
  vertical speed (differenced over the 0.1 s trace) and tilt.

## 4. Not available (N/A), by design

Thrust (except in the tower catch, where it is a simulation output), propellant remaining, in-flight Isp, distance to
target, and the booster's mass, g-load, q and Mach after separation. The model computes some of these, but none is in
the page's data. Adding them means new C++ output columns, which is an owner decision.

## 5. Verification

- Linux: ctest 3/3, Python fast suite 352 passed (2 skipped). The 11 preview tests are in that suite.
- Browser checks used headless Chrome (SwiftShader WebGL) at 1440×900, 820×1180 and 390×844, with no page errors:
  - every scene and phase jump;
  - every camera preset;
  - transition timing (in progress at 0.25 s, settled within 1.5 s);
  - step, back and restart (+1 s, −2 s, back to T−8);
  - event-marker and log clicks (separation at T+157.25 s);
  - clean view and the help card.
- Not checked: frame rate on real hardware; touch gestures on a physical phone.

## 6. Known limitations

- On narrow windows the camera presets scroll sideways in one line.
- Arc labels in the tower-catch scene can overlap where events crowd together.
- The phone layout keeps the console fairly tall.
- Nothing before T+0 is simulated, and the page says so.

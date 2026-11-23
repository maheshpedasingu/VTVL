# VTVL — Advanced Aerospace Visualization & Mission Experience
## Engineering Visualization Development Directive — Phase 10 Expansion

### ROLE

Act as a senior aerospace visualization engineer, Three.js developer, real-time simulation interface architect and scientific data visualization specialist.

Your task is to transform the existing VTVL project visualization into a sophisticated, immersive, technically credible aerospace simulation experience.

The visualization should communicate the complexity of a reusable two-stage launch vehicle, autonomous booster recovery, spacecraft orbital operations, Earth–Moon transportation and autonomous spacecraft recovery.

The visual quality should feel comparable to a professional aerospace simulation environment.

However, engineering accuracy takes priority over cinematic appearance.

---

# 1. PROJECT VISION

VTVL is an engineering simulation of a hypothetical reusable two-stage launch vehicle inspired by the general architecture of SpaceX Starship and Super Heavy.

The expanded mission architecture includes:

1. A reusable first-stage booster.
2. A reusable second-stage spacecraft.
3. Vertical launch and powered ascent.
4. Stage separation.
5. Autonomous booster return.
6. Booster recovery using a launch-tower catching mechanism.
7. Spacecraft orbital insertion.
8. Earth orbital operations.
9. Trans-lunar injection.
10. Lunar approach and orbital operations.
11. Lunar departure.
12. Earth-return trajectory.
13. Atmospheric entry.
14. Autonomous spacecraft landing or a separately modelled hypothetical tower-capture recovery system.

The visualization must eventually support this complete mission architecture.

Do not pretend that every mission phase already exists in the physics engine. Visualize implemented simulation states accurately and clearly identify features that remain proposed or under development.

---

# 2. REQUIRED TECHNOLOGY STACK

Inspect the existing repository before changing anything.

Evaluate and use the following technologies where appropriate:

### Core visualization
- Three.js — 3D rendering and scene management.
- TypeScript — strongly typed visualization architecture.
- WebGLRenderer — real-time rendering.
- OrbitControls — camera navigation.
- GLTFLoader — loading optimized 3D models.
- AnimationMixer — model animations where appropriate.
- InstancedMesh — efficient rendering of repeated objects.
- ShaderMaterial — custom visual effects where justified.

### Application infrastructure
- Node.js — JavaScript runtime and development tooling.
- Vite — frontend development server and production build.
- npm — dependency and package management.
- HTML5 and CSS3 — application interface.
- TypeScript — visualization logic and data interfaces.

### Data integration
- CSV telemetry reader.
- JSON metadata and configuration reader.
- Simulation event reader.
- Real-time telemetry interface if the backend supports it.
- Historical telemetry replay.

### Optional supporting technologies

Evaluate these only if they provide measurable value:

- Post-processing and bloom.
- Physically based rendering.
- Custom GLSL shaders.
- Web Workers for expensive client-side data processing.
- WebSockets for live telemetry.
- Draco or Meshopt model compression.
- Three.js post-processing effects.

Do not introduce unnecessary dependencies.

Document dependency versions, compatibility, maintenance and performance costs.

Do not replace the existing C++ physics engine with JavaScript physics.

---

# 3. CRITICAL ENGINEERING BOUNDARY

This is the most important requirement.

The visualization must NOT calculate or control rocket movement.

The simulation engine is the authoritative source of physical truth.

The data flow must be:

C++ Simulation Engine
        ↓
Simulation State / Telemetry
        ↓
Validated Data Interface
        ↓
TypeScript Visualization
        ↓
Three.js Rendering

The visualization must:

- Read actual position.
- Read actual velocity.
- Read actual acceleration.
- Read actual orientation.
- Read actual engine state.
- Read actual thrust.
- Read actual propellant mass.
- Read actual flight phase.
- Read actual actuator states.
- Read actual landing and recovery events.

The visualization must never independently invent a trajectory, flight path, landing event or engine behaviour.

If the physics engine is not producing a particular quantity, clearly indicate that the value is unavailable.

Do not use hardcoded animation paths as substitutes for simulation data.

Do not make visual effects determine physical behaviour.

For example:

- Engine flames must reflect actual engine state and thrust.
- Rocket movement must follow telemetry position and attitude.
- Stage separation must occur at the actual simulation event.
- Landing legs must reflect actual deployment state.
- Booster catching must depend on actual relative motion and capture events.
- Orbital trajectories must be generated from simulation history.

The renderer must remain a consumer of simulation data.

This requirement must comply with VIS-01 in the existing Engineering Requirements Specification.

---

# 4. VISUAL DESIGN LANGUAGE

Develop a professional aerospace engineering interface.

Visual direction:

- Dark, sophisticated mission-control environment.
- Deep-space backgrounds.
- High-quality Earth and Moon rendering.
- Detailed reusable launch vehicle models.
- Realistic lighting and shadows.
- Carefully controlled atmospheric effects.
- Clear engineering telemetry.
- Subtle interface animations.
- Smooth camera transitions.
- Professional typography.
- High visual clarity.

Avoid:

- Generic gaming interfaces.
- Excessive neon effects.
- Unnecessary visual clutter.
- Oversized decorative panels.
- Fake technical readings.
- Unrealistic rocket movement.
- Excessive bloom.
- Distracting animations.

The result should look like an aerospace engineering mission-control application, not a science-fiction movie interface.

It should still have a cinematic sense of scale and immersion.

---

# 5. THREE-DIMENSIONAL VEHICLE MODELS

Develop or integrate detailed 3D models for both vehicles.

### A. First-stage booster

Visual components:

- Main cylindrical body.
- Nose and upper structure.
- Engine section.
- Engine cluster.
- Grid fins.
- Landing and catching interfaces.
- Structural details.
- Thermal and surface details.
- Engine plume representation.

### B. Second-stage spacecraft

Visual components:

- Nose cone.
- Main cylindrical body.
- Payload section.
- Flap or aerodynamic control surfaces.
- Engine section.
- Engine cluster.
- Landing system.
- Heat-shield surface.
- Structural details.

Models must have accurate dimensions relative to the configured hypothetical vehicle.

Use real published dimensions only when sourced. Otherwise, derive dimensions from the configurable vehicle definition and label them as assumptions.

Prefer optimized GLTF/GLB models.

If a suitable model does not exist, create original models using Three.js geometry or appropriately licensed external assets.

Do not use copyrighted assets without checking their licences.

The vehicle models should support:

- Independent movement.
- Independent rotation.
- Engine-state visualization.
- Stage separation.
- Camera tracking.
- Landing and recovery states.

---

# 6. EARTH VISUALIZATION

Develop a high-quality Earth environment.

Include:

- Detailed Earth surface texture.
- Cloud layer.
- Atmospheric scattering approximation.
- Day and night lighting.
- Sun illumination.
- Earth rotation.
- Coordinate reference visualization.
- Ground station or launch-site marker.
- Landing and recovery locations.

Earth must be represented as a scientifically meaningful celestial body.

The Earth model must use the correct scale relationships within the selected rendering mode.

If the rendering uses a compressed or exaggerated scale to make near-Earth operations visible, clearly distinguish that from the actual simulation scale.

Provide a camera option to inspect the launch region.

---

# 7. MOON VISUALIZATION

Develop a detailed lunar environment.

Include:

- Lunar surface texture.
- Crater details.
- Correct relative orientation and position according to simulation data.
- Earth visible from lunar vicinity where appropriate.
- Spacecraft orbital path.
- Lunar flyby visualization.
- Lunar orbit visualization.
- Lunar approach and departure states.

The Moon must not be positioned using an arbitrary decorative animation.

Its displayed state must come from the selected orbital model or mission data.

---

# 8. MISSION VISUALIZATION SCENES

Create separate mission environments with a unified application interface.

### Scene 1 — Launch Pad

Show:

- Complete stacked vehicle.
- Launch tower.
- Launch infrastructure.
- Engine ignition.
- Liftoff.
- Vertical ascent.

Camera modes:

- Ground-level cinematic view.
- Tower observation view.
- Vehicle-following view.
- Wide launch-site view.

### Scene 2 — Stage Separation

Show:

- Both stages.
- Actual separation event.
- Relative movement.
- Booster beginning its return trajectory.
- Spacecraft continuing its ascent.

Provide a camera mode that follows both vehicles.

### Scene 3 — Booster Recovery

Show:

- Booster boostback.
- Atmospheric descent.
- Landing burn.
- Approach toward the recovery tower.
- Grid-fin orientation.
- Catching-arm positioning, if those states are available.
- Mechanical capture.

The catching mechanism must be represented as a mechanical interaction, not a teleportation or scripted snapping animation.

Show the relative position, velocity and attitude of the booster with respect to the tower.

### Scene 4 — Earth Orbit

Show:

- Earth globe.
- Spacecraft.
- Orbital trajectory.
- Orbital direction.
- Position and velocity vectors.
- Orbit parameters.
- Manoeuvre events.

Support both global and spacecraft-following camera views.

### Scene 5 — Trans-Lunar Injection

Show:

- Spacecraft manoeuvre.
- Earth orbit before injection.
- Transfer trajectory.
- Earth–Moon spatial relationship.
- Velocity vector.
- Planned versus actual trajectory when both are available.

### Scene 6 — Lunar Operations

Show:

- Moon and Earth.
- Lunar approach.
- Flyby or orbital insertion.
- Spacecraft attitude.
- Orbital path.
- Configurable number of orbital revolutions.
- Departure manoeuvre.

Clearly distinguish an unbound flyby from a stable lunar orbit.

### Scene 7 — Earth Return

Show:

- Lunar departure.
- Trans-Earth trajectory.
- Earth approach.
- Atmospheric entry.
- Vehicle attitude.
- Velocity and altitude telemetry.

### Scene 8 — Spacecraft Recovery

Show:

- Atmospheric descent.
- Aerodynamic configuration.
- Engine relight where modelled.
- Landing manoeuvre.
- Landing-leg deployment where applicable.
- Ground contact and settling.

If a tower-capture recovery mode is developed, provide it as a separate hypothetical recovery scenario.

---

# 9. ORBITAL TRAJECTORY VISUALIZATION

Create a dedicated orbital visualization system.

It must display:

- Current spacecraft position.
- Actual simulated trajectory history.
- Predicted trajectory, if supplied by guidance or trajectory calculations.
- Earth orbit.
- Lunar orbit.
- Transfer trajectory.
- Manoeuvre markers.
- Current velocity vector.
- Orbital reference frames.
- Closest approach.
- Periapsis and apoapsis where defined.
- Orbital parameters.

Use distinct visual styles for:

- Historical trajectory.
- Predicted trajectory.
- Target trajectory.
- Unavailable or incomplete trajectory data.

Do not draw an idealized orbit and present it as the actual spacecraft trajectory.

Trajectory lines must be generated from simulation states or explicitly identified predictions.

---

# 10. ENGINE AND PROPULSION VISUALIZATION

Create an engine visualization system connected to the propulsion model.

Include:

- Engine status.
- Throttle percentage.
- Thrust magnitude.
- Engine startup and shutdown.
- Engine failure state.
- Gimbal direction.
- Gimbal angle.
- Propellant consumption.
- Engine cluster activation.

Flame and exhaust effects should respond to available engine data.

The exhaust effect is a visual approximation, not a computational fluid dynamics model.

Do not use a constant flame regardless of engine state.

When engines are off, the visual system must reflect that state.

---

# 11. LIVE ENGINEERING TELEMETRY

Develop a dedicated mission telemetry panel.

Include available values such as:

### Vehicle state
- Altitude.
- Horizontal position.
- Vertical velocity.
- Horizontal velocity.
- Total speed.
- Acceleration.
- Attitude.
- Angular velocity.
- Mass.
- Remaining propellant.

### Propulsion
- Engine state.
- Throttle.
- Thrust.
- Fuel mass flow.
- Gimbal angles.

### Environment
- Atmospheric density.
- Pressure.
- Temperature.
- Mach number.
- Dynamic pressure.
- Wind velocity.

### Orbital state
- Position.
- Velocity.
- Orbital altitude.
- Eccentricity.
- Inclination.
- Orbital period.
- Periapsis and apoapsis.

### Recovery state
- Landing target error.
- Relative velocity.
- Attitude error.
- Landing-leg status.
- Capture alignment.
- Contact status.
- Mission result.

Do not display unsupported measurements as if they were available.

---

# 12. ENGINEERING GRAPHS

Build live or replayable charts for:

- Altitude versus time.
- Velocity versus time.
- Acceleration versus time.
- Thrust versus time.
- Mass and propellant versus time.
- Dynamic pressure versus time.
- Attitude versus time.
- Gimbal commands versus time.
- Landing position error.
- Touchdown velocity.
- Orbital altitude.
- Orbital energy.
- Trajectory deviation.

Charts must use actual telemetry.

Provide appropriate units, labels, legends and time axes.

Avoid misleading scaling.

---

# 13. MISSION CONTROL INTERFACE

Build a clean and responsive application layout.

Suggested layout:

**Main viewport**
- Large Three.js 3D scene.
- Camera controls.
- Vehicle tracking.
- Environment selection.

**Left navigation**
- Mission overview.
- Launch.
- Booster recovery.
- Earth orbit.
- Lunar transfer.
- Lunar operations.
- Earth return.
- Spacecraft recovery.

**Right telemetry panel**
- Vehicle state.
- Propulsion.
- Environment.
- Orbital data.
- Recovery information.

**Bottom panel**
- Timeline.
- Mission events.
- Graphs.
- Telemetry history.

**Top status bar**
- Mission identifier.
- Simulation time.
- Current flight phase.
- Active vehicle.
- Simulation status.

Make the interface usable on the laptop's screen without requiring excessive scrolling.

---

# 14. CAMERA SYSTEM

Provide multiple camera modes:

- Free camera.
- Vehicle follow.
- Booster follow.
- Spacecraft follow.
- Earth overview.
- Moon overview.
- Orbital overview.
- Tower recovery view.
- Landing-site view.

Camera transitions must be smooth.

Camera movement must never alter the simulation.

The user must be able to zoom, rotate, pan and reset the camera.

---

# 15. SIMULATION CONTROLS AND REPLAY

Provide:

- Start.
- Pause.
- Resume.
- Reset.
- Playback speed.
- Scenario selection.
- Vehicle selection.
- Camera selection.
- Telemetry inspection.
- Event timeline.
- Replay from recorded telemetry.

If the existing simulation does not support a live command, do not display a control that implies it does.

The visualization must support headless simulation output and historical telemetry replay.

This must comply with SIM-01, SIM-03 and TLM-01 in the existing requirements.

---

# 16. VISUAL EFFECTS

Develop carefully controlled effects for:

- Engine ignition.
- Exhaust plume.
- Atmospheric glow.
- Clouds.
- Lighting changes.
- Stage separation.
- Re-entry heating visualization.
- Landing dust.
- Mechanical capture.
- Orbital manoeuvre markers.

All effects must be tied to actual simulation states or clearly identified visual approximations.

Do not claim that visual heating effects represent validated thermal analysis.

---

# 17. PERFORMANCE REQUIREMENTS

The primary development machine is:

- Intel Core i5-1334U.
- 16 GB RAM.
- Integrated graphics.
- Windows.
- No dedicated NVIDIA GPU.

Optimize for this hardware.

Requirements:

- Efficient Three.js scene management.
- Controlled draw calls.
- Optimized geometry.
- Compressed textures and models.
- Avoid unnecessary real-time shadow calculations.
- Limit expensive post-processing.
- Avoid unnecessary memory allocations.
- Dispose of unused geometries, materials and textures.
- Use level of detail where justified.
- Separate rendering frequency from simulation integration frequency.
- Avoid blocking the UI during telemetry processing.

Measure actual:

- Frames per second.
- CPU utilization where measurable.
- Memory usage.
- Rendering performance.
- Telemetry update latency.

Do not invent performance numbers.

Target a stable and usable experience on the specified laptop before adding expensive visual effects.

---

# 18. SOFTWARE ARCHITECTURE

Keep the visualization modular.

Proposed structure, subject to inspection of the existing repository:

visualization/
    src/
        app/
        scene/
        cameras/
        vehicles/
        celestial/
        environments/
        effects/
        trajectories/
        telemetry/
        charts/
        mission/
        controls/
        interfaces/
        loaders/
        materials/
        utilities/
    public/
        models/
        textures/
        environment/
    tests/
    package.json
    tsconfig.json
    vite.config.ts

Create clear TypeScript interfaces for:

- VehicleState.
- SimulationState.
- TelemetryPacket.
- MissionEvent.
- EngineState.
- OrbitalState.
- LandingState.
- RecoveryState.

Use versioned interfaces.

Handle missing data, invalid values, dropped telemetry packets and inconsistent timestamps.

Do not create unnecessary abstractions or empty modules.

---

# 19. TESTING AND VALIDATION

Add tests for:

- Telemetry parsing.
- Data validation.
- Coordinate transformations.
- Quaternion conversion.
- Vehicle-state updates.
- Trajectory rendering from recorded states.
- Event timeline synchronization.
- Replay timing.
- Missing data handling.
- Camera tracking.
- Scene resource cleanup.

Verify that:

1. The visualizer does not calculate physical trajectories.
2. The visualizer does not modify physical vehicle state.
3. Recorded telemetry reproduces the same displayed vehicle motion.
4. Changing rendering frame rate does not change simulation results.
5. Stage separation is driven by actual mission events.
6. Landing and tower capture are driven by actual simulation results.

Run the existing C++ and Python tests without weakening or bypassing them.

Maintain compatibility with the existing CI workflows.

---

# 20. DEVELOPMENT WORKFLOW

Do not immediately rewrite the visualization.

First inspect:

- Existing repository structure.
- Current Phase 10 research and implementation.
- Existing Three.js or frontend dependencies.
- Telemetry format.
- JSON header.
- Simulation output.
- Existing interfaces.
- Current mission-state implementation.
- Existing tests.
- Current CI failures.

Then provide:

1. Existing Visualization Audit.
2. Proposed Visualization Architecture.
3. Technology and Dependency Assessment.
4. Mission Scene Design.
5. Telemetry Integration Specification.
6. Performance Strategy.
7. Implementation Roadmap.
8. Risk and Compatibility Report.

Identify missing backend data that the visualizer needs. Do not invent it or silently add fake values.

Present significant architectural decisions for approval before implementation.

After approval, implement in small, independently testable milestones.

At each milestone:

- Explain the engineering purpose.
- Identify changed files.
- Implement the feature.
- Run tests.
- Run the production build.
- Report performance measurements.
- Document limitations.
- Commit only when the milestone is verified.

---

# 21. GIT OWNERSHIP AND REPOSITORY SAFETY

All Git commits must use my identity:

GitHub username: maheshpedasingu
Git author name: Mahesh Pedasingu
Git email: pedasingumahesh421@gmail.com

Before creating any commit, verify the repository-local identity:

git config user.name
git config user.email

If necessary, configure only the repository-local identity:

git config user.name "Mahesh Pedasingu"
git config user.email "pedasingumahesh421@gmail.com"

Never intentionally author commits as Claude, Anthropic or another AI.

Do not change global Git configuration without permission.

Do not push, force-push, modify remotes, overwrite history or create a GitHub repository without explicit authorization.

---

# 22. FINAL QUALITY STANDARD

The finished visualization should achieve all of the following:

- Visually impressive.
- Scientifically grounded.
- Technically organized.
- Smooth and responsive.
- Compatible with the existing simulation architecture.
- Capable of showing actual flight dynamics.
- Capable of showing the full Earth–Moon mission as its simulation capabilities become available.
- Reproducible through recorded telemetry.
- Maintainable and testable.
- Suitable for an engineering portfolio.

The final experience should let someone observe the launch, follow the booster recovery, track the spacecraft through Earth orbit, watch its lunar transfer and orbital operations, and follow its return and recovery.

But every displayed action must be backed by the underlying simulation or explicitly labelled as a proposed concept.

**The objective is not to make a rocket look as if it is flying. The objective is to make the engineering simulation understandable, immersive and visually convincing.**

Begin with the repository audit and architecture proposal. Do not start a large implementation before reviewing the existing project and obtaining approval.
# VTVL — Mission Expansion Addendum
## Reusable Two-Stage Launch Vehicle and Earth–Moon Mission Architecture

### 1. Mission vision

Expand the existing VTVL project into a technically credible simulation of a reusable, two-stage launch vehicle inspired by the general architecture of SpaceX's Starship and Super Heavy system.

This is a hypothetical engineering system. It must not claim to reproduce SpaceX's proprietary vehicle specifications, software, control algorithms, or unpublished performance data.

The simulation shall eventually model two independently operating vehicles:

1. **First Stage — Super Heavy-inspired Booster:** A reusable launch booster responsible for lifting the upper stage, separating, returning autonomously and recovering through a launch-tower catching mechanism.
2. **Second Stage — Starship-inspired Spacecraft:** A reusable upper-stage spacecraft responsible for orbital insertion, Earth–Moon transportation, lunar orbital operations, Earth return and atmospheric recovery.

Both vehicles must have independent physical models, propulsion systems, flight computers, sensors, guidance, control and telemetry.

### 2. Complete mission sequence

The expanded mission shall be developed as a sequence of independently testable flight phases.

#### Mission A — Launch and stage separation

- Begin with the complete two-stage vehicle stacked vertically on the launch pad.
- Model structural and mechanical connections between the booster and spacecraft.
- Perform countdown, engine startup and ignition sequencing.
- Simulate liftoff and powered ascent using actual thrust, mass depletion, aerodynamic forces and gravity.
- Model the changing mass properties of the complete vehicle.
- Execute a configurable stage-separation event.
- Transfer the two vehicles into their respective independent flight-control systems.

#### Mission B — Autonomous booster recovery

After separation, the booster shall autonomously:

- Execute a configurable boostback manoeuvre.
- Navigate toward the designated recovery location.
- Model atmospheric entry, aerodynamic heating limitations and aerodynamic loads at an appropriate documented fidelity.
- Execute a controlled descent and landing burn.
- Estimate its position, velocity and attitude using simulated onboard sensors.
- Navigate toward a designated launch-tower recovery structure.
- Align with the recovery structure.
- Execute a controlled capture manoeuvre.

**Tower-capture system:**

Model a hypothetical mechanical catching system inspired by the Super Heavy launch-tower recovery concept.

Include:

- Tower geometry and coordinate frames.
- Catching-arm or mechanical-interface geometry.
- Vehicle alignment and relative-motion estimation.
- Capture approach guidance.
- Contact detection and event handling.
- Relative velocity and position limits.
- Structural contact constraints and simplified compliant interaction.
- Capture success, failed capture and abort conditions.
- Post-capture stability evaluation.

A successful capture must be determined by actual simulated relative position, velocity, orientation and mechanical constraints. Never declare capture simply because the booster reaches the tower.

#### Mission C — Spacecraft orbital insertion

Following separation, the upper-stage spacecraft shall:

- Continue powered ascent.
- Control its attitude and trajectory independently of the booster.
- Model engine throttling and shutdown.
- Reach a configurable target Earth orbit.
- Establish a stable orbital state using numerical orbital mechanics.
- Perform orbital coast operations.
- Calculate orbital position, velocity, altitude, eccentricity, inclination and orbital period.

#### Mission D — Earth-to-Moon transfer

Develop an Earth–Moon mission module.

The spacecraft shall:

- Calculate a transfer trajectory from its Earth orbit toward the Moon.
- Perform a configurable trans-lunar injection manoeuvre.
- Simulate the resulting trajectory using Earth and Moon gravitational models.
- Account for the relative positions and motion of Earth and Moon.
- Calculate trajectory corrections and manoeuvre requirements.
- Estimate the arrival conditions at the Moon.

Do not treat a lunar transfer as a simple straight-line animation.

Begin with a documented patched-conic approximation where appropriate. Progress toward higher-fidelity numerical integration with Earth–Moon gravitational interactions.

#### Mission E — Lunar approach and orbital operations

The spacecraft shall approach the Moon and support configurable mission profiles:

**Profile 1: Lunar flyby**
- Pass through the lunar vicinity.
- Calculate gravitational deflection.
- Evaluate the resulting trajectory.
- Return toward Earth or continue along a selected transfer.

**Profile 2: Lunar orbital insertion**
- Execute a lunar orbit insertion manoeuvre, or evaluate an explicitly modelled alternative capture trajectory.
- Establish a stable lunar orbit.
- Perform configurable orbital revolutions.
- Monitor orbital parameters and spacecraft attitude.
- Support orbital manoeuvres and trajectory corrections.
- Calculate departure conditions for the Earth-return mission.

Clearly distinguish a gravity-assist flyby from lunar orbit insertion. A flyby does not automatically create a bound lunar orbit.

#### Mission F — Lunar departure and Earth return

The spacecraft shall:

- Calculate a departure manoeuvre from lunar orbit.
- Execute a configurable trans-Earth injection manoeuvre.
- Simulate the return trajectory toward Earth.
- Account for Earth–Moon gravitational interactions.
- Perform trajectory corrections when required.
- Calculate Earth atmospheric entry conditions.
- Evaluate entry velocity, flight-path angle, attitude and heating-related constraints at the selected model fidelity.

The mission must not assume that returning toward Earth automatically guarantees successful atmospheric entry.

#### Mission G — Earth atmospheric recovery

Model the spacecraft's autonomous return and recovery.

Include:

- Atmospheric entry guidance.
- Aerodynamic forces and moments.
- Attitude control.
- Atmospheric deceleration.
- Configurable aerodynamic or other documented deceleration systems.
- Landing-site targeting.
- Terminal descent guidance.
- Engine relight and landing manoeuvres where appropriate.
- Landing-leg deployment and contact mechanics for a landing-on-legs configuration.

Also investigate a separate hypothetical tower-capture recovery architecture for the spacecraft.

Do not represent spacecraft tower capture as an existing operational SpaceX Starship recovery capability. Treat it as an independent engineering concept requiring its own feasibility assessment and requirements.

### 3. New engineering domains required

The expanded architecture requires additional research and requirements for:

- Multi-stage launch vehicle modelling.
- Coupled and separated vehicle dynamics.
- Structural and stage-separation modelling.
- Booster return and recovery guidance.
- Orbital mechanics and astrodynamics.
- Earth and Moon gravitational models.
- Earth–Moon coordinate systems and reference frames.
- Orbital propagation and trajectory determination.
- Lambert transfer calculations.
- Trans-lunar injection and trans-Earth injection.
- Lunar flyby and orbit insertion.
- Three-body dynamics and restricted three-body problem.
- Spacecraft attitude and orbital navigation.
- Deep-space navigation and state estimation.
- Long-duration autonomous mission management.
- Atmospheric entry and recovery.
- Tower capture and mechanical contact modelling.
- Multi-vehicle telemetry and mission coordination.

Each new domain must have its own equations, assumptions, units, interfaces, tests, validation methods and documented limitations.

### 4. Simulation architecture

The expanded system shall have separate simulation entities for:

- Launch vehicle stack.
- First-stage booster.
- Second-stage spacecraft.
- Earth.
- Moon.
- Launch pad.
- Booster recovery tower.
- Spacecraft landing site or recovery structure.

The simulation executive shall coordinate the mission while preserving independent vehicle dynamics and flight-control systems.

The flight computers must not directly access simulation ground truth during normal operation. They must operate using their configured sensor and navigation interfaces.

All trajectories, manoeuvres, separation events, orbital operations, landing decisions and recovery events must be generated by executable physical models and algorithms.

### 5. Physics and numerical fidelity

Develop a model-fidelity hierarchy.

Start with computationally practical models that can be tested independently. Progress to more detailed models only when the underlying assumptions and verification evidence justify them.

The orbital simulation must distinguish:

- Position and velocity in inertial and body frames.
- Orbital state and spacecraft attitude.
- Gravitational acceleration.
- Propulsive manoeuvres.
- Atmospheric forces.
- Reference-frame transformations.
- Numerical integration error.

Rendering must never determine physical motion.

### 6. Verification and validation

Add a dedicated verification programme for the expanded mission.

At minimum, independently test:

- Stage separation and mass conservation.
- Booster return trajectory.
- Booster recovery guidance.
- Tower capture geometry and relative velocity.
- Earth orbital propagation.
- Orbital energy and angular momentum behaviour under suitable idealised assumptions.
- Transfer trajectory calculations.
- Lunar flyby trajectories.
- Lunar orbit insertion.
- Lunar orbital propagation.
- Earth-return trajectories.
- Atmospheric entry models.
- Spacecraft landing and recovery.
- Mission state transitions.
- Multi-vehicle timing and telemetry.

Compare suitable results against analytical solutions, authoritative published references and independently implemented models.

A visually successful mission is not evidence of physical accuracy.

### 7. Project planning and implementation constraints

Do not immediately attempt to implement the entire Earth–Moon mission.

First conduct an architecture and requirements audit of the existing VTVL specification.

Deliver:

1. Expanded Mission Concept of Operations.
2. Two-Stage Vehicle Architecture.
3. Booster Recovery Architecture.
4. Spacecraft Earth–Moon Mission Architecture.
5. Orbital Mechanics Research Plan.
6. Earth–Moon Gravitational Model Plan.
7. Stage Separation and Multi-Vehicle Dynamics Specification.
8. Tower Capture Engineering Specification.
9. Atmospheric Entry and Recovery Specification.
10. Updated System Requirements Specification.
11. Updated Requirements Traceability Matrix.
12. Updated Verification and Validation Plan.
13. Revised Development Roadmap with dependencies and realistic milestones.

Keep the existing VTVL-H1 short-hop mission as the foundational test vehicle and mission. Treat the complete Earth–Moon reusable launch architecture as a major expansion, not a replacement for the validated baseline.

### 8. December 2026 objective

By 31 December 2026, prioritise a genuinely executable and tested foundation:

- A working baseline VTVL simulation.
- A documented vehicle model.
- Verified foundational physics and numerical methods.
- An initial autonomous landing controller.
- A credible two-stage architecture and mission design.
- An initial orbital mechanics module if the baseline milestones permit it.
- A reproducible engineering demonstration and technical documentation.

The complete Earth–Moon mission is a longer-term development objective. Do not claim it is complete unless its individual mission phases have been implemented and tested.

**Final engineering principle:** Build a system that earns its complexity. Every manoeuvre must have a mathematical basis, every control action must originate from an algorithm, and every claimed capability must have test evidence.
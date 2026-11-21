# Phase 3 walkthrough: air and a real engine

## 1. The problem

Phase 2 flew in a vacuum with a perfect engine: full thrust the instant it was commanded,
gone the instant it was cut. Real vehicles fly through air that pushes back on the nozzle and
on the body, and real engines take time to start, to throttle and to stop. A landing
controller tuned on the perfect engine would fail on a real one, so these effects come
before any guidance.

## 2. The physics

**The atmosphere.** Air pressure at a height is the weight of the air above it. Combined with
the ideal gas law and a known temperature profile, this gives pressure and density at any
altitude. The U.S. Standard Atmosphere 1976 fixes that profile: temperature changes linearly
(or stays constant) within seven layers up to 86 km.

**Pressure thrust.** A nozzle's exhaust leaves at the exit pressure, while the outside air
presses on the exit area. Thrust is momentum thrust minus `p_air × A_exit`. At sea level that
costs VTVL-H1 6.1 kN of its 62.6 kN. Near sea level at very low throttle the subtraction would
go negative, which is unphysical (the nozzle flow would separate). The model clamps thrust at
zero instead and says so.

**Engine dynamics.** Propellant valves and turbopumps cannot change flow instantly. The model
has three effects: a start delay (0.5 s from command to ignition), a maximum rate of change of
throttle (0.5 per second), and a first-order lag (time constant 0.15 s) for small changes.

**Drag.** Air resists motion with a force proportional to density × speed² × a drag
coefficient that depends on Mach number. It rises sharply near Mach 1. VTVL-H1's table is a
labelled placeholder: plausible shape, no real data.

## 3. The mathematics

Throttle `eta` becomes part of the state: y = (r, v, m, eta), with

    d eta/dt = clamp((target − eta)/tau, −slew, +slew)

Starting from zero with target 1: the rate is capped at 0.5/s until (1 − eta)/0.15 drops to
0.5, i.e. eta = 0.925. After that it approaches 1 exponentially. V-10 checks the simulated
throttle against this exact piecewise answer to 1e-8.

V-08 drops the vehicle in constant air with constant C_D. The exact solution is
v = −v_t tanh(g t / v_t), with terminal speed v_t = sqrt(2 m g / (ρ C_D S)). The simulator
matches it to 1e-8 m/s over 300 s.

## 4. Software design

- `src/world/atmosphere.hpp`, `engine.hpp`, `aero.hpp`: pure functions of their inputs, no
  hidden state. Easy to test alone.
- `point_mass.hpp`: one `evaluate_forces` function used by both the derivative and the pad
  check, so they can never disagree.
- The executive gained an **engine sequencer**: a small state machine (Off → Starting →
  Running → ShuttingDown → Off) that runs once per tick and emits events.
- Scenario files choose `atmosphere_model` and `engine_model.dynamics`. Verification cases
  with analytic answers keep vacuum and the ideal engine.

## 5. Implementation notes

Every new number lives in `h1.toml` or the scenario file, with its meaning in a comment. The
CSV telemetry gained throttle target, engine mode, pressure, density, Mach, dynamic pressure
and drag, so plots can show *why* the vehicle moved.

## 6. Testing

- V-07 compares the atmosphere with the published layer-base values, and checks that each
  layer's equations reach the next layer's stored pressure.
- V-08 and V-10 compare against exact solutions.
- V-03 is repeated with the lagging engine in vacuum: Tsiolkovsky must still hold, for any
  throttle history. It does, to 1e-9.
- The Python reference now models all of Phase 3 independently, including its own
  atmosphere. Agreement: 5 micrometres in position over a 950 m flight.
- Five deliberate bugs were injected; every one made a test fail.

## 7. Interpretation

The validation tolerance had to be loosened from 1 µm to 20 µm, and the reason matters. RK4 is
very accurate when the equations are smooth. The throttle's switch from rate-limited to
exponential, and the thrust clamp at zero, are corners. In the one step that contains a
corner, RK4 is much less accurate. We proved that is the source by halving the step: the
error fell from 5.2 µm to 0.34 µm. A difference that shrinks with the step size is integration
error. A difference that does not shrink is a modelling bug.

The hop now lifts off 1.45 s after ignition, not at ignition, because thrust needs that long
to exceed weight. That delay is exactly the kind of effect a landing burn must anticipate.
Running 6.6x slower than Phase 2 is the price of the atmosphere; it still runs about
3,400x faster than real time.

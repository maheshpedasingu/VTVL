# Phase 2 walkthrough: the first simulator

## 1. The problem

Phase 1 gave us correct maths. Phase 2 turns it into a simulator: something that takes a
scenario (vehicle, start state, flight program) and produces a trajectory. It has to do that
deterministically, reproducibly, and without the flight software ever reading the true state
directly.

## 2. The physics

A rocket is a body whose mass changes because it throws mass away. Newton's second law in the
form F = d(mv)/dt, applied to the rocket alone, is **wrong**: it ignores the momentum the
exhaust carries. The correct form treats the rocket as a control volume. All the exhaust's
momentum appears as the thrust force, so

    m dv/dt = F_thrust + m g

There is no extra "v dm/dt" term. We tested that claim by adding the wrong term on purpose:
V-03 (Tsiolkovsky) failed immediately.

## 3. The mathematics

State y = (r, v, m). Derivative: (v, F/m + g, −ṁ). RK4 advances it by one tick. Two things
happen *inside* a tick and must be located precisely, not rounded to the tick:

- **Flameout.** Mass falls linearly, so the exact moment is (m − m_empty)/ṁ. Split the step there.
- **Ground contact.** z crosses zero. Halve the step repeatedly (bisection) until the crossing
  is bracketed to 1 ns.

## 4. The software design

```
scenario.toml --> load_scenario --> Scenario --+
                                               v
   +------------------- run_simulation (one loop, integer ticks) -------------------+
   |  every 10 ticks:  ideal sensor --SensorPacket--> flight software               |
   |                   flight software --ActuatorCommand--> validate_command        |
   |  every tick:      engine(command) -> pad check -> telemetry -> RK4 + events    |
   +--------------------------------------------------------------------------------+
                                               v
                               telemetry.csv + run.json
```

- `src/fsw` can include only `core/` and `interfaces/`. Test V-14 reads the source files and
  fails the build's tests if that rule is broken.
- The only sensor is "ideal": it copies the truth. It is allowed only when the scenario says
  `truth_access = true`, and that flag is written into every `run.json`. Nobody can mistake
  Phase 2 results for sensor-based flight.
- Time is an integer count of ticks, and t = tick × tick_us / 1e6 is computed fresh every time.
  Adding 0.001 s a million times does not give exactly 1000 s in floating point; the integer
  clock does.

## 5. Where to look

| Concept | File |
| --- | --- |
| Equations of motion | `src/world/point_mass.hpp` |
| Engine | `src/world/engine.hpp` |
| Executive loop, events | `src/sim/executive.cpp` |
| Scenario reader | `src/sim/toml_subset.cpp`, `src/sim/scenario.cpp` |
| Flight program | `src/fsw/open_loop_hop.cpp` |
| Command validation | `src/fsw/command_validation.hpp` |

## 6. How it is tested

| Test | What it proves |
| --- | --- |
| V-01, V-02 | Free fall and 3D projectile match exact formulas to 1e-9 m |
| V-03 | Rocket equation (Tsiolkovsky) to 1e-6, exact mass, exact flameout time |
| V-12 | RK4 is really fourth-order inside the simulator (error ÷16 per halving) |
| V-13 | Two runs produce byte-identical files |
| V-14 | Flight software cannot see the simulated world |
| Python validation | An independent implementation (tomllib + SciPy DOP853) agrees to ~2e-9 m |
| TOML cross-check | The C++ reader reads every value exactly as Python's tomllib does |
| Mutation checks | A forbidden include, the wrong rocket equation, coarse event location, and g = 9.81 were each injected once and each was caught |

## 7. Reading a run

`hop_open_loop`: an 18 s burn at full throttle, then a coast. Apogee is 1,735 m and ground
contact comes at 49.9 s at 184 m/s. That impact speed is not a bug. Nothing tries to land yet.
Plot it with `python scripts/plot_run.py <run_dir>` and check by hand:

- the mass drops by exactly 22 kg/s × 18 s = 396 kg;
- the velocity slope at burnout jumps by thrust/m ≈ 62.6 kN / 3624 kg ≈ 17.3 m/s².

## Try it yourself

1. Change `burn_duration_s` to 25 and predict whether apogee goes above 2,000 m before you run it.
2. Set `truth_access = false` and run. Read the error message: why is refusing better than
   running?
3. Add a typo like `throtle = 0.5` under `[flight_program]`. What happens, and why is that
   better than silently ignoring it?
4. Set `tick_us = 1000000` (1 s steps) and compare the apogee with the 1 ms run. How big is
   the difference, and does it match an RK4 error of order h⁴?

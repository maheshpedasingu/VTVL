# Phase 8b walkthrough: checking the conditions

## 1. The problem

The Phase 8a decisions were accepted with conditions: show how much the result depends on a
made-up drag coefficient, check the engine and propellant numbers independently, make the
ground see the whole vehicle (not just its feet and nose tip), and prove the wind can be
reproduced. Above all, keep "the code does what the model says" (software tests) apart from
"the model matches reality" (physical validation, which this project cannot do: the vehicle is
hypothetical).

## 2. What the checks found

- **A real bug.** The turbulence was meant to change every millisecond, but the line that
  advanced it sat in a branch that only runs after the engine runs out of propellant. So every
  Phase 8a wind flight had one random, constant wind offset instead of turbulence. Writing a
  test that compares the size of the millisecond-to-millisecond changes with the formula found
  it at once. Lesson: test that a random process *moves* at the expected rate, not only that
  its long-run statistics are right in isolation.
- **A small control shortfall.** With the engine kept lit, guidance tilts the thrust to steer
  and raises the throttle by 1/cos(tilt) so the upward push stays the same. It used the tilt it
  *asked for*; for a few seconds after cutoff the vehicle is still turning, so the push was
  2 % short. Using the tilt the navigation *estimates* fixes it (proposal P8-05).
- **A design question.** The nozzle hangs 0.2 m above the feet, but the legs can compress
  0.35 m. A hard landing would hit the nozzle before the legs bottom out.

## 3. The mathematics

- Lowest point of a cylinder or cone tilted by an angle: on each circular rim, the lowest point
  is r sin(tilt) below the rim's centre. Along the cone that is a straight line, so the lowest
  point of the whole cone is on one of its two rims: two formulas instead of a search.
- Propellant from thrust: the engine model says T = mdot Isp g0 - p A_e, so the propellant
  flow can be recomputed from the logged thrust and pressure and integrated, without using the
  simulator's own mass bookkeeping.
- Sensitivity: the side wind force grows with C_dc x W^2, so doubling the coefficient is like
  multiplying the wind by 1.4. The 6 m/s landing survives that; the 9 m/s landing does not.

## 4. Software design

- `world/landing_gear.hpp`: collision frusta, `lowest_structure_z`, `geometry_reach`.
- `sim/executive.cpp`: a second event, `structure_strike`, while standing on the legs; the
  turbulence is advanced once per tick.
- `python/vtvl/flight_budget.py`: engine and propellant checks computed from telemetry.

## 5. Testing strategy

New C++ tests (`test_phase8_conditions.cpp`) for the geometry against brute-force sampling,
crashes on the nose rim and on the nozzle, reproducibility; new Python tests
(`test_phase8_conditions.py`) for turbulence stepping, the propellant budget and the C_dc
sensitivity. Each new test was checked by breaking the code on purpose (six mutations, all
caught).

## 6. Results

Still air 30/30, 6 m/s 20/20, 9 m/s 20/20, 12 m/s 0/20. Extra propellant with the engine lit:
123 kg (8a said 125). 6 m/s holds with C_dc from 0.4 to 1.6; 9 m/s fails at 1.2 and above.

## 7. What remains

No engine thermal model (only burn-time proxies); the nozzle clearance question; and no
physical validation of any coefficient.

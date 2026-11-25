# Phase 18 walkthrough: flying the sized rocket to orbit

## 1. Run it

```powershell
cd python
python -m vtvl.ascent        # Python reference: solves the ascent (about 40 s)
cd ..
# The C++ program, with the vehicle from the sizing tool's file (the Python wrapper builds the
# arguments; the program has no built-in vehicle):
python -c "import sys; sys.path.insert(0,'python'); from vtvl import ascent as A; print(' '.join(A.cpp_args(A.vehicle_from_file(), log='ascent.csv')))"
build\windows-msvc\Release\vtvl_orbit.exe <paste the arguments printed above>
```

The program prints a JSON summary. `--log FILE` writes the flight as CSV, once a second and at
each phase change: altitude, speeds, flight-path angle, mass, throttle, thrust, acceleration,
dynamic pressure, Mach and Isp.

## 2. What it does

Phase 17 sized the rocket on paper. It assumed 1,600 m/s would be lost to gravity, air and
steering, and that the booster's engines averaged 325.5 s of Isp. Phase 18 flies the rocket to
check those assumptions:
- **Thrust:** the booster lifts off at 1.4 times its weight. Its engines get more efficient as the
  air thins, from 311 s on the pad to 340 s at staging.
- **Throttle:** it throttles back late in the burn so nobody aboard feels more than 4 g.
- **Path:** it rises straight up, tips over 3.16 degrees, then lets gravity bend the path over
  while the thrust follows the airflow.
- **Staging:** at 157 s and 73 km the booster drops away, keeping its 99 t of landing propellant.
- **Spacecraft:** it steers to a 200 km circular orbit at 28.5 degrees, with its pitch angle
  changing smoothly. Its steering is found by solving for the exact orbit.

## 3. The answer

- **Propellant:** the spacecraft reaches orbit with 9.26 t of propellant beyond its 3.3 t landing
  reserve, so the sized rocket works.
- **Losses:** the flight loses 1,488 m/s, not 1,600, so the sizing was about 7 % cautious.
- **Max-q:** the air pushes hardest, at 38.6 kPa, at 64 s, just above the speed of sound.
- **Weakest case:** a weaker booster (1.3 times its weight) loses 1,618 m/s but still makes orbit
  with 3.4 t to spare.

The drag numbers are still placeholders, because the rocket has no shape yet. Changing the drag
coefficient from 0.3 to 0.8 moves the margin by only about ±1.5 t: drag matters little for a
rocket this heavy.

## 4. How we know it's right

- **Two programs:** the C++ program and a separately written Python program fly the same rocket
  with the same steering. They agree to 3 cm in orbit and to within a gram of propellant.
- **Same answer, different methods:** each finds the best steering its own way, and they land on
  the same answer.
- **Bugs get caught:** six deliberate bugs were put into the C++ (wrong engine efficiency, drag
  the wrong way, no throttle limit, and others). The tests caught every one.
- **A missing program fails:** if the C++ program is missing or out of date, these tests fail
  rather than quietly skipping.

## 5. After your review (Phase 18b)

- **Staging, step by step:**
  1. The booster's engines stop (MECO).
  2. Springs push the stages apart at 1 m/s.
  3. The spacecraft lights only when they are 2 m apart and the air is thin enough (under 1 kPa).

  Nominally that's at 3 s, with 3.07 m between them. If the conditions aren't met within 10 s,
  the flight fails: the engine is never lit just because the clock says so.
- **Throttle:** the engines can't throttle below 40% (a placeholder until there's engine data).
  The booster only needs to go down to 79%, so this doesn't bind. Set the minimum to 80% and the
  4 g limit can't be held; the program says so instead of hiding it.
- **Kick angle:** the program tries kick angles from 1 to 10 degrees and lists every one it tried:
  - 1 to 2 degrees: the steering can't be solved;
  - 4 to 6.5 degrees: the stages separate too low, in air too thick to light;
  - 7 degrees and up: the booster flies into the ground.

  It picks the best of the ones that work: 3.16 degrees, leaving 9.27 t spare.
- **Three gates:**
  - AV-1: did it reach the orbit?
  - AV-2: did it stay within every limit and keep its reserve?
  - AV-3: do the losses add up, and are they within what the sizing assumed?

  Each has numbers to meet and tests behind it. The phase only counts as verified when they pass
  in both programs and the full test run passes on your laptop and on GitHub.

## 6. Phase 18c: what the approved specification added

- **What "passed" means:** every result now says exactly what passed.
  - Each of the three gates has its numbers.
  - AV-2 lists eight separate checks (C1 to C8), from the 4 g limit to "no ground contact".
  - The losses are compared with the sizing's 1,600 m/s and reported as WITHIN or EXCEEDS. That's
    a finding to look at, not a failure: the simulation is never bent to meet it.
- **Why a flight ended:** every flight says why it ended, in one word (CUTOFF, GROUND_IMPACT,
  STEP_LIMIT_EXCEEDED, and so on), with where and when, and how much computing it took.
- **The ground:** the ground is now found precisely, even between two log samples. It is checked
  from the end of the vertical rise (not on the pad), and never in a landing.
- **One scenario file:** `config/ascent/expansion_ascent.toml` is the only place the scenario
  lives.
  - Python refuses it if anything is missing, misspelled, in the wrong unit, out of range or
    inconsistent.
  - The C++ program refuses to run unless it's given every value, and checks them again itself.
  - Both work out a fingerprint (SHA-256) of the exact settings flown, and the tests check that the
    two fingerprints match.
- **Unchanged result:** the nominal answer didn't change at all: the same kick, the same 9.27 t, to
  the last digit.

## 7. Check list (please run once)

- Rebuild with CMake. There's a new C++ file, `src/orbit/ascent.cpp`.
- `ctest --preset windows-msvc-release` (all labels) and `cd python; python -m pytest --full; cd ..`.

# Phase 15 walkthrough: coming home through the air

## 1. Run it

```powershell
$o = ".\build\windows-msvc\Release\vtvl_orbit.exe"
& $o corridor 11000                 # lunar-return corridor, placeholder vehicle
& $o corridor 11000 --ld 0.4        # more lift: a wider corridor
& $o entry 11000 -7.0 0             # one entry: full lift up at -7 deg (peak g, heating)
& $o freereturn 2027 1 10 0 0 0     # the free return now ends with "accepted": true or false
```

## 2. The corridor

Coming back from the Moon at 11 km/s, the capsule has to hit the atmosphere at the right angle:
- **Too shallow:** it bounces off, skips back into space and misses its landing.
- **Too steep:** it decelerates too hard for the people or the structure.

The corridor is the range in between. For the placeholder capsule it runs from about −7.1° to
−4.8°, only 2.3° wide.

How the edges are found:
- **Shallow edge:** the capsule flies with its lift pointing down, the hardest it can push into the
  atmosphere. The shallowest angle at which it still stays in is the edge.
- **Steep edge:** the lift points up, the gentlest the capsule can make it. The angle at which the
  peak deceleration reaches 10 g is the edge.

Anything inside can be flown by turning the lift during entry. That's the guidance, which comes
later.

## 3. Heating

Heating uses the Sutton–Graves formula from a 1971 NASA report: heat flux grows with the square
root of air density and the cube of speed. It's an indicator, not a model of the heat shield. At
lunar speed the glowing air radiates heat too, and that isn't included; every result says so.

## 4. What the tests found

- **A wrong constant:** I had typed 2√101325 as 317.317 instead of 318.316, which made heating
  0.3 % too high. The test comparing with the report's constant caught it.
- **Two bugs the C++ tests missed at first:** the air turning the wrong way, and a skip-out being
  declared 50 km too high. Python caught both, and two C++ tests were added.

## 5. Check list (please run once)

- `ctest --preset windows-msvc-release`: 9 more tests than before, all passing.
- `cd python; python -m pytest -q --runslow; cd ..`: 6 more tests (177 in all). The corridor
  root-finding check takes about 2 minutes.
- `corridor 11000` gives about −7.12 to −4.83; the free return says `"accepted": true`.

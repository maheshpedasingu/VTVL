# Phase 12b walkthrough: going somewhere, and the Moon's pull

## 1. Run it

```powershell
$o = ".\build\windows-msvc\Release\vtvl_orbit.exe"
& $o hohmann 6778137 42164000                       # LEO to GEO: two burns and the time
& $o lambert 6778137 0 0 -10000000 17320508 1000000 18000   # which velocity gets me there in 5 h?
& $o lagrange 0.012150583916324807                  # the Earth–Moon Lagrange points
& $o cr3bp 0.012150583916324807 1e-12 1e-12 0.5 0 0 0 0.5 0 6.28
```

## 2. Hohmann: the cheapest way up (between circles)

Push forward once at the low orbit, coast half an ellipse, push forward again at the top. The test
does exactly that with the propagator from 12a and checks the spacecraft ends up on a circle at the
target radius, in the plane it started in.

## 3. Lambert: "be there at that time"

Given two positions and a flight time, which orbit joins them? There are always two candidates (go
the short way round or the long way), and for long times more (go round several times first).
The solver gives the zero-revolution one in the direction you ask for. The test that caught two
deliberate bugs: the Python check accepted an arc that arrived on time but went the *other way
round*, which is a valid answer to a different question. It now also checks the direction.

## 4. The three-body problem, simplified

Put Earth and Moon on circles about their common centre and watch from a frame that turns with
them. Then a spacecraft has one conserved quantity, the Jacobi constant, which decides where it
can ever go. Five points are balanced: L1 between Earth and Moon, L2 behind the Moon, L3 opposite,
L4 and L5 leading and trailing the Moon by 60 degrees. These shape every Earth–Moon trajectory the
later phases will fly.

## 5. Check list (please run once)

- `ctest --preset windows-msvc-release`: 10 more tests than 12a, all passing.
- `cd python; python -m pytest -q --runslow; cd ..`: 4 more tests in `test_orbit.py`.
- The commands in section 1 print numbers; L1 near 0.8369, L2 near 1.1557.

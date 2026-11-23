# Phase 12 walkthrough: the first orbit

The hop never leaves the ground's flat-Earth world. The expansion missions do, so Phase 12 builds
the orbital toolkit they need, as its own library (`src/orbit/`), without touching the hop (E1).

## 1. Run it

```powershell
.\build\windows-msvc\Release\vtvl_orbit.exe elements 6778137 0 0 0 7668.558 1000
.\build\windows-msvc\Release\vtvl_orbit.exe propagate j2 1e-12 1e-9 6778137 0 0 0 7668.558 0 0 5553.6 86400
cd python; python -m vtvl.orbit; cd ..
```

The first prints the orbit's elements (a, e, i, ...); the second the state after one orbit and
after one day with J2; the third compares LEO and GTO drift rates.

## 2. Five pieces

| File | What it does |
| --- | --- |
| `elements` | position and velocity <-> the six classical elements, including the awkward circular and equatorial cases |
| `kepler` | the exact answer for a lone point-mass Earth, at any time, by one equation solved with Newton's method |
| `dop853` | an adaptive integrator: big steps where nothing happens, small ones near perigee |
| `propagator` | gravity (point mass, or with J2, the Earth's equatorial bulge) fed to the integrator |
| `frames` | inertial <-> Earth-fixed, and latitude/longitude/height on the WGS 84 ellipsoid |

## 3. Why two propagators?

Kepler is exact but only for a perfect sphere. The integrator handles any force, but it is only
as good as its tolerance. So the integrator is checked against Kepler with J2 switched off (5 cm
after ten LEO orbits), and then trusted with J2 on, where no exact answer exists, by what must stay
constant (energy, the polar part of angular momentum) and by what textbook theory says the orbit
plane must do: at 51.6 deg it swings west about 5 deg a day.

## 4. Why copy SciPy's step control?

Because then two independent programs, one in C++ and one in Python, should take the *same steps*.
They do: equal function-evaluation counts in 11 of 12 runs, and positions within 8 micrometres after
a day. Any bug in either one breaks that coincidence, which is a much sharper test than "close".

## 5. What a test found

The first Stumpff-function version switched from series to closed form at |psi| = 1e-6. A test that
compared the values just either side of the switch failed: 1 - cos(x) for x = 0.001 throws away
about five significant digits. The switch moved to 0.1, and c2 now uses 2 sin^2(x/2), which never
subtracts nearly equal numbers.

## 6. Check list (please run once)

- `ctest --preset windows-msvc-release`: 14 more tests than before, all passing.
- `cd python; python -m pytest -q --runslow; cd ..`: 6 new tests in `test_orbit.py`.
- The three commands in section 1 run and print numbers.

# Phase 14 walkthrough: the real Moon (and the Sun)

## 1. Run it

```powershell
$o = ".\build\windows-msvc\Release\vtvl_orbit.exe"
$m = "data\ephemeris\horizons_moon_geocentric_2026-11_2027-12_2h.txt"
$s = "data\ephemeris\horizons_sun_geocentric_2026-11_2027-12_12h.txt"
& $o ephemeris $m 852811269.184                       # the Moon at TLI time, from JPL
& $o freereturn 2027 1 10 0 0 0 --g3 $m $s            # the free return with the real Moon and Sun
```

## 2. Where the numbers come from

JPL's Horizons system gives the Moon's and the Sun's positions from DE441, the same ephemeris
missions are flown with. You downloaded two tables: the Moon every 2 hours and the Sun every 12
hours, from November 2026 to the end of 2027. They live in `data/ephemeris/`, with their SHA-256
fingerprints, so any change to them is caught.

## 3. Between the rows

The tables give position and velocity at each row. Between rows the program fits a cubic that
matches both ends, a Hermite curve. To check its error, every other row is left out and predicted
from the others: the Moon comes out within 4 m at a 4-hour gap. Halving the gap divides the error
by 16, so at the real 2-hour step it is about a quarter of a metre.

## 4. The surprise

The analytic Moon from Phase 12c was 0.5° to 4° off, which sounded harmless. But the Phase 13
free return, flown with the real Moon, **passes 946 km below the lunar surface**: it hits the
Moon. A flyby 250 km up leaves only a few hundred km of margin, and the analytic Moon's error is
thousands. Redesigned with the real Moon and Sun, the burn changes by less than 1 m/s and
everything closes again. That is why every result says which Moon it used.

## 5. Check list (please run once)

- `ctest --preset windows-msvc-release`: 7 more tests than Phase 13, all passing.
- `cd python; python -m pytest -q --runslow; cd ..`: 3 more tests (166 in all), including the
  hash check of the two tables.
- The G3 free return prints `"gravity": "G3"` and DE441 for the Moon and Sun.

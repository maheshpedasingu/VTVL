# Phase 12c walkthrough: what time is it, and where is the Moon?

## 1. Run it

```powershell
$o = ".\build\windows-msvc\Release\vtvl_orbit.exe"
& $o time 2026 11 23 17 30 0              # UTC in: TT seconds since J2000, Earth rotation angle
& $o moon 848700000                       # the analytic Moon then (ECI, metres)
& $o propagate earthmoon:848727069.184 1e-12 1e-9 42164000 0 0 0 3074.66 0 0 86400
```

## 2. Why three clocks?

- **UTC** is what clocks on the wall show. It stays within a second of the Earth's rotation by
  occasionally adding a leap second (27 so far, the last at the end of 2016).
- **TAI** is atomic time with no leap seconds. Today TAI − UTC = 37 s.
- **TT** = TAI + 32.184 s is the smooth time the equations of motion use. The Moon's position
  needs TDB, which differs from TT by less than 2 ms, so at this fidelity they are treated as equal.

Getting this wrong by a minute moves the Moon by about 60 km. Leaving out the leap seconds would put
it off by 37 s of motion. The tests step through the 2016 leap second one second at a time.

## 3. The Moon as a turning ellipse

JPL publishes a "mean" ellipse for the Moon: its size, shape and tilt, plus how fast the tilt
turns (once every 18.6 years) and how fast the ellipse turns within its plane. Our Moon follows that
ellipse. It is honest about being approximate: compared with JPL's real ephemeris it is off by 0.5°
to 3° (4,000 to 19,000 km). Every output that uses it is labelled ANALYTIC.

## 4. A check from the sky

Every 18.6 years the Moon swings unusually far north and south, to 28.6° declination, as it did
in 2006 and again in 2025. Halfway between, in 2015, it stayed within about 18°. Our analytic Moon
reproduces both. That checks the epoch, the direction of the tilt's turning and the
ecliptic-to-equator rotation all at once, using an event anyone can look up.

## 5. Check list (please run once)

- `ctest --preset windows-msvc-release`: 10 more tests than 12b, all passing.
- `cd python; python -m pytest -q --runslow; cd ..`: 3 more tests in `test_orbit.py` (161 in all).
- The three commands in section 1 print numbers; the Moon output says ANALYTIC.

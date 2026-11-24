# Vendored JPL ephemeris tables (decision F3)

| File | Body | Step | Records |
| --- | --- | --- | --- |
| `horizons_moon_geocentric_2026-11_2027-12_2h.txt` | Moon (301) | 2 h | 5113 |
| `horizons_sun_geocentric_2026-11_2027-12_12h.txt` | Sun (10) | 12 h | 853 |

**Source:** NASA/JPL Horizons API 1.2, ephemeris **DE441** (named in each header), retrieved
2026-11-23 UTC (header stamp "Mon Nov 23 21:13 2026 Pasadena").

**Content:** geometric states of the body relative to the Earth's body centre (500@399), ICRF,
TDB, km and km/s, from 2026-11-01 00:00 TDB to 2028-01-01 00:00 TDB. GM values are read from the
headers: Moon 4902.800066 km^3/s^2, Sun 132712440041.93938 km^3/s^2.

**Integrity:** SHA-256 in `SHA256SUMS`, checked by `python/tests/test_orbit.py`. `.gitattributes`
keeps the files byte for byte (no line-ending conversion).

**Request used** (PowerShell, from the repository root):

```powershell
$base = "https://ssd.jpl.nasa.gov/api/horizons.api?format=text&CENTER=500@399&EPHEM_TYPE=VECTORS&REF_PLANE=FRAME&REF_SYSTEM=ICRF&VEC_TABLE=2&VEC_CORR=NONE&OUT_UNITS=KM-S&CSV_FORMAT=YES&TIME_TYPE=TDB&OBJ_DATA=YES&START_TIME=2026-11-01&STOP_TIME=2028-01-01"
Invoke-WebRequest -Uri "$base&COMMAND=301&STEP_SIZE=2h"  -OutFile data\ephemeris\horizons_moon_geocentric_2026-11_2027-12_2h.txt
Invoke-WebRequest -Uri "$base&COMMAND=10&STEP_SIZE=12h"  -OutFile data\ephemeris\horizons_sun_geocentric_2026-11_2027-12_12h.txt
```

A table for another period is made the same way. Re-running the request later can give
slightly different bytes, for example a different header time stamp or Earth-orientation file. So
a new download is a new file, with a new hash and a new DECISIONS entry. The recorded file is
never silently replaced.

**Use:** gravity level G3 (`src/orbit/ephemeris.hpp`, `propagator.hpp`), and
`vtvl_orbit freereturn ... --g3 MOON_FILE SUN_FILE`.
Outside 2026-11-01 to 2028-01-01 the tables refuse; they do not extrapolate.

# Phase 10a walkthrough: a file for the viewer

## 1. Why a new file

The viewer of Phase 10b will draw the vehicle flying. It needs, at each moment, where the vehicle
is, which way it points, how hard the engine pushes, where the nozzle points, and how far each leg
is compressed; plus the shape of the vehicle and the list of events. Most of that is already in
`telemetry.csv`, but spread over 56 columns, without the shape, and with only the *largest* leg
compression. So the simulator now writes one more file per run, `replay.json`, made for the viewer.

## 2. JSON, and why "version 1"

JSON is plain text that every browser reads natively (`JSON.parse`). The file starts with
`"schema": "vtvl-replay", "version": 1`. If the format ever changes, the version goes up, and an old
viewer refuses a file it does not understand instead of drawing nonsense. The tests check that the
reader rejects a wrong schema, a wrong version, a missing quantity, a short array, and time going
backwards.

The numbers are stored as columns (`"z_m": [0.66, 0.66, ...]`), one array per quantity. That is
compact and lets the viewer find "the sample just before time t" with a binary search on `t_s`.

## 3. Trust, but check

The replay file repeats numbers the simulator already logs, so the tests compare them: every array
must equal the matching `telemetry.csv` column *exactly*, the shape must equal the vehicle file,
and the events must equal `run.json`. Equality to the last digit works because both files write 17
significant digits, enough to recreate a double bit for bit. (One test failed at first: the tilt
was computed as `x * 180 / pi` in one place and `x * (180 / pi)` in the other, which can differ in
the last bit. Floating-point arithmetic is not associative.)

## 4. The viewer may only interpolate

The simulator logs 50 samples per second; the screen draws 60 frames per second, so most frames
fall between two samples. The viewer blends the two samples around that moment:

- position: a straight-line blend, `p = p_i + u (p_i+1 - p_i)`;
- attitude: **slerp**, the blend of two rotations along the shortest arc between them. A
  straight-line blend of quaternions would not stay a unit quaternion (it would shrink the
  vehicle) and would turn at an uneven rate.

That is all it may compute. It never integrates motion, so it can only show what was simulated.

## 5. From East-North-Up to Three.js

The simulator uses East-North-Up with z up; Three.js uses y up. The map
`three = (East, Up, -North)` keeps the axes right-handed (its determinant is +1), so it is a pure
rotation, and an attitude quaternion maps with the same shuffle: `(w, x, z, -y)`. The test checks
it the way you would by hand: a vehicle tilted 5 deg toward North must lean toward -z in Three.js.

## 6. Try it

```powershell
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing.toml --out runs\gl
cd python; python -c "from vtvl import replay; r = replay.load('../runs/gl'); print(r.meta['samples'], r.meta['touchdown'])"; cd ..
```

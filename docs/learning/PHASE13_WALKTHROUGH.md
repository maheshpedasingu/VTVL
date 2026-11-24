# Phase 13 walkthrough: around the Moon and home without a second burn

## 1. Run it

```powershell
$o = ".\build\windows-msvc\Release\vtvl_orbit.exe"
& $o freereturn 2027 1 10 0 0 0 --csv fr.csv > fr.json      # design it (a few seconds)
cd python; python -m vtvl.freereturn_plot ..\fr.csv ..\fr.json ..\free_return.png; cd ..
& $o freereturn 2027 1 18 0 0 0 3000000 -7.5                  # other date and targets
```

## 2. What a free return is

Fire the engine once in low Earth orbit, about 3.16 km/s. Three days later the spacecraft swings
behind the Moon. The Moon's gravity bends the path round, and the spacecraft falls back to Earth with
no second burn. If the engine fails after the burn, the crew still comes home. In the frame that
turns with the Moon the path draws a figure eight.

## 3. How it is designed (no hand-entered numbers)

1. Lambert (Phase 12b) gives a first guess at a path to points around the Moon.
2. Newton's method adjusts the three components of the burn until the full Earth–Moon model
   (Phase 12c) hits each point. Then it keeps the one that comes back nearest the Earth.
3. Newton adjusts the burn again until three things are exactly right:
   - the closest approach to the Moon is 250 km;
   - the closest approach lies in the Moon's orbital plane;
   - the return grazes the atmosphere at the target angle of −6.5° at 120 km.

## 4. Why the entry angle matters

Too shallow, and the capsule skips off the atmosphere back into space. Too steep, and deceleration
and heating exceed what it can survive. The safe range, the "corridor", comes from the entry model
(Part 3, later). Until then −6.5° is a placeholder, and the design says so.

## 5. What a test found

On five of nine launch dates the last Newton step could not even start. The return dipped below
120 km and came back up between two 30-minute samples, so the program never saw it cross. Now the
crossing is searched up to the lowest point of each pass, and a test pins that case.

## 6. Check list (please run once)

- `ctest --preset windows-msvc-release`: 5 more tests than 12c, all passing.
- `cd python; python -m pytest -q --runslow; cd ..`: 2 more tests (163 in all).
- The plot shows the figure eight in the right-hand panel.

# Phase 17 walkthrough: how big is the rocket?

## 1. Run it

```powershell
cd python
python -m vtvl.sizing                                         # the sized vehicle, lunar table, sensitivities
python -m vtvl.sizing --write ..\config\vehicles\expansion_sized.toml   # regenerate the vehicle file
cd ..
```

## 2. The idea

You decide what the rocket must do and what technology it has:
- **What it must do:** put 100 t into a 200 km orbit, with both stages coming back.
- **What technology it has:** engine efficiency (Isp), and how much of each stage is structure
  rather than propellant (the structural fraction).

The rocket equation then says how much propellant each stage needs. There's a free choice in how
to split the work between the booster and the spacecraft, and the tool picks the split that makes
the whole rocket lightest at liftoff.

The answer for our assumptions: a 2,865 t rocket. The booster is 2,231 t and supplies 3.8 km/s;
the spacecraft is 535 t and supplies 5.1 km/s, and only 53.5 t of it is structure. None of these
numbers comes from a real vehicle. They all follow from the stated assumptions, and the tool shows
how much each assumption matters.

## 3. Going to the Moon

To fly round the Moon (P3), the spacecraft needs 3.3 km/s more after reaching orbit:
- **No payload:** it arrives in orbit with 78.3 t of propellant and needs 77.7 t, so one launch
  just about does it.
- **10 t of payload:** it needs one more launch of the same rocket as a tanker.
- **Lunar orbit and back (P4):** it needs two tankers.

This is why decision E2 says that P4 includes "propellant loaded in orbit": the tool now says how
much.

## 4. What the tests found

The tool's test of the Part 1 propellant table found that its lunar-orbit row was slightly high
(mass ratio 3.92 instead of 3.89). Part 1 is corrected, with a dated note saying so.

## 5. Check list (please run once)

- `cd python; python -m pytest -q --runslow; cd ..`: 9 more tests (189 in all).
- `python -m vtvl.sizing` prints a liftoff mass of 2,865.4 t.

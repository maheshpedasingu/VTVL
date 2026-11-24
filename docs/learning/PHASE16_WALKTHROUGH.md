# Phase 16 walkthrough: steering with lift

## 1. Run it

```powershell
$o = ".\build\windows-msvc\Release\vtvl_orbit.exe"
& $o guided 11000 -6.5 2500                    # guided entry to a point 2500 km downrange
& $o guided 11000 -6.5 2500 --density 0.85     # the air is 15 % thinner than the guidance thinks
& $o guided 11000 -6.5 1100                    # too short: the 10 g limit wins, it lands long
& $o entry-campaign 30 2026                    # 30 dispersed entries (about a minute)
```

## 2. How a capsule steers

A capsule can't point its nose anywhere it likes. It has a little lift, about 0.3 of its drag,
and it can roll to point that lift up, down or sideways. The guidance does three things:
- **Lift up** to fly further, **lift down** to come down sooner: it chooses how much.
- **Sideways:** it rolls the lift left or right, and flips sides (a "bank reversal") whenever the
  heading drifts too far from the target.
- **Every 2 seconds** it simulates the rest of the flight, sees where it would land, and adjusts
  the roll angle until the prediction lands on the target.

## 3. Learning the air

The guidance's atmosphere model can be wrong by 15 %. Its accelerometer tells it the deceleration
it actually feels, and its model tells it what it expected. The ratio corrects the model for all
the predictions that follow. Before this was added, thin air sent a capsule 128 km long, and
thick air pushed one to 10.5 g. After it, they all land within 5 km and stay under the limit.

## 4. Limits before the landing site

If reaching the target would mean decelerating harder than 9.5 g (the 10 g limit with a margin),
the guidance gives up the range and keeps the limit. Aim it at 1100 km and it lands 535 km long,
at 9.47 g. That's the intended priority.

## 5. Check list (please run once)

- `ctest --preset windows-msvc-release`: 5 more tests than Phase 15, all passing (the campaign
  test takes about 20 s).
- `cd python; python -m pytest -q --runslow; cd ..`: 3 more tests (180 in all).
- `guided 11000 -6.5 2500` shows a miss of a few hundred metres and a peak under 9.5 g.

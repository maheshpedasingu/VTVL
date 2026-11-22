# Phase 8a walkthrough: flying in wind

## 1. The problem

Until now the air was perfectly still. Real air moves: a steady wind that is stronger higher
up, random turbulence, and the occasional gust. A lander has to arrive on its pad anyway.

## 2. The physics

Aerodynamic forces depend on how fast the vehicle moves *through the air*, not over the ground.
A vehicle hovering in a 6 m/s wind feels a 6 m/s breeze; one drifting with the wind feels none.
Seen side-on, the vehicle is a 10 m cylinder with a lot of area, and side-on drag dominates: it
had been missing from the model, so wind barely mattered before this phase.

## 3. The mathematics

- Mean wind: a power law, W(z) = W_ref (z / 10 m)^(1/7). Calm near the ground, stronger aloft.
- Turbulence: in each direction a random process that wanders around zero with a set size
  (sigma) and "memory" (tau): each millisecond it keeps most of its old value and adds a little
  new randomness. Over many minutes it has exactly the size and correlation it was given.
- Gust: one smooth "1 - cosine" bump.
- Side-on drag: 1/2 rho V^2 x 0.8 x 12 m^2, from the cross-flow part of the air speed.

## 4. Software design

- `world/wind.hpp` holds the wind model, with its own random stream, so a seed reproduces it.
  Only the physics knows the wind; the flight computer does not.
- `world/aero.hpp` gained the side-on drag term. The independent Python reference model gained
  it too, and the two still agree.

## 5. Implementation notes

- The first flight in wind failed badly. After engine cutoff the vehicle had no pitch control,
  and near the top of the hop the crosswind turned it upside down. The fix is to keep the
  engine at minimum throttle instead of shutting it down. That costs about 125 kg of
  propellant, but the gimbal can steer the whole time.
- Keeping the engine lit changes the hop's arc, so the apogee predictor had to learn that the
  engine keeps pushing after "cutoff".
- Side-on drag also cost the Phase 7b landing tuning its margin, so the landing was re-tuned.
  It now ends with a longer, gentler final descent.

## 6. Testing

- Wind pieces checked on their own: profile values, gust shape, turbulence size and memory
  over 20 000 simulated seconds.
- The wind logged during a flight was recomputed independently in Python.
- 20 flights in a 6 m/s wind with turbulence and a gust: all landed within limits, within
  2.5 m of the pad.
- The limit: at 9 m/s, 19 of 20 flights land within limits (misses up to 15 m); at 12 m/s it
  fails.
- Five deliberate bugs, all caught.

## 7. Interpretation

The hop now copes with moderate wind. To go further, the flight computer would need to
estimate the wind itself (it can, from how the accelerometer readings differ from what thrust
alone would give) and lean into it in advance.

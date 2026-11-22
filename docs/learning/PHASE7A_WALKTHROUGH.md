# Phase 7a walkthrough: giving the rocket legs

## 1. The problem

Until now the simulation simply stopped the moment the vehicle reached the ground, and
reported how fast it was going. To land, it needs something to land on: legs that absorb
the impact, feet that grip, and a way to tell a good landing from a bad one.

## 2. The physics

Each of the four legs is a shock absorber: a spring that pushes back harder the further
it is compressed, and a damper that resists motion, turning the vehicle's kinetic energy
into heat. A leg has a limited stroke (35 cm); if the impact uses all of it, the leg
"bottoms out" and the structure takes the blow. Friction at the feet stops sideways
sliding. If the vehicle lands too tilted or sliding sideways, the legs on the low side take
the load, the vehicle pivots about them, and it can tip over.

## 3. The mathematics

For each foot: where is it (body position rotated into the local frame, plus the CoM
position), how fast is it moving, and how far below the ground is it? The compression gives
the spring force; the vertical foot speed gives the damper force; the horizontal foot speed
gives the friction. Each force acts at its foot, so it also produces a moment about the CoM.

Two details make it work with a fixed 1 ms step: the damper force fades in over the first
5 mm (otherwise the force would jump at the instant of contact), and friction is "smoothed"
at very low sliding speeds (a true stick/slip switch would need special handling).

## 4. Software design

- `world/landing_gear.hpp`: pure functions: foot positions, the lowest foot, and the contact
  forces at a state. The dynamics add them to thrust, drag and gravity.
- The ground is now the plane z = 0: the origin moved from "the CoM on the pad" to "the pad
  surface". A vehicle on the pad stands with its CoM 4.36 m up.
- A scenario chooses whether the run stops at the first foot contact (as before) or carries on
  through the landing until the vehicle has settled or tipped over.

## 5. Implementation notes

- Every run now writes a `touchdown` block: speeds, tilt, rate and position at first contact,
  the deepest leg compression, and a pass/fail verdict against proposed limits (2 m/s down,
  1 m/s sideways, 5 deg tilt, 5 deg/s rate, no bottoming, settles).
- The foot geometry needs the CoM position, which costs a little; it is only computed when the
  vehicle is close enough to the ground for a foot to touch.

## 6. Testing

- An upright drop is a one-dimensional problem (all four legs act together), so it can be
  solved independently with SciPy. The full 3-D simulation agrees to 5 micrometres, and the
  difference shrinks when the step is halved: it is integration error, not a modelling error.
- A sideways touchdown is stopped by friction; a 4 deg tilted one is survivable; a 20 deg one
  sliding at 3 m/s tips over; a 10 m/s drop bottoms the legs out.
- All 112 C++ and 94 Python tests from every earlier phase still pass with the new origin.

## 7. Interpretation

The vehicle can now physically land and the simulation can judge the landing. It cannot yet
land itself: it still falls from apogee with the engine off and hits the ground at over
100 m/s. Phase 7b adds the landing burn and steers it back to the pad.

# Phase 7b walkthrough: coming back down

## 1. The problem

After the hop's engine cutoff the vehicle coasts up to 500 m, then falls. Left alone it
reaches the ground at over 100 m/s. To land it must relight the engine at the right moment,
slow down to walking pace exactly as its feet reach the ground, steer back over the pad on
the way, and switch the engine off the instant it touches.

## 2. The physics

The engine cannot just "turn on": it takes 0.5 s to ignite and then its throttle rises at
only 50 % per second. Start too late and it cannot stop in time; start too early and it
hovers, burning propellant. While braking, tilting the vehicle points part of the thrust
sideways, which is how it moves back over the pad: up to 15 degrees during the burn, 3 in the
last metres so it lands upright.

## 3. The mathematics

A constant deceleration a_d from a height h ends at rest when the speed is sqrt(2 a_d h).
That gives the speed the vehicle should have at every height: the descent profile. The
flight computer looks two seconds ahead (the time the engine needs to come up), and ignites
when the deceleration it would need from there reaches a_d. From then on it compares its
speed with the profile and adjusts the throttle: in proportion to the difference, and with
an integral term that slowly absorbs any steady error, such as an engine weaker than its
data sheet says. Sideways, a spring-and-damper pull toward the pad sets the tilt.

## 4. Software design

- The landing is four more states of the Phase 6c guidance state machine: Descent,
  LandingBurn, TerminalDescent, Landed. Each change is logged with its reason, e.g.
  `Descent -> LandingBurn: required deceleration 4.13 >= design 4.13 m/s^2 (ignition)`.
- A new sensor, the leg touchdown switches, tells the flight computer when a foot is down.
  Navigation alone is not precise enough in the last centimetres.
- Guidance outputs a thrust direction and throttle; the Phase 6b controller follows it.

## 5. Implementation notes

- The first attempt at steering (a textbook "zero-effort-miss" law) was dropped: with the
  tilt limit it was saturated almost the whole time. The simpler law lands every case tested.
- The first flights tumbled: the controller, tuned for small corrections, overshot wildly
  when asked to turn 45 degrees with its gimbal at the stop. It now never asks for a rotation
  faster than it could stop again. Small corrections behave exactly as before.
- The gimbal keeps steering while the engine winds down after a cutoff, so the vehicle no
  longer coasts up tumbling slowly.

## 6. Testing

- 30 flights with different sensor noise: all landed within the touchdown limits, the worst
  at 0.73 m/s down, 0.48 m/s sideways, 1.3 degrees of tilt, 1.7 m from the pad centre.
- The real vehicle was made to differ from what the flight computer believes: 30 % more or
  less drag, 10 % more or less engine efficiency. Every case still landed within limits.
- Seven deliberate bugs, all caught.

## 7. Interpretation

The simulated vehicle now flies a complete hop on its own sensors: launch, ascent, pitch-over,
cutoff at the right height, fall, landing burn, return to the pad, touchdown, engine off. The
gaps are listed honestly in the model document: no wind yet, no backup if a leg switch fails,
no engine failures, and the guidance is robust but not fuel-optimal.

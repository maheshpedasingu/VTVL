# Phase 6c walkthrough: deciding when to stop the engine

## 1. The problem

Phase 6b's controller holds whatever attitude it is given, but something must decide what
to give it and when to start or stop the engine. That is guidance. For a hop the questions
are: has the vehicle actually left the pad? When should it start leaning over? And, the
hard one: when should the engine stop so that the vehicle coasts up to exactly the planned
height?

## 2. The physics

After the cutoff command the engine does not stop at once: its throttle can only fall at
50 % per second, so it keeps pushing for about two more seconds. Then the vehicle coasts,
slowed by gravity and drag. The height it reaches depends on its height, speed, mass and
direction at cutoff, and on how the engine and the air behave afterwards.

## 3. The mathematics

Every cycle near the target, the flight computer asks "if I cut off now, how high would I
go?" and answers it by simulating the rest of the climb itself: a small point-mass model with
the engine tail-off, drag and gravity, stepped forward until the vertical speed reaches zero.
As soon as the answer reaches the target, it cuts off. Because it re-asks every 10 ms with the
latest navigation estimate, errors earlier in the flight do not accumulate.

The tilt program is a rotation of the "upright" attitude about a horizontal axis, growing at
1 deg/s to 5 deg; its rate is handed to the controller too, so the controller does not lag
behind a moving target.

## 4. Software design

- `fsw/guidance`: a state machine (PadHold, Ignition, VerticalRise, PitchOver, PoweredAscent,
  Coast, Descent, Abort) and the apogee predictor. The predictor is a pure function, tested
  on its own.
- Each transition happens on a named guard and produces a line like
  `PoweredAscent -> Coast: predicted apogee 500.62 m >= target 500.00 m`, which ends up in
  `run.json`. Anyone can see why the flight computer did what it did.
- Guidance outputs the set-point; the Phase 6b controller follows it. Neither knows how the
  other works.

## 5. Implementation notes

- Liftoff is detected from the estimated vertical speed (0.5 m/s), not from the clock. If the
  vehicle has not lifted off 4 s after the start command, guidance aborts and shuts the engine
  down.
- A propellant reserve for landing is checked before the apogee guard: the hop can never eat
  into it.
- The full prediction costs about 0.1 ms, so it only runs once a cheap estimate says the
  target is within reach.

## 6. Testing

- From the true state at a known cutoff, the predictor's apogee agrees with the full
  simulation to 0.2 mm (same models, so this checks the integration and the tail-off law).
- To show the result does not depend on that, the TRUE vehicle was given 30 % more or less
  drag and 3 % more or less engine efficiency than the flight software believes. The apogee
  stayed within 1 % of the target.
- 30 flights with different sensor noise: apogee 500.7 to 501.7 m for a 500 m target
  (requirement: within 5 %).
- Failures on purpose: no liftoff (abort), reserve reached (early cutoff).
- Seven deliberate bugs, all caught.

## 7. Interpretation

The vehicle now flies a complete ascent by itself, on its own sensors, and explains every
decision it makes. What it cannot do yet is come back: after cutoff it has no pitch control
and it falls tail-first, tilting further as the air pushes on it. Phase 7 adds the landing
burn, the legs and touchdown.

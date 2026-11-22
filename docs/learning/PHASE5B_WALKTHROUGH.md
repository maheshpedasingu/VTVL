# Phase 5b walkthrough: a filter that knows how much it knows

## 1. The problem

Phase 5a gave the flight computer noisy, biased, late sensors. Phase 5b turns them into one
best estimate of position, velocity and attitude, together with an honest statement of how
uncertain that estimate is. The second part matters as much as the first: a landing controller
that trusts a wrong uncertainty will make confident mistakes.

## 2. The physics

The IMU is fast and smooth but drifts; GNSS, the barometer and the altimeter do not drift but
are noisy, slow or limited. The filter integrates the IMU to predict the state, and uses each
of the other sensors to correct the drift. It also estimates the IMU's biases and the
barometer's offset, because those are what make the prediction drift.

## 3. The mathematics

An *error-state* Kalman filter keeps the full state outside the filter and estimates only the
small error in it, which stays nearly linear even when the vehicle rotates a lot. Each
correction is weighted by comparing the filter's uncertainty (the covariance P) with the
sensor's noise.

Two statistics check the filter's honesty:

- **NEES:** the squared error divided by the filter's own variance. On average it should
  equal the number of states. Larger means overconfident.
- **NIS:** the same for each measurement's surprise (its innovation).

Over 100 runs with different noise, both must land inside chi-square bounds.

## 4. Software design

- `fsw/navigation.*`: the filter, inside the flight software, which sees only sensor packets.
- The filter's propagation, measurement predictions and Jacobians are separate functions, so each
  can be tested on its own.
- Delayed measurements are matched to the state stored at the moment they were measured.
- The simulation, not the flight software, compares the estimate with the truth.

## 5. Implementation notes

The flight software carries its own copy of the standard atmosphere, because it must not
include the simulator's world code. A test checks the two copies agree.

## 6. Testing

- A 100-run campaign: every consistency statistic is inside its bounds.
- Exact unit tests for what statistics cannot see:
  - every Jacobian against finite differences;
  - delayed processing gives the same answer as on-time processing.
- Six deliberate bugs, all caught. Three of them only by the exact tests: their effect in a
  vertical hop is smaller than the sensor noise.

## 7. Interpretation

The filter found a bug in the *simulator*. Its NEES was too high only during engine shutdown,
and the cause was the truth IMU model summing specific force with a rectangle rule. That rule
is biased exactly when thrust changes fast. Fixing the sensor model fixed the consistency. A
well-tested filter is a sensitive instrument for checking the world it runs in.

The second lesson is about choosing a pass/fail rule honestly. The first rule seemed natural,
but it swung between 70 % and 100 % for the same filter, because its samples were not
independent. The rule was changed, the change is written down, and the new rule was checked on
fresh data before it was trusted.

Finally, switching on the IMU errors the filter does not model leaves its accuracy almost
unchanged, but makes it six times overconfident. Accuracy and honesty are different
properties, and only the second one is what NEES measures.

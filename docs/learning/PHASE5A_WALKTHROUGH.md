# Phase 5a walkthrough: the flight computer loses its perfect view

## 1. The problem

Until now the flight software was handed the true state: exact position, velocity, attitude.
A real flight computer never has that. It has sensors, and every sensor is noisy, biased,
late and sometimes blind. Phase 5a builds those sensors; Phase 5b builds the filter that turns
their readings back into a best estimate of the state.

## 2. The physics

- **An accelerometer does not measure acceleration.** It measures the force on its proof mass
  per unit mass, excluding gravity: *specific force*. Standing still on the pad it reads +9.8 m/s²
  upward; in free fall it reads zero. Getting this wrong is a classic simulation bug, so a
  deliberate-bug test checks it.
- **A gyroscope** measures body rotation rate.
- **A barometer** measures air pressure; altitude comes from inverting the standard atmosphere.
- **An altimeter** measures the range along its beam to the ground, so it reads long when the
  vehicle tilts, and nothing when the ground is too far or the tilt too large.
- **GNSS** gives position and velocity, slowly (5 Hz) and late (0.1 s).

## 3. The mathematics

IMU errors come in layers: a fixed bias, a bias that slowly wanders (random walk), white noise,
scale-factor error and axis misalignment. The noise terms scale with the square root of time:
noise added over a sample of length T has standard deviation σ·√T. The Allan deviation, a
standard tool (IEEE Std 952), separates the terms by how they scale with averaging time:
white noise falls as 1/√τ, random walk grows as √τ.

## 4. Software design

- `core/random.hpp`: our own random-number generator, because the C++ standard library's
  normal distribution gives different numbers on different compilers. Each sensor has its own
  stream, so changing one sensor does not change another's noise.
- `sensors/sensor_suite.*`: all sensor models, on the world side of the flight-computer boundary.
- Every measurement carries the time it was *measured*; a delay line releases it later.
- `truth_access` must be false with realistic sensors and true with the ideal truth copy.
  No mixed mode is possible.

## 5. Implementation notes

Measurements are written to `measurements.csv`, separate from the truth in `telemetry.csv`.
`plot_measurements.py` shows them against the truth.

## 6. Testing

- V-15: a one-hour static IMU record. The Allan deviation, computed independently in Python,
  recovers the white-noise levels to within 1.6 % (limit 10 %).
- The bias random walk needed a 10-hour record (13 %); one hour gave up to 38 %, simply because
  an hour contains too few long averaging windows. That is statistics, not a model error, and the
  test now uses the longer record.
- Exact checks with noise switched off, statistical checks with it on, determinism per seed,
  and a bit-for-bit match of the random generator against an independent Python version.
- Six deliberate bugs, all caught.

## 7. Interpretation

Look at `hop_sensors.png`: three different altitude sensors, each wrong in its own way, all
hugging the truth. None alone is good enough to land on: GNSS is metres off and slow, the
barometer has a fixed offset, the altimeter only works near the ground. Combining them, with
the IMU filling the gaps between readings, is the job of the Kalman filter in Phase 5b.

A small plotting bug made the lesson concrete: the barometer's bias put its pad reading just
*below* sea level, and the plotting code assumed that could not happen. Real sensors produce
values that look impossible.

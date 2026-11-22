# Phase 6b walkthrough: holding the rocket upright

## 1. The problem

Until now nothing steered the vehicle. Any disturbance, or a 2 deg change of mind, would
grow until the rocket fell over. Phase 6b adds an attitude controller: each 10 ms it compares
where the vehicle points with where guidance wants it to point, and tilts the engine (pitch,
yaw) or fires small gas thrusters (roll) to close the gap.

Before that, one filter problem from Phase 5b had to be fixed: the controller will trust the
filter's uncertainty, and with every IMU error switched on that uncertainty was six times too
small.

## 2. The physics

**The filter fix.** An accelerometer's scale-factor and misalignment errors make it report a
little too much (or a little sideways) of whatever it feels. On this rocket it feels almost
only thrust, along its axis. So the error is "a fixed fraction of the axial acceleration": it
looks like a constant bias while the thrust is steady, and changes when the thrust changes.
The filter had been learning a false bias. It now estimates the fraction itself.

**Steering.** Tilting the engine by an angle d puts a sideways force T sin d at the gimbal,
a distance x_cm below the centre of mass: a turning moment T x_cm sin d. The RCS gives a fixed
roll moment, +-60 N m, when its valves are open. In the air, a tilted rocket also feels an
aerodynamic moment: going up nose-first it pushes the tilt further (unstable, like an arrow
flying backwards); coming down engine-first it pushes the tilt back (stable).

## 3. The mathematics

The control law is a spring and a damper on the attitude error:

    desired angular acceleration = -wn^2 (attitude error) - 2 zeta wn (rate error)

With wn = 4 rad/s and zeta = 0.7 the response to a step overshoots by about 5 % and settles in
about a second. The desired acceleration is multiplied by the inertia to get a moment, and the
moment is divided by T x_cm to get the gimbal angle. Because the inertia and the thrust are
estimated each cycle, the response stays the same as the rocket burns propellant.

**Margins** say how much the real rocket may differ from the model before the loop becomes
unstable: 6 dB means the loop survives being twice as strong (or half as strong) as designed;
30 deg of phase margin means it survives extra delay of about 30/360 of a cycle at the
crossover frequency. Here: 22 dB and 44 deg, at five very different flight conditions.

## 4. Software design

- `fsw/attitude_control`: the control law, and the allocation that turns a moment into gimbal
  angles and RCS on-times. Pure functions plus a small state (the last command, the filtered
  thrust), testable on their own.
- `AttitudeSetpoint` is the contract between guidance and control: guidance says *what*, control
  decides *how*.
- `fsw/vehicle_table`: the flight computer's copy of the mass properties, as a table. It may
  not call the simulation's mass model; that would be reading the truth.
- `python/vtvl/control_model.py`: an independent model of the loop, used to compute margins and
  to predict the step response.

## 5. Implementation notes

- When the moment asked for is more than the engine can give, both axes are scaled down
  together, so the vehicle still turns in the right direction, just more slowly. Clipping each
  axis separately would turn a pure pitch correction into a pitch-and-yaw one.
- The gimbal command never moves faster than the actuator can, so the command check (Phase 6a)
  never has to reject it.
- After engine cutoff the accelerometer still feels drag, which during a tail-first fall points
  the same way as thrust. The controller therefore only uses the gimbal when the engine is
  commanded on.

## 6. Testing

- The allocation's gimbal angles, put into the *simulation's* force model, reproduce the
  commanded moment to 1e-8 N m (this catches sign errors between the two conventions).
- Saturation keeps the moment's direction; the rate limit keeps the step's direction; the result
  always passes command validation.
- In realistic mode the controller gives identical commands when the packet's truth fields are
  filled with nonsense: proof that it does not read them.
- The C++ closed loop and the independent Python loop agree on a 2 deg step: peak 2.104 vs
  2.102 deg, at 1.030 vs 1.032 s.
- Five deliberate bugs were inserted; each made at least one test fail.

## 7. Interpretation

The vehicle now holds its attitude on its own sensors, to about 0.1 deg in pitch and yaw and
within a 0.5-0.85 deg dead band in roll. Two limits are worth remembering: without engine
thrust there is no pitch/yaw control (the unpowered descent tilts 6-8 deg in these runs), and
the aerodynamic numbers in the margin table are placeholders. Phase 6c adds guidance: a
state machine that decides the set-points, instead of a fixed throttle schedule and a test step.

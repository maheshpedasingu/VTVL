# Phase 4 walkthrough: the vehicle gets an orientation

## 1. The problem

Until now the rocket was a point: it had a position and a velocity but no "which way is it
pointing". A real vehicle steers by tilting its engine, and every tilt makes it rotate. Landing
is mostly an attitude problem, so before any guidance or control can exist, the simulator must
rotate the vehicle correctly.

## 2. The physics

A rigid body rotates according to Euler's equation: torque changes angular momentum. Three
effects make a rocket harder than a spinning top:

- **Its inertia shrinks.** As propellant drains, the vehicle gets lighter and its mass
  distribution changes, so the centre of mass moves and the moments of inertia fall.
- **Jet damping.** Exhaust leaving the nozzle carries the sideways velocity that the vehicle's
  rotation gives the nozzle. That steadily removes pitch and yaw rotation. Our test shows a pitch
  rate falling to 60 % after a 30 s burn with no other torque.
- **Spin-up in roll.** Propellant near the tank walls is carried away, so roll inertia falls
  while roll angular momentum is (almost) kept. The roll rate rises, the way a skater spins faster
  when pulling in their arms: +28 % after 60 s in our test.

The engine pivots on a gimbal 3.4 m below the centre of mass. Tilting it by a few degrees
produces a large torque, which is how the vehicle will be steered in Phase 6.

## 3. The mathematics

    J dw/dt = M - w x (J w) - (dJ/dt) w - D w

`w x (J w)` is the gyroscopic coupling between axes, `dJ/dt` comes from draining tanks, and
`D` is jet damping. We checked this form against a published general equation for variable-mass
bodies (Nanjangud & Eke). That paper also showed a small term we had missed: the size of the
nozzle exit. It is the only jet damping about the roll axis, so we added it.

The tank derivative has a neat result: removing a little propellant removes a thin disc at the
liquid's **top surface**, so the inertia changes as if that disc were taken away. Exact formulas
follow, and we check them against numerical differentiation.

## 4. Software design

- `mass_properties.hpp`: pure function from propellant mass to mass, CoM, inertia and their
  derivatives.
- `rigid_body.hpp`: replaces the point-mass model. One `evaluate_forces` gives forces *and*
  moments to the derivative, the pad check and telemetry.
- The flight-computer command now carries gimbal angles, checked against the ±6° limit.
- We kept one model only: a 6-DOF vehicle flying along its axis reproduces every earlier
  result exactly, so all Phase 2 and 3 tests still pass unchanged.

## 5. Implementation notes

The attitude quaternion is renormalised after every step. Telemetry gained the quaternion,
body rates, tilt, angle of attack, gimbal angles, centre of mass, inertia and moments.

## 6. Testing

- V-04: a spinning, wobbling body with no torque must precess exactly as the textbook solution
  says, and conserve energy and angular momentum. Error: 4e-12 rad/s.
- V-09: C++ mass properties match the independent Python script to 1e-9.
- Spin-up and jet damping: closed-form or quadrature answers, matched to 1e-12.
- The Python reference now integrates all 6 degrees of freedom with its own rotation maths.
- Seven deliberate bugs, all caught. Two of them (dropping the gyroscopic term, swapping a
  product order) slipped past the Python comparison, because every scenario rotated in one
  plane. We added a 3-D tumbling scenario, and now the comparison catches them too.

## 7. Interpretation

A test suite is only as good as the situations it exercises. A planar test cannot see a
3-D bug. The mutation checks found that gap before it mattered.

The gimbal-pulse run is the other lesson: half a degree of engine tilt for half a second, and with
no controller the vehicle ends up 112° from vertical. The vehicle can now be steered, but nothing
is steering it yet. That is what Phases 5 and 6 are for.

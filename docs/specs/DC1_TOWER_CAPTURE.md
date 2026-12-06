# DC-1: the catch tower and capture mechanics (specification)

**Status: APPROVED as written (2026-11-29, Mahesh Pedasingu), with H3 to H5 approved as amended by DC1-02, DC1-03 and DC1-09. Built in increments with a check-in after each.**
Programme `docs/specs/DC_DUAL_CATCH.md` (direction approved 2026-11-29: tower first, DC-D2). It implements
Part 3 section 2 and asks for H3 to H5 to be approved with the amendments below. Hypothetical tower and vehicles
(E3); every geometry, load, rate and limit value is an UNRESOLVED placeholder set by analysis in this step,
never copied from a real tower.

## 1. Scope

The tower, its two arms, the capture of one vehicle at a time and the reset between vehicles, tested from
**prescribed approach states** (a vehicle given at the approach gate with a position, velocity and attitude),
because no booster return reaches the gate yet (RB-c part 2). The end-to-end booster catch is DC-3; the
spacecraft catch is DC-6.

## 2. Proposed decisions

| ID | Proposal | Status |
| --- | --- | --- |
| DC1-01 | **Frames and time.** Tower frame T: origin at the tower base, z up, x toward the catch side. The capture (gate to settled, under a minute) is simulated in T with constant local gravity; Earth rotation is neglected inside T (Coriolis about 1e-4 g, documented and bounded by a test). The site geometry is S-08's (tower 0 m east, 500 m north of the pad; catch height 100 m; gate 200 m). | Approved |
| DC1-02 | **Two independently controlled arms** (amends Part 3 section 2.1): each arm is a rigid beam with a capsule contact surface, its own closing-angle actuator (lag, rate and angle limits), its own vertical spring-damper with a stroke, and its own load cell; one carriage sets the common height. Each arm can be commanded, can lag or fail on its own (H4 amended). | Approved |
| DC1-03 | **Vehicle-specific capture interfaces** (amends section 2.1): a capture-interface file per vehicle: hardpoint stations, azimuths and sizes, collision geometry (body cylinder, fins or flaps, engines), mass and inertia at capture. Booster (VTVL-B1): two hardpoints below the grid fins. Spacecraft (VTVL-S1): two hardpoints near the forward flaps, a different station, mass and diameter allowance. No value is shared by assumption. | Approved |
| DC1-04 | **Contact** (section 2.2): penalty spring-damper normal force with regularised Coulomb friction between each hardpoint and each arm (the M-15 model family of the landing legs); any other contact of the vehicle's collision geometry with the arms or the tower is a structural strike. | Approved |
| DC1-05 | **Vehicle dynamics in T:** the RB-a rigid body (mass properties, aerodynamics at low speed) with the RB-b gimbal and attitude controller; thrust at the landing fraction. | Approved |
| DC1-06 | **Relative sensing** (H3): tower ranging of the vehicle's position and velocity and the vehicle's own attitude, each with stated noise, bias and rate (placeholders); the vehicle's terminal guidance and the tower's arm logic use only these measurements; arm loads as contact detection, sent to the vehicle as a message. | Approved |
| DC1-07 | **Vehicle-specific approach guidance:** from the gate, lateral alignment of the hardpoints over the arms, then a vertical descent at a set speed with lateral error control; engine cut-off when both hardpoints are supported; abort upward if the lateral error or tilt leaves the corridor before contact. Booster and spacecraft have separate corridors, descent speeds and timings. | Approved |
| DC1-08 | **Capture timing:** the arms close from their open angle to the pre-catch gap when the predicted hardpoint passage reaches a lead time (placeholder), each arm on its own command; late or early closing is a scenario, not hidden. | Approved |
| DC1-09 | **Capture criteria** (H5): CAP-1 to CAP-8 per vehicle, with separate placeholder limits for booster and spacecraft; outcomes `captured`, `capture_failed`, `aborted`, `tower_strike`, each with every measured value. | Approved |
| DC1-10 | **Tower state machine:** `ready -> arms closing -> contact -> secured -> safed (vehicle lowered and released) -> reset (arms opened, carriage moved, interfaces checked) -> ready for the next vehicle`; one vehicle at a time; a second vehicle is refused unless the tower is ready. The scenario "booster caught, tower reset, ready for the spacecraft" is a test. | Approved |
| DC1-11 | **Scenarios:** nominal capture of each vehicle; failures: lateral miss, overspeed at contact, excessive tilt, one arm late, one arm failed, hardpoint slip, structural strike, abort before contact, second vehicle while not reset. | Approved |
| DC1-12 | **Verification:** contact force and friction against closed forms (static load, spring-damper response, stick-slip threshold); arm actuator against the Phase 6 law; energy accounting of the arrest (kinetic + potential = stroke work + damping + friction); an independent Python reference of the contact and arm models; determinism; every scenario's outcome tested. | Approved |
| DC1-13 | **Visual:** the preview's tower gets the two arms driven by the simulated angles in a separate capture scene (illustrative shapes; the stand-in model where loaded). | Approved |

**Amendment CAP-8-A1 (2026-12-05, the catch-rate study; answer "Add a floor: late ≤ 0.02 °/s passes
(Recommended)").** CAP-8's "the swing decays" also passes when the late swing (the peak tilt rate in the last 10 s of
the hold) is at most `swing_floor_deg_s` = 0.02 °/s (UNRESOLVED; both vehicles). The ratio test (late ≤ 0.5 × early)
is kept.
- **The reason:** with DC6-06-A4 the stillest catches failed CAP-8 only: early 0.013 to 0.026 °/s, late 0.007 to
  0.015 °/s, both below half the rate sensor's 1σ (0.05 °/s). There is nothing left to halve.
- 0 turns the floor off: DC-1 as built.

## 3. Not claimed

A captured outcome in DC-1 starts from a prescribed approach state; it does not show that any booster or
spacecraft reaches the tower (that is DC-3 and DC-6), and nothing about a real tower.

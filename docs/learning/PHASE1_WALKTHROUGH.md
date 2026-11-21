# Phase 1 walkthrough: attitude mathematics and numerical integration

This note explains Phase 1 in the seven steps the directive asks for (§30). Read it beside the
code. Each section ends with something to try yourself.

---

## 1. The problem

A rocket has a position, and it also has an **orientation**: which way its nose points, and how
it is rolled about its own axis. Every force the engine produces is fixed to the rocket's body.
Gravity and the landing pad are fixed to the ground. So the simulation must constantly convert
vectors between a body frame and a ground frame, and it must track how the orientation changes
as the rocket rotates. If either is wrong, everything built on top is wrong, often without any
visible error.

## 2. The physical principle

An orientation is a rotation from one frame to another. Any 3D rotation can be described as a
single turn by some angle about some axis (Euler's rotation theorem). Rotations do not commute:
yaw-then-pitch is not pitch-then-yaw. Try it with a book.

## 3. The mathematics

Three ways to store a rotation:

| Representation | Numbers | Problem |
| --- | --- | --- |
| Euler angles (yaw, pitch, roll) | 3 | **Singular**: at pitch = ±90° two angles merge (gimbal lock) |
| Rotation matrix | 9 | 6 redundant numbers; drifts away from orthonormal |
| Unit quaternion | 4 | One redundancy (\|q\| = 1), easily restored; no singularity |

A unit quaternion for a turn θ about unit axis n is

    q = [cos(θ/2), n sin(θ/2)]

Rotating vectors and composing rotations are quaternion products. The kinematics, how q changes
when the body spins at rate ω (measured in the body), is

    dq/dt = ½ q ⊗ [0, ω]

**Something specific to VTVL.** Standing upright, the rocket's nose points up, which is
pitch = 90° in the yaw-pitch-roll sequence, exactly the singular point. That is why VTVL
never propagates Euler angles and reports "tilt from vertical" instead (MATHEMATICAL_MODEL.md §3).

## 4. The software design

- `src/core/` is header-only and depends only on the C++ standard library. Everything else in
  VTVL will depend on it, so it must be the most trustworthy code in the project.
- Value types (`Vec3`, `Mat3`, `Quaternion`) with free functions (`dot`, `cross`, `rotate`). There
  is no inheritance and no hidden state; each function is a formula.
- No exact `==` for doubles: tests compare with stated tolerances.
- Frame safety comes from naming (`q_LB`, `v_B`) plus tests. Compile-time frame types were
  considered and deferred (DECISIONS P1-02).
- `rk4_step` is a template: the same code integrates a `double`, a `Vec3` or a `Quaternion`.

## 5. The implementation (where to look)

| Concept | File | Function |
| --- | --- | --- |
| Hamilton product | `src/core/quaternion.hpp` | `operator*` |
| Rotate body → local | same | `rotate`, `to_rotation_matrix` |
| Kinematics | same | `quaternion_derivative` |
| Exponential map (small angles) | same | `from_rotation_vector`: note the Taylor series for tiny θ |
| Matrix → quaternion | same | `from_rotation_matrix` (Shepperd: stable at 180°) |
| Tilt from vertical | `src/core/frames.hpp` | `tilt_from_vertical`: `atan2` rather than `acos` |
| RK4 | `src/core/rk4.hpp` | `rk4_step` |

## 6. How it is tested

1. **Hand-checked convention cases.** For example, i⊗j = +k, and 90° about z maps x to y.
   These would catch a Hamilton/JPL mix-up.
2. **Identities on random inputs.** Rᵀ R = I, det R = +1, R(a⊗b) = R(a) R(b), and round trips.
   Inputs come from a fixed seed, so a failure repeats.
3. **V-05: closed-form comparison.** Constant spin for 60 s, compared with the exact answer.
4. **Cross-language check.** Python computes the same rotations a different way (Rodrigues'
   formula), and `pytest` compares it with the C++ output.
5. **Mutation checks.** The quaternion product and the Python reference were each deliberately
   broken once. The tests failed both times, and both changes were reverted. A test that cannot
   fail proves nothing.

## 7. How to read the results

**V-05:** error versus step size (MATHEMATICAL_MODEL.md §4)

| dt [s] | error [rad] |
| --- | --- |
| 0.01 | 2.8e-11 |
| 0.005 | 1.7e-12 |
| 0.0025 | 1.1e-13 |
| 0.001 | 1.5e-14 |

Each halving divides the error by 16 = 2⁴. That factor *is* the evidence that RK4 is
fourth-order and correctly implemented. If you ever see a factor of 2 here, something is
quietly falling back to a first-order method.

**Integrator comparison** (`python scripts/compare_integrators.py`). These are the numbers
measured on 2026-11-21:

| Method | Observed order | Oscillator energy after 200 s at h = 0.05 s |
| --- | --- | --- |
| Explicit Euler | → 1 | **+21,750× (energy explodes)** |
| Semi-implicit Euler | → 1 | +2.3 % (bounded: symplectic) |
| RK4 | 4.00 | −8.7 × 10⁻⁷ (tiny loss) |
| DOP853 (adaptive) | error tracks rtol from 1e-3 to 1e-12 | — |

Three lessons:

1. **Explicit Euler is unusable for oscillating systems.** A pendulum, a gimbal loop or a
   landing leg would gain energy from nowhere. This is why game engines that use it need
   artificial damping, and why VTVL does not use it.
2. **Order is not everything.** Semi-implicit Euler is only first-order but keeps energy
   bounded. It is a good choice when long-term energy behaviour matters more than accuracy.
3. **RK4 is exact for free fall** (its error there is only round-off, about 1e-12). The error
   *grows slightly* as h shrinks, because more steps means more round-off. Smaller steps are
   not always better.

---

## Try it yourself

1. In `test_quaternion.cpp`, change the V-05 step to `dt = 0.02` and predict the error from the
   table before you run it (hint: ×16 per doubling).
2. In `compare_integrators.py`, add the oscillator energy for explicit Euler at h = 0.01. Does it
   still explode? Why does a smaller step only delay the problem?
3. Write a test that a 360° rotation about any axis returns the identity rotation, but with
   q = −identity. What does that tell you about the double cover?
4. Derive by hand why `from_rotation_vector` needs a series for small θ: what is sin(θ/2)/θ
   when θ = 1e-10 in floating point?

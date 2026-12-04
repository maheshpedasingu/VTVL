# DC-3a stage 2b, step 1: the landing burn planned with the 6-DoF aerodynamics (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).**
- Spec: `docs/specs/DC3A_STAGE2B_AERO_PLANNER.md`, approved 2026-12-04 (10° angle-of-attack limit above 2 kPa).
- Case: N2_t0.30, the same flown 6-DoF glide as stages 1 and 2.
- Reaching the approach gate is not capture.
- Runs: `python -m vtvl.landing_opt ... --cases N2_t0.30 --aero`. Outputs are kept outside the repository.

## 1. Answer

**No burn reaches the gate once the planner flies the 6-DoF aerodynamics and keeps the angle of attack within 10°.**
This was the expected result (spec, section 5).

- **Screening:** all 41 glide samples, from 7.9 km down to 0.27 km above the gate, were tried at the track's
  0.5 s spacing. 38 gave "not found (solver)"; 3 were proven too low.
- **Stop rule (S2b-06):** stage 2 is not flown again, because there is no plan to fly.

## 2. How far short it falls

The diagnostic keeps every limit except the gate's horizontal position, and finds the smallest sideways miss at
the gate:

| Ignition, height above gate | Smallest miss at the gate | Propellant left |
| --- | --- | --- |
| 2,737 m | 208 m | 2.2 t |
| 2,417 m | 191 m | 2.3 t |
| 2,106 m | 190 m | 2.5 t |
| 1,953 m | 190 m | 2.8 t |
| **1,803 m** | **185 m** | 2.8 t |
| 1,655 m | 194 m | 3.1 t |
| 1,508 m | 203 m | 3.5 t |
| 1,363 m | 213 m | 4.0 t |

- **Above 2.9 km, and at 2.6 km, this diagnostic does not converge** either.
- **The burn removes only about 215 m.** The glide hands over about 400 m short. With the angle of attack held to
  10°, the burn removes at best about 215 m of it: about 185 m is still left.
- **What step 2 must deliver:** a hand-over within roughly 200 m of the site, less a margin, before any burn can
  reach the gate.
- **Not a proof.** The miss is a local optimum of the solver.

## 3. Correction (my error, recorded)

The stage-2 report said the glide ends short "because of where it aims", and proposed re-aiming it. That was
wrong.
- The glide does aim at the site, but its commanded angle of attack sits on the fin-trim cap (4.11°) for the whole
  glide. The 356 m impact miss is a limit of **authority, not aim**.
- Spec section 1 states this. The owner chose, for step 2, to **aim the entry burn**.

## 4. Verification

| Check | Result |
| --- | --- |
| (a) Planner force equals `booster6dof.aero_load` (body axis along the thrust), 1e-9 relative, 6 random states | **Pass** (`test_landing_opt.py`) |
| (b) With the option off, stage 1 unchanged | **Pass**: the stage-1 tests pass unchanged |
| (c), (d) Replay and mesh of a plan | Not applicable: no plan exists |
| The infeasibility bounds with the aerodynamics | **"Too low"** uses the largest aerodynamic force the 10° limit allows, all of it upward. **"Too high" is not claimed** with the aerodynamics, because the normal force on a tilted body can push down. |

## 5. Next: step 2, aim the entry burn (owner's choice of 2026-12-04)

The proposal is in `docs/specs/DC3A_STAGE2C_ENTRY_AIM.md`.

## 6. Not claimed

No real booster is shown to land or be caught.

# Phase RB, increment RB-c, part 1: the guided 6-DoF return with an aerodynamic glide

**Status: PART 1 COMPLETE ON LINUX, FOR OWNER REVIEW (2026-11-28). No case feasible.**
Specification `docs/specs/RB_6DOF_BOOSTER_RECOVERY.md` (RB-06, RB-09); glide law RB-c-1 (approved
2026-11-28). Windows not yet run. All body, aerodynamic, actuator and glide values are UNRESOLVED
placeholders. Reaching the approach gate would not be capture.

## 1. What was built

`src/orbit/booster6dof_guided.cpp` and `vtvl_orbit recover ... --guided6 [--glide6 A TRIM UPDATE] [--no-glide6] [--guided6-csv FILE]`:
the guidance reads the 6-DoF state and the RB-b controller flies every command.

1. Launch site: flip and boostback from the approved 3-DoF plan, tracked by the controller.
2. Coast engines first to the 70 km entry interface.
3. Entry burn (P19-02 objectives): retrograde until the predicted ballistic peak q and heating are within
   the limits; ignition once the attitude is within the flip tolerance; never into the landing reserve
   (the approved 3-DoF planner's landing propellant every second, or, when it finds no landing, the
   S-05 sizing landing reserve: 400 m/s at sea-level Isp from the dry mass, about 19 t for the
   baseline). Reaching the reserve ends the burn as INFEASIBLE and the flight continues for analysis.
4. Glide (RB-c-1): every second a Newton predictor-corrector on two angle-of-attack components nulls
   the predicted ground-impact miss at the site; capped at 10 deg and at 90 % of the fin trim angle.
5. Landing ignition from the approved 3-DoF planner run from the 6-DoF state; landing burn with the
   approved ZEM/ZEV law on the 6-DoF state; gate criteria at the planned gate time.

## 2. Results (P21 settings: q limit 60 kPa, entry fraction 0.30)

| Vehicle | Site | Glide | Outcome | Entry | Peak q flown [kPa] | Max alpha [deg] | Impact from site [km] | Propellant left [t] | Reason |
|---|---|---|---|---|---|---|---|---|---|
| baseline | downrange | on | GROUND_IMPACT | INFEASIBLE | 125.4 | 4.2 | 5.44 | 18.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| baseline | downrange | off | GROUND_IMPACT | INFEASIBLE | 124.8 | 0.0 | 5.86 | 18.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| baseline | launch | on | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | 0.0 | 397.75 | 0.0 | propellant ran out during the boostback |
| baseline | launch | off | PROPELLANT_DEPLETED | NOT_FLOWN | 157.8 | 0.0 | 397.75 | 0.0 | propellant ran out during the boostback |
| R1800_S750 (run 2) | downrange | on | GROUND_IMPACT | INFEASIBLE | 68.5 | 4.2 | 9.26 | 20.5 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1800_S750 (run 2) | downrange | off | GROUND_IMPACT | INFEASIBLE | 68.6 | 0.0 | 9.37 | 20.5 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1800_S750 (run 2) | launch | on | PROPELLANT_DEPLETED | DEPLETED | 141.5 | 0.0 | 9.40 | 0.0 | propellant ran out during the entry burn |
| R1800_S750 (run 2) | launch | off | PROPELLANT_DEPLETED | DEPLETED | 141.5 | 0.0 | 9.40 | 0.0 | propellant ran out during the entry burn |
| R1400_S1250 (run 2) | downrange | on | GROUND_IMPACT | INFEASIBLE | 81.6 | 4.2 | 10.96 | 21.4 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1400_S1250 (run 2) | downrange | off | GROUND_IMPACT | INFEASIBLE | 81.7 | 0.0 | 11.04 | 21.4 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1400_S1250 (run 2) | launch | on | GROUND_IMPACT | INFEASIBLE | 135.4 | 4.8 | 0.12 | 5.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1400_S1250 (run 2) | launch | off | GROUND_IMPACT | INFEASIBLE | 135.4 | 0.0 | 0.19 | 5.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R2200_S500 (run 1) | downrange | on | GROUND_IMPACT | INFEASIBLE | 61.2 | 4.0 | 0.14 | 0.6 | reached the ground before the gate time |
| R2200_S500 (run 1) | downrange | off | GROUND_IMPACT | INFEASIBLE | 61.3 | 0.0 | 0.13 | 0.5 | reached the ground before the gate time |
| R2200_S500 (run 1) | launch | on | GROUND_IMPACT | INFEASIBLE | 150.9 | 4.6 | 0.60 | 10.2 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R2200_S500 (run 1) | launch | off | GROUND_IMPACT | INFEASIBLE | 151.0 | 0.0 | 0.75 | 10.2 | reached the ground before the landing ignition: landing ignition: no feasible la |

## 3. What it shows

1. **No case is feasible.** In every case the entry burn reaches the landing reserve before the
   predicted peak q is within 60 kPa (entry INFEASIBLE), or the propellant runs out first.
2. **The glide works but is small.** It moves the impact by 0.1 to 0.4 km. With the placeholder fins
   (4 m^2 per axis, 25 deg) the fins can trim only 4.0 to 4.8 deg of angle of attack against the body's
   placeholder stability, and the glide is capped there in every case.
3. **The closest case is R2200_S500 (run 1) downrange:** peak q 61.2 kPa (limit 60), the landing burn
   ignites, and the booster hits the ground 140 m from the site before the gate time with 0.6 t left.
   Without the glide it is 133 m: the glide does not help here.
4. **The landing ignition planner finds no ignition** in the other cases, even when the impact is only
   124 m from the site (R1400_S1250 at the launch site): the propellant left after the entry burn
   (5.9 to 21 t) and the 10 % landing thrust do not make a landing that reaches the gate.
5. The launch-site return of the baseline still runs out of propellant in the boostback (energy,
   unchanged from P19 to P21 and Phase A).

## 4. Not yet done in RB-c (the remaining approved items)

- The P21 grid (q limit 60 to 120 kPa, entry fraction 0.30 to 0.70) on these vehicles.
- Sensitivity studies on the placeholders that bind here: fin size and limit (the trim cap), the body
  centre of pressure, the landing engine fraction.
- 100-case dispersions: only for a feasible case (none yet).

## 5. Verification

C++ builds with -Werror; ctest 3/3; pytest fast 289 passed, 2 skipped; new tests: the glide attitude
puts the normal force along the chosen direction (Python, against the RB-a aero model); --guided6 and
--replay6 are exclusive; FULL: the baseline downrange guided flight is reported honestly (entry
INFEASIBLE, reserve kept, limits respected, 64 s). The RB-a and RB-b results are unchanged after the
refactor (the controller step is shared).

# Phase RB, increment RB-c, part 2: the P21 grid and the placeholder sensitivities

**Status: COMPLETE ON LINUX, FOR OWNER REVIEW (2026-11-29). No feasible case in 105 guided 6-DoF runs.**
Part 1: `docs/reports/RB_c_GUIDED_PART1.md`. Driver: `python -m vtvl.rb_guided_study`. Outputs archived outside the
repository: `VTVL_RBc2_outputs.zip`, SHA-256 281a3b21754a49472239fd091b90ff431474aa2703bdad8fe6a685746bda3df7. Analysis of hypothetical vehicles (E3); every body,
aerodynamic, actuator and glide value is an UNRESOLVED placeholder; q limits above 60 kPa are outside H2 and show
only what a return would need; reaching the gate is not capture.

## 1. Answer to the RB-c question

**No.** With aerodynamic steering, attitude dynamics and gimbal added, no vehicle studied (the baseline and the three
Phase A near misses) reaches the approach gate under the approved criteria, at either site, across the P21 grid and
the placeholder sensitivities. Two independent blockers are found, both measured:

1. **Entry heating and load (q):** under H2 (60 kPa) the entry burn reaches the landing reserve before the predicted
   peak q is within the limit in every case; the closest is R2200_S500 (run 1) downrange at 61.2 kPa. The return
   to the launch site arrives with 135 to 158 kPa.
2. **The landing-engine arrangement:** even when the booster comes down within 30 to 360 m of the site with 6 to 23 t
   left, no landing ignition reaches the gate:
   - at the approved 10 % landing fraction the burn ignites but runs out of altitude (and nearly of propellant)
     before the gate time (R2200_S500 downrange);
   - at 20 % or 30 % the minimum throttle (40 %) gives a thrust-to-weight of about 2.4 at the dry mass: every
     ignition time ends about 11 m low and falling at about 16 m/s (diagnosed with the approved 3-DoF planner from
     the 6-DoF states at 20, 8 and 4 km).

**The glide works and is not the limit:** it moves the impact by 0.1 to 0.4 km with the placeholder fins (capped at
4.0 to 4.8 deg by their trim), and up to 10 deg of angle of attack with larger fins or a centre of pressure closer to
the centre of mass. It never rescued a case, because the two blockers above are reached first.

## 2. The P21 grid, downrange site (cell: outcome; entry burn; flown peak q)


### baseline, downrange site

| q limit \ entry fraction | 0.30 | 0.50 | 0.70 |
|---|---|---|---|
| 60 kPa (H2) | ground impact; entry infeasible; q 125 kPa | ground impact; entry infeasible; q 125 kPa | ground impact; entry infeasible; q 125 kPa |
| 80 kPa | ground impact; entry infeasible; q 125 kPa | ground impact; entry infeasible; q 125 kPa | ground impact; entry infeasible; q 125 kPa |
| 100 kPa | ground impact; entry infeasible; q 125 kPa | ground impact; entry infeasible; q 125 kPa | ground impact; entry infeasible; q 125 kPa |
| 120 kPa | ground impact; entry infeasible; q 125 kPa | ground impact; entry infeasible; q 125 kPa | ground impact; entry infeasible; q 125 kPa |

### R1800_S750, downrange site

| q limit \ entry fraction | 0.30 | 0.50 | 0.70 |
|---|---|---|---|
| 60 kPa (H2) | ground impact; entry infeasible; q 68 kPa | ground impact; entry infeasible; q 68 kPa | ground impact; entry infeasible; q 68 kPa |
| 80 kPa | gate missed; entry infeasible; q 82 kPa | gate missed; entry infeasible; q 82 kPa | gate missed; entry infeasible; q 82 kPa |
| 100 kPa | gate missed; entry complete; q 100 kPa | gate missed; entry complete; q 100 kPa | gate missed; entry complete; q 100 kPa |
| 120 kPa | ground impact; entry complete; q 120 kPa | ground impact; entry complete; q 120 kPa | ground impact; entry complete; q 120 kPa |

### R1400_S1250, downrange site

| q limit \ entry fraction | 0.30 | 0.50 | 0.70 |
|---|---|---|---|
| 60 kPa (H2) | ground impact; entry infeasible; q 82 kPa | ground impact; entry infeasible; q 82 kPa | ground impact; entry infeasible; q 82 kPa |
| 80 kPa | ground impact; entry infeasible; q 82 kPa | ground impact; entry infeasible; q 82 kPa | ground impact; entry infeasible; q 82 kPa |
| 100 kPa | gate missed; entry complete; q 100 kPa | gate missed; entry complete; q 100 kPa | gate missed; entry complete; q 100 kPa |
| 120 kPa | ground impact; entry complete; q 120 kPa | ground impact; entry complete; q 120 kPa | ground impact; entry complete; q 120 kPa |

### R2200_S500_run1, downrange site

| q limit \ entry fraction | 0.30 | 0.50 | 0.70 |
|---|---|---|---|
| 60 kPa (H2) | ground impact; entry infeasible; q 61 kPa | ground impact; entry infeasible; q 61 kPa | ground impact; entry infeasible; q 61 kPa |
| 80 kPa | gate missed; entry complete; q 80 kPa | gate missed; entry complete; q 80 kPa | gate missed; entry complete; q 80 kPa |
| 100 kPa | ground impact; entry complete; q 100 kPa | ground impact; entry complete; q 100 kPa | ground impact; entry complete; q 100 kPa |
| 120 kPa | ground impact; entry complete; q 120 kPa | ground impact; entry complete; q 120 kPa | ground impact; entry complete; q 120 kPa |


**The entry fraction changes nothing for these vehicles:** the 4 g acceleration limit caps the entry burn at every
fraction from 0.30 (checked: identical burn time and propellant). **Above H2:** R1800_S750 at 100 kPa and R2200_S500
at 80 kPa complete the entry burn and reach the gate area but miss its position tolerance (for R2200_S500 at 80 kPa:
20.4 m horizontal, 9.6 m vertical); at 120 kPa the larger burn leaves too little for the landing.

## 3. The P21 grid, launch site


### baseline, launch site

| q limit \ entry fraction | 0.30 | 0.50 | 0.70 |
|---|---|---|---|
| 60 kPa (H2) | propellant depleted; entry not_flown; q 158 kPa | propellant depleted; entry not_flown; q 158 kPa | propellant depleted; entry not_flown; q 158 kPa |
| 80 kPa | propellant depleted; entry not_flown; q 158 kPa | propellant depleted; entry not_flown; q 158 kPa | propellant depleted; entry not_flown; q 158 kPa |
| 100 kPa | propellant depleted; entry not_flown; q 158 kPa | propellant depleted; entry not_flown; q 158 kPa | propellant depleted; entry not_flown; q 158 kPa |
| 120 kPa | propellant depleted; entry not_flown; q 158 kPa | propellant depleted; entry not_flown; q 158 kPa | propellant depleted; entry not_flown; q 158 kPa |

### R1400_S1250, launch site

| q limit \ entry fraction | 0.30 | 0.50 | 0.70 |
|---|---|---|---|
| 60 kPa (H2) | ground impact; entry infeasible; q 135 kPa | ground impact; entry infeasible; q 135 kPa | ground impact; entry infeasible; q 135 kPa |
| 80 kPa | ground impact; entry infeasible; q 135 kPa | ground impact; entry infeasible; q 135 kPa | ground impact; entry infeasible; q 135 kPa |
| 100 kPa | ground impact; entry infeasible; q 135 kPa | ground impact; entry infeasible; q 135 kPa | ground impact; entry infeasible; q 135 kPa |
| 120 kPa | ground impact; entry infeasible; q 135 kPa | ground impact; entry infeasible; q 135 kPa | ground impact; entry infeasible; q 135 kPa |

### R2200_S500_run1, launch site

| q limit \ entry fraction | 0.30 | 0.50 | 0.70 |
|---|---|---|---|
| 60 kPa (H2) | ground impact; entry infeasible; q 151 kPa | ground impact; entry infeasible; q 151 kPa | ground impact; entry infeasible; q 151 kPa |
| 80 kPa | ground impact; entry infeasible; q 151 kPa | ground impact; entry infeasible; q 151 kPa | ground impact; entry infeasible; q 151 kPa |
| 100 kPa | ground impact; entry infeasible; q 151 kPa | ground impact; entry infeasible; q 151 kPa | ground impact; entry infeasible; q 151 kPa |
| 120 kPa | ground impact; entry infeasible; q 151 kPa | ground impact; entry infeasible; q 151 kPa | ground impact; entry infeasible; q 151 kPa |


The baseline still runs out of propellant in the boostback (energy). The two near misses reach the descent but arrive
at 135 and 151 kPa whatever the limit, because the entry burn reaches the landing reserve first.

## 4. Placeholder sensitivity (one change at a time; H2 limit 60 kPa)


| Vehicle | Site | Change | Result | Max alpha [deg] | Impact from site [km] | Propellant left [t] | Reason |
|---|---|---|---|---|---|---|---|
| R2200_S500_run1 | downrange | fin area x2 (8 m^2) | ground impact; entry infeasible; q 61 kPa | 8.1 | 0.18 | 0.8 | reached the ground before the gate time |
| R2200_S500_run1 | downrange | fin area x4 (16 m^2) | ground impact; entry infeasible; q 61 kPa | 10.0 | 0.30 | 0.4 | reached the ground before the gate time |
| R2200_S500_run1 | downrange | centre of pressure 45 m | propellant depleted; entry infeasible; q 61 kPa | 2.8 | 0.33 | 0.0 | propellant ran out during the landing burn |
| R2200_S500_run1 | downrange | centre of pressure 32 m | ground impact; entry infeasible; q 61 kPa | 7.2 | 0.33 | 0.7 | reached the ground before the gate time |
| R2200_S500_run1 | downrange | landing fraction 0.20 | ground impact; entry complete; q 60 kPa | 4.1 | 0.36 | 22.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R2200_S500_run1 | downrange | landing fraction 0.30 | ground impact; entry complete; q 60 kPa | 4.1 | 0.36 | 22.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R2200_S500_run1 | downrange | no glide | ground impact; entry infeasible; q 61 kPa | 0.0 | 0.13 | 0.5 | reached the ground before the gate time |
| R2200_S500_run1 | launch | fin area x2 (8 m^2) | ground impact; entry infeasible; q 151 kPa | 9.1 | 0.56 | 10.2 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R2200_S500_run1 | launch | fin area x4 (16 m^2) | ground impact; entry infeasible; q 151 kPa | 10.0 | 0.56 | 10.2 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R2200_S500_run1 | launch | centre of pressure 45 m | ground impact; entry infeasible; q 151 kPa | 3.0 | 0.77 | 10.2 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R2200_S500_run1 | launch | centre of pressure 32 m | ground impact; entry infeasible; q 151 kPa | 9.6 | 0.30 | 10.2 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R2200_S500_run1 | launch | landing fraction 0.20 | ground impact; entry infeasible; q 151 kPa | 4.6 | 0.60 | 10.2 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R2200_S500_run1 | launch | landing fraction 0.30 | ground impact; entry infeasible; q 151 kPa | 4.6 | 0.60 | 10.2 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R2200_S500_run1 | launch | no glide | ground impact; entry infeasible; q 151 kPa | 0.0 | 0.75 | 10.2 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1400_S1250 | launch | fin area x2 (8 m^2) | ground impact; entry infeasible; q 135 kPa | 9.6 | 0.12 | 5.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1400_S1250 | launch | fin area x4 (16 m^2) | ground impact; entry infeasible; q 135 kPa | 10.0 | 0.12 | 5.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1400_S1250 | launch | centre of pressure 45 m | ground impact; entry infeasible; q 135 kPa | 3.1 | 0.22 | 5.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1400_S1250 | launch | centre of pressure 32 m | ground impact; entry infeasible; q 135 kPa | 10.0 | 0.03 | 5.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1400_S1250 | launch | landing fraction 0.20 | ground impact; entry infeasible; q 135 kPa | 4.8 | 0.12 | 5.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1400_S1250 | launch | landing fraction 0.30 | ground impact; entry infeasible; q 135 kPa | 4.8 | 0.12 | 5.9 | reached the ground before the landing ignition: landing ignition: no feasible la |
| R1400_S1250 | launch | no glide | ground impact; entry infeasible; q 135 kPa | 0.0 | 0.19 | 5.9 | reached the ground before the landing ignition: landing ignition: no feasible la |

## 5. What is left (the RB-11 levers, for the owner)

1. **The landing-engine arrangement** (the newly identified blocker): a lower minimum throttle or fewer landing
   engines with enough propellant, so that the landing can arrive slowly; the S-08 / P19-13 values (landing fraction
   0.10, minimum throttle 0.40) are UNRESOLVED placeholders and decide this.
2. **The entry load:** more lift during entry, or an earlier, longer entry burn with a larger landing reserve, or a
   different q limit (H2 is the owner's requirement, not changed here).
3. **An optimised guidance** instead of the approved sequence (burn, glide, burn).
4. **A different mission** (for example a lower staging speed than Phase A studied).

Dispersions (RB-09) are not run: there is no feasible case to disperse.

## 6. Verification

The driver's grid and labels are tested (`python/tests/test_rb_guided_study.py`); every run is the tested guided
model of part 1. Linux GCC 13: ctest 3/3, pytest fast passed (see the run record in DECISIONS.md).

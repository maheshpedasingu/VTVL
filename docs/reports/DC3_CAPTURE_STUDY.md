# DC-3: the booster's tower capture from the flown gate state (study report)

**ANALYSIS, HYPOTHETICAL VEHICLE (E3). A STUDY: nothing is adopted.**
- Owner's decisions of 2026-12-06:
  - "1 engine, min throttle 0.25 (Recommended)" for reconciling DC1-D1;
  - then "Study a faster capture (Recommended)";
  - then "End the burn at the arms (Recommended)" (section 7).
- Every value is an UNRESOLVED placeholder.
- Code: `python/vtvl/dc3_capture_study.py`. Results: `runs/dc3_capture_study/`.

## 1. Answer

**The booster cannot be caught with the propellant it has, wherever the landing burn ends.**

| Landing burn ends at | Propellant on arrival (6-DoF) | DC-1's capture needs (best of 54 approach variants, unlimited propellant) | On the real propellant |
| --- | --- | --- | --- |
| S-08's gate (centre of mass 200 m up) | 5.34 t | 14.1 t (DC-1's own settings: 18.7 t) | flame-out at 11.5 to 12.6 s, before contact |
| DC-1's alignment height (135.4 m up, section 7) | 6.88 t | 21.4 t (DC-1's own settings: 24.5 t) | flame-out at 15.4 to 15.7 s, before contact |

- **The landing burn is not the problem.** Ending 65 m lower costs almost nothing: the best plan arrives with 7.34 t
  instead of 7.26 t.
- **The capture is.** DC-1's booster capture holds the vehicle above the arms until it is aligned, then descends
  slowly. It needs 30 to 50 s of near-hover, and one engine near hover burns about 0.46 t/s.

DC1-D1 (the capture's engine setting) is not reconciled, and the booster catch stays infeasible.

## 2. The engine setting (a correction to my recommendation)

**The chosen setting fails the cut-off.** The owner chose one of the two landing engines at a minimum throttle of
0.25 (my recommendation). At 0.25 the minimum thrust is 0.89 of the weight. DC-1 cuts the engine only once the arms
carry their share (`support_fraction`), and at that minimum they never do. The capture failed with unlimited
propellant: "engine never cut off".

**My error.** I recommended 0.25 on hovering alone.

**The study's setting.** A minimum of **0.22** (0.79 of the weight, about DC-1's own 0.81) captures, so the study uses
0.22.

| Minimum throttle (1 engine) | Minimum thrust / weight | From DC-1's nominal gate, unlimited propellant |
| --- | --- | --- |
| 0.25 | 0.89 | not captured: the engine never cuts off |
| 0.22 | 0.79 | captured, cut-off 28.8 s, 12.8 t used |
| 0.20 | 0.71 | captured, 28.1 s, 12.6 t |
| 0.15 | 0.54 | captured, 27.8 s, 12.4 t |

**For comparison**, DC-1's own baseline booster, flown with propellant counted (Isp 311 s), uses 13.4 t to cut-off at
29 s. DC-1 never counted the booster's propellant: its configuration assumes 15 t of residual propellant, and its
capture runs did not track it.

## 3. The hand-over

**The flight.** The guided 6-DoF flight of the margin plan igniting at 481.3 s, to the plan's end (495.03 s, gate
reached).

**The state in DC-1's tower frame** (x east, y north, z up; the S-08 tower point on the catch axis):
- the centre of mass at (12.47, 0.00, 202.5) m;
- the velocity (1.67, −0.01, −2.40) m/s;
- the body axis as flown;
- 144.45 t, of which 5.34 t is propellant.

**The flown rates** are 0.009 and −0.009 rad/s about the transverse axes. They are set to zero, as DC-6d did for the
spacecraft.

**A second mismatch: the gate's height.** S-08's gate puts the **centre of mass** 100 m above the catch point. DC-1's
gate puts the **hardpoints** 100 m above the arm seat. With the hardpoints 35 m above this booster's centre of mass,
the flown booster starts its capture about 35 m higher than DC-1's nominal case. The capture therefore takes 43 s
instead of 29.

## 4. A faster capture

**The grid** (54 variants of DC-1's booster approach placeholders, 1 engine at 0.22):
- descent speed near the arms 0.5, 0.8, 1.0 m/s;
- top speed 12, 20, 30 m/s;
- braking 1.5, 3, 5 m/s²;
- align hold 6 or 3 m.

**With the real 5.34 t**, none is captured: all 54 abort before contact, out of propellant at 11.5 to 12.6 s.

**With unlimited propellant**, 10 of 54 are captured. The other 44 fail as follows:
- 33 abort before contact;
- 10 are not at rest within the settling time (CAP-7);
- 1 arrives too fast (CAP-2).

The least propellant among the captured ones:

| Descent speed | Top speed | Braking | Align hold | Cut-off | Propellant |
| --- | --- | --- | --- | --- | --- |
| 0.8 m/s | 12 m/s | 5 m/s² | 6 m | 31.8 s | **14.1 t** |
| 0.8 | 20 | 1.5 | 6 | 37.3 s | 16.4 t |
| 0.8 | 12 | 1.5 | 6 | 37.9 s | 16.7 t |
| 1.0 | 20 | 3 | 6 | 39.0 s | 17.1 t |
| 0.5 (DC-1) | 12 (DC-1) | 1.5 (DC-1) | 6 (DC-1) | 43.1 s | 18.7 t |

## 5. Why: a rough bound (my estimate, not a simulation)

- **The cost of time.** Any capture's thrust has to carry the weight for its whole duration. One engine near hover
  burns about 0.46 t/s (W / (Isp·g0), with W = 1.42 MN), so each second costs about 0.46 t.
- **The ideal descent.** A free fall from the flown gate, then full braking to rest at the arms (2.57 g net), takes
  about 6 s, roughly 3 t.
- **The final approach.** The last metres onto the arms (at most 1 m/s, aligned) take several seconds more.
- **So 5.34 t is at best marginal** even for a capture guidance built for minimum time. DC-1's guidance, built for
  care rather than time, needs about three times that.

## 6. Options at the S-08 gate (superseded by section 7)

The owner chose to end the landing burn at the arms.

## 7. Ending the landing burn at the arms (2026-12-06)

### 7.1 The case

**N2_t0.30_arms.** This is N2_t0.30_cut with the gate lowered to where DC-1's booster capture must be aligned before
the body's lower end passes the arms:
- the hardpoints h_clear (69.5 m) above the seat (100.9 m);
- so the centre of mass 35.03 m lower, at **135.37 m** on the catch axis (`landing_opt.ARMS_GATE_HEIGHT_M`);
- the S-08 box is unchanged.

### 7.2 The landing burn (stage 2b planner, the same glide)

**The window** runs from 479.3 to 484.8 s, 2.75 to 1.10 km above the new end point.

**The best burn** ignites at 1.10 km and leaves **7.34 t**.
- The 80-node mesh changes the propellant by +0.008 %, but that solve stopped at its iteration limit.
- The trust-constr cross-check converged.
- The point-mass replay ends inside the box.

### 7.3 The margin plans flown in 6-DoF

Plans were found at 481.3 to 484.3 s. **The one at 484.3 s reaches the end point:**
- 3.11 m horizontal, 2.6 m low;
- 0.86 m/s sideways, 2.5 m/s down;
- 6.88 t left.

The other six miss: 5.4 to 46 m off horizontally, and 4.9 to 23 m/s sideways.

### 7.4 The capture from that state

**The hand-over** in the tower frame:
- the centre of mass at (10.08, −2.46, 132.81) m;
- the velocity (0.45, −0.74, −2.51) m/s;
- 145.98 t, of which 6.88 t is propellant.

**DC-1's approach:**
- on 6.88 t: a flame-out at 15.4 s, before contact;
- with unlimited propellant: captured, cut-off at 57.0 s, using **24.5 t**.

**The grid of section 4, with unlimited propellant:** 13 of 54 are captured; the other 41 abort before contact. The
best reaches contact at 47.4 s and cut-off at 49.3 s, using **21.4 t**.

**Why it is slower than from S-08's gate.** The booster arrives 3.1 m off the catch axis, and DC-1 holds it above the
arms until it is within 0.5 m. The lateral guidance (`lat_wn` 0.6 rad/s, 1.5 m/s², 1.5 m/s) is not in the grid.

### 7.5 What would be needed (owner's decision; nothing done)

1. **A capture guidance built for minimum time.** For example, fall and brake onto the alignment height, then a short
   final descent. By the estimate of section 5, this might fit in 5 to 7 t. That is marginal against 6.88 t, and it
   is a redesign of DC-1's booster capture.
2. **A landing burn that ends aligned.** Plan to a lateral box of about ±0.5 m on the catch axis, so DC-1's hold is
   short. The 6-DoF tracking error was 1 to 4 m at the end of the burn, so the tracking would need to improve too.
3. **More propellant on arrival** (a vehicle question, beyond DC-3).
4. **Record DC-3's catch as infeasible by propellant.** The return reaches both end points; the catch does not.

## 8. Not claimed

No real booster is shown to be caught or to be uncatchable. The bound in section 5 is an estimate.

# DC-4b: the final approach to docking (specification)

**Status: APPROVED (2026-12-04; answers "20 m, 0.05 m/s, 10 s pulses (Recommended)" and "Yes, adopt and recheck DC-4c
(Recommended)"). Built and adopted: `docs/reports/DC4B_FINAL_APPROACH.md`. As built, each pulse's Newton correction
is 3-D (the pulse is short), and the docking criterion is checked against the approach speed before flying.**
- Owner's direction of 2026-12-04: "DC-4b final approach (Recommended)", the first open item of the DC-4b report
  (section 5).
- Analysis of hypothetical vehicles (E3): point masses, impulsive burns, J2 gravity, no drag. Every new value is an
  UNRESOLVED placeholder.

## 1. The problem

**Today the closing brakes at the moment of contact.** DC-4b's closing is an HCW two-impulse transfer of half an
orbit from the hold point (1 km behind) straight to contact. Its second impulse stops the relative motion at
contact, so the "relative speed at contact" passes DC4-04 (≤ 0.10 m/s) only because the model brakes at the
instant of contact. Just before, the tanker approaches at 0.29 to 0.30 m/s, three times the criterion. A real
docking arrives at its docking speed. Nothing stops it at the port.

## 2. Fundamental issues stated first

1. **A straight line in the rotating frame is not a free trajectory.** Moving along the V-bar (the spacecraft's
   velocity direction) at speed v gives a Coriolis acceleration of 2nv radially, where n is the orbital rate. That
   is 1.2e-4 m/s² at 0.05 m/s, so holding the line needs thrust. With impulsive burns it is held by small pulses: a
   "pulsed straight-line approach". The lateral error between pulses must stay inside DC4-04's 0.20 m.
2. **Contact is reached at speed, so the criterion now means what it says.** The relative speed at contact is the
   approach speed, not a braked zero. DC4-04 itself is unchanged.
3. **The timeline moves.** The approach adds a standoff hold and a slow straight-line leg, and DC-4c's transfer
   starts later. DC-4c's plan has to be re-checked. DC-6e is only affected if DC-4c's fill or timing change what the
   spacecraft carries at TLI.

## 3. Proposed decisions

| ID | Proposal |
| --- | --- |
| FA-01 | **Closing to a standoff, not to contact.** DC-4b's HCW closing (half an orbit from the hold point) ends at a **standoff 20 m behind on the V-bar**, (0, −20, 0) m in the spacecraft's LVLH frame, and stops there (UNRESOLVED). This is the same machinery, with a new target point. |
| FA-02 | **Pulsed straight-line approach from the standoff to contact** along +V-bar at a **closing speed of 0.05 m/s** (half the 0.10 m/s criterion; UNRESOLVED). **A pulse every 10 s** (UNRESOLVED) re-targets the next waypoint on the line by an HCW two-impulse step: the first impulse aims at the waypoint 10 s ahead, corrected by Newton on the propagated relative position, and the second becomes part of the next pulse. Contact is when the along-track separation reaches 0 (point masses). The speed is not braked at contact. |
| FA-03 | **Docking check (DC4-04, unchanged)**, at contact: relative speed ≤ 0.10 m/s, lateral offset ≤ 0.20 m. Misalignment is still not computed (attitude assumed held, as DC4-04 allows). Also reported: the largest lateral offset during the approach, the approach's dv and its duration. |
| FA-04 | **Option on `vtvl_orbit rendezvous`:** `--final-approach STANDOFF_M SPEED_MPS PULSE_S`. Off by default, so DC-4b is unchanged. With the owner's approval of FA-05, DC-4c's driver turns it on. |
| FA-05 | **Consequences.** (a) Rerun DC-4b's seven days with the approach and report the change in dv, propellant and contact time. (b) Rerun DC-4c's plan per longitude and report whether the tanker count (N = 1), the fill (149.0 t before TLI) or the TLI timing change. (c) Rerun DC-6e only if (b) changes what the spacecraft carries at TLI. |
| FA-06 | **Verification.** (a) Point mass: the pulsed approach against the closed-form HCW solution of each pulse (1e-9 m), and the line held. (b) J2: the C++ burns re-flown by DC-4b's independent SciPy reference end at the same contact (DC-4b's tolerances). (c) With the option off, DC-4b's tests and numbers are unchanged. (d) Determinism. (e) Invalid settings are refused: standoff ≤ 0, speed ≤ 0 or above the criterion, pulse ≤ 0. |

## 4. Expected result, stated before running (to be checked, not assumed)

- **Duration:** 20 m at 0.05 m/s is 400 s, 40 pulses.
- **dv:** the Coriolis correction costs about 2nv × 400 s ≈ 0.05 m/s, plus starting and per-pulse dv of the order of
  0.1 m/s in total. That is negligible against DC-4b's 46 to 68 m/s.
- **Lateral offset:** centimetres.
- **DC-4c:** contact moves by a few minutes. N, the fill and the TLI should not change, but this is checked, not
  assumed.

## 5. Not claimed

No real vehicle is shown to dock. Point masses with attitude assumed held, no navigation or execution errors.

# DC-4b: the final approach to docking (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).**
- Spec: `docs/specs/DC4B_FINAL_APPROACH.md`, approved 2026-12-04: "20 m, 0.05 m/s, 10 s pulses (Recommended)" and
  "Yes, adopt and recheck DC-4c (Recommended)".
- Model: point masses, impulsive burns, J2 gravity, no drag, no navigation or execution errors; attitude assumed
  held.
- Every value is an UNRESOLVED placeholder.

## 1. Answer

**The tanker now reaches the spacecraft at 0.05 m/s and docks without being braked at contact.** This holds on
all seven of DC-4b's days and on DC-4c's plan at each tower.

| Tanker launch | Contact (UTC) | Total dv (was) | Extra propellant | Contact speed | Lateral at contact | Largest lateral on the line | Approach dv |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 2027-01-28 | 2027-01-30 19:05:53 | 67.16 (67.08) m/s | 3.8 kg | 0.050 m/s | < 1 mm | 1.0 cm | 0.097 m/s |
| 2027-01-29 | 2027-01-31 04:39:23 | 46.36 (46.27) | 3.8 | 0.050 | < 1 mm | 1.2 cm | 0.098 |
| 2027-01-30 | 2027-01-31 14:12:03 | 63.22 (63.13) | 4.0 | 0.050 | < 1 mm | 2.8 cm | 0.101 |
| 2027-01-31 | 2027-02-08 16:22:11 | 53.22 (53.13) | 4.0 | 0.050 | < 1 mm | 2.6 cm | 0.101 |
| 2027-02-01 | 2027-02-09 01:12:45 | 67.62 (67.53) | 3.8 | 0.050 | < 1 mm | 1.1 cm | 0.098 |
| 2027-02-02 | 2027-02-09 10:47:09 | 54.06 (53.98) | 3.8 | 0.050 | < 1 mm | 0.2 cm | 0.096 |
| 2027-02-03 | 2027-02-09 20:20:30 | 63.19 (63.10) | 3.8 | 0.050 | < 1 mm | 0.6 cm | 0.097 |

- **The approach:** the closing now stops at rest 20 m behind the spacecraft. Then 40 pulses, 10 s apart, carry the
  tanker along the spacecraft's flight direction at 0.05 m/s to contact.
- **What it adds:** 400 s and about 0.1 m/s.
- **DC4-04 now means what it says.** The speed at contact is the approach speed, half the 0.10 m/s criterion, not a
  braked zero. DC-4b's version approached at 0.29 to 0.30 m/s and was stopped at the instant of contact.
- **A side effect:** the lateral offset at contact falls from DC-4b's 0 to 5.7 cm to under 1 mm. The short pulses
  control the cross-track position, which a half-orbit leg cannot.

## 2. DC-4c with the approach (FA-05)

DC-4c's driver now flies the approach (`dc4c_campaign.FINAL_APPROACH`). Its plan, rerun at each tower:

| Tower | Tankers | Spacecraft launch | Fill before TLI | Transfer ends before TLI (was) | Hand-over to DC-6 |
| --- | --- | --- | --- | --- | --- |
| 0° | 1 | 2027-01-24 | 149.0 t | 19.44 h (19.55 h) | identical |
| 330° | 1 | 2027-01-24 | 149.0 t | 20.92 h (21.03 h) | identical |
| 225° | 1 | 2027-01-24 | 149.0 t | 4.71 h (4.82 h) | identical |

- **Small changes:** the tanker uses 3.8 kg more, the waiting spacecraft boils off 0.5 kg more in the extra 400 s,
  and the transfer delivers 0.2 kg less.
- **The fill target is still met exactly.** So the spacecraft's state and mass at TLI are identical to the digit,
  and DC-6e is unchanged (FA-05 c: not rerun).
- The J2/G3 difference at contact (DC-4c's open item) moves from 354 to 356 m at 0°.

## 3. Verification (FA-06)

| Check | Result |
| --- | --- |
| (a) Point mass: contact at the approach speed, on the line | **Pass.** 40 pulses, 400 s, 0.05 m/s at contact, under 1 mm lateral, under 5 cm on the line; contact exactly 400 s after DC-4b's (`DC4Rendezvous.FinalApproachReachesContactAtItsSpeedOnTheLine`). Each pulse's first guess is the HCW impulse already checked against the closed-form CW solution (1e-9 m), then corrected by Newton on the propagated state to 1 mm. |
| (b) J2: the C++ burns re-flown by the independent SciPy reference | **Pass.** Contact within 5 cm, relative speed 0.05 ± 0.002 m/s (`test_final_approach_j2_replay_reaches_contact_at_its_speed`). |
| (c) Option off: DC-4b unchanged | **Pass.** Existing tests unchanged; the off run is DC-4b's. |
| (d) Determinism | **Pass**, as DC-4b. |
| (e) Refusals | **Pass.** Negative standoff, zero speed, speed above 0.10 m/s, zero pulse, standoff beyond the hold point (`DC4Rendezvous.InvalidFinalApproachIsRefused`). |

**Code:**
- `rendezvous::Plan::standoff`, `approach_speed`, `pulse_s` (off when the standoff is 0).
- `vtvl_orbit rendezvous --final-approach STANDOFF SPEED PULSE`.
- `dc4b_rendezvous --final-approach`; `dc4c_campaign.FINAL_APPROACH = (20, 0.05, 10)`.

## 4. Still open (DC-4b/4c)

- **The targeted raise:** the transfer to the hold point costs up to 34 m/s.
- **The J2/G3 difference at docking** (about 250 to 370 m).
- **Separation after the transfer.**
- **Drag at 170 km.**

## 5. Not claimed

No real vehicle is shown to dock. Point masses, attitude assumed held, no navigation or execution errors.

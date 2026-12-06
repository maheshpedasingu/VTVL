# DC-4b: the targeted raise to the hold point (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).**
- Spec: `docs/specs/DC4B_TARGETED_RAISE.md`, approved 2026-12-04, with amendment TR-A1 (the corrected Hohmann).
- Model: point masses, impulsive burns, J2 gravity, no drag, no navigation or execution errors.
- Every value is an UNRESOLVED placeholder.
- All runs include the final approach (`docs/reports/DC4B_FINAL_APPROACH.md`).

## 1. Answer

**The rendezvous now costs 44 to 52 m/s instead of 46 to 68 m/s, saving 88 to 852 kg of the tanker's propellant,
and docks on every day.**

| Tanker launch | Total dv (before) | Transfer to the hold point (before) | Propellant saved | Contact (UTC) | Wait changed by |
| --- | --- | --- | --- | --- | --- |
| 2027-01-28 | 51.66 (67.16) m/s | 5.75 (33.91) m/s | 690 kg | 2027-01-30 19:06:30 | +635 s |
| 2027-01-29 | 44.39 (46.36) | 3.08 (7.22) | 88 | 2027-01-31 04:39:42 | +152 |
| 2027-01-30 | 49.62 (63.22) | 3.07 (27.66) | 606 | 2027-01-31 14:12:22 | +527 |
| 2027-01-31 | 49.54 (53.22) | 6.33 (14.76) | 164 | 2027-02-08 16:22:54 | +288 |
| 2027-02-01 | 48.48 (67.62) | 2.88 (34.36) | 852 | 2027-02-09 01:54:57 | +652 |
| 2027-02-02 | 47.84 (54.06) | 5.03 (18.91) | 278 | 2027-02-09 10:47:02 | +540 |
| 2027-02-03 | 50.85 (63.19) | 4.83 (27.66) | 550 | 2027-02-09 20:20:45 | +583 |

Every day docks at 0.05 m/s, under 1 mm lateral, with the final approach.

## 2. What was found on the way (stated, not hidden)

1. **TR-01 as approved gave mixed results.** It corrected the raise burn to reach the hold point at the Hohmann
   arrival time. Holding that time forced a large stop burn at arrival (12 to 61 m/s). That saved 0.36 to 0.56 t on
   four days and cost up to 2 t more on three. It is not kept.
2. **The cause of the 3 to 24 km shortfall** is J2 shrinking the Hohmann transfer, not where the raise aims. Aiming
   at the spacecraft's radius at arrival instead of at the burn left the tanker 10 to 16 km low (tried, removed).
3. **TR-A1 (adopted):**
   - the phasing wait and the raise burn's size are solved together, so the tanker's apogee is on the hold point;
   - the arrival time is free: the wait moves by 2.5 to 11 minutes;
   - raise 2 circularises, as before;
   - the short transfer to the hold point is kept to clean up the rest (3 to 6 m/s).

## 3. DC-4c with the targeted raise (TR-04)

| Tower | Tankers | Spacecraft launch | Rendezvous propellant (before) | Tanker left after the transfer (before) | Transfer ends before TLI | Hand-over to DC-6 |
| --- | --- | --- | --- | --- | --- | --- |
| 0° | 1 | 2027-01-24 | 2.32 (3.01) t | 51.86 (51.17) t | 19.43 h | identical |
| 330° | 1 | 2027-01-24 | 2.32 (3.01) t | 51.85 (51.16) t | 20.91 h | identical |
| 225° | 1 | 2027-01-24 | 2.32 (3.01) t | 51.95 (51.26) t | 4.70 h | identical |

- The spacecraft's fill and its state at TLI are unchanged, so DC-6e stands (TR-04 c: not rerun).
- The tanker keeps 0.69 t more, all of it above its 3.3 t reserve.

## 4. Verification (TR-05)

| Check | Result |
| --- | --- |
| (a) Point mass: the solved raise equals the Hohmann | **Pass.** Correction under 1 mm/s, the wait's change under 1 s, the arrival on the hold point, the same total dv (`DC4Rendezvous.TargetedRaiseEqualsTheHohmannInAPointMassField`). |
| (b) J2: the C++ burns re-flown by the independent SciPy reference | **Pass.** Same contact (25 cm, 1 mm/s), arrival on the hold point, lower dv (`test_targeted_raise_j2_replay_and_saving`). |
| (c) Option off: DC-4b unchanged | **Pass.** Existing tests unchanged. |
| (d) Determinism | **Pass**, as DC-4b. |
| (e) Convergence | Newton to 1 m in 2 to 3 iterations on every day; a non-converged raise is refused with the reason. |

**Code:**
- `rendezvous::Plan::targeted_raise`, and `Result::raise_correction`, `raise_wait_change_s`, `raise_iterations`.
- `vtvl_orbit rendezvous --targeted-raise`.
- `dc4b_rendezvous --targeted-raise`; `dc4c_campaign.TARGETED_RAISE = True`.

## 5. Still open (DC-4b/4c)

The J2/G3 difference at docking, separation after the transfer, and drag at 170 km.

## 6. Not claimed

No real vehicle is shown to rendezvous. Point masses, attitude assumed held, no navigation or execution errors.

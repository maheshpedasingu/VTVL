# DC-4b: the rendezvous flown in G3 (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).**
- Spec: `docs/specs/DC4B_G3_RENDEZVOUS.md`, approved 2026-12-04: "Approve and adopt for DC-4c (Recommended)".
- Model: point masses, impulsive burns, G3 gravity (Earth J2, plus the JPL Horizons Moon and Sun, as DC-5a), no
  drag, no navigation or execution errors.
- All runs include the final approach and the targeted raise.
- Every value is an UNRESOLVED placeholder.

## 1. Answer

**The tanker now docks with the spacecraft that goes on to the TLI.**
- With both craft flown in G3, the spacecraft at contact is the G3 coast's spacecraft to **2 mm** at each tower.
- The earlier gap was the J2 spacecraft against the G3 one: 36 to 109 m on DC-4c's chosen days, 250 to 370 m on
  other days.
- The rendezvous itself barely changes, as expected.

| Tanker launch | Total dv, J2 → G3 | Propellant change | Contact (UTC, G3) | Docking |
| --- | --- | --- | --- | --- |
| 2027-01-28 | 51.66 → 51.66 m/s | 0 kg | 2027-01-30 19:06:30 | 0.05 m/s, < 0.1 mm |
| 2027-01-29 | 44.39 → 44.38 | −1 | 2027-01-31 04:39:41 | same |
| 2027-01-30 | 49.62 → 49.61 | −1 | 2027-01-31 14:12:19 | same |
| 2027-01-31 | 49.54 → 49.03 | −23 | 2027-02-08 16:22:41 | same |
| 2027-02-01 | 48.48 → 48.43 | −2 | 2027-02-09 01:54:40 | same |
| 2027-02-02 | 47.84 → 47.94 | +5 | 2027-02-09 10:47:02 | same |
| 2027-02-03 | 50.85 → 50.83 | −1 | 2027-02-09 20:20:45 | same |

The seven days take 21 s instead of 10 s.

## 2. DC-4c in G3 (G3R-04)

| Tower | Tankers | Spacecraft launch | Rendezvous propellant | Transfer ends before TLI | Rendezvous spacecraft vs G3 coast at contact | Hand-over to DC-6 |
| --- | --- | --- | --- | --- | --- | --- |
| 0° | 1 | 2027-01-24 | 2.32 t | 19.43 h | 2.1 mm (J2 was 42 m) | identical |
| 330° | 1 | 2027-01-24 | 2.32 t | 20.91 h | 2.1 mm (J2 was 36 m) | identical |
| 225° | 1 | 2027-01-24 | 2.32 t | 4.70 h | 2.2 mm (J2 was 109 m) | identical |

- **DC-6e does not need rerunning.** The spacecraft's state at TLI is unchanged (its coast was already G3), so DC-6e
  stands (G3R-04 c).
- **Docking momentum is still not modelled.** The tanker's 0.05 m/s arrival would change the spacecraft's velocity
  by about 0.025 m/s.

## 3. Verification (G3R-05)

| Check | Result |
| --- | --- |
| (a) The rendezvous's spacecraft at contact against a separate `propagate g3` | **Pass**: 0.4 mm (test), 2 mm (DC-4c) |
| (b) The C++ burns re-flown in the independent Python G3 (`orbit.HorizonsTable`, J2, Moon, Sun; SciPy DOP853) | **Pass**: the spacecraft within 0.4 mm, contact within 0.1 mm, at 0.05 m/s (`test_g3_rendezvous_reaches_the_g3_spacecraft`, full) |
| (c) Option off: J2, DC-4b unchanged | **Pass** |
| (d) Determinism | **Pass**, as DC-4b |
| (e) `--g3` without `--epoch`, `--epoch` without `--g3`, `--g3` with `--pointmass` | **Refused** (`test_g3_option_refusals`) |

**What the change needed:**
- The LVLH frame's rotation and the local circular speed now take the time, because the Moon and Sun terms depend
  on it.
- The driver propagates the spacecraft to the tanker's insertion in G3.

**Code:**
- `vtvl_orbit rendezvous --g3 MOON SUN --epoch TDB_S`.
- `dc4b_rendezvous --g3`.
- `dc4c_campaign.G3_RENDEZVOUS = True`; its check `rendezvous_vs_g3_at_contact_m`.

## 4. Still open (DC-4b/4c)

Separation after the transfer; drag at 170 km; docking momentum.

## 5. Not claimed

No real vehicle is shown to rendezvous. Point masses, attitude assumed held, no navigation or execution errors.

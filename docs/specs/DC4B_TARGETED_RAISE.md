# DC-4b: the targeted raise to the hold point (specification)

**Status: APPROVED (2026-12-04, "Approve and adopt (Recommended)"); TR-01 replaced by TR-A1 (2026-12-04, "Adopt the
corrected Hohmann (Recommended)"); built and adopted: `docs/reports/DC4B_TARGETED_RAISE.md`.**
- Owner's direction of 2026-12-04: "Targeted raise (Recommended)", the second open item of the DC-4b report
  (section 5).
- Analysis of hypothetical vehicles (E3): point masses, impulsive burns, J2 gravity, no drag. Every value is an
  UNRESOLVED placeholder.

## 1. The problem

**The tanker arrives 3 to 24 km below the spacecraft, and pays for it.** DC-4b's raise is a Hohmann transfer from
the 170 km phasing orbit up to the spacecraft's instantaneous radius. Under J2 the spacecraft's radius oscillates by
about 10 km, as does the phasing orbit's. The HCW transfer to the hold point (half an orbit) then has to remove that
offset, and it costs 7 to 34 m/s over the seven days: up to half of the whole rendezvous (46 to 68 m/s).

## 2. Fundamental issues stated first

1. **The arrival is set by the raise, not by the transfer after it.** Aiming the raise itself at the hold point
   removes the offset where it is made.
2. **The raise is about half an orbit, so it cannot move the cross-track position** (z(T) = −z0, as DC-4b's
   half-orbit legs). The targeting is therefore in-plane only (radial and along-track). The plane is still corrected
   in the hold, as now.
3. **The phasing wait is solved assuming the Hohmann raise.** It stays so, as the first guess of the targeted raise.
   If the targeting needs a large change, the wait and the raise would have to be solved together; that is reported
   if it happens.

## 3. Proposed decisions

| ID | Proposal |
| --- | --- |
| TR-01 | **Targeted raise.** The first raise burn is the Hohmann impulse, then corrected (along-track and radial; Newton on the propagated J2 states, to 1 mm) so that after the same transfer time the tanker is at the hold point, (0, −1000, 0) m in the spacecraft's LVLH frame. The second raise burn stops the relative motion there, so it arrives at rest at the hold point. |
| TR-02 | **The transfer to the hold point is then not flown** (it would be a zero leg). The hold, its plane correction and the closing are unchanged. With the final approach on, that is unchanged too. |
| TR-03 | **Option on `vtvl_orbit rendezvous`:** `--targeted-raise`, off by default, so DC-4b is unchanged. If approved for adoption (TR-04), DC-4c's driver turns it on. |
| TR-04 | **Consequences.** (a) Rerun DC-4b's seven days and report the dv and propellant saved per day. (b) Rerun DC-4c per longitude: tanker count, fill, the TLI's timing, and what the tanker keeps. (c) Rerun DC-6e only if the spacecraft's state at TLI changes. |
| TR-05 | **Verification.** (a) Point mass: the targeted raise equals the Hohmann (the correction is about zero) and arrives on the hold point (1 mm). (b) J2: the C++ burns re-flown by DC-4b's independent SciPy reference reach the same contact. (c) Option off: DC-4b unchanged. (d) Determinism. (e) The Newton correction's convergence reported; a non-converged raise is refused with the reason. |

## 4. Expected result, stated before running (to be checked, not assumed)

The transfer to the hold point's 7 to 34 m/s should mostly disappear. The targeted raise should cost about as much
as the Hohmann plus the difference in radius (a few m/s per 10 km). So the rendezvous should cost roughly 35 to
40 m/s instead of 46 to 68 m/s, saving up to about 1.3 t of the tanker's propellant.

## 5. Not claimed

No real vehicle is shown to rendezvous. Point masses, attitude assumed held, no navigation or execution errors.

## 6. Amendment

**TR-A1 (APPROVED 2026-12-04, "Adopt the corrected Hohmann (Recommended)"), replacing TR-01 and TR-02.**
- **TR-01 as built (the raise-1 burn corrected to reach the hold point at the Hohmann arrival time) gave mixed
  results.** It saved 0.36 to 0.56 t on four days but cost up to 2 t more on three: holding the arrival time forced a
  stop burn of 12 to 61 m/s.
- **The real cause of the 3 to 24 km shortfall** (found while building) is J2 shrinking the Hohmann transfer itself.
  Aiming at the spacecraft's radius at arrival instead of at the burn did not help (tried, removed).
- **TR-A1:**
  - the phasing wait and the raise-1 magnitude (along the velocity) are solved together, by Newton on the propagated
    states to 1 m, so that the tanker's apsis after the raise is on the hold point (radial 0, along-track
    −hold_distance), with the arrival time free;
  - raise 2 is the local circular speed, as in DC-4b;
  - the transfer to the hold point is kept, as a clean-up of what is left (3 to 6 m/s).
- TR-03 to TR-05 are unchanged; TR-05 (a) now reads: in a point-mass field the solved raise equals the Hohmann.

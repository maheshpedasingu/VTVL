# DC-5: the spacecraft's lunar free return flown from its own insertion orbit (specification)

**Status: APPROVED (2026-11-30), as drafted: an analysis flight (DC5-01) with its UNRESOLVED placeholders.**
Answers "Analysis flight (Recommended)" and "Approve as drafted (Recommended)"; DECISIONS.md. Programme `docs/specs/DC_DUAL_CATCH.md`
(DC-5, after DC-4 closed with no tanker on 2026-11-29). Hypothetical vehicles (E3): the spacecraft is VTVL-S1 with
no payload (DC4-01). Every value marked UNRESOLVED is a placeholder that needs the owner's approval.

## 1. The question

Can the spacecraft actually fly the lunar free return found in DC-4a, from the orbit it reaches, with real burns,
real errors and corrections, and arrive at the Earth's entry interface inside the corridor with its reserve intact?

DC-4a answered this with numbers: one impulsive TLI and a propellant budget. DC-5 flies it as one continuous
trajectory: insertion, the coast to TLI, a finite TLI burn, mid-course corrections, the lunar flyby and the
return to 120 km. It ends at the entry interface. The entry and tower catch are DC-6.

## 2. Fundamental issues (directive section 10: stated before designing)

1. **The programme maps DC-5 to roadmap Phases 27 to 29**: flight software, navigation and mission management in
   the 6-DoF executive. Those depend on Phases 23 and 24 (round-Earth, multi-vehicle 6-DoF executive; 6-DoF
   ascent), and neither is built. DC-5 as literally written cannot start.
   - **Approved (2026-11-30):** DC-5 is an **analysis flight** in `vtvl_orbit` on true states (3-DoF point mass, as Phases 12
     to 21 and DC-4a). Navigation is represented by a stated knowledge-error model, not a filter.
   - Phases 27 to 29 stay on the roadmap unchanged. The DC-5 results become their reference, the way the 3-DoF
     work is the reference for the other 6-DoF phases.
2. **DC-4a's TLI was designed with the analytic Moon (G2).** Phase 14 measured that a G2 design flown with the
   JPL ephemeris (G3) misses the Moon by hundreds of km (-946 km, through it), while the G3 design needs a burn
   within about 1 m/s of the G2 one. DC-5 therefore designs and flies in G3. The tables cover 2026-11-01 to
   2028-01-01, which includes the January 2027 window.
3. **One launch a day, and the TLI time is not free.** A due-east launch from 28.5° latitude gives exactly one
   launch time per day with the needed orbit node. After insertion, the spacecraft passes the TLI point once per
   revolution, while J2 turns the node by about 7.9° per day. The DC-4a design assumed a TLI point and epoch chosen
   freely, so DC-5 must redesign the TLI from the spacecraft's actual state on a chosen revolution (DC5-02).
4. **The TLI burn must throttle.** At full thrust (5.63 MN), acceleration would rise from 3.7 g to 8.7 g. Holding
   the ascent's 4 g limit makes the burn about 80 s long, so finite-burn losses and steering are part of the
   result.
5. **A correction to DC-4a.** Its "18.9 t left over" is the excess propellant at departure. Carried along, the
   burns use part of it, and 7.9 t remains after TLI and the 50 m/s mid-course allowance. The dv margin of
   477 m/s is correct. This is corrected in the DC-4a report with a dated note.

## 3. Proposed decisions

| ID | Proposal | Status |
| --- | --- | --- |
| DC5-01 | **Scope.** An analysis flight in `vtvl_orbit` on true states, 3-DoF point mass, G3 gravity (Earth with J2, the JPL Moon and Sun), from insertion to the 120 km entry interface. Not flight software. Roadmap Phases 27 to 29 are unchanged. | Approved |
| DC5-02 | **Launch, coast and TLI timing.** In the DC-4a window (January 2027): the launch time each day that puts the insertion orbit's node at the needed value; the ascent flown as in DC-4a (no payload, same engines); the orbit propagated with J2. The TLI is redesigned in G3 from the spacecraft's propagated state on revolutions 1 to 16 after insertion (one day; **UNRESOLVED**). A new design mode takes the TLI state as given, not a lead angle. The lowest-dv design inside the ENT-01 corridor is flown. | Approved |
| DC5-03 | **The finite TLI burn.** The spacecraft engine: 5.63 MN, Isp 375 s, minimum throttle 0.40, throttled to hold 4.0 g (the ascent's limit). It is pointed along a fixed inertial direction and centred on the impulsive TLI time. Cutoff on the achieved dv. The direction, centring and dv are then corrected by Newton so the flown trajectory meets the same targets as the impulsive design (perilune 250 km, entry angle -6.5°). The finite-burn loss is reported. | Approved |
| DC5-04 | **Errors and corrections.** TLI execution errors: magnitude 0.1 % (1-sigma), pointing 0.1° (1-sigma) (**UNRESOLVED**). Navigation knowledge at each correction: 1 km and 0.1 m/s (1-sigma per axis) (**UNRESOLVED**; a stated error model, not a filter). Three corrections: MCC-1 at TLI + 24 h, MCC-2 at perilune + 12 h, MCC-3 at entry - 12 h (**UNRESOLVED**). Each is retargeted by the existing Newton corrector from the *estimated* state and executed impulsively with its own execution errors. A correction under 0.1 m/s is skipped (**UNRESOLVED**). | Approved |
| DC5-05 | **Campaign.** 200 dispersed runs (**UNRESOLVED**) with fixed seeds, plus the error-free run. | Approved |
| DC5-06 | **Criteria** (for every run): (1) entry angle inside the ENT-01 corridor computed for that run's entry speed; (2) the lunar pass unbound (positive energy relative to the Moon); (3) perilune altitude ≥ 50 km (**UNRESOLVED**); (4) total correction dv ≤ the 50 m/s allowance (DC4-06); (5) propellant at entry ≥ the S-05 reserve (3.3 t). A run that fails any criterion is reported as failed, with the criterion named. The campaign result is the count of passing runs and the 99th percentile of each quantity. No criterion is relaxed to make a run pass. | Approved |
| DC5-07 | **Hand-over.** The entry-interface state of the error-free run and the dispersion of the 200 runs (position, velocity, angle, propellant) are written for DC-6. | Approved |
| DC5-08 | **Verification.** The finite burn against the rocket equation (mass and dv in vacuum, gravity-free check). The error-free run reproduces the G3 impulsive design within the finite-burn correction, with every MCC below the skip threshold. The given-state design reproduces the DC-4a lead-angle design when given the same state. The free-return re-flight by the independent SciPy reference (as Phase 13) for the error-free trajectory. Statistical checks of the drawn errors (mean and sigma within sampling bounds). Determinism. Labels. | Approved |
| DC5-09 | **Increments.** DC-5a: launch, coast and the TLI redesign in G3 from the real state. DC-5b: the finite TLI burn and the error-free flight to the entry interface. DC-5c: errors, corrections and the campaign, then the hand-over. Each has its own report and owner check-in. | Approved |

**Amendment DC5-04-A1 (2026-11-30; answer "MCC-1 at +6 h (Recommended)").** MCC-1 is at the TLI cutoff + 6 h,
not + 24 h. The rest of DC5-04 is unchanged: the errors, MCC-2 and MCC-3, the skip threshold, and the 50 m/s
allowance (DC4-06). The reason: with MCC-1 at + 24 h, 14 of 200 dispersed runs exceeded the allowance, while
the same draws with MCC-1 at + 6 h all passed (`docs/reports/DC5C_DISPERSED_CAMPAIGN.md`). DC5-04 above is kept
as approved.

## 4. What is reported

- DC-5a: the launch time, the coast (revolutions and hours), the J2 node drift, and the G3 TLI dv compared with
  DC-4a's G2 value.
- DC-5b: the finite-burn loss, the burn time and the throttle history, and the flown trajectory's perilune and
  entry.
- DC-5c: the correction-dv distribution against the 50 m/s allowance, the entry-angle distribution against the
  corridor, the propellant at entry, every failed run, and the hand-over file.

Infeasible results are reported as computed. Examples: no launch day in the window; corrections exceeding the
allowance; entries outside the corridor.

## 5. Not claimed

DC-5 is not flight software and does not show that navigation can reach the assumed accuracy. Attitude
dynamics, burn transients and the spacecraft's own entry heating are outside it. The error values are labelled
placeholders, not results.

# DC-4: spacecraft propellant for the lunar mission by refuelling in orbit (specification)

**Status: APPROVED (2026-11-29), as drafted, with a 0 t payload (DC4-01).** Answers "Approve as drafted
(Recommended)" and "0 t (Recommended)"; DECISIONS.md. Programme `docs/specs/DC_DUAL_CATCH.md`
(DC-4, after DC-D4 "refuelling in orbit (tanker flights)", approved 2026-11-29). Hypothetical vehicles (E3):
the spacecraft is VTVL-S1. Every value marked UNRESOLVED is a placeholder that needs the owner's approval; none
comes from a real vehicle.

## 1. The question

The spacecraft reaches its 200 km orbit with about 12.6 t of propellant: the 3.3 t reserve plus the 9.3 t margin
(Phase 18c). A trans-lunar injection (TLI) needs about 3,160 m/s. DC-4 asks:

- how much propellant the spacecraft needs in orbit for the lunar free return and its return to the tower;
- how many tanker flights deliver it;
- whether the rendezvous and transfer that the plan needs can be flown and verified in the simulation.

DC-4 ends with the spacecraft fuelled in orbit and ready for TLI. Flying the lunar mission is DC-5, and the
entry and tower catch are DC-6.

## 2. Fundamental issues (directive section 10: stated before designing)

1. **The TLI value assumes a parking orbit that the spacecraft does not reach.** Phase 13 (P13-01) designed the
   TLI from a 200 km circular orbit lying in the Moon's orbital plane. The spacecraft is inserted into a 200 km
   orbit at **28.5° inclination**. The Moon's plane is inclined between about 18° and 29° to the equator, over an
   18.6-year cycle, and its node moves.
   - A plane change at 200 km costs about **136 m/s per degree** (2 v sin(Δi/2) at 7.78 km/s).
   - The TLI therefore has to be designed from the real insertion orbit, at a departure date when that orbit's
     geometry allows a free return, rather than by changing plane.
   - The 3,158.6 m/s value is kept only as the first estimate below.
2. **A tanker cannot carry extra propellant in its main tanks.** They are sized for, and full with, the ascent
   propellant at liftoff (484.3 t). Delivered propellant must fly as payload, in a payload tank whose mass counts
   against the 100 t allowance. A tanker therefore delivers less than 100 t from its payload, plus whatever it
   can give from its 9.3 t margin.
3. **The mission payload is not defined.** The objective says "to the Moon and back" and names no payload. The
   payload decides the tanker count by a factor of about three (section 3).
4. **Boil-off, transfer losses and launch cadence are unknown**, and with 100 t of payload they decide between two
   and three tankers (section 3).

## 3. First estimate (rocket equation only; to be replaced by the DC-4 results)

The estimate uses Phase 13's TLI (3,158.6 m/s at 375 s), the existing S-05 reserves kept unchanged (deorbit
50 m/s at 375 s and landing 150 m/s at 330 s, both in the 3.3 t), and the dry mass of 53.8 t. It includes no
mid-course corrections, rendezvous, boil-off or transfer losses.

| payload to the Moon | mass before TLI | propellant needed in orbit | still to transfer (after the 12.6 t on board) | tankers at about 99 t delivered |
| --- | --- | --- | --- | --- |
| 0 t | 133 t | 79 t | 67 t | 1 |
| 100 t | 380 t | 227 t | 214 t | 3 (2.2 before any losses) |

"About 99 t delivered" assumes a payload tank of 90 t of propellant plus 10 t of tank (DC4-03), plus the tanker's
9.3 t margin. In both cases the spacecraft's tanks (484.3 t) can hold what is needed.

**Note (2026-11-29, DC-4a):** this estimate assumed the 12.6 t on board after a 100 t-payload ascent. Flown with
no payload, the spacecraft reaches orbit with 98.4 t, and no tanker is needed for the approved mission. See
`docs/reports/DC4A_LUNAR_BUDGET.md`. The estimate above is kept as it was approved.

## 4. Proposed decisions

| ID | Proposal | Status |
| --- | --- | --- |
| DC4-01 | **Mission and payload.** A lunar free return of the Phase 13 type (no lunar orbit or landing), carrying **no payload (0 t; owner's choice, 2026-11-29)**. Return to the tower is budgeted with the existing S-05 landing reserve; DC-6 revises it. | Approved |
| DC4-02 | **The TLI from the real orbit.** Extend the Phase 13 free-return design (`freereturn.cpp`) so the parking orbit is the 28.5°, 200 km insertion orbit at a given epoch rather than the Moon's plane. Add a departure-date search over one lunar month (later dates on request) for the lowest-dv free return that meets the Phase 13 targets: perilune 250 km, entry interface 120 km, the ENT-V2 corridor. P13-01 stays as it was; this is a new mode. | Approved |
| DC4-03 | **The tanker.** The same VTVL-S1 at the same liftoff mass. The 100 t payload is a payload tank of propellant whose tank mass is **10 % of the loaded tank (UNRESOLVED; the sizing's ship structural fraction, 0.10, reused)**: 90 t of propellant. The tanker also gives its main-tank margin and keeps its own 3.3 t reserve to deorbit and land. Its recovery is not modelled in DC-4. | Approved |
| DC4-04 | **Orbits and rendezvous.** The lunar spacecraft waits in its insertion orbit; each tanker launches into the same plane, a launch time computed from the orbit's node with J2 regression. Then: phasing in a lower orbit, a Hohmann transfer to a hold point 1 km behind, and a closing on Hill–Clohessy–Wiltshire (HCW) two-impulse targeting to contact, with the spacecraft passive. All of it is propagated with the existing J2 propagator; the HCW plans are corrected on the propagated states. Docking criteria (**UNRESOLVED placeholders**): relative speed ≤ 0.10 m/s, lateral offset ≤ 0.20 m, angular misalignment ≤ 2°, as point masses with an attitude assumed held. | Approved |
| DC4-05 | **Transfer.** Propellant moves as mass at a constant rate (**UNRESOLVED: 50 kg/s**), with a loss fraction (**UNRESOLVED: 1 %**). Both vehicles' mass and centre of mass are updated. Settling thrust and fluid behaviour are not modelled (stated in every output). | Approved |
| DC4-06 | **The campaign.** Tankers launch at a fixed interval (**UNRESOLVED: 7 days**). Boil-off is a fraction per day of the propellant on board each vehicle (**UNRESOLVED: 0.1 %/day**) while in orbit. The receiver's mid-course allowance is **50 m/s at 375 s (UNRESOLVED)**. The tanker count is the smallest N for which, after every loss and every rendezvous propellant, the spacecraft holds the propellant DC4-01 and DC4-02 need before TLI. N is computed, not chosen. | Approved |
| DC4-07 | **Verification (independent Python references).** Rocket-equation budget. Hohmann and phasing times against closed form. HCW targeting against the analytic HCW solution, with the difference from the nonlinear J2 propagation reported. Mass conservation through transfer and boil-off. The TLI search checked against Phase 13 when the parking orbit is placed in the Moon's plane (it must reproduce 3,158.6 m/s). Determinism. Labels. | Approved |
| DC4-08 | **Increments.** DC-4a: the budget and tanker model, and the TLI from the real orbit (C++ in `freereturn`, Python reference). DC-4b: rendezvous (new `src/orbit/rendezvous.*`, Python reference). DC-4c: transfer and the campaign. Each increment has its own report and owner check-in. | Approved |

**Amendment DC4-06-A1 (2026-12-01; answer "Raise to 200 m/s anyway").** The receiver's mid-course allowance is
**200 m/s at 375 s (UNRESOLVED)**, replacing 50 m/s. Everything else in DC4-06 is unchanged. The reason: in DC-6a's
site-targeted campaigns, every failure was over the 50 m/s allowance (up to 187 m/s). The allowance is a pass or fail
criterion only; corrections are always flown in full, so no flight changes. Before the decision the owner was told
that the raise gains one run end to end (DC-6b), because the runs with large corrections end with the tower beyond
the entry guidance's along-track reach. Effects, re-computed: DC-4a needs 85.2 t before TLI (was 79.5 t), still no
tanker, 13.2 t margin; DC-5b has 5.36 t above the reserve after the full allowance (was 7.96 t); DC-5c 200 of 200
(unchanged); DC-6a 200 of 200 at each longitude (was 185, 184 and 187).

**Amendments DC4-01-A1 and DC4-06-A2 (2026-12-02; answer "Approve, scale β with mass (Recommended)").**
- **DC4-01-A1: propellant for the return.** The spacecraft must reach the entry interface with **20 t more
  propellant** than DC-4a's design (**UNRESOLVED placeholder**), for DC-6's landing burn and capture. The reason: DC-6d
  caught 5, 4 and 11 of 200 runs, because the landing burn and the capture need about 12.9 t against about 11.9 t at
  entry; in the propellant study (61 runs at 0°) +6, +12 and +20 t at entry caught 21, 31 and 46
  (`docs/reports/DC6D_CATCH_END_TO_END.md`, section 3).
- **DC4-06-A2: the tanker count.** N is the smallest number of tankers for which, after every loss and every
  rendezvous propellant, the spacecraft holds before TLI the propellant that brings it to the entry interface with
  that extra 20 t (about +48 t before TLI, by the rocket equation through TLI and the corrections). DC4-03 to DC4-05,
  DC4-07 and DC4-08 are unchanged: DC-4b builds the rendezvous, DC-4c the transfer and the campaign.
- **DC-6e (added to DC-6's increments):** the mission flown again at the refuelled mass (the finite TLI burn, the
  site-targeted return and its corrections, the entry, the descent and the capture), as the end-to-end campaign.
  In DC-6e the entry's ballistic coefficient scales with the entry mass (300 kg/m² at the mass DC-6 used, about
  65 t; placeholder), so the heavier entry is flown as heavier.
- DC4-01 and DC4-06 above are kept as approved.

**Amendments DC4-06-A3, DC4-06-A4 and DC4-05-A1 (2026-12-02, DC-4c).**
- **DC4-06-A4: the timeline** (answer "Launch the spacecraft earlier (Recommended)"). DC-6a's TLI date is kept; the
  spacecraft launches earlier, on the revolution of DC-5a's launch-time search whose TLI is nearest it, and the
  site-targeted return is designed again from that TLI state. The reason: DC-6a's design does its TLI 19 h after
  launch, before any tanker can dock.
- **DC4-06-A3: the fill target** (answer "Match the +20 t study (Recommended)", after the answer "Only what is needed
  (Recommended)" was given to an option that wrongly said it matched the study). The spacecraft is filled to, and only
  to, the mass before TLI whose error-free finite TLI burn ends 20 t heavier than the burn from the unrefuelled
  insertion mass: DC-6's own arrival plus 20 t at the entry interface, the propellant study's +20 t case. This replaces
  DC4-06-A2's measure from DC-4a's design (about 135 t before TLI); it is about 149 t.
- **DC4-05-A1: masses only** (answer "Masses only, CoM deferred (Recommended)"). The centre of mass is not computed:
  no tank positions or docking geometry exist, and nothing uses it. Every mass is tracked.
- DC4-05, DC4-06 and DC4-06-A2 above are kept as approved.

## 5. What is reported

- For DC-4a: the TLI dv and departure date from the real orbit, compared with Phase 13; the propellant needed in
  orbit; the tanker's delivered propellant.
- For DC-4b: each rendezvous phase's dv, duration and propellant; the docking-state errors against the criteria;
  the HCW-to-propagation differences.
- For DC-4c: the campaign timeline, every loss, the tanker count N, and the spacecraft's propellant before TLI with
  its margin.

Infeasible results are reported as computed. Examples: no free-return date within the search window; a rendezvous
that misses the docking criteria; N growing without bound because boil-off outpaces deliveries.

## 6. Not claimed

DC-4 does not show that any real vehicle can refuel in orbit. Fluid transfer, docking mechanisms, attitude
control during docking and cryogenic storage are represented only by the labelled placeholders above.

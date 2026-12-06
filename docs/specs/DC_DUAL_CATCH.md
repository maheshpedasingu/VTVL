# Programme DC: both stages recovered by one catch tower (specification)

**Status: DIRECTION APPROVED (2026-11-29): DC-D2, DC-D3, DC-D4 (refuelling in orbit) and the order "tower first".
Each step DC-1 to DC-7 still needs its own approved specification before it is built.
Programme state 2026-12-05: DC-3 (the booster catch) CLOSED as infeasible under the current placeholders
(`docs/reports/DC3_BOOSTER_CLOSURE.md`); DC-7 run 2026-12-05 with the spacecraft catch and the booster stated as blocked: captured at all three towers
(`docs/reports/DC7_WHOLE_MISSION.md`).** Source: the owner's request of 2026-11-29 ("Dual-stage tower catch and full
reusability"), recorded verbatim in DECISIONS.md. Hypothetical vehicles (E3): the booster is VTVL-B1 and
the upper stage is the VTVL-S1 spacecraft; the real-vehicle names in the request are used only for the
credited visual stand-in (E3-A1).

## 1. The requested objective

Launch both stages; recover the booster with the tower's two arms; fly the spacecraft to orbit, to the
Moon and back; enter, descend and return to the same tower; recover the spacecraft with the same arms.
One tower, two independently controlled arms, two separate recovery events (not simultaneous); the tower
is reset for the spacecraft after the booster catch; the two vehicles have different dimensions, masses,
capture interfaces and approach requirements; success and failed-capture scenarios.

## 2. How it maps to the existing plan

| Requested element | Existing plan | State today |
| --- | --- | --- |
| Booster boostback, entry, landing burns, return to the tower | Roadmap 25; Phases 19 to 21, A and B | Built (3-DoF and 6-DoF); **infeasible** for every design studied (RB-c part 2) |
| Tower, two arms, capture geometry, sensing, timing, contact, constraints, success and failure | Part 3 section 2, H3 to H5 (Proposed, blocked), CAP-1 to CAP-8; roadmap 26 | Not built; roadmap 26 depends on "25 with a feasible recovery" |
| Spacecraft to orbit | Phase 18c (ascent and insertion) | Built: 200 km orbit, 9.3 t margin |
| Earth to Moon and back | Phases 12b to 14 (free return at G2/G3, from its own parking orbit); roadmap 28 to 29 | Designed as a separate analysis, not flown by this spacecraft |
| Entry, descent, return to the tower, catch | Part 3 sections 2.5 and 3 (default: landing on legs); roadmap 30 | Not built; section 2.5 calls a spacecraft catch a separate hypothetical concept |

## 3. Fundamental issues (directive section 10: stop and explain before designing)

1. **The booster recovery is infeasible today** (RB-c part 2): the entry q under H2 and the landing-engine
   arrangement block it. A tower can be built and tested now, but an end-to-end booster catch cannot be
   shown until a design reaches the approach gate.
2. **The spacecraft cannot fly the lunar mission as sized.** In the 200 km orbit it carries its 53.8 t dry
   mass, the 100 t payload and about 12.6 t of propellant (3.3 t reserve + 9.3 t margin): about 290 m/s of
   ideal velocity change at 375 s. A trans-lunar injection needs about 3,160 m/s (Phase 13 design: 3,158 m/s), and the return to a tower
   catch needs an entry and landing budget on top. Even with no payload the spacecraft has about 770 m/s.
   The objective needs propellant transfer in orbit (tanker flights), a re-sized spacecraft, or a different
   mission; each is a new design decision.

   **Correction (2026-11-29, DC-4a; the text above is kept for the record).** "About 770 m/s with no payload"
   kept the 12.6 t that reaches orbit with the 100 t payload and only removed the payload's mass. Flown
   without a payload on the same engines, the spacecraft reaches orbit with 98.4 t beyond its reserve, which is
   enough for the free return (79.5 t) with 18.9 t left over. The lunar mission needs propellant transfer only
   with a payload (about three tankers at 100 t). `docs/reports/DC4A_LUNAR_BUDGET.md`.
3. **A spacecraft returning from the Moon enters at about 11 km/s** (Phase 13 design: 11,017 m/s). The entry
   corridor and guidance of Phases 15 and 16 were built for a capsule-like entry; a 9 m spacecraft that
   descends broadside and flips to a vertical landing needs its own entry model (Part 3 section 3).
4. Every capture value (arm geometry, stroke, loads, hardpoints) is UNRESOLVED and must be set by analysis,
   not copied from any real tower.

## 4. Proposed programme (each step with its own specification, tests and owner check-in)

| Step | Content | Depends on |
| --- | --- | --- |
| DC-1 | **Tower and capture mechanics** (Part 3 section 2, H3 to H5 approved first): tower frame; two arms on a carriage, each with its own closing angle, rate limit and spring-damper stroke; per-vehicle hardpoint geometry (booster and spacecraft differ); penalty contact; relative sensing with noise; capture timing; CAP-1 to CAP-8 per vehicle; tower state machine (ready -> capture -> secured -> safed -> reset for the next vehicle). Tested with prescribed approach states: nominal capture and failed captures (late arms, miss, overspeed, slip, structural strike). | approval of H3 to H5 and of the roadmap 26 amendment (section 5) |
| DC-2 | **Booster landing-engine trade** (the RB-c blocker): minimum throttle and landing engine count on the closest designs, until the booster reaches the approach gate or the trade shows it cannot | Phase B accepted |
| DC-3 | **Booster catch end to end**: the guided 6-DoF return hands over at the gate to the DC-1 capture | DC-1, DC-2 feasible |
| DC-4 | **Spacecraft propellant for the lunar mission** (issue 2): refuelling in orbit (DC-D4): tanker flights, rendezvous and propellant transfer, sized and verified | DC-D4 (approved) |
| DC-5 | **Spacecraft lunar mission flown** from its own insertion orbit (roadmap 27 to 29) | DC-4 |
| DC-6 | **Spacecraft entry, descent, flip and tower catch** (roadmap 30; Part 3 section 2.5 as an approved concept) | DC-1, DC-5 |
| DC-7 | **Whole mission** in one run, two catches by the same tower; the visual preview updated scene by scene | DC-3, DC-6 |

## 5. Decisions needed

| ID | Decision | Proposed |
| --- | --- | --- |
| DC-D1 | Names: the physics stays with VTVL-B1 and VTVL-S1 (E3); real names only in the credited visual stand-in | Follows from E3 and E3-A1 (no new decision) |
| DC-D2 | Amend roadmap 26 so the tower and capture mechanics (DC-1) may be built and tested with prescribed approach states before a feasible booster return exists; the end-to-end catch (DC-3) keeps the dependency | **Approved 2026-11-29** |
| DC-D3 | Spacecraft capture by the tower becomes the target recovery (Part 3 section 2.5 promoted from a separate concept), with landing on legs kept as the fallback | **Approved 2026-11-29** |
| DC-D4 | Spacecraft propellant for the lunar mission: refuelling in orbit, re-sizing, or a mission change | **Approved 2026-11-29: refuelling in orbit (tanker flights)** |
| DC-D5 | Order: DC-1 and DC-2 first (in either order), then DC-3; the spacecraft chain after DC-D4 | **Approved 2026-11-29 as "tower first": DC-1, then DC-2** |

## 6. Not claimed

Nothing in this programme shows that any real vehicle or tower works. Results will be reported as computed,
including failed captures and infeasible missions.

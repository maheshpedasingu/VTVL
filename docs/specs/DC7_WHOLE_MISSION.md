# DC-7: the whole mission, linked end to end (specification)

**Status: APPROVED (2026-12-05; answer "Approve as drafted (Recommended)"); built, report `docs/reports/DC7_WHOLE_MISSION.md`.** Scope chosen by the owner the same day:
- "No-error runs, 3 towers (Recommended)";
- "Fly to separation, then mark BLOCKED (Recommended)";
- "Rebuild from DC-7's run (Recommended)".

Programme: `docs/specs/DC_DUAL_CATCH.md` (DC-7). DC-3 is closed as infeasible (`docs/reports/DC3_BOOSTER_CLOSURE.md`).
Analysis of hypothetical vehicles (E3); every value is an UNRESOLVED placeholder.

## 1. Fundamental issues (stated before designing)

1. **Not one simulation.** The mission is a chain of separately verified models, each at its own fidelity:
   - the 3-DoF ascent (Phase 18c);
   - the impulsive, point-mass G3 rendezvous with a mass-only transfer (DC-4b/4c);
   - the finite TLI and the G3 return with corrections (DC-5/6a);
   - the 3-DoF guided entry (Phase 16, β scaled);
   - the 3-DoF fall, flip, burn and settle (DC-6c);
   - the 6-DoF capture (DC-1).

   DC-7 links them and checks every join. It does not merge them.
2. **The booster shown is not DC-7's booster.**
   - DC-7's ascent is the baseline vehicle with no payload (as in DC-4c). Its booster separates at 159.9 s with
     234.3 t.
   - DC-3's closest return attempt is a different design (RB-c R2200_S500, run 1). It separates at 134.8 s with 306.8 t,
     from its own ascent.
   - No return exists for DC-7's own booster: DC-2 and DC-3 found none for any design studied.
   - So the preview draws DC-3's attempt as a separate start, labelled. It is not presented as DC-7's booster.
3. **No dispersions in DC-7.** Dispersions are DC-6e's (581 of 600, with its calibration caveat). DC-7's runs are the
   error-free ones. They should match DC-6e's error-free rows, and that is checked (DC7-04).

## 2. Requirements

- **DC7-01: the chain, per tower (0°, 330°, 225°), error-free.** Every step calls the drivers that made the reports;
  nothing is reimplemented.
  1. **Ascent** (Phase 18c, no payload), at DC-4c's chosen launch time for that tower. The booster flies to
     separation; the spacecraft flies to insertion.
  2. **Refuelling, as DC-4c adopted it:**
     - DC-4c's chosen day;
     - the tanker's ascent and the G3 rendezvous, with the final approach and targeted raise;
     - the docking (MOM-01), the transfer and the boil-off;
     - the separation (SEP-01-A1).
  3. **TLI and return:** the finite TLI and the G3 return (DC-6e's error-free run, SITE_FROM = 1).
  4. **Entry to catch:** the entry (β scaled), the descent with the settle (DC6-06-A2/A3) and DC-1's capture (with
     DC1-D3-A2).
- **DC7-02: joins.** At each join, the next step's start must equal the previous step's end. Time, position, velocity
  and mass are compared; the tolerance is 1e-9 relative unless stated. Each join is reported with its measured
  difference; a join that fails stops the run with its name.
  - **J1 ascent → orbit:** the insertion state (pad-fixed, rotated by the Earth rotation angle at launch), its time
    (launch + cut-off) and mass.
  - **J2 coast → docking:** the spacecraft's G3 coast against the rendezvous's spacecraft at contact (≤ 0.01 m; today
    2 mm).
  - **J3 docking → transfer:** the masses at contact against the ledger.
  - **J4 separation → TLI:**
    - the TLI state flown by the return is the state after separation;
    - the mass before TLI is the fill target;
    - the TLI epoch is DC-4c's.
  - **J5 return → entry:** the entry state, its time and mass.
  - **J6 entry → descent:** the guided entry's end state starts the descent.
  - **J7 descent → capture:** the state at DC-1's gate and the mass start the capture.
  - **J8 mass ledger:** from launch to the end of the catch, every change in mass is accounted for: burns, boil-off,
    the transfer and its loss, and the propellant used by the corrections, entry, descent and capture.
- **DC7-03: the booster and the tower.**
  - The booster is reported to separation (state, mass, time). Its return is BLOCKED (DC-3), and the tower records the
    booster catch as NOT ATTEMPTED.
  - The tower is in the spacecraft's configuration from the start; its reset after a booster catch is not exercised.
  - The spacecraft catch is CAP-1 to CAP-8 as in DC-1.
- **DC7-04: outputs.** For each tower:
  - a mission timeline (each event with UTC, mission elapsed time and mass);
  - the join table and the mass ledger;
  - the outcome: captured or not, and why.

  Regression: the entry mass, the gate state and the capture outcome must equal DC-6e's error-free rows (1e-6
  relative).
- **DC7-05: the preview, rebuilt from DC-7's run at 0°** (the 3D models unchanged):
  - **launch:** DC-7's ascent. The booster's return is DC-3's attempt, drawn as a separate start labelled BLOCKED
    (issue 2): a 152 m glide miss, no landing burn.
  - **orbit and refuelling:** facts and events only (the tanker's day, docking, transfer and separation). No
    refuelling scene is added.
  - **to the Moon and back:** DC-7's TLI and G3 return, with the Moon from the ephemeris.
  - **entry:** DC-7's guided entry. The descent (fall, flip, burn, settle) is given as events and facts; it is not
    drawn.
  - **catch:** DC-7's spacecraft capture. The booster's catch is shown as "not attempted: BLOCKED".
  - Status dots: the scenes from DC-7 become "simulated" (linked), the booster return "fails here".
- **DC7-06: verification.**
  - The join checks fail on a deliberately broken join (one test per kind: state, time, mass).
  - DC-7 reproduces DC-6e's error-free rows (DC7-04).
  - The preview's data comes from DC-7: every value it shows is traced to a DC-7 output field (test).
  - The C++ and Python suites pass on Linux and Windows.

## 3. Not claimed

DC-7 does not show that any real vehicle flies this mission, and the booster is not recovered. Every value is an
UNRESOLVED placeholder.

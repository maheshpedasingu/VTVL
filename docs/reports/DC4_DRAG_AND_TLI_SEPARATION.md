# DC-4: drag with each craft's own mass, the spacecraft's coast in drag, and the separation during the TLI burn (report)

ANALYSIS, HYPOTHETICAL VEHICLES (E3). Spec: `docs/specs/DC4_DRAG_AND_TLI_SEPARATION.md` (approved 2026-12-05). Every
value is an UNRESOLVED placeholder; the drag is USSA-1976's moderate activity only.

## 1. Answer

- **SEP-05 found a real problem, now fixed by pushing the tanker forward (SEP-01-A2).**
  - **With SEP-01-A1's backward push,** the tanker drifts below and ahead of the spacecraft, into the prograde TLI
    burn. During the 87 s burn the spacecraft passed it at 2.0, 2.4 and 0.46 km (0°, 330°, 225°), so 225° failed
    the 1 km limit.
  - **With the forward push,** it rises and falls behind. The closest approach is at ignition, then the distance
    only grows: 41.5, 44.7 and 9.5 km.
  - **All three towers keep their day (01-24).** The TLI state moves by 9.6, 10.4 and 2.2 km (was 20.5, 22.0, 4.8).
- **The finite TLI design was made more robust.** From the forward-push state at 225°, its site stage stalled: no
  descent with a 1e-5 m/s difference step. It now retries with 1e-4, then 1e-6 m/s. Every case that converged
  before is unchanged (the first attempt is the same).
- **DC-6e rerun: 600 of 600, and DC-7 at all three towers** (30 of 30 joins, DC-6e's rows exactly), with 17.6, 13.6
  and 18.4 t left after the catch.
- **DRAG-04/05 (a sensitivity, not adopted):** the official plan flown again in drag still docks at every tower.
  - Each craft has its own coefficient: spacecraft 1,112 kg/m², tanker 1,189 kg/m², the docked pair over twice the
    area.
  - The rendezvous costs 0.74 m/s more, and the contact is 1.8 h earlier.
  - At the TLI epoch the spacecraft is 111 to 164 s further along its orbit and 4.0 to 4.7 km lower, almost all from
    its 3.7-day coast at 200 km.
  - **In drag the separation is tighter:** with the forward push the craft are 1.5 and 1.8 km apart at the TLI at 0°
    and 330° (SEP-02's limit is 1 km).
- **What drag would mean:** the TLI would have to be 2 to 3 minutes earlier, from an orbit about 4.5 km lower, which
  DC-4c's fixed TLI epoch cannot absorb. Adopting drag needs the TLI timing (DC-5a's search) in drag, and a
  solar-activity source.

## 2. Results

### SEP-05 (official DC-4c, SEP-01-A2)

| Tower | At ignition (closest) | At cut-off | TLI state change from the docking and separation | Before (SEP-01-A1): closest during the burn |
| --- | --- | --- | --- | --- |
| 0° | 41.5 km | 171.7 km | 9.6 km | 2.0 km |
| 330° | 44.7 km | 174.9 km | 10.4 km | 2.4 km |
| 225° | 9.5 km | 139.8 km | 2.2 km | 0.46 km (failed) |

- The burn is sampled every 1 s from `tliburn --fly ... --fly-trace` (positions, velocities, mass). The tanker's G3
  coast from the separation is sampled at the same times.
- The burn is centred on the TLI epoch: ignition is 43.5 s before it.
- After 1 h the tanker is 487 m above and 2.78 km behind the spacecraft, as Clohessy-Wiltshire gives for a forward
  push (tested).

### DRAG-04/05 (sensitivity: the official plan flown in drag)

| Tower | Docks | Rendezvous dv | Contact | TLI timing | TLI altitude | Separation at TLI (SEP-02) |
| --- | --- | --- | --- | --- | --- | --- |
| 0° | yes | +0.74 m/s | −1.8 h | 159 s early | −4.64 km | 1.47 km |
| 330° | yes | +0.74 m/s | −1.8 h | 164 s early | −4.70 km | 1.82 km |
| 225° | yes | +0.74 m/s | −1.8 h | 111 s early | −3.98 km | 9.72 km |

- **Timing and altitude** are measured exactly: the official TLI state's G3 coast is searched to 2 ms for the point
  nearest the drag state. What remains is the altitude difference, to the metre.
- **SEP-02's check at 600 s** passes in drag (113.8 m).
- **The backward push gave similar results in drag** (158 to 190 s early, 4.4 to 4.7 km lower). It was the push that
  was changed, not the drag.

## 3. Method

- **C++:**
  - `rendezvous --drag ... --drag-target-mass M`: the target (the spacecraft) coasts with M / (Cd·A), the tanker
    with `--mass`'s. Every coast of the target in the rendezvous uses it, including the aiming predictions.
  - `propagate --drag RHO_REF H_REF SCALE BC`.
  - `tliburn --fly ... --fly-trace FILE`.
- **Python:**
  - `dc4c_campaign.DRAG` (None: official) carries the drag through the plan: each craft's own coefficient, and the
    docked pair over Cd·2A.
  - `separation_during_tli` is SEP-05, now run in every DC-4c plan.
  - `dc4_drag_sensitivity.py` is the replay of the official plan in drag.

## 4. Verification

- **C++ `DC4Drag.TargetHasItsOwnBallisticCoefficient`:**
  - with drag, the target's own coefficient changes its end;
  - without drag, nothing changes;
  - a negative value is refused.
- **Python:**
  - The rendezvous with the target's own coefficient: SciPy re-flies the target and the tanker, each with its own
    coefficient, and reaches the C++ contact (5 cm). Without the option the target's end differs. A bad mass, or the
    option without `--drag`, is refused.
  - `propagate --drag` against SciPy over a day at 200 km (5 cm; kilometres from the drag-free coast).
  - The burn trace: it ends where the untraced burn does (1 mm, 1 mm/s), rows every ≤ 1 s from 0 to the burn's
    length, and the end mass.
- **Python, the solver:** `test_dc5b_burn.py::test_site_stage_retries_a_stalled_difference_step` uses the 225° case.
  It converges with 1e-4 m/s and says so; a nearby mass converges at the first try, unchanged.
- **Suites (Linux):** C++ 354 pass. Python fast: 446 passed, 2 skipped; `test_dc7.py --full` 5 passed.

## 5. Open for the owner

- **Drag stays a sensitivity.** Adopting it needs the TLI timing in drag (DC-5a), a re-plan of DC-4c, and a
  solar-activity source. In drag, the forward push's distance at the TLI falls to 1.5 km at 0°.

## 6. Not claimed

No real thermosphere, separation system or vehicle is modelled. Every value is an UNRESOLVED placeholder.

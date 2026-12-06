# DC-7 preview completed: every phase drawn from the linked run (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).**
- Spec `docs/specs/DC7_PREVIEW_COMPLETE.md`, approved 2026-12-06 ("Approve as drafted (Recommended)").
- Every value is an UNRESOLVED placeholder. The page draws what DC-7 and DC-3 computed; nothing here is new analysis.

## 1. Answer

The page now draws every phase of DC-7's linked run, in eight stages: launch, booster return, orbit, **refuelling
(new)**, to the Moon, return, entry and tower catch.
- The refuelling and the spacecraft's descent are drawn, not just listed as events.
- The booster drawn is DC-3's return that reaches the gate, with its catch shown as infeasible.
- The lunar scene shows the spacecraft's mass.

Each new piece is checked against the record it comes from: joins R1, R2 and D1 all pass by wide margins.

## 2. What was built

| ID | What | Check |
| --- | --- | --- |
| PV-01 | **The booster's return.** DC-3's margin plan at 481.3 s is flown now with the current defaults (`preview_dc7 --dc3-plan`, default `runs/dc3_glide_study/margin_481.267.csv`). It is drawn from its own separation to the S-08 gate. **Status:** "reaches the gate; catch infeasible (propellant)". DC-7's booster record and the catch scene say the same. | The flight reproduces the margin study's gate values and propellant exactly (test). |
| PV-02 | **The refuelling scene (new).** The spacecraft and the tanker from the tanker's insertion to the TLI ignition (2 d 17.8 h). **Relative camera:** the tanker in the spacecraft's LVLH frame, its distance drawn on a log scale (labels give the true distance). **Orbits camera:** both craft around the Earth to scale. **Events:** every tanker burn by name, the final approach (40 pulses) as one event, docking, transfer and separation, and the TLI. **Telemetry:** the LVLH offsets and both masses. | **R1:** the replayed tanker at contact is 2.4 mm and 2.9 µm/s from DC-4c's state; the spacecraft is 2.1 mm off; the pair at separation 0.2 µm. **R2:** the distance at the TLI equals SEP-05's record to 0.04 mm (41.5 km). |
| PV-03 | **The descent in the catch scene.** The scene starts 246.6 s before the gate: fall (belly first) from 25 km, flip (5.1 s, 772 kg), landing burn (24.5 s, 5,570 kg) and settle (7.0 s, 1,548 kg). It is replayed by the independent `descent_ref` from the C++ segments, in the tower frame. A "Follow the spacecraft" camera is added. | **D1:** the replay ends 0.87 mm from DC-7's gate state (tolerance 0.1 m). The C++ re-run is checked to be DC-7's own descent. |
| PV-04 | **Mass on the lunar scene.** DC-7's timeline masses at the TLI ignition, the cut-off, each correction and the entry interface. Shown in the telemetry, the instrument strip and the event notes: constant between the burns, linear during the TLI burn (DERIVED for drawing). | The values are DC-7's fields (test). |
| PV-05 | **`python/vtvl/preview_mission.py` removed.** Nothing referred to it. | |
| PV-06 | **The build is unchanged.** `tools/make_preview.ps1` now passes `--dc3-plan` and `--rbc` (from `runs/`), and checks that both exist. | The page refuses to build if any join fails. |

## 3. Rendering check (PV-07)

**How.** The built page (with the owner's models) was opened in headless Chrome. Each scene was stepped and
screenshotted:
- the launch, the booster view and the orbit view;
- the refuelling at six times (both cameras);
- the lunar scene and the entry;
- the catch at the fall, the landing burn, the settle and after contact.

**Results.**
- No script errors. The only console messages were the software renderer's performance warnings.
- **Fixed after the check:** the booster's long status overflowed its telemetry row; it now shows "at the gate; no
  catch", with the full text in the tooltip.
- **Known and left as is:**
  - near docking, the tanker's label can overlap the spacecraft's;
  - the instrument strip's event labels crowd where events are close together (as in the other scenes).

**Labels.**
- In the refuelling's relative view, the distance is drawn on a log scale (stated on the page).
- During the descent, the flame shows the descent engines' throttle; their thrust is not drawn to the catch engines'
  scale (stated, and the thrust row says so).

## 4. Verification

- **Python:**
  - `tests/test_dc7.py` (full), with new assertions for PV-01 to PV-04;
  - the preview's entry and catch tests are unchanged and pass.
- **C++:** unchanged by this work.

## 5. Not claimed

The page shows analyses of hypothetical vehicles. The booster drawn is DC-3's design, not DC-7's, and it is not
caught.

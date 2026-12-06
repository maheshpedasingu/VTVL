# DC-7: the whole mission, linked end to end (report)

ANALYSIS, HYPOTHETICAL VEHICLES (E3). Spec: `docs/specs/DC7_WHOLE_MISSION.md` (approved 2026-12-05). Error-free runs
at the three towers; every value is an UNRESOLVED placeholder. Linux GCC 13, 2026-12-05; the Windows run is not yet
recorded.

## 00. Update 2026-12-05 (latest): rerun with the forward separation push (SEP-01-A2) (official)

All three towers are caught; all 30 joins pass at each; the runs are DC-6e's rows exactly.

| Tower | Caught (UTC) | Mass at the gate | Propellant left |
| --- | --- | --- | --- |
| 0° | 02-03 19:37:20 | 77.1 t | 17.6 t |
| 330° | 02-03 21:46:47 | 72.8 t | 13.6 t |
| 225° | 02-03 04:18:08 | 78.0 t | 18.4 t |

The ledger at 0° ends at 71,416.5 kg: 47,743.7 kg received, TLI −117,113.8, corrections −709.8, landing burn
−5,570.0, settle −1,547.9, capture −5,721.1.

## 0. Update 2026-12-05 (later): rerun with DC6-06-A4 and CAP-8-A1 (superseded by 00)

The descent's landing burn and settle now end with the thrust vertical, and CAP-8 passes a negligible late swing
(`docs/reports/DC6_CATCH_RATE_STUDY.md`). DC-7 was rerun:
- all three towers are still caught;
- all 30 joins pass at each tower (largest differences as in section 3);
- the runs are still exactly DC-6e's no-error rows (DC-6e now catches 600 of 600).

| Tower | Caught (UTC) | Mass at the gate | Propellant left | Landing burn / settle |
| --- | --- | --- | --- | --- |
| 0° | 02-03 19:37:22 | 76.6 t | 17.1 t (was 15.7) | 5.7 t / 1.9 t |
| 330° | 02-03 21:46:47 | 72.8 t | 13.5 t (was 8.8) | 7.1 t / 4.8 t |
| 225° | 02-03 04:18:13 | 77.4 t | 17.8 t (was 16.4) | 5.8 t / 1.8 t |

The ledger at 0° now ends at 70,928.9 kg: landing burn −5,745.8, settle −1,900.5, capture −5,680.1. Sections 1 to 5
below are the first DC-7 run.

## 1. Answer

**At all three towers the spacecraft flies the whole mission and is caught.** The mission runs from launch through
refuelling, the lunar flyby, entry, the descent and the catch, with all 30 join checks passing at each tower. The
booster reaches separation; its return is BLOCKED, and the tower's booster catch is NOT ATTEMPTED.

| Tower | Launch (UTC) | Docking | TLI | Entry | Caught | Mission time | Corrections | Mass at the gate | Propellant left |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0° | 01-24 22:45:43 | 01-27 20:50 | 01-28 16:32 | 02-03 19:25 | 02-03 19:37 | 9.87 d | 30.6 m/s | 75.1 t | 15.7 t |
| 330° | 01-24 22:48:24 | 01-27 20:53 | 01-28 18:03 | 02-03 21:34 | 02-03 21:47 | 9.96 d | 13.7 m/s | 67.8 t | 8.8 t |
| 225° | 01-24 22:20:46 | 01-27 20:25 | 01-28 01:23 | 02-03 04:05 | 02-03 04:18 | 9.25 d | 0.0 m/s | 75.8 t | 16.4 t |

- At contact: 0.39 m/s down, 0.012 to 0.018 m off the axis, tilt 0.06 to 0.11°; CAP-1 to CAP-8 all pass.
- Entry: 11.01 km/s at −6.50°; peaks 7.95 to 8.15 g and 3.68 to 3.69 MW/m².
- **The runs are DC-6e's error-free rows exactly.** The entry mass, the gate state and the capture outcome match with
  a difference of 0 (DC7-04).
- **The 330° tower is the tightest.** Its settle costs 5.7 t, against 1.7 t at the other two, and it keeps 8.8 t.
- **The preview is rebuilt from DC-7's 0° run.** Each scene comes from that run. The booster's drawn return is
  labelled as DC-3's separate attempt.

## 2. Fundamental issues, and how they were handled

1. **Not one simulation.** The chain links the reports' models, each at its own fidelity. Each join is checked
   instead (section 3).
2. **The booster shown is not DC-7's booster.**
   - DC-7's booster separates at 159.9 s with 234.3 t.
   - DC-3's closest attempt (RB-c R2200_S500, run 1) is a different design that separates at 134.8 s with 306.8 t.
   - The preview draws that attempt from DC-7's separation time, with its clock shifted +25.1 s. Its positions are
     its own, so it appears about 90 km from DC-7's separation point. This is said on the page.
3. **The return's drawn samples are not the checked integration.** The C++ propagator restarts at each requested
   sample time, so a sampled coast differs from the one-call coast the return made. Over the return the difference
   grows to 4.6 m at entry.
   - J5 therefore checks the return's own one-call coasts, which match exactly.
   - The page draws the sampled coast, a few metres off at most. That is far below what the page can show.
4. **A log format extended.** `guided-state --log` had only five columns. The preview needs the position, velocity
   and heat flux, so these are appended as the same columns `guided --log` has; the first five are unchanged.
5. **The old mission-chain preview module is stale.** `python/vtvl/preview_mission.py` (2026-12-02) was never wired
   into the page and no longer runs: it expects log columns and an option that did not exist. It is superseded by
   `preview_dc7.py` and left unchanged, for the owner to remove or keep.

## 3. The joins (DC7-02)

Each tower has 30 checks; the largest differences are below. The relative tolerance is 1e-9 unless the table gives a
tolerance.

| Join | What is compared | Largest difference (0°, 330°, 225°) | Tolerance |
| --- | --- | --- | --- |
| J1 ascent → orbit | insertion state, mass, ledger start; insertion time = launch + cut-off | 0; time 1.6e-7 s (the UTC string's microseconds) | 1e-5 s |
| J2 coast → docking | the spacecraft's G3 coast against the rendezvous's spacecraft at contact | 2.1, 2.1, 2.2 mm | 10 mm |
| J3 docking → transfer | the tanker's and spacecraft's propellant accounts; the momentum's masses against the ledger | 0 | 1e-9 |
| J4 separation → TLI | the TLI state against the state after separation; TLI epoch; mass before TLI against the fill and the ledger | 0 | 1e-9 (mass 1e-12) |
| J5 return → entry | the return re-flown from its TLI with its recorded corrections; the entry mass from the rocket equation | MCC states 0; entry 0.37, 0.50, 0.05 mm | 10 mm, 1e-5 m/s |
| J6 entry → descent | the guided entry's end, turned into the tower frame by Python's Earth rotation, against the descent's start | 0.19 mm, 0, 0.19 mm | 0.1 m |
| J7 descent → capture | the capture's first logged state against the hand-over; its mass against the gate mass | 0 | 0.1 mm, 1e-9 |
| J8 mass ledger | entry → gate (flip, burn, settle); gate → end (capture); the whole ledger sums to the end mass | 4e-16 | 1e-9 |

The ledger at 0°, in kg:

| Step | kg |
| --- | --- |
| Insertion | 155,526.1 |
| Boil-off to contact | −296.3 |
| Received from the tanker | +47,738.6 |
| Boil-off during the transfer | −1.4 |
| Boil-off to the TLI | −120.8 |
| TLI burn | −117,108.3 |
| Corrections | −710.4 |
| Flip | −772.2 |
| Landing burn | −7,397.7 |
| Settle | −1,707.7 |
| Capture | −5,603.9 |
| **End of the catch** | **69,546.1** (15,731 kg of propellant) |

## 4. The preview (DC7-05)

`python -m vtvl.preview_earth_moon --build-dir DIR --out FILE.html --dc7 --dc3-track runs/dc3_closest/N2_t0.30_cut.csv`
(with the usual `--glb`, `--earth-glb` and `--moon-glb`). The 3D models are unchanged.

- **Launch:** DC-7's no-payload ascent. The tool refuses to build the page unless this is exactly DC-7's solution.
  The booster after separation is DC-3's attempt, BLOCKED, with its events: burn, glide, and ground impact 152 m from
  its site.
- **Orbit:** the J2 coast, with the refuelling as events and facts (tanker insertion, docking, transfer and
  separation). The refuelling is not drawn.
- **To the Moon and back:**
  - DC-7's TLI and G3 return, with the corrections as events and the Moon from the ephemeris;
  - the Earth turned by its rotation angle on the TLI date.
- **Entry:** DC-7's guided entry, the flight the descent started from (checked). The fall, flip, landing burn and
  settle are given as facts.
- **Catch:** DC-7's spacecraft capture from the gate state of this run. The booster catch is shown as NOT ATTEMPTED.
- **Status dots:** scenes 4 to 7 are now "simulated"; the booster return is "fails here".
- With no `--dc7`, the page is built as before.
- `runs/` is ignored by git, so DC-3's track file is regenerated rather than committed (`landing_opt --stage2
  --stage2-case N2_t0.30_cut`). It is sent alongside the code.

## 5. Verification

- **Python:**
  - `tests/test_dc7.py`: a broken join stops the run, one test each for state, time and mass (fast).
  - The 0° mission: 8 kinds of join, the ledger, BLOCKED and NOT ATTEMPTED, the timeline in order, and DC-6e's
    masses (full).
  - The preview's values traced to DC-7's fields; the page builds (full; skipped without DC-3's track).
- **Suites (Linux):** C++ 352 pass. Python fast: 439 passed, 2 skipped. `test_dc7.py --full`: 5 passed.
- **Code changed, with behaviour unchanged unless the new option is used:**
  - `dc4c_campaign.campaign()`: main's body as a function.
  - `dc5c_campaign.one_run`: records each correction's state, mass and impulse, and the TLI's end.
  - `dc6d_catch.catch(csv=)` and `dc6c_descent.guided(log=)`.
  - `preview_earth_moon.ascent_tracks(veh=)`.
- **New code:** `dc7_mission.py` and `preview_dc7.py`, plus the page's DC-7 branches.

## 6. Open

- The booster recovery is infeasible under the current placeholders (DC-3).
- The preview does not draw the refuelling or the descent; both appear as events and facts.
- DC-6e's sensitivity to its aim calibration (DC-4 leftovers report, section 6).

## 7. Not claimed

DC-7 does not show that any real vehicle flies this mission or is caught by a tower, and the booster is not
recovered. Every value is an UNRESOLVED placeholder.

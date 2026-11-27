# VTVL demonstration (Phase 22)

Status: written 2026-11-27 for the owner's review (tracker #20). Specification:
`docs/specs/P22_DEMONSTRATION.md` (approved 2026-11-27). Decisions: P22-01 to P22-08, P22-06A,
E4-A1-G1 (DECISIONS.md, 2026-11-27).

One command runs four components of the project, each with its own checks, and writes one report.
**Every vehicle is hypothetical, every result is a property of the model, not of a real vehicle,
and the demonstration does not replace the test suites**: acceptance rests on ctest (fast and full)
and `pytest --full` on Windows and Linux.

## 1. What it shows, and what it may claim

| Component | What runs | Claim |
| --- | --- | --- |
| D1 The hop | VTVL-H1 guided hop and landing, realistic sensors; once in-process, once with the flight software as its own program (SIL) | **Verified** (Phases 1 to 10) |
| D2 Ascent to orbit | The sized two-stage vehicle flown to a 200 km, 28.5 deg orbit (3-DoF) | **Met (analysis)**: implemented, tested, verified, cross-checked. Truth-fed guidance, hypothetical vehicle |
| D3 Orbit propagation | D2's insertion state propagated for 10 orbits with J2 | **Verified** orbital module (Phase 12) applied to that state |
| D4 The recovery finding | Three booster recovery concepts re-flown live from D2's separation state | **INFEASIBLE FOR THE CURRENT VEHICLE CONFIGURATION AND ENTRY-BURN-ONLY GUIDANCE** |
| D4S (optional) | The closure report's campaigns re-run: sensitivity cases, two 100-case dispersion campaigns, two trade grids | The same finding across the campaigns |

Nothing in it is prerecorded or hardcoded: every trajectory is flown by the C++ programs when the
command runs, D3 and D4 start from D2's live result, and every independent check uses the existing
Python references. No physics was added for it.

## 2. How to run it

Build first (Release), then from the `python` folder:

```powershell
# Windows
cd E:\VTVL\python
python -m vtvl.demo --build-dir ..\build\windows-msvc\Release --out C:\Users\<you>\vtvl_demo
```

```bash
# Linux
cd VTVL/python
python -m vtvl.demo --build-dir ../build/linux-gcc --out /tmp/vtvl_demo
```

| Option | Effect |
| --- | --- |
| `--build-dir DIR` | Folder with `vtvl_sim`, `vtvl_fsw` and `vtvl_orbit` (`.exe` on Windows). Required |
| `--out DIR` | A new or empty folder. A demonstration never overwrites an earlier one. Required |
| `--archive ZIP` | `VTVL_recovery_outputs_P19_P21.zip` (kept outside the repository): its SHA-256 and every file in it are checked. Without it the check is SKIPPED, which does not fail the run |
| `--full-studies` | Also runs D4S (about 400 recovery flights) |
| `--jobs N` | Parallel flights for D4S (default 2) |

Run time: about 2.5 minutes without `--full-studies` (D4 is most of it). D4S takes about 50 s per
flight per core: several hours on 2 cores, about an hour with 8.

**Exit code:** 0 when every component is PASS; 1 when any is FAIL, NOT RUN or UNRESOLVED; 2 for a
usage error, a missing program or a non-empty output folder (P22-06, P22-06A).

**Output folder:** `DEMO_REPORT.md` (readable) and `demo_report.json` (every check, value, limit
and source), plus each program's own outputs: `d1_hop/` (both run folders), `d2_ascent/` (result
and flight log), `d3_orbit/` (the 885 samples), `d4_recovery/` (each case's result and command
record), `d4_studies/` with `--full-studies`. Keep it outside the repository: generated outputs
are not committed.

## 3. The checks

Every expected value and tolerance comes from `config/demo/demo.toml`, each with its source. A
value without a source makes its check UNRESOLVED, never PASS.

**D1, the hop.** (a) both runs exit 0; (b) touchdown within the touchdown limits (LND-01), terminal
event `landed`; (c) all eight guidance transitions, PadHold to Landed, logged in order, each with
its guard; (d) no ground-truth access; (e) SIL equality: the separate-process flight software
(`vtvl_fsw`, `vtvl_fsw.exe` on Windows) lands with an identical touchdown block (P22-05).

**D2, the ascent.** (a) solved, ends at the spacecraft CUTOFF, exit 0; (b) exit gates AV-1 to AV-3
pass and the Python evaluation agrees; (c) the configuration hashes in the result equal the input
files'; (d) the Python reference re-flies the C++ steering to the same cutoff (1 m, 1e-3 m/s,
1 kg: the Phase 18 cross-check tolerances).

**D3, orbit propagation** (P22-03). DOP853, requested rtol 1e-12, atol 1e-9, 10 periods, a sample
every 60 s. (a) the insertion orbit from `elements` equals D2's (round-off allowance 0.01 m);
(b) the J2 energy integral and the polar angular momentum conserved within 1e-10 relative (ORB-V2);
(c) mean nodal regression within 1 % of first-order J2 theory (ORB-V3; apsidal rotation not
checked, the orbit being near circular); (d) SciPy DOP853 agrees at every sample (1e-3 m,
1e-6 m/s, ORB-V10); (e) convergence: the final-state difference from rtol 1e-12 shrinks from
rtol 1e-10 to 1e-11. **These bound the integration error of the model only; they are not evidence
of physical accuracy.**

**D4, the recovery finding.** Cases: R1 return to the launch site; R2 downrange to the natural
impact site (P20-01); R3 downrange to the burned-trajectory site (P21-01). Per case: (a) the
program completes; (b) the outcome classes (outcome, predicted outcome, abort phase, limits
exceeded) equal the closure report's **exactly**; (c) the key numbers in two parts (P22-04):
(i) equal to the closure report to the digits it prints, (ii) within 1e-6 relative of their
full-precision references; (d) the Python replay of the command record ends within 1 cm of the C++
flight; (e) the result reports its solver settings, equal to the configuration (E4-A1-G1).
**If any case reaches the approach gate, or any class differs, D4 FAILS with "FINDING CHANGED:
investigate before any claim"**: the demonstration never reports a recovery success, and never
quietly repeats the old finding.

**D4S** (with `--full-studies`). From the live separation state: the eight P20 sensitivity cases
at the natural site (all abort); both 100-case dispersion campaigns, seed 20261126, natural and
burned sites (0 at the gate, 100 aborted in the zone, 100 over the q limit; the flown peak-q
range by the two-part check); both P21 trade grids (96 flights each, no feasible point). A study
reaching the gate is a changed finding.

## 4. Results so far (2026-11-27)

| Platform | D1 | D2 | D3 | D4 | Overall |
| --- | --- | --- | --- | --- | --- |
| Linux, GCC 13, Release (Ninja) | PASS | PASS | PASS | PASS | PASS, exit 0 |
| Linux, Clang 18, Release | PASS | PASS | PASS | PASS | PASS, exit 0 |
| Windows, MSVC, Release | PASS | PASS | PASS | PASS | PASS, exit 0 |

All three with `--archive` (PASS). D4S has not yet been run end to end on any platform: that is
part of final validation (tracker #21). Measured on Linux GCC:

- **D1:** landed at 44.6 s; touchdown at 0.79 m/s down, 0.14 m/s across, tilt 0.34 deg, 0.29 m from
  the pad; the SIL run's touchdown block is identical.
- **D2:** 200 km orbit (perigee 199,999.93 m, apogee 200,000.00 m), propellant margin 9,274 kg,
  losses 1,488 m/s, kick 3.162 deg; the Python re-flight ends 8 mm and 2.6e-5 m/s from the C++.
- **D3:** period 5,309.6 s, 885 samples, 4,438 steps, none rejected; energy and h_z conserved to
  9e-15; nodal regression -7.871 deg/day against -7.860 from theory (0.15 %); SciPy within 1e-6 m;
  convergence 3.5 mm (rtol 1e-10) and 0.59 mm (1e-11).
- **D4:** see the table below; replays within 0.4 to 3.2 mm.

| Case | Outcome (all three platforms) | Key numbers (live) |
| --- | --- | --- |
| R1 launch site | ABORT_FAILED: the boostback runs dry (46.8 s, 99.3 t, 1,837 m/s), predicted impact 397.7 km from the tower | 392.7 km from the abort zone; flown peak q 157.7 kPa (limit 60 kPa) |
| R2 natural site | ABORT_IN_ZONE through exceeded limits: reserve 19.7 t reached with predicted q 114.7 kPa and a 904 m miss | flown peak q 424 kPa |
| R3 burned site | ABORT_IN_ZONE through exceeded limits: reserve 21.3 t reached at 136 kPa, 524 m miss | flown peak q 281 kPa |

**Cross-platform agreement (P22-04 measurement):** outcome classes identical on all three; Clang
bit-identical to GCC; Windows within 1.9e-9 relative of Linux (largest: the R2 reserve, 0.04 g of
19.7 t). The full table is in DECISIONS.md (2026-11-27).

## 5. What is UNRESOLVED, truth-fed or hypothetical

- **Hypothetical vehicles.** VTVL-H1 and the two-stage vehicle (sized by the Phase 17 tool) are not
  real vehicles; no value is taken from one.
- **UNRESOLVED values** (labelled in every result): the ascent's minimum throttle (P18-04),
  separation and ignition placeholders (P18-08), the ground reference height (P18-10), drag
  (S-07, constant Cd); the recovery's geometry (S-08), engine fractions, Cd 1.0, the q and heating
  limits, the guidance constants (P19-03 to P19-08, P20-02) and the dispersion sizes (P20-04).
- **Truth-fed guidance.** The ascent and recovery guidance runs inside `vtvl_orbit` on the true state
  and atmosphere: analysis, not flight software (FSW-10 not met for the expansion vehicles; E6 note;
  tracker #31). P20-I6 (the recovery guidance sees the true dispersed atmosphere) is still Proposed.
- **Models:** the hop on a flat Earth (D2, E1); the ascent and recovery as 3-DoF point masses (no
  attitude, grid fins or lift); orbit propagation at gravity level G1 (no drag, Moon, Sun or higher
  harmonics).
- **Numerical gaps of the recovery,** deferred to the 6-DoF recovery specification (Phase 25):
  no dedicated event-location accuracy test (E4-A1-G2) and no convergence study (E4-A1-G3).
- **Scope of the finding:** this vehicle, this guidance, 3-DoF. Not a statement that booster recovery
  is infeasible in general (closure report section 7).
- **No physical validation** of any kind; no external comparison has been made.

## 6. What it is not

Not a mission simulation of the full expansion (no multi-vehicle, cislunar, capture or entry
flight; those are Phases 23 to 31). Not a visualization (no visualization physics, none needed).
Not a substitute for ctest and `pytest --full`. Not a demonstration that recovery works: its point
for D4 is that the recorded **infeasible** finding is reproduced, exactly, from a live run.

## 7. When something fails

| Symptom | Meaning |
| --- | --- |
| Exit 2, "missing program" | Build first; point `--build-dir` at the folder holding the three programs |
| Exit 2, "exists and is not empty" | Choose a new `--out` folder |
| A component FAIL | `DEMO_REPORT.md` lists the failing check with its measured value, criterion and source. Do not change a tolerance to make it pass: report it |
| D4 "FINDING CHANGED" | A recovery case or study reached the gate or changed class: the recorded finding no longer holds for this code. Investigate before any claim |
| D3 and D4 NOT RUN | D2 did not pass, so there is no live initial state |
| UNRESOLVED | A criterion is not approved (P22-06A): not a pass |

## 8. Traceability

| Item | Where |
| --- | --- |
| Specification and decisions | `docs/specs/P22_DEMONSTRATION.md`; DECISIONS.md 2026-11-27 (P22-01 to P22-08, P22-06A, E4-A1-G1) |
| Driver, configuration, tests | `python/vtvl/demo.py`, `config/demo/demo.toml`, `python/tests/test_demo.py` (22 fast tests, one end to end; mutation checks recorded in DECISIONS) |
| Recovery solver settings in the output | `vtvl_orbit recover` JSON `numerical` block; MATHEMATICAL_MODEL section 38 |
| Expected recovery values | Closure report sections 3 and 4 (with its correction note for R1, 2026-11-27); archive folders listed in `demo.toml` |
| Commits | Step 1 `7deb76c`, step 2 `27befd2`; step 3 and this document: to be committed |

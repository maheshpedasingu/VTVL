# Phase 22: the reproducible December 31 demonstration (specification)

Status: **Proposed** (2026-11-27). Written under the approved, amended E8 and the Post-Phase 21
Engineering Work Execution Directive. Nothing is built until the owner approves this document.
Decisions P22-01 to P22-07 (section 9) are Proposed.

## 1. Purpose and scope

One command runs four components, each from its configuration files, each with its own checks, and
writes one report:

| # | Component | What it shows | Claim it may make |
| --- | --- | --- | --- |
| D1 | The hop (VTVL-H1) | Guided hop and landing on realistic sensors, flight software in its own process | **Verified** (Phases 1 to 10: L1, L2, L4, L6, SIL) |
| D2 | Ascent to orbit | The sized two-stage vehicle flown to the 200 km, 28.5 deg target orbit | **Met (analysis)**: implemented, tested, verified, cross-checked; truth-fed guidance; hypothetical vehicle |
| D3 | Orbit propagation | The D2 insertion state propagated with J2 | **Verified** orbital module (Phase 12) applied to that state |
| D4 | The recovery finding | The three nominal recovery concepts re-flown live from the D2 separation state | **INFEASIBLE FOR THE CURRENT VEHICLE CONFIGURATION AND ENTRY-BURN-ONLY GUIDANCE** (closure report) |

What it is not: no new capability, no new physics, no model change, no visualization physics, no
prerecorded trajectory, no hardcoded result. It does **not** replace the test suites: ctest (fast
and full) and `pytest --full` stay the acceptance evidence (section 7), and the report says so.

Out of scope (deferred, unchanged): 6-DoF recovery, multi-vehicle work, cislunar navigation, the
separation stroke, tower capture, orbital and lunar visualization.

## 2. The command

```
python -m vtvl.demo --build-dir <dir with vtvl_sim, vtvl_fsw, vtvl_orbit> --out <new empty dir>
                    [--archive <VTVL_recovery_outputs_P19_P21.zip>] [--full-studies] [--jobs N]
```

- Run from `python/` (as the tests are). Python 3 with NumPy and SciPy, the versions the tests use;
  no GPU, no network.
- Windows: `--build-dir build\<preset>\Release` (or the MSVC preset's folder); Linux:
  `--build-dir build/linux-gcc` or `build/linux-clang`.
- `--out` must not exist or must be empty: a demonstration never overwrites an earlier one.
- Components run in the order D1, D2, D3, D4; D3 and D4 take their initial states from D2's live
  output, never from a stored file.

New files (all under version control except the outputs):

| File | Role |
| --- | --- |
| `python/vtvl/demo.py` | The driver: runs the programs, runs the checks, writes the report. Calls the existing functions of `ascent.py`, `orbit.py`, `recovery.py`; no physics of its own |
| `config/demo/demo.toml` | The demonstration's own settings (section 4): which scenario files, the propagation span, the expected recovery outcomes, the archive hash |
| `python/tests/test_demo.py` | Tests of the driver (section 6) |
| `docs/DEMONSTRATION.md` | The demonstration document (tracker #20), after the build |

## 3. Components

### D1: the hop

| Item | Specification |
| --- | --- |
| Executable | `vtvl_sim config/scenarios/guided_landing.toml --out <out>/d1_hop --fsw-process <build>/vtvl_fsw` |
| Inputs | `guided_landing.toml`, `h1.toml` (unchanged), seed 1 as in the file |
| Outputs | The program's run directory (`run.json`, `telemetry.csv`, `navigation.csv`, `replay.json`, ...) and its console summary, kept as written |
| Checks | (a) the program exits 0; (b) `run.json` reports touchdown within the touchdown limits (LND-01) and the terminal event `landed`; (c) every guidance transition from PadHold to Landed is present with its logged guard; (d) `truth_access` is false; (e) SIL equality (P22-05): the same scenario run in-process gives the same `run.json` touchdown block |
| Acceptance | All of (a) to (e) |
| Failure behaviour | Any check false: D1 FAIL with the measured values against the limits; the other components still run |
| Reproducibility | Deterministic (fixed tick, fixed seed); the report keeps the touchdown values to full precision for comparison between runs |
| Limitations | Flat Earth (D2 decision, E1); hypothetical vehicle; the touchdown limits are the project's stated limits, not a physical certification |
| Run time | 0.47 s in-process, 1.1 s SIL, on Linux (measured 27 Nov; the two touchdown blocks were identical) |

### D2: ascent to orbit

| Item | Specification |
| --- | --- |
| Executable | `vtvl_orbit ascent ...` with every argument built by `ascent.cpp_args` from `config/ascent/expansion_ascent.toml` and `config/vehicles/expansion_sized.toml`, with the provenance hashes (P18-11), and `--log` to the output directory |
| Inputs | Those two files, unchanged |
| Outputs | The program's JSON result and its log CSV, kept as written |
| Checks | (a) `ok` and `solved` true, termination `CUTOFF` in the spacecraft phase; (b) exit gates AV-1 (insertion errors within the Phase 18 tolerances), AV-2 (constraints C1 to C8) and AV-3 (loss identity), evaluated by the existing functions; (c) the provenance hashes in the result equal the files' SHA-256; (d) independent check: the Python reference re-flies the same steering from the same inputs and agrees within the Phase 18 cross-check tolerance (L3) |
| Acceptance | All of (a) to (d) |
| Failure behaviour | D2 FAIL with the failing gate and its value. D3 and D4 then **do not run** (they have no live initial state) and are reported NOT RUN, with the reason |
| Reproducibility | Deterministic; the report keeps the insertion state, the propellant margin and the losses to full precision |
| Limitations | 3-DoF point mass; truth-fed guidance (FSW-10 not met, E6 note); placeholder drag (S-07); UNRESOLVED engine and separation values (P18-04, P18-08); hypothetical vehicle sized by the Phase 17 tool |
| Run time | 3.4 s for the C++ run on Linux (measured 27 Nov); the Python re-flight to be measured at build |

### D3: orbit propagation

| Item | Specification |
| --- | --- |
| Executable | `vtvl_orbit propagate j2 <rtol> <atol> <D2 insertion r, v> 0 <sample times>` and `vtvl_orbit elements` on the insertion state |
| Inputs | D2's live insertion state; span and tolerances from `demo.toml` (P22-03) |
| Outputs | The propagated states and elements as JSON, and a CSV of the samples |
| Checks | (a) periapsis and apoapsis heights of the insertion orbit (from `elements`) equal D2's reported insertion orbit; (b) specific energy and the polar angular momentum component (conserved under J2) drift below the ORB-V2 bound; (c) mean nodal regression and apsidal rotation over the span within 1 % of the first-order J2 formulas (ORB-V3, L4); (d) independent check: the Python reference (SciPy DOP853, `orbit.py`) propagates the same state and agrees within the ORB-V10 tolerance (L3) |
| Acceptance | All of (a) to (d) |
| Failure behaviour | D3 FAIL with the failing quantity; D4 still runs (it depends on D2, not D3) |
| Reproducibility | Deterministic adaptive integration; tolerances stated in the report |
| Limitations | G1 (point-mass Earth + J2): no drag above the insertion height, no Moon or Sun, no higher harmonics; the orbit's lifetime is not predicted |
| Run time | To be measured at build |

### D4: the recovery finding

| Item | Specification |
| --- | --- |
| Executable | `vtvl_orbit recover ...` with every argument built by the existing `recovery.py` functions from `config/recovery/expansion_recovery.toml` and `expansion_downrange.toml`; the downrange-burned site from `--downrange-burned` (P21-01) |
| Inputs | D2's live booster separation state (`recovery.separation_state` from the live D2 result) and the two configuration files, unchanged |
| Cases (nominal mode) | R1 return to the launch site (Phase 19); R2 downrange, natural-impact site (Phase 20); R3 downrange, burned-trajectory site (P21-01) |
| Outputs | Each case's JSON result and command CSV, kept as written |
| Checks per case | (a) the program exits as it does for an infeasible case and prints its JSON; (b) the outcome classification equals the closure report's: R1 boostback runs dry, separation gate abort, ABORT_FAILED; R2 reserve reached, abort, ABORT_IN_ZONE with LIMITS EXCEEDED; R3 reserve reached, abort with the q limit exceeded; (c) the key numbers (reserve, predicted q and miss at the reserve, flown peak q, site position) agree with the closure report's values within the P22-04 tolerance; (d) independent check: the Python replay of the case's command CSV agrees with the C++ trajectory within the Phase 19 replay tolerance (L3) |
| Archive check (with `--archive`) | The archive's SHA-256 equals the value in the closure report and `demo.toml`; every file listed in its SHA256SUMS hashes correctly. Without `--archive`: reported **SKIPPED**, never as passed |
| Full-studies mode (`--full-studies`) | Also re-runs the P20 sensitivity cases, both 100-case dispersion campaigns (seed 20261126) and the P21 propellant grid by the existing scripts, and checks their summaries against the closure report (0 of 100 at the gate; 100 of 100 over the q limit; no feasible grid point). Minutes, not seconds; run time measured at build |
| Acceptance | All checks of R1 to R3 (and of the studies, when run) agree with the recorded finding |
| Failure behaviour | **If a case reaches the approach gate, or any outcome differs from the closure report, D4 FAILS with "FINDING CHANGED: investigate before any claim"**: the demonstration never reports a recovery success, and never quietly reports the old finding either. A check that cannot run (missing program, missing archive) is NOT RUN or SKIPPED, stated |
| Report text | The finding, verbatim: "INFEASIBLE FOR THE CURRENT VEHICLE CONFIGURATION AND ENTRY-BURN-ONLY GUIDANCE"; with the closure report's scope limits (3-DoF, this vehicle, this guidance; not all architectures) |
| Limitations | Those of the closure report: 3-DoF point mass, no grid fins or attitude dynamics, truth-fed guidance, P20-I6 (the guidance sees the true atmosphere), no recovery convergence study |
| Run time | To be measured at build |

## 4. Configuration (`config/demo/demo.toml`)

Holds only references and expectations, never physics:

- the scenario and vehicle files of D1 to D4 (paths);
- D3's span, sample interval, rtol and atol (P22-03);
- D4's expected outcomes per case, copied from the closure report with its section numbers, and the
  P22-04 tolerances;
- the archive's SHA-256 (`4e30d8c8184202c9cf5550c6427944b8098c4ead017c46623a781dcf07c87800`).

Every expected value carries its source (document and section). A value with no source is
UNRESOLVED and the check that uses it reports UNRESOLVED, not PASS.

## 5. The report

`<out>/demo_report.json` and `<out>/DEMO_REPORT.md`, with:

- per component: status (PASS, FAIL, NOT RUN, SKIPPED), each check with its measured value, its
  limit and its source, the claim of section 1 and the limitations;
- for D4: the finding text and, per case, the outcome and the numbers;
- provenance: date and time, platform and compiler (from the build's CMake cache), Python and
  library versions, the SHA-256 of each program and each input file, the command line;
- a closing line: "This demonstration does not replace the test suites; acceptance rests on ctest
  (fast and full) and pytest --full on Windows and Linux."

Exit code (P22-06): 0 when every component is PASS (D4 PASS means the infeasible finding was
reproduced); 1 when any component is FAIL or NOT RUN; 2 for a usage error or a missing program.
SKIPPED alone (no archive) does not change the exit code but is printed in the summary.

## 6. Tests of the demonstration (`python/tests/test_demo.py`)

| Test | Shows |
| --- | --- |
| End to end (marked full) | The command on the current build exits 0 and every component is PASS; D4 reports the finding text verbatim |
| Refuses an existing output | A non-empty `--out` stops the run before anything executes |
| Missing program | Exit 2, the missing program named |
| D2 failure stops D3 and D4 | With a deliberately unreachable orbit passed through a test-only override of the D2 inputs (in the test, not in the driver's options), D3 and D4 are NOT RUN, exit 1 |
| A changed finding fails | With a stubbed recovery result that reaches the gate, D4 is FAIL with "FINDING CHANGED", never PASS |
| A value without a source | Reports UNRESOLVED, not PASS |
| Archive check | A correct archive passes; one altered byte fails; no archive is SKIPPED |
| Mutation checks | Breaking each component's main check (as for every verification test) makes the test fail; recorded in the phase report |

## 7. Acceptance checklist (Phase 22)

- [ ] Specification approved (this document, P22-01 to P22-07)
- [ ] `demo.py`, `demo.toml` and `test_demo.py` implemented; no change to any model, program or
      existing configuration (`git diff --stat` shows only the new files and the documents)
- [ ] The command exits 0 on Windows (MSVC, Release) and on Linux (GCC and Clang, my environment;
      not CI)
- [ ] D1 PASS; D2 PASS; D3 PASS; D4 PASS with the finding text verbatim
- [ ] With `--archive`: the archive check PASS on both platforms
- [ ] `--full-studies` run once on each platform and its summaries agree with the closure report
- [ ] The two platforms' reports compared: the numbers agree within P22-04, and the differences are
      recorded
- [ ] `test_demo.py` passes, with the mutation checks recorded
- [ ] ctest fast and full, and `pytest --full`, pass on both platforms after the change
- [ ] `docs/DEMONSTRATION.md` written: how to run, what each component shows, what is UNRESOLVED,
      the limitations; no claim beyond section 1's column
- [ ] DECISIONS.md: the P22 decisions recorded with the owner's answers
- [ ] Outputs not committed (the `--out` directory stays outside the repository)
- [ ] Commits by the owner, under his identity

## 8. Risks

| Risk | Handling |
| --- | --- |
| Cross-platform differences in the adaptive integrations move a D4 number beyond the tolerance | P22-04 tolerances set from measured Windows and Linux differences, recorded; outcome classes compared exactly |
| The archive is not available on a machine | SKIPPED, stated; the live re-flight still runs |
| Run time of `--full-studies` | Optional mode; `--jobs` as in the existing scripts |
| A reader takes the report as a mission success | Every component states its claim level and limitations; D4 leads with the infeasible finding |

## 9. Decisions to approve

| ID | Decision | Recommended | Alternatives |
| --- | --- | --- | --- |
| P22-01 | The driver | A Python module (`vtvl.demo`) calling the existing C++ programs and Python functions; runs the same on Windows and Linux | A CMake target; a shell or PowerShell script per platform |
| P22-02 | The hop scenario | `guided_landing.toml` (hop and landing, realistic sensors) with the flight software in its own process (SIL) | `guided_hop.toml` (no landing); in-process only |
| P22-03 | D3 span and tolerances | 10 orbital periods of the insertion orbit, a sample every 60 s, rtol 1e-12 and atol 1e-6 (F1's default for coast) | One day; the ascent's rtol 1e-10 |
| P22-04 | D4 tolerances against the closure report | Outcome classes compared exactly; numbers within a tolerance **UNRESOLVED until measured**: set from the Windows and Linux differences at build, then approved | A fixed relative tolerance chosen now (would be an invented value) |
| P22-05 | SIL equality in D1 | The touchdown block of the SIL run equals the in-process run (the project's existing SIL equality) | No SIL run in the demonstration |
| P22-06 | Exit codes | 0 all PASS; 1 any FAIL or NOT RUN; 2 usage or missing program; SKIPPED does not fail | Non-zero on SKIPPED too |
| P22-07 | Re-flight of D4 from the live D2 state | Yes (no stored separation state); the closure report's values are the expected results | Re-fly from the stored separation state of the closure report |

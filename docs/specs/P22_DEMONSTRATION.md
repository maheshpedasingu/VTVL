# Phase 22: the reproducible demonstration (specification)

Status: **Approved, as amended, by the owner on 2026-11-27** (tracker #18; DECISIONS 2026-11-27).
Amended 2026-11-27 after the owner's review. Written under the approved, amended E8 and the Post-Phase 21 Engineering Work
Execution Directive. Decisions (section 9): P22-01, P22-02, P22-05, P22-06, P22-07 approved;
P22-03 approved amended; P22-04 approved conditionally. P22-06A approved. P22-04 approved after measurement (two-part check, 1e-6). Amended again 2026-11-27: E4-A1-G1 is an exit gate of this phase,
E4-A1-G2 and G3 are deferred to Phase 25 (section 10). The 31 December date is no longer mandatory (owner, 2026-11-27): no
step here is shortened to meet a date. Unresolved items: section 10.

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

One program change belongs to this phase, by the owner's decision of 2026-11-27 (E4-A1-G1, an
exit gate): `vtvl_orbit recover` adds its effective solver settings (rtol, atol, maximum steps per
second, event-location tolerance) to its JSON output, with a test. It is output only: no model,
guidance or numerical setting changes, and the recovery results must stay identical (checked).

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
| Integration method (P22-03) | The orbital module's DOP853 (Dormand-Prince 8(5,3), embedded error control, F1; MATHEMATICAL_MODEL 27). Requested rtol 1e-12; atol 1e-9 (m and m/s, the error scale atol + max(\|y\|, \|y_new\|) rtol per component), the settings of the verified cross-check `test_cpp_matches_scipy_dop853_step_for_step`. The program takes them as arguments and does not echo them, so the report records them, with the step, rejected-step and evaluation counts the program prints |
| Span and sampling | 10 periods of the insertion orbit (from its semi-major axis), a sample every 60 s, plus the final time |
| Inputs | D2's live insertion state; method, span and tolerances from `demo.toml` |
| Outputs | The propagated states and elements as JSON, and a CSV of the samples |
| Checks | (a) periapsis and apoapsis heights of the insertion orbit (from `elements`) equal D2's reported insertion orbit; (b) conservation: the J2 energy integral and the polar angular momentum component (both conserved by the J2 model in inertial axes) reported at every sample as relative errors, the largest within ORB-V2's bound, 1e-10 relative (the bound of `test_phase12_orbit.cpp`; not relaxed without a decision); (c) mean nodal regression over the span within 1 % of the first-order J2 formula (ORB-V3, L4); apsidal rotation is reported but not checked, because the insertion orbit is near circular and its argument of periapsis is ill-defined; (d) independent check (L3): the Python reference (SciPy DOP853, `orbit.py`) propagates the same state with the same settings and agrees within the cross-check's tolerances, 1e-3 m and 1e-6 m/s, at every sample; (e) numerical convergence (L5): the same propagation at rtol 1e-10 and 1e-11 (atol unchanged); the final-state differences from the 1e-12 run are reported and must shrink as the tolerance tightens (1e-11 closer than 1e-10). The size of the difference is reported, not judged against an invented limit |
| Acceptance | All of (a) to (e) |
| Failure behaviour | D3 FAIL with the failing quantity; D4 still runs (it depends on D2, not D3) |
| Reproducibility | Deterministic adaptive integration; tolerances stated in the report |
| Limitations | Gravity level G1 (Part 2 section 2.1; point-mass Earth + J2): no drag above the insertion height, no Moon or Sun, no higher harmonics; the orbit's lifetime is not predicted. **The tolerance and convergence checks bound the integration error of this model only; they are not evidence of physical accuracy** (the report says so beside the results) |
| Run time | To be measured at build |

### D4: the recovery finding

| Item | Specification |
| --- | --- |
| Executable | `vtvl_orbit recover ...` with every argument built by the existing `recovery.py` functions from `config/recovery/expansion_recovery.toml` and `expansion_downrange.toml`; the downrange-burned site from `--downrange-burned` (P21-01) |
| Inputs | D2's live booster separation state (`recovery.separation_state` from the live D2 result) and the two configuration files, unchanged |
| Cases (nominal mode) | R1 return to the launch site (Phase 19); R2 downrange, natural-impact site (Phase 20); R3 downrange, burned-trajectory site (P21-01) |
| Outputs | Each case's JSON result and command CSV, kept as written |
| Checks per case | (a) the program exits as it does for an infeasible case and prints its JSON; (b) the outcome classification equals the closure report's: R1 boostback runs dry, separation gate abort, ABORT_FAILED; R2 reserve reached, abort, ABORT_IN_ZONE with LIMITS EXCEEDED; R3 reserve reached, abort with the q limit exceeded; (c) the key numbers (reserve, predicted q and miss at the reserve, flown peak q, site position) compared with the closure report's values: reported with their differences, and judged against the P22-04 tolerance only once it is approved (until then the check reports UNRESOLVED, never PASS); (d) independent check: the Python replay of the case's command CSV agrees with the C++ trajectory within the Phase 19 replay tolerance (L3); (e) E4-A1-G1: the case's JSON carries its effective solver settings, and they equal the configuration file's |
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
- [ ] `demo.py`, `demo.toml` and `test_demo.py` implemented; no change to any model or existing
      configuration; the only program change is E4-A1-G1 (`git diff --stat` shows the new files,
      the documents, and the recovery output code and its test)
- [ ] E4-A1-G1 (exit gate): `vtvl_orbit recover` reports its effective solver settings; a C++ test
      and a Python test check them against the configuration; the recovery results (outcome,
      numbers, command CSV) are identical before and after the change, on Windows and Linux
- [ ] The command exits 0 on Windows (MSVC, Release) and on Linux (GCC and Clang, my environment;
      not CI)
- [ ] D1 PASS; D2 PASS; D3 PASS; D4 PASS with the finding text verbatim
- [ ] With `--archive`: the archive check PASS on both platforms
- [ ] `--full-studies` run once on each platform and its summaries agree with the closure report
- [ ] D3's convergence (e) and conservation (b) results recorded on both platforms
- [ ] P22-04: identical deterministic D4 cases run on Windows and Linux; the actual differences
      recorded; a tolerance proposed from them with its justification, and approved by the owner
- [ ] With the approved P22-04 tolerance: D4's numbers agree on both platforms; outcome classes
      identical (exact)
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
| Cross-platform differences in the adaptive integrations move a D4 number | P22-04: the tolerance is set only from measured Windows and Linux differences, recorded and justified; outcome classes compared exactly, never relaxed for numerical variation |
| The archive is not available on a machine | SKIPPED, stated; the live re-flight still runs |
| Run time of `--full-studies` | Optional mode; `--jobs` as in the existing scripts |
| A reader takes the report as a mission success | Every component states its claim level and limitations; D4 leads with the infeasible finding |

## 9. Decisions (owner's answers, 2026-11-27)

| ID | Decision | Status |
| --- | --- | --- |
| P22-01 | The driver: a Python module (`vtvl.demo`) calling the existing C++ programs and Python functions; the same on Windows and Linux | **Approved** |
| P22-02 | The hop: `guided_landing.toml` (hop and landing, realistic sensors) with the flight software in its own process (SIL) | **Approved** |
| P22-03 | D3: 10 orbital periods, a sample every 60 s, requested rtol 1e-12. Amended: the method (DOP853) and the absolute tolerance (1e-9) documented explicitly; numerical convergence checked (rtol 1e-10, 1e-11 against 1e-12) and conservation errors reported; solver tolerance never presented as proof of physical accuracy (D3 rows above) | **Approved, amended** |
| P22-04 | D4 against the closure report: outcome classifications agree **exactly**, never weakened for numerical variation. Numbers (approved 2026-11-27 after measurement): (i) the closure report to its printed digits; (ii) full-precision references (Linux GCC, 2026-11-27) within 1e-6 relative, 500 x the measured Windows/Linux difference of 1.9e-9 (DECISIONS 2026-11-27) | **Approved** |
| P22-05 | SIL equality in D1: the SIL run's touchdown block equals the in-process run's | **Approved** |
| P22-06 | Exit codes: 0 when every component is PASS; 1 when any component is FAIL or NOT RUN; 2 usage error or missing program; SKIPPED alone does not change the exit code and is printed | **Approved** |
| P22-07 | D4 re-flown from the live D2 separation state; the closure report's values are the expected results | **Approved** |

## 10. Dependencies and unresolved items

| Item | Depends on / state |
| --- | --- |
| Approval of this amended specification | **Approved** 2026-11-27 |
| Build (tracker #19) | That approval |
| P22-04 numerical tolerance | **Approved** 2026-11-27: two-part check, 1e-6 relative to references (measured: Windows 1.9e-9, Clang 0) |
| D3 convergence result | Measured during the build; the "shrinks as the tolerance tightens" check could fail, and would then be reported, not tuned |
| D3 conservation at rtol 1e-12 over 10 periods | The 1e-10 bound comes from a shorter test; if not met it is reported FAIL and brought to the owner |
| D4 archive check | Needs `VTVL_recovery_outputs_P19_P21.zip` on the machine; otherwise SKIPPED |
| D4 under the E4 amendment | E4-A1-G1 (solver settings in the recovery output) is an **exit gate of this phase** (owner, 2026-11-27). E4-A1-G2 (no dedicated event-location accuracy test; bisection to 1e-9 s) and E4-A1-G3 (no recovery convergence study) are **formally deferred** to the 6-DoF recovery specification (Phase 25): the demonstration reports them as limitations of D4 and does not fix them |
| P22-06A (**Approved** 2026-11-27) | A component with an UNRESOLVED check (for example D4 (c) before P22-04's tolerance is approved) reports UNRESOLVED, which is not PASS; the exit code is 1 |
| P22-08 (**Approved** 2026-11-27) | `--full-studies`: `recovery_dispersions` and `recovery_trade` gain `--site natural\|burned` (default burned) so both 100-case campaigns can be re-run; no physics change |
| Implementation notes (2026-11-27) | Until P22-04 is approved the command exits 1 with D4 UNRESOLVED (P22-06A), the finding reproduced; the closure report's R1 figures were corrected (DECISIONS 2026-11-27); `recovery.cpp_site` gained an optional `overrides` argument (the P20-01 natural site for R2) |
| Final validation (tracker #21) | Build and demonstration document done; ctest fast and full and `pytest --full` on both platforms |

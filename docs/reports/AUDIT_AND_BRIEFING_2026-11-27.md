# Repository audit, Tasks 12 and 13, and the E6/E7/E8/H8 decision briefing (2026-11-27)

Prepared by Claude under the post-Phase 21 directive. **No decision has been approved or changed
by this report.** Every "Recommended" below is a proposal for Mahesh to decide.

## 1. Execution assessment

### 1.1 What was inspected, and what could not be

- Inspected: my working copy of the repository (Linux), which holds every file delivered up to the
  P21-01 commit (`2f47859`) and the closure report; `docs/DECISIONS.md`, `docs/specs/`,
  `docs/expansion/` (Parts 1 to 3), `docs/reports/`, `docs/MATHEMATICAL_MODEL.md`,
  `docs/TESTING.md`, `.github/workflows/ci.yml`, `python/tests/conftest.py`,
  `python/tests/test_harness.py`, `tests/CMakeLists.txt`.
- **Not inspectable by me:** the Git history, branch, working tree and local Git identity of
  `E:\VTVL`. My copy has no Git metadata, and GitHub is 22 commits behind. These need the owner's
  `git status`, `git log --oneline -25` and `git config --local user.name` / `user.email` output.
  My copy matches the owner's commits only as far as the delivered zips were applied unchanged.

### 1.2 Tracker against the repository

| # | Task | Tracker status | Actual state | Evidence |
| --- | --- | --- | --- | --- |
| 1 | ctest for 2f47859 on Windows | To do | Not shown yet | The owner's paste had pytest (297 passed) only |
| 2 | Commit the closure report | To do | Not yet in a commit I have seen | — |
| 3 | Archive the outputs | To do | Owner action | — |
| 4 | Decide to push | Waiting on decision | Owner decision | — |
| 5 | First CI run | Blocked | **Tracker wording wrong**: CI has run before (first fully green run on `dfe806f`, 2026-11-21; Phase 9 pushed as `8d7a44e`). It has not run on the 22 unpushed commits | DECISIONS P2-09 row; Phase 9 exit gate |
| 6–9 | E6, E7, E8, H8 | Waiting on decision | Proposed since 2026-11-23 | Section 4 below |
| 10 | Phase 10b/10c choices | Waiting on decision | Proposed, never reviewed | DECISIONS lines 366, 377 |
| 11 | Phase 12a–16 choices | Waiting on decision | Proposed, implemented and tested | DECISIONS |
| 12 | Hardening entry vs H-T4 | To do | **Done in this report** (section 2) | — |
| 13 | Phase 1–8 audit | To do | **Done in this report** (section 3) | — |
| 14 | P19-01 to P19-10 | Waiting on decision | Proposed, implemented | — |
| 15–21 | Expansion docs, Phase 22, final validation | Blocked | Correctly blocked on E8 | — |
| 22–27 | Deferred items | Deferred / Blocked | Correct | — |

### 1.3 Errors found in my own earlier statements (corrected)

- "CI has never run" (closure report section 10, tracker #4 and #5): **wrong.** CI ran and passed
  up to at least the Phase 9 push. Correct statement: CI has not run on the 22 unpushed commits
  (Phases 10 to 21 work as far as it is unpushed). Corrected in the closure report and tracker.
- Stale text, not corrected without your say-so: the first lines of `.github/workflows/ci.yml`
  still say "written without network access and not yet run"; `README.md` says CI is "Running;
  green", which is true only for the commits it ran on.

### 1.4 Engineering issues found (no change made; for decision)

1. **The Phase 18 to 21 guidance is not flight software.** Ascent and recovery guidance run inside
   `vtvl_orbit` on the TRUE state and the TRUE atmosphere. That conflicts with FSW-10 ("no ground
   truth outside the flagged test mode") and with E6 for those vehicles. The results are labelled
   as analysis, but the requirement is not met for the expansion vehicles. See E6 and H8.
2. **P4-08 / R-01 (NASA 6-DoF check cases) was deferred to "Phase 4b" and never done.** Its own
   entry says "the Phase 4 gate stays open until done" (MATHEMATICAL_MODEL line 491).
3. **P1-03 asked for a `URL_HASH` on GoogleTest after the first fetch; it was never added**
   (`tests/CMakeLists.txt` line 61 still has the comment).
4. **ENV-12 (atmosphere to 1000 km) is not met:** above 86 km the models use vacuum or a
   placeholder extension; MATHEMATICAL_MODEL says "a sourced 86 to 1000 km table replaces both
   later".
5. **BST-01 cannot be met by the current vehicle and guidance** (the recovery finding).
6. The CI sanitizer job runs every ctest test, including the `Full_` tests, in a Debug
   AddressSanitizer build. Those took minutes in Release; under the sanitizers they may run far
   longer. A likely CI problem to watch for (task 5), not yet observed.

## 2. Task 12: the hardening entry against H-T4

The entry "Hardening: tests fail on missing or stale C++ programs (PROPOSED)" (2026-11-24) holds
three items.

| ID | What it required | What exists now | Tests | Finding |
| --- | --- | --- | --- | --- |
| H-T1 | A Python test that needs a C++ program fails when it is missing; `VTVL_ALLOW_MISSING_PROGRAMS=1` skips instead, with the reason | `conftest.require_exe` fails, or skips with the reason when the variable is set | `test_harness.py`: `test_missing_program_fails`, `test_missing_program_skips_only_when_asked`, `test_present_program_is_found` | Implemented and tested. **Not superseded and never approved**: still Proposed |
| H-T2 | Fail when the program is older than any source file (timestamps, 2 s) | Replaced by H-T4: content manifest per program, re-hashed by the tests | `test_harness.py`: fresh build, changed source by content not time, old timestamps alone, deleted source and missing manifest, independent include scan | **Superseded by H-T4** (already recorded 2026-11-25). Fully covered: H-T4 does what H-T2 meant, by content |
| H-T3 | Campaigns keep their size; parallel runs optional, not adopted | T-01 (approved 2026-11-25) keeps every campaign at full size under `--full` and deselects them in fast runs; no campaign was shortened | `test_fast_run_deselects_only_full_tests_and_loses_none` | **Consistent with T-01 but never approved itself**; its `--runslow` name is now an alias of `--full` |

**Recommended:** record the entry as *partially superseded*: H-T2 superseded by H-T4; H-T1 to be
approved as implemented (with its tests); H-T3 to be approved, or recorded as superseded by T-01.
Your decision; nothing is changed until then.

## 3. Task 13: Phase 1 to 8 decisions still marked "need review"

The Phase 9 decision review (2026-11-22, approved "as written") covered P1-05, P5-07, P6-06 to
P6-14, P7-01 to P7-08 and P8-05 to P8-14; P8-01 to P8-04 were accepted on 2026-11-22. D1 to D8 were
approved on 2026-11-21. **The rest were never reviewed.** Implementation existing is not approval;
the recommendations below are for you to decide.

| IDs | Original status | Phase 9 review | Implementation | Test evidence | Recommended final status | Remaining action |
| --- | --- | --- | --- | --- | --- | --- |
| P1-01 hand-written Vec3/Mat3/Quaternion | Proposed | not covered | yes | `test_vec3`, `test_mat3`, `test_quaternion`, Python quaternion reference | Approve | — |
| P1-02 frame naming convention | Proposed | not covered | yes | `test_frames`; review | Approve | — |
| P1-03 GoogleTest v1.17.0 | Proposed | not covered | yes, **without the promised URL_HASH** | builds on 3 compilers | Approve, amended | Add the URL_HASH (needs the hash from a fetch) |
| P1-04 offline test shim | Proposed | not covered | yes (`VTVL_USE_TEST_SHIM`, OFF by default) | used in my Linux builds | Approve | Note: my Linux runs use the shim, Windows and CI use real GoogleTest |
| P2-01 own TOML subset reader | Proposed | not covered | yes | `TomlSubset.*`, `test_toml_crosscheck.py` | Approve | — |
| P2-02 gravity radius 6 356 766 m | Proposed | not covered | yes | V-01, V-02 | Approve | — |
| P2-03 Phase 2 engine | Proposed | not covered | superseded by Phase 3 engine (P3-03) | — | Superseded | — |
| P2-04 ideal sensor only with truth_access | Proposed | not covered | yes; refined by P5-04 | `Phase2.RefusesToRunWithoutTruthAccessFlag` | Approve (with P5-04) | — |
| P2-05 executive order per tick | Proposed | not covered | yes | V-13, SIL bit-for-bit | Approve | — |
| P2-06 event location | Proposed | not covered | yes | `Phase2.MassAfterTimedBurn…`, V-01 | Approve | — |
| P2-07 rigid pad | Proposed | not covered | superseded in contact runs by P7-01/P7-05 | `Phase2.VehicleStaysOnPad…` | Approve as amended by P7-05 | — |
| P2-08 3-DoF thrust direction | Proposed | not covered | superseded by P4-04 (recorded) | — | Superseded | — |
| P2-09 CI | Proposed | not covered | yes; green on `dfe806f` | CI history | Approve | First run of the 22 unpushed commits (task 5) |
| P3-01 to P3-07 atmosphere, engine, drag placeholder, kinks, ideal engine | Proposed | not covered | yes | V-07, V-08, V-10, `Phase3*` tests | Approve (P3-05 Cd stays a labelled placeholder) | — |
| P4-01 to P4-07 6-DoF, CoM, dJ/dt, gimbal command, ideal gimbal, aero placeholders, jet damping | Proposed | not covered | yes (P4-05 superseded by Phase 6 actuators) | V-04, V-09, `VerificationJetDamping`, `Phase4*` | Approve; P4-05 superseded | — |
| **P4-08 NASA check cases (R-01)** | Proposed | not covered | **not done** | none | **Stays open** | Decide: do R-01 (needs the NASA data and a WGS 84 mode), or record a deviation |
| P5-01 to P5-06 random numbers, IMU, sensor values, truth rule, V-15, phase split | Proposed | not covered | yes | `Random.*`, `Sensor*`, V-15 Allan test | Approve (P5-03 values stay labelled assumptions) | — |
| P5-08, P5-09, P5-11 filter states, delayed measurements, NAV-02 criterion | Proposed | not covered | yes | `Nav*`, navigation campaign | Approve | — |
| P5-10 scale factor not estimated | Proposed | not covered | superseded by P6-06 (approved) | — | Superseded | — |
| P5-12 FMA contraction off | Proposed | not covered | yes | the CI fix; NUM-05 | Approve | — |
| P6-01 to P6-05 rejected command, rate check, actuator states, RCS values, RCS test firing | Proposed | not covered | yes | V-16, `Phase6Rcs.*`, V-10 gimbal | Approve (P6-04 values labelled assumptions) | — |

## 4. Decision briefing: E6, E7, E8, H8

### E6: one flight-software program per vehicle

- **Exact proposal:** each vehicle (booster, spacecraft) has its own flight-software program behind
  the Phase 9 interface; they never share software state. Alternative: one program, two instances.
- **Rationale:** isolation is the property Phase 9 verified for the hop (separate process, SIL
  equality, V-14); two vehicles in one program could leak state.
- **What exists:** the hop's flight software (`vtvl_fsw`) as its own process, SIL equal to
  in-process bit for bit. **No flight software exists for the booster or the spacecraft**: the
  Phase 18 to 21 guidance runs inside `vtvl_orbit` on true states (section 1.4, issue 1).
- **Benefits:** the proven SIL pattern extends; per-vehicle V-14; no hidden coupling.
- **Risks and limitations:** two processes to schedule (F9 lock-step); more message types.
- **Dependencies:** MV-01/02, F9, TLM-10; nothing in December needs it.
- **Recommended:** approve, with a recorded note that the expansion guidance so far is truth-fed
  analysis code and not yet flight software.
- **Open question:** should moving the ascent/recovery guidance into flight software be a 2027
  phase item?

### E7: documents in `docs/expansion/`, copies in the claude.ai project

- **Exact proposal:** the expansion documents live in `docs/expansion/` as Markdown, versioned with
  the code; copies in the claude.ai project.
- **What exists:** exactly that: Parts 1 to 3 in the repository and in the project; the closure
  report also in the project under `reports/`. Note: E8 speaks of "13 documents"; they are the 13
  deliverables inside the three Part files, not 13 files.
- **Benefits:** one source of truth with the code; reviewable diffs.
- **Risks:** the project copies can drift from the repository (they are copies, updated by hand).
- **Recommended:** approve, adding: "the repository is authoritative; project copies are refreshed
  when a document changes".

### E8: the December 31 scope

- **Exact proposal (as written 2026-11-23):** by 31 December: all expansion documents reviewed;
  the orbital module (frames, two-body and J2, adaptive integrator, elements, verified); the Python
  sizing tool with the P3/P4 propellant analysis; a reproducible demonstration "hop + orbit
  propagation, with documentation". Not before 2027: two-vehicle 6-DoF, recovery and capture,
  Earth-Moon transfer, lunar operations, orbital visualisation.

| Deliverable | State today |
| --- | --- |
| Expansion documents | Drafted (Parts 1 to 3); **not reviewed**; **out of date** (written before Phases 12 to 21) |
| Orbital module | **Exists and verified** (Phase 12a to 12c; later 13 to 16 added free return, ephemeris, entry) |
| Sizing tool | **Exists** (Phase 17, with its tests) |
| Reproducible demonstration | **Not built** |

- **The written scope is behind the work:** it puts recovery and Earth-Moon transfer in 2027, but
  the recovery investigation (closed, infeasible), the free-return design (Phase 13) and entry
  (Phases 15, 16) were done in November as analysis. Approving E8 as written would leave them out
  of the December record; the directive's Phase 22 asks for four components, two more than E8.
- **Options:** (a) approve as written (demonstration = hop + orbit propagation); (b) approve amended:
  the demonstration has four components (hop, ascent to orbit, orbit propagation, the recovery
  finding), and the documents are updated for Phases 12 to 21 before review; (c) revise further.
- **Recommended: (b).** It matches the directive and what exists, and adds no new capability.
- **Risks:** 34 days; the document update and review (#15, #16) is the largest item; the
  demonstration must stay a packaging of verified results.

### H8: Part 3 sections 4 to 6 as the expansion's requirements and V&V plan

- **Exact proposal:** the requirement families (ENV-10 to FSW-10), the traceability matrix and the
  V&V plan in Part 3 sections 4 to 6 join the existing requirement set.
- **Review findings (gaps to fix before or with approval):**
  1. **The verification levels conflict.** Part 3 defines L1 unit, L2 model verification, L3
     integration, L4 campaigns, L5 validation; Phases 18 to 21 used L1 unit, L2 integration, L3
     independent implementation, L4 analytical, L5 convergence, L6 platform. One scheme is needed.
  2. **The phase numbers in the matrix are the planned ones, not the actual ones** (e.g. BST-01
     "Phase 16" was done in Phase 19; GRAV "19" was done in 12c and 14).
  3. **No requirements for the ascent or the sizing** (the Phase 18 gates AV-1 to AV-3 and the
     Phase 17 sizing have no requirement IDs to trace to).
  4. **Most requirements have no numerical acceptance criterion** (e.g. ORB-01 "report its error
     control", BST-02 "abort to a safe zone"): the values were set later, in phase specs, and should
     be traced.
  5. **Status per requirement is missing.** Today: ENV-10, ORB-01 to ORB-03, ENT-01, ENT-02 met as
     analysis; ENV-12 not met (section 1.4); BST-01 not met (infeasible); BST-02 partly (the abort
     logic exists; no abort was safe); MV-01/02, SEP-01 (partly: impulse only), TWR-01, SC-02/03,
     REC-01, MIS-02, TLM-10 not implemented; FSW-10 not met for the expansion vehicles.
  6. **The matrix names test IDs but not test files**; traceability to `tests/` and `python/tests/`
     is missing.
- **Recommended:** approve H8 amended: adopt sections 4 to 6 with (1) one level scheme, (2) actual
  phases, (3) ascent and sizing requirements added, (4) acceptance criteria traced to the phase
  specs, (5) a status column, (6) test-file traceability. The amendment itself is part of task #15.

## 5. Task report

| Task | Owner | Status | Evidence | Remaining action |
| --- | --- | --- | --- | --- |
| Repository audit | Claude | Done | Section 1 (Git state not inspectable) | Owner's git output |
| 12 Hardening vs H-T4 | Claude | Done | Section 2 | Owner decides H-T1, H-T3 |
| 13 Phase 1–8 audit | Claude | Done | Section 3 | Owner decides the statuses; P4-08 and P1-03 actions |
| E6/E7/E8/H8 briefing | Claude | Done | Section 4 | Owner decides |
| 15 Expansion docs | Claude | Blocked | — | E8 |
| 17 Phase 22 spec | Claude | Blocked | — | E8 |

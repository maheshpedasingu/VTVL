# Phase 22 final validation (tracker #21)

Status: **Phase 22 accepted by the owner on 2026-11-28** (DECISIONS 2026-11-28), with the Linux staged
full-studies run of section 3 as the accepted form of that checklist item. Specification:
`docs/specs/P22_DEMONSTRATION.md` (approved 2026-11-27); demonstration: `docs/DEMONSTRATION.md`.

**Result: every acceptance check run on both platforms passed. No test failed, no tolerance was
changed to pass, and the recorded recovery finding was reproduced everywhere:
INFEASIBLE FOR THE CURRENT VEHICLE CONFIGURATION AND ENTRY-BURN-ONLY GUIDANCE.**
One deviation in how a check was run (Linux full studies in stages) is stated in section 3.

## 1. What was run

| Check | Windows (MSVC, Release, `build/windows-msvc`) | Linux (GCC 13 and Clang 18, Release) |
| --- | --- | --- |
| Clean rebuild | `--clean-first`, built | `--clean-first` on both compilers, no errors or warnings |
| ctest (fast, full, V14) | **288 of 288 passed** (145 s; fast 281, full 7) | **3 of 3 passed** on each compiler (fast, full and V14 as aggregate entries) |
| `pytest --full` | **322 passed**, 0 skipped (33 min 44 s) | **320 passed**, 2 skipped (the two viewer tests need the vendored Three.js files, absent from this mirror) |
| Demonstration, nominal, with `--archive` | **PASS, exit 0** (D1 to D4) | **PASS, exit 0** on GCC and on Clang |
| Demonstration `--full-studies` | **PASS, exit 0**: `python -m vtvl.demo ... --archive ... --full-studies`, one command, D4S PASS (9,858 s) | **PASS**: all seven study checks, run in five stages (section 3), 14,777 s |
| Working tree | clean after the run (`git status`); 32 commits not pushed | not a Git checkout (mirror) |

Commits validated (Windows): step 1 `7deb76c`, step 2 `27befd2`, step 3 and the demonstration
document committed before the run (tree clean at the end).

## 2. Results

**D1 to D4 (nominal):** see `docs/DEMONSTRATION.md` section 4. All PASS on the three builds.
Recovery numbers: Windows within 1.9e-9 relative of Linux; Clang bit-identical to GCC (P22-04
measurement, DECISIONS 2026-11-27).

**D4S, the closure report's campaigns, both platforms:**

| Study | Checks | Windows | Linux | Windows vs Linux | Linux vs archive |
| --- | --- | --- | --- | --- | --- |
| P20 sensitivity, natural site (8) | all abort, none at the gate | PASS | PASS | same outcomes | same outcomes |
| Dispersions, natural site (100, seed 20261126) | 0 gate, 100 aborted in the zone, 100 over the q limit; peak q 354 to 554 kPa | PASS | PASS | peak q within 1.9e-12 | within 7e-10 (archive from commit 6812789) |
| Dispersions, burned site (100) | same counts; peak q 237 to 369 kPa | PASS | PASS | within 4.9e-13 | bit-identical |
| Trade grid, natural site (96 + 5) | no feasible point | PASS | PASS | (Windows tables as printed: all "none on the grid", T2 all infeasible) | every result identical |
| Trade grid, burned site (96 + 5) | no feasible point | PASS | PASS | as above | every result identical |

Peak q (Pa), min / median / max: natural, Windows 353,951.6104 / 416,844.5874 / 553,784.4951,
Linux 353,951.6104 / 416,844.5874 / 553,784.4951; burned, Windows 236,691.2909 / 277,110.8131 /
368,758.4912, Linux identical to those digits.

## 3. Deviation in how a check was run (stated, not hidden)

The checklist item "`--full-studies` run once on each platform" was met on Windows as the single
command. On Linux the full mode takes about four hours on the 2-core machine, longer than a
background job can be kept alive in this environment, so it was run as **five stages** with the
same scripts (`recovery_dispersions`, `recovery_trade` with `--site`, `recovery_sweeps`) and the
same check function (`demo.studies_checks`) that `--full-studies` calls, from a live ascent of the
rebuilt programs. The session was interrupted once while waiting; the four stages already finished
were on disk and the fifth was run afterwards. The evidence is equivalent, but it is not the single
command on Linux. Owner's decision requested (section 5).

## 4. Still open after Phase 22 (none blocks its acceptance)

| Item | State |
| --- | --- |
| Push to GitHub (#4); first CI run of the unpushed commits (#5); stale CI text (#32) | Owner's decision |
| Phase 1 to 8 statuses, H-T1, H-T3 (#28); P4-08 NASA check cases (#29); P1-03 URL_HASH (#30) | Owner's decision |
| Truth-fed guidance in flight software (#31); P20-I6 | Owner's decision; 2027 items |
| E4-A1-G2, G3 (recovery event-location test, convergence study) | Deferred to Phase 25 |
| Phase 10b/10c viewer choices (#10); Phases 12a to 16 implementation choices (#11); P19-01 to P19-10 (#14) | Owner's decision |

## 5. Acceptance (owner)

**Accepted** by Mahesh Pedasingu on 2026-11-28: the demonstration specification is met on both
platforms; the Linux staged full-studies run of section 3 is the accepted form of that one
checklist item.

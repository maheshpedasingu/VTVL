# Testing: fast runs and full validation (decision T-01)

There are two workflows. They run the **same tests**: nothing is deleted, weakened or skipped to
make the fast run fast. The full-validation tests are **left out of the fast run by name** and
reported as left out.

| Workflow | When | Passing it means |
| --- | --- | --- |
| **Fast** | while working, after each change | the unit, integration and regression tests and the quick C++/Python cross-checks pass |
| **Full validation** | before pushing, at the end of a phase, and always in CI | everything passes, including the campaigns, sweeps and convergence studies |

**A passing fast run is not full validation.** A phase is not verified until its full run (or
CI) has passed.

## Commands (Windows, from E:\VTVL)

```powershell
# Build. After unzipping a delivery, ALWAYS rebuild cleanly: the unzipped files can carry
# timestamps older than your last build, and then CMake rebuilds nothing. The tests now catch
# that by content (H-T4: each program's .sources manifest), and fail naming the changed files,
# but the clean rebuild is what fixes it. While editing yourself, the quick build is fine.
cmake --build --preset windows-msvc-release --clean-first    # after unzipping
cmake --build --preset windows-msvc-release                  # after your own edits

# Fast
ctest --preset windows-msvc-fast                      # C++: everything not labelled "full", 4 at a time
cd python; python -m pytest; cd ..                    # Python: everything not marked full

# Full validation
ctest --preset windows-msvc-release                   # C++: every test, both labels
cd python; python -m pytest --full; cd ..             # Python: every test

# Only the full-validation part (after a fast run has passed)
ctest --preset windows-msvc-full
cd python; python -m pytest --full -m full; cd ..

# Only the C++/Python cross-checks (tests that run a built C++ program)
cd python; python -m pytest --full -m crosscheck; cd ..     # all of them
cd python; python -m pytest -m crosscheck; cd ..            # the quick ones
```

`python -m pytest --full -n auto` (after `pip install pytest-xdist`, which is optional) runs the
Python tests on all cores.

**Older names.** `--runslow` and `VTVL_RUN_SLOW=1` still mean `--full`, and so does `VTVL_FULL=1`.

## How the split works

### C++

- **Naming:** a test whose name starts with `Full_` is full validation. CMake registers it with
  the ctest label `full`, and every other test with `fast`, using two `gtest_discover_tests`
  calls with `TEST_FILTER`.
- **Fast run:** the `*-fast` presets exclude the label `full`. ctest prints a "Label Time
  Summary" with each label's count and time.
- **Offline test stand-in:** with `VTVL_USE_TEST_SHIM`, the two groups are two ctest entries,
  `vtvl_unit_tests_fast` and `vtvl_unit_tests_full`. The stand-in now understands
  `--gtest_filter` and prints each test's time.

### Python

- **Full validation:** tests marked `@pytest.mark.full` are full validation. A fast run
  *deselects* them; it never skips them. pytest prints "N deselected", and the closing
  "VTVL test summary" names the count and the command to run them.
- **Cross-checks:** tests that run a C++ program are marked `crosscheck` automatically. These are
  the tests that request `sim_exe` or `fsw_exe`, or whose fixtures call `require_exe`. A missing
  or stale program still FAILS them (see the README).
- **Summary:** the closing summary reports passed, failed and skipped counts and the time
  separately for three groups:
  - the fast unit, integration and regression tests;
  - the quick cross-checks;
  - the full-validation tests.
- **Guard test:** `tests/test_harness.py::test_fast_run_deselects_only_full_tests_and_loses_none`
  checks that fast plus deselected equals the full run's count, and that only `full` tests are
  deselected.

## What is full validation (and why)

These tests are full validation because each is a statistical campaign, a parameter sweep or a
convergence study: it repeats flights to measure a spread, rather than checking one behaviour.
Each still runs in every full run and in CI.

**C++ (label `full`):**

| Test | Why | Time (Linux) |
| --- | --- | --- |
| `Phase16Guidance.Full_EntV2_DispersedCampaignStaysWithinLimitsAndLands` | 30-entry dispersed campaign (ENT-V2) | 11.6 s |
| `Phase13FreeReturn.Full_TrfV1_DifferentTargetsAndDatesAreComputedNotStored` | sweep over dates and targets | 5.7 s |
| `Phase18Ascent.Full_MoreSpacecraftThrustSolvesAndLeavesMore` | thrust sensitivity, two solved ascents | 5.3 s |
| `Phase18Ascent.Full_PitchOverTriggerAndStagingCoastSensitivity` | 6 solved ascents (P18-02) | 14 s |
| `Phase18Ascent.Full_MinimumThrottleSweep` | 6 solved ascents (P18-04) | 11 s |
| `Phase18cConvergence.Full_ResultsDoNotDependOnTheNumericalSettings` | L5 convergence: 9 solved ascents (P18-06) | 2 s |

**Python (marker `full`):**
- The campaigns already marked `slow` before T-01, now marked `full`:
  - faults: 162, 30 and 5 flights;
  - guidance, landing, wind and navigation: 20 to 100 flights;
  - SIL: 32 flights;
  - the 10-hour IMU Allan record;
  - the PDG searches;
  - the Python ascent's own kick search.
- `test_sim_validation`: the hop, gimbal-pulse and tumble scenarios row by row (free fall stays
  fast).
- `test_sim_validation::test_error_shrinks_with_tick`: a convergence study.
- `test_ascent::test_drag_placeholder_sensitivity`: a sweep.
- `test_ascent::test_pitchover_and_coast_sensitivity_in_both_codes`: 4 re-solved ascents, each
  confirmed by the Python.
- `test_orbit::test_entry_campaign_command`: the ENT-V2 campaign through the CLI.
- `test_recovery::test_full_*` (Phase 19): the mission-scale return from the ascent's separation
  state and its replay, the boostback prediction cross-check, the descent and zone sweeps (about
  1 minute).
- `test_downrange::test_full_*` (Phase 20): the mission-scale downrange flight and a 3-case
  dispersion smoke run (about 3 minutes). The 100-case study is a separate command
  (`python -m vtvl.recovery_dispersions --out DIR --exe PATH`, about 75 minutes on 2 cores);
  its output is generated, do not commit it.

**Every requirement keeps a fast check.**
- C++: the nominal guided entry, the corridor, the free-return design and the solved ascent stay
  fast.
- Python: free-fall row-by-row validation and every C++/Python cross-check of one flight stay
  fast.

## Measured times (this development machine, Linux; Windows laptop about 1.7 times longer)

| Run | Before T-01 | After T-01 and Phase 18b |
| --- | --- | --- |
| Python fast | 120 s (164 tests) | 71 s (157 passed, 2 skipped, 53 deselected) |
| Python full | 416 s (200 tests) | 418 s (all 212: 210 passed, 2 skipped) |
| C++ fast | 75 s (all 251) | 52 s (253 tests; on Windows split over 4 jobs) |
| C++ full | 75 s | all 258 tests: fast 52 s + full-label 48 s |

The 2 Python skips on this machine are the viewer tests that need Three.js vendored; on a
machine with it they pass.

# VTVL decision record

Each entry records what was decided, when, by whom, and why. A decision changes only by a new
entry that supersedes it; old entries are never edited away.

Status words follow the project scale: Proposed, Approved, Superseded.

## 2026-11-21 - Phase 0 baseline decisions D1-D8

**Approved by:** Mahesh Pedasingu ("start the project", 2026-11-21), accepting the recommended
option for each decision in the Phase 0 Engineering Baseline V1.0.
**Recorded by:** Claude (AI assistant). If any of these was not what you meant to approve,
supersede it with a new entry before Phase 2 starts.

| ID | Decision | Approved option | Reason (short) |
| --- | --- | --- | --- |
| D1 | Mission class | (c) Hop vehicle VTVL-H1 as V1; booster/two-stage later | All core VTVL problems appear in a hop without hypersonics. Confirmed by the expansion addendum (2026-11-21). |
| D2 | Earth model | (b) Flat, non-rotating local frame with inverse-square gravity for V1; frames written so a rotating ellipsoid can be added | Error over a 3 km hop is small and will be bounded by calculation. Expansion uses a round Earth (ENV-02a). |
| D3 | Roll control | (a) Cold-gas RCS thrusters | One gimballed engine cannot produce a roll moment. |
| D4 | C++ to visualiser | (a) Replay files first; live stream in Phase 10 | Deterministic, testable, and the viewer cannot compute motion. |
| D5 | Windows toolchain | (a) MSVC (Visual Studio 2022 Build Tools) + CMake locally; GCC and Clang in Linux CI | Three compilers catch more portability bugs than one. |
| D6 | Configuration format | (a) TOML for human-edited files; JSON for machine-written metadata | Comments allowed, typed values. |
| D7 | Documentation set | (b) 12 merged living documents | Fewer documents to keep consistent with the code. |
| D8 | First guidance algorithm | (a) Classical landing-burn law with feedback; convex guidance in Phase 8 | A baseline must exist before an advanced method. |

## 2026-11-21 - Phase 1 implementation decisions (Proposed, need review)

| ID | Decision | Choice made | Alternatives | Why |
| --- | --- | --- | --- | --- |
| P1-01 | Linear algebra for core math | Hand-written `Vec3`, `Mat3`, `Quaternion` (header-only, no dependency) | Eigen now | These types are small, and writing them is part of learning the mathematics. Eigen is still planned for the 15x15 EKF matrices in Phase 5. |
| P1-02 | Frame safety | Naming convention (`q_LB`, `v_B`) checked by review and tests | Compile-time frame tags (`Vec3<Frame::L>`) | Tags catch frame bugs at compile time but make every equation heavier to write while learning. Revisit at Phase 4, when frames multiply. |
| P1-03 | GoogleTest version | v1.17.0, fetched by CMake | System package; older pinned release | Latest tagged release when Phase 1 started. Add a `URL_HASH` after the first successful download. |
| P1-04 | Offline test shim | `tests/support/mini_gtest` used only when `VTVL_USE_TEST_SHIM=ON` | None offline | The workspace that wrote Phase 1 had no network. Real builds use GoogleTest; the shim must never be the only test run. |
| P1-05 | LICENSE file | **Not created** | MIT, Apache-2.0, GPL-3.0, all rights reserved | The license is the owner's decision, not an engineering default. Choose one before the repository is made public. |

## 2026-11-21 - D5 amended

Local toolchain is Visual Studio Build Tools 2026 (MSVC 19.51), CMake 4.4.4; CMakePresets.json uses the 'Visual Studio 18 2026' generator. All 28 unit tests passed under GoogleTest v1.17.0 on this machine, 2026-11-21. Supersedes the 'Visual Studio 2022' wording in D5.

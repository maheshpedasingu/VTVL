import hashlib
import os
import shutil
import sys
from pathlib import Path

import pytest

# Make `import vtvl` work when pytest is run from the python/ directory.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

ROOT = Path(__file__).resolve().parents[2]


# Two workflows (docs/TESTING.md; decision T-01):
#   python -m pytest              FAST: unit, essential integration and regression tests, and the
#                                 C++/Python cross-checks that are quick. NOT full validation.
#   python -m pytest --full       FULL VALIDATION: everything, including the tests marked `full`
#                                 (statistical campaigns, sensitivity sweeps, convergence
#                                 studies). CI always runs this.
#   python -m pytest --full -m crosscheck   only the tests that run a C++ program.
# In a fast run the `full` tests are DESELECTED, not skipped: pytest reports them as
# "deselected", and the summary at the end names the count and the command that runs them.
# `--runslow` and VTVL_RUN_SLOW=1 (the names before T-01) still mean --full; so does VTVL_FULL=1.
def pytest_addoption(parser):
    parser.addoption("--full", action="store_true", default=False,
                     help="full validation: also run the tests marked full (campaigns, sweeps)")
    parser.addoption("--runslow", action="store_true", default=False, help="same as --full (older name)")


def full_run(config) -> bool:
    return bool(config.getoption("--full") or config.getoption("--runslow")
                or os.environ.get("VTVL_FULL") == "1" or os.environ.get("VTVL_RUN_SLOW") == "1")


def pytest_configure(config):
    config.addinivalue_line("markers", "full: full-validation campaign, sweep or convergence study "
                                       "(deselected unless --full)")
    config.addinivalue_line("markers", "crosscheck: runs a C++ program (set automatically)")
    config._vtvl = {"deselected": [], "reports": {}}


_EXE_WORDS = ("require_exe(", "sim_exe", "fsw_exe")


def _uses_cpp(item) -> bool:
    """True if the test, or any fixture it requests (directly or through other fixtures), needs a
    built C++ program: it requests sim_exe / fsw_exe, or its source or a fixture's calls require_exe."""
    import inspect
    if any(w in getattr(item, "fixturenames", ()) for w in _EXE_WORDS[1:]):
        return True
    funcs = [getattr(item, "function", None)]
    info = getattr(item, "_fixtureinfo", None)
    if info is not None:
        for defs in info.name2fixturedefs.values():
            funcs += [d.func for d in defs]
    for f in funcs:
        try:
            if f is not None and "require_exe(" in inspect.getsource(f):
                return True
        except (OSError, TypeError):
            continue
    return False


def pytest_collection_modifyitems(config, items):
    for item in items:
        if _uses_cpp(item):
            item.add_marker(pytest.mark.crosscheck)
    if full_run(config):
        return
    keep, drop = [], []
    for item in items:
        (drop if "full" in item.keywords else keep).append(item)
    if drop:
        config.hook.pytest_deselected(items=drop)
        items[:] = keep
        config._vtvl["deselected"] = drop


def pytest_runtest_logreport(report):
    # Count each test once: its call outcome, or its setup outcome if setup failed or skipped.
    st = getattr(pytest_runtest_logreport, "_state", None)
    if st is None:
        return
    rec = st.setdefault(report.nodeid, {"outcome": "passed", "duration": 0.0, "keywords": report.keywords})
    rec["duration"] += report.duration
    if report.failed:
        rec["outcome"] = "failed"
    elif report.skipped and rec["outcome"] != "failed":
        rec["outcome"] = "skipped"


def pytest_sessionstart(session):
    pytest_runtest_logreport._state = session.config._vtvl["reports"]


def pytest_terminal_summary(terminalreporter, exitstatus, config):
    reports = config._vtvl["reports"]
    if not reports:
        return
    groups = {"fast (unit, integration, regression)": lambda k: "full" not in k and "crosscheck" not in k,
              "C++/Python cross-checks (fast)": lambda k: "crosscheck" in k and "full" not in k,
              "full-validation campaigns and sweeps": lambda k: "full" in k}
    tr = terminalreporter
    tr.section("VTVL test summary", sep="=")
    tr.write_line(f"{'group':40} {'passed':>7} {'failed':>7} {'skipped':>8} {'time':>9}")
    for name, pick in groups.items():
        rows = [r for r in reports.values() if pick(r["keywords"])]
        n = {o: sum(1 for r in rows if r["outcome"] == o) for o in ("passed", "failed", "skipped")}
        t = sum(r["duration"] for r in rows)
        tr.write_line(f"{name:40} {n['passed']:>7} {n['failed']:>7} {n['skipped']:>8} {t:>8.1f}s")
    dropped = config._vtvl["deselected"]
    if full_run(config):
        tr.write_line("Mode: FULL VALIDATION (all tests selected).")
    else:
        tr.write_line(f"Mode: FAST. {len(dropped)} full-validation tests were not run (deselected). "
                      "This is NOT full validation: run `python -m pytest --full`.")


# Where CMake puts executables for each preset (Visual Studio uses Release/).
_BUILD_DIRS = [
    ROOT / "build/windows-msvc/Release",
    ROOT / "build/linux-gcc",
    ROOT / "build/linux-clang",
]


def find_exe(name: str, env_var: str) -> Path | None:
    """Locate a built VTVL program: environment variable first, then preset folders."""
    if os.environ.get(env_var):
        p = Path(os.environ[env_var])
        return p if p.is_file() else None
    for d in _BUILD_DIRS:
        for candidate in (d / f"{name}.exe", d / name):
            if candidate.is_file():
                return candidate
    return None


# The source folders (under src/) and the main file each program is built from, for the
# staleness check below.
def manifest_path(exe: Path) -> Path:
    """The source manifest CMake writes next to a program after each link (decision H-T4)."""
    return exe.with_name(exe.name + ".sources")


def stale_sources(exe: Path) -> list[str] | None:
    """The project files whose content differs from what `exe` was built from, by its manifest
    (SHA-256 per file): [] when current, None when there is no manifest."""
    manifest = manifest_path(exe)
    if not manifest.is_file():
        return None
    changed = []
    for line in manifest.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        digest, rel = line.split("  ", 1)
        path = ROOT / rel
        if not path.is_file():
            changed.append(f"{rel} (deleted)")
        elif hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            changed.append(rel)
    return changed


def check_fresh(name: str, exe: Path) -> None:
    """Fail if `exe` was not built from the current sources (decision H-T4, which replaces the
    timestamp comparison of H-T2). The manifest written at link time lists the SHA-256 of every
    project source and header the program includes; any that differs now means the program is
    stale, whatever the file timestamps say (unzipped files can carry older times; a file the
    program does not use is not in its manifest). VTVL_ALLOW_STALE_PROGRAMS=1 turns this off."""
    if os.environ.get("VTVL_ALLOW_STALE_PROGRAMS") == "1":
        return
    changed = stale_sources(exe)
    if changed is None:
        pytest.fail(f"{exe.name} has no source manifest ({manifest_path(exe).name}): it was built before "
                    f"decision H-T4, or not by this project's CMake. Rebuild with CMake (--clean-first). To run "
                    f"against it anyway, set VTVL_ALLOW_STALE_PROGRAMS=1.", pytrace=False)
    if changed:
        listed = ", ".join(changed[:5]) + (f" and {len(changed) - 5} more" if len(changed) > 5 else "")
        pytest.fail(f"{exe.name} was not built from the current sources: {listed} changed since it was linked. "
                    f"Rebuild with CMake (did the build fail?). To run against the old program on purpose, set "
                    f"VTVL_ALLOW_STALE_PROGRAMS=1.", pytrace=False)


def require_exe(name: str, env_var: str) -> Path:
    """A built VTVL program, or a test FAILURE naming what is missing.

    A missing program used to skip the tests that need it, which hid a broken build (Phase 13:
    vtvl_orbit failed to compile on MSVC and 13 cross-checks were quietly skipped). Now it fails.
    To skip deliberately (for example, Python-only work on a machine without a C++ build), set
    VTVL_ALLOW_MISSING_PROGRAMS=1: the run then says how many tests it skipped and why."""
    exe = find_exe(name, env_var)
    if exe is not None:
        check_fresh(name, exe)
        return exe
    message = (f"{name} not found: build with CMake (it is looked for in " +
               ", ".join(str(d.relative_to(ROOT)) for d in _BUILD_DIRS) +
               f") or set {env_var} to its path")
    if os.environ.get("VTVL_ALLOW_MISSING_PROGRAMS") == "1":
        pytest.skip(message + " [skipped: VTVL_ALLOW_MISSING_PROGRAMS=1]")
    pytest.fail(message + ". To skip on purpose, set VTVL_ALLOW_MISSING_PROGRAMS=1.", pytrace=False)


@pytest.fixture(scope="session")
def sim_exe() -> Path:
    return require_exe("vtvl_sim", "VTVL_SIM_EXE")


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return ROOT


@pytest.fixture(scope="session")
def fsw_exe(sim_exe) -> Path:
    """The flight-software program (Phase 9b), built next to vtvl_sim."""
    exe = sim_exe.with_name("vtvl_fsw" + sim_exe.suffix)
    if not exe.is_file():
        if os.environ.get("VTVL_ALLOW_MISSING_PROGRAMS") == "1":
            pytest.skip("vtvl_fsw not built next to vtvl_sim [skipped: VTVL_ALLOW_MISSING_PROGRAMS=1]")
        pytest.fail(f"vtvl_fsw not found next to {sim_exe}: build with CMake", pytrace=False)
    check_fresh("vtvl_fsw", exe)
    return exe


@pytest.fixture()
def fake_viewer(repo_root, tmp_path):
    """The repository's viewer files with stand-in vendor files and matching hashes, so the
    server can be tested where Three.js has not been downloaded."""
    d = tmp_path / "viewer"
    (d / "vendor").mkdir(parents=True)
    for f in ("index.html", "viewer.js", "viewer.css", "replay_math.js"):
        shutil.copy(repo_root / "viewer" / f, d / f)
    lines = []
    for name in ("OrbitControls.js", "three.core.js", "three.module.min.js", "THREE_LICENSE.txt"):
        data = f"// stand-in for {name}\n".encode()
        (d / "vendor" / name).write_bytes(data)
        lines.append(f"{hashlib.sha256(data).hexdigest()}  {name}")
    (d / "vendor" / "SHA256SUMS").write_text("# test\n" + "\n".join(lines) + "\n")
    return d



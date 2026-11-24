import hashlib
import os
import shutil
import sys
from pathlib import Path

import pytest

# Make `import vtvl` work when pytest is run from the python/ directory.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

ROOT = Path(__file__).resolve().parents[2]


# Long statistical campaigns are marked `slow`. A plain `python -m pytest` skips them
# (quick local runs); `--runslow` (as in CI) or VTVL_RUN_SLOW=1 runs everything.
def pytest_addoption(parser):
    parser.addoption("--runslow", action="store_true", default=False, help="also run tests marked slow")


def pytest_configure(config):
    config.addinivalue_line("markers", "slow: long statistical campaign (skipped unless --runslow)")


def pytest_collection_modifyitems(config, items):
    if config.getoption("--runslow") or os.environ.get("VTVL_RUN_SLOW") == "1":
        return
    skip = pytest.mark.skip(reason="slow campaign: run with --runslow (CI always does)")
    for item in items:
        if "slow" in item.keywords:
            item.add_marker(skip)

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
_SOURCES = {
    "vtvl_orbit": (["core", "orbit", "world"], "apps/vtvl_orbit.cpp"),
    "vtvl_core_crosscheck": (["core"], "apps/core_crosscheck.cpp"),
    "vtvl_sim": (["core", "fsw", "sim", "sensors", "world", "interfaces"], "apps/vtvl_sim.cpp"),
    "vtvl_fsw": (["core", "fsw", "sim", "sensors", "world", "interfaces"], "apps/vtvl_fsw.cpp"),
}


def newest_source(name: str) -> tuple[Path, float] | None:
    """The most recently modified source file `name` is built from, or None if unknown."""
    if name not in _SOURCES:
        return None
    folders, main = _SOURCES[name]
    files = [ROOT / "src" / main]
    for f in folders:
        files += [q for q in (ROOT / "src" / f).rglob("*") if q.suffix in (".cpp", ".hpp", ".h")]
    files = [q for q in files if q.is_file()]
    newest = max(files, key=lambda q: q.stat().st_mtime)
    return newest, newest.stat().st_mtime


def check_fresh(name: str, exe: Path) -> None:
    """Fail if a source of `name` is newer than the program: a build that failed without
    --clean-first leaves the old program in place, and the tests would check old code.
    VTVL_ALLOW_STALE_PROGRAMS=1 turns this off (for example after touching files by hand)."""
    if os.environ.get("VTVL_ALLOW_STALE_PROGRAMS") == "1":
        return
    found = newest_source(name)
    if found is None:
        return
    src, mtime = found
    if mtime > exe.stat().st_mtime + 2.0:  # 2 s for file systems with coarse time stamps
        pytest.fail(f"{exe.name} is older than {src.relative_to(ROOT)}: rebuild with CMake (did the build "
                    f"fail?). To run against the old program on purpose, set VTVL_ALLOW_STALE_PROGRAMS=1.",
                    pytrace=False)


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



import os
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


@pytest.fixture(scope="session")
def sim_exe() -> Path:
    exe = find_exe("vtvl_sim", "VTVL_SIM_EXE")
    if exe is None:
        pytest.skip("vtvl_sim not built; build with CMake or set VTVL_SIM_EXE")
    return exe


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return ROOT


@pytest.fixture(scope="session")
def fsw_exe(sim_exe) -> Path:
    """The flight-software program (Phase 9b), built next to vtvl_sim."""
    exe = sim_exe.with_name("vtvl_fsw" + sim_exe.suffix)
    if not exe.is_file():
        pytest.skip("vtvl_fsw not built next to vtvl_sim")
    return exe

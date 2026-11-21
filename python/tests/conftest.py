import os
import sys
from pathlib import Path

import pytest

# Make `import vtvl` work when pytest is run from the python/ directory.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

ROOT = Path(__file__).resolve().parents[2]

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

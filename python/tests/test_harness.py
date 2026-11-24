"""The test harness itself: a missing C++ program fails the tests that need it (hardening after
Phase 14), unless skipping is asked for explicitly."""
from __future__ import annotations

import pytest

import os

from conftest import ROOT, check_fresh, find_exe, newest_source, require_exe


def test_present_program_is_found():
    assert find_exe("vtvl_orbit", "VTVL_ORBIT_EXE") is not None or pytest.fail("no build to test against")


def test_missing_program_fails(monkeypatch, tmp_path):
    monkeypatch.setenv("VTVL_ORBIT_EXE", str(tmp_path / "no_such_program"))
    monkeypatch.delenv("VTVL_ALLOW_MISSING_PROGRAMS", raising=False)
    with pytest.raises(pytest.fail.Exception, match="vtvl_orbit not found"):
        require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")


def test_missing_program_skips_only_when_asked(monkeypatch, tmp_path):
    monkeypatch.setenv("VTVL_ORBIT_EXE", str(tmp_path / "no_such_program"))
    monkeypatch.setenv("VTVL_ALLOW_MISSING_PROGRAMS", "1")
    with pytest.raises(pytest.skip.Exception, match="VTVL_ALLOW_MISSING_PROGRAMS=1"):
        require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")


def test_stale_program_fails(monkeypatch, tmp_path):
    # A copy of the program dated before its newest source counts as stale.
    exe = find_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    old = tmp_path / exe.name
    old.write_bytes(exe.read_bytes())
    src, mtime = newest_source("vtvl_orbit")
    os.utime(old, (mtime - 3600, mtime - 3600))
    monkeypatch.delenv("VTVL_ALLOW_STALE_PROGRAMS", raising=False)
    with pytest.raises(pytest.fail.Exception, match="is older than"):
        check_fresh("vtvl_orbit", old)
    monkeypatch.setenv("VTVL_ALLOW_STALE_PROGRAMS", "1")
    check_fresh("vtvl_orbit", old)  # allowed on purpose: no failure


def test_fresh_build_passes_the_check():
    for name, env in [("vtvl_orbit", "VTVL_ORBIT_EXE"), ("vtvl_sim", "VTVL_SIM_EXE")]:
        exe = find_exe(name, env)
        assert exe is not None
        check_fresh(name, exe)
        assert (ROOT / "src").is_dir()


def _collected(*args):
    """(selected, deselected) counts from `pytest --collect-only` with these arguments."""
    import re
    import subprocess
    import sys
    r = subprocess.run([sys.executable, "-m", "pytest", "--collect-only", "-q", "-p", "no:cacheprovider", *args],
                       cwd=ROOT / "python", capture_output=True, text=True)
    m = re.search(r"(\d+)(?:/(\d+))? tests? collected(?: \((\d+) deselected\))?", r.stdout)
    assert m, r.stdout[-2000:]
    total = int(m.group(2) or m.group(1))
    return int(m.group(1)), int(m.group(3) or 0), total


def test_fast_run_deselects_only_full_tests_and_loses_none():
    """T-01: the fast run leaves out exactly the tests marked full, by deselection (reported),
    never by skipping; the full run selects every test; no test is in neither."""
    fast, dropped, total = _collected()
    full, none_dropped, total_full = _collected("--full")
    marked, _, _ = _collected("--full", "-m", "full")
    assert total == total_full == full
    assert none_dropped == 0
    assert dropped == marked > 0
    assert fast + dropped == total
    # The older option name still means --full (CI and habits).
    assert _collected("--runslow")[0] == total

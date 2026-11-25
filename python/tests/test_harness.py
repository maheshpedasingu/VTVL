"""The test harness itself: a missing C++ program fails the tests that need it (hardening after
Phase 14), unless skipping is asked for explicitly; a program not built from the current sources
fails them too, judged by content through its source manifest (decision H-T4)."""
from __future__ import annotations

import pytest

import os

import hashlib
import re
from pathlib import Path

from conftest import ROOT, check_fresh, find_exe, manifest_path, require_exe, stale_sources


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


_PROGRAMS = [("vtvl_orbit", "VTVL_ORBIT_EXE"), ("vtvl_sim", "VTVL_SIM_EXE"), ("vtvl_fsw", "VTVL_FSW_EXE"),
             ("vtvl_core_crosscheck", "VTVL_CROSSCHECK_EXE")]


def _copy_with_manifest(name, env, tmp_path):
    """A copy of a built program and its manifest, to tamper with."""
    exe = find_exe(name, env)
    assert exe is not None, f"{name} not built"
    copy = tmp_path / exe.name
    copy.write_bytes(exe.read_bytes())
    manifest_path(copy).write_text(manifest_path(exe).read_text(encoding="utf-8"), encoding="utf-8")
    return copy


def test_fresh_build_passes_the_check(monkeypatch):
    """H-T4: every program the tests run has a manifest, and it matches the current sources."""
    monkeypatch.delenv("VTVL_ALLOW_STALE_PROGRAMS", raising=False)
    for name, env in _PROGRAMS:
        exe = find_exe(name, env)
        assert exe is not None, name
        assert stale_sources(exe) == [], name
        check_fresh(name, exe)


def test_changed_source_fails_by_content_not_by_time(monkeypatch, tmp_path):
    """A manifest entry that no longer matches its file (a source changed after the link) fails,
    naming the file, even when the program looks newer than everything; timestamps play no part."""
    monkeypatch.delenv("VTVL_ALLOW_STALE_PROGRAMS", raising=False)
    copy = _copy_with_manifest("vtvl_orbit", "VTVL_ORBIT_EXE", tmp_path)
    lines = manifest_path(copy).read_text(encoding="utf-8").splitlines()
    target = next(i for i, x in enumerate(lines) if x.endswith("src/orbit/ascent.cpp"))
    lines[target] = "0" * 64 + "  src/orbit/ascent.cpp"
    manifest_path(copy).write_text("\n".join(lines) + "\n", encoding="utf-8")
    os.utime(copy, (4e9, 4e9))  # far in the future: newer than every source
    with pytest.raises(pytest.fail.Exception, match=r"src/orbit/ascent\.cpp changed"):
        check_fresh("vtvl_orbit", copy)
    monkeypatch.setenv("VTVL_ALLOW_STALE_PROGRAMS", "1")
    check_fresh("vtvl_orbit", copy)  # allowed on purpose: no failure


def test_old_timestamps_alone_do_not_fail(monkeypatch, tmp_path):
    """The case the timestamp check got wrong both ways: a program older than its sources (as
    after unzipping files with later times) but built from the same content passes."""
    monkeypatch.delenv("VTVL_ALLOW_STALE_PROGRAMS", raising=False)
    copy = _copy_with_manifest("vtvl_orbit", "VTVL_ORBIT_EXE", tmp_path)
    os.utime(copy, (1e8, 1e8))  # 1973: older than every source
    check_fresh("vtvl_orbit", copy)


def test_missing_manifest_or_deleted_source_fails(monkeypatch, tmp_path):
    monkeypatch.delenv("VTVL_ALLOW_STALE_PROGRAMS", raising=False)
    copy = _copy_with_manifest("vtvl_sim", "VTVL_SIM_EXE", tmp_path)
    text = manifest_path(copy).read_text(encoding="utf-8")
    manifest_path(copy).write_text(text + "0" * 64 + "  src/sim/no_such_file.hpp\n", encoding="utf-8")
    with pytest.raises(pytest.fail.Exception, match=r"no_such_file\.hpp \(deleted\)"):
        check_fresh("vtvl_sim", copy)
    manifest_path(copy).unlink()
    with pytest.raises(pytest.fail.Exception, match="has no source manifest"):
        check_fresh("vtvl_sim", copy)


_INCLUDE = re.compile(r'^[ \t]*#[ \t]*include[ \t]*"([^"]+)"', re.M)


def _closure(seeds):
    """An independent include scan (the same rules as tools/cmake/source_manifest.cmake, written
    again here): quoted includes, resolved next to the file, then under src/, then as a
    configure-time template src/<path>.in."""
    seen, queue = set(), [Path(s) for s in seeds]
    while queue:
        f = queue.pop().resolve()
        if f in seen:
            continue
        seen.add(f)
        for inc in _INCLUDE.findall(f.read_text(encoding="utf-8")):
            for cand in (f.parent / inc, ROOT / "src" / inc, ROOT / "src" / (inc + ".in")):
                if cand.is_file():
                    queue.append(cand)
                    break
            else:
                raise AssertionError(f"unresolved include {inc} in {f}")
    return {p.relative_to(ROOT).as_posix() for p in seen}


def test_manifests_list_exactly_the_included_files():
    """The CMake scan and an independent Python scan find the same files for each program, and
    the manifest hashes are the files' SHA-256 (as Python computes them)."""
    for name, env in _PROGRAMS:
        exe = find_exe(name, env)
        entries = dict(reversed(line.split("  ", 1)) for line in manifest_path(exe).read_text(encoding="utf-8").splitlines())
        seeds = [ROOT / rel for rel in entries if rel.endswith(".cpp")]
        assert _closure(seeds) == set(entries), name
        for rel, digest in entries.items():
            assert hashlib.sha256((ROOT / rel).read_bytes()).hexdigest() == digest
        assert list(entries) == sorted(entries), name
    orbit = manifest_path(find_exe("vtvl_orbit", "VTVL_ORBIT_EXE")).read_text(encoding="utf-8")
    sim = manifest_path(find_exe("vtvl_sim", "VTVL_SIM_EXE")).read_text(encoding="utf-8")
    assert "src/core/sha256.hpp" in orbit and "src/core/sha256.hpp" not in sim   # the earlier false alarm
    assert "src/sim/build_info.hpp.in" in sim                                     # generated header: its template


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

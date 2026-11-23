"""Phase 9b: the flight software as its own program (software in the loop).

Through the command-line runner: a single run and a Monte Carlo campaign give the same
files whether the flight software runs inside vtvl_sim or as vtvl_fsw (FM-12); run.json
says where it ran. SOFTWARE tests.
"""
import json
import subprocess

import pytest

FILES = ["telemetry.csv", "measurements.csv", "navigation.csv", "nis.csv", "nav_errors.csv"]


def _run(sim_exe, args, tmp_path, name):
    out = tmp_path / name
    subprocess.run([str(sim_exe), *args, str(out)], check=True, capture_output=True, text=True)
    return out


def test_single_run_identical(sim_exe, fsw_exe, repo_root, tmp_path):
    scen = str(repo_root / "config/scenarios/guided_landing.toml")
    a = _run(sim_exe, [scen, "--out"], tmp_path, "in_process")
    b = _run(sim_exe, [scen, "--fsw-process", str(fsw_exe), "--out"], tmp_path, "sil")
    for f in FILES:
        assert (a / f).read_bytes() == (b / f).read_bytes(), f
    ja, jb = json.loads((a / "run.json").read_text()), json.loads((b / "run.json").read_text())
    assert ja["flight_computer"] == "in_process"
    assert jb["flight_computer"].startswith("vtvl_fsw")
    ja.pop("flight_computer"), jb.pop("flight_computer")
    assert ja == jb


@pytest.mark.slow  # 2 x 3 flights
def test_monte_carlo_identical(sim_exe, fsw_exe, repo_root, tmp_path):
    scen = str(repo_root / "config/scenarios/guided_landing_engine_fault.toml")
    a = _run(sim_exe, [scen, "--monte-carlo", "3", "--out"], tmp_path, "mc_in_process")
    b = _run(sim_exe, [scen, "--monte-carlo", "3", "--fsw-process", str(fsw_exe), "--out"], tmp_path, "mc_sil")
    for f in ["runs.csv", "nis.csv", "nees.csv"]:
        assert (a / f).read_bytes() == (b / f).read_bytes(), f


def test_deadline_option_accepted(sim_exe, fsw_exe, repo_root, tmp_path):
    """The runner accepts --fsw-deadline with --fsw-process and lands normally. (A missed
    deadline needs vtvl_fsw's test hooks, which the runner does not pass: the C++
    tests cover FM-08.)"""
    scen = str(repo_root / "config/scenarios/guided_landing.toml")
    out = _run(sim_exe, [scen, "--fsw-process", str(fsw_exe), "--fsw-deadline", "5", "--out"], tmp_path, "d")
    assert json.loads((out / "run.json").read_text())["touchdown"]["within_limits"] is True

"""Phase 18c: the approved P18-10 and P18-11, and the P18-06 baseline (docs/specs/P18_06_10_11_REVISION.md).

- The scenario file: required fields, unknown keys, unit suffixes, ranges and consistency
  (Python validation); no Python defaults.
- The C++ program: every scenario option required, inputs validated independently, invalid input
  reported as INVALID_INPUT; the effective configuration and its SHA-256 equal to the Python's;
  the source files' hashes recorded.
- Terminations: GROUND_IMPACT located by both codes at the same time and state;
  STEP_LIMIT_EXCEEDED with its counts.
- The validated nominal result is unchanged by the restructuring.
A missing or stale vtvl_orbit FAILS these tests (conftest.require_exe).
"""
from __future__ import annotations

import copy
import dataclasses
import math
import subprocess

import numpy as np
import pytest

from conftest import require_exe
from vtvl import ascent as A


@pytest.fixture(scope="module")
def exe():
    return require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")


@pytest.fixture(scope="module")
def veh():
    return A.vehicle_from_file()


@pytest.fixture(scope="module")
def mission():
    return A.mission_from_file()


@pytest.fixture(scope="module")
def scenario():
    import tomllib
    return tomllib.loads(A.SCENARIO_FILE.read_text(encoding="utf-8"))


# --- Python: the scenario file (P18-11) ---------------------------------------------------------

def test_the_scenario_file_is_valid(scenario):
    assert A.validate_scenario(copy.deepcopy(scenario)) == scenario


def _every_field(scenario):
    return [(t, k) for t in scenario for k in scenario[t]]


def test_every_field_is_required(scenario):
    fields = _every_field(scenario)
    assert len(fields) == sum(len(v) for v in A.SCHEMA.values()) == 28
    for table, key in fields:
        sc = copy.deepcopy(scenario)
        del sc[table][key]
        with pytest.raises(A.ScenarioError, match=rf"\[{table}\] missing field {key}"):
            A.validate_scenario(sc)
    sc = copy.deepcopy(scenario)
    del sc["safety"]
    with pytest.raises(A.ScenarioError, match=r"missing table \[safety\]"):
        A.validate_scenario(sc)


@pytest.mark.parametrize("table,key,value,message", [
    ("staging", "staging_coast_ms", 3000.0, r"wrong unit suffix \(expected staging_coast_s\)"),
    ("mission", "target_altitude_km", 200.0, r"wrong unit suffix \(expected target_altitude_m\)"),
    ("engine", "throttle_floor", 0.4, r"throttle_floor: unknown key"),
])
def test_unknown_keys_and_wrong_units_are_refused(scenario, table, key, value, message):
    sc = copy.deepcopy(scenario)
    sc[table][key] = value
    with pytest.raises(A.ScenarioError, match=message):
        A.validate_scenario(sc)
    sc = copy.deepcopy(scenario)
    sc["extra"] = {"x": 1}
    with pytest.raises(A.ScenarioError, match=r"unknown table \[extra\]"):
        A.validate_scenario(sc)


@pytest.mark.parametrize("table,key,value", [
    ("mission", "latitude_deg", 95.0), ("mission", "target_altitude_m", -1.0), ("mission", "inclination_deg", 190.0),
    ("engine", "booster_tw", 0.9), ("engine", "ship_tw", 0.0), ("engine", "max_accel_g", -4.0),
    ("engine", "throttle_min", 1.2), ("engine", "throttle_max", 0.0), ("engine", "q_limit_pa", 0.0),
    ("aero", "diameter_m", 0.0), ("guidance", "pitchover_speed_mps", 0.0), ("guidance", "kick_step_deg", -0.5),
    ("guidance", "kick_tol_deg", 0.0), ("staging", "separation_dv_mps", -1.0), ("staging", "ignition_max_q_pa", 0.0),
    ("staging", "max_ignition_wait_s", -1.0), ("safety", "ground_ref_offset_m", -1.0),
    ("safety", "max_steps_per_second", 0.5), ("numerics", "rtol", 0.0), ("numerics", "sample_s", -1.0),
    ("numerics", "tolerance_scale", 0.0), ("engine", "booster_tw", True), ("numerics", "atol", math.inf),
])
def test_out_of_range_values_are_refused(scenario, table, key, value):
    sc = copy.deepcopy(scenario)
    sc[table][key] = value
    with pytest.raises(A.ScenarioError, match=rf"\[{table}\] {key}"):
        A.validate_scenario(sc)


@pytest.mark.parametrize("changes,message", [
    ({("engine", "throttle_min"): 0.9, ("engine", "throttle_max"): 0.8}, "throttle_min must not exceed"),
    ({("engine", "throttle_max"): 0.7}, r"booster_tw x throttle_max must be > 1"),
    ({("guidance", "kick_min_deg"): 5.0, ("guidance", "kick_max_deg"): 4.0}, "kick_min_deg must be below"),
    ({("staging", "separation_delay_s"): 2.0, ("staging", "staging_coast_s"): 1.0}, "staging_coast_s must not be shorter"),
    ({("aero", "cd_mach"): [0.0, 0.5, 1.0]}, "an even number"),
    ({("aero", "cd_mach"): [1.0, 0.5, 0.5, 0.6]}, "Mach numbers must increase"),
    ({("aero", "cd_mach"): [0.0, -0.5]}, "Cd must be >= 0"),
])
def test_inconsistent_values_are_refused(scenario, changes, message):
    sc = copy.deepcopy(scenario)
    for (table, key), value in changes.items():
        sc[table][key] = value
    with pytest.raises(A.ScenarioError, match=message):
        A.validate_scenario(sc)


def test_python_has_no_scenario_defaults():
    for cls in (A.Mission, A.AscentVehicle):
        defaults = [f.name for f in dataclasses.fields(cls)
                    if f.default is not dataclasses.MISSING or f.default_factory is not dataclasses.MISSING]
        assert defaults == [], (cls.__name__, defaults)


# --- C++: required options, independent validation, configuration hash -------------------------

def _required_options():
    return ["--payload", "--booster", "--ship", "--booster-tw", "--ship-tw", "--gmax", "--throttle-min",
            "--throttle-max", "--q-limit", "--diameter", "--cd-table", "--ground-ref-offset", "--latitude",
            "--altitude", "--inclination", "--pitchover-speed", "--separation-delay", "--separation-dv",
            "--staging-coast", "--min-clearance", "--ignition-max-q", "--max-ignition-wait", "--rtol", "--atol",
            "--sample", "--max-steps-per-second", "--tolerance-scale"]


def _without(args, option):
    """The argument list with one option and its values removed."""
    nvals = {"--booster": 5, "--ship": 5}.get(option, 1)
    i = args.index(option)
    return args[:i] + args[i + 1 + nvals:]


def _run(exe, args):
    r = subprocess.run([str(exe), *args], capture_output=True, text=True)
    import json
    return r.returncode, json.loads(r.stdout)["ascent"], r.stderr


def test_cli_requires_every_scenario_option(exe, veh, mission):
    args = A.cpp_args(veh, mission, kick=3.162)
    for option in _required_options():
        code, out, err = _run(exe, _without(args, option))
        assert code == 1, option
        assert out["termination"]["reason"] == "INVALID_INPUT"
        assert f"missing required option {option}" in out["error"] and option in err
    # The search mode needs its tolerance too; and exactly one of the three modes.
    search = A.cpp_args(veh, mission)
    code, out, _ = _run(exe, _without(search, "--kick-tol"))
    assert code == 1 and "--kick-tol" in out["error"]
    code, out, _ = _run(exe, [*args, "--kick-range", "1", "2", "0.5", "--kick-tol", "1e-4"])
    assert code == 1 and "exactly one of" in out["error"]


@pytest.mark.parametrize("option,value,message", [
    ("--throttle-min", "1.5", "throttle_min"),
    ("--staging-coast", "-1", "staging coast"),
    ("--latitude", "95", "latitude"),
    ("--ground-ref-offset", "-2", "ground reference offset"),
    ("--max-steps-per-second", "0", "max_steps_per_second"),
    ("--rtol", "0", "rtol"),
])
def test_cpp_validates_inputs_itself(exe, veh, mission, option, value, message):
    """The C++ repeats the checks on what it receives, whatever Python checked."""
    args = A.cpp_args(veh, mission, kick=3.162)
    i = args.index(option)
    code, out, _ = _run(exe, [*args[:i + 1], value, *args[i + 2:]])
    assert code == 1 and out["termination"]["reason"] == "INVALID_INPUT"
    assert message in out["error"]


def test_model_switches_need_test_mode(exe, veh, mission):
    args = A.cpp_args(veh, mission, kick=3.162)
    code, out, _ = _run(exe, [*args, "--no-j2"])
    assert code == 1 and "--test-model" in out["error"]
    code, out, _ = _run(exe, [*args, "--no-j2", "--test-model"])
    assert out["labels"]["model"].startswith("TEST MODEL")
    assert out["effective_configuration"]["model_j2"] == "0"


def test_configuration_hash_agrees_and_follows_every_value(exe, veh, mission):
    c = A.run_cpp(exe, veh, mission, kick=3.162)
    assert c["configuration_sha256"] == A.configuration_sha256(veh, mission)
    text = A.canonical_configuration(veh, mission)
    assert {k: v for k, v in (line.split("=", 1) for line in text.splitlines())} == c["effective_configuration"]
    # Provenance: the source files' own hashes.
    assert c["scenario_file_sha256"] == A.file_sha256(A.SCENARIO_FILE)
    assert c["vehicle_file_sha256"] == A.file_sha256(A.VEHICLE_FILE)
    # One value changed: both hashes change, and still agree.
    m2 = dataclasses.replace(mission, staging_coast=3.5)
    c2 = A.run_cpp(exe, veh, m2, kick=3.162)
    assert c2["configuration_sha256"] == A.configuration_sha256(veh, m2) != c["configuration_sha256"]


# --- Terminations (P18-10) -----------------------------------------------------------------------

def test_ground_impact_is_found_by_both_codes_at_the_same_moment(exe, veh, mission):
    """A kick of 8 deg flies the booster into the ground during the gravity turn."""
    steering = [8.0, 0.5385, -1.989e-3, -0.01236, 308.02]
    c = A.run_cpp(exe, veh, mission, steering=steering)
    term = c["termination"]
    assert c["exit_code"] == 1 and not c["ok"]
    assert term["reason"] == "GROUND_IMPACT" and term["phase"] == "gravity-turn"
    assert term["height_m"] == pytest.approx(0.0, abs=1e-6)
    assert term["steps"] > 0 and term["evaluations"] > term["steps"]
    with pytest.raises(A.FlightTerminated) as e:
        A.fly_booster(veh, mission, 8.0)
    assert e.value.reason == "GROUND_IMPACT"
    assert e.value.t == pytest.approx(term["time"], abs=1e-6)
    assert np.linalg.norm(np.array(term["state"][0:3]) - e.value.y[0:3]) < 1.0
    # h_ref = 100 m: both codes stop where the centre of mass is 100 m up.
    raised = dataclasses.replace(veh, ground_ref_offset=100.0)
    c100 = A.run_cpp(exe, raised, mission, steering=steering)
    assert c100["termination"]["height_m"] == pytest.approx(100.0, abs=1e-6)
    with pytest.raises(A.FlightTerminated) as e100:
        A.fly_booster(raised, mission, 8.0)
    assert e100.value.t == pytest.approx(c100["termination"]["time"], abs=1e-6)


def test_step_limit_is_reported_with_its_counts(exe, veh, mission):
    m = dataclasses.replace(mission, max_steps_per_second=1.0, rtol=1e-13)
    c = A.run_cpp(exe, veh, m, steering=[3.16, 0.5385, -1.989e-3, -0.01236, 308.02])
    assert c["exit_code"] == 1
    assert c["termination"]["reason"] == "STEP_LIMIT_EXCEEDED"
    assert "step limit" in c["termination"]["message"]
    assert c["termination"]["steps"] + c["termination"]["rejected"] > 2


# --- The validated baseline (P18-06 implementation must not change it) -----------------------------

def test_nominal_result_is_unchanged(exe, veh, mission):
    """The nominal solution before and after the P18-06/10/11 changes: identical (1e-9 relative)."""
    c = A.run_cpp(exe, veh, mission, losses_assumed=A.sizing_losses())
    assert c["exit_code"] == 0 and c["termination"]["reason"] == "CUTOFF"
    assert c["steering"]["kick_deg"] == pytest.approx(3.1620727361260257, rel=1e-9)
    assert c["margin_kg"] == pytest.approx(9274.183551168724, rel=1e-9)
    assert c["losses"]["total"] == pytest.approx(1488.4163189526232, rel=1e-9)
    assert c["max_q"] == pytest.approx(38565.33351324778, rel=1e-9)
    assert [x["id"] for x in c["constraints"]] == [f"C{i}" for i in range(1, 9)]
    assert all(x["pass"] for x in c["constraints"])
    assert c["allowance"]["status"] == "WITHIN"
    assert c["osculating"]["perigee_altitude_m"] == pytest.approx(200e3, abs=1.0)

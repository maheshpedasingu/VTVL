"""Validation of the C++ 3-DOF simulation against the independent Python reference.

Runs the built `vtvl_sim` on each shipped scenario, then compares every
telemetry row with the reference (tomllib + SciPy DOP853). Both implement the
same documented equations independently, so agreement is evidence that the C++
implements them correctly.

Tolerances. Phase 2 (smooth dynamics) agreed to ~1e-9 m. Phase 3 adds kinks
(slew limit -> exponential, thrust clamp at zero): fixed-step RK4 loses order
in the one step that contains a kink, leaving an O(h^2) error. Measured on the
hop: 5.2e-6 m at 1 ms, 3.4e-7 m at 0.5 ms, 1.4e-7 m at 0.25 ms, i.e. it
converges with the step (checked by test_error_shrinks_with_tick). Tolerances
are set ~4x above the 1 ms value and are still far below any quantity of
physical interest.
"""

import subprocess

import numpy as np
import pytest

from vtvl import reference_3dof, telemetry

SCENARIOS = ["hop_open_loop.toml", "free_fall_constant_g.toml"]


@pytest.fixture(scope="module", params=SCENARIOS)
def run(request, sim_exe, repo_root, tmp_path_factory):
    scenario = repo_root / "config" / "scenarios" / request.param
    out = tmp_path_factory.mktemp(request.param.replace(".toml", ""))
    subprocess.run([str(sim_exe), str(scenario), "--out", str(out)], check=True, capture_output=True, text=True)
    meta, data = telemetry.load_run(out)
    return scenario, meta, data, reference_3dof.simulate(scenario)


def test_every_row_matches_reference(run):
    _, _, data, ref = run
    worst_pos = worst_vel = worst_mass = worst_eta = 0.0
    for row in data:
        if row["final"] == 1:
            continue
        expected = ref.sample(row["t_s"])
        got = np.array([row["x_m"], row["y_m"], row["z_m"], row["vx_m_s"], row["vy_m_s"], row["vz_m_s"], row["mass_kg"],
                        row["throttle_actual"]])
        worst_pos = max(worst_pos, float(np.max(np.abs(got[0:3] - expected[0:3]))))
        worst_vel = max(worst_vel, float(np.max(np.abs(got[3:6] - expected[3:6]))))
        worst_mass = max(worst_mass, float(abs(got[6] - expected[6])))
        worst_eta = max(worst_eta, float(abs(got[7] - expected[7])))
    print(f"worst: pos {worst_pos:.3g} m, vel {worst_vel:.3g} m/s, mass {worst_mass:.3g} kg, eta {worst_eta:.3g}")
    assert worst_pos < 2e-5, f"position differs by {worst_pos} m"
    assert worst_vel < 1e-6, f"velocity differs by {worst_vel} m/s"
    assert worst_mass < 1e-7, f"mass differs by {worst_mass} kg"
    assert worst_eta < 1e-7, f"throttle differs by {worst_eta}"


def test_discrete_events_match_reference(run):
    _, meta, _, ref = run
    names = {"ignition": "ignition", "liftoff": "liftoff", "engine_off": "engine_off"}
    got = {e["name"]: e["t_s"] for e in meta["events"]}
    for cpp_name, ref_name in names.items():
        if ref_name in ref.events:
            assert abs(got[cpp_name] - ref.events[ref_name]) < 1e-9, (cpp_name, got.get(cpp_name), ref.events[ref_name])


def test_ground_contact_time_matches_reference(run):
    _, meta, _, ref = run
    assert meta["termination"] == "ground_contact"
    assert abs(meta["t_end_s"] - ref.t_end) < 1e-6, (meta["t_end_s"], ref.t_end)


def test_error_shrinks_with_tick(sim_exe, repo_root, tmp_path):
    """The residual C++/reference difference is integration error: halving the
    physics tick (FSW and telemetry rates unchanged) must reduce it."""
    base = (repo_root / "config" / "scenarios" / "hop_open_loop.toml").read_text()
    vehicle = (repo_root / "config" / "vehicles" / "h1.toml").as_posix()
    worst = {}
    for tick_us in (1000, 500):
        k = 1000 // tick_us
        text = (base.replace("tick_us = 1000", f"tick_us = {tick_us}")
                    .replace("fsw_period_ticks = 10 ", f"fsw_period_ticks = {10 * k} ")
                    .replace("telemetry_period_ticks = 20 ", f"telemetry_period_ticks = {20 * k} ")
                    .replace("../vehicles/h1.toml", vehicle))
        scenario = tmp_path / f"hop_{tick_us}.toml"
        scenario.write_text(text)
        out = tmp_path / f"out_{tick_us}"
        subprocess.run([str(sim_exe), str(scenario), "--out", str(out)], check=True, capture_output=True, text=True)
        _, data = telemetry.load_run(out)
        ref = reference_3dof.simulate(scenario)
        worst[tick_us] = max(abs(r["z_m"] - ref.sample(r["t_s"])[2]) for r in data if r["final"] != 1)
    assert worst[500] < 0.5 * worst[1000], worst


def test_header_records_provenance_and_truth_access(run):
    _, meta, _, _ = run
    assert meta["schema"] == "vtvl.run" and meta["schema_version"] == 1
    assert meta["truth_access"] is True  # Phase 2 runs on the ideal test-mode sensor only
    assert len(meta["scenario_fnv1a64"]) == 16 and len(meta["vehicle_fnv1a64"]) == 16
    assert meta["git_commit"]

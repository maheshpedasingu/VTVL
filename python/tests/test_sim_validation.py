"""Validation of the C++ 3-DOF simulation against the independent Python reference.

Runs the built `vtvl_sim` on each shipped scenario, then compares every
telemetry row with the reference (tomllib + SciPy DOP853). Both implement the
same documented equations independently, so agreement is evidence that the C++
implements them correctly. Tolerances are far tighter than any physical
quantity of interest, and far looser than the expected difference (~1e-9).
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
    worst_pos = worst_vel = worst_mass = 0.0
    for row in data:
        if row["final"] == 1:
            continue
        expected = ref.sample(row["t_s"])
        got = np.array([row["x_m"], row["y_m"], row["z_m"], row["vx_m_s"], row["vy_m_s"], row["vz_m_s"], row["mass_kg"]])
        worst_pos = max(worst_pos, float(np.max(np.abs(got[0:3] - expected[0:3]))))
        worst_vel = max(worst_vel, float(np.max(np.abs(got[3:6] - expected[3:6]))))
        worst_mass = max(worst_mass, float(abs(got[6] - expected[6])))
    assert worst_pos < 1e-6, f"position differs by {worst_pos} m"
    assert worst_vel < 1e-7, f"velocity differs by {worst_vel} m/s"
    assert worst_mass < 1e-7, f"mass differs by {worst_mass} kg"


def test_ground_contact_time_matches_reference(run):
    _, meta, _, ref = run
    assert meta["termination"] == "ground_contact"
    assert abs(meta["t_end_s"] - ref.t_end) < 1e-6, (meta["t_end_s"], ref.t_end)


def test_header_records_provenance_and_truth_access(run):
    _, meta, _, _ = run
    assert meta["schema"] == "vtvl.run" and meta["schema_version"] == 1
    assert meta["truth_access"] is True  # Phase 2 runs on the ideal test-mode sensor only
    assert len(meta["scenario_fnv1a64"]) == 16 and len(meta["vehicle_fnv1a64"]) == 16
    assert meta["git_commit"]

"""Validation of the C++ 6-DOF simulation against the independent Python reference.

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

Phase 4 adds attitude and body rates (6-DOF) and the gimbal-pulse scenario,
whose vehicle tumbles through 112 deg. The reference uses its own rotation
matrices (Rodrigues), its own Hamilton product and a numerical dJ/dt.
"""

import subprocess

import numpy as np
import pytest

from vtvl import quaternion_ref, reference_6dof, telemetry

SCENARIOS = ["hop_open_loop.toml", "hop_gimbal_pulse.toml", "tumble_burn_3d.toml", "free_fall_constant_g.toml"]
# The fast run validates the free-fall scenario row by row; the three full flights (10 to 30 s of
# reference integration each) are full validation (T-01).
_FAST_SCENARIO = "free_fall_constant_g.toml"
_PARAMS = [s if s == _FAST_SCENARIO else pytest.param(s, marks=pytest.mark.full) for s in SCENARIOS]


def _angle_between(ra: np.ndarray, rb: np.ndarray) -> float:
    """Rotation angle of ra^T rb as atan2(sin, cos). Unlike arccos of the trace
    alone (resolution ~2e-8 rad near zero), this is accurate for tiny angles."""
    m = ra.T @ rb
    s = 0.5 * np.linalg.norm([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]])
    return float(np.arctan2(s, 0.5 * (np.trace(m) - 1.0)))


@pytest.fixture(scope="module", params=_PARAMS, ids=SCENARIOS)
def run(request, sim_exe, repo_root, tmp_path_factory):
    scenario = repo_root / "config" / "scenarios" / request.param
    out = tmp_path_factory.mktemp(request.param.replace(".toml", ""))
    subprocess.run([str(sim_exe), str(scenario), "--out", str(out)], check=True, capture_output=True, text=True)
    meta, data = telemetry.load_run(out)
    return scenario, meta, data, reference_6dof.simulate(scenario)


def test_every_row_matches_reference(run):
    _, _, data, ref = run
    worst_pos = worst_vel = worst_mass = worst_eta = worst_att = worst_rate = worst_gimbal = 0.0
    for row in data:
        if row["final"] == 1:
            continue
        ref_y = ref.sample(row["t_s"])  # [r(3), v(3), q(4), w(3), m, eta]
        r = np.array([row["x_m"], row["y_m"], row["z_m"]])
        v = np.array([row["vx_m_s"], row["vy_m_s"], row["vz_m_s"]])
        q = np.array([row["qw"], row["qx"], row["qy"], row["qz"]])
        w = np.array([row["wx_rad_s"], row["wy_rad_s"], row["wz_rad_s"]])
        worst_pos = max(worst_pos, float(np.max(np.abs(r - ref_y[0:3]))))
        worst_vel = max(worst_vel, float(np.max(np.abs(v - ref_y[3:6]))))
        worst_att = max(worst_att, _angle_between(quaternion_ref.rotation_matrix(q),
                                                  quaternion_ref.rotation_matrix(ref_y[6:10])))
        worst_rate = max(worst_rate, float(np.max(np.abs(w - ref_y[10:13]))))
        worst_mass = max(worst_mass, float(abs(row["mass_kg"] - ref_y[13])))
        worst_eta = max(worst_eta, float(abs(row["throttle_actual"] - ref_y[14])))
        worst_gimbal = max(worst_gimbal, abs(np.radians(row["gimbal_pitch_actual_deg"]) - ref_y[15]),
                           abs(np.radians(row["gimbal_yaw_actual_deg"]) - ref_y[16]))
    print(f"worst: pos {worst_pos:.3g} m, vel {worst_vel:.3g} m/s, mass {worst_mass:.3g} kg, eta {worst_eta:.3g}, "
          f"attitude {worst_att:.3g} rad, rate {worst_rate:.3g} rad/s, gimbal {worst_gimbal:.3g} rad")
    assert worst_pos < 2e-5, f"position differs by {worst_pos} m"
    assert worst_vel < 1e-6, f"velocity differs by {worst_vel} m/s"
    assert worst_mass < 1e-7, f"mass differs by {worst_mass} kg"
    assert worst_eta < 1e-7, f"throttle differs by {worst_eta}"
    # Phase 4 (gimbal pulse, 112 deg of tumbling): 1.4e-8 rad and 6.6e-9 rad/s at
    # 1 ms, falling to 5.4e-10 rad and 3.9e-10 rad/s at 0.25 ms (same kink effect).
    assert worst_att < 1e-7, f"attitude differs by {worst_att} rad"
    # 2e-7 (was 5e-8 before Phase 8a): the cross-flow drag loads the tumbling vehicle
    # harder; the difference falls 4x when the tick is halved (RK4 error, checked).
    assert worst_rate < 2e-7, f"body rate differs by {worst_rate} rad/s"
    assert worst_gimbal < 1e-9, f"gimbal angle differs by {worst_gimbal} rad"


def test_discrete_events_match_reference(run):
    _, meta, _, ref = run
    names = {"ignition": "ignition", "liftoff": "liftoff", "engine_off": "engine_off"}
    got = {e["name"]: e["t_s"] for e in meta["events"]}
    for cpp_name, ref_name in names.items():
        if ref_name in ref.events:
            assert abs(got[cpp_name] - ref.events[ref_name]) < 1e-9, (cpp_name, got.get(cpp_name), ref.events[ref_name])


def test_end_time_matches_reference(run):
    _, meta, _, ref = run
    assert meta["termination"] in ("ground_contact", "max_time")
    assert ("ground_contact" in ref.events) == (meta["termination"] == "ground_contact")
    assert abs(meta["t_end_s"] - ref.t_end) < 1e-6, (meta["t_end_s"], ref.t_end)


@pytest.mark.full  # convergence study: 4 hop flights at decreasing ticks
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
        ref = reference_6dof.simulate(scenario)
        worst[tick_us] = max(abs(row["z_m"] - ref.sample(row["t_s"])[2]) for row in data if row["final"] != 1)
    assert worst[500] < 0.5 * worst[1000], worst


def test_header_records_provenance_and_truth_access(run):
    _, meta, _, _ = run
    assert meta["schema"] == "vtvl.run" and meta["schema_version"] == 1
    assert meta["truth_access"] is True  # Phase 2 runs on the ideal test-mode sensor only
    assert len(meta["scenario_fnv1a64"]) == 16 and len(meta["vehicle_fnv1a64"]) == 16
    assert meta["git_commit"]

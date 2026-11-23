"""Phase 10a: the replay file for the viewer (decisions P10-02, P10-03).

replay.json is checked against the files it summarises: every series equals the
telemetry and navigation logs, the geometry equals the vehicle file, events and
touchdown equal run.json. The viewer's interpolation and frame mapping are checked on
their Python reference versions. SOFTWARE tests.
"""
import json
import math
import subprocess
import tomllib

import numpy as np
import pytest

from vtvl import replay as rp


@pytest.fixture(scope="module")
def landing(sim_exe, repo_root, tmp_path_factory):
    out = tmp_path_factory.mktemp("replay") / "gl"
    subprocess.run([str(sim_exe), str(repo_root / "config/scenarios/guided_landing.toml"), "--out", str(out)],
                   check=True, capture_output=True, text=True)
    return out


def _csv(path):
    return np.genfromtxt(path, delimiter=",", names=True)


def test_written_and_valid(landing):
    r = rp.load(landing)
    assert r.meta["schema"] == "vtvl-replay" and r.meta["version"] == 1
    assert r.meta["scenario"] == "guided_landing" and r.meta["vehicle"] == "VTVL-H1"
    assert r.meta["samples"] == len(r.t) > 2000


def test_series_equal_the_telemetry(landing):
    r = rp.load(landing)
    tel = _csv(landing / "telemetry.csv")
    assert len(tel) == len(r.t)
    for name in ["t_s", "phase", "x_m", "y_m", "z_m", "vx_m_s", "vy_m_s", "vz_m_s", "qw", "qx", "qy", "qz",
                 "tilt_deg", "x_cm_m", "throttle_actual", "engine_mode", "thrust_n", "usable_propellant_kg",
                 "wind_x_m_s", "wind_y_m_s", "wind_z_m_s", "legs_in_contact"] + \
                [f"leg{k}_compression_m" for k in range(1, 5)]:
        assert np.array_equal(r.series[name], tel[name]), name  # exact: both written with 17 digits
    for axis in ("pitch", "yaw"):
        np.testing.assert_allclose(np.degrees(r.series[f"gimbal_{axis}_actual_rad"]),
                                   tel[f"gimbal_{axis}_actual_deg"], rtol=1e-12, atol=1e-15)


def test_per_leg_compression_matches_the_maximum(landing):
    """P10-03: the four new columns, whose largest is the existing max column."""
    tel = _csv(landing / "telemetry.csv")
    legs = np.vstack([tel[f"leg{k}_compression_m"] for k in range(1, 5)])
    assert np.array_equal(legs.max(axis=0), tel["max_leg_compression_m"])
    on_ground = tel["legs_in_contact"] == 4
    assert on_ground.any() and (legs[:, on_ground] > 0.0).all()


def test_estimate_is_the_latest_navigation_frame(landing):
    r = rp.load(landing)
    nav = _csv(landing / "navigation.csv")
    for i in range(0, len(r.t), 97):
        t = r.t[i]
        k = np.searchsorted(nav["t_s"], t + 1e-9, side="right") - 1
        if k < 0:
            assert math.isnan(r.series["est_x_m"][i])
            continue
        for a, b in [("est_x_m", "x_m"), ("est_z_m", "z_m"), ("est_qw", "qw"), ("est_qy", "qy")]:
            assert r.series[a][i] == nav[b][k], (a, t)


def test_geometry_events_and_touchdown(landing, repo_root):
    r = rp.load(landing)
    veh = tomllib.loads((repo_root / "config/vehicles/h1.toml").read_text())
    g = r.meta["geometry"]
    c = veh["collision"]
    assert [s["x_a_m"] for s in g["segments"]] == c["segment_x_start_m"]
    assert [s["r_b_m"] for s in g["segments"]] == c["segment_radius_end_m"]
    legs = g["legs"]
    assert legs["count"] == veh["legs"]["count"] and legs["footprint_radius_m"] == veh["legs"]["footprint_radius_m"]
    assert legs["foot_x_m"] == veh["legs"]["foot_x_m"] and legs["stroke_m"] == veh["legs"]["stroke_m"]
    assert legs["azimuth_deg"] == [45, 135, 225, 315]
    run = json.loads((landing / "run.json").read_text())
    names = [e["name"] if isinstance(e, dict) else e for e in run["events"]]
    assert [e["name"] for e in r.meta["events"]] == names
    td = r.meta["touchdown"]
    assert td["within_limits"] is run["touchdown"]["within_limits"] is True
    assert td["outcome"] == "landed" and td["t_s"] == pytest.approx(42.5987, abs=1e-3)
    assert r.meta["phase_names"][int(r.series["phase"][-1])] == "Landed"


def test_ideal_sensor_run_has_no_estimate(sim_exe, repo_root, tmp_path):
    out = tmp_path / "hop"
    subprocess.run([str(sim_exe), str(repo_root / "config/scenarios/hop_open_loop.toml"), "--out", str(out)],
                   check=True, capture_output=True, text=True)
    r = rp.load(out)
    assert np.isnan(r.series["est_x_m"]).all()


def test_bad_files_are_rejected(landing):
    doc = json.loads((landing / "replay.json").read_text())
    for change, message in [(lambda d: d.update(schema="x"), "not a replay file"),
                            (lambda d: d.update(version=2), "unsupported replay version"),
                            (lambda d: d["series"].pop("qw"), "missing series: qw"),
                            (lambda d: d["series"]["x_m"].pop(), "samples expected: x_m"),
                            (lambda d: d["series"]["t_s"].__setitem__(5, 0.0), "not strictly increasing")]:
        d = json.loads(json.dumps(doc))
        change(d)
        with pytest.raises(rp.ReplayError, match=message):
            rp.check(d)


def test_interpolation_stays_between_samples(landing):
    """VIS-01 reference: at a logged time the sample itself; between two, a blend of the
    two (position linear, attitude slerp with unit norm); outside, the end samples."""
    r = rp.load(landing)
    i = 1000
    s = rp.sample(r, r.t[i])
    assert s["z_m"] == r.series["z_m"][i] and s["qx"] == pytest.approx(r.series["qx"][i], abs=1e-15)
    tm = 0.5 * (r.t[i] + r.t[i + 1])
    m = rp.sample(r, tm)
    assert m["z_m"] == pytest.approx(0.5 * (r.series["z_m"][i] + r.series["z_m"][i + 1]), abs=1e-12)
    q = np.array([m[k] for k in ("qw", "qx", "qy", "qz")])
    assert np.linalg.norm(q) == pytest.approx(1.0, abs=1e-12)
    assert rp.sample(r, -5.0)["z_m"] == r.series["z_m"][0]
    assert rp.sample(r, 1e6)["z_m"] == r.series["z_m"][-1]


def test_slerp_halfway_and_shortest_path():
    q0 = np.array([1.0, 0.0, 0.0, 0.0])
    q1 = np.array([math.cos(0.5), 0.0, math.sin(0.5), 0.0])  # 1 rad about y
    h = rp.slerp(q0, q1, 0.5)
    np.testing.assert_allclose(h, [math.cos(0.25), 0.0, math.sin(0.25), 0.0], atol=1e-15)
    np.testing.assert_allclose(rp.slerp(q0, -q1, 0.5), h, atol=1e-15)  # -q1 is the same rotation


def test_frame_mapping_to_three():
    """Up stays up; North goes to -z (Three.js); East stays x; the map is a proper
    rotation; a vehicle tilted 5 deg toward North leans toward -z in Three.js."""
    assert list(rp.to_three_vector([0, 0, 1])) == [0, 1, 0]
    assert list(rp.to_three_vector([0, 1, 0])) == [0, 0, -1]
    assert list(rp.to_three_vector([1, 0, 0])) == [1, 0, 0]
    m = np.column_stack([rp.to_three_vector(e) for e in np.eye(3)])
    assert np.linalg.det(m) == pytest.approx(1.0)
    up = np.array([math.cos(-math.pi / 4), 0.0, math.sin(-math.pi / 4), 0.0])  # body x up (QuaternionConvention)
    tilt = np.array([math.cos(math.radians(2.5)), -math.sin(math.radians(2.5)), 0.0, 0.0])  # about East
    q = np.array([tilt[0] * up[0] - np.dot(tilt[1:], up[1:]),
                  *(tilt[0] * up[1:] + up[0] * tilt[1:] + np.cross(tilt[1:], up[1:]))])
    axis_L = rp.rotate(q, [1.0, 0.0, 0.0])
    assert axis_L[2] == pytest.approx(math.cos(math.radians(5)), abs=1e-12)
    axis_three = rp.rotate(rp.to_three_quaternion(q), [1.0, 0.0, 0.0])  # body x in Three.js axes?
    np.testing.assert_allclose(axis_three, rp.to_three_vector(axis_L), atol=1e-12)
    assert axis_three[2] < 0.0 and axis_L[1] > 0.0  # toward North = toward -z

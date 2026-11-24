"""V-15: IMU noise statistics from a 1-hour static record (model M-10, SEN-01).

The C++ IMU model writes one hour of samples for a vehicle standing still on the
pad (`vtvl_sim <scenario> --imu-static 3600`). This test computes the overlapping
Allan deviation of those samples here, independently of the C++ code, and fits
the two noise terms the model contains:

    sigma^2(tau) = N^2 / tau + K^2 tau / 3

N is the white-noise density (angle / velocity random walk), K the bias random
walk (IEEE Std 952 noise terms; no bias instability or quantisation is
modelled). V&V Plan criterion: N within 10 % of the configured value, from one
hour of data.

K is a separate, longer check. K only dominates for tau > 3 N^2 / K^2 (about
200 s for the accelerometer), and a 1-hour record holds only ~15 independent
intervals that long: in development one axis came out 38 % off from 1 hour of
data and 13 % from 10 hours. So K is checked on a 10-hour record, within 20 %.

Constant terms (gravity, fixed bias, scale factor, misalignment) do not affect
the Allan deviation, so they are not tested here; the C++ unit tests cover them.
"""

import io
import subprocess

import numpy as np
import pytest

from vtvl import vehicle_h1


def overlapping_adev(rate: np.ndarray, t0: float, m_list: np.ndarray) -> np.ndarray:
    """Overlapping Allan deviation of rate samples averaged over t0 (IEEE Std 952)."""
    theta = np.concatenate([[0.0], np.cumsum(rate) * t0])
    out = []
    for m in m_list:
        tau = m * t0
        d = theta[2 * m:] - 2.0 * theta[m:-m] + theta[:-2 * m]
        out.append(np.sqrt(np.sum(d * d) / (2.0 * tau * tau * d.size)))
    return np.array(out)


def fit_n_k(tau: np.ndarray, adev: np.ndarray) -> tuple[float, float]:
    """Least squares for sigma^2 = a/tau + b tau/3, weighted to relative error."""
    a_mat = np.column_stack([1.0 / tau, tau / 3.0]) / adev[:, None] ** 2
    coef, *_ = np.linalg.lstsq(a_mat, np.ones_like(tau), rcond=None)
    return float(np.sqrt(max(coef[0], 0.0))), float(np.sqrt(max(coef[1], 0.0)))


def _static_record(sim_exe, repo_root, seconds: int) -> np.ndarray:
    scenario = repo_root / "config" / "scenarios" / "hop_realistic_sensors.toml"
    out = subprocess.run([str(sim_exe), str(scenario), "--imu-static", str(seconds)], check=True,
                         capture_output=True, text=True).stdout
    data = np.loadtxt(io.StringIO(out), delimiter=",", skiprows=1)
    names = ["t_meas_s", "dv_x", "dv_y", "dv_z", "dtheta_x", "dtheta_y", "dtheta_z"]
    return np.rec.fromarrays(data.T, names=names)


@pytest.fixture(scope="module")
def record(sim_exe, repo_root):
    return _static_record(sim_exe, repo_root, 3600)


@pytest.fixture(scope="module")
def long_record(sim_exe, repo_root):
    return _static_record(sim_exe, repo_root, 36000)


@pytest.fixture(scope="module")
def imu_cfg():
    return vehicle_h1.load()["imu"]


def _check(record, columns, n_cfg, k_cfg, label):
    t0 = float(record["t_meas_s"][1] - record["t_meas_s"][0])
    m_list = np.unique(np.logspace(0, np.log10(record.size / 10), 40).astype(int))
    tau = m_list * t0
    worst = []
    for col in columns:
        rate = record[col] / t0
        n_est, k_est = fit_n_k(tau, overlapping_adev(rate, t0, m_list))
        print(f"{label} {col}: N = {n_est:.4g} (configured {n_cfg:.4g}), K = {k_est:.4g} (configured {k_cfg:.4g})")
        worst.append((abs(n_est / n_cfg - 1.0), abs(k_est / k_cfg - 1.0)))
    return worst


def test_record_is_one_hour_at_the_imu_rate(record, imu_cfg):
    assert record.size == int(3600 * imu_cfg["sample_rate_hz"])
    assert abs((record["t_meas_s"][1] - record["t_meas_s"][0]) * imu_cfg["sample_rate_hz"] - 1.0) < 1e-12


GYRO = ["dtheta_x", "dtheta_y", "dtheta_z"]
ACCEL = ["dv_x", "dv_y", "dv_z"]


def test_v15_gyro_angle_random_walk_within_10_percent(record, imu_cfg):
    worst = _check(record, GYRO, imu_cfg["gyro_arw_rad_sqrt_s"], imu_cfg["gyro_bias_rw_rad_s_sqrt_s"], "gyro")
    assert max(w[0] for w in worst) < 0.10


def test_v15_accel_velocity_random_walk_within_10_percent(record, imu_cfg):
    worst = _check(record, ACCEL, imu_cfg["accel_vrw_m_s_sqrt_s"], imu_cfg["accel_bias_rw_m_s2_sqrt_s"], "accel")
    assert max(w[0] for w in worst) < 0.10


@pytest.mark.full  # simulates 10 hours of IMU output
def test_bias_random_walk_within_20_percent_over_10_hours(long_record, imu_cfg):
    worst = _check(long_record, GYRO, imu_cfg["gyro_arw_rad_sqrt_s"], imu_cfg["gyro_bias_rw_rad_s_sqrt_s"], "gyro")
    worst += _check(long_record, ACCEL, imu_cfg["accel_vrw_m_s_sqrt_s"], imu_cfg["accel_bias_rw_m_s2_sqrt_s"],
                    "accel")
    assert max(w[1] for w in worst) < 0.20
    assert max(w[0] for w in worst) < 0.05  # N is much better determined from 10 hours


def test_standing_accelerometer_reads_plus_g_along_the_axis(record):
    # Specific force on the pad is +g up; the vehicle axis x_b points up.
    t0 = float(record["t_meas_s"][1] - record["t_meas_s"][0])
    mean_fx = float(np.mean(record["dv_x"])) / t0
    assert abs(mean_fx / 9.80665 - 1.0) < 0.005  # bias (~1 mg) and scale factor (300 ppm) allowed

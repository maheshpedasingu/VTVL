"""Phase 8c: fault injection campaign (directive section 15; model M-18).

For every fault case in vtvl.fault_campaign: the monitor detects it in every flight,
with the expected classification, and the mission outcome is the one measured and
recorded in MATHEMATICAL_MODEL.md section 19 (tolerated faults land within limits in
every flight; the others are recorded as not tolerated). Without the monitor, the
same faults are flown for comparison. Fault-free flights raise no detection.

These are software tests of the monitor and its responses on the placeholder model.
"""

from __future__ import annotations

import subprocess

import numpy as np
import pytest

from vtvl import fault_campaign as fc

# case -> (classification, within limits with the monitor: "all" | "none")
EXPECTED = {
    "gnss dropout 10 s (landing burn)": ("dropout", "all"),
    "gnss dropout permanent": ("dropout", "all"),
    "baro dropout permanent": ("dropout", "all"),
    "altimeter dropout permanent": ("dropout", "all"),
    "imu dropout 0.5 s": ("dropout", "all"),
    "imu dropout permanent": ("dropout", "none"),             # single IMU: not tolerated
    "gnss bias 20 m horizontal": ("sensor_inconsistent", "all"),
    "gnss bias 15 m vertical": ("sensor_inconsistent", "all"),
    "baro bias ramp 50 Pa/s": ("sensor_inconsistent", "all"),
    "altimeter bias +3 m": ("sensor_inconsistent", "all"),
    "accel bias step 0.2 m/s^2": ("estimator_divergence", "all"),
    "gyro bias step 0.1 deg/s": ("estimator_divergence", "all"),
    "imu NaN 0.2 s": ("numerical", "all"),
    "baro NaN permanent": ("numerical", "all"),
    "propellant gauge NaN permanent": ("numerical", "all"),
    "engine 80 % from launch": ("engine_underperformance", "none"),  # lands, 1.2 m/s sideways
    "engine 80 % in landing burn": ("engine_underperformance", "all"),
    "engine 90 % from launch": ("engine_underperformance", "all"),
    "gimbal pitch stuck (landing burn)": ("actuator_stuck", "none"),  # single actuator
    "gimbal pitch at 25 % rate": ("actuator_degraded", "none"),
    "commands 50 ms late": ("command_latency", "all"),       # Phase 9a: measured (FM-07)
    "commands 200 ms late": ("command_latency", "none"),
    "sensor packets lost 0.2 s": ("link_loss", "all"),       # Phase 9a: sequence gap
    "sensor packets lost 1 s": ("link_loss", "all"),
    "leg switch closes in flight": ("leg_switch_implausible", "all"),
    "navigation corrupted 10 m (test command)": ("estimator_divergence", "all"),
    "leg switches fail open": ("leg_switch_failed_open", "all"),  # FM-06
}


def test_every_case_has_an_expectation():
    assert set(EXPECTED) == set(fc.CASES)


@pytest.mark.slow  # 162 flights
def test_fault_campaign(sim_exe):
    flights = fc.campaign(sim_exe, range(1, 4))
    print("\n" + fc.table(flights))
    assert sum(f.false_alarms for f in flights) == 0
    for case, (cls, landing) in EXPECTED.items():
        on = [f for f in flights if f.case == case and f.monitor]
        assert all(f.detected for f in on), case
        assert {f.classification for f in on} == {cls}, case
        ok = sum(f.within_limits for f in on)
        assert ok == (len(on) if landing == "all" else 0), (case, ok)


@pytest.mark.slow
def test_responses_change_the_outcome(sim_exe):
    """The responses, not the detection alone, save these flights: without the monitor
    they are lost in every seed (MATHEMATICAL_MODEL.md section 19)."""
    saved = ["imu NaN 0.2 s", "accel bias step 0.2 m/s^2", "gyro bias step 0.1 deg/s", "leg switch closes in flight",
             "navigation corrupted 10 m (test command)", "propellant gauge NaN permanent", "leg switches fail open"]
    flights = fc.campaign(sim_exe, range(1, 4), saved)
    for case in saved:
        on = [f.within_limits for f in flights if f.case == case and f.monitor]
        off = [f.within_limits for f in flights if f.case == case and not f.monitor]
        assert all(on) and not any(off), case


@pytest.mark.slow  # 30 flights
def test_no_false_alarm_without_a_fault(sim_exe, repo_root, tmp_path):
    subprocess.run([str(sim_exe), str(repo_root / "config/scenarios/guided_landing.toml"), "--monte-carlo", "30",
                    "--out", str(tmp_path)], check=True, capture_output=True, text=True)
    r = np.genfromtxt(tmp_path / "runs.csv", delimiter=",", names=True, dtype=None, encoding=None)
    assert int(r["false_alarms"].sum()) == 0
    assert set(r["fault_class"]) == {"none"}
    assert np.all(r["td_within_limits"] == 1)


@pytest.mark.slow  # 5 flights
def test_weak_engine_detection_is_not_a_false_alarm(sim_exe, repo_root, tmp_path):
    """Review 2026-11-22: a TRUE engine 10 % weak (below the 0.92 threshold) is correctly
    detected without an injected fault; it is counted apart from false alarms."""
    base = (repo_root / "config/scenarios/guided_landing.toml").read_text()
    base = base.replace('vehicle_file = "../vehicles/h1.toml"',
                        f'vehicle_file = "{(repo_root / "config/vehicles/h1.toml").as_posix()}"')
    if "[truth_dispersion]" in base:
        base = base.replace("[truth_dispersion]", "[truth_dispersion]\nisp_scale = 0.9", 1)
    else:
        base += "\n[truth_dispersion]\nisp_scale = 0.9\n"
    scen = tmp_path / "weak.toml"
    scen.write_text(base)
    subprocess.run([str(sim_exe), str(scen), "--monte-carlo", "5", "--out", str(tmp_path / "o")],
                   check=True, capture_output=True, text=True)
    r = np.genfromtxt(tmp_path / "o" / "runs.csv", delimiter=",", names=True, dtype=None, encoding=None)
    assert int(r["false_alarms"].sum()) == 0
    assert np.all(r["dispersion_detections"] >= 1)

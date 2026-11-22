"""Phase 8a: landing in wind (model M-17; decisions P8-01 to P8-03).

1. The wind logged in telemetry is the configured mean profile plus the gust (turbulence
   off), at the vehicle's height: independent re-computation of M-17.
2. Campaign, `guided_landing_wind.toml` (6 m/s at 10 m toward +y, 1 m/s / 0.5 m/s
   turbulence, 3 m/s gust during the landing burn, engine kept lit): all 20 flights land
   within the touchdown limits, within 5 m of the pad, apogee within 5 % (GDN-02).
3. The envelope edge: 9 m/s with turbulence 1.45 m/s and a 4.5 m/s gust; at least 90 % of
   20 flights within limits (20/20 measured after the Phase 8b turbulence fix). 12 m/s is
   beyond the envelope (0/20). The 9 m/s margin depends on the placeholder C_dc (see
   test_phase8_conditions.py and DECISIONS.md, condition C1.3).
"""

from __future__ import annotations

import subprocess
from pathlib import Path

import numpy as np
import pytest

from vtvl.telemetry import load_run


def _variant(repo_root: Path, tmp_path: Path, replace: dict[str, str]) -> Path:
    text = (repo_root / "config/scenarios/guided_landing_wind.toml").read_text()
    vehicle = (repo_root / "config/vehicles/h1.toml").as_posix()
    text = text.replace('vehicle_file = "../vehicles/h1.toml"', f'vehicle_file = "{vehicle}"')
    for a, b in replace.items():
        assert a in text, a
        text = text.replace(a, b)
    path = tmp_path / "wind.toml"
    path.write_text(text)
    return path


def _campaign(sim_exe: Path, scenario: Path, out: Path, n: int) -> np.ndarray:
    subprocess.run([str(sim_exe), str(scenario), "--monte-carlo", str(n), "--out", str(out)], check=True,
                   capture_output=True, text=True)
    return np.genfromtxt(out / "runs.csv", delimiter=",", names=True, dtype=None, encoding=None)


def test_logged_wind_is_the_profile_plus_the_gust(sim_exe, repo_root, tmp_path):
    path = _variant(repo_root, tmp_path, {"turbulence_sigma_horizontal_m_s = 1.0": "turbulence_sigma_horizontal_m_s = 0.0",
                                          "turbulence_sigma_vertical_m_s = 0.5": "turbulence_sigma_vertical_m_s = 0.0"})
    subprocess.run([str(sim_exe), str(path), "--out", str(tmp_path / "run")], check=True, capture_output=True,
                   text=True)
    _, d = load_run(tmp_path / "run")
    t, z = d["t_s"], d["z_m"]
    mean = 6.0 * (np.maximum(z, 1.0) / 10.0) ** 0.143
    assert np.max(np.abs(d["wind_y_m_s"] - mean)) < 1e-9
    # The gust is held over each 1 ms tick (value at the tick start), so compare at
    # the logged times with a 1 ms tolerance in time.
    in_gust = (t > 32.0) & (t < 35.0)
    gust = 1.5 * (1.0 - np.cos(2.0 * np.pi * (t - 32.0) / 3.0))
    assert np.max(np.abs(d["wind_x_m_s"][in_gust] - gust[in_gust])) < 0.01
    assert np.max(np.abs(d["wind_x_m_s"][~in_gust])) < 0.01
    assert np.max(np.abs(d["wind_z_m_s"])) == 0.0


@pytest.mark.slow  # 20 full flights
def test_landing_in_wind_campaign(sim_exe, repo_root, tmp_path):
    r = _campaign(sim_exe, repo_root / "config/scenarios/guided_landing_wind.toml", tmp_path / "mc", 20)
    for name in ("td_vertical_m_s", "td_horizontal_m_s", "td_tilt_deg", "td_rate_deg_s", "td_miss_m", "apogee_m"):
        print(f"{name}: mean {r[name].mean():.3f}, max {r[name].max():.3f}")
    assert set(r["termination"]) == {"landed"}
    assert np.all(r["td_within_limits"] == 1)
    assert np.all(r["td_miss_m"] < 5.0)
    assert np.all(np.abs(r["apogee_m"] - 500.0) <= 25.0)
    assert np.all(r["rejected_commands"] == 0)


@pytest.mark.slow  # 20 full flights
def test_wind_envelope_edge(sim_exe, repo_root, tmp_path):
    path = _variant(repo_root, tmp_path, {"reference_speed_m_s = 6.0 ": "reference_speed_m_s = 9.0 ",
                                          "turbulence_sigma_horizontal_m_s = 1.0": "turbulence_sigma_horizontal_m_s = 1.45",
                                          "gust_amplitude_m_s = 3.0": "gust_amplitude_m_s = 4.5"})
    r = _campaign(sim_exe, path, tmp_path / "mc", 20)
    ok = int(np.sum(r["td_within_limits"]))
    print(f"9 m/s: {ok}/20 within limits; miss max {r['td_miss_m'].max():.2f} m")
    assert ok >= 18

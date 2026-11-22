"""Phase 7b: guided landing on realistic sensors (model M-16; decisions P7-05 to P7-08).

1. Campaign (`guided_landing.toml`, 30 seeds: sensor noise, biases and alignment errors):
   every flight lands, within the touchdown limits (LND-01), within 3 m of the pad, with no
   rejected command, and with propellant to spare.
2. The true vehicle differs from the flight software's design data ([truth_dispersion]):
   drag x0.7 / x1.3, engine efficiency (Isp) x0.90 / x1.10, and both at once. Still landed
   within limits (the vertical integral absorbs the thrust error).
3. The run log: transitions in order, each with its guard; the touchdown block.
"""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

import numpy as np
import pytest

N_RUNS = 30


def _scenario_with(repo_root: Path, tmp_path: Path, extra: str) -> Path:
    text = (repo_root / "config/scenarios/guided_landing.toml").read_text()
    vehicle = (repo_root / "config/vehicles/h1.toml").as_posix()
    text = text.replace('vehicle_file = "../vehicles/h1.toml"', f'vehicle_file = "{vehicle}"') + extra
    path = tmp_path / "landing.toml"
    path.write_text(text)
    return path


@pytest.mark.slow  # 30 full flights
def test_landing_campaign(sim_exe, repo_root, tmp_path):
    out = tmp_path / "mc"
    subprocess.run([str(sim_exe), str(repo_root / "config/scenarios/guided_landing.toml"), "--monte-carlo",
                    str(N_RUNS), "--out", str(out)], check=True, capture_output=True, text=True)
    r = np.genfromtxt(out / "runs.csv", delimiter=",", names=True, dtype=None, encoding=None)
    assert r.size == N_RUNS
    for name in ("td_vertical_m_s", "td_horizontal_m_s", "td_tilt_deg", "td_rate_deg_s", "td_miss_m",
                 "usable_propellant_end_kg"):
        print(f"{name}: mean {r[name].mean():.3f}, max {r[name].max():.3f}, min {r[name].min():.3f}")
    assert set(r["termination"]) == {"landed"}
    assert np.all(r["td_within_limits"] == 1)
    assert np.all(r["td_bottomed"] == 0)
    assert np.all(r["rejected_commands"] == 0)
    assert np.all(r["td_miss_m"] < 3.0)
    assert np.all(r["usable_propellant_end_kg"] > 900.0)  # the landing never touched the reserve


@pytest.mark.parametrize("cd_scale,isp_scale", [(0.7, 1.0), (1.3, 1.0), (1.0, 0.90), (1.0, 1.10), (1.3, 0.90)])
def test_landing_with_model_errors(sim_exe, repo_root, tmp_path, cd_scale, isp_scale):
    path = _scenario_with(repo_root, tmp_path, f"\n[truth_dispersion]\ncd_scale = {cd_scale}\nisp_scale = {isp_scale}\n")
    subprocess.run([str(sim_exe), str(path), "--out", str(tmp_path / "run")], check=True, capture_output=True,
                   text=True)
    meta = json.loads((tmp_path / "run" / "run.json").read_text())
    td = meta["touchdown"]
    print(f"C_A x{cd_scale}, Isp x{isp_scale}: descent {td['vertical_speed_m_s']:.2f} m/s, horizontal "
          f"{td['horizontal_speed_m_s']:.2f} m/s, tilt {td['tilt_deg']:.2f} deg, miss {td['miss_distance_m']:.2f} m")
    assert meta["termination"] == "landed" and td["within_limits"]
    assert td["miss_distance_m"] < 3.0


def test_landing_log(sim_exe, repo_root, tmp_path):
    subprocess.run([str(sim_exe), str(repo_root / "config/scenarios/guided_landing.toml"), "--out", str(tmp_path)],
                   check=True, capture_output=True, text=True)
    meta = json.loads((tmp_path / "run.json").read_text())
    assert meta["truth_access"] is False
    names = [e["name"] for e in meta["events"] if e["name"].startswith("guidance ")]
    steps = [n.split(": ")[0].removeprefix("guidance ") for n in names]
    assert steps[-4:] == ["Coast -> Descent", "Descent -> LandingBurn", "LandingBurn -> TerminalDescent",
                          "TerminalDescent -> Landed"]
    assert "(ignition)" in names[-3] and "(cutoff)" in names[-1]
    td = meta["touchdown"]
    assert td["outcome"] == "landed" and td["within_limits"] and td["site_m"] == [0.0, 0.0]
    events = {e["name"]: e["t_s"] for e in meta["events"]}
    assert events["touchdown"] < events["leg_switch_closed"] < events["landed"]

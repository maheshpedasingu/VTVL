"""Phase 6c: hop guidance on realistic sensors (GDN-01, GDN-02; decision P6-11 to P6-13).

1. GDN-02: over a 30-run campaign (`guided_hop.toml`, seeds 1-30: sensor noise, biases
   and pad-alignment errors change) the TRUE apogee is within +/- 5 % of the 500 m target,
   every cutoff is taken on the predicted apogee, and no command is rejected.
2. Robustness: the true vehicle differs from the flight software's design data
   ([truth_dispersion]: drag coefficient x0.7 / x1.3, Isp x0.97 / x1.03). Still within 5 %.
3. GDN-01: the realistic run logs every transition, in order, each with its guard.
"""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

import numpy as np
import pytest

TARGET_M = 500.0
N_RUNS = 30


@pytest.mark.full  # 30 full flights
def test_campaign_apogee_within_five_percent(sim_exe, repo_root, tmp_path):
    out = tmp_path / "mc"
    subprocess.run([str(sim_exe), str(repo_root / "config/scenarios/guided_hop.toml"), "--monte-carlo",
                    str(N_RUNS), "--out", str(out)], check=True, capture_output=True, text=True)
    runs = np.genfromtxt(out / "runs.csv", delimiter=",", names=True, dtype=None, encoding=None)
    assert runs.size == N_RUNS
    err = (runs["apogee_m"] - TARGET_M) / TARGET_M
    print(f"apogee error: mean {100 * err.mean():+.3f} %, sd {100 * err.std(ddof=1):.3f} %, "
          f"range {100 * err.min():+.3f} .. {100 * err.max():+.3f} %")
    assert np.all(np.abs(err) <= 0.05)
    assert set(runs["cutoff_reason"]) == {"apogee"}
    assert np.all(runs["rejected_commands"] == 0)


@pytest.mark.parametrize("cd_scale,isp_scale", [(0.7, 1.0), (1.3, 1.0), (1.0, 0.97), (1.0, 1.03), (1.3, 0.97)])
def test_apogee_robust_to_model_errors(sim_exe, repo_root, tmp_path, cd_scale, isp_scale):
    text = (repo_root / "config/scenarios/guided_hop.toml").read_text()
    vehicle = (repo_root / "config/vehicles/h1.toml").as_posix()
    text = text.replace('vehicle_file = "../vehicles/h1.toml"', f'vehicle_file = "{vehicle}"')
    text += f"\n[truth_dispersion]\ncd_scale = {cd_scale}\nisp_scale = {isp_scale}\n"
    scenario = tmp_path / "dispersed.toml"
    scenario.write_text(text)
    subprocess.run([str(sim_exe), str(scenario), "--out", str(tmp_path / "run")], check=True, capture_output=True,
                   text=True)
    meta = json.loads((tmp_path / "run" / "run.json").read_text())
    err = (meta["apogee_m"] - TARGET_M) / TARGET_M
    print(f"C_A x{cd_scale}, Isp x{isp_scale}: apogee {meta['apogee_m']:.1f} m ({100 * err:+.2f} %)")
    assert abs(err) <= 0.05


def test_realistic_run_logs_every_transition_with_its_guard(sim_exe, repo_root, tmp_path):
    subprocess.run([str(sim_exe), str(repo_root / "config/scenarios/guided_hop.toml"), "--out", str(tmp_path)],
                   check=True, capture_output=True, text=True)
    meta = json.loads((tmp_path / "run.json").read_text())
    assert meta["truth_access"] is False
    names = [e["name"] for e in meta["events"] if e["name"].startswith("guidance ")]
    expected = ["PadHold -> Ignition", "Ignition -> VerticalRise", "VerticalRise -> PitchOver",
                "PitchOver -> PoweredAscent", "PoweredAscent -> Coast", "Coast -> Descent"]
    assert [n.split(": ")[0].removeprefix("guidance ") for n in names] == expected
    # Each guard states the measured value and the threshold it was compared with.
    assert all(">=" in n or "<" in n for n in names)
    times = [e["t_s"] for e in meta["events"] if e["name"].startswith("guidance ")]
    assert times == sorted(times)
    cutoff = [e for e in meta["events"] if e["name"] == "cutoff_command"]
    assert len(cutoff) == 1 and cutoff[0]["t_s"] == times[4]

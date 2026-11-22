"""Phase 8: conditions of acceptance of P8-01 to P8-04 (docs/DECISIONS.md).

SOFTWARE tests of the simulation's own consistency and of the guidance behaviour on the
placeholder vehicle. None of them validates the aerodynamic or engine model against a
real vehicle (condition G2): there is no data for that; the coefficients are placeholders.

1. Turbulence advances every 1 ms tick (regression: it was stepped only after a
   flameout, so it stayed at its first value for the whole flight in Phase 8a).
2. The turbulence depends only on the seed: the same seed with ideal and realistic
   sensors gives the same turbulence (its own random stream, M-17).
3. Propellant budget with the engine kept lit (C2.2-C2.7), calm air, realistic sensors:
   propellant recomputed from thrust and pressure matches the logged mass change; the
   throttle never goes below its minimum in flight; the vertical thrust in the lit
   coast is the minimum-throttle thrust; the extra propellant against the shutdown
   profile is about 122 kg (the Phase 8a figure was 125 kg); the reserve at touchdown.
4. Cross-flow drag coefficient sensitivity (C1.3): the 6 m/s case lands within limits
   with C_dc from 0.5x to 2x the placeholder.
"""

from __future__ import annotations

import subprocess
from pathlib import Path

import numpy as np
import pytest

from vtvl.flight_budget import analyse
from vtvl.telemetry import load_run

WIND = "config/scenarios/guided_landing_wind.toml"


def _variant(repo_root: Path, tmp_path: Path, name: str, replace: dict[str, str], cut_wind: bool = False,
             append: str = "") -> Path:
    text = (repo_root / WIND).read_text()
    vehicle = (repo_root / "config/vehicles/h1.toml").as_posix()
    text = text.replace('vehicle_file = "../vehicles/h1.toml"', f'vehicle_file = "{vehicle}"')
    for a, b in replace.items():
        assert a in text, a
        text = text.replace(a, b)
    if cut_wind:
        text = text[: text.index("[wind]")]
    path = tmp_path / f"{name}.toml"
    path.write_text(text + append)
    return path


def _run(sim_exe: Path, scenario: Path, out: Path) -> Path:
    subprocess.run([str(sim_exe), str(scenario), "--out", str(out)], check=True, capture_output=True, text=True)
    return out


TURBULENCE_ONLY = {"reference_speed_m_s = 6.0 ": "reference_speed_m_s = 0.0 ",
                   "gust_amplitude_m_s = 3.0": "gust_amplitude_m_s = 0.0",
                   "telemetry_period_ticks = 20": "telemetry_period_ticks = 1"}


def test_turbulence_advances_every_tick(sim_exe, repo_root, tmp_path):
    """Gauss-Markov increments over 1 ms have standard deviation
    sigma sqrt(1 - exp(-2 h / tau)) = 1.0 * sqrt(1 - exp(-0.001)) = 0.0316 m/s."""
    path = _variant(repo_root, tmp_path, "turb", TURBULENCE_ONLY)
    _, d = load_run(_run(sim_exe, path, tmp_path / "turb"))
    wx = d["wind_x_m_s"]
    steps = np.diff(wx)
    expected = 1.0 * np.sqrt(1.0 - np.exp(-2.0 * 1e-3 / 2.0))
    assert len(steps) > 40000
    assert abs(np.std(steps) / expected - 1.0) < 0.03
    assert 0.4 < np.std(wx) < 1.8  # about 27 correlation times: a loose bound on sigma = 1


def test_turbulence_depends_only_on_the_seed(sim_exe, repo_root, tmp_path):
    real = _variant(repo_root, tmp_path, "real", TURBULENCE_ONLY)
    ideal = _variant(repo_root, tmp_path, "ideal", {**TURBULENCE_ONLY, 'mode = "realistic"': 'mode = "ideal"',
                                                    "truth_access = false": "truth_access = true"})
    _, a = load_run(_run(sim_exe, real, tmp_path / "a"))
    _, b = load_run(_run(sim_exe, ideal, tmp_path / "b"))
    n = min(len(a), len(b)) - 1  # the last row is the end-of-run row
    assert np.array_equal(a["t_s"][:n], b["t_s"][:n])
    assert np.array_equal(a["wind_x_m_s"][:n], b["wind_x_m_s"][:n])  # no mean wind along x
    assert not np.array_equal(a["z_m"][:n], b["z_m"][:n])             # the flights differ


@pytest.mark.slow  # 6 full flights
def test_propellant_budget_engine_lit_vs_shutdown(sim_exe, repo_root, tmp_path):
    lit, off = [], []
    for seed in (1, 2, 3):
        for keep, store in (("true", lit), ("false", off)):
            path = _variant(repo_root, tmp_path, f"{keep}{seed}", {"seed = 1": f"seed = {seed}",
                                                                    "keep_engine_lit = true": f"keep_engine_lit = {keep}"},
                            cut_wind=True)
            b = analyse(_run(sim_exe, path, tmp_path / f"{keep}{seed}"))
            assert b.termination == "landed"
            # C2.3: the mass change is the integral of (T + p A_e) / (Isp g0) (50 Hz trapezoid).
            assert abs(b.propellant_used_kg - b.propellant_from_thrust_kg) < 1.5
            store.append(b)
    for b in lit:
        assert b.min_throttle_lit >= 0.4 - 1e-9                   # C2.2: never below the minimum in flight
        assert 0.99 <= b.vertical_thrust_ratio_min <= b.vertical_thrust_ratio_max <= 1.01  # C2.6: within 1 %
        assert b.usable_at_touchdown_kg >= 900.0                  # C2.4: the 900 kg reserve is still on board
        print(f"lit: used {b.propellant_used_kg:.1f} kg, at touchdown {b.usable_at_touchdown_kg:.1f} kg, "
              f"burn {b.burn_time_s:.1f} s, at minimum throttle {b.time_at_min_throttle_s:.1f} s, "
              f"vertical thrust {b.vertical_thrust_ratio_min:.4f}..{b.vertical_thrust_ratio_max:.4f}")
    extra = np.mean([b.propellant_used_kg for b in lit]) - np.mean([b.propellant_used_kg for b in off])
    print(f"extra propellant with the engine kept lit: {extra:.1f} kg")
    assert 110.0 < extra < 135.0  # C2.7: 121-124 kg measured; Phase 8a reported 125 kg


@pytest.mark.slow  # 40 full flights
@pytest.mark.parametrize("scale", ["0.5", "2.0"])
def test_crossflow_coefficient_sensitivity_6_m_s(sim_exe, repo_root, tmp_path, scale):
    """C1.3: the nominal 6 m/s case tolerates C_dc from 0.5x to 2x the 0.8 placeholder.
    (9 m/s does not: 20/20 at 1x, 13/20 at 1.5x, 0/20 at 2x; see DECISIONS.md.)"""
    path = _variant(repo_root, tmp_path, "cdc", {}, append=f"\n[truth_dispersion]\ncrossflow_scale = {scale}\n")
    subprocess.run([str(sim_exe), str(path), "--monte-carlo", "20", "--out", str(tmp_path / "mc")], check=True,
                   capture_output=True, text=True)
    r = np.genfromtxt(tmp_path / "mc" / "runs.csv", delimiter=",", names=True, dtype=None, encoding=None)
    print(f"C_dc x{scale}: {int(r['td_within_limits'].sum())}/20, miss max {r['td_miss_m'].max():.2f} m")
    assert np.all(r["td_within_limits"] == 1)
    assert np.all(r["td_miss_m"] < 5.0)

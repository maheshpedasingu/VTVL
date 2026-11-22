"""Phase 6b: attitude control (CTL-01, CTL-02, CTL-03; decision P6-07).

1. Stability margins of the linearised loop at five flight conditions: at least 6 dB of
   gain margin (both directions where the plant is unstable) and 30 deg of phase margin
   (CTL-02), with the closed-loop poles in the left half-plane.
2. The C++ closed loop (ideal sensor) against an independent Python model of the same loop
   at the flight-software rate: peak, time of peak and 90 % rise time of a 2 deg step.
3. The closed loop on realistic sensors (navigation in the loop): step followed, attitude
   held, no rejected commands.
4. A roll step flown with the RCS.
"""

from __future__ import annotations

import math
import subprocess
from pathlib import Path

import numpy as np
import pytest

from vtvl import control_model as cm
from vtvl import vehicle_h1
from vtvl.telemetry import load_run

DEG = math.pi / 180.0


@pytest.fixture(scope="module")
def cfg() -> dict:
    return vehicle_h1.load()


@pytest.mark.parametrize("cond", cm.CONDITIONS, ids=[c.name for c in cm.CONDITIONS])
def test_pitch_yaw_margins_meet_ctl02(cfg, cond):
    g = cm.margins(cm.axis_model(cfg, cond))
    print(f"{cond.name}: wc {g.crossover_rad_s:.2f} rad/s, PM {g.phase_margin_deg:.1f} deg, "
          f"GM {g.gain_margin_db:.1f} dB, lower GM {g.lower_gain_margin_db:.1f} dB")
    assert g.closed_loop_stable
    assert g.phase_margin_deg >= 30.0
    assert g.gain_margin_db >= 6.0
    assert g.lower_gain_margin_db >= 6.0


def test_roll_margins_meet_ctl02(cfg):
    g = cm.roll_margins(cfg)
    assert g.closed_loop_stable and g.phase_margin_deg >= 30.0 and g.gain_margin_db >= 6.0


def test_margin_calculation_on_a_known_loop():
    # Double integrator, PD, no delay, no lag: PM = atan(Kd wc / Kp) at |L| = 1, GM infinite.
    m = cm.AxisModel(kp=4.0, kd=2.0, b=1.0, kappa=1.0, a=0.0, d=0.0, tau_g=0.0, tau=0.0)
    g = cm.margins(m)
    wc = math.sqrt((4.0 + math.sqrt(16.0 + 4.0 * 16.0)) / 2.0)  # |Kd s + Kp| = w^2
    assert g.crossover_rad_s == pytest.approx(wc, rel=1e-3)
    assert g.phase_margin_deg == pytest.approx(math.degrees(math.atan2(2.0 * wc, 4.0)), abs=0.05)
    assert math.isinf(g.gain_margin_db)
    # An unstable plant: a gain reduction of more than Kp kappa / a destabilises it.
    m2 = cm.AxisModel(kp=4.0, kd=2.0, b=1.0, kappa=1.0, a=1.0, d=0.0, tau_g=0.0, tau=0.0)
    assert cm.margins(m2).lower_gain_margin_db == pytest.approx(20 * math.log10(4.0), abs=1e-9)
    assert np.all(cm.closed_loop_poles(m2, gain=0.3).real < 0)
    assert np.any(cm.closed_loop_poles(m2, gain=0.2).real > 0)


def _run(sim_exe: Path, scenario: Path, out: Path) -> tuple[dict, np.ndarray]:
    subprocess.run([str(sim_exe), str(scenario), "--out", str(out)], check=True, capture_output=True, text=True)
    return load_run(out)


def _body_attitude(d: np.ndarray) -> np.ndarray:
    """Rotation vector of the attitude relative to upright, body axes, per row."""
    up = np.array([math.cos(-math.pi / 4), 0.0, math.sin(-math.pi / 4), 0.0])  # (w, x, y, z), about y
    qc = up * np.array([1, -1, -1, -1])
    q = np.stack([d["qw"], d["qx"], d["qy"], d["qz"]], axis=1)
    w1, v1 = qc[0], qc[1:]
    w = w1 * q[:, 0] - q[:, 1:] @ v1
    v = w1 * q[:, 1:] + q[:, :1] * v1 + np.cross(v1, q[:, 1:])
    sgn = np.where(w < 0, -1.0, 1.0)
    w, v = w * sgn, v * sgn[:, None]
    s = np.linalg.norm(v, axis=1)
    ang = 2.0 * np.arctan2(s, w)
    with np.errstate(invalid="ignore", divide="ignore"):
        k = np.where(s > 1e-12, ang / s, 2.0)
    return v * k[:, None]


def _step_metrics(t: np.ndarray, y: np.ndarray, step: float) -> tuple[float, float, float]:
    i = int(np.argmax(y))
    j = int(np.argmax(y >= 0.9 * step))
    return y[i], t[i], t[j]


@pytest.fixture(scope="module")
def ideal_run(sim_exe, repo_root, tmp_path_factory):
    return _run(sim_exe, repo_root / "config/scenarios/attitude_step_ideal.toml",
                tmp_path_factory.mktemp("step_ideal"))


def test_cpp_step_matches_independent_python_loop(cfg, ideal_run):
    meta, d = ideal_run
    assert meta["truth_access"] is True and meta["rejected_commands"] == 0
    att = _body_attitude(d)
    m = (d["t_s"] >= 6.0) & (d["t_s"] < 8.0)
    k0 = int(np.argmax(m))
    cpp = _step_metrics(d["t_s"][m] - 6.0, att[m, 1], 2.0 * DEG)
    cond = cm.Condition("at the step", float(d["usable_propellant_kg"][k0]), 1.0,
                        float(d["dynamic_pressure_pa"][k0]), False, float(d["z_m"][k0]))
    t, th = cm.stepped_response(cfg, cond, 2.0 * DEG)
    py = _step_metrics(t, th, 2.0 * DEG)
    print(f"peak {math.degrees(cpp[0]):.4f} / {math.degrees(py[0]):.4f} deg, "
          f"t_peak {cpp[1]:.3f} / {py[1]:.3f} s, t90 {cpp[2]:.3f} / {py[2]:.3f} s")
    assert cpp[0] == pytest.approx(py[0], abs=0.01 * DEG)
    assert cpp[1] == pytest.approx(py[1], abs=0.03)
    assert cpp[2] == pytest.approx(py[2], abs=0.02)


def test_realistic_closed_loop_follows_the_step(sim_exe, repo_root, tmp_path):
    meta, d = _run(sim_exe, repo_root / "config/scenarios/attitude_step_realistic.toml", tmp_path)
    assert meta["truth_access"] is False and meta["rejected_commands"] == 0
    att = _body_attitude(d)
    t = d["t_s"]
    settled = (t >= 8.0) & (t < 10.0)
    hold = (t >= 12.0) & (t < 19.0)
    # Tolerances: the navigation tilt error (about 0.1 deg here) plus the aero trim error.
    assert np.all(np.abs(att[settled, 1] - 2.0 * DEG) < 0.3 * DEG)
    assert np.all(np.linalg.norm(att[hold, 1:], axis=1) < 0.3 * DEG)
    burn = (t >= 3.0) & (t < 19.0)
    assert np.max(np.abs(d["gimbal_pitch_actual_deg"][burn])) <= 6.0


def test_roll_step_with_rcs(sim_exe, repo_root, tmp_path):
    src = (repo_root / "config/scenarios/attitude_step_realistic.toml").read_text()
    vehicle = (repo_root / "config/vehicles/h1.toml").as_posix()
    text = (src.replace('vehicle_file = "../vehicles/h1.toml"', f'vehicle_file = "{vehicle}"')
               .replace('attitude_step_axis = "pitch"', 'attitude_step_axis = "roll"')
               .replace("attitude_step_deg = 2.0", "attitude_step_deg = 5.0"))
    scenario = tmp_path / "roll_step.toml"
    scenario.write_text(text)
    meta, d = _run(sim_exe, scenario, tmp_path / "out")
    assert meta["rejected_commands"] == 0
    t = d["t_s"]
    roll = _body_attitude(d)[:, 0]
    dead_band = cm.roll_dead_band_rad(vehicle_h1.load(), float(d["usable_propellant_kg"][-1]))
    on_step = (t >= 9.0) & (t < 10.0)
    after = (t >= 14.0) & (t < 19.0)
    # Within the dead band plus the navigation heading error (0.3 deg 1-sigma; 3 sigma used).
    assert np.all(np.abs(roll[on_step] - 5.0 * DEG) < dead_band + 0.9 * DEG)
    assert np.all(np.abs(roll[after]) < dead_band + 0.9 * DEG)
    used = d["rcs_gas_kg"][0] - d["rcs_gas_kg"][-1]
    assert 0.0 < used < 1.0  # it fired, and economically

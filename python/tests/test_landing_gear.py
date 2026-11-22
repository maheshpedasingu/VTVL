"""Phase 7a: legs and ground contact (model M-15; decisions P7-01 to P7-04).

1. The upright drop (`drop_test.toml`) against an independent one-degree-of-freedom
   solution: four identical legs, so the vertical motion obeys
       m z'' = -m g(z) + 4 N(d, z'),   d = max(0, -(z - h0)),   h0 = x_cm - x_foot
   with the same leg law, solved with SciPy's DOP853 (tight tolerances, split at the
   points where the force law changes form).
2. Variants built from the same file: sideways speed (friction stops it), a tilted
   touchdown that is survivable, one that tips over, and a drop hard enough to bottom
   out the legs. Each must end with the expected outcome and verdict.
"""

from __future__ import annotations

import json
import math
import subprocess
from pathlib import Path

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from vtvl import vehicle_h1
from vtvl.telemetry import load_run

G0 = 9.80665
R0 = 6356766.0


def _run(sim_exe: Path, scenario: Path, out: Path) -> tuple[dict, np.ndarray]:
    subprocess.run([str(sim_exe), str(scenario), "--out", str(out)], check=True, capture_output=True, text=True)
    return load_run(out)


def _variant(repo_root: Path, tmp_path: Path, replace: dict[str, str]) -> Path:
    text = (repo_root / "config/scenarios/drop_test.toml").read_text()
    vehicle = (repo_root / "config/vehicles/h1.toml").as_posix()
    text = text.replace('vehicle_file = "../vehicles/h1.toml"', f'vehicle_file = "{vehicle}"')
    for a, b in replace.items():
        assert a in text, a
        text = text.replace(a, b)
    path = tmp_path / "variant.toml"
    path.write_text(text)
    return path


def one_dof_reference(cfg: dict, propellant_kg: float, z0: float, vz0: float, t_end: float):
    legs = cfg["legs"]
    mp = vehicle_h1.mass_properties(cfg, propellant_kg)
    m, h0 = mp.mass_kg, mp.x_cm_m - legs["foot_x_m"]
    k, c, ramp = legs["stiffness_n_m"], legs["damping_n_s_m"], legs["damping_ramp_m"]
    stroke, kstop, n = legs["stroke_m"], legs["bump_stop_factor"], legs["count"]

    def leg_force(z: float, vz: float) -> float:
        d = -(z - h0)
        if d <= 0.0:
            return 0.0
        f = k * d + c * min(1.0, d / ramp) * (-vz)
        if d > stroke:
            f += kstop * k * (d - stroke)
        return max(0.0, f)

    def rhs(t, y):
        g = G0 * (R0 / (R0 + y[0])) ** 2
        return [y[1], -g + n * leg_force(y[0], y[1]) / m]

    # Event functions at every change of form of the force law, so that each
    # integration segment has a smooth right-hand side.
    def touch(t, y):
        return y[0] - h0

    def ramp_end(t, y):
        return -(y[0] - h0) - ramp

    def unload(t, y):
        d = -(y[0] - h0)
        return k * d + c * min(1.0, d / ramp) * (-y[1]) if d > 0 else 1.0

    events = [touch, ramp_end, unload]
    ts, zs = [], []
    t, y = 0.0, [z0, vz0]
    while t < t_end:
        sol = solve_ivp(rhs, (t, t_end), y, method="DOP853", rtol=1e-12, atol=1e-13, dense_output=True,
                        events=events)
        ts.append((t, sol.t[-1], sol.sol))
        t_new, y = float(sol.t[-1]), sol.y[:, -1]
        t = t_new + (1e-12 if sol.status == 1 else 0.0)
        if sol.status == 1:
            y = sol.sol(t)
    def sample(tt):
        for a, b, fn in ts:
            if a - 1e-12 <= tt <= b + 1e-12:
                return fn(min(max(tt, a), b))
        raise ValueError(tt)
    return sample, m, h0


def test_upright_drop_matches_one_dof_reference(sim_exe, repo_root, tmp_path):
    meta, d = _run(sim_exe, repo_root / "config/scenarios/drop_test.toml", tmp_path)
    cfg = vehicle_h1.load()
    ref, m, h0 = one_dof_reference(cfg, 1300.0, float(d["z_m"][0]), float(d["vz_m_s"][0]), float(d["t_s"][-1]))
    assert float(d["z_m"][0]) == pytest.approx(h0 + 0.05, abs=1e-12)  # feet start 5 cm up
    err_z = max(abs(z - ref(t)[0]) for t, z in zip(d["t_s"], d["z_m"]))
    err_v = max(abs(v - ref(t)[1]) for t, v in zip(d["t_s"], d["vz_m_s"]))
    print(f"max |z - ref| {err_z:.2e} m, max |vz - ref| {err_v:.2e} m/s")
    # RK4 is 4th order only where the force law is smooth; the kinks (first contact,
    # end of the damping ramp, unloading) reduce it to about 2nd order: 5 um at 1 ms,
    # 1.3 um at 0.5 ms (MATHEMATICAL_MODEL.md section 15).
    assert err_z < 1e-5
    assert err_v < 3e-4
    # Upright and symmetric: no rotation, no sideways motion.
    assert np.max(np.abs(d["x_m"])) < 1e-12 and np.max(np.abs(d["y_m"])) < 1e-12
    assert np.max(np.abs(d["wy_rad_s"])) < 1e-12
    # Settles at the static compression m g / (n k).
    k, n = cfg["legs"]["stiffness_n_m"], cfg["legs"]["count"]
    static = m * G0 / (n * k)
    assert h0 - float(d["z_m"][-1]) == pytest.approx(static, abs=1e-4)
    td = meta["touchdown"]
    assert meta["termination"] == "landed" and td["outcome"] == "landed" and td["within_limits"]
    assert td["max_leg_compression_m"] == pytest.approx(h0 - min(ref(t)[0] for t in d["t_s"]), abs=1e-5)


def test_sideways_touchdown_is_stopped_by_friction(sim_exe, repo_root, tmp_path):
    path = _variant(repo_root, tmp_path, {"velocity_m_s = [0.0, 0.0, -1.5]": "velocity_m_s = [0.8, 0.0, -1.5]"})
    meta, d = _run(sim_exe, path, tmp_path / "out")
    td = meta["touchdown"]
    assert meta["termination"] == "landed"
    assert td["horizontal_speed_m_s"] == pytest.approx(0.8, abs=1e-9)
    slide = float(d["x_m"][-1]) - td["position_m"][0]
    print(f"slide {slide:.3f} m, tilt {meta['final_tilt_deg']:.3f} deg")
    # The impact loads the legs to well above the weight, so friction stops the
    # slide in less than the Coulomb distance at weight, v^2 / (2 mu g) = 5.4 cm.
    assert 0.0 < slide < 0.8**2 / (2 * 0.6 * G0)
    assert abs(float(d["vx_m_s"][-1])) < 0.05
    assert meta["final_tilt_deg"] < 1.0


def test_tilted_touchdowns(sim_exe, repo_root, tmp_path):
    # 4 deg about body z (toward local x), drifting 0.5 m/s toward the tilt: survivable.
    q4 = [math.cos(math.radians(-90 + 4) / 2), 0.0, math.sin(math.radians(-90 + 4) / 2), 0.0]
    safe = _variant(repo_root, tmp_path, {
        "velocity_m_s = [0.0, 0.0, -1.5]": "velocity_m_s = [0.5, 0.0, -1.5]\nattitude_q_LB = " + json.dumps(q4)})
    meta, _ = _run(sim_exe, safe, tmp_path / "safe")
    assert meta["touchdown"]["tilt_deg"] == pytest.approx(4.0, abs=1e-9)
    assert meta["termination"] == "landed" and meta["touchdown"]["within_limits"]
    # 20 deg, sliding 3 m/s toward the tilt: it tips over.
    q20 = [math.cos(math.radians(-90 + 20) / 2), 0.0, math.sin(math.radians(-90 + 20) / 2), 0.0]
    bad = _variant(repo_root, tmp_path, {
        "velocity_m_s = [0.0, 0.0, -1.5]": "velocity_m_s = [3.0, 0.0, -1.5]\nattitude_q_LB = " + json.dumps(q20)})
    meta, _ = _run(sim_exe, bad, tmp_path / "bad")
    assert meta["termination"] == "tipped_over" and not meta["touchdown"]["within_limits"]


def test_drop_convergence_with_step(sim_exe, repo_root, tmp_path):
    """Halving the step reduces the error (it is discretisation, not a model mismatch)."""
    cfg = vehicle_h1.load()
    errs = []
    for tick in (1000, 500):
        path = _variant(repo_root, tmp_path, {"tick_us = 1000": f"tick_us = {tick}",
                                              "fsw_period_ticks = 10": f"fsw_period_ticks = {10000 // tick}"})
        _, d = _run(sim_exe, path, tmp_path / f"t{tick}")
        ref, _, _ = one_dof_reference(cfg, 1300.0, float(d["z_m"][0]), float(d["vz_m_s"][0]), float(d["t_s"][-1]))
        errs.append(max(abs(z - ref(t)[0]) for t, z in zip(d["t_s"], d["z_m"])))
    assert errs[1] < 0.4 * errs[0]


def test_hard_drop_strikes_the_nozzle(sim_exe, repo_root, tmp_path):
    """C4.1: a 10 m/s drop compresses the legs past the 0.2 m nozzle clearance (the
    nozzle exit is 0.2 m above the feet; the stroke is 0.35 m), so the nozzle strikes
    the pad before a leg bottoms out: a crash."""
    path = _variant(repo_root, tmp_path, {"velocity_m_s = [0.0, 0.0, -1.5]": "velocity_m_s = [0.0, 0.0, -10.0]"})
    meta, d = _run(sim_exe, path, tmp_path / "out")
    td = meta["touchdown"]
    assert meta["termination"] == "crashed" and td["outcome"] == "crashed"
    assert not td["within_limits"]
    # At the strike the CoM has come down by the nozzle clearance relative to the
    # uncompressed stance (upright, so the feet are compressed by exactly 0.2 m).
    cfg = vehicle_h1.load()
    x_cm = vehicle_h1.mass_properties(cfg, 1300.0).x_cm_m
    stance = x_cm - cfg["legs"]["foot_x_m"]
    assert abs((stance - float(d["z_m"][-1])) - 0.2) < 1e-6

"""DC-3a stage 2 (docs/specs/DC3A_STAGE2_PLAN_TRACKING.md, S2-06 c): a plan from `landing_opt.py`, flown by the C++
tracking law in Ideal mode (attitude = command) with zero gains, ends where the independent Python replay of the
same plan ends (1 m, 0.1 m/s). The plan starts from the synthetic descent test state (hypothetical)."""
import json
import subprocess
from dataclasses import replace

import numpy as np
import pytest

from conftest import require_exe
from vtvl import booster6dof as b6
from vtvl import landing_opt as L
from vtvl import rb_guided_study as G
from vtvl import recovery as rc


def _plan(tmp_path):
    b = replace(rc.booster_from_files(), landing_fraction=2 / 9, throttle_min=0.30)
    site, tol = rc.site_from_file(), rc.tolerance_from_file()
    y = rc.descent_test_state(site, b, height_m=1200.0, east_offset=150.0, v_east=-10.0, v_up=-200.0,
                              propellant=20000.0)[:7]
    up = rc.ecef_to_eci(rc.make_frames(site).tu, 0.0)
    md = L.booster_model(b, site, tol, up)
    p = L.plan_burn(md, 0.0, y, nodes=20)
    assert p.ok, p.message
    f = tmp_path / "plan.csv"
    L.write_plan(p, f)
    return b, site, tol, y, p, f


@pytest.mark.full  # one plan (about 30 s) and two C++ runs
def test_zero_gain_ideal_flight_matches_the_python_replay(tmp_path):
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    b, site, tol, y, p, f = _plan(tmp_path)
    t_end, y_end, _ = L.replay(b, p)
    args = rc.cpp_args(b, site, tol, 0.0, y) + G.body_act_args(b6.body_from_file(), b6.actuation_from_file())
    out = {}
    for gains in ((0.0, 0.0), L.GAINS):
        r = subprocess.run([str(exe), *args, "--guided6", "--landing-plan", str(f), "--landing-plan-gains",
                            repr(gains[0]), repr(gains[1]), "--landing-plan-ideal"], capture_output=True, text=True)
        out[gains] = json.loads(r.stdout)["recovery"]
    o = out[(0.0, 0.0)]
    x = np.array(o["x_end"])
    assert abs(o["t_end"] - t_end) < 1e-9
    assert np.linalg.norm(x[:3] - y_end[:3]) < 1.0
    assert np.linalg.norm(x[3:6] - y_end[3:6]) < 0.1
    assert all(g["pass"] for g in out[L.GAINS]["gate"])


def test_plan_file_round_trip(tmp_path):
    p = L.Plan(True, "", 10.0, 2.0, 2, np.arange(21.0).reshape(3, 7) + 1.0, np.ones((3, 3)))
    f = tmp_path / "p.csv"
    L.write_plan(p, f)
    rows = f.read_text().splitlines()
    assert rows[0] == "t,x,y,z,vx,vy,vz,m,Fx,Fy,Fz" and len(rows) == 4
    assert [float(v) for v in rows[2].split(",")] == [11.0, *range(8, 15), 1.0, 1.0, 1.0]

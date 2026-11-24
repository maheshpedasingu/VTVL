"""Phase 8d: the convex fuel-optimal landing (vtvl.pdg) and the 3-DoF comparison
(vtvl.landing_3dof). Research tools, not flight software; these tests check that they
compute what the research note (docs/research/TRAJECTORY_OPTIMIZATION_AND_MPC.md) says.
"""

from __future__ import annotations

import math
import subprocess

import numpy as np
import pytest

from vtvl import vehicle_h1
from vtvl.landing_3dof import CurrentLaw, Disturbance, MpcLaw, Plant, fly
from vtvl.pdg import Problem, cone_directions, replay, solve, solve_fixed_tf, vertical_bang_bang
from vtvl.pdg_evaluation import engine_from_vehicle, landing_from_run, thrust_rate_max


@pytest.fixture(scope="module")
def eng():
    return engine_from_vehicle()


def vertical(eng, h0=400.0, v0=-40.0, **kw):
    return Problem(np.array([0.0, 0.0, h0]), np.array([0.0, 0.0, v0]), 2900.0, eng, np.zeros(3), np.zeros(3), 1620.0,
                   **kw)


def test_cone_directions_cover_the_cap():
    """Every direction within the tilt limit is within 2.2 deg of a facet normal, so the
    outer polyhedral approximation lets |u| exceed sigma by at most 1/cos(2.2 deg) - 1."""
    dirs = cone_directions(math.radians(15.0))
    rng = np.random.default_rng(1)
    worst = 0.0
    for _ in range(20000):
        tilt = math.radians(15.0) * math.sqrt(rng.uniform())
        az = rng.uniform(0.0, 2.0 * math.pi)
        u = np.array([math.sin(tilt) * math.cos(az), math.sin(tilt) * math.sin(az), math.cos(tilt)])
        worst = max(worst, math.degrees(math.acos(min(1.0, float(np.max(dirs @ u))))))
    assert worst < 2.2


@pytest.mark.full  # 3 golden-section searches
def test_matches_the_one_switch_optimum(eng):
    """1-D vertical landing, engine always on: minimum then maximum thrust (one switch)
    is optimal. The LP reproduces its propellant within its documented approximation
    (0.1 %), and its thrust profile has the single switch."""
    for h0, v0 in ((400.0, -40.0), (200.0, -20.0)):
        ref = vertical_bang_bang(h0, v0, 2900.0, eng)
        assert max(map(abs, ref["residual"])) < 1e-6
        s = solve(vertical(eng, h0, v0), n=40, tol_s=0.01)
        assert abs(s.fuel_kg / ref["fuel_kg"] - 1.0) < 1.5e-3
        thrust = np.linalg.norm(s.u, axis=1) * 0.5 * (s.m[:-1] + s.m[1:])
        on_max = thrust > 0.5 * (eng.t_min + eng.t_max)
        switches = int(np.sum(on_max[1:] != on_max[:-1]))
        assert switches == 1 and not on_max[0] and on_max[-1]
        assert abs(s.tf - ref["tf"]) < 0.1


def test_plan_flies_and_constraints_hold(eng):
    """A 3-D plan: the relaxation is tight (|u| = sigma), the cone approximation adds
    < 0.2 %, the thrust stays within its bounds and its rate limit, and the plan flown
    open loop on the point mass lands on the target."""
    p = Problem(np.array([60.0, -5.0, 450.0]), np.array([4.5, -0.2, -30.0]), 2930.0, eng, np.array([0.0, 0.0, 4.5]),
                np.array([0.0, 0.0, -0.8]), 1640.0, thrust_rate_max=thrust_rate_max(), thrust_initial=eng.t_min)
    s = solve_fixed_tf(p, 16.0, 40)
    assert s is not None
    assert s.max_cone_excess < 2e-3 and s.max_slack_gap < 1e-3
    thrust = np.linalg.norm(s.u, axis=1) * 0.5 * (s.m[:-1] + s.m[1:])
    assert thrust.min() > eng.t_min * (1 - 2e-3) and thrust.max() < eng.t_max * (1 + 2e-3)
    # The rate limit is imposed with the reference mass of the previous iteration
    # (converged to 0.1 % of m0), so it holds to 0.5 % in the true mass.
    dt = s.tf / len(s.u)
    assert np.max(np.abs(np.diff(thrust))) <= p.thrust_rate_max * dt * 1.005
    assert abs(thrust[0] - eng.t_min) <= p.thrust_rate_max * dt * 1.005
    tilt = np.degrees(np.arctan2(np.hypot(s.u[:, 0], s.u[:, 1]), s.u[:, 2]))
    assert tilt.max() < 15.0 + 0.01
    fl = replay(p, s)
    assert np.linalg.norm(fl["r"] - p.r_f) < 0.05 and np.linalg.norm(fl["v"] - p.v_f) < 0.05
    assert abs(fl["fuel_kg"] / s.fuel_kg - 1.0) < 2e-3


def test_soft_terminal_equals_hard_when_feasible(eng):
    p = vertical(eng)
    hard = solve_fixed_tf(p, 11.0, 30)
    p.soft_terminal_weight = 1.0
    soft = solve_fixed_tf(p, 11.0, 30)
    assert abs(soft.fuel_kg - hard.fuel_kg) < 0.01
    assert np.linalg.norm(soft.r[-1]) < 1e-6 and np.linalg.norm(soft.v[-1]) < 1e-6
    # Infeasible with the hard condition (too short), still solvable soft: it misses.
    assert solve_fixed_tf(vertical(eng), 3.0, 20) is None
    p.soft_terminal_weight = 1.0
    miss = solve_fixed_tf(p, 3.0, 20)
    assert miss is not None and np.linalg.norm(miss.v[-1]) > 1.0


@pytest.mark.full  # 1 C++ flight + 3-DoF flights with MPC re-planning
def test_replica_matches_the_cpp_simulation_and_mpc_lands(sim_exe, repo_root, tmp_path):
    """The 3-DoF replica of the current landing law uses the same propellant as the C++
    6-DoF flight from the same apogee state (within 1 %) and touches down at the same
    time (0.1 s); the MPC lands within limits from the same state.

    The MPC's propellant is NOT asserted against the current law's: it depends on the
    LP solver's numerics (274.3 kg on Linux with SciPy 1.18.1, 293.6 kg on Windows, against
    282.2 kg for the current law), which is itself a finding (research note, section 5.2)."""
    subprocess.run([str(sim_exe), str(repo_root / "config/scenarios/guided_landing.toml"), "--out", str(tmp_path)],
                   check=True, capture_output=True, text=True)
    run = landing_from_run(tmp_path)
    veh = vehicle_h1.load()
    cur = fly(CurrentLaw(veh), Plant(run.r, run.v, run.m, Disturbance(), veh))
    assert cur.within_limits
    assert abs(cur.fuel_kg / run.fuel_apogee_to_touchdown - 1.0) < 0.01
    import json
    meta = json.loads((tmp_path / "run.json").read_text())
    t_td = meta["touchdown"]["t_s"] - run.t_apogee
    assert abs(cur.t_touchdown - t_td) < 0.1
    # MPC: the plan from apogee (coast 5.5 s, 11.73 s burn to the 5 m gate, measured
    # with vtvl.pdg_evaluation.optimal_from_apogee, 10 deg plan tilt, 90 % cap).
    e = veh["engine"]
    lead = e["ignition_delay_s"] + e["throttle_min"] / e["throttle_slew_rate_per_s"]
    mpc = fly(MpcLaw(veh, 5.5 - lead, 11.73), Plant(run.r, run.v, run.m, Disturbance(), veh))
    assert mpc.within_limits
    assert abs(mpc.fuel_kg / cur.fuel_kg - 1.0) < 0.10

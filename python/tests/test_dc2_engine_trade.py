"""DC-2: the landing-engine trade driver (python/vtvl/dc2_engine_trade.py; spec DC2-07)."""
from concurrent.futures import ThreadPoolExecutor

import pytest

from conftest import require_exe
from vtvl import dc2_engine_trade as d
from vtvl import rb_guided_study as G
from vtvl import recovery as rc
from vtvl.resize_restage import booster_for

F = 39_659_531.56   # liftoff-rated thrust of the baseline (DC2-01)


def test_engine_model_thrust_is_n_ninths_and_minimum_is_throttle_times_that():
    for n in range(1, 10):
        full, low = d.landing_thrust(n, 0.30, F)
        assert full == pytest.approx(n / 9 * F, rel=1e-15)
        assert low == pytest.approx(0.30 * n / 9 * F, rel=1e-15)
    assert d.landing_fraction(1) == pytest.approx(0.1111111111111111)


@pytest.mark.parametrize("n", [0, 10, -1, 1.0, 2.5, True, None])
def test_engine_count_outside_1_to_9_is_rejected(n):
    with pytest.raises(ValueError):
        d.landing_fraction(n)


@pytest.mark.parametrize("t", [0.0, -0.1, 1.0001, float("nan"), float("inf"), None])
def test_minimum_throttle_outside_0_1_is_rejected(t):
    with pytest.raises(ValueError):
        d.check_throttle(t)


def test_grid_is_the_approved_grid_plus_the_reference():
    cs = d.cases()
    assert cs[0] == {"case": "reference", "engines": None, "landing_fraction": 0.10, "throttle_min": 0.40}
    grid = cs[1:]
    assert len(grid) == 9 and d.ENGINES == 9
    assert {(c["engines"], c["throttle_min"]) for c in grid} == {(n, t) for n in (1, 2, 3) for t in (0.40, 0.30, 0.20)}
    assert [c["case"] for c in grid[:3]] == ["N1_t0.40", "N1_t0.30", "N1_t0.20"]
    assert len({c["case"] for c in cs}) == 10


def test_labels_say_placeholder_h2_and_not_capture():
    assert "UNRESOLVED" in d.LABEL and "60 kPa" in d.LABEL and "not capture" in d.LABEL and "E3" in d.LABEL


def test_blockers_follow_flight_order_and_gate_only_when_feasible():
    q_over = {"outcome": "GROUND_IMPACT", "feasible": False, "entry_status": "INFEASIBLE",
              "reason": "reached the ground before the gate time", "flown": {"peak_q": 61.2e3}}
    assert d.blockers(q_over) == ["entry q", "landing timing"]
    timing = {**q_over, "entry_status": "COMPLETE", "flown": {"peak_q": 59.9e3}}
    assert d.blockers(timing) == ["landing timing"]
    assert d.blockers({"outcome": "PROPELLANT_DEPLETED", "feasible": False, "entry_status": "NOT_FLOWN",
                       "reason": "propellant ran out during the boostback"}) == ["propellant (boostback)"]
    assert d.blockers({"outcome": "PROPELLANT_DEPLETED", "feasible": False, "entry_status": "DEPLETED",
                       "reason": "propellant ran out during the entry burn"}) == ["propellant (entry burn)"]
    assert d.blockers({"outcome": "GATE_REACHED", "feasible": True}) == []
    # a run that is over q is never counted as reaching the gate, even if the gate box were met
    assert d.blockers({**q_over, "outcome": "GATE_REACHED"}) != []
    assert d.blockers({**q_over, "outcome": "GATE_MISSED", "reason": "approach gate missed: horizontal position error"}) \
        == ["entry q", "gate box"]
    assert d.blockers({"outcome": "ERROR"}) == ["error"]


def test_derived_thrust_to_weight_and_propellant_after_entry():
    b = rc.Booster(dry=200e3, isp_sl=330, isp_vac=350, liftoff_rated_thrust=F, boostback_fraction=0.3,
                   landing_fraction=1 / 9, entry_fraction=0.3, throttle_min=0.20, throttle_max=1.0,
                   max_accel_g=4, turn_rate_deg=10, cd=1, diameter=9, nose_radius=4.5)
    o = {"feasible": False, "propellant": {"start_kg": 150e3, "entry_kg": 100e3, "left_kg": 10e3},
         "entry_status": "INFEASIBLE", "reason": "entry burn: landing reserve reached before the predicted peaks"}
    m = d.metrics(o, b)
    assert m["tw_min_dry"] == pytest.approx(0.20 * F / 9 / (200e3 * rc.G0))
    assert m["hover_possible_dry"] is (m["tw_min_dry"] <= 1.0)
    assert m["tw_min_end"] == pytest.approx(0.20 * F / 9 / (210e3 * rc.G0))
    assert m["tw_min_gate"] is None          # gate not reached: no gate mass
    assert m["propellant_after_entry_kg"] == 50e3 and "stopped_on_reserve" not in m
    assert d.metrics(o, b, "launch")["propellant_after_entry_kg"] is None   # boostback propellant not output


@pytest.mark.full
def test_reference_reproduces_rb_c_part2_and_is_deterministic():
    """The current values (fraction 0.10, minimum 0.40), flown with RB-c's glide (--glide6-original: RB-c part 2 was
    flown before G-A1/G-A2, adopted 2026-12-06), reproduce RB-c part 2 (baseline downrange, H2, entry fraction 0.30:
    ground impact, entry infeasible, peak q 125,354.08 Pa), and two runs agree exactly."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    v = G.vehicles(exe, [])["baseline"]
    ref = d.cases()[0]
    with ThreadPoolExecutor(2) as pool:
        a, b = pool.map(lambda _: d.run_one(exe, v, "downrange", ref, ("--glide6-original",)), range(2))
    assert a == b
    assert a["outcome"] == "GROUND_IMPACT" and a["entry_status"] == "INFEASIBLE" and not a["feasible"]
    assert a["flown"]["peak_q"] == pytest.approx(125354.08119691943, rel=1e-6)
    bo = d.booster(v, "downrange", ref)
    assert bo.landing_fraction == 0.10 and bo.throttle_min == 0.40
    assert booster_for(v[2], G.SITES["downrange"]).landing_fraction == pytest.approx(0.10)

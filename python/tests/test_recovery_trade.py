"""P21 trade study: the bisection (fast, no programs run)."""
from vtvl.recovery_trade import bisect_requirement, scan_requirement


def _ev(threshold, bad=()):
    def f(p):
        ok = p >= threshold and not any(lo <= p < hi for lo, hi in bad)
        return ok, {}
    return f


def test_finds_the_threshold_to_tolerance():
    r = bisect_requirement(_ev(333e3), 99e3, 700e3, 5e3)
    assert 333e3 <= r["required_kg"] <= 338e3 and r["monotone"]
    assert r["points"][0]["propellant_kg"] == 700e3 and r["points"][1]["propellant_kg"] == 99e3


def test_none_up_to_the_maximum_is_reported():
    r = bisect_requirement(_ev(1e9), 99e3, 700e3, 5e3)
    assert r["required_kg"] is None and r["result"] == "none up to 700 t" and len(r["points"]) == 1


def test_already_feasible_at_the_start():
    r = bisect_requirement(_ev(0.0), 99e3, 700e3, 5e3)
    assert r["required_kg"] == 99e3 and len(r["points"]) == 2


def test_non_monotone_is_flagged():
    # feasible from 200 t, except an infeasible band around 450 t: a check point above the threshold
    # (threshold + (700 - threshold) / 2, about 450 t) lands in it
    r = bisect_requirement(_ev(200e3, bad=((440e3, 460e3),)), 99e3, 700e3, 5e3)
    assert not r["monotone"]


def test_monotone_case_has_two_checks_above():
    r = bisect_requirement(_ev(333e3), 99e3, 700e3, 5e3)
    above = [p for p in r["points"] if p["propellant_kg"] > r["required_kg"] and p["propellant_kg"] < 700e3]
    assert len(above) >= 2 and all(p["feasible"] for p in above)


GRID = (99.3e3, 150e3, 200e3, 250e3, 300e3, 350e3, 400e3, 500e3)


def _band(lo, hi):
    return lambda p: (lo <= p <= hi, {})


def test_scan_finds_a_band_and_refines_its_lower_edge():
    r = scan_requirement(_band(212e3, 380e3), GRID, 5e3)
    assert 212e3 <= r["required_kg"] <= 217e3
    assert r["bands"] == [(250e3, 350e3)] and r["monotone"] is False  # infeasible again at 400 t


def test_scan_reports_none_on_the_grid():
    r = scan_requirement(_band(1e9, 2e9), GRID, 5e3)
    assert r["required_kg"] is None and r["result"].startswith("none on the grid") and len(r["points"]) == len(GRID)


def test_scan_feasible_at_the_reserve_needs_no_refinement():
    r = scan_requirement(_band(0, 1e9), GRID, 5e3)
    assert r["required_kg"] == 99.3e3 and r["monotone"] is True and len(r["points"]) == len(GRID)

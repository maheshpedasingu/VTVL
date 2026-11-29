"""Phase RB-c part 2: the study driver (python/vtvl/rb_guided_study.py)."""
from vtvl import rb_guided_study as s


def test_grid_is_the_p21_grid_and_h2_is_marked():
    assert s.Q_LIMITS == (60e3, 80e3, 100e3, 120e3)
    assert s.ENTRY_FRACTIONS == (0.30, 0.50, 0.70)
    assert s.H2_Q_LIMIT == 60e3 and "outside H2" in s.LABEL and "not capture" in s.LABEL


def test_sensitivity_changes_one_placeholder_at_a_time():
    for name, change in s.SENSITIVITY.items():
        assert len(change) == 1, name


def test_summary_marks_only_feasible_runs_as_gate():
    base = {"outcome": "GATE_REACHED", "entry_status": "COMPLETE", "flown": {"peak_q": 59e3}}
    assert s.summary({**base, "feasible": True}).startswith("**GATE**")
    assert not s.summary({**base, "feasible": False, "entry_status": "INFEASIBLE"}).startswith("**GATE**")
    assert s.summary({"outcome": "ERROR"}) == "error"

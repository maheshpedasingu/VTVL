"""Phase RA (docs/specs/RA_RESIZE_RESTAGE.md): RA-10 verification of the re-sizing study."""
from pathlib import Path

import pytest

from vtvl import resize_restage as ra
from vtvl import sizing

ROOT = Path(__file__).resolve().parents[2]


def test_default_sizing_file_is_unchanged():
    # RA-10 regression: today's parameters reproduce the validated baseline byte for byte.
    assert sizing.to_toml() == (ROOT / "config" / "vehicles" / "expansion_sized.toml").read_text(encoding="utf-8")


def test_optimum_split_given_explicitly_reproduces_the_baseline():
    a = sizing.Assumptions()
    assert sizing.to_toml(a, sizing.optimal_vehicle(a).booster.dv_ascent) == sizing.to_toml(a)


@pytest.mark.parametrize("reserve", [1400.0, 2600.0, 3800.0])
@pytest.mark.parametrize("offset", [0.0, 750.0])
def test_reserve_gives_the_dv_asked_for(reserve, offset):
    # RA-10: the rocket equation, written independently of size_stage, recovers the reserve dv.
    a = sizing.Assumptions(booster_reserve_vac_dv=reserve)
    try:
        v = sizing.size_vehicle(a, sizing.optimal_vehicle(a).booster.dv_ascent - offset)
    except sizing.InfeasibleStage:
        pytest.skip("this candidate cannot be sized (reported as SIZING_INFEASIBLE by the study)")
    assert abs(ra.reserve_dv_check(v.booster.dry, v.booster.reserve, a)) < 1e-6


def test_earlier_staging_moves_dv_to_the_spacecraft():
    a = sizing.Assumptions()
    opt = sizing.optimal_vehicle(a)
    v = sizing.size_vehicle(a, opt.booster.dv_ascent - 500.0)
    assert v.ship.dv_ascent == pytest.approx(opt.ship.dv_ascent + 500.0)
    assert v.liftoff_mass > opt.liftoff_mass      # off the optimum costs mass, reported not hidden


def test_grid_is_the_approved_one():
    assert ra.RESERVES == tuple(1400.0 + 400.0 * k for k in range(9))
    assert ra.OFFSETS == tuple(250.0 * k for k in range(7))


def test_report_marks_every_status():
    rows = [{"reserve_vac_dv_mps": 1400.0, "staging_offset_mps": 0.0, "status": "RECOVERY_INFEASIBLE",
             "liftoff_kg": 2.0e6, "recovery": {}},
            {"reserve_vac_dv_mps": 1400.0, "staging_offset_mps": 250.0, "status": "SIZING_INFEASIBLE", "reason": "x"}]
    text = ra.report(rows, 2.0e6)
    assert "no return ×1.00" in text and "size ✗" in text


def test_loss_allowance_rule_never_goes_below_s04():
    # RA-I1: the pad is the baseline's own (S-04 allowance minus its flown losses); never below S-04.
    assert ra.BASE_LOSSES == 1600.0
    assert ra.LOSS_PAD == pytest.approx(1600.0 - 1488.416)
    assert max(ra.BASE_LOSSES, 1400.0 + ra.LOSS_PAD) == ra.BASE_LOSSES

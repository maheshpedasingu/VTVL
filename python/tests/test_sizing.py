"""Phase 17: the vehicle sizing tool (decision E3, assumptions S-01 to S-04)."""
from __future__ import annotations

import math
import tomllib
from dataclasses import replace
from pathlib import Path

import pytest

from vtvl import sizing

A = sizing.Assumptions()
G0 = 9.80665


@pytest.fixture(scope="module")
def vehicle():
    return sizing.optimal_vehicle(A)


def test_ideal_velocity_to_orbit():
    # Circular speed at 200 km minus the Earth's rotation at 28.5 deg, plus 1.6 km/s of losses.
    v_circ = math.sqrt(3.986004418e14 / (6378137.0 + 200e3))   # 7784.3 m/s
    v_rot = 7.292115e-5 * 6378137.0 * math.cos(math.radians(28.5))  # 408.6 m/s
    assert A.dv_to_orbit == pytest.approx(v_circ - v_rot + 1600.0, abs=1e-9)
    assert A.dv_to_orbit == pytest.approx(8975.5, abs=0.1)


def test_each_stage_delivers_its_velocity_by_the_rocket_equation(vehicle):
    # Fly the sized masses back through the rocket equation.
    v = vehicle
    m0 = v.liftoff_mass
    b_burnout = m0 - (v.booster.propellant - v.booster.reserve)
    assert A.booster_isp_ascent * G0 * math.log(m0 / b_burnout) == pytest.approx(v.booster.dv_ascent, rel=1e-12)
    # Reserve burns in order, the stage dry: boost-back and entry at vacuum Isp, then landing at
    # sea-level Isp (P17-02).
    m = v.booster.dry + v.booster.reserve
    m_after_vac = m / math.exp(1400.0 / (340.0 * G0))
    assert m_after_vac / math.exp(400.0 / (311.0 * G0)) == pytest.approx(v.booster.dry, rel=1e-12)
    s0 = A.payload + v.ship.gross
    s_burnout = s0 - (v.ship.propellant - v.ship.reserve)
    assert A.ship_isp_vac * G0 * math.log(s0 / s_burnout) == pytest.approx(v.ship.dv_ascent, rel=1e-12)
    m = v.ship.dry + v.ship.reserve
    assert m / math.exp(50.0 / (375.0 * G0)) / math.exp(150.0 / (330.0 * G0)) == \
        pytest.approx(v.ship.dry, rel=1e-12)
    assert v.booster.dv_ascent + v.ship.dv_ascent == pytest.approx(A.dv_to_orbit, rel=1e-12)
    # Structural fractions as assumed.
    assert v.booster.dry / v.booster.gross == pytest.approx(A.booster_eps, rel=1e-12)
    assert v.ship.dry / v.ship.gross == pytest.approx(A.ship_eps, rel=1e-12)


def test_the_split_minimises_liftoff_mass(vehicle):
    best = vehicle.liftoff_mass
    for d in (-100.0, -10.0, 10.0, 100.0):
        assert sizing.size_vehicle(A, vehicle.booster.dv_ascent + d).liftoff_mass > best
    # Flat at the optimum: a 1 m/s shift changes the mass by less than 1 kg.
    assert abs(sizing.size_vehicle(A, vehicle.booster.dv_ascent + 1.0).liftoff_mass - best) < 1.0


def test_everything_scales_with_payload(vehicle):
    # The rocket equation is linear in the payload: twice the payload, twice every mass (and the
    # same split).
    v2 = sizing.optimal_vehicle(replace(A, payload=2 * A.payload))
    assert v2.liftoff_mass == pytest.approx(2 * vehicle.liftoff_mass, rel=1e-6)
    assert v2.booster.dv_ascent == pytest.approx(vehicle.booster.dv_ascent, abs=0.05)


def test_infeasible_structures_are_refused():
    with pytest.raises(sizing.InfeasibleStage):
        sizing.optimal_vehicle(replace(A, ship_eps=0.45, booster_eps=0.45))
    with pytest.raises(sizing.InfeasibleStage):
        sizing.size_stage(1.0, 9000.0, 300.0, 0.2)


def test_sensitivities_have_the_physical_sign():
    s = sizing.sensitivities(A)
    lo_hi = {k: (rows[0][1], rows[1][1]) for k, rows in s.items()}
    for better_when_higher in ("booster_isp_sl", "booster_isp_vac", "ship_isp_vac", "ship_isp_sl"):
        assert lo_hi[better_when_higher][1] < lo_hi[better_when_higher][0]
    for worse_when_higher in ("payload", "booster_eps", "ship_eps", "booster_reserve_vac_dv", "booster_reserve_sl_dv",
                               "ship_reserve_vac_dv", "ship_reserve_sl_dv", "losses"):
        assert lo_hi[worse_when_higher][1] > lo_hi[worse_when_higher][0]


def test_lunar_propellant_reproduces_the_part1_table():
    # Part 1 section 3.2 (as corrected 2026-11-24): mass ratio 2.45 (3.3 km/s) and 3.89
    # (5.0 km/s) at Isp 375 s. This test found the first version's P4 row (3.92 / 175 / 292 /
    # 437 t) slightly high.
    assert math.exp(3300 / (375 * G0)) == pytest.approx(2.45, abs=0.005)
    assert math.exp(5000 / (375 * G0)) == pytest.approx(3.89, abs=0.005)
    for dry, p3, p4 in ((60e3, 87, 174), (100e3, 145, 289), (150e3, 218, 434)):
        assert sizing.lunar_propellant(dry, 3300, 375) / 1e3 == pytest.approx(p3, abs=0.5)
        assert sizing.lunar_propellant(dry, 5000, 375) / 1e3 == pytest.approx(p4, abs=0.5)


def test_propellant_left_in_leo_and_tanker_count(vehicle):
    v = vehicle
    for mp in (0.0, 10e3, 20e3):
        c = sizing.lunar_case(v, "P3 free-return flyby", mp)
        # The ascent with the mission payload uses exactly what the tanks held minus what is left.
        m0 = v.ship.dry + mp + v.ship.propellant
        mb = v.ship.dry + mp + c.arrives_with
        assert A.ship_isp_vac * G0 * math.log(m0 / mb) == pytest.approx(v.ship.dv_ascent, rel=1e-12)
        assert c.tanker_flights == math.ceil(max(0.0, c.propellant_needed - c.arrives_with) / A.payload - 1e-12)
        assert c.fits_tanks
    # P3 with no payload is just within one launch; with 10 t it needs a tanker (measured margin 0.5 t).
    assert sizing.lunar_case(v, "P3 free-return flyby", 0.0).tanker_flights == 0
    assert sizing.lunar_case(v, "P3 free-return flyby", 10e3).tanker_flights == 1
    assert sizing.lunar_case(v, "P4 lunar orbit and return", 10e3).tanker_flights == 2


def test_vehicle_file_is_generated_and_matches(vehicle, tmp_path):
    text = sizing.to_toml(A)
    data = tomllib.loads(text)
    assert data["spacecraft"]["dry_kg"] == pytest.approx(vehicle.ship.dry, abs=1e-6)
    assert data["stack"]["liftoff_kg"] == pytest.approx(vehicle.liftoff_mass, abs=1e-6)
    assert data["assumptions"]["ship_eps"] == A.ship_eps
    # The committed file is exactly what the tool writes now (no hand edits, no stale copy).
    committed = Path(__file__).resolve().parents[2] / "config" / "vehicles" / "expansion_sized.toml"
    assert committed.read_text(encoding="utf-8") == text, "rerun: python -m vtvl.sizing --write " + str(committed)


def test_isp_follows_ambient_pressure():
    # P17-01: fixed nozzle, F = F_vac - p A_e: vacuum Isp in vacuum, sea-level Isp at 101325 Pa,
    # linear in between.
    assert sizing.isp_at_pressure(311.0, 340.0, 0.0) == 340.0
    assert sizing.isp_at_pressure(311.0, 340.0, 101325.0) == pytest.approx(311.0, abs=1e-12)
    assert sizing.isp_at_pressure(311.0, 340.0, 101325.0 / 2) == pytest.approx(325.5, abs=1e-12)
    # The sizing mean is the Isp at half sea-level pressure: labelled a preliminary approximation.
    assert A.booster_isp_ascent == pytest.approx(325.5)
    assert "PRELIMINARY SIZING APPROXIMATION" in sizing.report(A)


def test_every_reserve_burn_states_its_condition_and_isp():
    # P17-02: landing burns near sea level at sea-level Isp; vacuum burns at vacuum Isp.
    burns = {(s, b.name): b for s, bs in (("booster", A.booster_reserve_burns), ("ship", A.ship_reserve_burns))
             for b in bs}
    assert burns["booster", "landing"].isp == A.booster_isp_sl
    assert burns["ship", "landing"].isp == A.ship_isp_sl
    assert burns["booster", "boost-back and entry"].isp == A.booster_isp_vac
    assert burns["ship", "deorbit"].isp == A.ship_isp_vac
    for b in burns.values():
        assert ("sea level" in b.condition) == (b.isp in (A.booster_isp_sl, A.ship_isp_sl))
    # S-05 keeps the approved reserve totals (S-02 1800 m/s, S-03 200 m/s).
    assert sum(b.dv for b in A.booster_reserve_burns) == 1800.0
    assert sum(b.dv for b in A.ship_reserve_burns) == 200.0
    # Burning the landing at sea-level Isp costs propellant against the vacuum-Isp version.
    v = sizing.optimal_vehicle(A)
    vac = sizing.optimal_vehicle(replace(A, booster_isp_sl=A.booster_isp_vac, ship_isp_sl=A.ship_isp_vac))
    assert v.liftoff_mass > vac.liftoff_mass
    # The vehicle file lists every burn with its condition.
    data = tomllib.loads(sizing.to_toml(A))
    assert [b["isp_s"] for b in data["booster_reserve_burn"]] == [340.0, 311.0]
    assert [b["condition"] for b in data["spacecraft_reserve_burn"]] == ["vacuum, vacuum Isp",
                                                                        "near sea level, sea-level Isp"]

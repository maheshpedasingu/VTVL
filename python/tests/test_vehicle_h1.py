"""The script must reproduce the values published in the Phase 0 Vehicle Definition.

If an input in config/vehicles/h1.toml changes on purpose, these expected values
and the Vehicle Definition must be updated together, in the same commit.
"""

import pytest

from vtvl import vehicle_h1

EXPECTED = {
    "liftoff_mass_kg": (4020.0, 1e-9),
    "landing_mass_kg": (1620.0, 1e-9),
    "x_cm_liftoff_m": (3.36, 0.005),
    "x_cm_landing_m": (4.29, 0.005),
    "j_transverse_liftoff": (21500.0, 1.0),
    "j_transverse_landing": (15790.0, 5.0),
    "thrust_sl_max_n": (56487.0, 1.0),
    "isp_sl_s": (262.0, 0.5),
    "tw_liftoff_full": (1.43, 0.005),
    "tw_landing_min": (1.19, 0.005),
    "dv_vacuum_ideal_m_s": (2585.0, 1.0),
    "static_tip_deg_between_legs": (18.5, 0.05),
    "touchdown_vz_two_legs_m_s": (3.7, 0.01),
}


@pytest.fixture(scope="module")
def derived():
    return vehicle_h1.derived(vehicle_h1.load())


@pytest.mark.parametrize("key", sorted(EXPECTED))
def test_matches_vehicle_definition(derived, key):
    value, tol = EXPECTED[key]
    assert abs(derived[key] - value) <= tol, (key, derived[key])


def test_cannot_hover_at_landing_mass(derived):
    # The defining property for guidance (baseline audit A-P4).
    assert derived["tw_landing_min"] > 1.0

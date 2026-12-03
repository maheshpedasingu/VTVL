"""DC-6e: the mission at the refuelled mass (python/vtvl/dc6e_campaign.py). What is new is checked here: the entry's
ballistic coefficient (`guided-state --beta`, flown and predicted), its scaling with the entry mass, and that the
official DC-6c settings are unchanged when it is not set."""
import json
import subprocess

from conftest import require_exe
from vtvl import dc6c_descent as d6
from vtvl import dc6e_campaign as e6

# DC-6's error-free 0 deg entry (dc6a_campaign, run 0)
TDB = 854955659.3556403
STATE = [4654642.411740142, 4032077.5559635013, 2067406.2748634282, -8495.375990548575, 5724.708869273943, 4044.395867932079]


def _guided(exe, *extra):
    p = subprocess.run([str(exe), "guided-state", repr(TDB), "--state", *map(repr, STATE), "--target", "28.5", "0",
                        "--bank-rate", "45", *extra], capture_output=True, text=True)
    return p.returncode, p.stdout, p.stderr


def test_beta_option_is_flown_and_reported():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    _, base, _ = _guided(exe)
    _, same, _ = _guided(exe, "--beta", "300")
    _, heavy, _ = _guided(exe, "--beta", "391")
    b, s, h = json.loads(base), json.loads(same), json.loads(heavy)
    assert b["ballistic_coefficient"] == 300.0 and h["ballistic_coefficient"] == 391.0
    assert b["guided"] == s["guided"]                      # 300 is Phase 16's value: identical flight
    assert h["guided"]["duration"] != b["guided"]["duration"]
    # a heavier vehicle decelerates lower in the atmosphere: more heating, less deceleration
    assert h["guided"]["peak_heat_flux"] > b["guided"]["peak_heat_flux"] and h["guided"]["peak_g"] < b["guided"]["peak_g"]
    assert b["settings_changed"] == h["settings_changed"]   # beta is the vehicle's, not a guidance setting
    for bad in ("0", "-5"):
        code, out, err = _guided(exe, "--beta", bad)
        assert code != 0 and not out.startswith("{")


def test_beta_scales_with_mass_only_when_set():
    assert d6.BETA_REF_KG is None and d6.beta_for(85_000.0) is None   # DC-6b to DC-6d: 300 for every mass
    try:
        d6.BETA_REF_KG = e6.BETA_REF_KG
        assert abs(d6.beta_for(e6.BETA_REF_KG) - 300.0) < 1e-12
        assert abs(d6.beta_for(85_738.3043) - 300.0 * 85_738.3043 / 65_701.98261997015) < 1e-9
    finally:
        d6.BETA_REF_KG = None

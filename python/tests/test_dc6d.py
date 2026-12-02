"""DC-6d: the catch at the end of DC-6c (python/vtvl/dc6d_catch.py; spec DC6-06, DC6-07)."""
import numpy as np
import pytest

from conftest import require_exe
from vtvl import dc6c_descent as d6
from vtvl import dc6d_catch as dd
from vtvl import tower as T

DRY = 53_814.672629


def test_dc1_gate_is_the_spacecraft_gate_as_a_centre_of_mass_point():
    tw, v, cs = T.tower_from_file(), T.interface_from_file(T.SPACECRAFT_FILE), T.capture_from_file(T.SPACECRAFT_FILE)
    e, n, h = d6.dc1_gate()
    g = T.gate_state(tw, v, cs, offset=(0.0, 0.0))
    assert (e, n) == (tw.catch_x, 0.0)
    assert h == pytest.approx(g[2], abs=1e-9)          # DC-1's own gate state, upright: its centre-of-mass height
    assert h == pytest.approx(180.8, abs=1e-9)


def test_capture_state_upright_is_dc1s_attitude_and_a_tilt_is_kept():
    tw, v, cs = T.tower_from_file(), T.interface_from_file(T.SPACECRAFT_FILE), T.capture_from_file(T.SPACECRAFT_FILE)
    s = dd.capture_state(tw, v, cs, [12.0, 0.0, 180.8], [0.1, 0.0, -0.2], [0.0, 0.0, 1.0])
    g = T.gate_state(tw, v, cs, offset=(0.0, 0.0), velocity=(0.1, 0.0, -0.2))
    assert np.allclose(s[:19], g[:19], atol=1e-12)
    a = np.array([np.sin(np.radians(7.0)), 0.0, np.cos(np.radians(7.0))])
    t = dd.capture_state(tw, v, cs, [12.0, 0.0, 180.8], [0.0, 0.0, 0.0], a)
    assert np.allclose(T.rot(t[6:10], np.array([1.0, 0.0, 0.0])), a, atol=1e-12)   # body +x on the given axis
    hp_up = T.rot(g[6:10], np.array([0.0, 1.0, 0.0]))
    hp_t = T.rot(t[6:10], np.array([0.0, 1.0, 0.0]))
    assert hp_t @ hp_up > 0.99                        # the hardpoints keep DC-1's roll


def _row(prop_kg):
    m = DRY + prop_kg
    return {"outcome": "gate_reached", "run": 0, "dry": DRY, "y_end": [0, 0, 0, 0, 0, 0, m, 0],
            "end": {"pos": [12.0, 0.0, 180.8], "vel": [0.0, 0.0, 0.0]}, "axis_end": [0.0, 0.0, 1.0], "failed": []}


def test_catch_at_the_arriving_mass_pays_for_its_propellant():
    exe = require_exe("vtvl_tower", "VTVL_TOWER_EXE")
    full = dd.catch(exe, _row(20_000.0))
    c = full["capture"]
    assert c["outcome"] == "captured" and full["catch_failed"] == []
    assert c["mass_kg"] == pytest.approx(DRY + 20_000.0)
    assert 3_000.0 < c["propellant_used_kg"] < 8_000.0      # about 30 s near hover at 330 s
    assert c["flameout_s"] < 0.0
    short = dd.catch(exe, _row(1_000.0))
    assert short["capture"]["flameout_s"] > 0.0
    assert short["capture"]["outcome"] in ("capture_failed", "tower_strike")
    assert any("flame-out" in w for w in short["catch_failed"])


def test_runs_that_missed_the_gate_are_not_captured():
    r = dd.catch(None, {"outcome": "gate_missed", "run": 3, "failed": ["gate not reached (gate_missed)"]})
    assert r["capture"] is None and r["catch_failed"] == ["not at the gate"]
    assert "UNRESOLVED" in dd.LABEL and "E3" in dd.LABEL

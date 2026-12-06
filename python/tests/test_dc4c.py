"""DC-4c: the propellant ledger (src/orbit/refuel.hpp, `vtvl_orbit refuel`; python/vtvl/dc4c_campaign.py).
Independent reference: python/vtvl/refuel_ref.py (the same rates integrated by SciPy, the transfer's end found by
an integration event, not by the C++'s logarithm)."""
import json
import math
import subprocess

import pytest

from conftest import require_exe
from vtvl import refuel_ref as ref

DRY, RES = 53_814.672629, 3_324.682364
RECEIVER = {"dry": DRY, "reserve": RES, "propellant": 101_711.4}


def _tanker(t_insert, t_contact, propellant=102_600.0, burns=((0.0, 8.9), (3600.0, 12.6), (90_000.0, 16.1))):
    return {"t_insert": t_insert, "dry": DRY + 10_000.0, "reserve": RES, "propellant": propellant, "t_contact": t_contact,
            "burns": [(t_insert + t, dv) for t, dv in burns]}


def _args(t_tli, target, tankers, *extra):
    a = ["refuel", "--receiver", repr(DRY), repr(RES), repr(RECEIVER["propellant"]), "--tli", repr(t_tli), "--target",
         repr(target), "--capacity", "484332.05366", *extra]
    for tk in tankers:
        a += ["--tanker", repr(tk["t_insert"]), repr(tk["dry"]), repr(tk["reserve"]), repr(tk["propellant"]), repr(tk["t_contact"])]
        for t, dv in tk["burns"]:
            a += ["--burn", repr(t), repr(dv)]
    return a


def _run(exe, args):
    p = subprocess.run([str(exe), *args], capture_output=True, text=True)
    return p.returncode, json.loads(p.stdout) if p.stdout.startswith("{") else p.stderr + p.stdout


def test_ledger_matches_the_independent_reference():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    cases = [
        # one tanker filling to a target (the DC-4c shape)
        (4.0 * 86400.0, 149_000.0, [_tanker(86400.0, 2.9 * 86400.0)], ()),
        # two tankers, the first stopped by its reserve; exaggerated boil-off so it shows during the transfers
        (16.0 * 86400.0, 260_000.0, [_tanker(86400.0, 2.9 * 86400.0), _tanker(8.0 * 86400.0, 9.9 * 86400.0)], ("--boiloff", "0.02")),
        # no transfer needed: the target is already met
        (3.0 * 86400.0, 90_000.0, [_tanker(0.5 * 86400.0, 2.0 * 86400.0)], ()),
    ]
    for t_tli, target, tankers, extra in cases:
        code, c = _run(exe, _args(t_tli, target, tankers, *extra))
        boil = float(extra[1]) if extra else 0.001
        r = ref.ledger(RECEIVER, t_tli, target, tankers, boiloff=boil)
        assert code == (0 if c["ok"] else 2)
        assert abs(c["receiver_tli"] - r["receiver_tli"]) < 1e-5, (c["receiver_tli"], r["receiver_tli"])
        for ct, rt in zip(c["tankers"], r["tankers"]):
            assert abs(ct["duration"] - rt["duration"]) < 1e-5
            assert abs(ct["propellant_end"] - rt["propellant_end"]) < 1e-5
            assert abs(ct["delivered"] - rt["delivered"]) < 1e-5
            assert ct["at_reserve"] == rt["at_reserve"]
            assert all(abs(a - b) < 1e-6 for a, b in zip(ct["burn_propellant"], rt["burn_propellant"]))
        assert abs(c["mass_balance_kg"]) < 1e-6


def test_one_tanker_fills_exactly_and_conserves_mass():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    code, c = _run(exe, _args(4.0 * 86400.0, 149_000.0, [_tanker(86400.0, 2.9 * 86400.0)]))
    assert code == 0 and c["ok"] and c["tankers_used"] == 1
    assert abs(c["margin_kg"]) < 1e-6
    t = c["tankers"][0]
    assert abs(t["lost"] - 0.01 * t["drawn"]) < 1e-9 and abs(t["duration"] * 50.0 - t["drawn"]) < 1e-9
    # every kilogram accounted for: start = end + boil-off + burns + losses
    start = RECEIVER["propellant"] + t["propellant_insert"]
    boil = c["receiver_boiloff"] + t["boiloff_before_contact"] + t["boiloff_donor_during"]
    assert abs(start - (c["receiver_tli"] + t["propellant_end"] + boil + t["rendezvous_propellant"] + t["lost"])) < 1e-6
    # deterministic
    assert _run(exe, _args(4.0 * 86400.0, 149_000.0, [_tanker(86400.0, 2.9 * 86400.0)]))[1] == c


def test_refusals_and_labels():
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    code, c = _run(exe, _args(4.0 * 86400.0, 149_000.0, [_tanker(86400.0, 2.9 * 86400.0)]))
    assert "masses only" in c["label"] and "UNRESOLVED" in c["label"] and "not modelled" in c["label"]
    # short: no tanker; late: docking after the TLI; too little time for the transfer
    code, c = _run(exe, _args(4.0 * 86400.0, 149_000.0, []))
    assert code == 2 and not c["ok"] and c["reason"] == "the receiver is short of its target at TLI"
    code, c = _run(exe, _args(2.0 * 86400.0, 149_000.0, [_tanker(86400.0, 2.9 * 86400.0)]))
    assert code == 2 and c["reason"] == "a tanker docks after the TLI time"
    code, c = _run(exe, _args(2.9 * 86400.0 + 60.0, 149_000.0, [_tanker(86400.0, 2.9 * 86400.0)]))
    assert code == 2 and c["reason"] == "the transfer would end after the TLI time"
    # invalid input is refused, not computed
    for bad in (["refuel", "--tli", "1", "--target", "1"],
                _args(4.0 * 86400.0, 149_000.0, [_tanker(86400.0, 2.9 * 86400.0)], "--loss", "1.5"),
                ["refuel", "--burn", "1", "1", "--receiver", "1", "0", "0", "--tli", "1", "--target", "1"]):
        p = subprocess.run([str(exe), *bad], capture_output=True, text=True)
        assert p.returncode != 0 and not p.stdout.startswith("{")
    assert math.isclose(ref.boil(1000.0, 86400.0, 0.001), 999.0, rel_tol=1e-10)


def test_docking_momentum_and_separation():
    """docs/specs/DC4_REFUELLING_LEFTOVERS.md MOM-01, SEP-01-A1, SEP-02 (VER): momentum conserved at docking and at
    separation (1e-9 relative); the spacecraft's docking dv is m_tanker / (m_tanker + m_spacecraft) of the relative
    velocity; the separated tanker's drift over the first hour against the Clohessy-Wiltshire solution of its push
    (SEP-01-A2: +V-bar, forward; it rises and falls behind, out of the TLI burn's path)."""
    import datetime as dt

    import numpy as np
    from vtvl import dc4c_campaign as c4
    from vtvl import dc5a_timing as t5
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    r = 6378137.0 + 200e3
    v = math.sqrt(3.986004418e14 / r)
    r0, v0 = [r, 0.0, 0.0], [0.0, v, 0.0]
    t_c, t_e, t_tli = 600.0, 1600.0, 1600.0 + 7200.0
    sc = t5.propagate_g3(exe, r0, v0, t5.tdb_s(dt.datetime(2027, 1, 24)), [t_c])[0]
    vt = [a + b for a, b in zip(sc["v"], [0.05 * x / v for x in sc["v"]])]   # the tanker closing at 0.05 m/s along the track
    o = {"target_end": {"r": sc["r"], "v": sc["v"]}, "tanker_end": {"r": sc["r"], "v": vt}}
    led = {"tankers": [{"t_end": t_e, "receiver_before": 100e3, "propellant_contact": 100e3, "receiver_after": 140e3,
                        "propellant_end": 59e3}]}
    tk = {"t_contact": t_c}
    ms = c4.momentum_and_separation(exe, dt.datetime(2027, 1, 24), r0, v0, o, tk, led, t_tli)
    m = ms["momentum"]
    assert m["momentum_rel_error"] < 1e-9 and ms["separation"]["momentum_rel_error"] < 1e-9
    m_sc, m_tk = c4.b5.DRY_KG + 100e3, c4.TANKER_DRY_KG + 100e3
    assert m["relative_speed"] == pytest.approx(0.05, rel=1e-3)
    assert m["spacecraft_dv_mag"] == pytest.approx(m["relative_speed"] * m_tk / (m_sc + m_tk), rel=1e-9)
    s = ms["separation"]
    push = c4.SEPARATION[0]
    assert np.linalg.norm(np.subtract(s["spacecraft_dv"], s["tanker_dv"])) == pytest.approx(push, rel=1e-12)
    m2s, m2t = c4.b5.DRY_KG + 140e3, c4.TANKER_DRY_KG + 59e3
    assert np.linalg.norm(s["spacecraft_dv"]) == pytest.approx(push * m2t / (m2s + m2t), rel=1e-12)
    dvy = c4.SEPARATION_SIGN * push                                    # the tanker's push relative to the spacecraft
    assert c4.SEPARATION_SIGN == 1.0
    n = v / r                                                         # Clohessy-Wiltshire, an along-track push dvy
    t = 3600.0
    x = 2.0 * dvy / n * (1.0 - math.cos(n * t))
    y = dvy * (4.0 * math.sin(n * t) / n - 3.0 * t)
    got = s["tanker_lvlh_after_1h_m"]
    assert got["radial"] == pytest.approx(x, rel=0.05) and got["along"] == pytest.approx(y, rel=0.05)
    assert x > 0.0 and y < 0.0                                       # above, then behind
    assert s["min_after_check_m"] >= c4.SEPARATION[2] and s["ok"]

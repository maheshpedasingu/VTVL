"""DC-4c: the propellant ledger (src/orbit/refuel.hpp, `vtvl_orbit refuel`; python/vtvl/dc4c_campaign.py).
Independent reference: python/vtvl/refuel_ref.py (the same rates integrated by SciPy, the transfer's end found by
an integration event, not by the C++'s logarithm)."""
import json
import math
import subprocess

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

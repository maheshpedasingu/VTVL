"""DC-7: the whole mission, linked (docs/specs/DC7_WHOLE_MISSION.md, DC7-06)."""
import datetime as dt

import pytest

from conftest import require_exe
from vtvl import dc7_mission as d7

SWEEP = d7.DC6A_SWEEP     # DC-6a's sweep rows (the TLI epochs DC-4c keeps)
# DC-6e's error-free 0 deg row (docs/reports/DC6E_REFUELLED_END_TO_END.md, section 0f: SEP-01-A2): DC7-04's regression
DC6E_ENTRY_KG = 85027.76919116915
DC6E_GATE_KG = 77137.59544425984


@pytest.mark.parametrize("what,got,want,tol,kind", [
    ("state", [1.0, 2.0, 3.0 + 1e-3], [1.0, 2.0, 3.0], 1e-4, "abs"),   # a position 1 mm off against 0.1 mm
    ("time", [10.0 + 1e-4], [10.0], 1e-5, "abs"),                        # 0.1 ms against 0.01 ms
    ("mass", [1000.0 * (1.0 + 1e-8)], [1000.0], d7.REL, "rel"),          # 1e-8 against 1e-9
])
def test_a_broken_join_stops_the_run_with_its_name(what, got, want, tol, kind):
    joins = []
    with pytest.raises(d7.JoinError, match="J9"):
        d7.join(joins, "J9", what, got, want, tol, kind)
    assert joins[-1]["ok"] is False and joins[-1]["difference"] > tol
    d7.join(joins, "J9", what, want, want, tol, kind)                    # the same values pass
    assert joins[-1]["ok"] is True and joins[-1]["difference"] == 0.0


@pytest.mark.full
def test_whole_mission_at_0_deg_is_linked_and_caught():
    """DC7-01 to 04 at 0 deg: every join within its tolerance, the mass ledger closes, the booster's return is DC-3's
    (reaches the gate) and its catch INFEASIBLE (PV-01), the timeline runs forward, and the run is DC-6e's error-free row
    (entry and gate masses)."""
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    tower = require_exe("vtvl_tower", "VTVL_TOWER_EXE")
    o = d7.fly(exe, tower, SWEEP, 0.0)
    assert all(j["ok"] for j in o["joins"]) and {j["join"] for j in o["joins"]} == {f"J{k}" for k in range(1, 9)}
    assert o["outcome"] == "captured" and o["tower"]["spacecraft_catch"] == "captured"
    assert o["booster"]["return"] == d7.BOOSTER_RETURN and o["tower"]["booster_catch"] == d7.BOOSTER_CATCH == "INFEASIBLE (propellant)"
    assert sum(x["kg"] for x in o["ledger"]) == pytest.approx(o["facts"]["capture"]["mass_end_kg"], rel=1e-12)
    met = [e["met_s"] for e in o["timeline"]]
    assert met == sorted(met) and met[0] == 0.0
    assert dt.datetime.fromisoformat(o["timeline"][-1]["utc"]) > dt.datetime.fromisoformat(o["launch_utc"])
    assert o["row"]["mass_entry_kg"] == pytest.approx(DC6E_ENTRY_KG, rel=1e-6)
    assert o["facts"]["gate_mass_kg"] == pytest.approx(DC6E_GATE_KG, rel=1e-6)


@pytest.mark.full
def test_preview_data_come_from_the_dc7_run(tmp_path):
    """DC7-05/06: the preview's scenes are DC-7's 0 deg run: the values shown are the run's own fields, the booster's
    drawn return is labelled as DC-3's separate attempt, and the page builds."""
    import json
    from pathlib import Path
    from vtvl import preview_dc7 as pv
    from vtvl import preview_earth_moon as pe
    exe = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    tower = require_exe("vtvl_tower", "VTVL_TOWER_EXE")
    if not pv.DC3_PLAN.is_file() or not (pv.RBC / "R2200_S500_run1").is_dir():
        pytest.skip("DC-3's margin plan or the RB-c vehicle is not in runs/ (generated, not committed)")
    d = pv.build(exe, tower, SWEEP)
    x = d["dc7"]
    assert x["joins"]["passed"] == x["joins"]["checked"] and x["outcome"] == "captured"
    assert d["catch"]["vehicles"]["ship"]["outcome"] == x["tower"]["spacecraft_catch"] and "booster" not in d["catch"]["vehicles"]
    assert d["entry"]["descent"]["gate_mass_kg"] == pytest.approx(DC6E_GATE_KG, rel=1e-6)
    tl = {e["event"]: e for e in x["timeline"]}
    assert d["moonshot"]["facts"]["tli_utc"] == tl["TLI ignition"]["utc"] + "Z"
    assert d["moonshot"]["facts"]["entry_utc"] == tl["Entry interface"]["utc"] + "Z"
    assert d["launch"]["facts"]["recovery_outcome"].startswith("REACHES THE GATE") and "different design" in d["launch"]["booster_events"][0][2]
    # PV-01: the drawn return is DC-3's margin-plan flight (runs/dc3_glide_study/margin_study.json, recorded on Linux):
    # bit-identical on the same compiler; across compilers (MSVC) the last digits differ (1.3e-9 m seen), so 1e-6
    rec = next(r for r in json.loads((pv.DC3_PLAN.parent / "margin_study.json").read_text())["rows"]
               if r.get("flown", {}).get("outcome") == "GATE_REACHED")
    gate = d["launch"]["facts"]["booster_gate"]
    assert [gate[q["name"].split(" [")[0]] for q in rec["flown"]["gate"]] == \
        pytest.approx([q["value"] for q in rec["flown"]["gate"]], rel=1e-6, abs=1e-6)
    assert d["launch"]["facts"]["booster_propellant_left_kg"] == pytest.approx(rec["flown"]["propellant"]["left_kg"], abs=1e-3)
    assert d["launch"]["booster_events"][-1][1] == "Booster: at the approach gate"
    assert d["catch"]["booster_catch"].startswith("INFEASIBLE")
    # PV-02: the refuelling scene's joins, its end at the TLI ignition and its delivered mass (DC-7's own fields)
    rf = d["refuel"]
    assert {j["join"] for j in rf["joins"]} == {"R1", "R2"} and all(j["ok"] for j in rf["joins"])
    assert rf["t_end"] == pytest.approx(tl["TLI ignition"]["met_s"] - tl["Tanker insertion"]["met_s"], abs=1e-6)
    assert rf["facts"]["delivered_kg"] == x["facts"]["delivered_kg"]
    assert rf["mass"]["spacecraft"][-1][1] == tl["TLI ignition"]["mass_kg"]
    assert [e[1] for e in rf["events"]][-3:] == ["Docking", "Transfer complete, separation", "TLI ignition"]
    # PV-03: the descent before the gate, replayed by the independent reference, ends at DC-7's gate state
    ds = d["catch"]["vehicles"]["ship"]["descent"]
    assert ds["join"]["ok"] and ds["join"]["value"] <= 0.1
    tr = d["catch"]["vehicles"]["ship"]["track"]
    assert tr[0][0] == pytest.approx(ds["t0"]) and ds["t0"] < -200.0 and [r[0] for r in tr] == sorted(r[0] for r in tr)
    assert [e[1] for e in ds["events"]] == ["Fall (belly first)", "Flip", "Landing burn", "Settle to the gate"]
    # PV-04: the masses on the lunar scene are DC-7's timeline values
    ms = {m[2]: m[1] for m in d["moonshot"]["mass"]}
    assert ms["TLI ignition"] == tl["TLI ignition"]["mass_kg"] and ms["Entry interface"] == tl["Entry interface"]["mass_kg"]
    assert d["launch"]["booster"][0][0] == pytest.approx(d["launch"]["events"]["separation"], abs=1e-3)
    html = pe.PAGE.read_text(encoding="utf-8").replace("/*__DATA__*/null", json.dumps(d))
    (tmp_path / "p.html").write_text(html, encoding="utf-8")
    assert "/*__DATA__*/null" not in html

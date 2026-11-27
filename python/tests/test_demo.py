"""Phase 22: tests of the demonstration driver (docs/specs/P22_DEMONSTRATION.md section 6).

Fast: the driver's own logic (output directory, missing programs, statuses, a changed finding,
UNRESOLVED numbers, the archive check, D2 failure stopping D3 and D4). Full: the command end to end
on the current build.
"""
from __future__ import annotations

import hashlib
import json
import zipfile

import pytest

from conftest import require_exe
from vtvl import demo

R3 = demo.load_demo()["d4_recovery"]["R3"]


def _result(outcome="ABORT_IN_ZONE", predicted="GATE_MISSED", phase="entry-burn", peak_q=281e3):
    return {"outcome": outcome, "predicted": {"outcome": predicted}, "abort": {"aborted": phase is not None, "phase": phase},
            "flown": {"peak_q": peak_q, "peak_heat": 1.8e5}, "limits": {"q_limit": 60e3, "heat_limit": 1e6}}


def test_refuses_a_non_empty_output_directory(tmp_path):
    (tmp_path / "old.txt").write_text("an earlier demonstration")
    assert demo.main(["--build-dir", str(tmp_path), "--out", str(tmp_path)]) == 2
    assert [p.name for p in tmp_path.iterdir()] == ["old.txt"]


def test_missing_program_is_exit_2_and_runs_nothing(tmp_path, capsys):
    out = tmp_path / "out"
    assert demo.main(["--build-dir", str(tmp_path), "--out", str(out)]) == 2
    assert "missing program" in capsys.readouterr().err
    assert not out.exists()


def test_component_status_words():
    c = demo.check
    assert demo.component_status([c("a", "", demo.PASS), c("b", "", demo.SKIPPED)]) == demo.PASS
    assert demo.component_status([c("a", "", demo.PASS), c("b", "", demo.UNRESOLVED)]) == demo.UNRESOLVED
    assert demo.component_status([c("a", "", demo.UNRESOLVED), c("b", "", demo.FAIL)]) == demo.FAIL
    assert demo.component_status([c("a", "", demo.SKIPPED)]) == demo.NOT_RUN


@pytest.mark.parametrize("name", ["vtvl_fsw", "vtvl_fsw.exe"])   # Linux, Windows
def test_sil_check_accepts_the_program_on_both_platforms(name):
    td = {"outcome": "landed", "miss_distance_m": 0.29}
    assert demo.sil_check({"flight_computer": name, "touchdown": dict(td)}, td)["status"] == demo.PASS


@pytest.mark.parametrize("sil", [{"flight_computer": "in_process", "touchdown": {"outcome": "landed"}},
                                 {"flight_computer": "vtvl_fsw.exe", "touchdown": {"outcome": "crashed"}}])
def test_sil_check_fails_without_separate_process_or_equal_landing(sil):
    assert demo.sil_check(sil, {"outcome": "landed"})["status"] == demo.FAIL


def test_recorded_finding_passes_its_classification():
    ch = demo.classification_check("R3", R3, _result())
    assert ch["status"] == demo.PASS and "finding" not in ch


@pytest.mark.parametrize("res", [_result(outcome="GATE_REACHED", phase=None, peak_q=50e3),
                                 _result(predicted="GATE_REACHED"),
                                 _result(peak_q=50e3)])          # limits no longer exceeded
def test_a_changed_finding_fails_never_passes(res):
    ch = demo.classification_check("R3", R3, res)
    assert ch["status"] == demo.FAIL
    assert ch["finding"] == "FINDING CHANGED: investigate before any claim"


TOL = demo.load_demo()["d4_recovery"]["numeric_relative"]


def test_numbers_without_an_approved_tolerance_or_reference_are_unresolved():
    nums = {n["key"]: n["reference"] for n in R3["numbers"]}    # even an exact match
    assert demo.numbers_check("R3", R3, nums, None)["status"] == demo.UNRESOLVED
    no_ref = dict(R3, numbers=[dict(n, reference=None) for n in R3["numbers"]])
    assert demo.numbers_check("R3", no_ref, nums, TOL)["status"] == demo.UNRESOLVED


def test_numbers_pass_only_when_both_parts_hold():
    nums = {n["key"]: n["reference"] for n in R3["numbers"]}
    assert demo.numbers_check("R3", R3, nums, TOL)["status"] == demo.PASS
    key = R3["numbers"][0]["key"]
    # (ii) fails: 1e-5 relative from the reference (still within the printed digits)
    assert demo.numbers_check("R3", R3, dict(nums, **{key: nums[key] * (1 + 1e-5)}), TOL)["status"] == demo.FAIL
    # (i) fails: a reference that disagrees with the closure report's printed figure
    moved = dict(R3, numbers=[dict(n, reference=n["value"] + n["printed"]) if n["key"] == key else n
                              for n in R3["numbers"]])
    nums_moved = {n["key"]: n["reference"] for n in moved["numbers"]}
    assert demo.numbers_check("R3", moved, nums_moved, TOL)["status"] == demo.FAIL


def test_p22_04_tolerance_and_references_as_approved():
    # P22-04 (2026-11-27): 1e-6 relative, 500 x the measured Windows/Linux difference (1.9e-9).
    c = demo.load_demo()["d4_recovery"]
    assert c["numeric_relative"] == 1e-6
    for case in ("R1", "R2", "R3"):
        assert all(isinstance(n["reference"], float) for n in c[case]["numbers"])


def _archive(d, alter=False):
    files = {"MANIFEST.md": b"manifest\n", "disp/d.json": b"{}\n"}
    sums = "".join(f"{hashlib.sha256(v).hexdigest()}  ./{k}\n" for k, v in files.items())
    if alter:
        files["disp/d.json"] = b"{ }\n"
    d.mkdir(exist_ok=True)
    p = d / "a.zip"
    with zipfile.ZipFile(p, "w") as z:
        for k, v in files.items():
            z.writestr(f"arch/{k}", v)
        z.writestr("arch/SHA256SUMS", sums)
    return p


def test_archive_check(tmp_path):
    good = _archive(tmp_path / "good")
    assert demo.archive_check(good, demo.sha256(good))["status"] == demo.PASS
    assert demo.archive_check(good, "0" * 64)["status"] == demo.FAIL
    bad = _archive(tmp_path / "bad", alter=True)
    ch = demo.archive_check(bad, demo.sha256(bad))         # the zip's own hash matches, a member does not
    assert ch["status"] == demo.FAIL and ch["measured"]["bad_files"] == ["./disp/d.json"]


def test_d2_failure_stops_d3_and_d4(tmp_path, monkeypatch):
    for name in ("vtvl_sim", "vtvl_fsw", "vtvl_orbit"):
        (tmp_path / f"{name}{demo.EXE}").write_text("")
    monkeypatch.setattr(demo, "d1_hop", lambda *a: {"checks": [demo.check("a", "stub", demo.PASS)]})
    monkeypatch.setattr(demo, "d2_ascent", lambda *a: {"checks": [demo.check("a", "unreachable orbit", demo.FAIL)]})
    monkeypatch.setattr(demo, "provenance", lambda *a: {"platform": "test", "cmake": {}, "python": "", "numpy": "",
                                                       "scipy": "", "programs_sha256": {}, "inputs_sha256": {},
                                                       "command": ""})
    out = tmp_path / "out"
    assert demo.main(["--build-dir", str(tmp_path), "--out", str(out)]) == 1
    rep = json.loads((out / "demo_report.json").read_text())
    assert rep["components"]["D2"]["status"] == demo.FAIL
    assert rep["components"]["D3"]["status"] == rep["components"]["D4"]["status"] == demo.NOT_RUN
    assert "D2 did not PASS" in rep["components"]["D4"]["reason"]
    text = (out / "DEMO_REPORT.md").read_text()
    assert demo.CLAIMS["D4"][1] in text and demo.CLOSING in text


@pytest.mark.full
def test_full_end_to_end(tmp_path):
    orbit = require_exe("vtvl_orbit", "VTVL_ORBIT_EXE")
    build = orbit.parent
    out = tmp_path / "demo"
    code = demo.main(["--build-dir", str(build), "--out", str(out)])
    rep = json.loads((out / "demo_report.json").read_text())
    comps = rep["components"]
    assert comps["D1"]["status"] == comps["D2"]["status"] == comps["D3"]["status"] == demo.PASS
    d4 = {c["id"]: c for c in comps["D4"]["checks"]}
    for case in ("R1", "R2", "R3"):
        assert d4[f"{case}-b"]["status"] == demo.PASS          # the finding is reproduced, exactly
        assert d4[f"{case}-d"]["status"] == d4[f"{case}-e"]["status"] == demo.PASS
        assert all(r["consistent_with_printed_value"] for r in d4[f"{case}-c"]["measured"])
        assert d4[f"{case}-c"]["status"] == demo.PASS          # P22-04, both parts
    assert d4["archive"]["status"] == demo.SKIPPED             # optional; does not fail the run
    assert comps["D4"]["status"] == demo.PASS and code == 0 and rep["overall"] == demo.PASS
    text = (out / "DEMO_REPORT.md").read_text()
    assert "INFEASIBLE FOR THE CURRENT VEHICLE CONFIGURATION AND ENTRY-BURN-ONLY GUIDANCE" in text


# --- --full-studies (P22-08) ---------------------------------------------------------------------

STUDIES = demo.load_demo()["d4_studies"]


def _studies(gate=0, feasible=0, q_min=353.9516101125199, aborts=8):
    """Summaries shaped like the archived campaign outputs (closure report values)."""
    def summary(lo, hi, gates=0):
        return {"cases": 100, "gate_reached": gates, "abort_in_zone": 100 - gates, "flown_q_limit_exceeded": 100 - gates,
                "flown_peak_q_pa": {"min": lo * 1e3, "max": hi * 1e3}}

    def trade(f1=0):
        rows = [{"required_kg": None, "points": [{}] * 8} for _ in range(12)]
        if f1:
            rows[0]["required_kg"] = 150e3
        return {"t1": rows, "t2": [{"feasible": False} for _ in range(5)]}

    return {"sensitivity_natural": [{"outcome": "ABORT_IN_ZONE"}] * aborts + [{"outcome": "GATE_REACHED"}] * (8 - aborts),
            "dispersions_natural": summary(q_min, 553.78449504821, gate),
            "dispersions_burned": summary(236.6912909008971, 368.7584911749044),
            "trade_natural": trade(), "trade_burned": trade(feasible)}


def test_recorded_studies_pass():
    checks = demo.studies_checks(STUDIES, _studies(), TOL)
    assert [c["id"] for c in checks] == ["S1", "S2a", "S2b", "S3a", "S3b", "S4", "S5"]
    assert all(c["status"] == demo.PASS for c in checks)


@pytest.mark.parametrize("kw, failing", [({"aborts": 7}, "S1"), ({"gate": 1}, "S2a"), ({"feasible": 1}, "S5")])
def test_a_study_reaching_the_gate_is_a_changed_finding(kw, failing):
    c = {c["id"]: c for c in demo.studies_checks(STUDIES, _studies(**kw), TOL)}[failing]
    assert c["status"] == demo.FAIL and c["finding"] == "FINDING CHANGED: investigate before any claim"


def test_study_numbers_use_the_two_part_check():
    by = {c["id"]: c for c in demo.studies_checks(STUDIES, _studies(q_min=353.9516101125199 * (1 + 1e-5)), TOL)}
    assert by["S2b"]["status"] == demo.FAIL                        # (ii): 1e-5 from the reference
    assert {c["id"]: c for c in demo.studies_checks(STUDIES, _studies(), None)}["S2b"]["status"] == demo.UNRESOLVED


def test_full_studies_runs_the_scripts_with_both_sites(tmp_path, monkeypatch):
    """The plumbing: the live separation state goes to every study; both sites are used; the
    scripts' own outputs are what is checked."""
    from vtvl import recovery_dispersions as rd
    from vtvl import recovery_sweeps as rs
    from vtvl import recovery_trade as rt
    fake, seen = _studies(), {"nominal_site": [], "rd": [], "rt": []}
    monkeypatch.setattr(rd, "nominal_site", lambda exe, t, y, site="burned": (seen["nominal_site"].append((t, site)), ("SITE", {}))[1])
    monkeypatch.setattr(rs, "downrange_cases", lambda: [1] * 8)
    monkeypatch.setattr(rs, "run_downrange", lambda exe, t, y, site, c: {"outcome": "ABORT_IN_ZONE", "site": site})

    def fake_main(kind, folder, data):
        def main(argv):
            a = dict(zip(argv[::2], argv[1::2]))
            seen[kind].append((a["--site"], json.loads(open(a["--separation"]).read())["t_separation"]))
            out = tmp_path / "out" / "d4_studies" / f"{folder}_{a['--site']}"
            out.mkdir(parents=True)
            (out / f"{'dispersions' if kind == 'rd' else 'trade'}.json").write_text(json.dumps(data(a["--site"])))
            return 0
        return main
    monkeypatch.setattr(rd, "main", fake_main("rd", "dispersions", lambda k: {"summary": fake[f"dispersions_{k}"]}))
    monkeypatch.setattr(rt, "main", fake_main("rt", "trade", lambda k: fake[f"trade_{k}"]))
    asc = {"t_separation": 157.25, "y_booster_separation": [1.0] * 8}
    r = demo.d4_studies(demo.load_demo(), tmp_path, tmp_path / "out", asc, 3)
    assert seen["nominal_site"] == [(157.25, "natural")]
    assert sorted(seen["rd"]) == sorted(seen["rt"]) == [("burned", 157.25), ("natural", 157.25)]
    assert all(c["status"] == demo.PASS for c in r["checks"])

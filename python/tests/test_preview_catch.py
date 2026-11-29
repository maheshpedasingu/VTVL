"""DC1-13: the preview's capture scene data (python/vtvl/preview_earth_moon.py catch_tracks) is the simulation's:
the tracks reproduce vtvl_tower's runs, and the page has the scene. Illustrative shapes; computed motion."""
from __future__ import annotations

import math
from pathlib import Path

import pytest

from conftest import require_exe
from vtvl import preview_earth_moon as P
from vtvl import tower as T


@pytest.fixture(scope="module")
def catch():
    exe = require_exe("vtvl_tower", "VTVL_TOWER_EXE")
    return P.catch_tracks(Path(exe))


def test_tracks_are_the_simulated_catches(catch):
    tw = T.tower_from_file()
    assert catch["tower"]["catch_x_m"] == tw.catch_x and catch["tower"]["column_m"] == list(tw.column)
    assert [a["sign"] for a in catch["tower"]["arms"]] == [1, -1]
    for name in ("booster", "ship"):
        v = catch["vehicles"][name]
        tr = v["track"]
        assert v["outcome"] == "captured" and all(v["cap"])
        assert tr[0][0] == 0.0 and tr[-1][0] == pytest.approx(75.0, abs=0.11)
        assert all(abs(math.hypot(*r[4:8]) - 1) < 1e-4 for r in tr)                     # unit quaternions
        assert tr[0][8] == pytest.approx(math.radians(-20.0), abs=1e-5)                  # arms open at the gate (rows rounded to 1e-5)
        e = v["events"]
        assert e["arms"] < e["closed"] < e["contact"] < e["cutoff"]
        assert tr[-1][12] == 0.0                                                          # engine off at the end
    assert catch["sequence"]["summary"] == "both_captured" and catch["sequence"]["ready_again_s"] > 75.0


def test_page_has_the_capture_scene():
    html = P.PAGE.read_text(encoding="utf-8")
    for s in ('data-p="${p.id}"', 'id: "catch"', "function drawCatch()", "scenes.catch", "DATA.catch"):
        assert s in html


def test_page_has_the_launch_mount_and_the_launch_smoke():
    """Illustrative pad and smoke: present, and labelled as not computed."""
    html = P.PAGE.read_text(encoding="utf-8")
    for s in ("const PAD_H", "function padMesh()", "function smokeParticles(", "function drawSmoke(", "launch smoke and deluge steam (not computed)"):
        assert s in html

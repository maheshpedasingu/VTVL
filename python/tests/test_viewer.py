"""Phase 10b: the replay viewer (requirements VIS-01 to VIS-09, decisions P10-04, P10-05).

What can be checked without a screen: the viewer's calculations (its JavaScript run in
Node and compared with the Python reference, when Node is installed), the local server
(bound to 127.0.0.1, serving only the viewer's files and the replay), the vendored
Three.js files against their recorded hashes, and that the page needs no network.
How the scene looks and how fast it draws is checked by hand (PHASE10B_WALKTHROUGH.md).
SOFTWARE tests.
"""
import hashlib
import json
import re
import shutil
import subprocess
import threading
import urllib.error
import urllib.request

import numpy as np
import pytest

from vtvl import replay as rp
from vtvl import viewer as vw


@pytest.fixture(scope="module")
def run_dir(sim_exe, repo_root, tmp_path_factory):
    out = tmp_path_factory.mktemp("viewer") / "gl"
    subprocess.run([str(sim_exe), str(repo_root / "config/scenarios/guided_landing.toml"), "--out", str(out)],
                   check=True, capture_output=True, text=True)
    return out


def _serve(server):
    th = threading.Thread(target=server.serve_forever, daemon=True)
    th.start()
    return f"http://127.0.0.1:{server.server_address[1]}"


def _get(url):
    try:
        with urllib.request.urlopen(url, timeout=5) as r:
            return r.status, r.read(), r.headers.get("Content-Type")
    except urllib.error.HTTPError as e:
        return e.code, b"", None


# --- the viewer's calculations (VIS-01) --------------------------------------------

@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js not installed")
def test_javascript_matches_the_python_reference(run_dir, repo_root):
    r = rp.load(run_dir)
    doc = json.loads((run_dir / "replay.json").read_text())
    i = 1100
    times = [-1.0, r.t[0], r.t[i], 0.5 * (r.t[i] + r.t[i + 1]), r.t[i] + 0.3 * (r.t[i + 1] - r.t[i]),
             float(doc["touchdown"]["t_s"]), r.t[-1], 1e6, 0.5]
    out = subprocess.run(["node", str(repo_root / "viewer/tests/math_check.mjs"), str(run_dir / "replay.json"),
                          *(repr(float(t)) for t in times)], check=True, capture_output=True, text=True)
    js = json.loads(out.stdout)
    for t, s_js, feet_js in zip(times, js["samples"], js["feet"]):
        s_py = rp.sample(r, t)
        for k, v in s_py.items():
            a = np.nan if s_js[k] is None else s_js[k]
            if np.isnan(v):
                assert np.isnan(a), (t, k)
            else:
                assert a == pytest.approx(float(v), rel=1e-12, abs=1e-12), (t, k)
        for k in range(4):
            np.testing.assert_allclose(feet_js[k], rp.foot_L(doc["geometry"], s_py, k), rtol=0, atol=1e-9)
    e = js["extra"]
    np.testing.assert_allclose(e["slerp_half"], rp.slerp(np.array([1.0, 0, 0, 0]),
                                                         np.array([np.cos(0.5), 0, np.sin(0.5), 0]), 0.5), atol=1e-15)
    np.testing.assert_allclose(e["slerp_neg"], e["slerp_half"], atol=1e-15)
    assert e["three_up"] == [0, 1, 0] and e["three_north"] == [0, 0, -1]
    assert e["three_q"] == [0.1, 0.2, 0.4, -0.3]
    np.testing.assert_allclose(e["rotate"], rp.rotate([np.cos(0.3), np.sin(0.3), 0, 0], [0, 1, 0]), atol=1e-15)
    np.testing.assert_allclose(e["nozzle"], rp.nozzle_axis_B(0.05, -0.03), atol=1e-15)


def test_feet_rest_on_the_ground_after_landing(run_dir):
    """Drawn feet (rigid foot point raised by the logged compression) sit on the ground
    while each leg is compressed: the drawing agrees with the contact model."""
    r = rp.load(run_dir)
    doc = json.loads((run_dir / "replay.json").read_text())
    s = rp.sample(r, r.t[-1])
    for k in range(4):
        assert s[f"leg{k + 1}_compression_m"] > 0.0
        assert rp.foot_L(doc["geometry"], s, k)[2] == pytest.approx(0.0, abs=1e-9)


# --- the server (VIS-09) ---------------------------------------------------------------

def test_server_binds_localhost_and_serves_only_its_files(run_dir, fake_viewer):
    server = vw.make_server(run_dir, port=0, viewer_dir=fake_viewer)
    try:
        assert server.server_address[0] == "127.0.0.1"
        base = _serve(server)
        status, body, ctype = _get(base + "/")
        assert status == 200 and b"VTVL viewer" in body and ctype.startswith("text/html")
        status, body, ctype = _get(base + "/replay.json")
        assert status == 200 and body == (run_dir / "replay.json").read_bytes() and ctype == "application/json"
        status, _, ctype = _get(base + "/viewer.js?v=1")
        assert status == 200 and ctype.startswith("text/javascript")
        assert _get(base + "/vendor/three.module.min.js")[0] == 200
        for bad in ("/vendor/SHA256SUMS", "/../python/vtvl/viewer.py", "/%2e%2e/README.md", "/run.json",
                    "/telemetry.csv", "/nothing.js"):
            assert _get(base + bad)[0] == 404, bad
    finally:
        server.shutdown()
        server.server_close()


def test_altered_or_missing_vendor_files_stop_the_viewer(run_dir, fake_viewer):
    (fake_viewer / "vendor" / "three.module.min.js").write_bytes(b"// changed\n")
    with pytest.raises(vw.ViewerError, match="does not match its recorded SHA-256"):
        vw.make_server(run_dir, port=0, viewer_dir=fake_viewer)
    (fake_viewer / "vendor" / "three.module.min.js").unlink()
    with pytest.raises(vw.ViewerError, match="is missing"):
        vw.make_server(run_dir, port=0, viewer_dir=fake_viewer)


def test_bad_or_missing_replay_stops_the_viewer(run_dir, fake_viewer, tmp_path):
    with pytest.raises(vw.ViewerError, match="not found"):
        vw.make_server(tmp_path / "nothing", port=0, viewer_dir=fake_viewer)
    doc = json.loads((run_dir / "replay.json").read_text())
    doc["version"] = 99
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps(doc))
    with pytest.raises(vw.ViewerError, match="unsupported replay version"):
        vw.make_server(bad, port=0, viewer_dir=fake_viewer)
    assert vw.main([str(tmp_path / "nothing"), "--no-browser"]) == 1


def test_vendored_threejs_matches_its_hashes(repo_root):
    """The real vendored files (P10-04), where they have been downloaded and committed."""
    vendor = repo_root / "viewer" / "vendor"
    if not (vendor / "three.module.min.js").is_file():
        pytest.skip("Three.js not vendored in this checkout")
    assert sorted(vw.check_vendor(repo_root / "viewer")) == sorted(
        ["OrbitControls.js", "three.core.js", "three.module.min.js", "THREE_LICENSE.txt"])


# --- offline and self-contained (VIS-08) -------------------------------------------------

def test_page_needs_no_network_and_uses_the_vendored_files(repo_root):
    html = (repo_root / "viewer" / "index.html").read_text()
    js = (repo_root / "viewer" / "viewer.js").read_text()
    math_js = (repo_root / "viewer" / "replay_math.js").read_text()
    for text in (html, js, math_js):
        assert not re.search(r"https?://", text), "a network URL: the viewer must work offline"
    imap = json.loads(re.search(r'<script type="importmap">(.*?)</script>', html, re.S).group(1))
    assert imap["imports"]["three"] == "./vendor/three.module.min.js"
    imports = re.findall(r'^import .* from "([^"]+)";', js, re.M) + re.findall(r'from "([^"]+)";\n', js)
    assert set(imports) <= {"three", "./vendor/OrbitControls.js", "./replay_math.js"}
    sums = (repo_root / "viewer" / "vendor" / "SHA256SUMS").read_text()
    for name in ("three.module.min.js", "three.core.js", "OrbitControls.js"):
        assert name in sums
    assert not re.search(r"^import ", math_js, re.M)  # the calculations depend on nothing


def test_every_vendored_import_is_vendored(repo_root):
    """Each relative import inside the vendored modules names a file that is vendored and
    hashed (three.module.min.js imports ./three.core.js: the Phase 10b slip)."""
    vendor = repo_root / "viewer" / "vendor"
    if not (vendor / "three.module.min.js").is_file():
        pytest.skip("Three.js not vendored in this checkout")
    sums = (vendor / "SHA256SUMS").read_text()
    for js in (vendor / "three.module.min.js", vendor / "OrbitControls.js"):  # the files the page loads
        text = js.read_text(encoding="utf-8")
        for target in re.findall(r"""(?:from|import)\s*["'](\.{1,2}/[^"']+)["']""", text):
            name = (js.parent / target).resolve()
            assert name.is_file(), f"{js.name} imports {target}, which is not vendored"
            assert name.name in sums, f"{name.name} is not in SHA256SUMS"


# --- the viewer's own code, without a browser (Phase 10c) ---------------------------

@pytest.fixture()
def stub_layout(repo_root, tmp_path):
    """viewer.js and replay_math.js with stand-ins for Three.js and OrbitControls, laid
    out so Node resolves `three` as the browser's import map does."""
    v = tmp_path / "viewer"
    (v / "vendor").mkdir(parents=True)
    for f in ("viewer.js", "replay_math.js"):
        shutil.copy(repo_root / "viewer" / f, v / f)
    (v / "vendor" / "OrbitControls.js").write_text(
        'import { Group } from "three";\nexport class OrbitControls { constructor() { return new Group(); } }\n')
    three = tmp_path / "node_modules" / "three"
    three.mkdir(parents=True)
    shutil.copy(repo_root / "viewer" / "tests" / "three_stub.mjs", three / "index.mjs")
    (three / "package.json").write_text('{"name": "three", "type": "module", "exports": "./index.mjs"}')
    (tmp_path / "package.json").write_text('{"type": "module"}')
    return v / "viewer.js"


def _smoke(repo_root, viewer_js, mode, data):
    out = subprocess.run(["node", str(repo_root / "viewer/tests/smoke.mjs"), str(viewer_js), mode, str(data)],
                         check=True, capture_output=True, text=True, timeout=120)
    return json.loads(out.stdout)


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js not installed")
def test_viewer_code_runs_in_replay_mode(repo_root, run_dir, stub_layout):
    """viewer.js loads a replay, plays, scrubs, steps, switches cameras and jumps to an
    event without an error; the HUD shows the logged values."""
    r = _smoke(repo_root, stub_layout, "replay", run_dir / "replay.json")
    assert r["errors"] == [] and r["message"] == ""
    first, played, *_, last = r["snapshots"]
    assert first["title"] == "guided_landing (VTVL-H1)" and first["h_phase"] == "PadHold"
    assert played["h_t"] == "5.00 s" and played["h_engine"] == "Running"
    assert last["h_phase"] == "Landed" and "within limits" in last["verdict"]
    assert r["events_listed"] == len(json.loads((run_dir / "replay.json").read_text())["events"])


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js not installed")
def test_viewer_code_runs_in_live_mode(repo_root, sim_exe, stub_layout, tmp_path):
    """viewer.js in live mode: builds the scene from the header, follows samples and
    events as they arrive, and becomes a replay with the verdict at the end."""
    stream = tmp_path / "stream.ndjson"
    with stream.open("wb") as f:
        subprocess.run([str(sim_exe), str(repo_root / "config/scenarios/guided_landing.toml"), "--stream"],
                       check=True, stdout=f, stderr=subprocess.DEVNULL)
    r = _smoke(repo_root, stub_layout, "live", stream)
    assert r["errors"] == [] and r["message"] == ""
    s = r["snapshots"][-1]
    assert s["title"].endswith("live run ended, now a replay") and s["h_phase"] == "Landed"
    assert "within limits" in s["verdict"] and r["stream_closed"]
    assert r["events_listed"] == sum(1 for line in stream.read_text().splitlines() if '"type": "event"' in line)

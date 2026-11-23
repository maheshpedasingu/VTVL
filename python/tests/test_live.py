"""Phase 10c: the live stream (requirements VIS-06, VIS-07, VIS-09; decisions P10-06,
P10-07).

The stream equals the replay file sample for sample; streaming changes no output file
(VIS-07), also when the bridge paces the run; the bridge releases samples at simulated
time / speed; the Server-Sent Events endpoint delivers every message in order, from the
start, to a browser that connects late. SOFTWARE tests.
"""
import http.client
import json
import subprocess
import threading
import time

import pytest

from vtvl import live as lv
from vtvl import viewer as vw

FILES = ["telemetry.csv", "measurements.csv", "navigation.csv", "nis.csv", "nav_errors.csv", "replay.json",
         "run.json"]


@pytest.fixture(scope="module")
def streamed(sim_exe, repo_root, tmp_path_factory):
    """guided_landing run twice: plain --out, and --out with --stream."""
    d = tmp_path_factory.mktemp("live")
    scen = str(repo_root / "config/scenarios/guided_landing.toml")
    subprocess.run([str(sim_exe), scen, "--out", str(d / "plain")], check=True, capture_output=True)
    r = subprocess.run([str(sim_exe), scen, "--out", str(d / "streamed"), "--stream"], check=True,
                       capture_output=True)
    return d, r.stdout.decode().splitlines(), r.stderr.decode()


def test_streaming_changes_no_output_file(streamed):
    """VIS-07: the files of a streamed run are byte-identical to those of a plain run."""
    d, _, _ = streamed
    for f in FILES:
        assert (d / "plain" / f).read_bytes() == (d / "streamed" / f).read_bytes(), f


def test_stream_equals_the_replay(streamed):
    d, lines, stderr = streamed
    msgs = [json.loads(x) for x in lines]  # standard output holds only the stream
    assert "termination" in stderr  # the summary went to standard error
    h = msgs[0]
    assert h["type"] == "header" and h["schema"] == "vtvl-stream" and h["version"] == 1
    replay = json.loads((d / "plain" / "replay.json").read_text())
    for k in ("scenario", "vehicle", "geometry", "site_L", "phase_names", "engine_mode_names"):
        assert h[k] == replay[k], k
    assert h["columns"] == list(replay["series"]) and h["sample_period_s"] == 0.02
    samples = [m["v"] for m in msgs if m["type"] == "sample"]
    assert len(samples) == replay["samples"]
    for c, name in enumerate(h["columns"]):
        assert [s[c] for s in samples] == replay["series"][name], name  # exact, estimates included
    events = [m for m in msgs if m["type"] == "event"]
    assert [(e["t_s"], e["name"]) for e in events] == [(e["t_s"], e["name"]) for e in replay["events"]]
    end = msgs[-1]
    assert end["type"] == "end" and end["termination"] == "landed" and end["touchdown"] == replay["touchdown"]


def test_stream_only_mode(sim_exe, repo_root, tmp_path, streamed):
    """`vtvl_sim <scenario> --stream` writes no files and the same stream."""
    _, lines, _ = streamed
    r = subprocess.run([str(sim_exe), str(repo_root / "config/scenarios/guided_landing.toml"), "--stream"],
                       check=True, capture_output=True, cwd=tmp_path)
    assert r.stdout.decode().splitlines() == lines
    assert list(tmp_path.iterdir()) == []


def test_pacing_releases_samples_at_simulated_time_over_speed():
    """The bridge waits until wall time = first sample's wall time + (t - t0) / speed."""
    now = [100.0]
    slept = []

    def sleep(s):
        slept.append(s)
        now[0] += s

    lines = [json.dumps({"type": "header", "schema": "vtvl-stream", "version": 1})]
    lines += [json.dumps({"type": "sample", "v": [0.02 * i]}) for i in range(51)]  # 0 .. 1 s
    lines.insert(10, json.dumps({"type": "event", "t_s": 0.17, "name": "x"}))
    feed = vw.LiveFeed()
    stats = lv.pump(lines, feed, speed=4.0, clock=lambda: now[0], sleep=sleep)
    assert stats["samples"] == 51 and stats["events"] == 1 and feed.done
    assert now[0] - 100.0 == pytest.approx(1.0 / 4.0, abs=1e-9)  # 1 s simulated at 4x
    assert len(slept) == 50 and all(s == pytest.approx(0.005, abs=1e-12) for s in slept)
    assert json.loads(feed.messages[0])["live_speed"] == 4.0  # the viewer learns the pace


def _sse_messages(port, timeout=60.0):
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=timeout)
    conn.request("GET", "/live")
    resp = conn.getresponse()
    assert resp.status == 200 and resp.getheader("Content-Type") == "text/event-stream"
    out = []
    for raw in resp:  # ends when the server closes the stream after the end record
        line = raw.decode().rstrip("\n")
        if line.startswith("data: "):
            out.append(json.loads(line[6:]))
    conn.close()
    return out


def test_live_end_to_end_paced_and_unchanged(sim_exe, repo_root, tmp_path, streamed, fake_viewer):
    """The bridge as python -m vtvl.live runs it, at 20x: a browser connected from the start
    and one connecting after the end both receive every message in order; the run takes
    about t_end / 20 of wall time; its files equal a plain run's (VIS-07)."""
    d, lines, _ = streamed
    feed = vw.LiveFeed()
    server = vw.make_live_server(feed, port=0, viewer_dir=fake_viewer)
    assert server.server_address[0] == "127.0.0.1"
    threading.Thread(target=server.serve_forever, daemon=True).start()
    port = server.server_address[1]
    try:
        early = {}
        reader = threading.Thread(target=lambda: early.update(m=_sse_messages(port)))
        reader.start()
        assert feed.wait_for_client(10.0)
        proc = subprocess.Popen([str(sim_exe), str(repo_root / "config/scenarios/guided_landing.toml"), "--stream",
                                 "--out", str(tmp_path / "bridged")], stdout=subprocess.PIPE)
        t0 = time.monotonic()
        stats = lv.pump(proc.stdout, feed, speed=20.0)
        wall = time.monotonic() - t0
        assert proc.wait() == 0 and stats["ended"]
        reader.join(30.0)
        late = _sse_messages(port)
        assert wall == pytest.approx(stats["t_last"] / 20.0, abs=0.6)
        for msgs in (early["m"], late):
            assert [m["type"] for m in msgs][0] == "header" and msgs[-1]["type"] == "end"
            assert len(msgs) == len(lines)
            ts = [m["v"][0] for m in msgs if m["type"] == "sample"]
            assert all(b > a for a, b in zip(ts, ts[1:]))
        assert [json.dumps(m) for m in early["m"][1:]] == [json.dumps(json.loads(x)) for x in lines[1:]]
        for f in FILES:
            assert (d / "plain" / f).read_bytes() == (tmp_path / "bridged" / f).read_bytes(), f
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        conn.request("GET", "/replay.json")
        assert conn.getresponse().status == 404  # live mode serves no replay file
    finally:
        server.shutdown()
        server.server_close()

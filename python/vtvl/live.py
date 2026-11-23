"""Watch a run while it is simulated (Phase 10c; requirements VIS-06, VIS-07, VIS-09).

    python -m vtvl.live <scenario.toml> [--speed 1] [--out DIR] [--port 8765]
                        [--no-browser] [--start-now] [--sim PATH] [--fsw-process PATH]

Starts `vtvl_sim <scenario> --stream` (with `--out DIR` it also writes the usual files),
reads its stream (one JSON object per line: header, samples, events, end) and passes
each message to the viewer by Server-Sent Events, paced so that simulated time runs at
`speed` times real time (decision P10-07). By default the simulation starts when the
browser connects, so the flight is seen from the start.

Pacing only delays reading: when the bridge is not reading, the pipe fills and the
simulator waits at its next write. Nothing flows back, so the run's results are those of
a run without the stream (VIS-07; tested).
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import threading
import time
import webbrowser
from pathlib import Path

from vtvl import viewer as vw

REPO = Path(__file__).resolve().parents[2]
CANDIDATES = ["build/windows-msvc/Release/vtvl_sim.exe", "build/windows-msvc/Debug/vtvl_sim.exe",
              "build/linux-gcc/vtvl_sim", "build/linux-clang/vtvl_sim"]


def find_sim(explicit: str | None = None) -> Path:
    for c in [explicit, os.environ.get("VTVL_SIM_EXE")] + [str(REPO / p) for p in CANDIDATES]:
        if c and Path(c).is_file():
            return Path(c)
    raise FileNotFoundError("vtvl_sim not found: build it, or pass --sim PATH")


def pump(stream, feed: vw.LiveFeed, speed: float, clock=time.monotonic, sleep=time.sleep) -> dict:
    """Pass every line of `stream` to `feed`, releasing each sample when the wall clock
    reaches its simulated time divided by `speed` (measured from the first sample).
    Returns counts for checking: lines, samples, events, and the last sample time."""
    stats = {"lines": 0, "samples": 0, "events": 0, "t_last": None, "ended": False}
    wall0 = sim0 = None
    for raw in stream:
        line = raw.decode("utf-8").strip() if isinstance(raw, bytes) else raw.strip()
        if not line:
            continue
        msg = json.loads(line)
        kind = msg.get("type")
        if kind == "header":
            msg["live_speed"] = speed  # the viewer advances its clock at this rate
            line = json.dumps(msg)
        elif kind == "sample":
            t = msg["v"][0]
            if wall0 is None:
                wall0, sim0 = clock(), t
            else:
                wait = wall0 + (t - sim0) / speed - clock()
                if wait > 0:
                    sleep(wait)
            stats["samples"] += 1
            stats["t_last"] = t
        elif kind == "event":
            stats["events"] += 1
        elif kind == "end":
            stats["ended"] = True
        feed.publish(line)
        stats["lines"] += 1
    feed.close()
    return stats


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m vtvl.live", description="VTVL live viewer")
    ap.add_argument("scenario")
    ap.add_argument("--speed", type=float, default=1.0, help="simulated seconds per real second (default 1)")
    ap.add_argument("--out", help="also write the run's files to this folder")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--start-now", action="store_true", help="do not wait for the browser to connect")
    ap.add_argument("--sim", help="path to vtvl_sim")
    ap.add_argument("--fsw-process", help="run the flight software as this program (SIL)")
    a = ap.parse_args(argv)
    if not a.speed > 0:
        print("live: --speed must be positive", file=sys.stderr)
        return 2
    try:
        sim = find_sim(a.sim)
        feed = vw.LiveFeed()
        server = vw.make_live_server(feed, a.port)
    except (FileNotFoundError, vw.ViewerError, OSError) as e:
        print(f"live: {e}", file=sys.stderr)
        return 1
    url = f"http://{vw.HOST}:{server.server_address[1]}/?live"
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"live: {url}  (Ctrl+C to stop)")
    if not a.no_browser:
        webbrowser.open(url)
    if not a.start_now:
        print("live: waiting for the browser to connect ...")
        feed.wait_for_client()
    cmd = [str(sim), a.scenario, "--stream"] + (["--out", a.out] if a.out else []) + \
          (["--fsw-process", a.fsw_process] if a.fsw_process else [])
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    try:
        stats = pump(proc.stdout, feed, a.speed)
        code = proc.wait()
        print(f"live: run finished (exit {code}), {stats['samples']} samples, {stats['events']} events; "
              "the page keeps the run for replay. Ctrl+C to stop.")
        while True:
            time.sleep(3600)
    except KeyboardInterrupt:
        pass
    finally:
        if proc.poll() is None:
            proc.kill()
        server.shutdown()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

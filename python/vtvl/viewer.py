"""Serve the replay viewer for one run (Phase 10b; requirements VIS-02, VIS-09).

    python -m vtvl.viewer <run folder> [--port 8765] [--no-browser]

Serves the viewer (the repository's viewer/ folder) and the run's replay.json from
127.0.0.1 only, so nothing outside this computer can reach it (VIS-09), then opens the
default browser. Browsers refuse ES modules from file://, hence a server.

Before serving it checks the vendored Three.js files against viewer/vendor/SHA256SUMS
(decision P10-04) and the replay file against its schema; either failing stops it.

Only these paths are served: the files of viewer/ (and viewer/vendor/) by exact name,
and /replay.json. Anything else, including any path with '..', is 404.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
import threading
import webbrowser
from functools import partial
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from vtvl import replay as rp

VIEWER_DIR = Path(__file__).resolve().parents[2] / "viewer"
HOST = "127.0.0.1"
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
         ".mjs": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8",
         ".json": "application/json", ".txt": "text/plain; charset=utf-8"}


class ViewerError(RuntimeError):
    """The viewer cannot be served (missing or altered files, a bad replay)."""


def check_vendor(viewer_dir: Path = VIEWER_DIR) -> list[str]:
    """Compare viewer/vendor/* with SHA256SUMS; return the checked file names."""
    sums = viewer_dir / "vendor" / "SHA256SUMS"
    if not sums.is_file():
        raise ViewerError(f"{sums} is missing")
    names = []
    for line in sums.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        digest, name = line.split()
        path = viewer_dir / "vendor" / name
        if not path.is_file():
            raise ViewerError(f"{path} is missing: download it as described in docs/learning/PHASE10B_WALKTHROUGH.md")
        actual = hashlib.sha256(path.read_bytes()).hexdigest()
        if actual != digest.lower():
            raise ViewerError(f"{path} does not match its recorded SHA-256 (expected {digest}, got {actual})")
        names.append(name)
    return names


def allowed_files(viewer_dir: Path) -> dict[str, Path]:
    """URL path -> file, for every file the server may send from viewer/."""
    files = {}
    for sub in (viewer_dir, viewer_dir / "vendor"):
        for p in sub.iterdir():
            if p.is_file() and p.suffix in TYPES and p.name != "SHA256SUMS":
                files["/" + p.relative_to(viewer_dir).as_posix()] = p
    files["/"] = viewer_dir / "index.html"
    return files


class LiveFeed:
    """Messages of a live run (Phase 10c), kept in order so a browser that connects late
    receives everything from the start. Written by one thread, read by many."""

    def __init__(self):
        self.messages: list[str] = []
        self.done = False
        self.clients = 0
        self.cond = threading.Condition()

    def publish(self, line: str) -> None:
        with self.cond:
            self.messages.append(line)
            self.cond.notify_all()

    def close(self) -> None:
        with self.cond:
            self.done = True
            self.cond.notify_all()

    def wait_for_client(self, timeout: float | None = None) -> bool:
        with self.cond:
            return self.cond.wait_for(lambda: self.clients > 0, timeout)


class Handler(BaseHTTPRequestHandler):
    def __init__(self, *args, files: dict[str, Path], replay_path: Path | None = None,
                 feed: LiveFeed | None = None, **kw):
        self.files = files
        self.replay_path = replay_path
        self.feed = feed
        super().__init__(*args, **kw)

    def do_GET(self):  # noqa: N802 (http.server naming)
        path = self.path.split("?", 1)[0].split("#", 1)[0]
        if path == "/live" and self.feed is not None and ".." not in path:
            self._stream()
            return
        if path == "/replay.json" and self.replay_path is not None:
            target = self.replay_path
        else:
            target = self.files.get(path)
        if target is None or ".." in path:
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        body = target.read_bytes()
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", TYPES.get(target.suffix, "application/octet-stream"))
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _stream(self):
        """Server-Sent Events: every message of the feed, from the first, as it comes
        (one-way: nothing the browser sends reaches the simulation, VIS-07)."""
        feed = self.feed
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        with feed.cond:
            feed.clients += 1
            feed.cond.notify_all()
        i = 0
        try:
            while True:
                with feed.cond:
                    feed.cond.wait_for(lambda: len(feed.messages) > i or feed.done, timeout=15.0)
                    batch = feed.messages[i:]
                    done = feed.done and len(feed.messages) == i + len(batch)
                if batch:
                    self.wfile.write("".join(f"data: {m}\n\n" for m in batch).encode())
                    i += len(batch)
                elif not done:
                    self.wfile.write(b": keep-alive\n\n")
                self.wfile.flush()
                if done:
                    return
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            return

    def log_message(self, fmt, *args):  # quiet: one line per error only
        if len(args) > 1 and str(args[1]).startswith(("4", "5")):
            sys.stderr.write("viewer: " + fmt % args + "\n")


def make_server(run_dir: str | Path, port: int = 8765, viewer_dir: Path = VIEWER_DIR) -> ThreadingHTTPServer:
    """Check everything, then return a server bound to 127.0.0.1:port (0: any free port)."""
    run = Path(run_dir)
    replay_path = run / "replay.json" if run.is_dir() else run
    if not replay_path.is_file():
        raise ViewerError(f"{replay_path} not found: run vtvl_sim <scenario> --out <folder> first")
    try:
        rp.check(json.loads(replay_path.read_text()))
    except (rp.ReplayError, json.JSONDecodeError) as e:
        raise ViewerError(f"{replay_path}: {e}") from e
    check_vendor(viewer_dir)
    handler = partial(Handler, files=allowed_files(viewer_dir), replay_path=replay_path)
    server = ThreadingHTTPServer((HOST, port), handler)
    server.daemon_threads = True
    return server


def make_live_server(feed: LiveFeed, port: int = 8765, viewer_dir: Path = VIEWER_DIR) -> ThreadingHTTPServer:
    """The viewer with a live feed at /live instead of a replay file (Phase 10c)."""
    check_vendor(viewer_dir)
    handler = partial(Handler, files=allowed_files(viewer_dir), feed=feed)
    server = ThreadingHTTPServer((HOST, port), handler)
    server.daemon_threads = True
    return server


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m vtvl.viewer", description="VTVL replay viewer")
    ap.add_argument("run", help="run folder written by vtvl_sim --out (or its replay.json)")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-browser", action="store_true", help="do not open a browser")
    a = ap.parse_args(argv)
    try:
        server = make_server(a.run, a.port)
    except (ViewerError, OSError) as e:
        print(f"viewer: {e}", file=sys.stderr)
        return 1
    url = f"http://{HOST}:{server.server_address[1]}/"
    print(f"viewer: {url}  (Ctrl+C to stop)")
    if not a.no_browser:
        threading.Timer(0.5, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

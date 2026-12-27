"""Live viewer server.

Serves the viewer page and tells it which part files exist and when each last changed.
Local only (127.0.0.1). Run:  .venv\\Scripts\\python.exe live\\server.py
"""
from __future__ import annotations

import json
import os
import re
import sys
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent
DATA = ROOT / "data"


def port() -> int:
    """The number given on the command line, or PORT in design/project.py."""
    if len(sys.argv) > 1:
        return int(sys.argv[1])
    m = re.search(r"^PORT = (\d+)", (ROOT.parent / "design" / "project.py").read_text(encoding="utf-8"), re.M)
    return int(m.group(1)) if m else 4177


PORT = port()


def read_state() -> dict:
    """List every part file with its modification stamp, plus feed lines and headline numbers."""
    parts, feed = [], []
    DATA.mkdir(exist_ok=True)
    with os.scandir(DATA) as subs:
        for sub in subs:
            if not sub.is_dir():
                continue
            with os.scandir(sub.path) as files:
                for f in files:
                    if sub.name == "_feed" and f.name.endswith(".jsonl"):
                        feed += tail(Path(f.path))
                    elif not sub.name.startswith("_") and f.name.endswith(".part"):
                        parts.append([f"{sub.name}/{f.name[:-5]}", f.stat().st_mtime_ns // 1_000_000])
    feed.sort(key=lambda e: e.get("t", 0))
    meta = {}
    try:
        meta = json.loads((DATA / "_meta.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        pass
    spin = {}
    try:
        spin = json.loads((DATA / "_spin.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        pass
    version = "-".join(str((ROOT / f).stat().st_mtime_ns) for f in ("index.html", "viewer.js"))
    return {"parts": parts, "feed": feed[-60:], "meta": meta, "spin": spin, "version": version}


def tail(path: Path, keep: int = 60) -> list[dict]:
    out = []
    try:
        for line in path.read_text(encoding="utf-8").splitlines()[-keep:]:
            try:
                out.append(json.loads(line))
            except ValueError:
                continue  # a half-written line; it will be complete on the next poll
    except OSError:
        pass
    return out


class Handler(SimpleHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(ROOT), **kwargs)

    def do_GET(self):
        if self.path.split("?")[0] != "/api/state":
            return super().do_GET()
        body = json.dumps(read_state(), separators=(",", ":")).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    print(f"live viewer on http://127.0.0.1:{PORT}", flush=True)
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()

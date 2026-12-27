"""Start a machine-design project: copy the starter, make its own Python environment, and prove the whole chain works.

  python new_project.py "F:/work/winch" --title "250 kg hand winch"
  python new_project.py <folder> --check        run the proof again on an existing project

Needs Python 3.10 to 3.13 (uv is used when present). Never overwrites an existing project.
"""
import argparse
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
NEEDS = ["build123d>=0.14,<0.16", "numpy", "scipy", "pillow", "openpyxl"]


def run(cmd, cwd, **kw):
    r = subprocess.run([str(c) for c in cmd], cwd=cwd, capture_output=True, text=True, encoding="utf-8", errors="replace", **kw)
    if r.returncode:
        raise SystemExit(f"failed: {' '.join(map(str, cmd))}\n{(r.stdout + r.stderr)[-2500:]}")
    return r.stdout


def python_of(root):
    return root / ".venv" / ("Scripts/python.exe" if os.name == "nt" else "bin/python")


def install(root):
    uv = shutil.which("uv")
    if uv:
        run([uv, "venv", "--python", "3.11", ".venv"], root)
        run([uv, "pip", "install", "--python", python_of(root), *NEEDS], root)
    else:
        if not (3, 10) <= sys.version_info[:2] <= (3, 13):
            raise SystemExit("this Python is too old or too new for the CAD library: install uv, or run this script with Python 3.10 to 3.13")
        run([sys.executable, "-m", "venv", ".venv"], root)
        run([python_of(root), "-m", "pip", "install", "-q", *NEEDS], root)


def answers(port):
    """What a server on this port says, or None when nothing listens there."""
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=2) as r:
            return json.load(r)
    except (OSError, ValueError):
        return None


def free_port(first=4177):
    for p in range(first, first + 200):
        with socket.socket() as s:
            if s.connect_ex(("127.0.0.1", p)):
                return p
    raise SystemExit("no free port found")


def check(root):
    """Build the example, test it, picture it, draw it, export it and pack the page. Independent steps run side by side."""
    py = python_of(root)
    text = (root / "design" / "project.py").read_text(encoding="utf-8")
    port, title = int(re.search(r"^PORT = (\d+)", text, re.M).group(1)), re.search(r"^TITLE = (.+)$", text, re.M).group(1)
    mod = lambda m, *a: ["-m", f"design.{m}", *a]
    stages = [[("solvers", mod("calc.selfcheck")), ("project", mod("project"))], [("model", mod("parts.example"))],
              [("zones", mod("tools.zones", "example")), ("overlaps", mod("tools.clash", "example", "--workers", "2")), ("picture", mod("tools.shot", "shots/example.png", "--cut", "y@0-")),
               ("drawing", mod("drawings.build_all")), ("CAD file", mod("tools.step", "example")), ("parts list", mod("tools.bom")), ("page", mod("tools.bundle"))]]

    def one(job):
        t = time.time()
        out = run([py, *job[1]], root, timeout=300).strip().splitlines()
        return f"  ok  {job[0]:10s} {time.time() - t:5.1f} s   {out[-1][:120] if out else ''}"
    server = None
    try:
        for k, jobs in enumerate(stages):
            if k == 1 and (s := answers(port)) is None:
                server = subprocess.Popen([str(py), "live/server.py"], cwd=root, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                time.sleep(1.5)
            elif k == 1 and repr(s.get("meta", {}).get("title")) != title:
                raise SystemExit(f"port {port} belongs to another project: change PORT in design/project.py")
            with ThreadPoolExecutor(4) as ex:
                for line in ex.map(one, jobs):
                    print(line, flush=True)
    finally:
        if server:
            server.terminate()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("--title", default="Untitled machine")
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    root = Path(a.folder).expanduser().resolve()
    if not a.check:
        if (root / "design").exists():
            raise SystemExit(f"{root} already holds a project: use --check to test it")
        shutil.copytree(HERE / "assets" / "starter", root, dirs_exist_ok=True, ignore=shutil.ignore_patterns("__pycache__"))
        p = root / "design" / "project.py"
        p.write_text(p.read_text(encoding="utf-8").replace('TITLE = "Untitled machine"', f"TITLE = {a.title!r}").replace("PORT = 4177", f"PORT = {free_port()}"), encoding="utf-8")
        p = root / "share" / "index.html"
        safe = a.title.replace("&", "&amp;").replace("<", "&lt;")
        p.write_text(p.read_text(encoding="utf-8").replace("{{TITLE}}", safe), encoding="utf-8")
        for d in ("build", "cache", "shots", "out"):
            (root / d).mkdir(exist_ok=True)
        (root / ".gitignore").write_text(".venv/\n.shots/\ncache/\nbuild/\nshots/\nlive/data/\nshare/model/\n__pycache__/\n", encoding="utf-8")
        print("copied. Installing the CAD library, a few hundred MB the first time", flush=True)
        install(root)
    check(root)
    print(f"ready: {root}\n  live screen: {python_of(root)} live/server.py   (run it from the project folder)")


if __name__ == "__main__":
    main()

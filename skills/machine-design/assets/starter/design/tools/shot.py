"""Take a still picture of the model through the live viewer, without touching the window the user is watching.

  python -m design.tools.shot out.png --only gearbox --view iso --cut y@0 --explode 0.4
Views: iso iso2 side far end front top bottom, or give --az and --el. Side looks from -Y with +X to the right.
Cut y@0 removes everything above Y = 0; add a trailing minus (y@0-) to remove everything below it instead.
--part PN[,PN] frames those parts; --box x0,x1,y0,y1,z0,z1 frames a region in mm.
"""
from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
import tempfile
import urllib.parse
from pathlib import Path

from .. import project

VIEWS = {"iso": (-35, 24), "iso2": (40, 24), "side": (0, 0), "far": (180, 0), "end": (90, 0), "front": (-90, 0), "top": (0, 89.9), "bottom": (0, -89.9)}
TMP = Path(__file__).resolve().parents[2] / ".shots"


def browser() -> str:
    """A Chromium browser to draw with, on any system. BROWSER_EXE overrides the search."""
    import os
    names = [os.environ.get("BROWSER_EXE", ""), r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe", r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
             r"C:\Program Files\Google\Chrome\Application\chrome.exe", "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
             "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge"]
    names += [shutil.which(n) or "" for n in ("google-chrome", "chromium", "chromium-browser", "microsoft-edge", "chrome")]
    for n in names:
        if n and Path(n).exists():
            return n
    raise RuntimeError("no Chrome, Edge or Chromium found: set BROWSER_EXE to one")


def shot(out, *, only=None, hide=None, view="iso", az=None, el=None, cut=None, explode=0.0, part=None, box=None, zoom=1.06, size=(1600, 1000),
         covers=True, floor=True, fov=24, port=None, timeout=75):
    port = port or project.PORT
    a, e = VIEWS[view]
    q = dict(shot=1, az=a if az is None else az, el=e if el is None else el, explode=explode, zoom=zoom, fov=fov)
    for k, v in dict(only=only, hide=hide, cut=cut, part=part, box=box).items():
        if v:
            q[k] = v
    if not covers:
        q["covers"] = 0
    if not floor:
        q["floor"] = 0
    out = Path(out).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    out.unlink(missing_ok=True)
    TMP.mkdir(exist_ok=True)
    profile = tempfile.mkdtemp(dir=TMP)                 # a throwaway browser profile, never the user's own
    exe = browser()
    angle = ["--use-angle=d3d11"] if sys.platform == "win32" else []
    try:
        subprocess.run([exe, "--headless=new", *angle, "--hide-scrollbars", "--mute-audio", "--no-first-run", "--disable-extensions",
                        f"--user-data-dir={profile}", f"--window-size={size[0]},{size[1]}", "--virtual-time-budget=300000",
                        f"--screenshot={out}", f"http://127.0.0.1:{port}/?{urllib.parse.urlencode(q)}"], timeout=timeout, capture_output=True)
    finally:
        shutil.rmtree(profile, ignore_errors=True)
    if not out.exists():
        raise RuntimeError("no picture was produced")
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    for k in ("only", "hide", "cut", "part", "box"):
        ap.add_argument(f"--{k}")
    ap.add_argument("--view", default="iso", choices=VIEWS)
    for k in ("az", "el"):
        ap.add_argument(f"--{k}", type=float)
    ap.add_argument("--explode", type=float, default=0.0)
    ap.add_argument("--zoom", type=float, default=1.06)
    ap.add_argument("--size", default="1600x1000")
    ap.add_argument("--nocovers", action="store_true")
    ap.add_argument("--nofloor", action="store_true")
    a = ap.parse_args()
    w, h = a.size.lower().split("x")
    print(shot(a.out, only=a.only, hide=a.hide, view=a.view, az=a.az, el=a.el, cut=a.cut, explode=a.explode, part=a.part, box=a.box, zoom=a.zoom,
               size=(int(w), int(h)), covers=not a.nocovers, floor=not a.nofloor))
    sys.exit(0)

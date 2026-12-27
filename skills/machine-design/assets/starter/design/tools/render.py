"""Photograph-like stills with Blender Cycles on the graphics card.

  python -m design.tools.render out/renders/hero.png --az -38 --el 14 --size 2560x1440
Same --only, --hide, --cut, --box and --explode meanings as tools.shot. --light studio gives a plain backdrop.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def blender() -> str:
    """Blender's program file: BLENDER_EXE, the search path, or the usual install places, newest first."""
    names = [os.environ.get("BLENDER_EXE", ""), shutil.which("blender") or "", "/Applications/Blender.app/Contents/MacOS/Blender"]
    names += [str(p) for p in sorted(Path(r"C:\Program Files\Blender Foundation").glob("Blender */blender.exe"), reverse=True)] if os.name == "nt" else []
    for n in names:
        if n and Path(n).exists():
            return n
    raise RuntimeError("Blender not found. Install it, set BLENDER_EXE, or use tools.shot pictures instead")


def finishes():
    t = (ROOT / "live" / "viewer.js").read_text(encoding="utf-8")
    return {k: (int(c, 16), float(m), float(r)) for k, c, m, r in re.findall(r"(\w+):\[0x([0-9a-f]{6}),([\d.]+),([\d.]+)\]", t)}


def render(out, *, only=None, hide=None, az=-35.0, el=18.0, fov=24.0, zoom=1.05, size=(2560, 1440), samples=192, cut=None, explode=0.0, covers=True,
           box=None, light="sky", ground=True, ground_z=0.0, ground_color=(0.36, 0.35, 0.33), sun=(140, 34), sky=0.12, exposure=0.0, studio=(0.8, 0.8, 0.79), timeout=580, data=None):
    data = Path(data) if data else ROOT / "live" / "data"
    subs = only.split(",") if only else sorted(p.name for p in data.iterdir() if p.is_dir() and not p.name.startswith("_"))
    subs = [s for s in subs if s not in (hide or "").split(",")]
    if cut:
        a, v, f = re.match(r"^([xyz])@(-?[\d.]+)(-?)$", cut).groups()
        cut = (a, float(v), bool(f))
    out = Path(out).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    job = dict(data=str(data), subs=subs, finish=finishes(), az=az, el=el, fov=fov, zoom=zoom, size=size, samples=samples, cut=cut, explode=explode, covers=covers, box=box,
               light=light, ground=ground, ground_z=ground_z, ground_color=ground_color, sun=sun, sky=sky, exposure=exposure, studio=studio, out=str(out))
    t = time.time()
    exe = blender()
    r = subprocess.run([str(exe), "-b", "--factory-startup", "-noaudio", "-P", str(Path(__file__).with_name("blender_scene.py")), "--", json.dumps(job)],
                       capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=timeout)
    if not out.exists():
        raise RuntimeError((r.stdout + r.stderr)[-1800:])
    info = [l for l in r.stdout.splitlines() if l.startswith(("objects", "rendering on"))]
    return f"{out}  {time.time()-t:.0f} s  {'; '.join(info)}"


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("out")
    for k in ("only", "hide", "cut"):
        p.add_argument(f"--{k}")
    for k, d in (("az", -35), ("el", 18), ("fov", 24), ("zoom", 1.05), ("explode", 0), ("sky", 0.12), ("exposure", 0), ("ground_z", 0)):
        p.add_argument(f"--{k}", type=float, default=d)
    p.add_argument("--size", default="2560x1440")
    p.add_argument("--samples", type=int, default=192)
    p.add_argument("--box")
    p.add_argument("--sun", default="140,34")
    p.add_argument("--light", default="sky", choices=["sky", "studio"])
    p.add_argument("--nocovers", action="store_true")
    p.add_argument("--noground", action="store_true")
    a = p.parse_args()
    print(render(a.out, only=a.only, hide=a.hide, az=a.az, el=a.el, fov=a.fov, zoom=a.zoom, size=tuple(map(int, a.size.split("x"))), samples=a.samples, cut=a.cut, explode=a.explode,
                 covers=not a.nocovers, box=[float(v) for v in a.box.split(",")] if a.box else None, light=a.light, ground=not a.noground, ground_z=a.ground_z,
                 sun=tuple(map(float, a.sun.split(","))), sky=a.sky, exposure=a.exposure))

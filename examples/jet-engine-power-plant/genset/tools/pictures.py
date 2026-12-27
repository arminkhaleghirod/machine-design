"""The report's still pictures, rendered from the finished model.  python -m genset.tools.pictures [name ...] [--draft]

Full size PNG files go to out/renders, lighter copies for the page to share/img.
"""
from __future__ import annotations

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from .render import render

ROOT = Path(__file__).resolve().parents[2]
SHAFT = "engine_cold,engine_hot,engine_ext,couplings,gearbox,generator,baseplate"
VIEWS = dict(
    plant=dict(az=-40, el=7.5, fov=26, zoom=0.98, size=(2560, 1360), box=[-8200, 10400, -5200, 4200, -2600, 11800], ground_color=(0.17, 0.165, 0.155), sun=(118, 30)),
    engine=dict(only="engine_cold,engine_hot", az=-8, el=6, fov=18, zoom=0.88, size=(2560, 1280), cut="y@0-", box=[2050, 4900, -700, 700, 1290, 2610], light="studio", ground=False, exposure=0.55),
    gearbox=dict(only="gearbox,couplings", az=-32, el=30, fov=20, zoom=0.84, size=(2000, 1250), covers=False, box=[-1000, 1100, -430, 1340, 1150, 2560], light="studio", ground=False),
    shaftline=dict(only=SHAFT, az=-6, el=52, fov=20, zoom=1.0, size=(2560, 1100), cut="z@1948", box=[-6300, 5000, -1300, 1900, 1900, 1950], light="studio", ground=False),
    turbine_room=dict(only="engine_cold,engine_hot,engine_ext,couplings,baseplate", az=-146, el=16, fov=22, zoom=0.86, size=(2000, 1250), box=[2100, 5000, -900, 900, 700, 3300], light="studio", ground=False),
)


def one(name, draft=False):
    from PIL import Image
    k = dict(VIEWS[name], samples=32 if draft else 224)
    if draft:
        k["size"] = tuple(v // 2 for v in k["size"])
    out = ROOT / ("cache/rt" if draft else "out/renders") / f"{name}.png"
    if k.get("only"):
        k["only"] = ",".join(s for s in k["only"].split(",") if (ROOT / "live" / "data" / s).exists())
    line = render(out, **k)
    if not draft:
        (ROOT / "share" / "img").mkdir(exist_ok=True)
        im = Image.open(out).convert("RGB")
        im.resize((2000, round(2000 * im.height / im.width)), Image.LANCZOS).save(ROOT / "share" / "img" / f"{name}.jpg", quality=86, optimize=True)
    return line


if __name__ == "__main__":
    names = [a for a in sys.argv[1:] if not a.startswith("-")] or list(VIEWS)
    with ThreadPoolExecutor(2) as ex:
        for r in ex.map(lambda n: one(n, "--draft" in sys.argv), names):
            print(r, flush=True)

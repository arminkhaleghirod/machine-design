"""The report's still pictures, rendered from the finished model.  python -m design.tools.pictures [name ...] [--draft]

Full size PNG files go to out/renders, lighter copies for the page to share/img.
"""
from __future__ import annotations

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from .. import project
from .render import render

ROOT = Path(__file__).resolve().parents[2]
VIEWS = project.PICTURES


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

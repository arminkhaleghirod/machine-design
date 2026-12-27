"""Find flicker: two pictures a hair apart, and a map of pixels that jump far more than their neighbourhood moved.

  python -m genset.tools.flicker name --az -34 --el 17 [--only a,b] [--box x0,x1,y0,y1,z0,z1] [--cut z@1948]
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter

from .shot import shot


def main():
    p = argparse.ArgumentParser()
    p.add_argument("name"); p.add_argument("--az", type=float, default=-34); p.add_argument("--el", type=float, default=17)
    for k in ("only", "box", "cut", "hide"):
        p.add_argument(f"--{k}")
    p.add_argument("--step", type=float, default=0.05)
    a = p.parse_args()
    out = [Path("shots") / f"fl_{a.name}_{i}.png" for i in (0, 1)]
    kw = dict(only=a.only, box=a.box, cut=a.cut, hide=a.hide, el=a.el, size=(1400, 900))
    with ThreadPoolExecutor(2) as ex:
        list(ex.map(lambda i: shot(out[i], az=a.az + i * a.step, **kw), (0, 1)))
    A, B = (np.asarray(Image.open(o).convert("L"), float) for o in out)
    # a pixel that moved with the picture finds a match nearby; one that flickers does not
    hi = np.asarray(Image.fromarray(A.astype("u1")).filter(ImageFilter.MaxFilter(5)), float)
    lo = np.asarray(Image.fromarray(A.astype("u1")).filter(ImageFilter.MinFilter(5)), float)
    jump = np.maximum(B - hi, lo - B)
    bad = jump > 14
    m = np.stack([np.where(bad, 255, A * 0.45), np.where(bad, 40, A * 0.45), np.where(bad, 20, A * 0.45)], -1).astype("u1")
    im = Image.fromarray(m)
    grow = Image.fromarray((bad * 255).astype("u1")).filter(ImageFilter.MaxFilter(3))
    im.paste((255, 40, 20), mask=grow)
    im.save(Path("shots") / f"fl_{a.name}_map.png")
    print(f"{a.name}: {bad.sum()} flickering pixels ({100*bad.mean():.2f} %)")


if __name__ == "__main__":
    main()

"""List what occupies a box in space, by subsystem.

  python -m design.tools.region 2700 4900 -5400 -1500 800 3900
"""
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from .extent import DATA
import json
import struct


def main(box, skip=()):
    lo, hi = np.array(box[::2], float), np.array(box[1::2], float)

    def one(f):
        raw = f.read_bytes()
        n = struct.unpack("<I", raw[4:8])[0]
        h = json.loads(raw[8:8 + n])
        p = np.frombuffer(raw, "<f4", h["nv"] * 3, 8 + n).reshape(-1, 3)
        m = np.frombuffer(raw, "<f4", h["n"] * 16, len(raw) - h["n"] * 64).reshape(-1, 4, 4).transpose(0, 2, 1)
        c = np.array(np.meshgrid(*np.stack([p.min(0), p.max(0)]).T)).reshape(3, -1)
        k = 0
        for q in m:
            b = q[:3, :3] @ c + q[:3, 3:4]
            if (b.min(1) < hi).all() and (b.max(1) > lo).all():        # box test first, then real vertices
                v = p @ q[:3, :3].T + q[:3, 3]
                k += bool(((v > lo) & (v < hi)).all(1).any())
        return f.parent.name, h["name"], k, h["mass"]
    files = [f for f in DATA.glob("*/*.part") if not f.parent.name.startswith("_") and f.parent.name not in skip]
    with ThreadPoolExecutor(8) as ex:
        rows = [r for r in ex.map(one, files) if r[2]]
    by = {}
    for s, nm, k, mass in rows:
        by.setdefault(s, []).append((mass * k, k, nm))
    for s, l in sorted(by.items(), key=lambda kv: -sum(x[0] for x in kv[1])):
        l.sort(reverse=True)
        print(f"{s}: {sum(x[1] for x in l)} pieces, {sum(x[0] for x in l):.0f} kg. Largest: " + "; ".join(f"{nm}{' x' + str(k) if k > 1 else ''}" for _, k, nm in l[:9]))
    return by


if __name__ == "__main__":
    main([float(a) for a in sys.argv[1:7]])

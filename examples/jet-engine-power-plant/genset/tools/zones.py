"""Check that every part of the named subsystems stays inside its zone, and list the heaviest meshes.

  python -m genset.tools.zones gearbox couplings
"""
import json
import sys

import numpy as np

from .. import layout, live
from .clash import BUILD, load, _shape


def main(subs):
    bad = 0
    for sub in subs:
        z = np.array(layout.ZONES[sub]) if sub in layout.ZONES else None
        lo, hi, tris = np.full(3, 1e9), np.full(3, -1e9), []
        for i in load(sub):
            b = _shape(i["path"])[1]
            c = np.array(np.meshgrid(*b.T)).reshape(3, -1)
            l, h = np.full(3, 1e9), np.full(3, -1e9)
            for m in i["mats"]:
                p = m[:3, :3] @ c + m[:3, 3:4]
                l, h = np.minimum(l, p.min(1)), np.maximum(h, p.max(1))
            lo, hi = np.minimum(lo, l), np.maximum(hi, h)
            if z is not None and ((l < z[:, 0] - 1).any() or (h > z[:, 1] + 1).any()):
                bad += 1
                print(f"  outside zone: {sub}/{i['pn']} {i['name']}  X {l[0]:.0f}..{h[0]:.0f}  Y {l[1]:.0f}..{h[1]:.0f}  Z {l[2]:.0f}..{h[2]:.0f}")
            f = live.DATA / sub / f"{i['pn']}.part"
            if f.exists():
                raw = f.read_bytes()
                n = int.from_bytes(raw[4:8], "little")
                tris.append((json.loads(raw[8:8 + n])["ni"] // 3, i["pn"], i["name"]))
        tris.sort(reverse=True)
        print(f"{sub}: X {lo[0]:.0f}..{hi[0]:.0f}  Y {lo[1]:.0f}..{hi[1]:.0f}  Z {lo[2]:.0f}..{hi[2]:.0f};  unique triangles {sum(t[0] for t in tris):,}; heaviest "
              + ", ".join(f"{p} {n} {t:,}" for t, p, n in tris[:4]))
    return bad


if __name__ == "__main__":
    sys.exit(1 if main(sys.argv[1:]) else 0)

"""World extents of every part on the live screen, read straight from the mesh files. Flags strays outside the site."""
import json
import struct
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parents[2] / "live" / "data"
from .. import project  # noqa: E402

SITE = np.array(project.SITE if project.SITE else [[-1e9, 1e9]] * 3, float)


def one(f):
    raw = f.read_bytes()
    n = struct.unpack("<I", raw[4:8])[0]
    h = json.loads(raw[8:8 + n])
    p = np.frombuffer(raw, "<f4", h["nv"] * 3, 8 + n).reshape(-1, 3)
    m = np.frombuffer(raw, "<f4", h["n"] * 16, len(raw) - h["n"] * 64).reshape(-1, 4, 4).transpose(0, 2, 1)
    c = np.array(np.meshgrid(*np.stack([p.min(0), p.max(0)]).T)).reshape(3, -1)
    q = m[:, :3, :3] @ c + m[:, :3, 3:4]
    return f.parent.name, h["id"], h["name"], q.min((0, 2)), q.max((0, 2)), h["n"], h["ni"] // 3


def main(subs):
    files = [f for f in DATA.glob("*/*.part") if not f.parent.name.startswith("_") and (not subs or f.parent.name in subs)]
    with ThreadPoolExecutor(8) as ex:
        rows = list(ex.map(one, files))
    by = {}
    for s, i, nm, lo, hi, n, t in rows:
        e = by.setdefault(s, [np.full(3, 1e12), np.full(3, -1e12), 0, 0])
        e[0], e[1] = np.minimum(e[0], lo), np.maximum(e[1], hi)
        e[2] += t; e[3] += t * n
        if not np.isfinite([*lo, *hi]).all() or (lo < SITE[:, 0]).any() or (hi > SITE[:, 1]).any():
            print(f"  STRAY {s}/{i} {nm}: from {np.round(lo).tolist()} to {np.round(hi).tolist()}")
    for s, (lo, hi, t, d) in sorted(by.items()):
        print(f"{s:12s} X {lo[0]:8.0f}..{hi[0]:7.0f}  Y {lo[1]:7.0f}..{hi[1]:6.0f}  Z {lo[2]:6.0f}..{hi[2]:6.0f}   {t:9,d} unique triangles, {d:11,d} drawn")


if __name__ == "__main__":
    main(sys.argv[1:])

"""Find parts that occupy the same space.

  python -m design.tools.clash gearbox couplings          every pair inside and between these subsystems
  python -m design.tools.clash --against baseplate lube   only pairs between the first group and the ones after it
Repeated parts are sampled (--per-pair, default 6 placements spread through the pattern; 0 checks all of them).
Faces that only touch are fine. Overlaps are reported as volumes in mm3.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np

BUILD = Path(__file__).resolve().parents[2] / "build"
_shapes = {}


def load(sub):
    data = json.loads((BUILD / sub / "items.json").read_text(encoding="utf-8"))
    return [dict(sub=sub, pn=i["pn"], name=i["name"], mats=np.array(i["matrices"]), path=str(BUILD / sub / f"{i['pn']}.brep")) for i in data["items"]]


def _shape(path):
    if path not in _shapes:
        from build123d import import_brep
        s = import_brep(path)
        b = s.bounding_box()
        _shapes[path] = (s, np.array([[b.min.X, b.min.Y, b.min.Z], [b.max.X, b.max.Y, b.max.Z]]), s.volume)
    return _shapes[path]


def bounds(path):
    return path, _shape(path)[1]


def _loc(m):
    from build123d import Location
    from OCP.gp import gp_Trsf
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in rigid(m)[:3].ravel()])
    return Location(t)


def rigid(m):
    """The nearest exact rotation. A matrix rounded to a few digits is very slightly a stretch as well, and the kernel's
    overlap test then silently answers zero for parts that really do overlap."""
    m = np.array(m, float)
    u, _, w = np.linalg.svd(m[:3, :3])
    m[:3, :3] = u @ w
    return m


def self_test():
    """A rod straight through a plate, at odd angles, saved the way real parts are. The answer is known."""
    import tempfile
    from build123d import Box, Cylinder, Location, export_brep
    from ..live import loc_matrix
    want = float(np.pi * 100 * 20)
    with tempfile.TemporaryDirectory(dir=BUILD) as d:
        a, b = str(Path(d) / "a.brep"), str(Path(d) / "b.brep")
        export_brep(Box(100, 60, 20), a); export_brep(Cylinder(10, 80), b)
        for ang in ((0, 0, 0), (30, 0, 0), (17, 23, 41), (51.4286, 0, 0), (0, 90, 13.85)):
            m = loc_matrix(Location((400, 700, 1950), ang)).round(6)
            got = common((a, m, b, m))[0]
            if isinstance(got, str) or abs(got / want - 1) > 0.001:
                raise SystemExit(f"overlap checker is broken: expected {want:.0f} mm3 at angle {ang}, got {got}")


def common(job):
    pa, ma, pb, mb = job
    a, _, va = _shape(pa)
    b, _, vb = _shape(pb)
    try:
        r = a.moved(_loc(ma)).intersect(b.moved(_loc(mb)))
        if r is None:
            return 0.0, min(va, vb)
        r = r if isinstance(r, (list, tuple)) else [r]
        return float(sum(getattr(x, "volume", 0.0) or 0.0 for x in r)), min(va, vb)
    except Exception as e:                       # report rather than hide a failed test
        return f"{type(e).__name__}: {e}"[:90], min(va, vb)


def run(first, second=(), per_pair=6, workers=8, floor=20.0, share=2e-4, limit=60, quiet=False):
    t0 = time.time()
    items = [dict(i, group=0) for s in first for i in load(s)] + [dict(i, group=1) for s in second for i in load(s)]
    with ProcessPoolExecutor(workers) as ex:
        bb = dict(ex.map(bounds, sorted({i["path"] for i in items}), chunksize=8))
        inst, lo, hi = [], [], []
        for k, i in enumerate(items):
            c = np.array(np.meshgrid(*bb[i["path"]].T)).reshape(3, -1)
            for j, m in enumerate(i["mats"]):
                p = m[:3, :3] @ c + m[:3, 3:4]
                inst.append((k, j)); lo.append(p.min(1)); hi.append(p.max(1))
        lo, hi, inst = np.array(lo) + 0.02, np.array(hi) - 0.02, np.array(inst)
        order = np.argsort(lo[:, 0])
        lo, hi, inst = lo[order], hi[order], inst[order]
        groups = np.array([i["group"] for i in items])[inst[:, 0]]
        pairs = {}
        for n in range(len(inst)):
            end = np.searchsorted(lo[:, 0], hi[n, 0])
            c = np.arange(n + 1, end)
            if len(c) == 0:
                continue
            ok = (lo[c, 1] < hi[n, 1]) & (hi[c, 1] > lo[n, 1]) & (lo[c, 2] < hi[n, 2]) & (hi[c, 2] > lo[n, 2])
            if second:
                ok &= groups[c] != groups[n]
            for m in c[ok]:
                (a, ja), (b, jb) = inst[n], inst[m]
                if a > b:
                    a, ja, b, jb = b, jb, a, ja
                pairs.setdefault((int(a), int(b)), []).append((int(ja), int(jb)))
        jobs = []
        for (a, b), lst in pairs.items():
            if per_pair and len(lst) > per_pair:
                lst = [lst[int(q)] for q in np.linspace(0, len(lst) - 1, per_pair)]
            for ja, jb in lst:
                jobs.append(((a, b, ja, jb), (items[a]["path"], items[a]["mats"][ja], items[b]["path"], items[b]["mats"][jb])))
        fut = {ex.submit(common, j): k for k, j in jobs}
        hits, errs = {}, []
        for f in as_completed(fut):
            a, b, ja, jb = fut[f]
            v, vmin = f.result()
            if isinstance(v, str):
                errs.append((items[a]["pn"], items[b]["pn"], v))
            elif v > max(floor, share * vmin):
                h = hits.setdefault((a, b), [0, 0.0, ja, jb])
                h[0] += 1
                if v > h[1]:
                    h[1:] = [v, ja, jb]
    out = [dict(a=f"{items[a]['sub']}/{items[a]['pn']}", a_name=items[a]["name"], b=f"{items[b]['sub']}/{items[b]['pn']}", b_name=items[b]["name"],
                volume=round(h[1], 1), found=h[0], of=len(pairs[(a, b)]), at=[h[2], h[3]]) for (a, b), h in hits.items()]
    out.sort(key=lambda r: -r["volume"])
    if not quiet:
        print(f"{len(items)} designs, {len(inst)} pieces, {len(jobs)} overlap tests in {time.time()-t0:.0f} s: {len(out)} clashing pairs, {len(errs)} tests failed")
        for r in out[:limit]:
            print(f"  {r['volume']:12.0f} mm3  {r['a']} ({r['a_name']})  x  {r['b']} ({r['b_name']})  placements {r['at']}, {r['found']} of sampled, {r['of']} candidate")
        for e in errs[:10]:
            print("  could not test", e)
    return out, errs


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("subs", nargs="+")
    ap.add_argument("--against", action="store_true")
    ap.add_argument("--per-pair", type=int, default=6)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--limit", type=int, default=60)
    a = ap.parse_args()
    self_test()                                  # never report "no clashes" from a tool that cannot see one
    hits, errs = run(a.subs[:1] if a.against else a.subs, a.subs[1:] if a.against else (), a.per_pair, a.workers, limit=a.limit)
    sys.exit(1 if hits else 0)

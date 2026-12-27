"""Measure a turned part: every cylinder about an axis parallel to X, with its radius and length, plus bolt hole patterns.

  python -m genset.tools.steps gearbox GB-101
"""
import json
import sys
from collections import defaultdict

import numpy as np
from build123d import GeomType, import_brep

from .clash import BUILD


def measure(sub, pn):
    item = next(i for i in json.loads((BUILD / sub / "items.json").read_text(encoding="utf-8"))["items"] if i["pn"] == pn)
    s = import_brep(BUILD / sub / f"{pn}.brep")
    m = np.array(item["matrices"][0])
    cyl, hole = defaultdict(list), defaultdict(list)
    for f in s.faces():
        if f.geom_type != GeomType.CYLINDER:
            continue
        ax = f.axis_of_rotation
        if ax is None:
            continue
        d = np.array([ax.direction.X, ax.direction.Y, ax.direction.Z])
        p = np.array([ax.position.X, ax.position.Y, ax.position.Z])
        b = f.bounding_box()
        if abs(d[0]) > 0.9999:
            r_axis = np.hypot(p[1], p[2])
            key = (round(f.radius, 3), round(b.min.X, 2), round(b.max.X, 2))
            (cyl if r_axis < 0.01 else hole)[key if r_axis < 0.01 else key + (round(r_axis, 2),)].append(np.degrees(np.arctan2(p[1], p[2])) % 360)
        else:
            hole[(round(f.radius, 3), "across", tuple(np.round(d, 2)), round(float(p[0]), 1))].append(0)
    print(f"{pn} {item['name']}: {item['mass']:.1f} kg, placed at X {m[0,3]:.1f} Y {m[1,3]:.1f} Z {m[2,3]:.1f}, box {np.round([*s.bounding_box().min, *s.bounding_box().max],1).tolist()}")
    print("  cylinders dia, x from-to:", "; ".join(f"{2*r:g} [{a:g},{b:g}]" for (r, a, b) in sorted(cyl, key=lambda k: (k[1], k[0]))[:60]))
    for k, v in sorted(hole.items(), key=lambda kv: -len(kv[1]))[:14]:
        print(f"  hole dia {2*k[0]:g} x{len(v)}", k[1:], "first angles", np.round(sorted(v)[:3], 2).tolist())
    return s, item


if __name__ == "__main__":
    for p in sys.argv[2:]:
        measure(sys.argv[1], p)

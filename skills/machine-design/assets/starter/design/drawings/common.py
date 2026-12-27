"""Shared by all sheets: find parts by name, read calculations and checks, ISO 286 fits, and the simplified solids that are drawn."""
from __future__ import annotations

import json
import math
from functools import lru_cache

import numpy as np
from build123d import Compound, GeomType, Location, import_brep

from ..drawing import MeshView, Proj, Sheet, View, pick, scale_text, text_w, wrap      # noqa: F401
from ..kit import BUILD, MAT, ROOT, box, cut, fuse, rev, rod, tube                       # noqa: F401
from .. import layout as L, project

SHEETS = project.SHEETS                                      # number, title, module: the order of the set


# ================================================================ parts and numbers
@lru_cache(maxsize=None)
def items(sub):
    return json.loads((BUILD / sub / "items.json").read_text(encoding="utf-8"))


def item(sub, name, exact=False):
    """A part by its name, or by the start of its name. Part numbers can change; names are what the model is searched by."""
    a = [i for i in items(sub)["items"] if i["name"] == name]
    a = a or ([] if exact else [i for i in items(sub)["items"] if i["name"].startswith(name)])
    if not a:
        raise KeyError(f"no part named {name!r} in {sub}")
    return a[0]


def all_items(sub, name):
    return [i for i in items(sub)["items"] if i["name"].startswith(name)]


@lru_cache(maxsize=None)
def _brep(sub, pn):
    return import_brep(BUILD / sub / f"{pn}.brep")


def solid(sub, name):
    """The finished solid as saved, in its own axes."""
    return _brep(sub, item(sub, name)["pn"])


def loc(m):
    from OCP.gp import gp_Trsf
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in np.asarray(m)[:3].ravel()])
    return Location(t)


def placed(sub, it, k=None):
    """The part where it stands in the package: every placement, or one."""
    it = item(sub, it) if isinstance(it, str) else it
    s = _brep(sub, it["pn"])
    ms = it["matrices"] if k is None else [it["matrices"][k]]
    return [s.moved(loc(m)) for m in ms]


@lru_cache(maxsize=None)
def basis():
    return json.loads((BUILD / "basis.json").read_text(encoding="utf-8"))


@lru_cache(maxsize=None)
def checks(sub):
    return json.loads((BUILD / "checks" / f"{sub}.json").read_text(encoding="utf-8"))


def check(sub, title):
    """One engineering check by the start of its title: value, limit, unit, basis, ok."""
    for r in checks(sub)["rows"]:
        if r["title"].startswith(title):
            return r
    raise KeyError(f"no check {title!r} in {sub}")


def notes_of(sub, *words):
    return [n for n in checks(sub)["notes"] if all(w.lower() in n.lower() for w in words)]


# ================================================================ measuring the finished solids
def turned(s):
    """Every cylinder about an axis along X through the origin: [(diameter, x from, x to)], outside ones and bores told apart, largest first at each place."""
    out = {}
    for f in s.faces():
        if f.geom_type != GeomType.CYLINDER:
            continue
        ax = f.axis_of_rotation
        if ax is None or abs(ax.direction.X) < 0.9999 or math.hypot(ax.position.Y, ax.position.Z) > 0.01:
            continue
        b = f.bounding_box()
        c = f.position_at(0.5, 0.5)
        n = f.normal_at(c)
        outside = n.Y * c.Y + n.Z * c.Z > 0
        k = (round(2 * f.radius, 3), outside)
        a, z = out.get(k + (round((b.min.X + b.max.X) / 2, 1),), (1e9, -1e9))
        out[k + (round((b.min.X + b.max.X) / 2, 1),)] = (min(a, b.min.X), max(z, b.max.X))
    return sorted([dict(d=k[0], outside=k[1], x0=a, x1=z) for k, (a, z) in out.items()], key=lambda q: (q["x0"], -q["d"]))


def dia_at(s, x, outside=True):
    """Diameter of the turned surface at station x, measured on the solid."""
    a = [q["d"] for q in turned(s) if q["outside"] == outside and q["x0"] - 0.01 <= x <= q["x1"] + 0.01]
    if not a:
        raise ValueError(f"no turned surface at x = {x}")
    return max(a) if outside else min(a)


def planes(s, tol=0.05):
    """Stations of all flat faces square to X, with their area, largest first."""
    q = {}
    for f in s.faces():
        if f.geom_type == GeomType.PLANE and abs(abs(f.normal_at().X) - 1) < 1e-6:
            x = round(f.center().X, 2)
            q[x] = q.get(x, 0.0) + f.area
    return q


def holes(s):
    """Hole patterns parallel to X: {(diameter, pitch circle, x from, x to): count}."""
    out = {}
    for f in s.faces():
        if f.geom_type != GeomType.CYLINDER:
            continue
        ax = f.axis_of_rotation
        if ax is None or abs(ax.direction.X) < 0.9999:
            continue
        r = math.hypot(ax.position.Y, ax.position.Z)
        if r < 0.01:
            continue
        b = f.bounding_box()
        k = (round(2 * f.radius, 2), round(2 * r, 1), round(b.min.X, 1), round(b.max.X, 1))
        out.setdefault(k, set()).add(round(math.degrees(math.atan2(ax.position.Z, ax.position.Y)) % 360, 2))
    return {k: len(v) for k, v in out.items()}


def pattern(s, d, bc=None, tol=0.6):
    """Number of holes, exact diameter and pitch circle of the pattern nearest to diameter d."""
    q = [(abs(k[0] - d), k, n) for k, n in holes(s).items() if abs(k[0] - d) <= tol and (bc is None or abs(k[1] - bc) < 1)]
    if not q:
        raise ValueError(f"no holes of {d} found")
    _, k, n = min(q, key=lambda z: (z[0], -z[2]))
    return dict(n=n, d=k[0], bc=k[1], x0=k[2], x1=k[3])


# ================================================================ ISO 286 fits, micrometres
_STEP = (18, 30, 50, 80, 120, 180, 250, 315, 400, 500, 630, 800, 1000, 1250, 1600)
_IT = {5: (8, 9, 11, 13, 15, 18, 20, 23, 25, 27, 32, 36, 40, 47, 55), 6: (11, 13, 16, 19, 22, 25, 29, 32, 36, 40, 44, 50, 56, 66, 78), 7: (18, 21, 25, 30, 35, 40, 46, 52, 57, 63, 70, 80, 90, 105, 125),
       8: (27, 33, 39, 46, 54, 63, 72, 81, 89, 97, 110, 125, 140, 165, 195), 9: (43, 52, 62, 74, 87, 100, 115, 130, 140, 155, 175, 200, 230, 260, 310),
       10: (70, 84, 100, 120, 140, 160, 185, 210, 230, 250, 280, 320, 360, 420, 500), 11: (110, 130, 160, 190, 220, 250, 290, 320, 360, 400, 440, 500, 560, 660, 780)}
_FD = {"m": (7, 8, 9, 11, 13, 15, 17, 20, 21, 23, 26, 30, 34, 40, 48), "k": (1, 2, 2, 2, 3, 3, 4, 4, 4, 5, 0, 0, 0, 0, 0), "n": (12, 15, 17, 20, 23, 27, 31, 34, 37, 40, 44, 50, 56, 66, 78)}
_FU = {"h": (0,) * 15, "g": (6, 7, 9, 10, 12, 14, 15, 17, 18, 20, 22, 24, 26, 28, 30), "f": (16, 20, 25, 30, 36, 43, 50, 56, 62, 68, 76, 80, 86, 98, 110)}
_U = {(24, 30): 48, (30, 40): 60, (40, 50): 70, (50, 65): 87, (65, 80): 102, (560, 630): 660, (630, 710): 740, (710, 800): 840}


def fit(d, zone):
    """Limits of a tolerance zone at diameter d as (upper, lower) in micrometres, ISO 286-1."""
    i = next(k for k, s in enumerate(_STEP) if d <= s)
    letter, grade = zone[0], int(zone[1:])
    it = _IT[grade][i]
    if letter == "H":
        return it, 0
    if letter in _FD:
        return _FD[letter][i] + it, _FD[letter][i]
    if letter in _FU:
        return -_FU[letter][i], -_FU[letter][i] - it
    if letter == "u":
        lo = next(v for (a, b), v in _U.items() if a < d <= b)
        return lo + it, lo
    if letter == "j":
        return it / 2, -it / 2
    raise KeyError(zone)


def lim(d, zone):
    """Fit as lettered on the sheet: zone with its limits in mm."""
    a, b = fit(d, zone)
    f = lambda v: "0" if abs(v) < 0.05 else f"{v/1000:+.3f}".replace("-", "\u2212")
    return f"{zone} ({f(a)} / {f(b)})"


# ================================================================ small drawing helpers
def break_line(S, x1, y1, x2, y2, amp=0.8, step=5.0):
    """Thin wavy line where a view is broken off."""
    n = max(2, int(math.hypot(x2 - x1, y2 - y1) / step))
    ux, uy = (x2 - x1) / n, (y2 - y1) / n
    L_ = math.hypot(ux, uy)
    nx, ny = -uy / L_ * amp, ux / L_ * amp
    d = f"M{x1:.2f} {y1:.2f}"
    for i in range(n):
        s = 1 if i % 2 else -1
        d += f"Q{x1 + ux*(i+.5) + nx*s*2:.2f} {y1 + uy*(i+.5) + ny*s*2:.2f} {x1 + ux*(i+1):.2f} {y1 + uy*(i+1):.2f}"
    S.path(d, 0.18)


def spread(ys, gap):
    """Move numbers apart until neighbours keep a gap, holding their order."""
    o = sorted(range(len(ys)), key=lambda i: ys[i])
    p = [ys[i] for i in o]
    for _ in range(300):
        ok = True
        for i in range(len(p) - 1):
            d = gap - (p[i + 1] - p[i])
            if d > 1e-3:
                p[i] -= d / 2; p[i + 1] += d / 2; ok = False
        if ok:
            break
    out = [0.0] * len(ys)
    for k, i in enumerate(o):
        out[i] = p[k]
    return out


def chart(S, x, y, w, h, curves, xt, yt, title, xlabel, ylabel, size=None, band=0.0):
    """Small line chart: curves as [(points, dash)], xt and yt as tick values with labels. Origin at the lower left corner (x, y)."""
    size = size or S.ts * 0.86
    X0, X1, Y0, Y1 = xt[0][0], xt[-1][0], yt[0][0], yt[-1][0]
    fx, fy = lambda u: x + (u - X0) / (X1 - X0) * w, lambda v: y - (v - Y0) / (Y1 - Y0) * h
    S.rect(x, y - h, x + w, y, 0.25)
    for v, t in xt:
        S.path(f"M{fx(v):.2f} {y}V{y+1.4}", 0.2)
        S.text(fx(v), y + size + 1.6, t, size, "middle")
    for v, t in yt:
        S.path(f"M{x} {fy(v):.2f}H{x-1.4}" + (f"M{x} {fy(v):.2f}H{x+w}" if yt[0][0] < v < yt[-1][0] else ""), 0.1)
        S.text(x - 2.2, fy(v) + size * 0.35, t, size, "end")
    for pts, dash in curves:
        if band:
            up = [(fx(a), fy(min(b + band, Y1))) for a, b in pts] + [(fx(a), fy(max(b - band, Y0))) for a, b in pts[::-1]]
            S.path("M" + "L".join(f"{a:.2f} {b:.2f}" for a, b in up) + "Z", 0, "#dfe3e6")
        S.path("M" + "L".join(f"{fx(a):.2f} {fy(b):.2f}" for a, b in pts), 0.5, dash=dash)
    S.text(x, y - h - 2.4, title, S.ts, bold=True)
    S.text(x + w / 2, y + 2 * size + 3.2, xlabel, size, "middle")
    S.text(x - 9.5, y - h / 2, ylabel, size, "middle", rot=-90)
    return fx, fy

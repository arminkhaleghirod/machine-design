"""Shared by all sheets: find parts by name, read calculations and checks, ISO 286 fits, and the simplified solids that are drawn."""
from __future__ import annotations

import contextlib
import json
import math
from functools import lru_cache

import numpy as np
from build123d import Compound, GeomType, Location, import_brep

from ..drawing import MeshView, Proj, Sheet, View, pick, scale_text, text_w, wrap      # noqa: F401
from ..kit import BUILD, MAT, ROOT, box, cut, fuse, rev, rod, tube                       # noqa: F401
from .. import layout as L

SHEETS = [  # number, title, module: the order of the set
    ("GP-001", "General arrangement", "ga"), ("GP-002", "Shaft line and alignment", "shaft_line"), ("GB-201", "Pinion with integral shaft", "pinion"),
    ("GB-202", "Gear wheel assembly", "wheel"), ("GB-203", "Gearbox casing", "casing"), ("GB-204", "Pinion tilting pad bearing", "pad_bearing"),
    ("CP-201", "Shaft couplings", "couplings"), ("EC-201", "LP front stub shaft and drive flange", "stub_shaft"), ("EH-201", "Balance piston and seals", "balance_piston"),
    ("GN-201", "Generator rotor forging", "rotor"), ("BP-201", "Baseplate", "baseplate"), ("ST-201", "Foundation loading", "foundation"),
    ("LO-201", "Piping and instrument diagram, main oil system", "pid_oil"), ("MD-201", "Piping and instrument diagram, fuel, water, engine oil and start", "pid_modules")]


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
        c = f.center(None) if False else f.position_at(0.5, 0.5)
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
_U = {(630, 710): 740, (560, 630): 660, (710, 800): 840}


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


# ================================================================ simplified solids
ROOT_ONLY = [False]                                          # True while a section is made: teeth are not hatched, so the body ends at the root


def plain_teeth(z, bore, first, hand, face, gap, chamfer, args):
    """Stands in for a toothed ring: the tip cylinder of each helix, with the same chamfers. Conventional representation, ISO 2203."""
    from ..parts import gearbox as gb
    t = gb.tooth_space(z, *args)[2]
    if ROOT_ONLY[0]:
        return Compound(children=[rev([(a, max(bore / 2, 0)), (a, t["rf"]), (b, t["rf"]), (b, max(bore / 2, 0))]) for a, b in ((gap / 2, gap / 2 + face), (-gap / 2 - face, -gap / 2))])
    ra = t["ra"]
    g, f, c = gap / 2, gap / 2 + face, chamfer
    b = max(bore / 2, 0.0)
    h = rev([(g, b), (g, ra - c), (g + c, ra), (f - c, ra), (f, ra - c), (f, b)])
    from build123d import Plane
    return Compound(children=[h, h.mirror(Plane.YZ)])


@contextlib.contextmanager
def simple_gears(root=False):
    """Inside this block the gearbox builders draw gears as tip cylinders, or as root cylinders for a section."""
    from ..parts import gearbox as gb
    keep = gb.toothed
    gb.toothed, ROOT_ONLY[0] = plain_teeth, root
    try:
        yield gb
    finally:
        gb.toothed, ROOT_ONLY[0] = keep, False


def raw(fn):
    """The builder itself, without the disk cache."""
    return getattr(fn, "__wrapped__", fn)


def pinion_plain(root=False):
    with simple_gears(root) as gb:
        return raw(gb.pinion_solid)(gb.TEETH, *_pinion_rest())


def _pinion_rest():
    from ..parts import gearbox as gb
    return _args_of(gb.rotors, "pinion_solid", gb)


def rim_plain(root=False):
    with simple_gears(root) as gb:
        return raw(gb.rim_solid)(gb.TEETH, gb.SEAT)


def _args_of(fn, call, mod):
    """Arguments the part module itself passes to a builder, read from its source, so a changed size is followed here."""
    import ast
    import inspect
    import textwrap
    tree = ast.parse(textwrap.dedent(inspect.getsource(fn)))
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and getattr(n.func, "id", "") == call:
            return [eval(compile(ast.Expression(a), "<args>", "eval"), vars(mod)) for a in n.args[1:]]
    raise KeyError(call)


def kg(m):
    return f"{m:,.0f} kg" if m >= 10 else f"{m:.2f} kg"


def t_(m):
    return f"{m/1000:,.1f} t"


# ================================================================ gears
class Flat(View):
    """A figure given as lines in its own plane, so that it can carry dimensions like any other view."""

    def __init__(self, lines, scale, at, thin=()):
        self._frame("side", scale, at, None)
        self.vis, self.thin = [list(l) for l in lines], [list(l) for l in thin]


class Gear:
    """Everything a gear table needs, from the gear calculation and the tooth form the solids were cut with."""

    def __init__(self, which):
        from ..parts import gearbox as gb
        g = self.g = gb.G
        self.z, self.zm = (g.z1, g.z2) if which == "pinion" else (g.z2, g.z1)
        z = self.z
        self.fillet, self.flank, t = gb.tooth_space(z, *gb.TEETH)
        self.d, self.db, self.da, self.df, self.form = 2 * t["r"], 2 * t["rb"], 2 * t["ra"], 2 * t["rf"], 2 * t["form"]
        self.st, self.sn = t["st"], math.pi * g.mn / 2 - gb.THIN
        self.k, self.W = gb.tooth_span(z)
        self.at, self.bb = float(g.alpha_t), float(g.beta_b)
        m = Gear.__new__(Gear)
        ra, rb = self.da / 2, self.db / 2
        self.g_a = float(g.path)
        tip = math.sqrt(ra**2 - rb**2)
        self.sap = 2 * math.hypot(rb, tip - self.g_a)                      # start of active profile
        self.relief_d = 2 * math.hypot(rb, tip - 0.4 * self.g_a)          # tip relief runs over the outer 40 % of the path of contact
        self.jn = gb.J_BN
        self.b = g.face
        A = 2 ** ((g.grade - 5) / 2)                                       # ISO 1328-1:2013, tolerances of class 5 stepped to the class
        d, mn, b = self.d, g.mn, g.face
        r = lambda v: round(v) if v >= 10 else round(v * 2) / 2 if v >= 5 else round(v, 1)
        ha, fa = 0.4 * mn + 0.001 * d + 4, 0.55 * mn + 5
        hb, fb = 0.05 * d**0.5 + 0.35 * b**0.5 + 4, 0.07 * d**0.5 + 0.45 * b**0.5 + 4
        self.f_pt, self.F_p = r((0.001 * d + 0.4 * mn + 5) * A), r((0.002 * d + 0.55 * d**0.5 + 0.7 * mn + 12) * A)
        self.F_a, self.F_b, self.f_hb = r(math.hypot(ha, fa) * A), r(math.hypot(hb, fb) * A), r(hb * A)
        self.F_r = r(0.9 * (0.002 * d + 0.55 * d**0.5 + 0.7 * mn + 12) * A)

    def outline(self, n=2, extra=0.5):
        """Tooth outline in the plane of rotation: n teeth round the top of the gear, x across and y from the pitch circle."""
        p = 2 * math.pi / self.z
        half = [(R, a) for R, a in self.fillet] + [(R, a) for R, a in self.flank[1:]]       # radius, angle from the middle of the space
        line = []
        lo = -(n / 2)
        for k in range(n + 1):
            c = (lo + k) * p                                                                 # middle of a space
            line += [(R, c - a) for R, a in reversed(half)] + [(R, c + a) for R, a in half]
        w = (n / 2) * p + 0.02 * p
        line = [(R, a) for R, a in line if abs(a) <= w + 1e-9]
        return [(R * math.sin(a), R * math.cos(a) - self.d / 2) for R, a in line], w

    def arc(self, dia, w, n=40):
        return [(dia / 2 * math.sin(t), dia / 2 * math.cos(t) - self.d / 2) for t in np.linspace(-w, w, n)]


def helix_lines(S, v, r, x0, x1, hand, beta, n=3):
    """Three thin lines that show the hand of the teeth, laid out from the helix itself. Seen from -Y with X to the right."""
    k = math.tan(beta) / r * hand
    xm = (x0 + x1) / 2
    for i in range(n):
        off = (i - (n - 1) / 2) * 0.045
        pts = []
        for x in np.linspace(xm - 28, xm + 28, 9):
            t = math.pi + k * (x - xm) + off
            pts.append((x, r * math.sin(t)))
        S.path("M" + "L".join("%.3f %.3f" % v.xy(*p) for p in pts), 0.18)


def tooth_zone(S, v, G, sides=(1, -1), c=0.0):
    """Tip and end lines of the unhatched teeth in a section along the axis, with the pitch line."""
    g = G.g
    f0, f1 = g.gap / 2, g.gap / 2 + g.face
    ra, rf = G.da / 2, G.df / 2
    for a, b in ((f0, f1), (-f1, -f0)):
        for sg in sides:
            P = [v.xy(x, c + sg * r) for x, r in ((a, rf), (a, ra), (b, ra), (b, rf))]
            S.path("M" + "L".join("%.3f %.3f" % p for p in P), 0.42)
            S.sg += [(*p, *q, "outline") for p, q in zip(P[:-1], P[1:])]
            S.centerline(v, (a, c + sg * G.d / 2), (b, c + sg * G.d / 2), 3)


def fillet_note(S, v, s, x, r, dx, dy, size):
    """Radius of the fillet nearest to station x and radius r on a turned part, measured on the solid, with an arrow to the middle of its arc."""
    best = None
    for f in s.faces():
        if f.geom_type == GeomType.TORUS:
            p = f.position_at(0.5, 0.5)
            q = (p.X, math.hypot(p.Y, p.Z))
            d = math.hypot(q[0] - x, q[1] - r)
            if best is None or d < best[0]:
                best = (d, q, f.geom_adaptor().Torus().MinorRadius())
    if best is None or best[0] > 30:
        raise ValueError(f"no fillet near X {x}, radius {r}")
    S.leader(v, best[1], dx, dy, [f"R{best[2]:g}"], size)


def chamfer_at(s, x, r=None):
    """Size of the 45 degree edge nearest to station x (and radius r) on a turned part, measured on the solid."""
    best = None
    for f in s.faces():
        if f.geom_type == GeomType.CONE:
            b, q = f.bounding_box(), [math.hypot(v.Y, v.Z) for v in f.vertices()]
            d = abs((b.min.X + b.max.X) / 2 - x) + (abs((min(q) + max(q)) / 2 - r) if r and q else 0)
            if best is None or d < best[0]:
                best = (d, b.max.X - b.min.X)
    if best is None or best[0] > 6:
        raise ValueError(f"no edge near X {x}")
    return round(best[1], 2)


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


def gear_rows(G, title, mate, extra=()):
    """Gear data table: every number from the calculation, or measured on the tooth form that cut the solid."""
    from ..parts import gearbox as gb
    g = G.g
    deg = lambda r: f"{math.degrees(r):.4f}°"

    def dms(r):
        s = round(math.degrees(r) * 3600)
        return f"{s // 3600}° {s // 60 % 60:02d}' {s % 60:02d}\""
    return [["Gear data", title], ["Number of teeth, mate", f"{G.z}, {G.zm} ({mate})"], ["Normal module", f"{g.mn:g}"], ["Transverse module", f"{g.mt:.4f}"],
            ["Normal pressure angle", f"{g.alpha_n:g}°"], ["Transverse pressure angle", deg(G.at)], ["Helix angle at the pitch circle", dms(g.beta)], ["Base helix angle", deg(G.bb)],
            ["Hand", "Double helical, see the view"], ["Reference profile", f"ISO 53, addendum {g.ha:g}, dedendum {g.hf:g}, tip radius {g.rho:g} x module"], ["Profile shift", "0"],
            ["Pitch diameter", f"{G.d:.3f}"], ["Base diameter", f"{G.db:.3f}"], ["Tip diameter", f"{G.da:.3f} h8"], ["Root diameter", f"{G.df:.1f}"],
            ["Involute from, active from", f"Ø{G.form:.1f}, Ø{G.sap:.1f}"], [f"Normal tooth thickness at Ø{G.d:g}", f"{G.sn:.3f} \u00b1 0.016"],
            [f"Base tangent length over {G.k} teeth", f"{G.W:.3f} \u00b1 0.015"], ["Centre distance in the casing", f"{g.centre:g} \u00b1 0.025"], ["Normal backlash with the mate", f"{G.jn - 0.05:.2f} to {G.jn + 0.05:.2f}"],
            ["Face width, each helix", f"{g.face:g}"], ["Contact ratio, profile and overlap", f"{g.eps_a:.3f} and {g.eps_b:.3f}"], ["Flank tolerance class", f"ISO 1328-1:2013, class {g.grade}"],
            ["Single pitch, total pitch", f"{G.f_pt:g} and {G.F_p:g} \u00b5m"], ["Total profile, total helix", f"{G.F_a:g} and {G.F_b:g} \u00b5m"], *extra,
            ["Tooth run-out to A-B", f"{G.F_r:g} \u00b5m"], ["Flank roughness", f"Ra {g.ra:g}"], ["Flank and tip hardness", "58 to 62 HRC"], ["Case depth, 550 HV, after grinding", "1.6 to 2.0"], ["Core strength", f"{gb.CORE[0]:.0f} MPa min., about 28 HRC"]]


def s_flange(s):
    """The flange end alone, so that nothing behind it clutters the view."""
    return cut(s, box(-900, 700, -300, 300, -300, 300))


def small(l, d):
    p = np.array(l)
    return np.ptp(p[:, 0]) < 27 and np.ptp(p[:, 1]) < 27 and np.hypot(*p.mean(0)) > 60


def ring_marks(pat, count):
    """One hole of a pattern drawn, the rest shown by their centres."""
    out = []
    for i in range(count):
        t = 2 * math.pi * (i + 1) / pat["n"]
        c = (pat["bc"] / 2 * math.cos(t), pat["bc"] / 2 * math.sin(t))
        out.append([(c[0] + pat["d"] / 2 * math.cos(a), c[1] + pat["d"] / 2 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 41)])
    return out


def clip_view(v, b):
    """Keep only what lies in a window of a view, cutting lines and hatched faces at its edges."""
    u0, v0, u1, v1 = b

    def seg(p, q):
        t0, t1 = 0.0, 1.0
        for a, d, lo, hi in ((p[0], q[0] - p[0], u0, u1), (p[1], q[1] - p[1], v0, v1)):
            if abs(d) < 1e-9:
                if a < lo or a > hi:
                    return None
                continue
            a0, a1 = sorted(((lo - a) / d, (hi - a) / d))
            t0, t1 = max(t0, a0), min(t1, a1)
        return None if t0 >= t1 else ((p[0] + (q[0] - p[0]) * t0, p[1] + (q[1] - p[1]) * t0), (p[0] + (q[0] - p[0]) * t1, p[1] + (q[1] - p[1]) * t1))
    for nm in ("vis", "hid", "thin", "bold"):
        out = []
        for l in getattr(v, nm):
            cur = []
            for p, q in zip(l[:-1], l[1:]):
                r = seg(p, q)
                if r is None:
                    if len(cur) > 1:
                        out.append(cur)
                    cur = []
                elif cur and math.dist(cur[-1], r[0]) < 1e-6:
                    cur.append(r[1])
                else:
                    if len(cur) > 1:
                        out.append(cur)
                    cur = [r[0], r[1]]
            if len(cur) > 1:
                out.append(cur)
        setattr(v, nm, out)

    def poly(l):
        for ax, lim_, keep in ((0, u0, 1), (0, u1, -1), (1, v0, 1), (1, v1, -1)):
            o = []
            for i, q in enumerate(l):
                p = l[i - 1]
                ip, iq = (p[ax] - lim_) * keep >= 0, (q[ax] - lim_) * keep >= 0
                if ip != iq:
                    t = (lim_ - p[ax]) / (q[ax] - p[ax])
                    o.append((p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t))
                if iq:
                    o.append(q)
            l = o
            if not l:
                break
        return l
    f = []
    for loops, *rest in v.faces:
        k = [poly(l) for l in loops]
        k = [l for l in k if len(l) > 2]
        if k:
            f.append((k, *rest))
    v.faces = f


def rot_arrow(S, v, r, a0, a1, cw=True):
    """Arc with an arrow that shows the direction of rotation, angles in degrees."""
    x, y = v.xy(0, 0)
    q = r * v.scale
    p = lambda a: (x + q * math.cos(math.radians(a)), y - q * math.sin(math.radians(a)))
    (xa, ya), (xb, yb) = p(a0), p(a1)
    S.path(f"M{xa:.2f} {ya:.2f}A{q:.2f} {q:.2f} 0 0 {1 if cw else 0} {xb:.2f} {yb:.2f}", 0.35)
    S.arrow(xb, yb, math.degrees(math.atan2(p(a1 + (4 if cw else -4))[1] - yb, p(a1 + (4 if cw else -4))[0] - xb)), 3.4)



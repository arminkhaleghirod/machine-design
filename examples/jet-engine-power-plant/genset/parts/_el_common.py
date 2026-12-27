"""Shapes shared by the electrical parts: insulators, lugs, cable terminations, instrument transformers, tray, cabinets.

Everything here is a shape or a small placement helper. Positions live in _el_cubicle, _el_house and _el_yard.
"""
from __future__ import annotations

import functools
import math

from build123d import GeomType
from OCP.gp import gp_Trsf

from .. import live
from ..calc import electrical as C
from ..kit import *
from ..kit import _hex, _single

# Materials this subsystem needs that the shared list does not have. Added at run time only; kit.py is not edited.
for _k, _m in {
    "GPO3": Mat("Glass polyester sheet, NEMA GPO-3, arc and track resistant", 1800, "ceramic"),
    "RESIN": Mat("Cast epoxy resin, silica filled, 95 kV BIL", 1900, "red"),
    "SILICONE": Mat("Silicone rubber housing on a glass fibre core", 1500, "grey"),
    "COLDSHRINK": Mat("Silicone rubber cable termination with stress control tube, cold shrink", 1400, "composite"),
    "MV-CABLE": Mat("Copper cable 15 kV, EPR insulated, 133 % level, tape screen, MV-105", 3100, "red"),
    "LV-CABLE": Mat("Copper tray cable 600 V, XLPE insulated, type TC-ER", 3000, "black"),
    "SIGNAL": Mat("Screened control cable, tinned copper pairs, type TC-ER", 2100, "blue"),
    "AL5052": Mat("Aluminium 5052-H32 sheet, ASTM B209", 2680, "aluminium", 193),
    "HDG": Mat("ASTM A36, hot dip galvanised to ASTM A123", 7850, "steel", 250),
    "BRAID": Mat("Tinned copper braid, laminated ends", 5200, "copper"),
    "CU-AG": Mat("Copper Cu-ETP, contact faces silver plated", 8900, "copper"),
    "BLACKBOX": Mat("Bought-in device, thermoplastic case", 1600, "black"),
    "LED": Mat("LED luminaire, aluminium body", 2000, "white"),
    "CELL": Mat("Valve regulated lead acid cell, tubular plate, gel, 2 V", 2450, "composite"),
    "PVC": Mat("Rigid PVC conduit, schedule 40", 1400, "grey"),
}.items():
    MAT.setdefault(_k, _m)


RUNS = {}                                       # metres of each cable laid, and the longest tray span: filled during the build, used by calc/electrical.py
SHEET = {"PANEL", "GALV", "GPO3", "AL5052", "HDG", "A500C", "A36", "304L", "RUBBER", "FKM", "GRATING"}


class ESub(Sub):
    """The electrical subsystem has thousands of small round parts and long cables, so its drawn mesh is coarser than the
    toolkit default: fewer sides on bolt holes in sheet metal, and cables meshed straight from their path. The CAD solids are exact."""

    def _publish(self, it):
        path = getattr(it.shape, "tube_path", None)
        if path:
            v, n, t = tube_mesh(*path)
        else:
            diag = it.shape.bounding_box().diagonal
            tol = it.tol or min(max(diag / 400, 0.4), 5.0)
            v, n, t = live.mesh(it.shape, tol, 0.75 if it.mat in SHEET else 0.6 if it.finish == "yellow" else 0.5 if diag < 130 else 0.40)
        live.write_part(self.key, it.pn, dict(name=it.name, spec=it.spec, finish=it.finish, mass=round(it.mass, 5), note=it.note, cover=it.cover, explode=it.explode), v, n, t, it.mats)
        it.dirty = False


def tube_mesh(pts, radii, od, step=15.0):
    """Triangles for a round cable: rings along the path, twisted as little as possible, and flat ends."""
    k = 10 if od < 18 else 12 if od < 40 else 16
    step = 9.0 if od > 40 else step
    rings, prev = [], None
    for e in route(pts, radii).order_edges() if len(pts) > 2 else [Edge.make_line(Vector(*pts[0]), Vector(*pts[1]))]:
        m = 1 if e.geom_type == GeomType.LINE else max(2, math.ceil(math.degrees(e.length / e.radius) / step))
        for i in range(m + 1):
            p, d = e.position_at(i / m), e.tangent_at(i / m)
            p, d = np.array([p.X, p.Y, p.Z]), np.array([d.X, d.Y, d.Z])
            if rings and np.linalg.norm(p - rings[-1][0]) < 1e-6:
                continue
            u = prev if prev is not None else np.cross(d, [0, 0, 1] if abs(d[2]) < 0.9 else [1, 0, 0])
            u = u - d * (u @ d)
            u /= np.linalg.norm(u)
            prev = u
            rings.append((p, u, np.cross(d, u), d))
    a = np.arange(k) * 2 * math.pi / k
    nrm = np.array([[math.cos(x) * u + math.sin(x) * w for x in a] for _, u, w, _ in rings])
    ctr = np.array([p for p, *_ in rings])[:, None, :]
    v = (ctr + nrm * od / 2).reshape(-1, 3)
    n = nrm.reshape(-1, 3)
    r = len(rings)
    i, j = np.meshgrid(np.arange(r - 1), np.arange(k), indexing="ij")
    p0, p1, p2, p3 = i * k + j, i * k + (j + 1) % k, (i + 1) * k + (j + 1) % k, (i + 1) * k + j
    t = [np.stack([p0, p1, p2], -1).reshape(-1, 3), np.stack([p0, p2, p3], -1).reshape(-1, 3)]
    for ring, sg in ((0, -1), (r - 1, 1)):                               # flat ends
        base = len(v)
        v = np.vstack([v, v[ring * k:(ring + 1) * k]])
        n = np.vstack([n, np.tile(sg * rings[ring][3], (k, 1))])
        fan = np.array([[base, base + q, base + q + 1] for q in range(1, k - 1)])
        t.append(fan if sg > 0 else fan[:, ::-1])
    return v, n, np.vstack(t)


def _shared(a, b):
    """Volume two solids have in common."""
    r = a.intersect(b)
    return 0.0 if r is None else float(sum(x.volume for x in r)) if isinstance(r, (list, tuple)) else float(r.volume)


def _turn_of(sh):
    """How to turn a shape so it equals its own mirror image across YZ: no turn, half a turn about Z or about Y. None for handed shapes."""
    v = sum(x.volume for x in sh.solids())
    b = sh.bounding_box()
    for pl, off, turn in ((Plane.YZ, b.min.X + b.max.X, Location()), (Plane.XZ, b.min.Y + b.max.Y, at(rz=180)), (Plane.XY, b.min.Z + b.max.Z, at(ry=180))):
        if abs(off) > 0.02:
            continue
        m = sh.mirror(pl)
        same = sum(_shared(p, q) for p in sh.solids() for q in m.solids()) if len(sh.solids()) < 6 else 0.0
        if abs(same - v) < 1e-3 * v:
            return turn
    return None


class Mirror:
    """Stands in for a subsystem and adds every part as seen in a mirror across the plane x = xm. Shapes that look the same in a mirror
    keep their part number; handed ones get their own, ending in -M."""

    class _Seen:
        def __init__(self, d):
            self.d = d

        def __contains__(self, pn):
            return pn in self.d or f"{pn}-M" in self.d

        def __getitem__(self, pn):
            return self.d[pn] if pn in self.d else self.d[f"{pn}-M"]

    def __init__(self, s, xm):
        self.s, self.xm, self.turns, self.items = s, xm, {}, Mirror._Seen(s.items)

    def say(self, text):
        self.s.say(text)

    def loc(self, q, turn=None):
        f = np.diag([-1.0, 1.0, 1.0, 1.0])
        m = f @ live.loc_matrix(q) @ f
        m[0, 3] += 2 * self.xm
        t = gp_Trsf()
        t.SetValues(*[float(v) for v in m[:3].ravel()])
        return Location(t) * turn if turn else Location(t)

    def _ex(self, e):
        return None if e is None else (-e[0], e[1], e[2])

    def add(self, name, shape, loc=None, *, explode=None, **kw):
        if isinstance(shape, (list, tuple)):
            shape = Compound(children=list(shape)) if len(shape) > 1 else shape[0]
        sh = shape.mirror(Plane.YZ)
        if getattr(shape, "tube_path", None):
            pts, radii, od = shape.tube_path
            sh.tube_path = ([(-p[0], p[1], p[2]) for p in pts], radii, od)
        locs = [Location()] if loc is None else [loc] if isinstance(loc, Location) else list(loc)
        return self.s.add(name, sh, [self.loc(q) for q in locs], explode=self._ex(explode), **kw)

    def std(self, pn, name, make, locs, *, explode=None, **kw):
        locs = [locs] if isinstance(locs, Location) else list(locs)
        if not locs:
            return None
        if pn not in self.turns:
            sh = self.s.items[pn].shape if pn in self.s.items else make()
            self.turns[pn] = (_turn_of(sh), sh)
        turn, sh = self.turns[pn]
        if turn is None:
            return self.s.std(f"{pn}-M", name, lambda: sh.mirror(Plane.YZ), [self.loc(q) for q in locs], explode=self._ex(explode), **kw)
        return self.s.std(pn, name, lambda: sh, [self.loc(q, turn) for q in locs], explode=self._ex(explode), **kw)


class Covers:
    """Hardware that holds a cover: same standard parts, but hidden together with the cover."""

    def __init__(self, s, explode=None):
        self.s, self.e = s, explode

    def std(self, pn, name, make, locs, *, mat, explode=None, kind="std", note=""):
        tag = "" if self.e is None else "".join("+-"[v < 0] + "xyz"[i] for i, v in enumerate(self.e) if v)
        pn = f"{pn}-c{tag}"
        if pn in self.s.items:
            name = self.s.items[pn].name
        return many(self.s, pn, name, make, locs, mat=mat, kind=kind, note=note, cover=True, explode=self.e or explode)


def hss(a, b, t, length) -> Solid:
    """Hollow section along +Z, a along X, b along Y. Corners are drawn as small flats instead of radii."""
    c, x, y = 1.2 * t, a / 2, b / 2
    o = [(-x + c, -y), (x - c, -y), (x, -y + c), (x, y - c), (x - c, y), (-x + c, y), (-x, y - c), (-x, -y + c)]
    return Solid.extrude(Face(Wire.make_polygon([(p[0], p[1], 0) for p in o], close=True), [Wire.make_rect(a - 2 * t, b - 2 * t)]), Vector(0, 0, length))


def at(x=0.0, y=0.0, z=0.0, rx=0.0, ry=0.0, rz=0.0) -> Location:
    return Location((x, y, z), (rx, ry, rz))


def mv(shape, x=0.0, y=0.0, z=0.0, rx=0.0, ry=0.0, rz=0.0):
    return shape.moved(at(x, y, z, rx, ry, rz))


def many(s: Sub, pn, name, make, locs, *, mat, mass=None, kind="buy", note="", finish=None, cover=False, explode=None, spec=None, tol=None):
    """Repeated part under a fixed part number. Later calls add placements."""
    locs = [locs] if isinstance(locs, Location) else list(locs)
    if not locs:
        return None
    new = pn not in s.items
    it = s.std(pn, name, make, locs, mat=mat, kind=kind, note=note, explode=explode)
    if new:
        it.mass = float(mass) if mass is not None else it.mass
        it.finish, it.cover, it.spec, it.tol = finish or it.finish, cover, spec or it.spec, tol
        it.dirty = True
    return it


def cached(fn):
    return functools.lru_cache(maxsize=None)(fn)


def cyl(d, h, axis="z", x=0.0, y=0.0, z=0.0):
    """Cylinder of diameter d starting at a point and running h along an axis."""
    r = {"z": (0, 0, 0), "x": (0, 90, 0), "y": (-90, 0, 0)}[axis]
    return Solid.make_cylinder(d / 2, h).moved(Location((x, y, z), r))


# ================================================================ routes for cables and conduit
def route(pts, radii):
    """Path through 3D corner points with an exact bend radius at each inner corner. Complains instead of shrinking a bend."""
    P = [Vector(*p) for p in pts]
    n = len(P)
    rr = list(radii) if isinstance(radii, (list, tuple)) else [radii] * (n - 2)
    d, uv = [0.0] * n, [None] * n
    for i in range(1, n - 1):
        u, v = (P[i - 1] - P[i]).normalized(), (P[i + 1] - P[i]).normalized()
        a = math.acos(max(-1.0, min(1.0, u.dot(v))))
        if abs(math.pi - a) < 1e-5:
            continue
        d[i], uv[i] = rr[i - 1] / math.tan(a / 2), (u, v, a, rr[i - 1])
    for i in range(n - 1):
        seg = (P[i + 1] - P[i]).length
        if d[i] + d[i + 1] > seg + 1e-6:
            raise ValueError(f"bends at corners {i} and {i+1} need {d[i]+d[i+1]:.0f} mm, segment is {seg:.0f} mm: {pts[i]} to {pts[i+1]}")
    edges, cur = [], P[0]
    for i in range(1, n - 1):
        if uv[i] is None:
            continue
        u, v, a, r = uv[i]
        p, q = P[i] + u * d[i], P[i] + v * d[i]
        m = P[i] + (u + v).normalized() * (r / math.sin(a / 2) - r)
        if (p - cur).length > 1e-4:
            edges.append(Edge.make_line(cur, p))
        edges.append(Edge.make_three_point_arc(p, m, q))
        cur = q
    if (P[-1] - cur).length > 1e-4:
        edges.append(Edge.make_line(cur, P[-1]))
    return Wire(edges)


def cable(pts, od, radii, idd=0.0):
    """Round cable or conduit along a path with exact bends."""
    d = (Vector(*pts[1]) - Vector(*pts[0]))
    if len(pts) == 2:
        c = tube(od, idd, d.length).moved(frame(pts[0], tuple(d)))
    else:
        pl = Plane(frame(pts[0], tuple(d.normalized())))
        sec = Face(Wire.make_circle(od / 2, pl), [Wire.make_circle(idd / 2, pl)]) if idd else Face(Wire.make_circle(od / 2, pl))
        c = _single(Solid.sweep(sec, route(pts, radii)))
    c.run = d.length / 1000 if len(pts) == 2 else route(pts, radii).length / 1000
    if not idd:
        c.tube_path = (pts, radii, od)                                   # lets ESub draw it with a light mesh
    return c


def offset_path(corners, d, z=None):
    """Shift a level route sideways: corners are (x, y), d is positive to the left of travel."""
    P = [np.array(p, float) for p in corners]
    out = []
    for i, p in enumerate(P):
        u = (P[i] - P[i - 1]) if i else (P[1] - P[0])
        v = (P[i + 1] - P[i]) if i < len(P) - 1 else u
        u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
        nu, nv = np.array([-u[1], u[0]]), np.array([-v[1], v[0]])
        k = 1 + nu @ nv
        q = p + (nu + nv) / k * d
        out.append((float(q[0]), float(q[1])) if z is None else (float(q[0]), float(q[1]), z))
    return out


def turns(corners):
    """+1 for a left turn and -1 for a right turn at each inner corner of a level route."""
    P = [np.array(p, float) for p in corners]
    return [1 if np.cross(P[i] - P[i - 1], P[i + 1] - P[i]) > 0 else -1 for i in range(1, len(P) - 1)]


# ================================================================ sheet metal
def pan(w, h, t=2.0, lip=25.0, holes_=()):
    """Folded door or cover: face w x h in local XY with its outside at z = 0, lips folded back to z = -lip."""
    s = cut(box(-w / 2, w / 2, -h / 2, h / 2, -lip, 0), box(-w / 2 + t, w / 2 - t, -h / 2 + t, h / 2 - t, -lip - 1, -t))
    tools = [box(x - a / 2, x + a / 2, y - b / 2, y + b / 2, -lip - 2, 2) for x, y, a, b in holes_]
    return cut(s, *tools) if tools else s


def tray_box(x0, x1, y0, y1, z0, z1, t, open_side):
    """Sheet metal box between corners with one side open: 'x+', 'x-', 'y+', 'y-', 'z+' or 'z-'."""
    g = dict(x0=x0 + t, x1=x1 - t, y0=y0 + t, y1=y1 - t, z0=z0 + t, z1=z1 - t)
    k = open_side[0] + ("1" if open_side[1] == "+" else "0")
    g[k] += (t + 5) * (1 if open_side[1] == "+" else -1)
    return cut(box(x0, x1, y0, y1, z0, z1), box(g["x0"], g["x1"], g["y0"], g["y1"], g["z0"], g["z1"]))


@cached
def hinge():
    """Leaf hinge, knuckle along local Y, mounted on a face at z = 0."""
    return fuse(box(-22, 22, -30, 30, 0, 3), cyl(12, 60, "y", 0, -30, 6))


@cached
def swing_handle():
    """Three point latch handle on a face at z = 0, long side along Y."""
    esc = extrude_poly([(-17, -80), (17, -80), (17, 80), (-17, 80)], 6)
    lever = extrude_poly([(-11, -68), (11, -68), (13, 40), (-13, 40)], 11).moved(at(z=9))
    return fuse(esc, lever, cyl(26, 24, "z", 0, 48, 0))


@cached
def louvre(w, h, n):
    """Weatherproof louvre plate on a face at z = 0."""
    fr = cut(box(-w / 2, w / 2, -h / 2, h / 2, 0, 3), box(-w / 2 + 18, w / 2 - 18, -h / 2 + 18, h / 2 - 18, -1, 4))
    p = (h - 36) / n
    sl = [extrude_poly([(0, 0), (16, -p * 0.95), (17.4, -p * 0.95 + 1.0), (1.4, 1.0)], w - 34).moved(Location(Plane(origin=(-(w - 34) / 2, h / 2 - 18 - i * p, 1.0), x_dir=(0, 0, 1), z_dir=(1, 0, 0)))) for i in range(n)]
    return Compound(children=[fr, *sl])


@cached
def pull_handle(h=20.0, w=150.0):
    """Low bow handle on a face at z = 0, grip along Y."""
    return cable([(0, -w / 2, 0), (0, -w / 2, h), (0, w / 2, h), (0, w / 2, 0)], 10.0, 9.0)


@cached
def lifting_eye():
    ring = Solid.make_torus(19, 6).moved(at(z=30, rx=90))
    return fuse(rod(32, 8), rod(16, 14), ring)


def shell(w, d, h, t=2.0, plinth=100.0, open_front=True):
    """Free-standing cabinet body: width along X centred, front at y = 0 facing +Y, depth toward -Y, standing on z = 0."""
    body = tray_box(-w / 2, w / 2, -d, 0, plinth, h, t, "y+")
    return body


# ================================================================ bus hardware
@cached
def post_insulator(h=152.0, d=76.0):
    """Station post insulator standing on z = 0, axis Z."""
    core, n = d * 0.36, max(2, round(h / 38))
    p = [(0, 0), (0, core * 1.15), (10, core * 1.15), (14, core)]
    step = (h - 28) / n
    for i in range(n):
        z = 14 + i * step
        p += [(z + step * 0.22, core), (z + step * 0.36, d / 2), (z + step * 0.50, d / 2), (z + step * 0.80, core)]
    p += [(h - 14, core), (h - 10, core * 1.15), (h, core * 1.15), (h, 0)]
    return cut(rev(p, axis="z"), cyl(12, 26, "z", 0, 0, -1), cyl(12, 26, "z", 0, 0, h - 25))


@cached
def bar_clamp(w=100.0, t=10.0):
    """Clamp that holds a flat bar on an insulator: insulator side at z = 0, bar passes through along Y at z 8 to 18."""
    lower = box(-w / 2 - 18, w / 2 + 18, -20, 20, 0, 8)
    upper = fuse(box(-w / 2 - 18, w / 2 + 18, -20, 20, 8 + t, 14 + t), *[box(s * (w / 2 + 11) - 7, s * (w / 2 + 11) + 7, -20, 20, 8, 8 + t) for s in (-1, 1)])
    b = [at(s * (w / 2 + 11), y, 14 + t) for s in (-1, 1) for y in (-10, 10)]
    return cut(holes(lower, b, 8, 40), cyl(12, 20, "z", 0, 0, -5)), holes(upper, b, 8, 40)


@cached
def lug(bore_od=34.0, pad_l=100.0, pad_w=45.0, pad_t=9.0, barrel=82.0, hole=14.0, pitch=44.5):
    """Two hole compression lug. Contact face is x = 0, barrel axis is x = bore_od/2, pad below z = 0, cable leaves toward +Z."""
    r = bore_od / 2
    neck = extrude_poly([(0, -14), (pad_t, -14), (bore_od, 10), (bore_od, 14), (0, 14)], min(pad_w, bore_od) * 0.86).moved(
        Location(Plane(origin=(0, min(pad_w, bore_od) * 0.43, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))))
    b = fuse(box(0, pad_t, -pad_w / 2, pad_w / 2, -pad_l, 0), neck, rod(bore_od, barrel - 4).moved(at(r, 0, 4)))
    return cut(b, *[cyl(hole, pad_t + 20, "x", -10, 0, z) for z in (-26, -26 - pitch)])


LUG_HOLES = (-26.0, -70.5)


@cached
def termination(od=46.0, length=360.0):
    """Cold shrink indoor termination, lug end at z = 0, cable end at z = length. Drawn solid with the cable core inside."""
    r, rs = od * 0.62, od * 0.98
    p = [(0, 0), (0, od * 0.42), (12, r)]
    for i in range(4):
        z = 40 + i * 42
        p += [(z, r), (z + 6, rs), (z + 11, rs), (z + 20, r)]
    p += [(length - 90, r), (length - 70, od * 0.56), (length, od * 0.54), (length, 0)]
    return rev(p, axis="z")


@cached
def gland(d, plate=6.0):
    """Cable gland for one cable through a plate whose top is z = 0: body and dome above, lock nut below."""
    s = d * 1.42
    b = fuse(_hex(s, 14), rod(s * 0.93, 26), _hex(s * 0.96, 18).moved(at(z=24)), rod(s * 0.80, 6).moved(at(z=41)), rod(d * 1.22, plate + 14).moved(at(z=-plate - 14)), _hex(s, 8).moved(at(z=-plate - 9)))
    return cut(b, rod(d + 0.2, plate + 80).moved(at(z=-plate - 20)))


def gland_hole(d):
    return d * 1.22 + 1.0


@cached
def trefoil_cleat(d, w=38.0, gap=1.0):
    """Clamp round three touching cables running along local X. Feet at z = 0, bottom cables centred at z = d/2 + gap, y = +-(d/2 + gap)."""
    s = d / 2 + gap
    c = [(-s, s), (s, s), (0.0, s + 2 * s * math.sin(math.radians(60)))]
    r = d / 2 + 5
    e, m = [], len(c)
    ctr = np.mean(np.array(c), axis=0)
    ring = [c[0], c[1], c[2]]
    ed = []
    for i in range(3):
        a, b = np.array(ring[i]), np.array(ring[(i + 1) % 3])
        u = (b - a) / np.linalg.norm(b - a)
        nrm = np.array([u[1], -u[0]])
        if nrm @ (a - ctr) < 0:
            nrm = -nrm
        ed.append((a + nrm * r, b + nrm * r))
    for i in range(3):
        p, q = ed[i]
        nx = ed[(i + 1) % 3][0]
        v = np.array(ring[(i + 1) % 3])
        mid = v + ((q - v) + (nx - v)) / np.linalg.norm((q - v) + (nx - v)) * r
        e.append(Edge.make_line((0, *p), (0, *q)))
        e.append(Edge.make_three_point_arc((0, *q), (0, *mid), (0, *nx)))
    out = Solid.extrude(Face(Wire(e)), Vector(w, 0, 0)).moved(at(x=-w / 2))
    foot = box(-w / 2, w / 2, -s - r - 26, s + r + 26, 0, 5)
    body = fuse(out, foot)
    top = [cyl(d + 0.4, w + 2, "x", -w / 2 - 1, y, z) for y, z in c]
    body = cut(body, *top, box(-w, w, -600, 600, -100, 0))
    return holes(body, [at(0, sg * (s + r + 13), 5) for sg in (-1, 1)], 9)


@cached
def window_ct(od=290.0, idd=130.0, t=125.0):
    """Cast resin window current transformer. Bar passes along Y through the origin, feet at z = -od/2 - 14."""
    ring = rev([(-t / 2, idd / 2), (-t / 2, od / 2 - 12), (-t / 2 + 12, od / 2), (t / 2 - 12, od / 2), (t / 2, od / 2 - 12), (t / 2, idd / 2)]).moved(at(rz=90))
    base = box(-138, 138, -t / 2, t / 2, -od / 2 - 14, -od / 2 + 32)
    tb = box(-42, 42, -t / 2 + 8, t / 2 - 8, od / 2 - 10, od / 2 + 22)
    b = cut(fuse(ring, base, tb), cyl(idd, t + 4, "y", 0, -t / 2 - 2, 0))
    return holes(b, [at(x, y, -od / 2 + 32) for x in (-CT_BOLT, CT_BOLT) for y in (-t / 2 + 24, t / 2 - 24)], 13.5)


CT_FEET, CT_BOLT = 290.0 / 2 + 14.0, 119.0


@cached
def voltage_transformer(L=290.0, w=200.0, h=300.0, poles=2):
    """Cast resin voltage transformer; base at z = 0, length along X. Two insulated primary terminals on top, or one (other end earthed)."""
    body = extrude_poly([(-L / 2, 30), (L / 2, 30), (L / 2, h * 0.55), (L / 2 - 45, h * 0.80), (-L / 2 + 45, h * 0.80), (-L / 2, h * 0.55)], w).moved(
        Location(Plane(origin=(0, w / 2, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))))
    horns = [rev([(0, 0), (0, 44), (12, 48), (20, 34), (30, 44), (38, 32), (h * 0.24, 28), (h * 0.24, 0)], axis="z").moved(at(x, 0, h * 0.76)) for x in ((-L / 2 + 70, L / 2 - 70) if poles == 2 else (0.0,))]
    return fuse(body, *horns), box(-L / 2 - 12, L / 2 + 12, -w / 2, w / 2, 0, 30)


@cached
def surge_arrester(h=300.0, d=118.0):
    """Polymer station class arrester standing on z = 0."""
    p = [(12, 0), (12, 34), (18, 34)]
    n = 7
    step = (h - 46) / n
    for i in range(n):
        z = 18 + i * step
        p += [(z + 4, 31), (z + 10, d / 2 if i % 2 == 0 else d / 2 - 9), (z + 14, d / 2 if i % 2 == 0 else d / 2 - 9), (z + step * 0.8, 31)]
    p += [(h - 26, 31), (h - 26, 0)]
    return rev(p, axis="z"), fuse(holes(rod(150, 12), circle(3, 60, origin=(0, 0, 12), axis=(0, 0, 1), ref=(1, 0, 0)), 13), rod(60, 12.01)), fuse(rod(58, 12), rod(16, 26)).moved(at(z=h - 26))


@cached
def surge_capacitor(w=340.0, t=150.0, hc=140.0, hb=270.0):
    """One pole surge capacitor in a stainless can, bushing up, standing on z = 0."""
    can = fuse(box(-w / 2, w / 2, -t / 2, t / 2, 0, hc), *[box(s * (w / 2 + 14) - 14, s * (w / 2 + 14) + 14, -30, 30, 0, 4) for s in (-1, 1)])
    can = holes(can, [at(s * (w / 2 + 15), 0, 4) for s in (-1, 1)], 11)
    p = [(hc, 0), (hc, 40), (hc + 8, 40), (hc + 10, 24)]
    n = 6
    step = (hb - 30) / n
    for i in range(n):
        z = hc + 12 + i * step
        p += [(z + 2, 22), (z + 8, 44), (z + 11, 44), (z + step * 0.82, 22)]
    p += [(hc + hb - 14, 20), (hc + hb - 14, 0)]
    return can, rev(p, axis="z"), rod(16, 14).moved(at(z=hc + hb - 14))


@cached
def wall_bushing(od=90.0, up=150.0, down=150.0, flange=120.0):
    """Epoxy bushing through a sheet at z = 0 for a small insulated lead."""
    p = [(-down, 0), (-down, od * 0.26), (-down * 0.85, od * 0.30)]
    for i in range(2):
        z = -down * 0.75 + i * down * 0.32
        p += [(z, od * 0.30), (z + 6, od * 0.5), (z + 11, od * 0.5), (z + 18, od * 0.30)]
    p += [(-3, od * 0.36), (0, od * 0.36), (0, flange / 2), (12, flange / 2), (14, od * 0.42)]
    for i in range(2):
        z = up * 0.24 + i * up * 0.32
        p += [(z, od * 0.30), (z + 6, od * 0.5), (z + 11, od * 0.5), (z + 18, od * 0.30)]
    p += [(up, od * 0.26), (up, 0)]
    return rev(p, axis="z")


# ================================================================ cable tray (ladder type, NEMA VE 1)
#  Local frame of every piece: rung tops at z = 0, side rails from z = -25 to 75
RAIL_B, RAIL_T, RUNG = -25.0, 75.0, 229.0


def _rail(y, s, t=2.0, fl=18.0):
    """Side rail section as (y, z) corners: web at y, flanges reaching away from the cables."""
    a = [(0, RAIL_B), (fl, RAIL_B), (fl, RAIL_B + t), (t, RAIL_B + t), (t, RAIL_T - t), (fl, RAIL_T - t), (fl, RAIL_T), (0, RAIL_T)]
    return [(y + s * u, z) for u, z in a]


def _yz_face(pts, x=0.0):
    return Face(Wire.make_polygon([(x, y, z) for y, z in pts], close=True))


TAN = 70.0                                       # straight ends on every bend and tee, so splice plates lie flat


def _drill_ends(rails, ends, w):
    """Splice bolt holes: 38 mm from each end of a fitting, through both side rails. ends are placements with +X into the fitting."""
    b = [q * frame((38, sg * (w / 2 + 3), z), (0, sg, 0)) for q in ends for sg in (-1, 1) for z in (5, 45)]
    tools = [Solid.make_cylinder(4.5, 9).moved(q * at(z=-6)) for q in b]
    return [_single(r.cut(*tools)) for r in rails]


def rung_xs(length, first=None):
    """Rung positions of a straight piece; none where the splice bolts go."""
    x = first if first is not None else min(RUNG / 2, length / 2)
    out = []
    while x < length - 14:
        if length < 300 or x < length - 64:
            out.append(x)
        x += RUNG
    return out


def screw_xs(length):
    """Rungs that the cable divider is screwed to: both ends and every third between."""
    r = rung_xs(length)
    return sorted({*r[::3], r[-1]})


def _rung(x, y0, y1):
    """Hollow rung 32 x 20 x 2, top at z = 0."""
    return cut(box(x - 16, x + 16, y0, y1, -20, 0), box(x - 14, x + 14, y0 - 1, y1 + 1, -18, -2))


@cached
def tray_run(length, w=457.0, first=None, div=None):
    """Straight ladder tray along +X from x = 0. div: where a cable divider is screwed on."""
    rails = [Solid.extrude(_yz_face(_rail(s * w / 2, s)), Vector(length, 0, 0)) for s in (-1, 1)]
    if length > 100:
        rails = _drill_ends(rails, [at(), at(length, rz=180)], w)
    r = [_rung(x, -w / 2, w / 2) for x in rung_xs(length, first)]
    if div is not None:
        sx = screw_xs(length)
        r = [cut(q, cyl(4.8, 6, "z", x, div - 9.5, -5)) if x in sx else q for x, q in zip(rung_xs(length, first), r)]
    return Compound(children=[*rails, *r])


@cached
def tray_bend(w=457.0, r=533.0, sweep=90.0, n=5):
    """Level bend turning left, with straight ends. Starts at the origin heading +X; centre of the bend at (TAN, r)."""
    ax = Axis((TAN, r, 0), (0, 0, 1))
    end = at(TAN, r) * at(rz=sweep) * at(0, -r)
    rails = []
    for s in (-1, 1):
        f = _rail(s * w / 2, s)
        straight = Solid.extrude(_yz_face(f), Vector(TAN, 0, 0))
        rails.append(_single(straight.fuse(Solid.revolve(_yz_face(f, TAN), sweep, ax), straight.moved(end))))
    rails = _drill_ends(rails, [at(), end * at(TAN, rz=180)], w)
    rungs = [_rung(0, -r - w / 2, -r + w / 2).moved(at(TAN, r) * at(rz=sweep * (i + 0.5) / n)) for i in range(n)]
    return Compound(children=[*rails, *rungs])


@cached
def tray_tee(w=457.0, r=305.0):
    """Level tee with straight ends. Main run along X through the origin, branch toward -Y."""
    a = w / 2 + r
    far = Solid.extrude(_yz_face(_rail(w / 2, 1), -a - TAN), Vector(2 * (a + TAN), 0, 0))
    sec = [(y - w / 2 - r, z) for y, z in _rail(r, -1)]
    end_x, end_y = Solid.extrude(_yz_face([(y - r - w / 2, z) for y, z in _rail(r, -1)], a), Vector(TAN, 0, 0)), None
    right = Solid.revolve(_yz_face(sec), 90, Axis((0, -a, 0), (0, 0, 1))).moved(at(a, 0, 0))
    leg = Solid.extrude(_yz_face(_rail(-w / 2, -1)), Vector(TAN, 0, 0))
    right = _single(right.fuse(leg.moved(at(a, 0, 0)), leg.mirror(Plane.XZ).moved(at(0, -a, 0) * at(rz=-90))))
    left = right.mirror(Plane.YZ)
    ends = [at(-a - TAN), at(a + TAN, rz=180), at(0, -a - TAN, rz=90)]
    rails = _drill_ends([far, right, left], ends, w)
    corner = [Solid.make_cylinder(r, 60).moved(at(q * a, -a, -40)) for q in (-1, 1)]       # everything ends on the curved side rails

    def across(y, half):
        return _single(box(-half, half, y - 16, y + 16, -20, 0).cut(box(-half - 1, half + 1, y - 14, y + 14, -18, -2), *corner))
    yh = -w / 2 - 60.0                                                                      # header rung over the mouth of the branch; the two middle rungs are welded to it
    rungs = [_single(box(x - 16, x + 16, -w / 2 - 25, w / 2, -20, 0).cut(box(x - 14, x + 14, -w / 2 - 26, w / 2 + 1, -18, -2), *corner)) for x in (-a + 60, a - 60)]
    rungs += [across(yh, a), across(-w / 2 - r * 0.72, w / 2 + 80)] + [_rung(x, yh + 16, w / 2) for x in (-RUNG / 2 - 10, RUNG / 2 + 10)]
    return Compound(children=[*rails, *rungs])


@cached
def tray_drop(w=457.0, r=305.0, n=4):
    """Vertical outside bend: arrives heading +X with a straight end, leaves heading -Z. Cable surface has radius r."""
    def arc(ri, ro, y0, y1):
        f = Face(Wire([Edge.make_line((0, y0, ri), (0, y0, ro)), Edge.make_three_point_arc((0, y0, ro), (ro * math.sin(math.pi / 4), y0, ro * math.cos(math.pi / 4)), (ro, y0, 0)),
                       Edge.make_line((ro, y0, 0), (ri, y0, 0)), Edge.make_three_point_arc((ri, y0, 0), (ri * math.sin(math.pi / 4), y0, ri * math.cos(math.pi / 4)), (0, y0, ri))]))
        return Solid.extrude(f, Vector(0, y1 - y0, 0)).moved(at(TAN, 0, -r))
    out = []
    for s in (-1, 1):
        y = s * w / 2
        a, b = sorted((y, y + s * 2.0))
        web = arc(r + RAIL_B, r + RAIL_T, a, b)
        a, b = sorted((y + s * 2.0, y + s * 18.0))
        out.append(_single(web.fuse(arc(r + RAIL_B, r + RAIL_B + 2, a, b), arc(r + RAIL_T - 2, r + RAIL_T, a, b), Solid.extrude(_yz_face(_rail(y, s)), Vector(TAN, 0, 0)))))
    out = _drill_ends(out, [at()], w)
    rungs = [_rung(0, -w / 2, w / 2).moved(at(TAN, 0, -r) * at(ry=90 * (i + 0.5) / n) * at(z=r)) for i in range(n)]
    return Compound(children=[*out, *rungs])


@cached
def cover_run(length, w=457.0):
    """Raised flat cover: sheet with turned down edges, sitting on the side rails."""
    b = w / 2 + 20
    return extrude_poly([(-b, RAIL_T - 12), (-b + 1.2, RAIL_T - 12), (-b + 1.2, RAIL_T), (0, RAIL_T + 6), (b - 1.2, RAIL_T), (b - 1.2, RAIL_T - 12), (b, RAIL_T - 12), (b, RAIL_T + 1.2), (0, RAIL_T + 7.2), (-b, RAIL_T + 1.2)], length).moved(
        Location(Plane(origin=(0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))


@cached
def cover_bend(w=457.0, r=533.0, sweep=90.0):
    b = w / 2 + 20
    f = [(-b, RAIL_T - 12), (-b + 1.2, RAIL_T - 12), (-b + 1.2, RAIL_T), (b - 1.2, RAIL_T), (b - 1.2, RAIL_T - 12), (b, RAIL_T - 12), (b, RAIL_T + 1.2), (-b, RAIL_T + 1.2)]
    straight = Solid.extrude(_yz_face(f), Vector(TAN, 0, 0))
    end = at(TAN, r) * at(rz=sweep) * at(0, -r)
    return _single(straight.fuse(Solid.revolve(_yz_face(f, TAN), sweep, Axis((TAN, r, 0), (0, 0, 1))), straight.moved(end)))


@cached
def cover_tee(w=457.0, r=305.0):
    a, b = w / 2 + r, w / 2 + 20
    c = a + TAN
    corner = [rod(2 * (r - 20), 3).moved(at(q * a, -a, -1)) for q in (-1, 1)]
    s = cut(extrude_poly([(-a, b), (a, b), (a, -a), (-a, -a)], 1.2), *corner, box(b, a + 1, -a - 1, -a + 0.01, -1, 3))
    return _single(fuse(s, box(-c, -a, -b, b, 0, 1.2), box(a, c, -b, b, 0, 1.2), box(-b, b, -c, -a, 0, 1.2))).moved(at(z=RAIL_T))


@cached
def splice_plate():
    """Joins two side rails; lies against the outside of the web. Joint at x = 0, web face at y = 0, plate toward +Y."""
    p = box(-60, 60, 0, 2.5, RAIL_B + 12, RAIL_T - 12)
    return holes(p, [frame((x, 2.5, z), (0, 1, 0)) for x in (-38, 38) for z in (5, 45)], 9)


@cached
def tray_divider(length):
    """Steel strip that separates power from control cables, foot on the rungs."""
    return holes(fuse(box(0, length, 0, 1.5, 0, 70), box(0, length, -20, 1.5, 0, 1.5)), [at(x, -9.5, 1.5) for x in screw_xs(length)], 4.8, 2)


@cached
def divider_screw():
    """Self drilling pan head screw 4.8 x 13. Seat at z = 0."""
    return fuse(rev([(0, 0), (0, 4.75), (2.2, 4.4), (3.1, 2.5), (3.1, 0)], axis="z"), rev([(0, 0), (0, 2.4), (-10, 2.4), (-13, 0)], axis="z"))


@cached
def cover_clamp(w=457.0, up=0.0):
    """Holds a cover on a side rail: plate on top, hook under the rail flange, one screw. Rail web at y = 0, outside toward +Y."""
    zt = RAIL_T + up + 1.35 + 6 * 14.8 / (w / 2 + 18.8)
    hook = extrude_poly([(33, 55.5), (33, 58), (12.5, 58), (12.5, 72.9), (10, 72.9), (10, 55.5)], 30).moved(Location(Plane(origin=(-15, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    return _single(fuse(box(-15, 15, 4, 33, zt, zt + 2.5), hook, cyl(6, zt + 2.5 - 50.5, "z", 0, 26.5, 50.5), _hex(10, 4).moved(at(0, 26.5, zt + 2.5)), _hex(10, 5).moved(at(0, 26.5, 50.5))))


@cached
def cover_spacer(up):
    """Bent strip that carries a raised cover, on top of a side rail."""
    p = [(4, RAIL_T), (16, RAIL_T), (16, RAIL_T + 2), (6, RAIL_T + 2), (6, RAIL_T + up - 2), (16, RAIL_T + up - 2), (16, RAIL_T + up), (4, RAIL_T + up)]
    return extrude_poly(p, 30).moved(Location(Plane(origin=(-15, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))


def cover_spots(length):
    if length < 300:
        return [length / 2]
    n = math.ceil((length - 180) / 1100)
    return [90 + i * (length - 180) / n for i in range(n + 1)]


def cover_fix(s: Sub, locs, w=457.0, up=0.0):
    """Clamps on both rails at each placement (+X along the tray, rung tops at z = 0)."""
    q = [p * at(0, sg * w / 2, 0, rz=0 if sg > 0 else 180) for p in locs for sg in (1, -1)]
    many(s, f"EL-CLAMP-{w:.0f}{'-R' if up else ''}", f"Cover clamp, {w:.0f} mm tray{', raised cover' if up else ''}", lambda: cover_clamp(w, up), q, mat="304L", kind="buy", cover=True, explode=(0, 0, 700), note="Hooks under the side rail, so wind cannot lift the cover.")
    if up:
        many(s, "EL-COVER-SPACER", "Raised cover spacer", lambda: cover_spacer(up), q, mat="GALV", kind="buy", cover=True, explode=(0, 0, 700))


def tray_clips(s: Sub, locs, w=457.0):
    """Hold-down clips on a flat support. locs: placement of the tray centre on the support, +X along the tray, seat at z = 0."""
    many(s, "EL-CLIP", "Tray hold-down clip", hold_down, [p * at(0, sg * (w / 2 + 26.0), 0, rz=180 if sg > 0 else 0) for p in locs for sg in (1, -1)], mat="GALV", kind="buy")


def spread_offsets(ods, lo, hi):
    """Side by side positions for cables of these diameters between two edges of the tray."""
    gap = max(2.0, (hi - lo - sum(ods)) / (len(ods) + 1))
    x, out = lo + gap, []
    for d in ods:
        out.append(x + d / 2)
        x += d + gap
    return out


def assign(route, w=457.0):
    """Cable schedule of a route with a place across the tray for each: power left of the divider, control right of it."""
    rows = [dict(zip(("route", "kind", "use", "make", "od", "to"), c)) for c in C.TRAY_CABLES if c[0] == route]
    pw, ct = [r for r in rows if r["kind"] == "power"], [r for r in rows if r["kind"] == "control"]
    div = w / 2 - C.tray_split(route, w)[0]
    for r, d in zip(pw, spread_offsets([r["od"] for r in pw], div + 4, w / 2 - 8)):
        r["d"] = d
    for r, d in zip(ct, spread_offsets([r["od"] for r in ct], -w / 2 + 8, div - 22)):
        r["d"] = d
    return rows, div


def tray_joint(s: Sub, loc: Location, w=457.0):
    """Splice plates and bolts at a joint: loc has +X along the tray, rung tops at z = 0."""
    pl, bl = [], []
    for sg in (-1, 1):
        q = loc * at(0, sg * (w / 2 + 2.0), 0, rz=0 if sg > 0 else 180)
        pl.append(q)
        bl += [q * frame((x, -2.0, z), (0, -1, 0)) for x in (-38, 38) for z in (5, 45)]
    many(s, "EL-TRAY-SPLICE", "Tray splice plate", splice_plate, pl, mat="GALV", kind="buy")
    many(s, "EL-TRAY-BOLT", "Tray bolt M8, round head inside", lambda: fuse(rev([(0, 0), (0, 9), (1.5, 9), (4.5, 5), (4.5, 0)], axis="z"), rod(8, 16).moved(at(z=-15.9)), _hex(13, 6.8).moved(at(z=-11.3))), bl, mat="8.8", kind="std",
         note="Smooth head inside the tray, nut outside, so nothing can cut into a cable.")


# ================================================================ posts, strut, enclosures
@cached
def strut(length, back_to_back=False):
    """41 x 41 slotted framing channel along +X, open side up, back at z = 0."""
    p = [(-20.6, 0), (20.6, 0), (20.6, 41.3), (11, 41.3), (11, 34), (13.4, 34), (13.4, 38.8), (18.1, 38.8), (18.1, 2.5), (-18.1, 2.5), (-18.1, 38.8), (-13.4, 38.8), (-13.4, 34), (-11, 34), (-11, 41.3), (-20.6, 41.3)]
    return extrude_poly(p, length).moved(Location(Plane(origin=(0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))


@cached
def enclosure(w, h, d, t=2.0):
    """Wall box: back at y = 0, door toward +Y, bottom at z = 0, centred on x. Returns body, door, plate, rails, terminals."""
    body = tray_box(-w / 2, w / 2, 0, d - 22, 0, h, t, "y+")
    door = fuse(cut(box(-w / 2 - 3, w / 2 + 3, d - 24, d, -3, h + 3), box(-w / 2 - 1, w / 2 + 1, d - 25, d - 2, -1, h + 1)), *[cyl(22, 9, "y", w / 2 - 28, d, z) for z in (h * 0.22, h * 0.78)])
    plate = box(-w / 2 + 25, w / 2 - 25, 16, 18.5, 25, h - 25)
    n = max(1, int((h - 160) / 150))
    zs = [110 + (h - 220) * (i + 0.5) / n for i in range(n)]
    rails = Compound(children=[box(-w / 2 + 40, w / 2 - 40, 18.5, 26, z - 17.5, z + 17.5) for z in zs])
    pitch = 8.0
    k = int((w - 110) / pitch)
    term = Compound(children=[box(-k * pitch / 2 + i * pitch, -k * pitch / 2 + i * pitch + 6.8, 26, 72, z - 29, z + 29) for z in zs for i in range(k)])
    return body, door, plate, rails, term


# ================================================================ steel post for trays
@cached
def tray_post(height, arm=518.0, levels=(0.0,)):
    """Post with cantilever arms toward +Y. Foot at the origin, `height` is the top of the lowest arm; levels are offsets above it."""
    top = height + max(levels) + 60
    col = hss(102, 102, 6.4, top - 45).moved(at(z=45))
    base = holes(box(-140, 140, -140, 140, 25, 45), [at(x, y, 45) for x in (-105, 105) for y in (-105, 105)], 22)
    cap = box(-56, 56, -56, 56, top, top + 5)
    arms = []
    for lv in levels:
        z = height + lv
        arms.append(hss(50, 50, 4, arm).moved(Location(Plane(origin=(0, 51, z - 25), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))))
        arms.append(extrude_poly([(51, z - 50), (51, z - 200), (63, z - 200), (240, z - 62), (240, z - 50)], 8).moved(Location(Plane(origin=(-4, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))))
        arms.append(box(-25, 25, 51 + arm, 51 + arm + 4, z - 50, z))
    return _single(fuse(col, base, cap, *arms))


@cached
def hold_down():
    """Clip that holds a tray rail flange on a support arm. Bolt axis at the origin, seat on the arm at z = 0, clip toward +Y."""
    return fuse(box(-15, 15, -14, 14, 2.2, 5.2), box(-15, 15, -14, -11, 0, 2.2), rod(8, 11.5), _hex(13, 5.3).moved(at(z=5.2)))

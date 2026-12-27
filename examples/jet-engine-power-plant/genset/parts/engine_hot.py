"""Engine, hot half: diffuser, combustor, HP and LP turbines, LP mid-shaft, turbine rear frame, thrust balance piston.

Engineering reconstruction from public data and this project's own cycle and mean-line results. It is not CFM
International's geometry. All profiles below are (engine-local x, radius) in mm: x runs aft from the engine front face.
A third number on a corner is its fillet radius. Parts are modelled at hot running clearance.
"""
from __future__ import annotations

import functools
import json
import math
from pathlib import Path

import numpy as np
from build123d import Axis, Compound, Edge, Face, Location, Plane, SkipClean, Solid, Vector, Wire
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import GeomAbs_SurfaceType
from OCP.GProp import GProp_GProps
from OCP.IMeshTools import IMeshTools_Parameters
from OCP.TopAbs import TopAbs_Orientation
from OCP.TopLoc import TopLoc_Location

from .. import kit, layout as L, live
from ..calc.ratings import N_HP_MAX, N_LP_MAX
from ..airfoil import section
from ..checks import Checks
from ..kit import MAT, Sub, _single, box, circle, cut, extrude_poly, flip, frame, fuse, holes, memo, polygon, rev, rod, sweep_tube, tube

X0, ZC = L.X_ENG, L.Z_CL
E = Location((X0, 0, ZC))                       # engine-local to package axes
EN = L.ENGINE


# ================================================================ helpers
def cached(fn):
    """The kit's disk cache with the layout constants a builder reads added to the key. Without them a moved station would leave
    the old part in place."""
    def names(code):
        return set(code.co_names).union(*[names(q) for q in code.co_consts if hasattr(q, "co_names")])

    @functools.wraps(fn)
    def run(*args, constants=()):
        return fn(*args)
    used, stored = sorted(names(fn.__code__)), memo(run)

    @functools.wraps(fn)
    def call(*args):
        g = fn.__globals__
        return stored(*args, constants=tuple((n, repr(g[n])) for n in used if isinstance(g.get(n), (int, float, str, tuple, list, dict))))
    return call


def line(xa, ra, xb, rb):
    return lambda x: ra + (rb - ra) * (x - xa) / (xb - xa)


HUB = {n: line(r.x_le, r.hub_in, r.x_te, r.hub_out) for n, r in L.row.items()}   # flow path walls through each row
TIP = {n: line(r.x_le, r.tip_in, r.x_te, r.tip_out) for n, r in L.row.items()}
RC = line(*EN["lpt_case"][0], *EN["lpt_case"][1])                                # LP turbine case, inside radius
T_SHROUD = 20.5                                 # HP shroud support ring over the HP blades, mm: stops a released blade
T_CONTAIN = 9.2                                 # its wall over the last stage, mm: stops a released blade


def ring(n, r=0.0, x=0.0, start=0.0, facing="radial", angles=None):
    """Placements about the engine axis in package coordinates. Angle zero is up, positive toward -Y."""
    return circle(n, r, (X0 + x, 0, ZC), (1, 0, 0), (0, 0, 1), start, facing, angles)


def lring(n, r=0.0, x=0.0, start=0.0, facing="axis", angles=None):
    """The same in engine-local coordinates, for cutting tools and fused details."""
    return circle(n, r, (x, 0, 0), (1, 0, 0), (0, 0, 1), start, facing, angles)


def common(a, *b):
    """What a shares with every other solid."""
    for q in b:
        a = _single(a.intersect(q))
    return a


def join(*shapes):
    """Fuse without merging neighbouring faces of the same surface. The merge breaks stepped cones."""
    with SkipClean():
        return fuse(*shapes)


def turn(shape, deg):
    return shape.moved(Location((0, 0, 0), (deg, 0, 0)))


def rv(pts, angle=360.0):
    """Revolve a profile whose corners may carry a fillet radius. Fillets are shrunk where a side is too short."""
    p = [np.array(q[:2], float) for q in pts]
    want = [q[2] if len(q) > 2 else 0.0 for q in pts]
    n, half, take = len(p), [], []
    for i in range(n):
        u, v = p[i - 1] - p[i], p[(i + 1) % n] - p[i]
        c = np.clip(u @ v / np.linalg.norm(u) / np.linalg.norm(v), -1, 1)
        half.append(math.acos(c) / 2)
        take.append(want[i] / math.tan(half[i]) if want[i] else 0.0)
    for _ in range(3):
        for i in range(n):
            j = (i + 1) % n
            room = 0.98 * np.linalg.norm(p[j] - p[i])
            if take[i] + take[j] > room:
                k = room / (take[i] + take[j])
                take[i], take[j] = take[i] * k, take[j] * k
    radii = {i: take[i] * math.tan(half[i]) for i in range(n) if take[i] > 0.02}
    r = rev([tuple(q) for q in p], angle, radii or None)
    return turn(r, 16.5) if angle >= 360 else r              # keeps the seam off the planes people cut along


def sector(pts, deg, gap=0.0):
    """Part of a ring, centred on angle zero, deg wide less a gap in mm."""
    a = deg - math.degrees(gap / np.mean([q[1] for q in pts]))
    return turn(rv(pts, a), -a / 2)


def sheet(pts, t):
    """Closed outline of sheet metal: a polyline thickened by t to the left of its direction of travel."""
    p = [np.array(q, float) for q in pts]
    d = [(b - a) / np.linalg.norm(b - a) for a, b in zip(p, p[1:])]
    nrm = [np.array([-v[1], v[0]]) for v in d]
    off = [p[0] + nrm[0] * t]
    for i in range(1, len(p) - 1):
        m = nrm[i - 1] + nrm[i]
        off.append(p[i] + m * t * 2 / (m @ m))
    off.append(p[-1] + nrm[-1] * t)
    return [tuple(q) for q in p] + [tuple(q) for q in off[::-1]]


def teeth(x0, x1, n, base, tip, wb=2.0, wt=0.5):
    """Corner points of n labyrinth teeth between x0 and x1 on a surface at radius base."""
    out = []
    for xc in (np.linspace(x0, x1, n) if n > 1 else [x0]):
        out += [(xc - wb / 2, base), (xc - wt / 2, tip), (xc + wt / 2, tip), (xc + wb / 2, base)]
    return out


def lite(shape, tol, ang=0.5):
    """Mesh a part at a stated coarseness. triangles() then thins what the mesher overdoes."""
    BRepTools.Clean_s(shape.wrapped)
    p = IMeshTools_Parameters()
    p.Deflection, p.Angle, p.InParallel, p.Relative = tol, ang, True, False
    BRepMesh_IncrementalMesh(shape.wrapped, p)
    return shape


def zipper(ua, ub, a0, b0):
    """Strip of triangles between two chains of nodes sorted by u, numbered from a0 and b0. Counter-clockwise in (u, v)."""
    t, i, j, na, nb = [], 0, 0, len(ua), len(ub)
    while i < na - 1 or j < nb - 1:
        if j == nb - 1 or (i < na - 1 and ua[i + 1] <= ub[j + 1]):
            t.append((a0 + i, a0 + i + 1, b0 + j))
            i += 1
        else:
            t.append((a0 + i, b0 + j + 1, b0 + j))
            j += 1
    return t


def triangles(shape):
    """Vertices, normals and triangles of a meshed part, as live.mesh gives them, with two exceptions. Turned fillets are drawn with
    one row of triangles, large ones with a few; the mesher spends six or more on each. They keep the true surface normals, so they
    still look round. Airfoil faces, where it spends thousands, are laced from edge to edge in order along the chord and shaded
    smoothly from one span to the next."""
    verts, tris, base, soft, exact_ = [], [], 0, [], []
    for face in shape.faces():
        w, loc = face.wrapped, TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(w, loc)
        if tri is None:
            continue
        m = None if loc.IsIdentity() else live.trsf_matrix(loc.Transformation())
        n = tri.NbNodes()
        p = np.array([(q.X(), q.Y(), q.Z()) for q in (tri.Node(i) for i in range(1, n + 1))])
        t = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)], dtype=np.int64) - 1
        surf, round_ = BRepAdaptor_Surface(w), None
        if surf.GetType() == GeomAbs_SurfaceType.GeomAbs_Torus and len(face.edges()) <= 4 and tri.HasUVNodes():
            uv = np.array([(q.X(), q.Y()) for q in (tri.UVNode(i) for i in range(1, n + 1))])
            v0, v1 = uv[:, 1].min(), uv[:, 1].max()
            rows = []
            for v in (v0, v1):
                k = np.flatnonzero(abs(uv[:, 1] - v) < 1e-6)
                rows.append(k[np.argsort(uv[k, 0])])
            r = surf.Torus().MinorRadius()
            m_ = max(1, math.ceil(r * (1 - math.cos((v1 - v0) / 2)) / 1.6 - 0.05))      # rows: chord stays within about 1.6 mm of the arc
            m_ = m_ if m_ == 1 else max(2, math.ceil((v1 - v0) / 2 / math.acos(max(-1.0, 1 - 0.8 / r))))
            full = all(len(k) > 8 and np.ptp(uv[k, 0]) > 6.2 for k in rows)
            if full and 2 * m_ * len(rows[0]) < len(t):
                u0 = uv[rows[0], 0]
                pts, q3_ = [p[rows[0]]], [u0]
                for j in range(1, m_):
                    v = v0 + (v1 - v0) * j / m_
                    pts.append(np.array([(a.X(), a.Y(), a.Z()) for a in (surf.Value(float(u), float(v)) for u in u0)]))
                    q3_.append(u0)
                pts.append(p[rows[1]])
                q3_.append(uv[rows[1], 0])
                if m is not None and m_ > 1:                            # surface values already carry the location; undo it for the common step below
                    inv = np.linalg.inv(m)
                    pts[1:-1] = [a @ inv[:3, :3].T + inv[:3, 3] for a in pts[1:-1]]
                tt, o = [], 0
                for j in range(m_):
                    tt += zipper(q3_[j], q3_[j + 1], o, o + len(q3_[j]))
                    o += len(q3_[j])
                p, t = np.vstack(pts), np.array(tt, dtype=np.int64)
                round_ = np.concatenate(q3_), np.concatenate([np.full(len(k), v0 + (v1 - v0) * j / m_) for j, k in enumerate(q3_)])
        foil_ = surf.GetType() == GeomAbs_SurfaceType.GeomAbs_BSplineSurface
        if foil_ and tri.HasUVNodes():
            rim = set()
            for e in face.edges():
                pol = BRep_Tool.PolygonOnTriangulation_s(e.wrapped, tri, loc)
                if pol is not None:
                    rim.update(pol.Node(i) - 1 for i in range(1, pol.NbNodes() + 1))
            rim = np.array(sorted(rim), dtype=np.int64)
            uv = np.array([(q.X(), q.Y()) for q in (tri.UVNode(int(i) + 1) for i in rim)]).reshape(-1, 2)
            low = np.zeros(len(uv), bool)
            if len(uv) > 4:                                             # one end of the span is a full section line; the rest of the rim is the other
                wide = np.ptp(uv[:, 0]) * 0.98
                top, bot = (abs(uv[:, 1] - q) < 1e-7 for q in (uv[:, 1].max(), uv[:, 1].min()))
                low = ~top if top.sum() > 2 and np.ptp(uv[top, 0]) > wide else bot if bot.sum() > 2 and np.ptp(uv[bot, 0]) > wide else uv[:, 1] < (uv[:, 1].min() + uv[:, 1].max()) / 2
            ka, kb = (np.flatnonzero(k)[np.argsort(uv[k, 0], kind="stable")] for k in (low, ~low))
            if len(ka) > 2 and len(kb) > 2 and len(t) > 2.5 * len(rim):   # plain patches stay as the mesher made them
                p, t = p[rim[np.concatenate([ka, kb])]], np.array(zipper(uv[ka, 0], uv[kb, 0], 0, len(ka)), dtype=np.int64)
        if m is not None:
            p = p @ m[:3, :3].T + m[:3, 3]
        if w.Orientation() == TopAbs_Orientation.TopAbs_REVERSED:
            t = t[:, ::-1]
        verts.append(p)
        tris.append(t + base)
        if foil_:
            soft.append(np.arange(base, base + len(p)))
        if round_ is not None:
            ax = surf.Torus().Position()                                    # placed like the points, location included
            xd, yd, zd = (np.array([q.X(), q.Y(), q.Z()]) for q in (ax.XDirection(), ax.YDirection(), ax.Direction()))
            u, v = (q[:, None] for q in round_)
            exact_.append((base, np.cos(v) * (np.cos(u) * xd + np.sin(u) * yd) + np.sin(v) * zd))
        base += len(p)
    v, t = np.vstack(verts), np.vstack(tris)
    a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
    fn, nrm = np.cross(b - a, c - a), np.zeros_like(v)
    for k in range(3):
        np.add.at(nrm, t[:, k], fn)
    ln = np.linalg.norm(nrm, axis=1, keepdims=True)
    nrm = nrm / np.where(ln > 0, ln, 1)
    for i, q in exact_:                                                     # surface normals, turned to the side the triangles face
        k = slice(i, i + len(q))
        nrm[k] = q * np.sign(np.einsum("ij,ij->i", q, nrm[k]).sum())
    if soft:
        k = np.concatenate(soft)
        _, g = np.unique(np.round(v[k], 3), axis=0, return_inverse=True)
        g, acc = g.ravel(), np.zeros((len(k), 3))
        np.add.at(acc, g, nrm[k])
        q = acc[g]
        q /= np.maximum(np.linalg.norm(q, axis=1, keepdims=True), 1e-9)
        near = np.einsum("ij,ij->i", q, nrm[k]) > 0.85
        nrm[k[near]] = q[near]
    return v, nrm, t


def inset(v, n, e=0.04):
    """Draw a part e mm smaller all over, corners kept closed, so faces in contact do not flicker against each other."""
    _, g = np.unique(np.round(v, 3), axis=0, return_inverse=True)
    g = g.ravel()
    k = np.bincount(g).astype(float)
    d = np.zeros((len(k), 3))
    for _ in range(25):
        r = -e - np.einsum("ij,ij->i", n, d[g])
        for c in range(3):
            d[:, c] += np.bincount(g, r * n[:, c], len(k)) / k
    return v + d[g]


def volume(shape):
    """Volume in mm3 by adaptive integration. The default routine reads spline airfoils about 30 % light."""
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, p, 1e-3, False, False)
    return p.Mass()


def inertia(items):
    """Mass (kg) and polar inertia (kg m2) of registered parts about the engine axis."""
    m = j = 0.0
    for it in items:
        p = GProp_GProps()
        BRepGProp.VolumeProperties_s(it.shape.wrapped, p, 1e-3, False, False)
        rho = it.mass / p.Mass()                                    # kg/mm3, true to any mass override
        c, t = p.CentreOfMass(), p.MatrixOfInertia()
        c = np.array([c.X(), c.Y(), c.Z()])
        t = np.array([[t.Value(a, b) for b in (1, 2, 3)] for a in (1, 2, 3)])
        for q in it.mats:
            ax = q[:3, :3].T @ np.array([1.0, 0, 0])
            w = q[:3, :3] @ c + q[:3, 3]
            j += rho * (ax @ t @ ax) + it.mass * (w[1] ** 2 + (w[2] - ZC) ** 2)
            m += it.mass
    return m, j * 1e-6


# ---------------------------------------------------------------- engine fasteners
#  thread: 12-point size across flats, flange diameter, flange thickness, head height, nut height
MJ = {5: (6, 10.0, 1.0, 5.0, 5.5), 6: (8, 12.2, 1.2, 6.0, 6.5), 8: (10, 15.5, 1.5, 7.5, 8.5), 10: (12, 19.0, 1.8, 9.0, 10.5), 12: (15, 23.0, 2.2, 11.0, 12.5)}
PITCH = {5: 0.8, 6: 1.0, 8: 1.25, 10: 1.5, 12: 1.75}


def _bihex(af, h):
    a, b = af / math.sqrt(3), af / 2 / math.cos(math.radians(15))
    return extrude_poly([((a if i % 2 == 0 else b) * math.cos(math.radians(15 * i)), (a if i % 2 == 0 else b) * math.sin(math.radians(15 * i))) for i in range(24)], h)


def mj_bolt(d, L_):
    af, fd, ft, hh, _ = MJ[d]
    return fuse(_bihex(af, hh), rev([(-L_, 0), (-L_, d / 2 - 0.5), (-L_ + 0.5, d / 2), (0, d / 2), (0, fd / 2), (ft, fd / 2), (ft + 0.6, af / 2), (ft + 0.6, 0)], axis="z"))


def mj_nut(d):
    af, fd, ft, _, nh = MJ[d]
    body = fuse(_bihex(af, nh), rev([(0, 0), (0, fd / 2), (ft, fd / 2), (ft + 0.6, af / 2), (ft + 0.6, 0)], axis="z"))
    return cut(body, rod(d + 0.04, nh + 2).moved(Location((0, 0, -1))))


def mj(s, d, locs, grip=None, *, tag, mat="A286", nut=True, embed=None, explode=None, nut_mat="A286", length=None, cover=False):
    """12-point flange bolts as used on aero engines: no loose washers, self-locking nuts, heat resisting alloys.

    Placements are on the head seat, +Z out of the joint. With nut=False the bolt runs embed mm into a tapped hole.
    tag names the joint, so each joint pulls apart with its own parts. Tags starting HP or LP turn with that spool."""
    sfx = f"-{tag}"
    need = grip + MJ[d][4] + 1.5 * PITCH[d] if nut else grip + embed
    gap = Location((0, 0, 0.01))                                    # keeps seat faces from coinciding exactly, which the kernel misjudges
    L_ = length or (int(math.ceil(need / 2.0) * 2) if nut else round(need))
    nm = {"A286": "A286", "IN718": "Inconel 718"}[mat]
    s.std(f"FB-M{d}x{L_}-{mat}{sfx}", f"12-point flange bolt MJ{d} x {L_}, ISO 5855 thread, {nm}", lambda: mj_bolt(d, L_), [q * gap for q in locs], mat=mat, explode=explode)
    if nut:
        s.std(f"FN-M{d}-{nut_mat}{sfx}", f"Self-locking 12-point flange nut MJ{d}, ISO 5855 thread, silver plated", lambda: mj_nut(d),
              [flip(q, grip) * gap for q in locs], mat=nut_mat, explode=explode)
    if cover:
        for pn in (f"FB-M{d}x{L_}-{mat}{sfx}", f"FN-M{d}-{nut_mat}{sfx}"):
            if pn in s.items:
                s.items[pn].cover = s.items[pn].dirty = True
    return L_


class HotSub(Sub):
    """Subsystem that draws with lite(). The shared version measures the bounding box first, and that throws the light mesh away.

    Parts that fit line to line share a surface, which flickers when the model is cut open. On screen only, listed bores
    are drawn 0.3 mm large, bolt shanks 7 % thin and every part 0.04 mm small. The CAD keeps the true sizes."""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.grain, self.next, self.fits = {}, None, {}

    def _publish(self, it):
        tol, ang = self.grain.setdefault(it.pn, (self.next or (0.25, 1.4, ()))[:2])
        fits = self.fits.setdefault(it.pn, self.next[2] if self.next else ())
        v, n, t = triangles(lite(it.shape, tol, ang))
        if it.pn.startswith("FB-M"):
            d = float(it.pn[4:].split("x")[0])
            k = (abs(np.hypot(v[:, 0], v[:, 1]) - d / 2) < 1e-3) & (v[:, 2] < 1e-6)
            v[k, :2] *= 0.93
        true, v = v, inset(v, n)
        for bore in fits:
            r, *c = bore if isinstance(bore, tuple) else (bore, 0.0, 0.0)
            d = true[:, 1:] - c
            q = np.hypot(d[:, 0], d[:, 1])
            k = abs(q - r) < 2e-3
            v[k, 1:] = c + d[k] * ((r + (0.8 if any(c) else 0.3)) / q[k])[:, None]          # small holes have fewer sides, so they need more
        live.write_part(self.key, it.pn, dict(name=it.name, spec=it.spec, finish=it.finish, mass=round(it.mass, 5), note=it.note, cover=it.cover, explode=it.explode), v, n, t, it.mats)
        it.dirty = False


def add(s, name, shape, at=None, *, tol=0.35, ang=0.5, exact=False, fits=(), **kw):
    """Register a part with a light mesh. exact=True weighs it by adaptive integration (anything with an airfoil). fits lists the
    radii of bores that sit on another part: a number for one round the engine axis, (radius, y, z) for one beside it."""
    if isinstance(shape, (list, tuple)):
        shape = Compound(children=list(shape)) if len(shape) > 1 else shape[0]
    if exact:
        kw["mass"] = volume(shape) * MAT[kw["mat"]].rho * 1e-9
    s.next = (tol, ang, tuple(fits))
    try:
        return s.add(name, shape, E if at is None else at, tol=tol, **kw)
    finally:
        s.next = None


# ================================================================ meridional profiles
# The LP rotor runs 1.5 mm forward of the mean-line positions. Its shaft is washed by cool booster air and grows about 3 mm
# less than the hot cases, so a cold rotor sits further aft: the gap behind each blade row is the one that closes.
DX = -1.5
# Blade platform and band ends, set just outside the airfoil edges at that radius
BAND = {"hpt-n1": (1760.0, 1807.0), "hpt-r1": (1810.2, 1849.6), "lpt-n1": (1887.2, 1920.9), "lpt-r1": (1925.1, 1947.9), "lpt-n2": (1952.4, 1981.5),
        "lpt-r2": (1984.6, 2009.4), "lpt-n3": (2013.5, 2047.3), "lpt-r3": (2051.1, 2081.5), "lpt-n4": (2086.9, 2132.6), "lpt-r4": (2138.6, 2181.7)}
FLOOR = 2.5                                      # LP platform and band thickness

# Blade root slots. rim: post outer radius; x: rim width
HP_ROOT = dict(n=79, rim=313.5, x=(1812.0, 1848.0), slot=283.0)
LP_RIM = {1: (384.5, 1925.5, 1947.5), 2: (398.5, 1985.0, 2009.0), 3: (396.0, 2051.5, 2081.1), 4: (362.0, 2139.0, 2181.3)}   # rim radius, x
LP_N = {k: L.row[f"lpt-r{k}"].count for k in (1, 2, 3, 4)}


def dovetail(k, clear=0.0):
    """Half outline of an LP blade root as (y, r) from the rim down, and the root bottom radius. clear grows it into the slot."""
    rim, p = LP_RIM[k][0], 2 * math.pi * LP_RIM[k][0] / LP_N[k]
    a, b = 0.19 * p, 0.31 * p
    c = clear
    pts = [(a + c, rim), (a + c, rim - 0.20 * p + 0.4 * c), (b + c, rim - 0.32 * p + 0.4 * c), (b + c, rim - 0.42 * p - 0.4 * c), (a + 0.4 * c, rim - 0.62 * p - c)]
    return pts, rim - 0.62 * p


SLOT4 = {k: dovetail(k)[1] - 2.0 for k in (1, 2, 3, 4)}       # slot floor: 2 mm under the root for the lock strip


def firtree(clear=0.0):
    """Half outline of the HP blade root, three pairs of 45 degree load flanks, as (y, r) from the rim down."""
    c = clear
    top = [(5.5, 313.5), (5.5, 310.6), (8.1, 308.0), (8.1, 306.8), (4.5, 302.6), (4.5, 301.6), (6.7, 299.4), (6.7, 298.3), (3.3, 294.6), (3.3, 293.7),
           (5.1, 291.9), (5.1, 290.8), (3.4, 287.0)]
    return [(y + c, r) for y, r in top]


def profiles():
    """Every axisymmetric part as its cross-section outline."""
    P = {}
    # ------------------------------------------------ diffuser, combustor cases, compressor discharge seal
    P["case"] = [(1400, 320), (1400, 372), (1412, 372), (1412, 350, 1.5), (1425, 350, 12), (1452, 415, 20), (1778, 415, 4), (1778, 450), (1790, 450),
                 (1790, 409.5), (1457, 409.5, 18), (1431, 343.5, 8), (1412, 343.5), (1412, 320)]
    P["diff_outer"] = [(1401.5, 271.5), (1466, 300.5), (1466, 303), (1438, 291.4, 5), (1421, 321, 5), (1421, 343.5), (1412, 343.5), (1412, 322, 6),
                       (1427, 286.8, 4), (1401.5, 275)]
    P["diff_inner"] = [(1401.5, 252.5), (1401.5, 249.5), (1441, 262, 4), (1441, 219), (1449, 219), (1449, 265, 4), (1466, 271), (1466, 274)]
    P["cdp_carrier"] = [(1407, 219.5), (1441, 219.5), (1441, 243), (1435, 243), (1435, 224, 2), (1407, 224)]
    P["cdp_land"] = [(1409, 216), (1437, 216), (1437, 219.5), (1409, 219.5)]
    P["inner_case"] = [(1449, 219), (1449, 247.5), (1742, 247.5, 2), (1742, 268.5), (1750, 268.5), (1750, 242), (1456, 242, 3), (1456, 219)]
    # ------------------------------------------------ HP rotor
    P["hp_shaft"] = [(1400, 185), (1400, 208), (1407, 208), (1409.5, 212.5), *teeth(1412.5, 1435, 5, 212.5, 215.5), (1441, 212.5, 15), (1493, 180, 40),
                     (1562, 180, 60), (1742, 141, 40), (1768, 141, 4), (1768, 168), (1777, 168), (1777, 134), (1744, 134, 40), (1560, 174, 60),
                     (1490, 174, 40), (1436, 207.5, 12), (1412, 207.5, 1), (1412, 185)]
    P["hp_seal"] = [(1764, 109, 1), (1764, 125, 2), (1777, 132, 3), (1777, 172, 10), (1795.5, 210.5, 4), (1764, 210.5), (1764, 214.5), *teeth(1766.5, 1781.5, 4, 214.5, 218),
                    (1797, 214.5, 4), (1799.8, 239.5, 3), (1787, 239.5), (1787, 243), *teeth(1788.6, 1797.4, 3, 243, 246, 1.8), (1801.5, 243, 2), (1802.5, 300),
                    (1811.8, 300), (1811.8, 290.5), (1806, 290.5, 2), (1806.5, 250), (1806, 214, 12), (1783, 168, 8), (1783, 131, 2), (1785, 125, 2), (1785, 109, 1)]
    P["hp_disc"] = [(1755, 65, 2), (1755, 104.5, 5), (1787.5, 104.5, 4), (1787.5, 116, 8), (1808, 134, 5), (1783, 134), (1783, 165), (1785, 168), (1791, 168), (1791, 142, 4),
                    (1811, 142, 6), (1818, 245, 30), (1818, 260, 10), (1812, 271, 2), (1812, 313.5), (1848, 313.5), (1848, 311.5), (1854.5, 311.5), (1854.5, 302.5), (1852.4, 302.5),
                    (1852.4, 307.2), (1848, 307.2), (1848, 279), (1852.6, 279), (1852.6, 273.5), (1848, 271, 2), (1842, 260, 10), (1842, 245, 30), (1845, 145, 8), (1846, 134.3, 4),
                    (1858, 134.3, 3), (1858, 162), (1866, 162), (1866, 126), (1846.5, 126, 4), (1856, 111, 8), (1856, 65, 2)]
    P["hp_retainer"] = [(1848.1, 282), (1848.1, 306.9), (1852.1, 306.9), (1852.1, 282)]
    P["hp_retainer_lock"] = [(1848.1, 279.1), (1848.1, 281.8), (1852.1, 281.8), (1852.1, 279.1)]
    P["hp_rear"] = [(1858, 62), (1858, 101, 3), (1866, 109, 3), (1866, 162), (1875, 162), *teeth(1877, 1889, 3, 162, 166), (1892, 162), (1892, 158), (1874, 158, 1.4),
                    (1874, 104, 5), (1885, 100, 5), (1905, 100), *teeth(1908, 1928, 5, 100, 103.5), (1930, 100), (1930, 94), (1902, 94), (1902, 92), (1867, 92), (1867, 62)]
    # ------------------------------------------------ HP nozzle support, shrouds, HP turbine case
    P["nozzle_support"] = [(1750, 221.5), (1750, 268.5), (1752.2, 271, 3), (1781, 299, 4), (1781, 322.5), (1788, 322.5), (1788, 297, 5), (1757, 266.5, 1.5), (1757, 224.5, 3),
                           (1786, 224.5), (1786, 221.5)]
    P["nozzle_support_land"] = [(1764, 218.5), (1764, 221.5), (1785.5, 221.5), (1785.5, 218.5)]
    P["inducer"] = [(1788, 322.5), (1792.5, 322.5), (1792.5, 252, 2), (1799.5, 252), (1799.5, 249.5), (1785, 249.5, 1), (1785, 224.5), (1779, 224.5), (1779, 250, 4), (1788, 259, 4)]
    P["inducer_land"] = [(1786, 246.5), (1786, 249.5), (1799, 249.5), (1799, 246.5)]
    P["shroud_support"] = [(1790, 394.5), (1790, 450), (1797, 450), (1797, 394.5 + T_SHROUD, 2.5), (1852.5, 394.5 + T_SHROUD), (1852.5, 392.6), (1845, 392.6), (1845, 388.7),
                           (1850.5, 388.7), (1850.5, 385), (1839.5, 385), (1839.5, 394.5, 2), (1808, 394.5, 2), (1808, 383.2), (1812.5, 383.2), (1812.5, 379.4), (1802, 379.4), (1802, 394.5, 2)]
    T = TIP["hpt-r1"]
    P["shroud"] = [(1808.3, T(1808.3)), (1852, T(1852)), (1852, 392), (1845.6, 392), (1845.6, 389), (1851, 389), (1851, 384.7), (1846, 384), (1818, 378.7, 2), (1818, 386.6),
                   (1808.3, 386.6), (1808.3, 383.5), (1813, 383.5), (1813, 379.1), (1808.3, 379.1)]
    P["shroud_clip"] = [(1852.5, 378), (1852.5, 404.5), (1856.5, 404.5), (1856.5, 378)]
    P["hp_case"] = [(1797, 418.5), (1797, 450), (1807, 450), (1807, 425, 2), (1821, 425, 6), (1821, 512), (1830, 512), (1830, 478), (1828, 478, 1), (1828, 418.5, 8)]
    # ------------------------------------------------ transition duct and the static wall between the turbines
    P["duct_inner"] = sheet([(1884.9, 384.0), (1883.2, 378.0), (1880, 367), (1874.4, 350), (1868, 336.5), (1861.5, 329), (1855.5, 327.2)], 1.8)
    P["duct_inner_leg"] = [(1875.6, 351), (1898, 341.5, 2), (1898, 362), (1901, 362), (1901, 338, 2), (1874.6, 348.6)]
    P["duct_outer"] = sheet([(1858.5, 377.8), (1864, 380), (1870.5, 390), (1877, 407.5), (1883, 426.5), (1886.8, 439.5)], 2.0)
    P["duct_outer"] = [(1856.5, 377.8), *P["duct_outer"][:6], (1885.3, 442), (1885.3, 450.2, 1), (1893.5, 450.2), (1893.5, 452.2), (1883.2, 452.2, 1.5), (1883.2, 434.5),
                       *P["duct_outer"][7:11], (1858.5, 380.8, 1), (1858.5, 404.5), (1856.5, 404.5)]
    P["diaphragm"] = [(1901, 387.5), (1907, 387.5), (1907, 335, 20), (1900.6, 277, 3), (1928, 277), (1928, 273.5), (1900, 273.5, 3), (1889, 177, 5), (1893.5, 173), (1893.5, 170),
                      (1874, 170), (1874, 173), (1883, 175, 4), (1901, 335, 20)]
    P["diaphragm_hp_land"] = [(1875, 166.5), (1875, 170), (1892.5, 170), (1892.5, 166.5)]
    P["diaphragm_lp_land"] = [(1905, 270.5), (1905, 273.5), (1927.5, 273.5), (1927.5, 270.5)]
    # ------------------------------------------------ LP shaft line
    P["lp_shaft"] = [(613, 37), (613, 51.7), (613.8, 52.5), (644, 52.5), (644, 51.5), (650.1, 51.5), (650.1, 54.5), (652.2, 57.95), (740, 57.95), (740, 58), (1843.5, 58), (1843.5, 56.5), (1846.5, 56.5), (1846.5, 58), (1960, 58),
                     (1960, 62, 2), (2101, 62, 6), (2101, 112.5), (2113, 112.5), (2113, 62, 6), (2278, 62), (2278, 55), (2302, 55), (2302, 54), (2322, 54), (2322, 33.5),
                     (2318, 33.5), (2314, 37), (621.6, 37), (621.6, 39), (619.4, 39), (619.4, 37)]
    P["lp_vent"] = [(622, 24), (622, 26), (2365, 26), (2365, 24)]
    P["jet_ring"] = [(2328, 50), (2328, 74), (2342, 74), (2342, 50)]
    P["vent_lock"] = [(619.5, 33.5), (619.5, 39), (621.5, 39), (621.5, 33.5)]
    P["lp_rear_nut"] = [(2302, 54), (2302, 68), (2314, 68), (2314, 54)]
    P["sump_shell"] = [(1906, 104), (1906, 110), (1912, 110), (1912, 107.5, 2), (2092, 107.5), (2092, 66), (2088, 66), (2088, 104, 3)]
    P["cone"] = [(2092, 66), (2092, 120, 10), (2030 + DX, 264, 60), (2030 + DX, 366), *teeth(2033.5 + DX, 0, 1, 366, 372), (2037 + DX, 366), (2037 + DX, 262, 53), (2101, 113.5), (2101, 69), (2097.5, 66)]
    # No. 4 bearing on the LP shaft
    P["b4_inner"] = [(1867, 58), (1867, 71), (1872.8, 71), (1872.8, 68), (1887.2, 68), (1887.2, 71), (1893, 71), (1893, 58)]
    P["b4_outer"] = [(1867, 82), (1867, 92), (1893, 92), (1893, 82)]
    P["b4_nut"] = [(1893, 84), (1893, 92), (1901.5, 92), (1901.5, 84)]
    P["b4_sleeve"] = [(1846.5, 58), (1846.5, 61), (1855, 61), *teeth(1859.4, 1865.2, 3, 60, 61.5, 1.6, 0.4), (1867, 60), (1867, 58)]
    P["b4_lock"] = [(1843.5, 56.5), (1843.5, 61), (1846.5, 61), (1846.5, 56.5)]
    P["b4_spacer"] = [(1893, 58), (1893, 62), (1960, 62), (1960, 58)]
    # ------------------------------------------------ LP discs
    P["disc1"] = [(1927, 224, 1), (1927, 243, 5), (1934.5, 254, 6), (1934.5, 262, 3), (1906, 262), (1906, 266), *teeth(1908.5, 1923.5, 4, 266, 270), (1934.5, 266, 3), (1934.5, 351, 8),
                  (1927, 364, 2), (1927, 384.5), (1949, 384.5), (1949, 366), *teeth(1955, 1961, 2, 366, 372), (1966, 366), (1966, 338), (1961, 338), (1961, 361, 3), (1941.5, 361, 4),
                  (1941.5, 254, 6), (1949, 243, 5), (1949, 224, 1)]
    P["disc2"] = [(1987.5, 224, 1), (1987.5, 243, 5), (1995, 254, 6), (1995, 361, 4), (1971, 361, 3), (1971, 338), (1966, 338), (1966, 366), *teeth(1969.5, 1975.5, 2, 366, 372),
                  (1995, 366, 4), (1995, 370, 4), (1986.5, 379, 2), (1986.5, 398.5), (2010.5, 398.5), (2010.5, 379, 2), (2002, 370, 4), (2002, 366, 4), *teeth(2020, 2026, 2, 366, 372),
                  (2030, 366), (2030, 333), (2023, 333), (2023, 361, 3), (2002, 361, 4), (2002, 254, 6), (2009.5, 243, 5), (2009.5, 224, 1)]
    P["disc3"] = [(2057, 238, 1), (2057, 256, 5), (2064.5, 268, 6), (2064.5, 361, 4), (2044, 361, 3), (2044, 333), (2037, 333), (2037, 366), *teeth(2041, 2047, 2, 366, 372), (2064.5, 366, 4),
                  (2053, 374, 2), (2053, 396), (2082.6, 396), (2082.6, 374, 2), (2071.5, 364, 6), (2071.5, 338, 4), *teeth(2093, 2105, 3, 338, 344), (2107, 338), (2107, 311), (2102, 311),
                  (2102, 333, 3), (2071.5, 333, 4), (2071.5, 268, 6), (2079, 256, 5), (2079, 238, 1)]
    P["disc4"] = [(2149, 192, 1), (2149, 213, 6), (2158, 226, 6), (2158, 318, 8), (2140.5, 332), (2140.5, 333), (2112, 333, 3), (2112, 311), (2107, 311), (2107, 338),
                  *teeth(2111, 2123, 3, 338, 344), (2140.5, 338, 2), (2140.5, 362), (2182.8, 362), (2182.8, 332, 3), (2166, 318, 8), (2166, 226, 6), (2175, 213, 6), (2175, 192, 1)]
    for k in (1, 2, 3, 4):
        P[f"disc{k}"] = [(q[0] + DX, *q[1:]) for q in P[f"disc{k}"]]
    # ------------------------------------------------ balance piston
    P["piston"] = [(2113, 76), (2113, 112.5), (2207, 112.5, 10), (2211, 285, 6), (2190, 286, 1), (2190, 296.5), *teeth(2192, 2223, 8, 296.5, 300, 1.8), (2225, 296.5), (2225, 286, 1), (2221, 284, 6),
                   (2230.5, 121.5, 8), *teeth(2232.3, 2248.3, 5, 121.5, 125, 1.8), (2250, 121.5), (2250, 114), *teeth(2258.5, 2267.5, 3, 114, 117, 1.8), *teeth(2275.5, 2279.5, 2, 114, 117, 1.8), (2297, 114),
                   (2297, 105), (2121, 105, 3), (2121, 76)]
    P["piston_outer_land"] = [(2189.5, 300.4), (2189.5, 304), (2226.5, 304), (2226.5, 300.4)]
    P["piston_housing"] = [(2189, 304), (2189, 309), (2196, 309, 1), (2196, 344), (2204, 344), (2204, 309), (2248, 309), (2248, 133), (2250, 133), (2250, 128.5), (2231, 128.5), (2231, 133),
                           (2238, 134, 3), (2238, 304, 5)]
    P["piston_inner_land"] = [(2231.5, 125.4), (2231.5, 128.5), (2249.5, 128.5), (2249.5, 125.4)]
    # ------------------------------------------------ rear frame hub, No. 5 bearing, rear sump
    gh, go = line(2189.5, 371.7, 2396, 360.0), line(2185, 588.4, 2396, 600.0)
    P["trf_ring"] = [(2185, 588.4), (2185, 591.6), (2181.8, 591.6), (2181.8, 595.4), (2185, 595.4), (2185, 609), (2181, 609), (2181, 615), (2185, 615), (2185, 652), (2195, 652), (2195, 595, 5), (2244, go(2244) + 5.5, 3),
                     (2244, 620), (2250, 620), (2250, go(2250) + 5.5, 3), (2326, go(2326) + 5.5, 3), (2326, 620), (2332, 620), (2332, go(2332) + 5.5, 3), (2384, go(2384) + 5.5, 4), (2384, 660),
                     (2396, 660), (2396, 600)]
    P["trf_hub"] = [(2189.5, 371.7), (2396, 360), (2396, 334), (2388, 334), (2388, 355.6, 3), (2374, 356.4, 4), (2374, 287), (2366, 287), (2366, 309, 3), (2204, 309), (2204, 366.5, 3), (2189.5, 368.2)]
    P["trf_chamber"] = [(2218, 314.5, 4), (2218, 365.6, 4), (2362, 357.4, 4), (2362, 314.5, 4)]
    P["b5_support"] = [(2374, 309), (2382, 309), (2382, 282, 6), (2311, 173, 4), (2311, 84), (2303, 84), (2303, 88), (2276.8, 88), (2276.8, 90.5), (2273.6, 90.5), (2273.6, 88), (2271, 88), (2271, 97),
                       (2303, 97, 4), (2303, 176, 4), (2374, 286, 3)]
    P["b5_inner"] = [(2278, 55), (2278, 68.5), (2282.8, 68.5), (2282.8, 66), (2297.2, 66), (2297.2, 68.5), (2302, 68.5), (2302, 55)]
    P["b5_outer"] = [(2277, 80), (2277, 88), (2303, 88), (2303, 80)]
    P["b5_ring"] = [(2273.8, 84), (2273.8, 90.3), (2276.6, 90.3), (2276.6, 84)]
    P["sump_front"] = [(2303, 150), (2303, 171), (2296, 171), (2296, 153.5, 1), (2257.5, 153.5), (2257.5, 124, 2), (2256, 124), (2256, 117.5), (2269, 117.5), (2269, 120.5), (2272, 120.5), (2272, 117.5),
                       (2281, 117.5), (2281, 124), (2262.5, 124, 2), (2262.5, 150, 3)]
    P["sump_rear"] = [(2311, 150), (2311, 171), (2318, 171), (2318, 154, 1), (2346, 154, 8), (2346, 51.3, 1), (2358, 51.3), (2358, 26.5), (2340, 26.5), (2340, 40), (2342, 40), (2342, 150, 5)]
    P["vent_cap"] = [(2358, 30), (2358, 51.3), (2363, 51.3), (2363, 38, 1), (2391, 38, 3), (2391, 0), (2387, 0), (2387, 34, 3), (2363, 34), (2363, 30)]
    P["heat_shield"] = [(2253.6, 131), (2253.6, 158.5, 2), (2286, 158.5), (2286, 157.3), (2254.8, 157.3, 1.5), (2254.8, 131)]
    # ------------------------------------------------ LP turbine case with its internal hooks
    legs = [(1888.5, 1892.0, 469.5, 473.0, 1897.3), (1912.5, 1917.5, 470.0, 473.4, 1922.3), (1952.0, 1955.5, 490.0, 493.5, 1960.3), (1976.5, 1980.5, 500.5, 504.0, 1985.3),
            (2013.0, 2016.5, 522.0, 525.5, 2021.3), (2039.5, 2043.5, 534.5, 538.0, 2050.0), (2086.0, 2089.5, 556.5, 560.0, 2094.3), (2121.5, 2125.5, 573.5, 577.0, 2138.0)]
    inner = []
    for a, b, r0, r1, xf in legs:
        inner += [(a, RC(a)), (a, r0), (xf, r0), (xf, r1), (b, r1), (b, RC(b), 2.5)]
    t0, t1 = 5.0, T_CONTAIN
    P["lpt_case"] = [(1830, 475), (1830, 512), (1840, 512), (1840, RC(1840) + t0, 2.5), (2110, RC(2110) + t0), (2126, RC(2126) + t1), (2173, RC(2173) + t1, 3), (2173, 652), (2185, 652), (2185, 615), (2180, 615),
                     (2180, RC(2180))] + inner[::-1]
    return {k: [tuple(float(v) for v in q) for q in p] for k, p in P.items()}


# ---------------------------------------------------------------- profiles of repeated parts (segments, blades, liners)
XT = {1: (1888.3, 1921.3), 2: (1951.3, 1982.2), 3: (2012.6, 2047.5), 4: (2085.6, 2133.0)}          # LP nozzle outer band ends
NZ = {1: dict(low=(1890.0, 1893.5, 450.0), fr=(1898.0, 1901.0, 476.1), lip=(1893.0, 473.1), ar=(1908.5, 1912.3, 504.0)),
      2: dict(low=(1953.5, 1957.0, 483.9), fr=(1961.0, 1964.0, 496.6), lip=(1956.1, 493.6), ar=(1973.0, 1976.3, 529.0)),
      3: dict(low=(2014.5, 2018.0, 515.9), fr=(2022.0, 2025.0, 528.6), lip=(2017.1, 525.6), ar=(2036.0, 2039.3, 554.0)),
      4: dict(low=(2087.5, 2091.0, 550.9), fr=(2095.0, 2098.0, 563.1), lip=(2090.1, 560.1), ar=(2118.0, 2121.3, 587.0))}
WEB = {2: (1964.0, 1967.0, 1952.0, 1978.0, 375.5), 3: (2029.0, 2032.0, 2016.0, 2049.5, 375.5), 4: (2105.0, 2108.5, 2088.0, 2128.0, 347.5)}   # web x, seal carrier x, land radius
WING = {1: ((1918.5, 388.0, 390.0), (1954.5, 397.0, 399.0)), 2: ((1978.5, 402.0, 404.0), (2016.0, 406.0, 408.0)),
        3: ((2044.5, 402.5, 404.5), (2089.0, 398.5, 400.5)), 4: ((2130.0, 384.0, 386.0), (2191.5, 363.0, 365.0))}            # platform seal wings
SHX = {1: (1926.0, 1947.2, 1936.5), 2: (1985.6, 2008.2, 1996.9), 3: (2052.7, 2080.3, 2066.5), 4: (2141.0, 2179.3, 2152.5)}   # tip shroud ends and step
FINS = {1: ((1929.5, 468.0), (1943.5, 478.5)), 2: ((1989.5, 499.5), (2005.0, 511.0)), 3: ((2056.5, 532.5), (2076.0, 545.7)),
        4: ((2145.5, 571.5), (2159.5, 581.0), (2173.5, 590.0))}
LAND = {1: [((1918.0, 473.5), (1938.0, 473.5), (1938.0, 484.0), (1957.2, 484.0), (1957.2, 486.0), (1936.0, 486.0), (1936.0, 475.5), (1918.0, 475.5)),
            (1923.0, 1937.9, 468.5, 473.5), (1938.1, 1950.7, 479.0, 484.0)],
        2: [((1981.2, 504.1), (1997.5, 504.1), (1997.5, 516.0), (2018.0, 516.0), (2018.0, 518.0), (1995.5, 518.0), (1995.5, 506.1), (1981.2, 506.1)),
            (1986.0, 1997.4, 500.0, 504.1), (1997.6, 2012.0, 511.5, 516.0)],
        3: [((2044.0, 538.1), (2066.0, 538.1), (2066.0, 551.0), (2091.0, 551.0), (2091.0, 553.0), (2064.0, 553.0), (2064.0, 540.1), (2044.0, 540.1)),
            (2051.0, 2065.9, 533.0, 538.1), (2066.1, 2084.0, 546.2, 551.0)],
        4: [((2126.0, 577.1), (2153.0, 577.1), (2153.0, 586.5), (2167.5, 586.5), (2167.5, 595.5), (2184.6, 595.5), (2184.6, 597.5), (2165.5, 597.5), (2165.5, 588.5), (2151.0, 588.5),
             (2151.0, 579.1), (2126.0, 579.1)),
            (2139.0, 2152.9, 572.0, 577.1), (2153.1, 2167.4, 581.5, 586.5), (2167.6, 2181.0, 590.5, 595.5)]}


PIN = {1: (488.0, 1917.5), 2: (516.0, 1980.5), 3: (545.0, 2043.5), 4: (583.0, 2125.5)}      # stop pins: radius, rear face of the case rail


def nozzle_outer(k):
    T, (x0, x1), z, t = TIP[f"lpt-n{k}"], XT[k], NZ[k], FLOOR
    (l0, l1, lt), (f0, f1, ft), (lx, lr), (a0, a1, at) = z["low"], z["fr"], z["lip"], z["ar"]
    top = lambda x: T(x) + t
    return [(x0, T(x0)), (x1, T(x1)), (x1, top(x1)), (a1, top(a1), 1.5), (a1, at), (a0, at), (a0, top(a0), 1.5), (f1, top(f1), 1.5), (f1, ft), (lx, ft), (lx, lr), (f0, lr, 0.6),
            (f0, top(f0), 1), (l1, top(l1), 0.8), (l1, lt), (l0, lt), (l0, top(l0), 0.5), (x0, top(x0))]


def nozzle_inner(k):
    H, (x0, x1) = HUB[f"lpt-n{k}"], BAND[f"lpt-n{k}"]
    if k == 1:
        t = 3.0
        return [(x0, H(x0)), (x1, H(x1)), (x1, H(x1) - t), (1901, H(1901) - t, 2), (1901, 369.5), (1896, 369.5), (1896, H(1896) - t, 2), (x0, H(x0) - t)]
    t, (w0, w1, c0, c1, r) = FLOOR, WEB[k]
    return [(x0, H(x0)), (x1, H(x1)), (x1, H(x1) - t), (w1, H(w1) - t, 1.5), (w1, r + 3, 1.5), (c1, r + 3), (c1, r), (c0, r), (c0, r + 3), (w0, r + 3, 1.5), (w0, H(w0) - t, 1.5), (x0, H(x0) - t)]


def platform(k):
    """LP blade platform with its front and rear skirts and seal wings."""
    H, (x0, x1), t, (rim, xf, xa) = HUB[f"lpt-r{k}"], BAND[f"lpt-r{k}"], FLOOR, LP_RIM[k]
    (wf, f0, f1), (wa, a0, a1) = WING[k]
    g = rim + 0.3
    return [(x0, H(x0)), (x1, H(x1)), (x1, H(x1) - t), (xa, H(xa) - t - 0.2), (xa, a1), (wa, a1), (wa, a0), (xa, a0), (xa, g), (xa - 2, g), (xa - 2, H(xa - 2) - t, 1.5),
            (xf + 2, H(xf + 2) - t, 1.5), (xf + 2, g), (xf, g), (xf, f0), (wf, f0), (wf, f1), (xf, f1), (xf, H(xf) - t - 0.2), (x0, H(x0) - t)]


def tip_shroud(k):
    """Front and rear halves of the LP blade tip shroud. They are stepped round the engine so neighbours interlock."""
    T, (x0, x1, xm), t = TIP[f"lpt-r{k}"], SHX[k], 2.0 if k < 4 else 2.2
    out = []
    for a, b in ((x0, xm), (xm, x1)):
        fins = [q for q in FINS[k] if a < q[0] < b]
        top = [(a, T(a) + t)]
        for x, tip in fins:
            top += [(x - 1.1, T(x - 1.1) + t), (x - 0.25, tip), (x + 0.25, tip), (x + 1.1, T(x + 1.1) + t)]
        out.append([(a, T(a)), (b, T(b)), (b, T(b) + t)] + top[::-1])
    return out


def hp_platform():
    H, (x0, x1) = HUB["hpt-r1"], BAND["hpt-r1"]
    t, g = 3.5, HP_ROOT["rim"] + 0.3
    return [(x0, H(x0)), (x1, H(x1)), (x1, H(x1) - t), (1848, H(1848) - t - 0.2), (1848, 320), (1856.5, 320), (1856.5, 317.5), (1848, 317.5), (1848, g), (1845.5, g), (1845.5, H(1845.5) - t, 1.5),
            (1814.5, H(1814.5) - t, 1.5), (1814.5, g), (1812, g), (1812, 320), (1803.5, 320), (1803.5, 322.5), (1812, 322.5), (1812, H(1812) - t - 0.2), (x0, H(x0) - t)]


def hp_nozzle_bands():
    T, H = TIP["hpt-n1"], HUB["hpt-n1"]
    outer = [(1760, T(1760)), (1806.5, T(1806.5)), (1806.5, T(1806.5) + 3.6), (1801.8, T(1801.8) + 3.6, 1.5), (1801.8, 392), (1796, 392), (1796, T(1796) + 3.6, 2), (1760, T(1760) + 3.2)]
    inner = [(1760, H(1760)), (1807, H(1807)), (1807, H(1807) - 3.5), (1781, H(1781) - 3.5, 2), (1781, 300.5), (1774, 300.5), (1774, H(1774) - 3.5, 2), (1760, H(1760) - 3.2)]
    return outer, inner


LOUVRE_X = (1584.0, 1618.0, 1652.0, 1686.0, 1720.0)
LOUVRE_R = dict(outer=(373.5, 375.0, 375.0, 373.0, 370.0), inner=(272.5, 275.0, 283.0, 296.0, 313.0))


def liner(side):
    """Combustor liner of six overlapping panels. Each joint leaves a slot that lays a cooling film on the next panel."""
    g = 1 if side == "outer" else -1                  # direction of the cold side
    s, t, lip, L_ = 1.3, 1.5, 1.0, 7.0
    front, (xe, re), end = {"outer": (371.5, (1751.0, 366.5), 369.1), "inner": (272.5, (1751.0, 333.5), 334.8)}[side]
    xs, rs = [1552.0, *LOUVRE_X, xe], [front, *LOUVRE_R[side], re]
    n = len(xs) - 1
    walls = []                                        # hot face of each panel as a straight line, and its slant factor
    for i in range(n):
        a, b = rs[i] + (g * s if i else 0), rs[i + 1] - (g * s if i < n - 1 else 0)
        walls.append((line(xs[i], a, xs[i + 1], b), math.hypot(1, (b - a) / (xs[i + 1] - xs[i]))))
    hot, cold = [(1530.0, front), (xs[0], front)], [(1530.0, front + g * t), (xs[0], front + g * t)]
    for i in range(1, n):
        (p, kp), (q, kq), x = walls[i - 1], walls[i], xs[i]
        hot += [(x + L_, p(x + L_)), (x + L_, p(x + L_) + g * lip * kp), (x - 1, p(x - 1) + g * lip * kp), (x - 1, q(x - 1))]
        cold += [(x - 4, p(x - 4) + g * t * kp), (x - 4, q(x - 4) + g * t * kq)]
    k = walls[-1][1]
    hot += [(xe, re), (1754.0, end), (1771.0, end)]
    cold += [(xe - 0.5, walls[-1][0](xe - 0.5) + g * t * k), (1753.5, end + g * t), (1771.0, end + g * t)]
    return hot + cold[::-1]


DOME = [(1530, 371.5), (1550, 371.5), (1550, 272.5), (1530, 272.5), (1530, 274.2), (1547, 274.2, 1), (1547, 369.8, 1), (1530, 369.8)]
COWL = dict(outer=[(1546, 369.8), (1529, 369.8, 6), (1519, 362.5, 6), (1511, 349.5), (1513, 348.6), (1520.5, 361.0, 5), (1529.8, 368.2, 5), (1546, 368.2)],
            inner=[(1546, 274.2), (1529, 274.2, 6), (1519, 281.5, 6), (1511, 294.5), (1513, 295.4), (1520.5, 283.0, 5), (1529.8, 275.8, 5), (1546, 275.8)])


def patterned():
    """Outlines of the repeated parts, for checking the layout."""
    P = {}
    P["ngv_out"], P["ngv_in"] = hp_nozzle_bands()
    P["hpb_plat"] = hp_platform()
    P["hpb_root"] = [(1812, 287), (1812, 313.5), (1848, 313.5), (1848, 307.3), (1848, 287)]
    for k in (1, 2, 3, 4):
        P[f"n{k}_out"], P[f"n{k}_in"] = nozzle_outer(k), nozzle_inner(k)
        P[f"r{k}_plat"] = platform(k)
        P[f"r{k}_sh_a"], P[f"r{k}_sh_b"] = tip_shroud(k)
        P[f"r{k}_land"] = LAND[k][0]
        for i, (a, b, c, d) in enumerate(LAND[k][1:]):
            P[f"r{k}_hc{i}"] = [(a, c), (a, d), (b, d), (b, c)]
        if k > 1:
            _, _, a, b, r = WEB[k]
            P[f"n{k}_hc"] = [(a, r - 3), (a, r), (b, r), (b, r - 3)]
    P["liner_o"], P["liner_i"], P["dome"], P["cowl_o"], P["cowl_i"] = liner("outer"), liner("inner"), DOME, COWL["outer"], COWL["inner"]
    return P


# ================================================================ airfoils
TAPER = dict(hp=(1.10, 1.00, 0.90), lp=(1.00, 1.00, 0.92))      # chord at hub, middle, tip. LP hubs are not flared: it keeps the gaps open


def _angles(row, r, taper):
    hub, tip = (row.hub_in + row.hub_out) / 2, (row.tip_in + row.tip_out) / 2
    f = float(np.clip((r - hub) / (tip - hub), -0.15, 1.15)) * 2
    b = []
    for q in (row.beta_in, row.beta_out):
        b.append(float(np.interp(f, [0, 1, 2], q)) if 0 <= f <= 2 else float(q[0] + (q[1] - q[0]) * f if f < 0 else q[2] + (q[2] - q[1]) * (f - 2)))
    return row.axial * float(np.interp(f, [0, 1, 2], taper)), b[0], b[1], row.tc * (1.18 - 0.16 * f)


def _outline(row, r, taper, n=12):
    """Section outline from the shared airfoil module with fewer points, in the position the shared module gives it."""
    a = _angles(row, r, taper)
    p, q = section(*a, True, n=n)[0], section(*a, True)[0]
    return p + (q[0] - p[0])


def _camber(row, r, taper, s):
    """Centre line points, unit normals and half thickness at chord fractions s, in the same position."""
    ax, bi, bo, tc = _angles(row, r, taper)
    def at_(s):
        a, b, k = math.tan(math.radians(bi)), math.tan(math.radians(bo)), 1.35
        s = np.asarray(s, float)
        y = (a * s + (b - a) * s ** (k + 1) / (k + 1)) * ax
        m = a + (b - a) * s**k
        ch = math.hypot(ax, (a + (b - a) / (k + 1)) * ax)
        te = max(0.35, 0.022 * ch)
        half = tc * ch * 5 * (0.2969 * np.sqrt(s) - 0.1260 * s - 0.3516 * s**2 + 0.2843 * s**3 - 0.1015 * s**4) + te / 2 * s
        nrm = np.stack([-m / np.hypot(1, m), 1 / np.hypot(1, m)], 1)
        return np.stack([s * ax, y], 1), nrm, half
    c1, n1, h1 = at_([1.0])
    shift = section(ax, bi, bo, tc, True)[0][0] - (c1[0] + n1[0] * h1[0])
    c, nn, h = at_(s)
    return c + shift, nn, h


@cached
def _foil(name, xc, r0, r1, taper, stations, n, keep):
    """One airfoil, straight-ruled between smooth sections, trimmed to the outline keep = ((x, r), ...)."""
    row, w = L.row[name], []
    for r in np.linspace(r0, r1, stations):
        p = [Vector(x + xc, y, r) for x, y in _outline(row, r, taper, n)]
        w.append(Wire([Edge.make_spline(p[:n]), Edge.make_spline(p[n - 1:]), Edge.make_line(p[-1], p[0])]))
    s = Solid.make_loft(w, ruled=True)
    return common(s, rv(keep)) if keep else s


def foil(name, bite_hub, bite_tip, taper, dx=0.0, stations=4, n=12):
    """Airfoil of a row trimmed to run bite_hub mm into the inner wall and bite_tip mm into the outer (negative: a gap)."""
    row = L.row[name]
    xc, H, T = row.x_le + row.axial / 2 + dx, HUB[name], TIP[name]
    a, b = xc - row.axial, xc + row.axial
    keep = tuple((round(x, 3), round(r, 3)) for x, r in ((a, H(a) - bite_hub), (b, H(b) - bite_hub), (b, T(b) + bite_tip), (a, T(a) + bite_tip)))
    lo = min(row.hub_in, row.hub_out) - bite_hub - 6
    hi = max(row.tip_in, row.tip_out) + bite_tip + 6
    return _foil(name, round(xc, 3), round(lo, 2), round(hi, 2), taper, stations, n, keep)


def passage(name, taper, spans, wall, rs, xc, feed=None, m=4):
    """Cooling passages as cutting tools: one per (s0, s1) chord span, following the airfoil at radii rs with a wall left all round.
    feed = [(x0, x1, half width, r0, r1), ...] continues each passage straight down through the blade root."""
    row, out = L.row[name], []
    for i, (a, b) in enumerate(spans):
        loops, s = [], np.linspace(a, b, m)
        if feed:
            x0, x1, h, ra, rb = feed[i]
            for r in (ra, rb):
                xs = np.linspace(x0, x1, m)
                loops.append([(x, h, r) for x in xs] + [(x, -h, r) for x in xs[::-1]])
        for r in rs:
            c, nn, h = _camber(row, r, taper, s)
            h = np.maximum(h - wall, 0.4)[:, None]
            up, lo = c + nn * h, c - nn * h
            loops.append([(x + xc, y, r) for x, y in up] + [(x + xc, y, r) for x, y in lo[::-1]])
        out.append(Solid.make_loft([Wire.make_polygon([Vector(*q) for q in lp], close=True) for lp in loops], ruled=True))
    return out


def half_space(p, normal, size=900.0):
    """Block filling the side of a plane that normal points to."""
    return Solid.make_box(size, size, size).moved(Location((-size / 2, -size / 2, 0))).moved(frame(tuple(p), tuple(normal)))


def skewed(solid, th0, th1, skew, x, r, gap):
    """Trim a ring sector to angles th0..th1 with side faces slanted by skew degrees from axial, so cuts pass between vanes."""
    tools, c, s = [], math.cos(math.radians(skew)), math.sin(math.radians(skew))
    for th, sg in ((th0, -1), (th1, 1)):
        t = math.radians(th)
        er, et = Vector(0, -math.sin(t), math.cos(t)), Vector(0, math.cos(t), math.sin(t))
        n = (Vector(c, 0, 0) + et * s).cross(er) * sg
        tools.append(half_space(Vector(x, 0, 0) + er * r - n * (gap / 2), n))
    return cut(solid, *tools)


# ================================================================ HP turbine parts
@cached
def hp_blade(platform_pts, root_pts, n):
    """Cooled HP blade: airfoil, platform, shank and fir-tree root in one casting, three passages fed through the root."""
    name, row, tp = "hpt-r1", L.row["hpt-r1"], TAPER["hp"]
    xc, H = row.x_le + row.axial / 2, HUB[name]
    air = foil(name, 1.5, -0.5, tp)
    plat = sector(platform_pts, 360.0 / n, 0.25)
    root = Solid.extrude(polygon([(y, r) for y, r in root_pts] + [(-y, r) for y, r in root_pts[::-1]]), Vector(0, 0, 36.0))
    root = root.moved(Location(Plane(origin=(1812, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    xs = np.linspace(1812.0, 1848.0, 7)
    c, _, _ = _camber(row, 331.0, tp, np.clip((xs - (xc - 18.8)) / 37.6, 0.0, 1.0))
    yc = c[:, 1]
    lower = [(x, 5.5, 313.0) for x in xs] + [(x, -5.5, 313.0) for x in xs[::-1]]
    upper = [(x, min(y + 4.4, 12.3), 334.0) for x, y in zip(xs, yc)] + [(x, max(y - 4.4, -12.3), 334.0) for x, y in zip(xs[::-1], yc[::-1])]
    shank = Solid.make_loft([Wire.make_polygon([Vector(*q) for q in lp], close=True) for lp in (lower, upper)], ruled=True)
    shank = common(shank, rv([(1800, 300), (1860, 300), (1860, H(1860) - 1.5), (1800, H(1800) - 1.5)]))
    body = fuse(air, plat, shank, root)
    feed = [(1816.0, 1822.5, 1.5, 286.0, 314.0), (1826.5, 1833.5, 1.5, 286.0, 314.0), (1837.5, 1844.0, 1.5, 286.0, 314.0)]
    return cut(body, *passage(name, tp, [(0.07, 0.30), (0.36, 0.58), (0.64, 0.86)], 1.3, [336.0, 352.0, 366.5], xc, feed))


@cached
def hp_nozzle(outer, inner, half, skew):
    """Two hollow HP nozzle vanes in one casting with their bands, inner bolting flange and outer load rail."""
    name, row, tp = "hpt-n1", L.row["hpt-n1"], TAPER["hp"]
    xc = row.x_le + row.axial / 2
    bands = []
    for p, r in ((outer, 369.0), (inner, 335.0)):
        o = _outline(row, r, tp)
        q = o[:, 1] - o[:, 0] * math.tan(math.radians(skew))
        off = -math.degrees((q.min() + q.max()) / 2 / r)                     # centre the cut between vanes. +y is falling angle
        bands.append(skewed(sector(p, 4 * half + 30), off - half * 2, off + half * 2, skew, xc, r, 0.4))
    v = foil(name, 2.0, 2.0, tp)
    body = fuse(*bands, *[turn(v, a) for a in (-half, half)])
    core = passage(name, tp, [(0.05, 0.40), (0.47, 0.80)], 1.6, [337.5, 352.0, 376.0], xc)
    return cut(body, *[turn(t, a) for t in core for a in (-half, half)], *axial(9, 312, 1773, 1782, (-half, half)))


@cached
def slotted_disc(profile, n, half, floor, rbig, x0, x1, *drill):
    """Disc with n axial blade slots: the revolved disc intersected with one extruded outline that carries every slot.
    half = slot outline (y, r) from the rim down; drill = (count, radius, hole diameter, x from, x to) for bolt circles."""
    pts = []
    side = [(half[0][0], rbig)] + list(half[1:]) + [(half[-1][0], floor)]
    for i in range(n):
        t = 2 * math.pi * i / n
        c, s = math.cos(t), math.sin(t)
        for y, r in side + [(-y, r) for y, r in side[::-1]]:
            pts.append(Vector(x0, -r * s + y * c, r * c + y * s))
    comb = Solid.extrude(Face(Wire.make_polygon(pts, close=True)), Vector(x1 - x0, 0, 0))
    d = common(rv(profile), comb)
    return cut(d, *[rod(q[2], q[4] - q[3]).moved(p) for q in drill for p in lring(q[0], q[1], q[3])]) if drill else d


# ================================================================ LP turbine parts
def shift(shape, dx):
    return shape.moved(Location((dx, 0, 0)))


def prism_x(half, x0, x1):
    """Extrude a symmetrical half outline (y, r) along the shaft from x0 to x1."""
    s = Solid.extrude(polygon([(y, r) for y, r in half] + [(-y, r) for y, r in half[::-1]]), Vector(0, 0, x1 - x0))
    return s.moved(Location(Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))


@cached
def lp_blade(k, n, plat, root, rim, sh_front, sh_rear, step):
    """LP blade: airfoil, platform with skirts and wings, dovetail root and interlocking tip shroud with seal teeth, one casting."""
    name = f"lpt-r{k}"
    r, xf, xa = rim
    H = HUB[name]
    air = foil(name, 1.2, 1.0, TAPER["lp"], DX, stations=4 if k > 2 else 3, n=11)
    a = 360.0 / n
    neck = root[0][0]
    shank = Solid.extrude(Face(Wire.make_polygon([Vector(xf + 1, -neck, r - 0.5), Vector(xa - 1, -neck, r - 0.5), Vector(xa - 1, -neck, H(xa) - 1.2), Vector(xf + 1, -neck, H(xf) - 1.2)], close=True)),
                          Vector(0, 2 * neck, 0))
    body = fuse(sector(plat, a, 0.2), shank, prism_x(root, xf, xa), air)
    return join(body, turn(sector(sh_front, a, 0.2), -step * a), turn(sector(sh_rear, a, 0.2), step * a))


@cached
def lp_nozzle(k, m, count, outer, inner, hollow, probe):
    """Segment of m LP nozzle vanes with outer band and hooks, inner band and seal carrier. probe drills one gas temperature port."""
    name, tp = f"lpt-n{k}", TAPER["lp"]
    row = L.row[name]
    xc, pitch = row.x_le + row.axial / 2, 360.0 / count
    bands = []
    for p, wall in ((outer, TIP[name]), (inner, HUB[name])):
        r = wall(xc)
        o = _outline(row, r, tp, 12)
        i, j = int(np.argmin(o[:, 0])), 0
        sk = math.atan2(o[j, 1] - o[i, 1], o[j, 0] - o[i, 0])
        q = o[:, 1] - o[:, 0] * math.tan(sk)
        off = -math.degrees((q.min() + q.max()) / 2 / r)
        bands.append(skewed(sector(p, (m + 2) * pitch), off - m * pitch / 2, off + m * pitch / 2, math.degrees(sk), xc, r, 0.3))
    v = foil(name, 1.2, 1.2, tp, stations=4 if k > 2 else 3, n=11)
    at_ = [(i - (m - 1) / 2) * pitch for i in range(m)]
    body = fuse(*bands, *[turn(v, a) for a in at_])
    if hollow:
        row_r = [min(row.hub_in, row.hub_out) - 6, (row.hub_in + row.tip_out) / 2, max(row.tip_in, row.tip_out) + 7]
        core = passage(name, tp, [(0.08, 0.62)], 0.9, row_r, xc)
        body = cut(body, *[turn(t, a) for t in core for a in at_], *axial(9, 377.8, 1895, 1902, [(i - 1.5) * 6.0 for i in range(4)]))      # four bolts to the wall between the turbines
    r, x = PIN[k]
    body = cut(body, *axial(5.2, r, x - 12, x, (0,)))                                       # stop pin hole
    if probe:
        body = cut(body, turn(rod(probe[1], 60).moved(Location((probe[0], 0, TIP[name](probe[0]) - 20))), probe[2]))
    return body


def probe_angle(k, x):
    """Angle from a vane to the middle of the gas passage beside it at axial position x."""
    name = f"lpt-n{k}"
    row = L.row[name]
    xc, r = row.x_le + row.axial / 2, TIP[name](x) - 18
    c, _, _ = _camber(row, r, TAPER["lp"], np.clip([(x - xc) / _angles(row, r, TAPER["lp"])[0] + 0.5], 0, 1))
    return 180.0 / row.count - math.degrees(c[0, 1] / r)


def passages(k, x, m):
    """Middles of the gas passages inside a segment of m vanes at axial position x, as angles from the segment's centre."""
    pitch = 360.0 / L.row[f"lpt-n{k}"].count
    return [round((i - (m - 1) / 2) * pitch + probe_angle(k, x), 4) for i in range(m - 1)]


def split(count, m):
    """Break a vane count into segments of m, making up the remainder with segments of m - 1. Returns [(vanes, centre angle)]."""
    short = (-count) % m
    total = (count + short) // m
    every = total // short if short else 0
    sizes = [m - 1 if short and i % every == 0 and i // every < short else m for i in range(total)]
    out, a, p = [], 0.0, 360.0 / count
    for q in sizes:
        out.append((q, a + q * p / 2))
        a += q * p
    return out


# ================================================================ cases and combustor
NOZ_X, PIN_X, IGN_X, PRIM_X, DIL_X = 1498.0, 1538.0, 1568.0, 1602.0, 1671.0     # stations along the combustor
CUP_R = 322.0                                                                     # radius of the ring of 20 swirl cups
IGN = (135.0, 243.0)                                                              # gaps between fuel nozzles that hold no mounting pin
PINS = [9.0 + 36 * i for i in range(10)]
SCOPE = (63.0, 135.0, 225.0, 297.0)


def spokes(d, r0, r1, x, angles):
    """Radial cylinders in engine-local coordinates."""
    c = rod(d, r1 - r0)
    return [c.moved(q) for q in lring(0, r0, x, facing="radial", angles=list(angles))]


def even(n, start=0.0):
    return [start + 360.0 * i / n for i in range(n)]


def axial(d, r, x0, x1, angles):
    """Cylinders parallel to the shaft from x0 to x1."""
    c = rod(d, x1 - x0)
    return [c.moved(q) for q in lring(0, r, x0, angles=list(angles))]


def around(x, r, angles, spots):
    """Placements at local offsets (dx along the engine, dy round it) about points on the engine surface, +Z outward."""
    return [q * Location((a, b, 0)) for q in lring(0, r, x, facing="radial", angles=list(angles)) for a, b in spots]


SQ = [(a, b) for a in (-24.75, 24.75) for b in (-24.75, 24.75)]                    # fuel nozzle bolt square


@cached
def combustor_case(profile):
    b = rv(profile)
    b = fuse(b, *spokes(88, 411, 430, NOZ_X, even(20)), *spokes(36, 411, 427, PIN_X, PINS), *spokes(46, 411, 428, IGN_X, IGN), *spokes(32, 411, 426, DIL_X, SCOPE),
             *spokes(34, 411, 428, 1700, [180]), *spokes(26, 411, 426, 1725, [333]))
    tap = rod(8.04, 16).moved(Location((0, 0, -15)))
    return cut(b, *spokes(52, 395, 440, NOZ_X, even(20)), *[tap.moved(q) for q in around(NOZ_X, 430, even(20), SQ)], *spokes(22, 395, 440, PIN_X, PINS),
               *spokes(24, 395, 440, IGN_X, IGN), *spokes(20, 395, 440, DIL_X, SCOPE), *spokes(18, 395, 440, 1700, [180]), *spokes(12, 395, 440, 1725, [333]),
               *axial(9, 360, 1399, 1413, even(60, 3.0)), *axial(8.04, 331, 1402, 1413, even(48)), *axial(11, 437, 1777, 1791, even(72)))


@cached
def diffuser(outer, inner):
    """Prediffuser: two walls, ten struts between fuel nozzles, bolting web to the case and inner web for the inner case and seal."""
    gi, go = line(1401.5, 252.5, 1466, 274), line(1401.5, 271.5, 1466, 300.5)
    p = section(46.0, 0.0, 0.0, 0.17, n=11, te=1.2)[0]
    w = [Vector(x + 1438, y, 246) for x, y in p]
    st = Solid.extrude(Face(Wire([Edge.make_spline(w), Edge.make_line(w[-1], w[0])])), Vector(0, 0, 60))
    st = common(st, rv([(1405, gi(1405) - 1.2), (1466, gi(1466) - 1.2), (1466, go(1466) + 1.2), (1405, go(1405) + 1.2)]))
    b = fuse(rv(outer), rv(inner), *[turn(st, a) for a in PINS])
    return cut(b, *axial(9, 331, 1410, 1423, even(48)), *axial(6.6, 232.5, 1440, 1450, even(40)))


@cached
def liner_part(outline, side):
    lo, hi = (355, 392) if side == "outer" else (262, 306)
    h = spokes(6.6, lo, hi, PIN_X, even(40, 4.5)) + spokes(14 if side == "outer" else 13, lo, hi, PRIM_X, even(20)) + spokes(12 if side == "outer" else 11, lo, hi, PRIM_X, even(20, 9.0))
    h += spokes(17 if side == "outer" else 14, lo, hi, DIL_X, even(40))
    if side == "outer":
        h += spokes(20, lo, hi, PIN_X, PINS) + spokes(16, lo, hi, IGN_X, IGN)
    return cut(rv(outline), *h)


@cached
def dome_plate(outline):
    return cut(rv(outline), *axial(44, CUP_R, 1545, 1552, even(20)), *spokes(6.6, 360, 380, PIN_X, even(40, 4.5)), *spokes(6.6, 265, 282, PIN_X, even(40, 4.5)), *spokes(20, 360, 380, PIN_X, PINS))


@cached
def cowl(outline, side):
    lo, hi = (355, 380) if side == "outer" else (265, 285)
    return cut(rv(outline), *spokes(6.6, lo, hi, PIN_X, even(40, 4.5)), *(spokes(20, lo, hi, PIN_X, PINS) if side == "outer" else []))


@cached
def swirler():
    """Two counter-rotating rings of slanted inlet slots with a venturi between them. Local +Z is aft, origin on the dome rear face."""
    b = rev([(-24, 11.6), (-24, 13.2), (-20, 12.6), (-20, 28), (-5.5, 28), (-5.5, 31), (-3, 31), (-3, 18), (-11, 18), (-11, 16.4), (-5, 13.6), (2, 15.2), (2, 14), (-5, 12.4), (-13, 15.2),
             (-18, 15.5), (-18, 10.4), (-22, 10.4)], axis="z")
    slots = [box(4, 40, 8.5, 12.7, -17.5, -13.5).moved(Location((0, 0, 0), (0, 0, 36 * i))) for i in range(10)]
    slots += [box(4, 40, -15.2, -10.8, -10.5, -6.0).moved(Location((0, 0, 0), (0, 0, 30 * i))) for i in range(12)]
    return cut(b, *slots)


@cached
def heat_shield_cup():
    """Dome heat shield: an 18 degree tile with the flare cone that spreads the fuel and air spray. Engine-local, at angle zero."""
    tile = cut(sector([(1554, 276.5), (1554, 367.5), (1556, 367.5), (1556, 276.5)], 18.0, 1.0), rod(46, 12).moved(frame((1549, 0, CUP_R), (1, 0, 0))))
    flare = rev([(-2.95, 19.6), (-2.95, 21.7), (2.5, 21.7), (4, 24.5), (6, 24.5), (12, 33.5), (13, 32.6), (6.5, 22.4), (2.8, 19.6)], axis="z").moved(frame((1550, 0, CUP_R), (1, 0, 0)))
    return fuse(tile, flare)


@cached
def fuel_nozzle():
    """Fuel nozzle body: flange, head with two inlet bosses, stem and tip. Gas runs in the bore, water in the tube inside it.
    Engine-local at angle zero. Gas inlet faces outward at radius 500, water inlet at radius 490 and 31 mm further aft."""
    x, r = NOZ_X, CUP_R
    up = lambda d, a, b, dx=0.0: rod(d, b - a).moved(Location((x + dx, 0, a)))
    ax = lambda d, a, b: rod(d, b - a).moved(frame((a, 0, r), (1, 0, 0)))
    tip = rev([(1498, 0), (1498, 10), (1529, 10), (1538, 7.5), (1538, 0)]).moved(Location((0, 0, r)))
    body = fuse(up(86, 430, 440), up(42, 438, 474), up(33, 472, 484), up(27, 482, 500), box(x + 5, x + 31, -9, 9, 446, 462), up(22, 446, 478, 31), up(18, 476, 490, 31),
                up(20, r, 432), Solid.make_sphere(10.6).moved(Location((x, 0, r))), tip)
    jets = [rod(1.4, 14).moved(frame((1526, 5.3 * math.cos(t), r + 5.3 * math.sin(t)), (1, 0, 0))) for t in np.radians(range(0, 360, 36))]
    bolt = [rod(9, 14).moved(Location((x + a, b, 428))) for a, b in SQ]
    return cut(body, up(13, r - 2, 502), ax(12.4, 1498, 1530), *jets, *bolt, rod(6.4, 30).moved(frame((x + 1, 0, 454), (1, 0, 0))), rod(8.4, 9).moved(frame((x + 1, 0, 454), (1, 0, 0))), up(6.4, 451, 492, 31),
               rod(2.2, 14).moved(frame((1528, 0, r), (1, 0, 0))), rod(6.35, 5).moved(frame((1529, 0, r), (1, 0, 0))))


def water_tube():
    return sweep_tube([(NOZ_X + 14, 0, 454), (NOZ_X, 0, 454), (NOZ_X, 0, CUP_R), (1534, 0, CUP_R)], 6.35, 4.35, r=9.0)


@cached
def igniter_plug():
    x = IGN_X
    up = lambda d, a, b: rod(d, b - a).moved(Location((x, 0, a)))
    return fuse(up(14, 372.3, 441), _hex_at(22, 440, 452, x), up(17, 452, 478), up(20, 478, 490))


def _hex_at(af, a, b, x, y=0.0):
    r = af / math.sqrt(3)
    return extrude_poly([(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)], b - a).moved(Location((x, y, a)))


def plug(thread, af, seat, length, x, bore=0.0):
    """Hex head plug screwed into a boss from outside, head on radius seat."""
    b = fuse(_hex_at(af, seat, seat + 0.45 * af, x), rod(thread, length + 1).moved(Location((x, 0, seat - length))))
    return cut(b, rod(bore, 200).moved(Location((x, 0, seat - 100)))) if bore else b


def adapter(thread, af, seat, length, x, out, bore, top):
    """Screwed adapter with a male tube fitting that ends at radius top."""
    b = fuse(plug(thread, af, seat, length, x), rod(out, top - seat).moved(Location((x, 0, seat))))
    return cut(b, rod(bore, 200).moved(Location((x, 0, top - 199))))


# ================================================================ HP nozzle support and shroud support
@cached
def nozzle_support(profile):
    """Inner support. Holes in the cone let combustor air through to the blade cooling nozzles behind it."""
    a = math.atan2(302 - 271, 1781 - 1752.2)
    c = Vector(1770.5, 0, 283.5)
    q = rod(10, 30).moved(Location((0, 0, -15))).moved(frame(tuple(c), (-math.sin(a), 0, math.cos(a))))
    return cut(rv(profile), *axial(9, 257.5, 1748, 1759, even(48)), *axial(9, 312, 1779, 1790, even(36, 5.0)), *[turn(q, t) for t in even(48, 3.75)])


@cached
def inducer(profile):
    """Ring of 40 nozzles slanted 68 degrees round the engine, so blade cooling air reaches the disc already turning with it."""
    s = math.radians(68)
    q = rod(5.2, 40).moved(Location((0, 0, -20))).moved(frame((1782, 0, 231), (math.cos(s), math.sin(s), 0)))
    return cut(rv(profile), *axial(9, 312, 1786, 1794, even(36, 5.0)), *[turn(q, t) for t in even(40)])


@cached
def shroud_support(profile):
    return cut(rv(profile), *axial(11, 437, 1789, 1798, even(72)), *axial(3.0, 390, 1800, 1810, even(48)), *axial(6.04, 398.5, 1843.5, 1853, even(30)))


# ================================================================ LP turbine case and cooling manifolds
RO = lambda x: RC(x) + float(np.interp(x, [2110, 2126], [5.0, T_CONTAIN]))              # outside of the LP turbine case
ACC_X = (1895.0, 1931.0, 1999.0, 2066.0, 2147.0)                                        # case cooling rings
ACC_GAP, ACC_OD = 9.0, 12.7
HP_CLIPS = [3.0 + 36.0 * i for i in range(10)]                                           # brackets of the HP case cooling ring, midway between flange bolts
ACC_PAD = [15.0, 75.0, 135.0, 195.0, 255.0, 315.0]                                        # angles of the tube clips
PROBE_X = 1968.5
SCOPE_AT = 100.0                                                                        # angle for turbine borescope ports, beside the cooling header at 90
HP_SCOPE = ((1862.0, SCOPE_AT), (1862.0, 360.0 - SCOPE_AT))                                            # borescope ports into the transition duct: (x, angle)
LP_SCOPE = {3: 2030.5, 4: 2106.0}                                                        # and through these LP vane rows, at x


@cached
def lpt_case(profile, probes, scopes, pads, stops):
    """Conical case with internal nozzle hooks, bosses for eight gas temperature probes, borescope ports and tube clips."""
    b = rv(profile)
    core = rv([(1820, 0), (1820, RC(1820) + 1.5), (2190, RC(2190) + 1.5), (2190, 0)])
    stud_ = lambda d, x, h: cut(spokes(d, RC(x) - 12, RO(x) + h, x, [0])[0], core)
    boss = [turn(stud_(38, PROBE_X, 13), a) for a in probes] + [turn(stud_(30, x, 15), a) for x, a in scopes]
    boss += [turn(q, a) for q in (stud_(15, x + 15, 5.0) for x in ACC_X) for a in pads]
    b = fuse(b, *boss)
    hole = [q for a in probes for q in spokes(12, RC(PROBE_X) - 30, RO(PROBE_X) + 20, PROBE_X, [a])]
    hole += [rod(5.04, 12).moved(q * Location((0, 0, -11))) for q in around(PROBE_X, RO(PROBE_X) + 13, probes, [(0, 13), (0, -13)])]
    hole += [q for x, a in scopes for q in spokes(16.04, RC(x) - 30, RO(x) + 25, x, [a])]
    hole += [q for x in ACC_X for q in spokes(6.04, RO(x + 15) - 3.0, RO(x + 15) + 9.0, x + 15, pads)]
    hole += [q for (r, x), angles in stops for q in axial(5.04, r, x - 6, x + 1, angles)]
    return cut(b, *hole, *axial(11, 498, 1829, 1841, even(60)), *axial(11, 638, 2172, 2186, even(72)))


def hoop_bar(d, r, x, a0, a1):
    """Round bar lying round the engine from angle a0 to a1. A tube is one of these less a thinner one."""
    sec = Face(Wire.make_circle(d / 2, Plane((x, 0, r), x_dir=(1, 0, 0), z_dir=(0, -1, 0))))
    return turn(Solid.revolve(sec, a1 - a0, Axis.X), a0)


@cached
def lp_manifold():
    """Half of the LP case cooling manifold: five spray tubes and the header that feeds them. Header at angle zero."""
    c = [(x, RO(x) + ACC_GAP + ACC_OD / 2) for x in ACC_X]
    h = 30.0                                                                          # header stands this far outside the tubes
    a, b = (ACC_X[0] - 6, c[0][1] + h - 6 * 0.394), (ACC_X[-1] + 6, c[-1][1] + h + 6 * 0.394)
    d = Vector(b[0] - a[0], 0, b[1] - a[1])
    place = frame((a[0], 0, a[1]), tuple(d))
    header, bore = rod(34, d.length).moved(place), rod(31, d.length - 3).moved(place * Location((0, 0, -1.5)))
    stub = lambda dia: [rod(dia, h).moved(Location((x, 0, r))) for x, r in c]               # feed pipes, a little narrower than the tubes they join
    flange = rev([(0, 0), (0, 24), (3.5, 24), (11, 17), (11, 0)], axis="z").moved(place)          # V-band flange: held by a clamp, no bolts
    arcs = ((-88.0, -1.2), (-1.2, 1.2), (1.2, 88.0))                                  # a short piece at the feed keeps the drawn tube round there
    with SkipClean():
        body = fuse(header, flange, *[hoop_bar(ACC_OD, r, x, p, q) for x, r in c for p, q in arcs], *stub(10.0))
        return cut(body, bore, rod(31, 20).moved(place * Location((0, 0, -10))), *[hoop_bar(ACC_OD - 1.8, r, x, -87.7, 87.7) for x, r in c], *stub(8.2))


@cached
def hp_manifold():
    """HP case cooling ring: one tube round the flange roots, spraying cooler compressor air to hold the blade tip gap. The inlet pipe is
    a little narrower than the ring, so it seats on it all round. It ends in a V-band flange, held by a clamp and not by bolts."""
    q, at = frame((1804, 0, 0), (1, 0, 0)), lring(0, 0.0, 1804, facing="radial", angles=[333])[0]
    pipe = rev([(474, 0), (474, 10.5), (541, 10.5), (549.5, 17), (553, 17), (553, 0)], axis="z").moved(at)
    return cut(fuse(Solid.make_torus(474, 11).moved(q), pipe), Solid.make_torus(474, 9.8).moved(q), rod(18.6, 100).moved(at * Location((0, 0, 474))))


def tube_clip(od, gap, foot):
    """Sheet strap round a tube lying along local Y at height od/2 + gap, with a bolted foot at local x = foot."""
    z, t = gap + od / 2, 1.2
    band = tube(od + 2 * t, od, 13).moved(Location((0, 6.5, z), (90, 0, 0)))
    leg = box(od / 2 + 0.1, od / 2 + t + 0.3, -6.5, 6.5, 0, z)
    tab = cut(box(od / 2 + 0.1, foot + 7, -6.5, 6.5, 0, t), rod(6.6, 5).moved(Location((foot, 0, -2))))
    return fuse(band, leg, tab)


# ================================================================ turbine rear frame
STRUTS = even(12)
TUBE_X = 2269.5                                  # service tubes run through the struts at their thickest point
AIR = (60.0, 120.0, 240.0, 300.0)                # struts that carry balance piston air
SERVICE = {150.0: ("oil in", 12.7), 180.0: ("scavenge", 19.05), 210.0: ("seal air", 12.7), 30.0: ("rear sump vent", 19.05), 330.0: ("front sump vent", 19.05)}
LUGS = (0.0, 90.0, 270.0)
SHIELD_AT = (0.0, 60.0, 95.0, 120.0, 240.0, 265.0, 300.0, 330.0)      # heat shield screws, clear of the tube bosses
LUG_X, LUG_R = EN["rear_mount_x"], 640.0
# Speed pickups at the turbine end of the LP shaft. The head screws into the rear sump wall right beside the teeth, so the heat growth of
# the frame does not change its gap. The stem leads out through a strut, aft of the service tube there, and slides in a gland.
PICKUPS = [a + 1.12 for a in (30.0, 180.0, 210.0)]
TEETH, TOOTH_R, PICK_GAP = 60, 114.0, 1.2        # teeth cut in the rear end of the balance piston, their radius, running gap
PICK_X = (2290.0, 2314.5, 622.0)                 # stem line: x at the teeth, x at the outer radius, that radius
SUMP_BOLT = 1.12 + 7.5                           # first sump joint bolt, so the pickups pass midway between two


def pick(d, r0, r1):
    """Cylinder on the line of a speed pickup between two radii, at angle zero."""
    s = (PICK_X[1] - PICK_X[0]) / (PICK_X[2] - TOOTH_R)
    return rod(d, (r1 - r0) * math.hypot(1, s)).moved(frame((PICK_X[0] + s * (r0 - TOOTH_R), 0, r0), (s, 0, 1)))


def strut_section(wall=0.0, n=14):
    """Strut outline (x, y): cambered to take out part of the last stage's swirl, thickest on the service tube line."""
    ax, bi, tc, k = 140.0, math.radians(-26.0), 0.20, 1.0
    s = (1 - np.cos(np.linspace(0, np.pi, n))) / 2
    a = math.tan(bi)
    y, m = (a * s - a * s**2 / 2) * ax, a - a * s
    ch = math.hypot(ax, a / 2 * ax)
    half = tc * ch * 5 * (0.2969 * np.sqrt(s) - 0.1260 * s - 0.3516 * s**2 + 0.2843 * s**3 - 0.1015 * s**4) + 1.2 * s
    keep = half - wall > (-1.0 if not wall else 1.6)
    s, y, m, half = s[keep], y[keep], m[keep], half[keep] - wall
    nx, ny = -m / np.hypot(1, m), 1 / np.hypot(1, m)
    x = s * ax
    i = 0.3
    sx, sy = TUBE_X - i * ax, -(a * i - a * i**2 / 2) * ax
    up = np.stack([x + nx * half + sx, y + ny * half + sy], 1)
    lo = np.stack([x - nx * half + sx, y - ny * half + sy], 1)
    return up, lo


def strut_solid(r0, r1, wall=0.0):
    up, lo = strut_section(wall)
    if wall:
        loop = [Vector(x, y, r0) for x, y in up[::-1]] + [Vector(x, y, r0) for x, y in lo]
        return Solid.extrude(Face(Wire.make_polygon(loop, close=True)), Vector(0, 0, r1 - r0))
    p, q = [Vector(x, y, r0) for x, y in up[::-1]], [Vector(x, y, r0) for x, y in lo]
    return Solid.extrude(Face(Wire([Edge.make_spline(p), Edge.make_spline(q), Edge.make_line(q[-1], p[0])])), Vector(0, 0, r1 - r0))


@cached
def rear_frame(ring_pts, hub_pts, chamber_pts):
    """Turbine rear frame casting: outer ring with flanges, ribs, mount lugs and service bosses, twelve hollow struts, box-section hub."""
    gh, go = line(2189.5, 371.7, 2396, 360.0), line(2185, 588.4, 2396, 600.0)
    st = common(strut_solid(335, 615), rv([(2200, gh(2200) - 2.2), (2390, gh(2390) - 2.2), (2390, go(2390) + 2.5), (2200, go(2200) + 2.5)]))
    # mount lug: an eye on a tapered web, stiffened fore and aft
    eye = rod(60, 30).moved(frame((LUG_X - 15, 0, LUG_R), (1, 0, 0)))
    web = Solid.extrude(Face(Wire.make_polygon([Vector(LUG_X - 15, y, z) for y, z in ((-75, 592), (75, 592), (29, LUG_R + 8), (-29, LUG_R + 8))], close=True)), Vector(30, 0, 0))
    gus = [Solid.extrude(Face(Wire.make_polygon([Vector(x, y, z) for x, z in ((2248, 600), (2328, 600), (2328, 612), (2308, 634), (2272, 634), (2248, 612))], close=True)), Vector(0, 12, 0)) for y in (-48, 36)]
    lug = fuse(eye, web, *gus)
    small, big = spokes(62, 597, 622, TUBE_X, SERVICE), spokes(86, 597, 630, TUBE_X, AIR)
    sleeve = [q for a, (nm, d) in SERVICE.items() for q in spokes(d + 11, 310, 370, TUBE_X, [a])]
    hub = cut(rv(hub_pts), rv(chamber_pts))
    leads = [turn(q, a) for a in PICKUPS for q in (pick(24, 311, 374), pick(30, 597, 621))]             # speed pickup stems: sleeve through the hub, boss outside
    b = fuse(rv(ring_pts), hub, *[turn(st, a) for a in STRUTS], *[turn(lug, a) for a in LUGS], *small, *big, *sleeve, *leads)
    core = lambda a: turn(strut_solid(*((345, 602) if a in AIR else (376, 585) if a in SERVICE else (345, 585)), 3.5), a)
    tools = [core(a) for a in STRUTS]
    tools += [turn(rod(47, 40).moved(frame((LUG_X - 20, 0, LUG_R), (1, 0, 0))), a) for a in LUGS]
    tools += spokes(42, 599, 640, TUBE_X, AIR)
    tools += [q for a, (nm, d) in SERVICE.items() for q in spokes(d + 0.6, 300, 640, TUBE_X, [a])]
    tools += [rod(10.04, 18).moved(q * Location((0, 0, -17))) for q in around(TUBE_X, 630, AIR, [(32 * math.cos(t), 32 * math.sin(t)) for t in np.radians((45, 135, 225, 315))])]
    tools += [rod(6.04, 14).moved(q * Location((0, 0, -13))) for q in around(TUBE_X, 622, SERVICE, [(25 * math.cos(t), 25 * math.sin(t)) for t in np.radians((45, 135, 225, 315))])]
    tools += axial(11, 638, 2184, 2196, even(72)) + axial(11, 642, 2383, 2397, even(72)) + axial(8.04, 333, 2203, 2216, even(36)) + axial(11, 296.5, 2365, 2375, even(36))
    tools += axial(8.04, 344, 2387, 2397, even(24)) + spokes(12, 300, 325, 2232, even(36))
    tools += [turn(q, a) for a in PICKUPS for q in (pick(15, 300, 380), pick(15, 580, 606), pick(20.04, 604, 625))]
    return cut(b, *tools)


@cached
def piston_housing(profile):
    """Static side of the balance piston: cylinder and end plate with 24 ribs, fed through 36 holes from the rear frame hub."""
    rib = box(2246, 2264, -3, 3, 152, 306)
    rib = common(rib, rv([(2240, 148), (2250, 161), (2264, 175), (2264, 290), (2250, 308.5), (2240, 308.5)]))
    b = fuse(rv(profile), *[turn(rib, a) for a in even(24, 7.5)])
    return cut(b, *axial(9, 333, 2195, 2205, even(36)), *axial(17, 333, 2195, 2199.5, even(36)), *spokes(12, 298, 315, 2232, even(36)))


@cached
def b5_support(profile):
    """Cone that carries the No. 5 bearing from the hub. Six large holes let piston seal leakage out to the exhaust centre body."""
    a = math.atan2(282 - 173, 2382 - 2311)
    big = [turn(rod(44, 60).moved(Location((0, 0, -30))).moved(frame((2346.5, 0, 235), (-math.sin(a), 0, math.cos(a)))), t) for t in even(6, 30.0)]
    return cut(rv(profile), *big, *axial(11, 296.5, 2373, 2383, even(36)), *axial(9, 163, 2302, 2312, even(24, SUMP_BOLT)), *axial(16, 132, 2300, 2314, even(12)))


@cached
def sump_front(profile):
    """Front half of the rear sump with the labyrinth seal lands. Bosses take the scavenge, vent and seal air tubes."""
    b = fuse(rv(profile), *[q for a, (nm, d) in SERVICE.items() if a not in (210.0, 330.0) for q in spokes(d + 12, 151, 164, TUBE_X, [a])], *spokes(24, 151, 160, TUBE_X, [210]), *spokes(18, 122, 134, TUBE_X, [210]),
             *[turn(pick(22, 151, 172.5), a) for a in PICKUPS])
    tools = [q for a, (nm, d) in SERVICE.items() if a not in (210.0, 330.0) for q in spokes(d + (0.0 if a != 150.0 else 0.6), 140, 170, TUBE_X, [a])]
    tools += spokes(12.7, 126, 170, TUBE_X, [210]) + spokes(5, 118, 130, 2270.4, [210])
    tools += [rod(5.04, 8).moved(q * Location((0, 0, -4))) for q in around(2281, 153.5, SHIELD_AT, [(0, 0)])]
    tools += [turn(pick(12.04, 140, 178), a) for a in PICKUPS] + [rv([(2303, 100), (2303, 190), (2312, 190), (2312, 100)])]       # tapped for the pickups; joint face left flat
    return cut(b, *tools, *axial(9, 163, 2295, 2304, even(24, SUMP_BOLT)))


@cached
def heat_shield(profile):
    return cut(rv(profile), *[q for a, (nm, d) in SERVICE.items() if a != 330.0 for q in spokes(d + 16, 150, 166, TUBE_X, [a])], *spokes(5.5, 150, 166, 2281, SHIELD_AT), *[turn(pick(26, 150, 172), a) for a in PICKUPS])


# ================================================================ rotors, bearings and small parts
@cached
def lp_turbine_shaft(profile):
    """LP turbine shaft in one piece: coupling thread and external spline in front, flange and rear journal behind."""
    groove = Solid.extrude(polygon([(-1.6, 55.4), (1.6, 55.4), (2.45, 58.6), (-2.45, 58.6)]), Vector(0, 0, 78)).moved(Location(Plane(origin=(655, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    return cut(rv(profile), *[turn(groove, t) for t in even(46)], *axial(12.04, 90, 2100, 2114, even(20)), *axial(8, 100, 2100, 2114, even(20, 9.0)),
               *spokes(4, 30, 64, 1880, even(8)))


@cached
def vent_tube(profile):
    """Centre vent tube with three collars. The middle one also stops the bearing oil film running further forward."""
    b = fuse(rv(profile), rv([(622, 25), (622, 36.95), (632, 36.95), (632, 25)]), rv([(1838, 25), (1838, 36.95), (1848, 36.95), (1848, 25)]), rv([(2303, 25), (2303, 36.95), (2313.9, 36.95), (2313.9, 25)]))
    return cut(b, *axial(5, 33.6, 2302, 2315, even(12)))


@cached
def roller(d, l):
    c = 0.8
    return rev([(-l / 2, 0), (-l / 2, d / 2 - c), (-l / 2 + c, d / 2), (l / 2 - c, d / 2), (l / 2, d / 2 - c), (l / 2, 0)], axis="z")


@cached
def roller_cage(x0, x1, r0, r1, xc, pitch_r, n, d, l):
    return cut(rv([(x0, r0), (x0, r1), (x1, r1), (x1, r0)]), *axial(d + 0.5, pitch_r, xc - l / 2 - 0.3, xc + l / 2 + 0.3, even(n)))


@cached
def ring_nut(x0, x1, r0, r1, n, w, depth):
    """Round nut with spanner slots."""
    return cut(rv([(x0, r0), (x0, r1 - 1), (x0 + 1, r1), (x1 - 1, r1), (x1, r1 - 1), (x1, r0)]), *[turn(box(x0 - 1, x1 + 1, -w / 2, w / 2, r1 - depth, r1 + 5), t) for t in even(n)])


def lock_strip(k):
    """Strip under an LP blade root with tabs bent up on the blade and down on the disc at both ends."""
    rim, xf, xa = LP_RIM[k]
    r, t, dn = SLOT4[k] + 0.25, 1.4, 4.5 if k < 4 else 3.5
    w = 0.30 * 2 * math.pi * rim / LP_N[k]
    p = [(xf - 1.6, r - dn), (xf - 0.1, r - dn), (xf - 0.1, r), (xa + 0.1, r), (xa + 0.1, r - dn), (xa + 1.6, r - dn), (xa + 1.6, r + t + 5), (xa + 0.1, r + t + 5), (xa + 0.1, r + t),
         (xf - 0.1, r + t), (xf - 0.1, r + t + 5), (xf - 1.6, r + t + 5)]
    return Solid.extrude(Face(Wire.make_polygon([Vector(x, -w / 2, z) for x, z in p], close=True)), Vector(0, w, 0))


@cached
def gas_probe():
    """Exhaust gas thermocouple probe: two-bolt flange, sheath through the case and nozzle band, sampling holes, connector."""
    x, seat = PROBE_X, RO(PROBE_X) + 13
    up = lambda d, a, b: rod(d, b - a).moved(Location((x, 0, a)))
    tip = TIP["lpt-n2"](x) - 34
    fl = extrude_poly([(a, b) for a, b in ((-9, -9), (-5, -19), (5, -19), (9, -9), (9, 9), (5, 19), (-5, 19), (-9, 9))], 5).moved(Location((x, 0, seat)))
    b = fuse(up(7.5, tip, seat + 1), fl, up(14, seat + 4, seat + 30), _hex_at(17, seat + 30, seat + 40, x), up(12, seat + 40, seat + 52))
    return cut(b, *[rod(5.5, 8).moved(Location((x, y, seat - 1))) for y in (-13, 13)], *[rod(2.5, 12).moved(frame((x - 6, 0, tip + d), (1, 0, 0))) for d in (6, 16)])


@cached
def speed_pickup():
    """Speed pickup in one piece: sensing tip, threaded head, shoulder, long stem, hex and connector. Everything passes a 15 mm hole."""
    b = fuse(pick(10, TOOTH_R + PICK_GAP, 150), pick(11.35, 149, 174), pick(14.4, 173.5, 181), pick(11.0, 172, 645), pick(14.4, 640, 664), pick(16, 664, 676))
    return cut(b, pick(11.5, 667, 680))


@cached
def gland_nut():
    """Hex gland nut round a pickup stem, screwed into the frame boss."""
    s = (PICK_X[1] - PICK_X[0]) / (PICK_X[2] - TOOTH_R)
    hexa = extrude_poly([(24 / math.sqrt(3) * math.cos(math.radians(60 * i)), 24 / math.sqrt(3) * math.sin(math.radians(60 * i))) for i in range(6)], 9)
    return cut(fuse(hexa.moved(frame((PICK_X[0] + s * (621 - TOOTH_R), 0, 621), (s, 0, 1))), pick(19.0, 611, 622)), pick(11.3, 600, 640))


def hose_end(d, thread, r0, r1):
    """Straight male tube fitting on a radial tube, engine-local at angle zero and x = TUBE_X."""
    b = fuse(_hex_at(thread + 2, r0, r0 + 9, TUBE_X), rod(thread, r1 - r0).moved(Location((TUBE_X, 0, r0))))
    return cut(b, rod(d + 0.1, r1 - r0 - 4).moved(Location((TUBE_X, 0, r0 - 1))), rod(d - 2.4, 90).moved(Location((TUBE_X, 0, r0))))


@cached
def tube_flange(d):
    """Plate that holds a service tube on its boss, four M6 screws."""
    b = rod(61, 7).moved(Location((TUBE_X, 0, 622)))
    return cut(b, rod(d + 0.1, 20).moved(Location((TUBE_X, 0, 615))), *[rod(6.6, 20).moved(Location((TUBE_X + 25 * math.cos(t), 25 * math.sin(t), 615))) for t in np.radians((45, 135, 225, 315))])


@cached
def oil_ring(profile):
    """Oil jet ring: a gallery with three jets for the No. 5 rollers and three aimed into the open end of the shaft for No. 4."""
    b = cut(rv(profile), rv([(2331, 62), (2331, 71), (2339, 71), (2339, 62)]))
    aim = lambda x, r, dx, dr, a: turn(rod(1.6, 14).moved(frame((x, 0, r), (dx, 0, dr))), a)
    t = [aim(2333, 69, -28, 2.5, a) for a in (30, 150, 270)] + [aim(2333, 63, -9, -25, a) for a in (90, 210, 330)]
    return cut(b, *t, *spokes(12.7, 70, 80, 2335, [150]), *axial(5.5, 57.5, 2326, 2344, even(4, 45.0)))


# ================================================================ assembly
# How far each group slides aft when the model is pulled apart, mm. Cases go a little further than what they hold.
EX = dict(diffuser=60, seal=40, hp_shaft=430, inner=150, support=220, inducer=260, dome=300, liner=360, case=480, ngv=420, shroud=640, hp_seal=520, hp_disc=580, hp_rear=640, b4=690,
          hp_case=760, duct=790, wall=830, n1=870, r1=950, n2=1030, r2=1110, n3=1190, cone=1250, r3=1310, n4=1390, r4=1470, shaft=1250, lp_case=1600, piston=1660, lid=1740, frame=1900,
          b5=1980, sump=2040, cap=2100)
FIN = dict(hp="forged", lp="steel", tbc="ceramic")


def q3(p):
    return tuple(tuple(round(float(v), 3) for v in c) for c in p)


def ax_seats(n, r, x, aft, start=0.0, angles=None):
    """Bolt head seats on a flange face at x: aft=True when the head is on the rear side."""
    p = ring(n, r, x, start, "axis", angles)
    return p if aft else [flip(q) for q in p]


def build(only=None):
    s = HotSub("engine_hot", "EH")
    P = {k: q3(v) for k, v in profiles().items()}
    X = lambda k: (float(EX[k]), 0.0, 0.0)
    hp, lp = iter(range(1, 99)), iter(range(1, 99))
    HP = lambda: f"EH-HP-{next(hp):02d}"                       # parts that turn with the HP spool
    LP = lambda: f"EH-LP-{next(lp):02d}"                       # parts that turn with the LP spool
    mid = dict(tol=0.9, ang=1.6)                                # turned parts
    fine = dict(tol=0.15, ang=0.6)                              # airfoils
    small = dict(tol=0.25, ang=1.3)

    # ------------------------------------------------ diffuser and compressor discharge seal
    s.say("Starting the hot half of the engine with the case that holds the burner.")
    add(s, "Combustor diffuser", diffuser(P["diff_outer"], P["diff_inner"]), mat="IN718", explode=X("diffuser"), **mid,
        note="Slows the air leaving the compressor before it is dumped round the burner. Ten struts, set between fuel nozzles, carry the inner structure.")
    add(s, "Compressor discharge seal, static ring", cut(rv(P["cdp_carrier"]), *axial(6.6, 232.5, 1434, 1442, even(40))), mat="IN718", fits=(219.5,), explode=X("seal"), **mid)
    add(s, "Compressor discharge seal, honeycomb", rv(P["cdp_land"]), mat="HONEYCOMB", explode=X("seal"), **mid, note="Five rotating teeth run 0.5 mm inside it. What leaks through cools the bore of the turbine disc.")
    add(s, "Inner combustor case", cut(rv(P["inner_case"]), *axial(6.6, 232.5, 1448, 1457, even(40)), *axial(9, 257.5, 1741, 1751, even(48))), mat="IN718", explode=X("inner"), **mid,
        note="Pressure is on the outside: compressor delivery air at 30 bar against about 7 bar inside.")
    add(s, "Combustor outer case", combustor_case(P["case"]), mat="IN718", cover=True, fits=(343.5,), explode=X("case"), **mid,
        note="Main pressure vessel of the engine, 30.6 bar at 553 C. Inconel 718 keeps its strength at that temperature; the wall is 5.5 mm.")
    mj(s, 8, ax_seats(48, 331, 1421, True), 9, tag="J01", nut=False, embed=10, explode=X("diffuser"))
    mj(s, 6, ax_seats(40, 232.5, 1435, False), 21, tag="J02", mat="IN718", explode=X("seal"))
    mj(s, 8, ax_seats(48, 257.5, 1742, False), 15, tag="J03", explode=X("support"))

    # ------------------------------------------------ combustor
    s.say("Building the burner ring: 20 flame cups between two air-cooled walls.")
    add(s, "Combustor dome", dome_plate(tuple(DOME)), mat="HS188", fits=(369.8, 272.5), explode=X("dome"), **mid, note="Front wall of the burner. Each of the 20 holes takes one swirl cup.")
    add(s, "Outer cowl", cowl(tuple(COWL["outer"]), "outer"), mat="HX", explode=X("dome"), **mid)
    add(s, "Inner cowl", cowl(tuple(COWL["inner"]), "inner"), mat="HX", fits=(274.2,), explode=X("dome"), **mid, note="The two cowls split the air between the burner cups and the liner cooling passages.")
    add(s, "Swirl cup", swirler(), ring(20, CUP_R, 1550, facing="axis"), mat="HX", explode=X("dome"), tol=0.2, ang=1.2,
        note="Two rings of slanted slots spin the air in opposite directions. The shear between them mixes in the gas and holds the flame.")
    add(s, "Dome heat shield with flare", heat_shield_cup(), ring(20), mat="HS188", explode=X("dome"), tol=0.2, ang=0.7, note="Takes the flame radiation so the dome plate behind it stays cool. Brazed to its swirl cup.")
    add(s, "Combustor outer liner", liner_part(q3(liner("outer")), "outer"), mat="HS188", fits=(371.5,), explode=X("liner"), **mid,
        note="Six overlapping panels. Every step lays a film of cooler air along the wall. The large holes trim the gas temperature before the turbine.")
    add(s, "Combustor inner liner", liner_part(q3(liner("inner")), "inner"), mat="HS188", explode=X("liner"), **mid)
    mj(s, 6, ring(40, 373.0, PIN_X, 4.5), 4.87, tag="J04", explode=X("dome"))              # flat flange inside a round wall: only its rim touches
    mj(s, 6, [flip(q) for q in ring(40, 270.92, PIN_X, 4.5)], 4.88, tag="J05", explode=X("dome"))
    pin = fuse(_hex_at(30, 427, 438, PIN_X), rod(22, 18).moved(Location((PIN_X, 0, 409.5))), rod(14, 52).moved(Location((PIN_X, 0, 362))))
    add(s, "Combustor mounting pin", pin, ring(0, angles=PINS), mat="A286", explode=X("case"), tol=0.2, ang=1.2, note="Ten of these locate the burner. It can grow outward along the pins when it heats up.")
    bush = fuse(rod(19.9, 9.4), rod(26, 1.5).moved(Location((0, 0, 7.3))))
    bush = cut(bush, rod(14.2, 20).moved(Location((0, 0, -2)))).moved(Location((PIN_X, 0, 365.9)))
    add(s, "Mounting pin bushing", bush, ring(0, angles=PINS), mat="HS188", explode=X("dome"), tol=0.2, ang=1.2)

    s.say("Fitting 20 fuel nozzles that carry gas and, in a separate tube, water to cut the NOx.")
    add(s, "Fuel nozzle body", fuel_nozzle(), ring(20), mat="321H", explode=X("case"), tol=0.15, ang=0.9,
        note="Gas enters the larger inlet and leaves through ten 1.4 mm holes at the tip. Water enters the smaller inlet. Both inlets face outward for the pigtails from the ring manifolds.")
    add(s, "Fuel nozzle water tube", water_tube(), ring(20), mat="IN625", explode=X("case"), tol=0.2, ang=1.2, note="Brazed at the top, free to slide at the tip.")
    mj(s, 8, [q for a in even(20) for q in around_pkg(NOZ_X, 440, [a], SQ)], 10, tag="J06", nut=False, embed=14, explode=X("case"))
    add(s, "Igniter plug", igniter_plug(), ring(0, angles=IGN), mat="HX", kind="buy", explode=X("case"), tol=0.2, ang=1.2, note="High energy surface discharge plug. Only used for starting.")
    gland = cut(fuse(_hex_at(32, 428, 440, IGN_X), rod(24, 20).moved(Location((IGN_X, 0, 409)))), rod(14.1, 60).moved(Location((IGN_X, 0, 400))))
    add(s, "Igniter adapter", gland, ring(0, angles=IGN), mat="A286", explode=X("case"), tol=0.2, ang=1.2)
    fer = tube(18.8, 14.3, 2.0).moved(Location((IGN_X, 0, 373.62)))
    add(s, "Igniter ferrule", fer, ring(0, angles=IGN), mat="HX", explode=X("liner"), tol=0.2, ang=1.2, note="Closes the gap round the plug. It slides on the liner, so the plug and liner can move apart as they heat up.")
    up = lambda d, a, b: rod(d, b - a).moved(Location((IGN_X, 0, a)))
    cage = cut(up(23.6, 366, 377.1), up(20, 365, 375.9), up(16, 365, 380), rv([(1545, 340), (1545, 373.0), (1552, 373.0), (1580, 373.612), (1590, 373.83), (1590, 340)]))
    add(s, "Igniter ferrule cage", cage, ring(0, angles=IGN), mat="HX", explode=X("liner"), tol=0.2, ang=1.2, note="Welded to the liner. It traps the ferrule and leaves it free to slide.")
    add(s, "Borescope plug, combustor", plug(20, 24, 426, 16, DIL_X), ring(0, angles=SCOPE), mat="A286", explode=X("case"), tol=0.2, ang=1.2, note="Undo it to look through a dilution hole at the burner and the first turbine vanes.")
    add(s, "Combustor drain fitting", adapter(18, 24, 428, 18, 1700, 18, 9.0, 460), ring(0, angles=[180]), mat="A286", explode=X("case"), tol=0.2, ang=1.2, note="At the bottom, so wash water and any unburnt liquid can leave after a failed start.")
    add(s, "Compressor delivery pressure tap", adapter(12, 17, 426, 16, 1725, 12, 4.0, 452), ring(0, angles=[333]), mat="A286", explode=X("case"), tol=0.2, ang=1.2, note="Feeds the control system, which caps this pressure to protect the case.")

    # ------------------------------------------------ HP nozzle
    s.say("Placing the first turbine vanes, which are hollow and air cooled because the gas reaches them at about 1,370 degrees.")
    add(s, "HP nozzle inner support", nozzle_support(P["nozzle_support"]), mat="IN718", fits=(221.5,), explode=X("support"), **mid, note="Carries the vanes from the inner case. Combustor air passes through 48 holes on its way to cool the blades.")
    add(s, "HP inner seal honeycomb", rv(P["nozzle_support_land"]), mat="HONEYCOMB", explode=X("support"), **mid)
    add(s, "Blade cooling air inducer", inducer(P["inducer"]), mat="IN718", fits=(224.5, 249.5), explode=X("inducer"), **mid,
        note="Forty nozzles slanted 68 degrees. The air leaves them already turning with the disc, which makes it cooler relative to the blades.")
    add(s, "HP outer seal honeycomb", rv(P["inducer_land"]), mat="HONEYCOMB", explode=X("inducer"), **mid)
    o, i = hp_nozzle_bands()
    add(s, "HP nozzle segment, two vanes", hp_nozzle(q3(o), q3(i), 5.0, 50.0), ring(18, 0, 0, 0.0), mat="N5", exact=True, explode=X("ngv"), finish=FIN["tbc"], **fine,
        note="Turns the gas 73 degrees and speeds it to about the speed of sound. Hollow, with cooling air entering through the outer band; the small film cooling holes are not drawn. Pairs leave fewer leak paths than single vanes.")
    mj(s, 8, ax_seats(36, 312, 1792.5, True, 5.0), 18.5, tag="J07", explode=X("inducer"))

    # ------------------------------------------------ HP rotor
    s.say("Machining the high pressure turbine disc, which holds 79 blades at 14,200 rpm.")
    sh = cut(rv(P["hp_shaft"]), *axial(11, 196, 1399, 1413, even(36)), *axial(11, 156, 1767, 1778, even(32)))
    add(s, "HP shaft", sh, mat="R88", pn=HP(), explode=X("hp_shaft"), finish=FIN["hp"], **mid,
        note="Joins the compressor drum to the turbine disc and carries the front seal teeth. Its own spin at 553 C stresses it more than Inconel 718 can take with margin, so it is a powder metal alloy.")
    fs = cut(rv(P["hp_seal"]), *axial(11, 156, 1776, 1784, even(32)), *axial(11, 230.5, 1795, 1810, even(40)))
    add(s, "HP turbine front seal disc", fs, mat="R88", pn=HP(), explode=X("hp_seal"), finish=FIN["hp"], **mid,
        note="Two sets of seal teeth with a ring of 40 holes between them that takes in blade cooling air. Its rim holds the blades from moving forward.")
    d = slotted_disc(P["hp_disc"], 79, q3(firtree(0.06)), HP_ROOT["slot"], 330.0, 1750.0, 1870.0, (32, 156.0, 11.0, 1782.0, 1792.0), (30, 147.0, 11.0, 1857.0, 1867.0))
    add(s, "HP turbine disc", d, mat="R88", pn=HP(), explode=X("hp_disc"), finish=FIN["hp"], tol=0.9, ang=1.6,
        note="Powder metal Rene 88DT. The thick bore carries the load; the 79 fir-tree slots each hold about 15 tonnes of blade pull. No bolt holes in the web, because holes there would crack first.")
    b = hp_blade(q3(hp_platform()), q3(firtree()), 79)
    add(s, "HP turbine blade", b, ring(79), mat="N5", exact=True, pn=HP(), explode=X("hp_disc"), finish=FIN["tbc"], **fine,
        note="Single crystal casting, hollow, fed with air through three slots in the bottom of its root. Runs 0.5 mm inside the shroud. The film cooling holes are not drawn.")
    add(s, "HP blade rear retainer segment", sector(P["hp_retainer"], 60.0, 0.4), ring(6, start=30.0), mat="R88", pn=HP(), explode=(EX["hp_disc"] + 45.0, 0, 0), finish=FIN["hp"], **mid,
        note="Six plates trapped under hooks on the disc rim. In one piece the ring could not carry its own spin.")
    add(s, "Retainer lock ring", sector(P["hp_retainer_lock"], 358.5), mat="R88", pn=HP(), fits=(279.1,), explode=(EX["hp_disc"] + 45.0, 0, 0), finish=FIN["hp"], **mid, note="Split spring ring that stops the six plates dropping inward at rest.")
    rs = cut(rv(P["hp_rear"]), *axial(11, 147, 1865, 1875, even(30)))
    add(s, "HP rear shaft", rs, mat="IN718", pn=HP(), fits=(92.0,), explode=X("hp_rear"), finish=FIN["hp"], **mid, note="Carries the rear end of the HP rotor on the No. 4 bearing, which itself rides on the LP shaft.")
    mj(s, 10, ax_seats(32, 156, 1768, False), 23, tag="HP1", mat="IN718", explode=X("hp_seal"))
    mj(s, 10, ax_seats(30, 147, 1874, True), 16, tag="HP2", length=28, mat="IN718", explode=X("hp_rear"))
    add(s, "No. 4 bearing outer ring", rv(P["b4_outer"]), mat="M50", kind="buy", pn=HP(), explode=X("b4"), **small, note="Turns with the HP rotor. Plain bore, so the LP shaft and its rollers slide in from the rear.")
    add(s, "No. 4 outer ring nut", rv(P["b4_nut"]), mat="IN718", pn=HP(), explode=X("b4"), **small)

    # ------------------------------------------------ HP shrouds and case
    add(s, "HP shroud support", shroud_support(P["shroud_support"]), mat="IN718", explode=X("shroud"), **mid, note="Clamped between the two cases. Its two hooks hold the shroud segments, and its front face takes the vane load. The 20.5 mm ring also stops a broken HP blade.")
    add(s, "HP shroud segment", sector(P["shroud"], 12.0, 0.3), ring(30), mat="R80", explode=X("shroud"), finish=FIN["tbc"], **small, note="Thirty segments make the outer wall over the blade tips. The gap is 0.5 mm when hot.")
    add(s, "Shroud retaining ring", cut(rv(P["shroud_clip"]), *axial(6.6, 398.5, 1851, 1858, even(30))), mat="IN718", explode=(EX["shroud"] + 30.0, 0, 0), **mid)
    hc = cut(rv(P["hp_case"]), *axial(11, 437, 1796, 1808, even(72)), *axial(11, 498, 1820, 1831, even(60)), *axial(6.04, 498, 1820, 1829, HP_CLIPS))
    add(s, "HP turbine case", hc, mat="IN718", cover=True, explode=X("hp_case"), **mid, note="Its two thick flanges set the diameter of the shroud ring, so cooling them closes the blade tip gap.")
    add(s, "HP case cooling manifold", hp_manifold(), mat="321H", cover=True, explode=X("hp_case"), tol=1.0, ang=1.6, note="Sprays compressor air on the case flanges to hold the blade tip gap. The supply pipe is held on by a V-band clamp. The 1.6 mm spray holes are not drawn.")
    mj(s, 10, ax_seats(72, 437, 1778, False), 29, tag="J08", mat="IN718", explode=X("hp_case"))
    add(s, "HP cooling ring bracket", tube_clip(22.4, 5.8, 24.0), [flip(q) for q in ring(0, 474, 1821, facing="axis", angles=HP_CLIPS)], mat="321H", cover=True, explode=X("hp_case"), tol=0.2, ang=1.2,
        note="Ten straps on the case flange. The ring can slide in them as it heats up.")
    mj(s, 6, ax_seats(0, 498, 1819.8, False, angles=HP_CLIPS), 1.2, tag="J24", cover=True, nut=False, embed=7, explode=X("hp_case"))

    # ------------------------------------------------ transition duct and wall between the turbines
    di = cut(fuse(rv(P["duct_inner"]), rv(P["duct_inner_leg"])), *axial(6.6, 352, 1896, 1902, even(30, 6.0)))
    add(s, "Transition duct, inner wall", di, mat="HS188", explode=X("duct"), **mid, note="Leads the gas outward from the small HP turbine to the larger LP turbine.")
    do = cut(rv(P["duct_outer"]), *axial(6.6, 398.5, 1855, 1860, even(30)), *spokes(20, 380, 460, 1862, [a for _, a in HP_SCOPE]))
    add(s, "Transition duct, outer wall", do, mat="HS188", explode=X("duct"), **mid)
    mj(s, 6, ax_seats(30, 398.5, 1858.5, True), 6, tag="J09", nut=False, embed=8, explode=(EX["shroud"] + 40.0, 0, 0))
    dw = cut(rv(P["diaphragm"]), *axial(9, 377.8, 1900, 1908, even(60, 3.0)), *axial(6.6, 352, 1900, 1908, even(30, 6.0)))
    add(s, "Wall between HP and LP turbines", dw, mat="IN718", fits=(170.0, 273.5), explode=X("wall"), **mid, note="Hangs from the first LP vanes and holds apart about 7 bar on the HP side and 2.3 bar of cooling air on the LP side.")
    add(s, "HP rear seal honeycomb", rv(P["diaphragm_hp_land"]), mat="HONEYCOMB", explode=X("wall"), **mid)
    add(s, "LP front seal honeycomb", rv(P["diaphragm_lp_land"]), mat="HONEYCOMB", explode=X("wall"), **mid)
    mj(s, 8, ax_seats(60, 377.8, 1896, False, 3.0), 11, tag="J10", explode=X("n1"))
    mj(s, 6, ax_seats(30, 352, 1898, False, 6.0), 9, tag="J11", explode=X("wall"))

    # ------------------------------------------------ LP nozzles, shrouds and case
    s.say("Placing 384 low pressure turbine vanes in four rows, cast in groups of four to six.")
    probes, stops, scopes = [], [], list(HP_SCOPE)
    per = {1: 5, 2: 5, 3: 6, 4: 5}
    word = {4: "four", 5: "five", 6: "six"}
    for k in (1, 2, 3, 4):
        n = L.row[f"lpt-n{k}"].count
        seg = split(n, per[k])
        stops.append((PIN[k], tuple(round(a, 4) for _, a in seg)))
        o, i = q3(nozzle_outer(k)), q3(nozzle_inner(k))
        x = PROBE_X if k == 2 else LP_SCOPE.get(k)
        ported = {}                                                                       # segments with a hole: (what for, its angle from the segment's centre)
        if k == 2:
            ported = {j: ("probe", passages(k, x, seg[j][0])[(seg[j][0] - 1) // 2]) for j in range(1, len(seg), 3)}
        elif x:                                                                           # borescope: the passage nearest SCOPE_AT, clear of the cooling header
            j, g = min(((j, g) for j, (m, a) in enumerate(seg) for g in passages(k, x, m)), key=lambda q: abs(seg[q[0]][1] + q[1] - SCOPE_AT))
            ported = {j: ("borescope", g)}
        groups = {}
        for j, (m, a) in enumerate(seg):
            groups.setdefault((m, ported.get(j)), []).append(a)
            if j in ported:
                at_ = round((a + ported[j][1]) % 360, 4)
                if k == 2:
                    probes.append(at_)
                else:
                    scopes.append((x, at_))
        for (m, port), angles in groups.items():
            port, off = port or ("", 0.0)
            sg = lp_nozzle(k, m, n, o, i, k == 1, (x, 8.4 if k == 2 else 9.0, off) if port else ())
            first = angles is groups[next(iter(groups))]
            add(s, f"LP stage {k} nozzle segment, {word[m]} vanes" + (f", {port} port" if port else ""), sg, ring(0, angles=angles), mat="R80" if k == 1 else "R77", exact=True, explode=X(f"n{k}"), **fine,
                note={1: "Hollow vanes. Air passes down through them to purge the space behind the HP turbine.", 2: "Hooks on the outer band hang in the case; gas load pushes the segment back against the case rail."}.get(k, "") if first else "")
            if k > 1:
                w0, w1, c0, c1, r = WEB[k]
                add(s, f"LP stage {k} inner seal honeycomb, {word[m]} vanes long" + (f", {port} segment" if port else ""), sector([(c0, r - 3), (c0, r), (c1, r), (c1, r - 3)], 360.0 * m / n, 0.4), ring(0, angles=angles), mat="HONEYCOMB",
                    explode=X(f"n{k}"), **small)
    probes = tuple(sorted(probes))
    for k in (1, 2, 3, 4):
        m = {1: 15, 2: 16, 3: 16, 4: 18}[k]
        add(s, f"LP stage {k} tip shroud segment", sector(LAND[k][0], 360.0 / m, 0.4), ring(m), mat="HX", explode=X(f"n{k}" if k < 2 else f"r{k}"), **small)
        comb = [sector([(a, c), (a, d_), (b_, d_), (b_, c)], 360.0 / m, 0.5) for a, b_, c, d_ in LAND[k][1:]]
        add(s, f"LP stage {k} tip seal honeycomb", comb, ring(m), mat="HONEYCOMB", explode=X(f"n{k}" if k < 2 else f"r{k}"), **small, note="The seal teeth on the blade tips run 0.5 mm inside it and may rub without harm." if k == 1 else "")
    s.say("Closing the low pressure turbine case, thick enough at the back to stop a broken blade.")
    add(s, "LP turbine case", lpt_case(P["lpt_case"], probes, tuple(scopes), tuple(ACC_PAD), tuple(stops)), mat="IN718", cover=True, fits=(615.0,), explode=X("lp_case"), **mid,
        note="One-piece cone. The rings inside carry the vane and shroud segments. Over the last stage the wall is thickened to contain a released blade.")
    dowel_ = rev([(0, 0), (0, 2.1), (0.4, 2.5), (9.6, 2.5), (10, 2.1), (10, 0)], axis="z")
    for k, ((r, x), angles) in enumerate(stops, 1):
        add(s, f"LP stage {k} nozzle stop pin", dowel_, ring(0, r, x - 9.0, facing="axis", angles=angles), mat="IN718", explode=X(f"n{k}"), **small,
            note="One per vane segment. It passes the gas torque on the vanes into the case, so they cannot creep round." if k == 1 else "")
    mj(s, 10, ax_seats(60, 498, 1821, False), 19, tag="J12", cover=True, mat="IN718", explode=X("hp_case"))
    add(s, "Gas temperature probe", gas_probe(), ring(0, angles=probes), mat="IN625", kind="buy", explode=X("lp_case"), tol=0.2, ang=1.2, note="Eight probes read the gas temperature between the LP turbine vanes. The controls use it to limit the firing temperature.")
    mj(s, 5, around_pkg(PROBE_X, RO(PROBE_X) + 18, probes, [(0, 13), (0, -13)]), 5, tag="J13", cover=True, nut=False, embed=9, explode=X("lp_case"))
    for x in sorted({q for q, _ in scopes}):
        add(s, f"Borescope plug, turbine, station {x:.0f}", plug(16, 22, RO(x) + 15, 19, x), ring(0, angles=[a for q, a in scopes if q == x]), mat="A286", cover=True, explode=X("lp_case"), tol=0.2, ang=1.2,
            note="Undo it to look at the HP blades from behind." if x < 1900 else "Undo it to look through a hole in the vane band at the LP blades.")
    add(s, "LP case cooling manifold, half", lp_manifold(), ring(0, angles=(90, 270)), mat="321H", cover=True, explode=(EX["lp_case"] + 60.0, 0, 0), tol=0.9, ang=1.3,
        note="Five tubes spray cool air on the case, which shrinks it and keeps the blade tip gaps small. The 1.6 mm spray holes are not drawn.")
    pads = [q * Location((x, 0, RO(x + 15) + 5.0)) for x in ACC_X for q in ring(0, angles=ACC_PAD)]
    lift = {x: RO(x) + ACC_GAP + ACC_OD / 2 - (RO(x + 15) + 5.0) for x in ACC_X}
    clip = tube_clip(ACC_OD + 0.4, float(np.mean(list(lift.values()))) - ACC_OD / 2 - 0.2, 15.0)
    add(s, "Cooling tube clip", clip, pads, mat="321H", cover=True, explode=(EX["lp_case"] + 60.0, 0, 0), tol=0.2, ang=1.2)
    mj(s, 6, [q * Location((15.0, 0, 1.2)) for q in pads], 1.2, tag="J14", cover=True, nut=False, embed=7, explode=(EX["lp_case"] + 60.0, 0, 0))

    # ------------------------------------------------ LP rotor
    s.say("Stacking the low pressure turbine: four discs and 574 blades bolted into one drum.")
    drill = {1: ((48, 349.0, 9.0, 1955.0, 1970.0),), 2: ((48, 349.0, 9.0, 1960.0, 1975.0), (48, 346.0, 11.0, 2015.0, 2035.0)), 3: ((48, 346.0, 11.0, 2030.0, 2048.0), (40, 321.5, 9.0, 2095.0, 2108.0)),
             4: ((40, 321.5, 9.0, 2100.0, 2113.0),)}
    for k in (1, 2, 3, 4):
        half, _ = dovetail(k, 0.06)
        d = slotted_disc(P[f"disc{k}"], LP_N[k], q3(half), SLOT4[k], LP_RIM[k][0] + 8.0, 1890.0, 2200.0, *drill[k])
        add(s, f"LP stage {k} disc", d, mat="IN718", pn=LP(), explode=X(f"r{k}"), finish=FIN["lp"], tol=0.9, ang=1.6,
            note={1: "The arm in front carries the seal against HP turbine exit pressure.", 4: "Carries the longest blades, so it is the most heavily loaded of the four."}.get(k, ""))
        a, b = tip_shroud(k)
        root, _ = dovetail(k)
        bl = lp_blade(k, LP_N[k], q3(platform(k)), q3(root), LP_RIM[k], q3(a), q3(b), 0.06)
        add(s, f"LP stage {k} blade", bl, ring(LP_N[k]), mat="R77", exact=True, pn=LP(), explode=X(f"r{k}"), **fine,
            note="Cast in one piece with its tip shroud. Neighbouring shrouds interlock into a ring that damps vibration." if k == 1 else "")
        add(s, f"LP stage {k} blade lock strip", lock_strip(k), ring(LP_N[k]), mat="A286", pn=LP(), explode=X(f"r{k}"), **small, note="Slides in under the blade root; its ends are bent over to lock the blade in the slot." if k == 1 else "")
    mj(s, 8, ax_seats(48, 349, 1961 + DX, False), 10, tag="LP1", mat="IN718", explode=X("r2"))
    mj(s, 10, ax_seats(48, 346, 2023 + DX, False), 21, tag="LP2", mat="IN718", explode=X("cone"))
    mj(s, 8, ax_seats(40, 321.5, 2102 + DX, False), 10, tag="LP3", mat="IN718", explode=X("r4"))
    s.say("Sliding in the long shaft that runs through the whole core and drives the generator from the front.")
    add(s, "LP turbine shaft", lp_turbine_shaft(P["lp_shaft"]), mat="IN718", pn=LP(), explode=X("shaft"), finish=FIN["lp"], tol=0.2, ang=0.9,
        note="116 mm outside, 74 mm bore through the core. Carries 57.6 kNm. A 46-tooth spline and nut join it to the front stub shaft; a flange behind drives it from the turbine cone.")
    cn = cut(rv(P["cone"]), *axial(11, 346, 2027, 2037, even(48)), *axial(12.04, 90, 2091, 2102, even(20)), *axial(8, 100, 2091, 2102, even(20, 9.0)))
    add(s, "LP turbine cone", cn, mat="IN718", pn=LP(), explode=X("cone"), finish=FIN["lp"], **mid, note="Takes the drive from the drum in to the shaft.")
    ss = cut(rv(P["sump_shell"]), *axial(12.04, 90, 2087, 2093, even(20)), *axial(8, 100, 2087, 2093, even(20, 9.0)))
    add(s, "No. 4 bearing oil shell", ss, mat="IN718", pn=LP(), explode=X("cone"), finish=FIN["lp"], **mid, note="Turning sleeve that catches oil from the No. 4 bearing and leads it back through the shaft flange to the rear sump.")
    vt = vent_tube(P["lp_vent"])
    add(s, "Centre vent tube", vt, mat="321H", pn=LP(), explode=(EX["shaft"] + 40.0, 0, 0), tol=0.2, ang=0.9, note="Takes air from the front bearing chamber out through the back of the engine.")
    add(s, "Vent tube lock ring", sector(P["vent_lock"], 352.0), mat="A286", pn=LP(), explode=(EX["shaft"] + 40.0, 0, 0), **small)
    pf = cut(rv(P["piston"]), *[turn(box(2283.5, 2299, -3, 3, TOOTH_R - 5, TOOTH_R + 3), t) for t in even(TEETH)], *axial(12.04, 90, 2112, 2122, even(20)), *axial(8, 100, 2112, 2122, even(20, 9.0)))
    s.say("Adding the balance piston, which replaces the forward pull of the fan we removed.")
    add(s, "Balance piston", pf, mat="IN718", pn=LP(), explode=X("piston"), finish=FIN["lp"], **mid,
        note="Air at about 5 bar behind this disc pushes the LP rotor forward with roughly 96 kN. Without it the whole turbine thrust would sit on one ball bearing. The 60 teeth on its rear end are for the speed pickups.")
    mj(s, 12, ax_seats(20, 90, 2088, False), 33, tag="LP4", mat="IN718", explode=X("cone"))
    add(s, "No. 4 bearing inner ring", rv(P["b4_inner"]), mat="M50", kind="buy", pn=LP(), fits=(58.0,), explode=X("shaft"), **small)
    add(s, "No. 4 bearing roller", roller(13.96, 13.9), ring(24, 75, 1880, facing="axis"), mat="M50", kind="buy", pn=LP(), explode=X("shaft"), **small, note="Roller bearing between the two shafts. Both turn the same way, so the rollers see 9,190 rpm rather than 14,200.")
    add(s, "No. 4 bearing cage", roller_cage(1869.5, 1890.5, 72.2, 79.4, 1880.0, 75.0, 24, 14.0, 14.0), mat="34CrNiMo6", kind="buy", pn=LP(), explode=X("shaft"), finish="bronze", **small)
    add(s, "No. 4 oil seal sleeve", rv(P["b4_sleeve"]), mat="IN718", pn=LP(), fits=(58.0,), explode=X("shaft"), finish=FIN["lp"], **small)
    add(s, "No. 4 lock ring", sector(P["b4_lock"], 356.0), mat="A286", pn=LP(), fits=(56.5,), explode=X("shaft"), **small)
    add(s, "No. 4 spacer sleeve", rv(P["b4_spacer"]), mat="IN718", pn=LP(), fits=(58.0,), explode=X("shaft"), finish=FIN["lp"], **small)
    add(s, "No. 5 bearing inner ring", rv(P["b5_inner"]), mat="M50", kind="buy", pn=LP(), fits=(55.0,), explode=X("b5"), **small)
    add(s, "No. 5 bearing roller", roller(13.96, 13.9), ring(26, 73, 2290, facing="axis"), mat="M50", kind="buy", pn=LP(), explode=X("b5"), **small)
    add(s, "No. 5 bearing cage", roller_cage(2280.0, 2300.0, 69.6, 77.4, 2290.0, 73.0, 26, 14.0, 14.0), mat="34CrNiMo6", kind="buy", pn=LP(), explode=X("b5"), finish="bronze", **small)
    add(s, "LP shaft rear nut", ring_nut(2302.0, 2314.0, 54.0, 68.0, 8, 6.0, 4.0), mat="IN718", pn=LP(), fits=(54.0,), explode=X("b5"), finish=FIN["lp"], **small)

    # ------------------------------------------------ rear frame, piston housing, No. 5 bearing and rear sump
    s.say("Setting the rear frame: twelve hollow struts carry the back bearing and the rear mounts.")
    add(s, "Turbine rear frame", rear_frame(P["trf_ring"], P["trf_hub"], P["trf_chamber"]), mat="IN718", fits=(309.0, *[(23.5, *q) for q in ((0.0, LUG_R), (-LUG_R, 0.0), (LUG_R, 0.0))]), explode=X("frame"), **mid,
        note="Casting. Struts behind the lugs at 3, 9 and 12 o'clock carry the bearing load straight to the mounts. Four struts bring air to the balance piston, five carry oil, air and vent tubes.")
    mj(s, 10, ax_seats(72, 638, 2173, False), 22, tag="J15", mat="IN718", explode=X("frame"))
    mj(s, 10, ax_seats(72, 642, 2408, True), 24, tag="J16", explode=X("frame"))
    race = rev([(-11, 20.4), (-11, 23.5), (11, 23.5), (11, 20.4), (6, 21.7), (0, 22.2), (-6, 21.7)], axis="z")
    add(s, "Mount lug bearing, outer ring", race, ring(0, LUG_R, LUG_X, facing="axis", angles=LUGS), mat="M50", kind="buy", explode=X("frame"), **small)
    ballm = cut(common(Solid.make_sphere(22.1), rev([(-14, 0), (-14, 30), (14, 30), (14, 0)], axis="z")), rod(30, 40).moved(Location((0, 0, -20))))
    add(s, "Mount lug bearing, ball", ballm, ring(0, LUG_R, LUG_X, facing="axis", angles=LUGS), mat="M50", kind="buy", explode=X("frame"), **small, note="Takes a 30 mm pin. It lets the mount link tilt as the engine grows with heat.")
    ph = piston_housing(P["piston_housing"])
    add(s, "Balance piston housing", ph, mat="IN718", fits=(304.0, 128.5), explode=X("lid"), **mid, note="Fixed half of the piston. Air from the hollow hub enters through 36 holes. The end plate takes the same 96 kN backwards into the frame.")
    add(s, "Balance piston outer seal honeycomb", rv(P["piston_outer_land"]), mat="HONEYCOMB", explode=X("lid"), **mid, note="Eight teeth at 0.4 mm clearance.")
    add(s, "Balance piston inner seal honeycomb", rv(P["piston_inner_land"]), mat="HONEYCOMB", explode=X("lid"), **mid)
    mj(s, 8, ax_seats(36, 333, 2199.5, False), 4.5, tag="J17", nut=False, embed=12, explode=X("lid"))
    add(s, "No. 5 bearing support", b5_support(P["b5_support"]), mat="IN718", fits=(88.0,), explode=X("b5"), **mid, note="Cone, so it can flex as the hot hub grows round the cooler bearing.")
    mj(s, 10, ax_seats(36, 296.5, 2382, True), 16, tag="J18", explode=X("b5"))
    add(s, "No. 5 bearing outer ring", rv(P["b5_outer"]), mat="M50", kind="buy", explode=X("b5"), **small, note="Wide enough for the 4 mm that the shaft and case move apart between cold and hot.")
    add(s, "No. 5 outer ring clip", sector(P["b5_ring"], 350.0), mat="A286", explode=X("b5"), **small)
    add(s, "Rear sump, front half", sump_front(P["sump_front"]), mat="17-4PH", explode=X("sump"), **mid, note="Oil space round the No. 5 bearing. Clean seal air enters between the two sets of teeth, so oil stays in and hot air stays out.")
    add(s, "Rear sump cover", cut(rv(P["sump_rear"]), *axial(9, 163, 2310, 2319, even(24, SUMP_BOLT)), *axial(6.04, 45.2, 2348, 2359, even(8)), *axial(5.5, 57.5, 2341, 2347, even(4, 45.0))), mat="17-4PH", explode=X("cap"), **mid)
    mj(s, 8, ax_seats(24, 163, 2318, True, SUMP_BOLT), 22, tag="J19", length=32, explode=X("cap"))
    add(s, "Sump heat shield", heat_shield(P["heat_shield"]), mat="321H", explode=X("sump"), **mid, note="Keeps the 310 C air that leaks past the piston seal off the oil-wetted wall.")
    sp8 = ring(0, 0, 2281, angles=SHIELD_AT)
    add(s, "Heat shield spacer", tube(10, 5.4, 3.7).moved(Location((0, 0, 153.55))), sp8, mat="321H", explode=X("sump"), **small)
    mj(s, 5, [q * Location((0, 0, 158.5)) for q in sp8], 5.0, tag="J20", nut=False, embed=3.4, explode=X("sump"))
    add(s, "Oil jet ring", oil_ring(P["jet_ring"]), mat="321H", explode=X("cap"), **small, note="Three jets cool the No. 5 bearing. Three more shoot oil into the open end of the shaft; spin carries it forward to the No. 4 bearing.")
    mj(s, 5, ax_seats(4, 57.5, 2328, False, 45.0), 18, tag="J21", explode=X("cap"))
    add(s, "Front sump vent cap", cut(rv(P["vent_cap"]), *axial(6.6, 45.2, 2357, 2364, even(8)), *spokes(19.05, 25, 45, 2377, [330])), mat="17-4PH", explode=(EX["cap"] + 40.0, 0, 0), **small)
    mj(s, 6, ax_seats(8, 45.2, 2363, True), 5, tag="J22", nut=False, embed=10, explode=(EX["cap"] + 40.0, 0, 0))

    s.say("Running oil, vent and seal air tubes through the hollow struts.")
    straight = lambda d, w, r0: cut(rod(d, 655 - r0), rod(d - 2 * w, 700).moved(Location((0, 0, -10)))).moved(Location((TUBE_X, 0, r0)))
    T_ = dict(tol=0.25, ang=1.1)
    add(s, "Rear sump scavenge tube", straight(19.05, 1.2, 150.2), ring(0, angles=[180]), mat="321H", explode=X("frame"), **T_, note="At the lowest point. The scavenge pump draws oil and air out here.")
    add(s, "Rear sump vent tube", straight(19.05, 1.2, 150.2), ring(0, angles=[30]), mat="321H", explode=X("frame"), **T_)
    add(s, "Sump seal air tube", straight(12.7, 1.0, 126.2), ring(0, angles=[210]), mat="321H", explode=X("frame"), **T_, note="Cooled low pressure compressor air, about 2.5 bar.")
    oil = sweep_tube([(TUBE_X, 0, 655), (TUBE_X, 0, 132), (2335, 0, 132), (2335, 0, 71)], 12.7, 10.7, r=18.0)
    add(s, "Rear sump oil supply tube", oil, ring(0, angles=[150]), mat="321H", explode=X("frame"), **T_, note="Feeds the jet ring for the No. 4 and No. 5 bearings.")
    fv = sweep_tube([(2377, 0, 35.2), (2377, 0, 232), (TUBE_X, 0, 232), (TUBE_X, 0, 655)], 19.05, 16.65, r=30.0)
    add(s, "Front sump vent tube", fv, ring(0, angles=[330]), mat="321H", explode=X("frame"), **T_, note="Carries the front bearing chamber's air, which arrives down the centre of the LP shaft, out to the oil separator.")
    for d, angles in ((19.05, [180, 30, 330]), (12.7, [210, 150])):
        add(s, f"Service tube plate, {d:.0f} mm tube", tube_flange(d), ring(0, angles=angles), mat="321H", explode=X("frame"), **T_)
        add(s, f"Service tube fitting, {d:.0f} mm tube", hose_end(d, 30 if d > 15 else 22, 629, 660), ring(0, angles=angles), mat="321H", explode=X("frame"), **T_, note="Pipework connects here, on a face at radius 660.")
    mj(s, 6, around_pkg(TUBE_X, 629, list(SERVICE), [(25 * math.cos(t), 25 * math.sin(t)) for t in np.radians((45, 135, 225, 315))]), 7, tag="J23", nut=False, embed=12, explode=X("frame"))
    s.say("Adding three speed pickups that watch the turbine end of the long shaft.")
    at = ring(0, angles=PICKUPS)
    add(s, "LP turbine speed pickup", speed_pickup(), at, mat="316L", kind="buy", explode=X("frame"), **T_,
        note="Eddy current type, because Inconel is not magnetic. If the shaft ever parts in front, these three still see the turbine; the pickups at the generator cannot. The turbine trips when two of three agree.")
    add(s, "Speed pickup shim", cut(pick(14.4, 172.5, 173.5), pick(12.2, 165, 180)), at, mat="316L", explode=X("sump"), **small, note="Ground to set 1.2 mm between tip and teeth. It also seals the sump.")
    add(s, "Speed pickup gland packing", cut(pick(19.9, 606.2, 611), pick(11.05, 600, 620)), at, mat="GRAPHITE", kind="buy", explode=X("frame"), **small)
    add(s, "Speed pickup gland nut", gland_nut(), at, mat="316L", explode=X("frame"), **small, note="Lets the stem slide as the frame grows outward with heat.")
    if only != "nocheck":
        checks(s, P)
    n = sum(len(i.mats) for i in s.items.values())
    turning = spin(s)
    s.close(f"Hot half of the engine complete: {len(s.items)} designs, {n:,} pieces, {s.total_mass()/1000:.1f} tonnes.")
    (kit.BUILD / s.key / "spin.json").write_text(json.dumps(turning), encoding="utf-8")
    return s


def spin(s):
    """What turns, for the viewer: {group: {part number: "all" or a list of placements}}. Groups are the two shafts and the rollers and
    cages of the No. 5 (lp_cage) and No. 4 (hp_cage) bearings, which go round slower than either ring.

    Parts are numbered by shaft, and every bolted joint has its own hardware numbers. A placement counts as turning when its part has
    a rotor number and its own copy is there on the other side of the axis too: each set must balance, or the build stops."""
    out = dict(lp={}, hp={}, lp_cage={}, hp_cage={})
    for it in s.items.values():
        shaft = "lp" if "EH-LP" in it.pn or "-LP" in it.pn else "hp" if "EH-HP" in it.pn or "-HP" in it.pn else None
        if shaft and it.name.endswith(("bearing roller", "bearing cage")):
            shaft = "hp_cage" if it.name.startswith("No. 4") else "lp_cage"
        if shaft:
            out[shaft][it.pn] = "all"
    for shaft, parts in out.items():
        m, off = 0.0, np.zeros(2)
        for pn in parts:
            it = s.items[pn]
            p = GProp_GProps()
            BRepGProp.VolumeProperties_s(it.shape.wrapped, p, 1e-3, False, False)
            c = np.array([p.CentreOfMass().X(), p.CentreOfMass().Y(), p.CentreOfMass().Z()])
            for q in it.mats:
                m += it.mass
                off += it.mass * ((q[:3, :3] @ c + q[:3, 3])[1:] - (0.0, ZC))
        if np.hypot(*(off / m)) > 0.01:
            raise ValueError(f"{shaft}: the turning parts do not balance, centre of mass {off / m} mm off the shaft axis")
    return out


def around_pkg(x, r, angles, spots):
    return [E * q for q in around(x, r, angles, spots)]


# ================================================================ engineering checks
def in718(t):
    """AMS 5662 minimum yield and ultimate strength in MPa at t Celsius, straight line from 20 C to 649 C."""
    q = min(max((t - 20) / 629, 0.0), 1.0)
    return 1034 - 172 * q, 1276 - 311 * q


R88_YIELD, R88_UTS = MAT["R88"].fy, 1430.0       # MPa to 650 C, from published trends for this alloy
CTE = lambda t: float(np.interp(t, [93, 204, 316, 427, 538, 649], [12.8, 13.5, 13.9, 14.2, 14.4, 15.1])) * 1e-6      # Inconel 718, mean from 20 C


def between(p, r0, r1):
    """Part of an outline between two radii."""
    p = [tuple(q[:2]) for q in p]
    for lim, sg in ((r0, 1), (r1, -1)):
        out = []
        for i in range(len(p)):
            a, b = p[i], p[(i + 1) % len(p)]
            ka, kb = sg * (a[1] - lim) >= 0, sg * (b[1] - lim) >= 0
            if ka:
                out.append(a)
            if ka != kb:
                t = (lim - a[1]) / (b[1] - a[1])
                out.append((a[0] + t * (b[0] - a[0]), lim))
        p = out
    return p


def moments(p):
    """Area, first and second moment about the axis of an outline: integrals of 1, r, r^2 in mm2, mm3, mm4."""
    a = i1 = i2 = 0.0
    for (xa, ra), (xb, rb) in zip(p, p[1:] + p[:1]):
        dx = xb - xa
        a += dx * (ra + rb) / 2
        i1 += dx * (ra * ra + ra * rb + rb * rb) / 6
        i2 += dx * (ra**3 + ra * ra * rb + ra * rb * rb + rb**3) / 12
    k = 1 if a > 0 else -1
    return k * a, k * i1, k * i2


def mean_hoop(p, rho, w, rim_load=0.0, floor=1e9):
    """Average tangential stress of a spinning disc, MPa: body force plus rim load over the area inside the slot floor."""
    a, _, i2 = moments(between(p, 0.0, floor))
    return (rho * w * w * i2 * 1e-12 + rim_load / (2 * math.pi)) / (a * 1e-6) / 1e6


def pull(shape, rho, w, r):
    """Centrifugal pull of everything in a blade beyond radius r, N, and the metal area at r, mm2. Blade drawn at angle zero."""
    top = common(shape, box(0, 4000, -400, 400, r, 900))
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(top.wrapped, p, 1e-3, False, False)
    slab = common(shape, box(0, 4000, -400, 400, r, r + 0.05))
    return p.Mass() * 1e-9 * rho * p.CentreOfMass().Z() * 1e-3 * w * w, volume(slab) / 0.05


def plate(t, r0, r1, q, qa, fixed, e=180e3, nu=0.3, n=400):
    """Bending stress in a round plate with thickness t(r) mm under pressure q MPa outward of qa, clamped at one edge and free at
    the other. Finite differences on the slope equation. Returns the largest stress, MPa."""
    r = np.linspace(r0, r1, n)
    h = r[1] - r[0]
    d = e * np.array([t(x) for x in r]) ** 3 / 12 / (1 - nu**2)
    load = q * np.maximum(r**2 - qa**2, 0) / 2 if fixed == "outer" else -q * (r1**2 - np.maximum(r, qa) ** 2) / 2          # shear times r
    A, b = np.zeros((n, n)), np.zeros(n)
    dm = (d[1:] + d[:-1]) / 2
    rm = (r[1:] + r[:-1]) / 2
    for i in range(1, n - 1):
        for j, sg in ((i, 1), (i - 1, -1)):                         # r Mr at the half points
            A[i, j + 1] += sg * dm[j] * (rm[j] / h + nu / 2) / h
            A[i, j] += sg * dm[j] * (-rm[j] / h + nu / 2) / h
        A[i, i] -= d[i] / r[i]
        A[i, i + 1] -= d[i] * nu / (2 * h)
        A[i, i - 1] += d[i] * nu / (2 * h)
        b[i] = load[i]
    free, clamp = (0, n - 1) if fixed == "outer" else (n - 1, 0)
    A[clamp, clamp] = 1.0
    k = 1 if free == 0 else -1
    A[free, free], A[free, free + k] = -k / h + nu / r[free], k / h
    phi = np.linalg.solve(A, b)
    g = np.gradient(phi, h)
    mr, mt = d * (g + nu * phi / r), d * (phi / r + nu * g)
    th = np.array([t(x) for x in r])
    return float((6 * np.maximum(abs(mr), abs(mt)) / th**2).max())


def contain(m1, v, side, fu, radius):
    """Wall in mm that stops a released blade of m1 kg at v m/s, Hagg and Sankey's two stages. First the wall under the blade, a square of
    the given side in m, must not be punched out by the energy lost in the impact. Then the band round it must stretch less than 5 %."""
    ke, tau, crush = 0.5 * m1 * v * v, 0.6 * 1.15 * fu * 1e6, 1.15 * fu * 1e6

    def holds(T):
        T *= 1e-3
        m2 = (side + 2 * T) ** 2 * T * MAT["IN718"].rho
        lost = ke * (1 - m1 / (m1 + m2))
        punch = lost / (side * side * T * 0.10 * crush + 0.5 * tau * 4 * side * T * T)
        band = 2 * math.pi * radius * 0.5 * (side + 4 * T) * T
        return max(punch, (ke - lost) / (crush * 0.05 * band))
    return next(T for T in np.arange(1.0, 40.0, 0.05) if holds(T) <= 1.0)


def seal_flow(p0, pn, t0, dia, gap, n, carry=1.0):
    """Labyrinth leakage in kg/s, Egli form: area x upstream state x expansion factor for n teeth. Pressures kPa, sizes mm."""
    area = math.pi * dia * gap * 1e-6
    x = pn / p0
    return carry * area * p0 * 1e3 / math.sqrt(287.0 * t0) * math.sqrt((1 - x * x) / (n - math.log(x)))


def growth(pt):
    """Movement aft of the case and of the LP rotor from cold, mm, measured from the front mount at x 760. Metal temperatures are
    estimated from the cycle: cases near the air that washes them, LP shaft in booster air warmed by the HP rotor round it."""
    t = {k: v - 273.15 for k, v in pt["t"].items()}
    c = lambda x0, x1, temp, a=None: (x1 - x0) * (a or CTE(temp)) * (temp - 15.0)
    lpt, frame_ = 0.80 * t["3"], 0.92 * t["5"]
    shaft = t["25"] + 0.26 * (t["3"] - t["25"])
    case = [(760, 0.0), (895, c(760, 895, t["25"], 11e-6))]
    case.append((1400, case[-1][1] + c(895, 1400, (t["25"] + 0.95 * t["3"]) / 2, 12.3e-6)))
    case.append((1790, case[-1][1] + c(1400, 1790, t["3"] - 15)))
    case.append((1830, case[-1][1] + c(1790, 1830, t["3"] - 50)))
    case.append((2185, case[-1][1] + c(1830, 2185, lpt)))
    case.append((2396, case[-1][1] + c(2185, 2396, frame_)))
    brg = -c(600, 760, t["25"], 11e-6)                              # thrust bearing sits ahead of the mount
    r = [(600, brg), (760, brg + c(600, 760, t["25"], 11.5e-6))]
    r.append((1960, r[-1][1] + c(760, 1960, shaft)))
    r.append((2290, r[-1][1] + c(1960, 2290, shaft + 15)))
    hub = r[-2][1] + c(1960, 2101, shaft + 15)
    drum = hub - c(2032, 2101, 330.0)
    rotor = lambda x: drum + (x - 2032) * CTE(380) * 365.0           # discs and blades, hung from the cone
    along = lambda tab, x: float(np.interp(x, [q[0] for q in tab], [q[1] for q in tab]))
    return dict(case=lambda x: along(case, x), shaft=lambda x: along(r, x), drum=rotor, temps=dict(lp_case=lpt, frame=frame_, lp_shaft=shaft))


def checks(s, P):
    """Work out and record the numbers that size these parts. Loads come from build/basis.json, geometry and masses from the CAD."""
    B = json.loads((Path(L.__file__).parents[1] / "build" / "basis.json").read_text(encoding="utf-8"))
    c = Checks("engine_hot")
    it = {i.name: i for i in s.items.values()}
    whp, wlp = (B["speeds"][k] * math.pi / 30 for k in ("hp", "lp"))
    rho = lambda m: MAT[m].rho

    # ---- HP blade and disc
    hb = it["HP turbine blade"]
    F = {r: pull(hb.shape, rho("N5"), whp, r) for r in (311.0, 302.0, 294.1)}
    full = pull(hb.shape, rho("N5"), whp, 287.01)[0]
    third = full / 3
    necks = {311.0: F[311.0][0] / F[311.0][1], 302.0: (F[302.0][0] - third) / F[302.0][1], 294.1: (F[294.1][0] - 2 * third) / F[294.1][1]}
    r_w, worst = max(necks.items(), key=lambda q: q[1])
    print(f"  HP blade {hb.mass*1000:.0f} g, pull {full/1000:.0f} kN; neck stresses {({k: round(v) for k, v in necks.items()})}")
    c.add("HP blade root neck stress", worst, MAT["N5"].fy / 1.5, "MPa", basis=f"Centrifugal pull of the CAD blade beyond radius {r_w:.0f} over the neck area less cooling passages, {full/1000:.0f} kN per blade at 14,200 rpm; yield / 1.5")
    lens = (2.6 * math.sqrt(2), 2.2 * math.sqrt(2), 1.8 * math.sqrt(2))
    c.add("HP fir-tree flank pressure", 1.25 * third / (2 * math.cos(math.pi / 4)) / (lens[0] * 36.0), 0.8 * R88_YIELD, "MPa",
          basis="Three pairs of 45 degree flanks, 36 mm long, first pair taking 25 % more than its share; 0.8 x disc yield")
    post = []
    for k, r in enumerate((307.4, 298.85, 291.35)):
        w = 2 * r * math.tan(math.pi / 79) - 2 * {0: 8.16, 1: 6.76, 2: 5.16}[k]
        own = (313.5 - r) * (w + 13.6) / 2 * 36e-9 * rho("R88") * (313.5 + r) / 2000 * whp**2
        post.append(((k + 1) * third * (1.25 if k == 0 else 1.0) + own) / (w * 36.0))
    c.add("HP disc post neck stress", max(post), R88_YIELD / 1.5, "MPa", basis="Blade load passed on by the flanks above plus the post's own pull, over the narrowest post section; yield / 1.5")

    def disc(name, prof, blade, n, floor, mat, w, uts, temp):
        d = it[name]
        a, m1, _ = moments(between(prof, 0, floor))
        posts = d.mass - 2 * math.pi * m1 * rho(mat) * 1e-9
        b = it[blade]
        load = n * pull(b.shape, rho(b.mat), w, floor - 5)[0] + max(posts, 0) * (floor + max(q[1] for q in prof)) / 2000 * w * w
        sig = mean_hoop(prof, rho(mat), w, load, floor)
        return sig, math.sqrt(0.85 * uts / sig), load

    over_hp, over_lp = N_HP_MAX / B["speeds"]["hp"], N_LP_MAX / B["speeds"]["lp"]          # certified limits over running speed
    sig, burst, load = disc("HP turbine disc", P["hp_disc"], "HP turbine blade", 79, HP_ROOT["slot"], "R88", whp, R88_UTS, 600)
    c.add("HP turbine disc average hoop stress", sig, 0.85 * R88_YIELD, "MPa", basis=f"Body force of the disc section plus {load/1e6:.1f} MN of blades and posts, at 14,200 rpm; 0.85 x yield")
    c.add("HP turbine disc burst speed over the speed limit", burst / over_hp, 1.2, "x", "min", f"Robinson average hoop criterion, 85 % of Rene 88DT ultimate, 1430 MPa, against the certified {N_HP_MAX:,.0f} rpm", source="assumed")
    fs = mean_hoop(P["hp_seal"], rho("R88"), whp)
    c.add("HP front seal disc burst speed over the speed limit", math.sqrt(0.85 * R88_UTS / fs) / over_hp, 1.2, "x", "min", f"Same criterion and limit, average hoop stress {fs:.0f} MPa at 14,200 rpm", source="assumed")
    nose = between([q for q in P["hp_shaft"] if q[0] < 1445], 0, 1e9)
    sh_ = mean_hoop(nose, rho("R88"), whp)
    c.add("HP shaft front end hoop stress", sh_, R88_YIELD / 1.2, "MPa", basis="Own spin only, flange and seal arm ahead of x 1445 taken as a free ring; yield / 1.2")
    lp = {}
    for k in (1, 2, 3, 4):
        lp[k] = disc(f"LP stage {k} disc", P[f"disc{k}"], f"LP stage {k} blade", LP_N[k], SLOT4[k], "IN718", wlp, in718(480)[1], 480)
    k = max(lp, key=lambda q: lp[q][0])
    c.add(f"Worst LP disc average hoop stress (stage {k})", lp[k][0], in718(480)[0] / 1.33, "MPa", basis=f"As for the HP disc, {lp[k][2]/1e6:.1f} MN rim load at 5,011 rpm; AMS 5662 yield at 480 C / 1.33")
    c.add(f"Worst LP disc burst speed over the speed limit (stage {k})", lp[k][1] / over_lp, 1.2, "x", "min", f"Robinson criterion, 85 % of AMS 5662 ultimate at 480 C, against the certified {N_LP_MAX:,.0f} rpm")
    b4 = it["LP stage 4 blade"]
    p4 = 2 * math.pi * LP_RIM[4][0] / LP_N[4]
    f4, a4 = pull(b4.shape, rho("R77"), wlp, LP_RIM[4][0] - 0.2 * p4)
    c.add("LP stage 4 blade root neck stress", f4 / a4, MAT["R77"].fy / 1.5, "MPa", basis=f"{f4/1000:.0f} kN pull over the dovetail neck; yield / 1.5")

    # ---- pressure parts
    p3 = max(q["p"]["3"] for q in B["points"].values())
    pg = (p3 - 101.3) / 1000                                        # MPa across the case wall
    t3 = max(q["t"]["3"] for q in B["points"].values()) - 273.15
    fy, fu = in718(t3)
    ro, ri = 415.0, 409.5
    hoop = pg * (ro + ri) / 2 / (ro - ri)
    c.add("Combustor case hoop stress", hoop, fy / 1.5, "MPa", basis=f"{p3:.0f} kPa delivery pressure, thin cylinder, 5.5 mm wall; AMS 5662 yield at {t3:.0f} C / 1.5")
    c.add("Combustor case burst pressure over working pressure", fu * (ro - ri) / ((ro + ri) / 2) / pg, 3.0, "x", "min", "Ultimate strength at temperature, thin cylinder")
    load = pg * math.pi * (350.0**2 - 215.5**2)
    c.add("Front case flange bolt load, M8", load / 60 / 1000, 36.6 * 655 * 0.8 / 1.5 / 1000, "kN",
          basis=f"Upper bound: full pressure from the CDP seal out to radius 350, {load/1000:.0f} kN, ignoring the pull the shafts take; 60 A286 bolts, 0.8 x yield / 1.5")
    load = pg * math.pi * (ri**2 - 221.5**2)
    c.add("Rear case flange bolt load, M10", load / 72 / 1000, 58.0 * fy * 0.8 / 1.5 / 1000, "kN", basis=f"Upper bound: full pressure from the inner seal out to radius 409.5, {load/1000:.0f} kN; 72 Inconel 718 bolts")
    load = 0.5 * p3 / 1000 * math.pi * (326.0**2 - 221.5**2)
    c.add("Inner case front joint bolt load, M6", load / 40 / 1000, 20.1 * fy * 0.8 / 1.5 / 1000, "kN",
          basis=f"Upper bound: half the delivery pressure lost across the first vanes, on the nozzle support from radius 221.5 to 326, {load/1000:.0f} kN; 40 Inconel 718 bolts")
    dp = (p3 - 700.0) / 1000
    D, t, Lc = 2 * 244.75, 5.5, 286.0
    pcr = 2.42 * 172e3 * (t / D) ** 2.5 / ((1 - 0.09) ** 0.75 * (Lc / D - 0.45 * math.sqrt(t / D)))
    c.add("Inner combustor case buckling pressure over outside pressure", pcr / dp, 3.0, "x", "min", f"Windenburg and Trilling, {dp:.2f} MPa outside less inside")

    # ---- containment, both at 120 % of running speed
    def released(blade, mat, r, w):
        g = GProp_GProps()
        BRepGProp.VolumeProperties_s(common(blade.shape, box(0, 4000, -400, 400, r, 900)).wrapped, g, 1e-3, False, False)
        return g.Mass() * 1e-9 * rho(mat), g.CentreOfMass().Z() * 1e-3 * w * 1.2
    m1, v1 = released(b4, "R77", LP_RIM[4][0], wlp)
    c.add("LP case wall at stage 4 against containment thickness", T_CONTAIN, contain(m1, v1, (SHX[4][1] - SHX[4][0]) * 1e-3, in718(450)[1], 0.60), "mm", "min",
          f"Hagg and Sankey two-stage method: whole blade above the rim, {m1*1000:.0f} g at {v1:.0f} m/s (120 % speed), {m1*v1*v1/2000:.1f} kJ, lands on its tip shroud. Shroud and honeycomb ignored", source="assumed")
    m1, v1 = released(hb, "N5", 311.0, whp)
    c.add("HP shroud support ring against containment thickness", T_SHROUD, contain(m1, v1, L.row["hpt-r1"].axial * 1e-3, in718(t3)[1], 0.405), "mm", "min",
          f"Same method: whole blade above its root neck, {m1*1000:.0f} g at {v1:.0f} m/s (120 % speed), {m1*v1*v1/2000:.1f} kJ, lands on its tip. Inconel 718 at {t3:.0f} C. The ring does it alone; shroud segments and the cases outside are ignored", source="assumed")

    # ---- balance piston
    bp = max(q["dp"] for q in B["balance_piston"].values())
    aft = max(q["aft"] for q in B["balance_piston"].values())
    pc, tb = 109.0 + bp, 585.0
    outer, inner = seal_flow(pc, 109.0, tb, 600.0, 0.4, 8), seal_flow(pc, 115.0, tb, 250.0, 0.4, 5)
    core = B["points"]["peak"]["w25"]
    print(f"  balance piston: cavity {pc:.0f} kPa abs for {aft/1000:.0f} kN aft load; leakage outer {outer:.3f}, inner {inner:.3f} kg/s")
    c.add("Balance piston cavity pressure", pc, 0.8 * 948, "kPa abs", basis=f"Leaves 15 kN on the thrust bearing at the worst rating, {aft/1000:.0f} kN aft; limit is HP compressor stage 4 pressure less 20 % for the control valve and pipe")
    c.add("Balance piston seal leakage", 100 * (outer + inner) / core, 1.25, "% of core flow", basis=f"Egli labyrinth equation, 0.4 mm gaps, 8 teeth outside {outer:.2f} kg/s, 5 inside {inner:.2f} kg/s; limit is half the cycle's LP purge air")
    tp = lambda r: float(np.interp(r, [112, 121, 285, 300], [23.0, 22.0, 10.5, 10.5]))
    c.add("Balance piston disc bending stress", plate(tp, 112.5, 300.0, bp / 1000, 125.0, "inner"), in718(320)[0] / 1.5, "MPa", basis="Axisymmetric plate, finite differences, tapered 22 to 10.5 mm, clamped at the hub; yield at 320 C / 1.5")
    c.add("Balance piston housing plate stress", plate(lambda r: 10.0, 128.0, 306.0, bp / 1000, 125.0, "outer"), in718(320)[0] / 1.5, "MPa", basis="Same method, 10 mm plate clamped at the rim, ribs ignored")

    # ---- LP shaft
    T1 = max(B["mid_shaft"]["torque"], 57600.0)
    od, idd = 116.0, 74.0
    tau = lambda T, d=od: 16 * T * 1000 * d / (math.pi * (d**4 - idd**4))
    ax_ = (B["thrust"]["peak"]["lpt"]) / (math.pi / 4 * (od**2 - idd**2))
    vm = lambda T: math.sqrt(3 * tau(T) ** 2 + ax_**2)
    ys = in718(230)[0]
    c.add("LP mid-shaft safety on yield, steady", ys / vm(T1), 2.0, "", "min", f"{T1/1000:.1f} kNm, {tau(T1):.0f} MPa shear with {ax_:.0f} MPa from end thrust, 116 x 74 mm; AMS 5662 yield at 230 C")
    c.add("LP mid-shaft safety on yield, generator short circuit", ys / vm(1.3 * T1), 1.5, "", "min", f"1.3 x steady torque from the fault study, {tau(1.3*T1):.0f} MPa shear")
    c.add("LP shaft flange bolt shear, short circuit", 1.3 * T1 / (20 * 0.090) / 113.1, 0.577 * ys / 1.25, "MPa", basis="20 fitted M12 Inconel 718 bolts on a 180 mm circle, friction ignored; shear yield / 1.25")
    c.add("LP shaft spline flank pressure, short circuit", 1.3 * T1 * 1000 / (46 * 2.2 * 78.0 * 56.7), 240.0, "MPa", basis="46 teeth, 78 mm long, 2.2 mm working depth; practice for hard, clamped aero splines", source="assumed")

    # ---- bearings
    n4 = B["speeds"]["hp"] - B["speeds"]["lp"]
    c.add("No. 4 bearing speed factor", 116.0 * n4 / 1e6, 2.2, "million mm rpm", basis=f"116 mm bore at the {n4:,.0f} rpm difference between the shafts; main shaft roller bearing practice", source="assumed")
    c.add("No. 5 bearing speed factor", 110.0 * B["speeds"]["lp"] / 1e6, 2.2, "million mm rpm", basis="110 mm bore at 5,011 rpm", source="assumed")

    # ---- speed pickups
    t_arm, t_wall = growth(B["points"]["peak"])["temps"]["lp_shaft"] + 15, 150.0
    wall_, head, arm = 172.5 * 11.0e-6 * (t_wall - 15), 59 * 16.5e-6 * (t_wall - 15), TOOTH_R * CTE(t_arm) * (t_arm - 15) + rho("IN718") * wlp**2 * (TOOTH_R / 1000) ** 3 / 180e9 * 1000
    lean, play = 5.0 * (PICK_X[1] - PICK_X[0]) / (PICK_X[2] - TOOTH_R), 0.25
    cold_gap = PICK_GAP - wall_ + head + arm
    c.add("Speed pickup smallest gap to the teeth", PICK_GAP - lean - play, 0.5, "mm", "min", f"{PICK_GAP} mm set for running, less {lean:.2f} for the lean of the tip and {play} for bearing clearance, shaft orbit and setting", source="assumed")
    c.add("Speed pickup largest gap to the teeth", cold_gap + play, 2.0, "mm", basis=f"Engine cold: sump wall {wall_:.2f}, pickup head {head:.2f} and tooth ring {arm:.2f} mm smaller, plus {play} play; range of a 10 mm eddy current tip", source="assumed")
    c.add("Speed pickup tooth passing frequency at 120 % speed", TEETH * 1.2 * B["speeds"]["lp"] / 60 / 1000, 10.0, "kHz", basis=f"{TEETH} teeth, {TEETH*B['speeds']['lp']/60:,.0f} Hz at running speed; usual eddy current channel. One turn takes 12 ms, against about 50 ms from a parted shaft to the speed limit", source="assumed")

    # ---- growth
    g = growth(B["points"]["peak"])
    tm = g["temps"]
    diff = {x: g["case"](x) - g["drum"](x) for x in (1936, 1997, 2066, 2160)}
    print(f"  growth from the front mount, mm: case at rear mount {g['case'](2290):.1f}, LP shaft at No. 5 bearing {g['shaft'](2290):.1f}; case less LP rotor at the four LP stages {({k: round(v, 1) for k, v in diff.items()})}; temperatures C {({k: round(v) for k, v in tm.items()})}")
    slack = 13.0 - 7.0                                              # half the outer ring less half the roller
    c.add("Case growth past the LP shaft at the No. 5 bearing", g["case"](2290) - g["shaft"](2290), slack, "mm", basis=f"Case grows {g['case'](2290):.1f} mm and shaft {g['shaft'](2290):.1f} mm from the front mount at peak rating; limit is the roller travel available on the outer ring", source="assumed")
    hot = {1: min(BAND["lpt-n2"][0] - BAND["lpt-r1"][1], XT[2][0] - SHX[1][1]), 2: min(BAND["lpt-n3"][0] - BAND["lpt-r2"][1], XT[3][0] - SHX[2][1]), 3: min(BAND["lpt-n4"][0] - BAND["lpt-r3"][1], XT[4][0] - SHX[3][1])}
    cold = {k: hot[k] - g["case"](x) + g["drum"](x) for k, x in ((1, 1936), (2, 1997), (3, 2066))}
    k = min(cold, key=cold.get)
    c.add("Smallest gap between LP blades and the next vanes, engine cold", cold[k], 0.5, "mm", "min", f"Behind stage {k}: {hot[k]:.1f} mm running, less the difference in growth", source="assumed")

    # ---- masses for the shaft line model
    hp_ = [i for i in s.items.values() if "EH-HP" in i.pn or "-HP" in i.pn]
    lp_ = [i for i in s.items.values() if "EH-LP" in i.pn or "-LP" in i.pn]
    mh, jh = inertia(hp_)
    ml, jl = inertia(lp_)
    turb = [i for i in lp_ if i.name.startswith("LP stage") or i.name == "LP turbine cone" or i.pn.endswith(("LP1", "LP2", "LP3"))]
    mt, jt = inertia(turb)
    print(f"  HP turbine rotor {mh:.1f} kg, {jh:.2f} kg m2;  LP rotor with shaft and piston {ml:.1f} kg, {jl:.2f} kg m2, of which bladed drum and cone {mt:.1f} kg, {jt:.2f} kg m2;  engine_hot {s.total_mass():.0f} kg")
    c.note(f"From the CAD: HP turbine rotor (shaft, seal disc, disc, blades, rear shaft) {mh:.0f} kg and {jh:.2f} kg m2. LP turbine rotor with shaft and balance piston {ml:.0f} kg and {jl:.1f} kg m2; the torsional model assumed {B['torsion']['J'][5]/(103/37)**2:.0f} kg m2.")
    c.note("Metal temperatures are estimates from the cycle, not a heat transfer analysis. The growth and gap checks depend on them.")
    c.note("Rene 88DT, Rene N5, Rene 77 and Rene 80 strengths are published trends. The engine maker holds the design data and the life limits.")
    c.note("Average hoop and P/A stresses only. Bore, slot and bolt hole peaks, creep and low cycle fatigue need finite element work.")
    c.note("The No. 4 bearing is lightly loaded for its speed, so it could skid. A slightly out-of-round outer ring is the usual cure; confirm with the bearing maker.")
    c.note("The transition duct between the turbines climbs 61 mm in 42 mm. Attached flow normally needs about twice that length.")
    c.save()


if __name__ == "__main__":
    build()

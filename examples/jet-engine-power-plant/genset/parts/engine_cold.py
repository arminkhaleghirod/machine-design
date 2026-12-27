"""Cold half of the engine: bellmouth, five-stage LP compressor, front frame with its bearing chamber and inlet gearbox, and the
nine-stage HP compressor. Engine-local x runs from -450 to 1400; turned outlines live in _ec_lines.py.

This is an engineering reconstruction from public data and this project's own mean-line sizing. It is not the engine maker's design.
"""
from __future__ import annotations

import sys
from dataclasses import replace

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_SurfaceOfRevolution, GeomAbs_Torus
from OCP.GProp import GProp_GProps
from OCP.IMeshTools import IMeshTools_Parameters
from OCP.TopAbs import TopAbs_Orientation
from OCP.TopLoc import TopLoc_Location

from ..airfoil import section
from ..kit import *
from ..kit import _single
from .. import layout as L, live
from . import _ec_lines as G
from ._ec_lines import BRG, DOVE, GROOVE, H, HPG, HPR, HPS, LPR, LPS, RAIL, T, VSH, VSV, f3

R = dict(L.row)
R["lpc-igv"] = replace(R["lpc-igv"], count=29)  # not the 33 of the layout: their wakes would hit the fourth mode of the first rotor blade
BASE = Location((L.X_ENG, 0, L.Z_CL))
X = (1, 0, 0)
UP, DOWN = -90.0, 90.0                         # start angles of the upper and lower casing half
P = G.outlines()
HS = L.HS_FLANGE                               # drive flange, shared with the coupling
# How far each group moves along the engine when the model is pulled apart, in the order the engine is stacked. The hot half moves aft.
EX = {k: (v, 0, 0) for k, v in dict(plug=-1460, stub=-1300, lpnut=-1390, bell=-1000, igv=-870, blisk1=-790, blisk2=-715, hub=-640, seal=-590, drum=-520, cover=-455, brg=-425, front=-390, igb=-300,
                                   aftseal=-262, spool=-240, shaft=-60, disc3=-15, hpdrum=40).items()}
E_UP, E_DN = (0, 0, 760), (0, 0, -760)          # core casing halves
L_UP, L_DN = (-520, 0, 760), (-520, 0, -760)    # LP casing halves stay over their rotor


def cached(fn):
    """The kit's disk cache under a name of its own, so this module's files can be told from other subsystems'."""
    fn.__name__ = "ec_" + fn.__name__
    return memo(fn)


# ================================================================ shape helpers (engine-local, axis X)
def xface(o) -> Face:
    """Face in the x-z plane from an outline with straight, arc and smooth segments."""
    v3 = lambda q: Vector(q[0], 0, q[1])
    o = list(o)
    cur, edges, start = o[0], [], o[0]
    for q in o[1:] + [start]:
        if q[0] == "s":
            edges.append(Edge.make_spline([v3(cur)] + [v3(p) for p in q[1]]))
            cur = q[1][-1]
        elif q[0] == "a":
            edges.append(Edge.make_three_point_arc(v3(cur), v3(q[1]), v3(q[2])))
            cur = q[2]
        else:
            if math.hypot(q[0] - cur[0], q[1] - cur[1]) > 1e-4:
                edges.append(Edge.make_line(v3(cur), v3(q)))
            cur = q
    return Face(Wire(edges))


def xrev(o, angle=360.0, start=0.0) -> Solid:
    """Turn an outline about the engine axis. start is measured from the top toward -Y, like kit.circle."""
    s = Solid.revolve(xface(o), angle, Axis.X)
    return s.moved(Location((0, 0, 0), (start, 0, 0))) if start else s


def shift(o, dx):
    """Outline moved along x."""
    m = lambda q: (f3(q[0] + dx), q[1])
    return [("s", [m(p) for p in q[1]]) if q[0] == "s" else ("a", m(q[1]), m(q[2])) if q[0] == "a" else m(q) for q in o]


def turn(shape, deg):
    return shape.moved(Location((0, 0, 0), (deg, 0, 0)))


def on(locs=None):
    """Engine-local placements to package axes."""
    return BASE if locs is None else BASE * locs if isinstance(locs, Location) else [BASE * q for q in locs]


def even(n, start=0.0):
    return [start + 360.0 * i / n for i in range(n)]


def ring(angles, r, x, back=False):
    """Places on a circle about the shaft at x, local +Z along the shaft (forward when back is set). angles: a count or a list."""
    a = even(angles) if isinstance(angles, int) else angles
    return circle(0, r, (x, 0, 0), (-1, 0, 0), angles=[-t for t in a]) if back else circle(0, r, (x, 0, 0), X, angles=a)


def spokes(angles, r, x):
    """Places on a circle about the shaft at x, local +Z outward along the radius and local +X aft."""
    return circle(0, r, (x, 0, 0), X, angles=even(angles) if isinstance(angles, int) else angles, facing="radial")


def inward(locs):
    """The same radial places looking toward the shaft."""
    return [q * Location((0, 0, 0), (180, 0, 0)) for q in locs]


def clock(h):
    """Angle for a clock position seen from behind, looking forward (3 o'clock is +Y)."""
    return (-30.0 * h) % 360.0


def upper(t):
    return abs((t + 180.0) % 360.0 - 180.0) < 90.0


def drill(shape, d, x0, x1, r, angles):
    """Holes parallel to the shaft."""
    t = Solid.make_cylinder(d / 2, x1 - x0)
    at = ring(angles, r, x0)
    return cut(shape, *[t.moved(q) for q in at]) if at else shape


def bore(shape, d, r0, r1, x, angles):
    """Radial holes from radius r0 to r1."""
    t = Solid.make_cylinder(d / 2, r1 - r0).moved(Location((0, 0, r0)))
    return cut(shape, *[t.moved(q) for q in spokes(angles, 0, x)])


def vane_angles(n):
    """Vane positions for a casing split along 3 and 9 o'clock: (upper, lower). Each half holds a whole number of vanes, so an odd
    count gives the halves slightly different spacing. That also stops the rotor blades being excited at a single frequency."""
    a, b = (n + 1) // 2, n // 2
    return [-90 + 180.0 / a * (i + 0.5) for i in range(a)], [90 + 180.0 / b * (i + 0.5) for i in range(b)]


# ================================================================ meshes, weights
def lite(shape, tol=0.3, ang=0.6):
    """Mesh a shape with few interior points. The live screen reuses this mesh, which keeps airfoils near 300 triangles."""
    BRepTools.Clean_s(shape.wrapped)
    p = IMeshTools_Parameters()
    p.Deflection, p.Angle, p.DeflectionInterior, p.AngleInterior, p.MinSize = tol, ang, 2 * tol, 1.5, 0.1 * tol
    p.InParallel, p.Relative, p.InternalVerticesMode, p.ControlSurfaceDeflection = True, False, True, True
    BRepMesh_IncrementalMesh(shape.wrapped, p)
    return shape


AXIS_OF = {GeomAbs_Cylinder: lambda a: a.Cylinder().Axis(), GeomAbs_Cone: lambda a: a.Cone().Axis(), GeomAbs_Torus: lambda a: a.Torus().Axis(), GeomAbs_SurfaceOfRevolution: lambda a: a.AxeOfRevolution()}


def drawn(shape, tol=0.1, ang=1.05, ease=0.0):
    """The mesh that lite() left on a shape, ready to draw. Flat facets cut the corners of a circle, so a bore meshed with other steps
    than the shaft in it shows through the shaft in a section. Bores are therefore drawn round the circle and shafts inside it, by up to
    0.6 mm. Flat faces are drawn 0.02 mm inside the metal for the same reason: two parts bolted face to face would flicker. ease does it
    for windows of free form that another part fills: their walls are drawn that far back. Only the picture is touched, never the solid."""
    BRepMesh_IncrementalMesh(shape.wrapped, tol, False, ang, True)                   # does nothing when lite() has already meshed it
    V, T, move, tuck = [], [], [], []
    base = 0
    for f in shape.faces():
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f.wrapped, loc)
        if tri is None:
            continue
        v = np.array([(q.X(), q.Y(), q.Z()) for q in (tri.Node(i) for i in range(1, tri.NbNodes() + 1))])
        t = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)], dtype=np.int64) - 1
        if f.wrapped.Orientation() == TopAbs_Orientation.TopAbs_REVERSED:
            t = t[:, ::-1]
        out, flat_ = np.zeros_like(v), np.zeros_like(v)
        ad = BRepAdaptor_Surface(f.wrapped)
        k = AXIS_OF.get(ad.GetType())
        fn = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
        if ad.GetType() == GeomAbs_Plane:
            q = fn.sum(0)
            flat_ -= 0.02 * q / max(np.linalg.norm(q), 1e-9)
        elif ease and not k:
            for j in range(3):
                np.add.at(out, t[:, j], fn)
            out *= -ease / np.maximum(np.linalg.norm(out, axis=1, keepdims=True), 1e-9)
        if k:
            ax = k(ad).Transformed(loc.Transformation().Inverted()) if not loc.IsIdentity() else k(ad)
            o, d = ax.Location(), ax.Direction()
            o, d = np.array([o.X(), o.Y(), o.Z()]), np.array([d.X(), d.Y(), d.Z()])
            w = v - o
            w = w - np.outer(w @ d, d)
            if np.einsum("ij,ij->", fn, w[t].mean(1)) < 0:                          # the surface looks toward its axis
                e1 = np.cross(d, [1.0, 0, 0] if abs(d[0]) < 0.7 else [0, 1.0, 0])
                e1 /= np.linalg.norm(e1)
                a = np.arctan2(w @ np.cross(d, e1), w @ e1)
                step = np.zeros(len(v))
                for i, j in ((0, 1), (1, 2), (2, 0)):
                    q = np.abs((a[t[:, i]] - a[t[:, j]] + math.pi) % (2 * math.pi) - math.pi)
                    np.maximum.at(step, t[:, i], q)
                    np.maximum.at(step, t[:, j], q)
                out = w * np.minimum(1 / np.cos(np.minimum(step, 1.1) / 2) - 1, 0.6 / np.maximum(np.linalg.norm(w, axis=1), 1e-6))[:, None]
        if not loc.IsIdentity():
            m = live.trsf_matrix(loc.Transformation())
            v, out, flat_ = v @ m[:3, :3].T + m[:3, 3], out @ m[:3, :3].T, flat_ @ m[:3, :3].T
        V.append(v), T.append(t + base), move.append(out), tuck.append(flat_)
        base += len(v)
    v, t, move = np.vstack(V), np.vstack(T), np.vstack(move)
    _, same = np.unique(np.round(v, 3), axis=0, return_inverse=True)                # neighbouring faces share the moved corner
    same = same.ravel()
    far = np.linalg.norm(move, axis=1)
    order = np.argsort(far)
    pick = np.zeros(same.max() + 1, dtype=np.int64)
    pick[same[order]] = order
    flush = np.zeros((len(pick), 3))
    np.add.at(flush, same, np.vstack(tuck))                                         # a corner moves with every flat face that meets there
    v = v + move[pick[same]] + flush[same]
    fn = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
    nrm = np.zeros_like(v)
    for k in range(3):
        np.add.at(nrm, t[:, k], fn)
    ln = np.linalg.norm(nrm, axis=1, keepdims=True)
    return v, nrm / np.where(ln > 0, ln, 1), t


class ColdSub(Sub):
    """Sub that shows the mesh made by lite() as it is, instead of refining it again."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.ang, self.ease = {}, {}

    def _publish(self, it):
        a = self.ang.get(it.pn)
        if a is None:
            return super()._publish(it)
        v, n, t = drawn(it.shape, it.tol or 0.1, a, self.ease.get(it.pn, 0.0))
        live.write_part(self.key, it.pn, dict(name=it.name, spec=it.spec, finish=it.finish, mass=round(it.mass, 5), note=it.note, cover=it.cover, explode=it.explode), v, n, t, it.mats)
        it.dirty = False


def props(shape):
    """Volume, centre and inertia matrix. OpenCASCADE's plain integration reads lofted airfoils 14 to 40 % light, and both of its
    routines miss by up to 20 % on spline-sided extrusions, so the result is checked against a fine closed mesh."""
    got = []
    for fast in (True, False):
        g = GProp_GProps()
        if fast:
            BRepGProp.VolumeProperties_s(shape.wrapped, g)
        else:
            BRepGProp.VolumeProperties_s(shape.wrapped, g, 1e-3, False, False)
        c, t = g.CentreOfMass(), g.MatrixOfInertia()
        got.append((g.Mass(), np.array([c.X(), c.Y(), c.Z()]), np.array([[t.Value(a, b) for b in (1, 2, 3)] for a in (1, 2, 3)])))
    lite(shape, max(0.02, shape.bounding_box().diagonal / 6000), 0.3)
    v, _, t = live.mesh(shape, max(0.02, shape.bounding_box().diagonal / 6000), 0.3)
    o = v.mean(0)
    a, b, c = (v[t[:, k]] - o for k in range(3))
    six = np.einsum("ij,ij->i", a, np.cross(b, c))
    vol = float(six.sum() / 6)
    best = min(got, key=lambda q: abs(q[0] / vol - 1))
    if abs(best[0] / vol - 1) < 0.012:
        return best
    cen = ((a + b + c) * six[:, None]).sum(0) / 24 / vol                          # tetrahedra from the mean point to every triangle
    q = np.stack([a, b, c], 1)
    s2 = np.einsum("nki,nkj->nij", q, q) + np.einsum("ni,nj->nij", a + b + c, a + b + c)
    cov = (s2 * six[:, None, None]).sum(0) / 120 - vol * np.outer(cen, cen)
    return vol, cen + o, np.trace(cov) * np.eye(3) - cov


class Engine:
    """Adds parts in engine-local coordinates and remembers which rotor each one belongs to."""

    def __init__(self, sub):
        self.s, self.group, self.vol, self.alias = sub, {}, {}, {}

    def add(self, name, shape, locs=None, *, mat, tol=None, ang=1.15, ease=0.0, rotor=None, rho=None, **kw):
        """tol and ang set the drawn mesh; left out, they follow the part's size. rho overrides the density of the material table."""
        if isinstance(shape, (list, tuple)):
            shape = Compound(children=list(shape)) if len(shape) > 1 else shape[0]
        if "mass" not in kw:
            self.vol[id(shape)] = p = props(shape)
            kw["mass"] = p[0] * (rho or MAT[mat].rho) * 1e-9
        tol = tol or min(max(shape.bounding_box().diagonal / 650, 0.18), 1.7)          # the mesher stays within about half of this
        lite(shape, tol, ang)
        self.s.ang[f"{self.s.prefix}-{self.s.n + 1}"] = ang
        self.s.ease[f"{self.s.prefix}-{self.s.n + 1}"] = ease
        it = self.s.add(name, shape, on(locs), mat=mat, tol=tol, **kw)
        if rotor:
            self.group.setdefault(rotor, []).append((it.pn, 0, len(it.mats)))
        return it

    def std(self, pn, name, make, locs, *, mat, rotor=None, **kw):
        locs = [locs] if isinstance(locs, Location) else list(locs)
        key = (pn, tuple(kw.get("explode") or ()))                  # the same bolt in joints that pull apart differently gets a letter
        if key not in self.alias:
            k = sum(q[0] == pn for q in self.alias)
            self.alias[key] = f"{pn}-{chr(65 + k)}" if k else pn
        pn = self.alias[key]
        n0 = len(self.s.items[pn].mats) if pn in self.s.items else 0
        self.s.ang[pn] = 0.6
        it = self.s.std(pn, name, make, on(locs), mat=mat, **kw)
        if rotor:
            self.group.setdefault(rotor, []).append((pn, n0, n0 + len(locs)))
        return it

    def inertia(self, rotor):
        """Mass (kg) and polar inertia about the shaft (kg m2) of one rotor, from the solids."""
        m = j = 0.0
        for pn, a, b in self.group.get(rotor, []):
            it = self.s.items[pn]
            v, c, t = self.vol.get(id(it.shape)) or props(it.shape)
            rho = it.mass / v
            for q in it.mats[a:b]:
                ax = q[:3, :3].T @ np.array([1.0, 0, 0])
                w = q[:3, :3] @ c + q[:3, 3]
                j += rho * (ax @ t @ ax) + it.mass * (w[1] ** 2 + (w[2] - L.Z_CL) ** 2)
                m += it.mass
        return m, j * 1e-6

    # ------------------------------------------------ aero engine fasteners: 12-point flange heads, self-locking nuts
    def bolts(self, d, locs, grip, *, mat="A286", nut=True, embed=None, washer=False, explode=None, rotor=None, nut_explode=None):
        """Placements are on the head seat, +Z out of the joint. Heads and nuts stand 0.02 mm off the seat so that clash tests stay clean."""
        w = 1.0 if washer else 0.0
        lift = Location((0, 0, 0.02))
        need = grip + w + MJ[d][4] + 1.5 * ISO[d][0] if nut else grip + (embed or 1.25 * d)
        l = int(math.ceil(need / 2.0) * 2) if nut else int(round(need))
        self.std(f"FB-M{d}x{l}-{mat}", f"12-point flange bolt MJ{d} x {l}, {'A286' if mat == 'A286' else 'Inconel 718'}", lambda: lite(flange_bolt(d, l), 0.15, 1.05), [q * lift for q in locs], mat=mat,
                 explode=explode, rotor=rotor)
        if nut:
            back = [flip(q, grip) * lift for q in locs]
            if washer:
                self.std(f"FW-M{d}", f"Washer {d} mm, hardened, A286", lambda: lite(tube(ISO[d][4], d + 0.4, 1.0), 0.15, 1.05), back, mat="A286", explode=nut_explode or explode, rotor=rotor)
            self.std(f"FN-M{d}", f"Self-locking 12-point flange nut MJ{d}, A286, silver plated", lambda: lite(flange_nut(d), 0.15, 1.05), [q * Location((0, 0, w)) for q in back], mat="A286",
                     explode=nut_explode or explode, rotor=rotor)
        return l

    def caps(self, d, locs, grip, embed=None, explode=None, rotor=None):
        """Socket head cap screws into tapped holes. The length comes from the standard range."""
        l = max(q for q in LENGTHS if q <= grip + (embed or 1.6 * d) + 0.01)
        self.std(f"SHCS-M{d}x{l}", f"Socket head cap screw M{d} x {l}, A286, lockwired", lambda: lite(cap_screw(d, l), 0.15, 1.05), [q * Location((0, 0, 0.02)) for q in locs], mat="A286", explode=explode, rotor=rotor)

    def csk(self, d, l, locs, explode=None, rotor=None):
        self.std(f"SHCK-M{d}x{l}", f"Countersunk socket screw M{d} x {l}, stainless", lambda: lite(csk_screw(d, l), 0.15, 1.05), locs, mat="A2-70", explode=explode, rotor=rotor)


#  thread: size across flats, flange diameter, flange thickness, head height, nut height
MJ = {5: (6, 10.0, 1.0, 5.0, 5.5), 6: (8, 12.2, 1.2, 6.0, 6.5), 8: (10, 15.5, 1.5, 7.5, 8.5), 10: (12, 19.0, 1.8, 9.0, 10.5), 12: (15, 23.0, 2.2, 11.0, 12.5)}


def _twelve(af, h):
    a, b = af / math.sqrt(3), af / 2 / math.cos(math.radians(15))
    return extrude_poly([((b if i % 2 else a) * math.cos(math.radians(15 * i)), (b if i % 2 else a) * math.sin(math.radians(15 * i))) for i in range(24)], h)


def flange_bolt(d, l):
    shank = rev([(0.5, 0), (0.5, d / 2), (-l + 0.6, d / 2), (-l, d / 2 - 0.6), (-l, 0)], axis="z")
    return fuse(_twelve(MJ[d][0], MJ[d][3]), rod(MJ[d][1], MJ[d][2]), shank)


def flange_nut(d):
    return cut(fuse(_twelve(MJ[d][0], MJ[d][4]), rod(MJ[d][1], MJ[d][2])), rod(d, MJ[d][4] + 2).moved(Location((0, 0, -1))))


def csk_screw(d, l):
    """Countersunk socket screw, ISO 10642. Head flush with local z = 0."""
    k, dk = 0.55 * d, 1.95 * d
    b = rev([(0, 0), (0, dk / 2), (-0.3, dk / 2), (-0.3 - (dk - d) / 2, d / 2), (-l + 0.5, d / 2), (-l, d / 2 - 0.5), (-l, 0)], axis="z")
    s = 0.6 * d / math.sqrt(3)
    return cut(b, extrude_poly([(s * math.cos(math.radians(60 * i)), s * math.sin(math.radians(60 * i))) for i in range(6)], 0.4 * d).moved(Location((0, 0, -0.36 * d))))


# ================================================================ airfoils and blades
THIN_R, THIN_S = (1.35, 0.65), (1.15, 0.90)     # rotor blades taper from a thick root to a thin tip, vanes barely
THIN = {"lpc-r1": (1.50, 0.60), "lpc-r2": (1.52, 0.57)}   # the two new rows, tuned clear of shaft speed multiples and vane wakes (see checks)


def taper(row):
    """Thickness factors at hub and tip, times the row's mean thickness ratio."""
    return THIN.get(row.name, THIN_R if row.kind == "rotor" else THIN_S)


@cached
def foil(axial, hub, tip, b_in, b_out, tc, thin, r0, r1, keep, dy, stations):
    """Airfoil on the shared section shape (genset.airfoil.section), ruled between sections so that it draws with few triangles,
    trimmed to the outline keep. x = 0 at mid chord, y in the direction of rotation, z radial. thin: thickness factor at hub and tip."""
    n, wires = 61, []
    ids = (3, 12, 24, 40, 60)
    for r in np.linspace(r0, r1, stations):
        f = float(np.clip((r - hub) / (tip - hub), -0.15, 1.15) * 2)
        bi, bo = (float(np.interp(f, [0, 1, 2], b)) if 0 <= f <= 2 else float(b[0] + (b[1] - b[0]) * f if f < 0 else b[2] + (b[2] - b[1]) * (f - 2)) for b in (b_in, b_out))
        q, _ = section(axial * (1.04 - 0.04 * f), bi, bo, tc * (thin[0] + (thin[1] - thin[0]) * f / 2), False, n=n)
        up, lo = q[:n][::-1], q[n - 1:]
        v = lambda p: Vector(p[0], p[1] + dy, r)
        a, b = [v(up[i]) for i in ids][::-1], [v(lo[i]) for i in ids]
        wires.append(Wire([Edge.make_spline(a), Edge.make_three_point_arc(a[-1], v(up[0]), b[0]), Edge.make_spline(b), Edge.make_line(b[-1], a[0])]))
    return _single(Solid.loft(wires, True).intersect(xrev(keep, 60.0, -30.0)))


def y_shift(row):
    """Sideways shift that centres a vane on its platform."""
    lo, hi = [], []
    for k in range(3):
        q, _ = section(row.axial, row.beta_in[k], row.beta_out[k], row.tc)
        lo.append(q[:, 1].min()); hi.append(q[:, 1].max())
    return f3(-(min(lo) + max(hi)) / 2)


def foil_args(name, lo, hi, dy=0.0, stations=5):
    """Arguments of foil() for a row, from lo beyond the inner wall to hi beyond the outer wall (negative leaves a gap)."""
    r = R[name]
    xm = r.x_le + r.axial / 2
    h = r.axial * 0.56 + 1.0
    c = lambda fn, x0, x1, d: [(f3(x - xm), f3(q)) for x, q in G.follow(fn, f3(x0), f3(x1), d)]
    keep = c(H, xm - h, xm + h, lo) + c(T, xm + h, xm - h, hi)
    r0, r1 = min(H(xm - h), H(xm + h)) + lo - 1.0, max(T(xm - h), T(xm + h)) + hi + 1.0
    return (f3(r.axial), f3((r.hub_in + r.hub_out) / 2), f3((r.tip_in + r.tip_out) / 2), tuple(map(f3, r.beta_in)), tuple(map(f3, r.beta_out)), r.tc,
            taper(r), f3(r0), f3(r1), keep, dy, stations)


@cached
def platform_vane(args, bodies, angle, stud=None):
    """Airfoil fused with platform sectors turned about the shaft (outlines relative to mid chord). stud: (diameter, r0, r1, x) of an integral stud."""
    more = []
    if stud:
        d, r0, r1, x = stud
        more.append(Solid.make_cylinder(d / 2, r1 - r0).moved(Location((x, 0, r0))))
    return fuse(foil(*args), *[xrev(o, angle, -angle / 2) for o in bodies], *more)


@cached
def blisk(outline, args, n, xm, drills):
    """Disc and blades milled from one forging."""
    af = foil(*args)
    s = fuse(xrev(outline), *[af.moved(q) for q in spokes(n, 0, xm)])
    for d, x0, x1, r, k in drills:
        s = drill(s, d, x0, x1, r, k)
    return s


# ================================================================ inlet
def cone_frame(x, t, dr=0.0):
    """Placement on the inner cone's outside surface, +Z square to the surface."""
    s = G.cone_r(x + 0.5) - G.cone_r(x - 0.5)
    n = Vector(-s, 0, 1).normalized()
    return Location((0, 0, 0), (t, 0, 0)) * frame((x - n.X * dr, 0, G.cone_r(x) - n.Z * dr), z=tuple(n))


CONE_SCREWS = [f3(x) for x in np.linspace(-396, -58, 7)]


@cached
def cone_half(outline, start, places):
    s = xrev(outline, 180, start)
    return holes(s, [cone_frame(x, t) for x, t in places], 6.6, 9, csk=12.2)


def cone_places(up):
    """Countersunk screws in one half of the inlet cone: two rows along the split, one at each end ring."""
    a = [(x, s * 90 + (-s if up else s) * (1.9 if x > -250 else 2.4)) for x in CONE_SCREWS for s in (1, -1)]
    b = [(x, t) for x, n in ((-434.0, 12), (-21.0, 24)) for t in even(n, 180 / n) if upper(t)]
    a, b = [(x, t) for x, t in a], [(x, t if up else t + 180) for x, t in b]
    return [(x, f3(t % 360)) for x, t in a + b]


def inlet(e):
    s = e.s
    s.say("Shaping the engine's air inlet: an aluminium bell that turns the air smoothly into the first blades.")
    fwd = EX["bell"]
    b = drill(xrev(P["bellmouth"]), 9, -21, -7, 512, even(48, 3.75))
    b = drill(b, 6, -260.5, -249, 749.5, even(36, 5))
    e.add("Inlet bellmouth", b, mat="6061", cover=True, explode=fwd, tol=2.0, note="Quarter-ellipse mouth, spun and machined. It feeds the first row evenly from the plenum without the air breaking away.")
    m = drill(drill(xrev(P["inlet_seal"]), 6.6, -260, -240, 749.5, even(36, 5)), 9, -275, -255, 814.5, even(40, 4.5))
    e.add("Flexible inlet seal", m, mat="FABRIC", cover=True, explode=fwd, tol=3.0,
          note="Lets the engine move and grow while the plenum stays still, and stops enclosure air, which could carry leaked gas, from being drawn into the engine.")
    for o, r, n, d, x0, x1, nm in ((P["seal_ring_bell"], 749.5, 36, 6.6, -247, -240, "bellmouth side"), (P["seal_ring_wall"], 814.5, 40, 9, -267, -260, "plenum side")):
        seg = xrev(o, 89.8, 0.1)
        e.add(f"Seal clamp ring segment, {nm}", drill(seg, d, x0, x1, r, [t for t in even(n, 180 / n) if 0 < t < 90]), [Location((0, 0, 0), (90 * i, 0, 0)) for i in range(4)],
              mat="304L", explode=fwd)
    a = even(36, 5)
    e.caps(6, ring(a, 749.5, -241), 9, 8, explode=fwd)
    a = even(40, 4.5)
    e.std("WS-M8x26", "Weld stud M8 x 26 on the plenum aft wall", lambda: lite(stud(8, 26), 0.15, 1.05), ring(a, 814.5, -270), mat="A2-70", explode=fwd,
          note="Welded to the wall face, so the wall needs no holes and nothing can come loose on the air side.")
    e.std("W-M8", "Washer M8, ISO 7089", lambda: washer(8), ring(a, 814.5, -261), mat="8.8", explode=fwd)
    e.std("N-M8", "Hex nut M8, ISO 4032", lambda: hex_nut(8), ring(a, 814.5, -259.4), mat="8.8", explode=fwd)

    # guide vane ring
    ig = EX["igv"]
    n = R["lpc-igv"].count
    c = drill(xrev(P["igv_case"]), 9, -9, 5, 512, even(48, 3.75))
    c = drill(c, 9, 77, 91, 512, even(48, 3.75))
    c = bore(c, 13, 480, 505, 37.0, n)
    e.add("Inlet guide vane case", c, mat="17-4PH", cover=True, explode=ig, note="One-piece ring. It carries the bellmouth in front and, through the 33 vanes, the inner cone.")
    r = R["lpc-igv"]
    xm = f3(r.x_le + r.axial / 2)
    v = platform_vane(foil_args("lpc-igv", -1.5, 1.5, y_shift(r)), [shift(P["igv_vane_o"], -xm), shift(P["igv_vane_i"], -xm)], f3(360 / n * 0.997), (11.95, 484.0, 517.0, f3(37.0 - xm)))
    v = bore(v, 8, 346.0, 356.8, f3(37 - xm), [0])
    e.add("Inlet guide vane", v, spokes(n, 0, xm), mat="17-4PH", explode=ig, note="Fixed vane. Turns the air 12 degrees with the rotor so the first blades meet it at the right angle.")
    e.std("FN-M12", "Self-locking 12-point flange nut MJ12, A286, silver plated", lambda: lite(flange_nut(12), 0.15, 1.05), spokes(n, 499.52, 37.0), mat="A286", explode=ig)
    i = bore(xrev(P["igv_inner"]), 9, 330, 350, 37.0, n)
    i = cut(i, *[Solid.make_cylinder(3.0, 14).moved(cone_frame(-21.0, t, 14)) for t in even(24, 7.5)])
    e.add("Guide vane inner ring", i, mat="17-4PH", explode=ig, note="Bolted to the vane feet. Carries the inlet inner cone and the honeycomb of the front air seal.")
    e.caps(8, inward(spokes(n, 337.0, 37.0)), 9.5, 9.5, explode=ig)
    e.add("Front air seal honeycomb", xrev(P["igv_comb"]), mat="HONEYCOMB", explode=ig, note="The rotor teeth run 0.4 mm inside it.")
    e.bolts(8, ring(even(48, 3.75), 512, -20, back=True), 24, explode=fwd, nut_explode=ig)
    e.bolts(8, ring(even(48, 3.75), 512, 78, back=True), 24, explode=ig)

    # inner cone, in halves
    up, dn = (-1300, 0, 240), (-1300, 0, -240)
    for nm, st, ex in (("upper", UP, up), ("lower", DOWN, dn)):
        e.add(f"Inlet inner cone, {nm} half", cone_half(P["cone"], st, cone_places(st == UP)), mat="6061", cover=True, explode=ex,
              note="Take out the flush screws and this half lifts away, which opens up the high speed coupling.")
        e.add(f"Cone nose ring, {nm} half", cut(xrev(P["cone_nose"], 180, st), *[Solid.make_cylinder(3.0, 16).moved(cone_frame(-434.0, t, 16)) for x, t in cone_places(st == UP) if x < -430]),
              mat="6061", explode=ex)
        e.add(f"Cone nose face seal, {nm} half", xrev(P["cone_face_seal"], 180, st), mat="RUBBER", explode=ex, note="Presses on the end of the coupling tunnel so no unfiltered air gets past the joint.")
        pl = cone_places(st == UP)
        e.csk(6, 16, [cone_frame(x, t) for x, t in pl], explode=ex)
    for t, nm in ((90.0, "left"), (-90.0, "right")):
        k = xrev(P["cone_strip"], 7.0, t - 3.5)
        pl = [(x, a) for h in (True, False) for x, a in cone_places(h) if x in CONE_SCREWS and abs((a - t + 180) % 360 - 180) < 10]
        k = cut(k, *[Solid.make_cylinder(3.0, 16).moved(cone_frame(x, a, 16)) for x, a in pl])
        e.add(f"Cone joint strip, {nm} side", k, mat="6061", explode=dn, note="Backs the split line and holds the threads for the flush screws.")


# ================================================================ low pressure compressor, stationary parts
def split_flange(x0, x1, inner, outer, t, side):
    """Longitudinal joint flanges of one casing half between x0 and x1, t thick. inner and outer: edge radius at x0 and at x1."""
    pts = [(x0, inner[0]), (x1, inner[1]), (x1, outer[1]), (x0, outer[0])]
    f = extrude_poly(pts, t)
    m = Solid.extrude(polygon([(a, -b) for a, b in pts]), Vector(0, 0, t))
    s = [f, m]
    return s if side == UP else [q.moved(Location((0, 0, -t))) for q in s]


@cached
def lpc_case_half(outline, start, od, bolts_x, w, t, front, aft):
    """Half of the LP compressor case with its joint flanges and all bolt holes."""
    s = fuse(xrev(outline, 180, start), *split_flange(101, 557, (od[0] - 5, od[1] - 5), (od[0] + w, od[1] + w), t, start))
    up = start == UP
    s = drill(s, 9, 89, 103, 512, [a for a in front if upper(a) == up])
    s = drill(s, 9, 555, 569, 479.5, [a for a in aft if upper(a) == up])
    y = lambda x: od[0] + (od[1] - od[0]) * (x - 102) / 454 + 12.0
    return cut(s, *[Solid.make_cylinder(5.5, 2 * t + 4).moved(Location((x, q * y(x), -t - 2))) for x in bolts_x for q in (1, -1)])


def lpc_static(e):
    s = e.s
    s.say("Closing the low pressure compressor case. It is split along the sides, so the top half lifts off for inspection.")
    od = (f3(T(102) + 19), f3(T(556) + 19))
    bx = [f3(x) for x in np.linspace(124, 534, 10)]
    for nm, st, ex in (("upper", UP, L_UP), ("lower", DOWN, L_DN)):
        c = lpc_case_half(P["lpc_case"], st, od, bx, 21.0, 14.0, even(48, 3.75), even(48, 3.75))
        e.add(f"LP compressor case, {nm} half", c, mat="6061", cover=True, explode=ex, tol=1.2, note="Thick enough to hold a broken blade. The five vane rows slide into tee slots before the halves are bolted together.")
        for k in range(1, 6):
            e.add(f"LP rub strip segment, stage {k}, {nm} half", *arcs(P[f"lpc_rub{k}"], st), mat="6061", spec="Aluminium-silicon polyester abradable, sprayed", rho=1700, explode=ex, finish="babbitt",
                  note="Soft enough for a blade tip to cut a groove instead of breaking. Running gap 0.8 mm.")
    y = lambda x: od[0] + (od[1] - od[0]) * (x - 102) / 454 + 12.0
    e.bolts(10, [Location((x, q * y(x), 14)) for x in bx for q in (1, -1)], 28, explode=L_UP, nut_explode=L_DN)
    e.bolts(8, ring([a for a in even(48, 3.75) if upper(a)], 479.5, 556, back=True), 24, explode=L_UP)
    e.bolts(8, ring([a for a in even(48, 3.75) if not upper(a)], 479.5, 556, back=True), 24, explode=L_DN)
    for k in range(1, 6):
        r, d = R[f"lpc-s{k}"], LPS[k]
        xm = f3(r.x_le + r.axial / 2)
        a_up, a_dn = vane_angles(r.count)
        ang = f3(180 / len(a_up) * 0.996)
        v = platform_vane(foil_args(f"lpc-s{k}", -1.2, 1.2, y_shift(r)), [shift(P[f"lpc_so{k}"], -xm), shift(P[f"lpc_si{k}"], -xm)], ang)
        mat = "17-4PH" if k < 3 else "TI64"
        for nm, st, ex, aa in (("upper", UP, L_UP, a_up), ("lower", DOWN, L_DN, a_dn)):
            e.add(f"LP stator vane, stage {k}, {nm} half", v, spokes(aa, 0, xm), mat=mat, explode=ex,
                  note=f"{r.count} vanes in the row. The outer foot slides in the case, the inner foot carries the shroud." + ("" if r.count % 2 == 0 else " The halves hold unequal numbers on purpose."))
            e.add(f"LP inner shroud segment, stage {k}, {nm} half", *arcs(P[f"lpc_sh{k}"], st), mat="6061", explode=ex)
            e.add(f"LP seal honeycomb segment, stage {k}, {nm} half", *arcs(P[f"lpc_hc{k}"], st), mat="HONEYCOMB", explode=ex, note="Runs 0.4 mm from the teeth on the rotor, to stop air leaking back under the vanes.")


# ================================================================ low pressure compressor, rotor
J1, J2, J3 = 36, 40, 24                         # bolts: blisk to blisk, main LP joint, hub to stub shaft


def slot_angle(n, want):
    """Joint between two blades nearest the wanted angle: where the loading slot of a turned groove goes, so that both neighbours keep half their grip."""
    return 360.0 / n * (round(want * n / 360.0 - 0.5) + 0.5)


@cached
def drum(outline, drills, slots):
    """Turned drum with bolt circles and one loading slot per blade groove. slots: (x, lobe width, root length, skew tangent, r0, r1, angle)."""
    s = xrev(outline)
    for d in drills:
        s = drill(s, *d)
    cuts = []
    for x, w, l, k, r0, r1, a in slots:
        h, m = w / 2 + 0.15, l / 2 + 0.3
        p = extrude_poly([(-h, -m + k * h), (h, -m - k * h), (h, m - k * h), (-h, m + k * h)], r1 - r0).moved(Location((0, 0, r0)))
        cuts += [p.moved(q) for q in spokes([a], 0, x)]
    return cut(s, *cuts)


@cached
def drilled(outline, drills, radial=()):
    """Turned part with bolt circles. drills: (diameter, x0, x1, radius, count or angles); radial: (diameter, r0, r1, x, count or angles)."""
    s = xrev(outline)
    for d in drills:
        s = drill(s, *d)
    for d in radial:
        s = bore(s, *d)
    return s


def lpc_rotor(e):
    s = e.s
    s.say("Machining the first two compressor stages: disc and blades cut from a single titanium forging.")
    rot = dict(rotor="LP")
    for k, dr in ((1, [(11, 165, 174, 320, J1)]), (2, [(11, 172, 181, 320, J1), (11, 262, 271, 325, J2)])):
        r = R[f"lpc-r{k}"]
        b = blisk(P[f"blisk{k}"], foil_args(f"lpc-r{k}", -2.0, -0.8), r.count, f3(r.x_le + r.axial / 2), dr)
        e.add(f"LP stage {k} blisk, {r.count} blades", b, mat="TI64", explode=EX[f"blisk{k}"], **rot,
              note="New stage. One-piece bladed disc: no blade roots to wear, and 15 % lighter than separate blades. Teeth on the arms seal under the vanes.")
    h = drilled(P["lpc_hub"], [(11, 269, 281, 325, J2), (13.5, 401, 417, 126, J3)], [(20.0, 180, 240, 345.0, 12)])
    e.add("LP compressor hub", h, mat="TI64", explode=EX["hub"], **rot, note="New part. Takes the place of the fan disc: carries all five stages and drives them. The twelve holes vent the space behind it to the inlet.")
    sl = [(LPR[k]["xm"], 21.0, f3(2 * math.pi * (LPR[k]["rb"] - 7) / R[f"lpc-r{k}"].count), 0.0, LPR[k]["rb"] - 7.6, LPR[k]["rb"] + 1, slot_angle(R[f"lpc-r{k}"].count, 40.0 + 120 * (k - 3))) for k in (3, 4, 5)]
    d = drum(P["booster_drum"], [(11, 279, 288.5, 325, J2)], sl)
    e.add("Booster drum, stages 3 to 5", d, mat="TI64", explode=EX["drum"], **rot, note="Original engine part, re-used. Blade feet go in at one loading slot per row and slide round in turned dovetail grooves.")
    for k in (3, 4, 5):
        r = R[f"lpc-r{k}"]
        xm = f3(r.x_le + r.axial / 2)
        v = platform_vane(foil_args(f"lpc-r{k}", -1.5, -0.8), [shift(P[f"lpc_foot{k}"], -xm)], f3(360 / r.count * 0.996))
        e.add(f"LP rotor blade, stage {k}", v, spokes(r.count, 0, xm), mat="TI64", explode=EX["drum"], **rot, note=f"{r.count} per row. Tip runs 0.8 mm inside the rub strip.")
    e.bolts(10, ring(J1, 320, 165.5, back=True), 15, explode=(-775, 0, 0), nut_explode=(-740, 0, 0), **rot)
    e.bolts(10, ring(J2, 325, 262.5, back=True), 25, explode=(-690, 0, 0), nut_explode=(-590, 0, 0), **rot)


# ================================================================ low pressure stub shaft and its bearings
def ring_box(x0, x1, w, r0, r1):
    """Block in spoke coordinates: x along the shaft, w wide, r0 to r1."""
    return box(x0, x1, -w / 2, w / 2, r0, r1)


@cached
def pocketed(outline, x, n, r0, r1, ball=None, roller=None):
    """Bearing cage: round pockets for balls or slots for rollers (diameter, length)."""
    c = xrev(outline)
    t = Solid.make_cylinder(ball / 2, r1 - r0).moved(Location((0, 0, r0))) if ball else ring_box(-roller[1] / 2, roller[1] / 2, roller[0], r0, r1)
    return cut(c, *[t.moved(q) for q in spokes(n, 0, x)])


def bearing(e, k, label, note, ex, rotor):
    """Main shaft bearing with every ring, ball, roller and cage."""
    b = BRG[k]
    kw = dict(kind="buy")
    x, r = b["x"], b["pcd"] / 2
    if "l" in b:
        e.add(f"{label}, inner ring", xrev(P[k + "_ir"]), mat="M50", explode=ex, rotor=rotor, **kw)
        ro = Solid.make_cylinder(b["d"] / 2, b["l"]).moved(Location((0, 0, -b["l"] / 2)))
        e.add(f"{label}, roller", ro, ring(b["n"], r, x), mat="M50", explode=ex, note=f"{b['n']} rollers {b['d']:g} x {b['l']:g} mm.", rotor=rotor, **kw)
        cg = pocketed(P[k + "_cage"], x, b["n"], b["cage"][0] - 2, b["cage"][1] + 2, roller=(b["d"] + 0.4, b["l"] + 0.5))
    else:
        e.add(f"{label}, inner ring front half", xrev(P[k + "_ir1"]), mat="M50", explode=ex, rotor=rotor, note="Split so that a full set of balls and a one-piece cage can go in.", **kw)
        e.add(f"{label}, inner ring rear half", xrev(P[k + "_ir2"]), mat="M50", explode=ex, rotor=rotor, **kw)
        e.add(f"{label}, ball", Solid.make_sphere(b["d"] / 2, angle1=-90, angle2=90, angle3=360), ring(b["n"], r, x), mat="M50", explode=ex, note=f"{b['n']} balls of {b['d']:g} mm on a {b['pcd']:g} mm circle.",
              rotor=rotor, **kw)
        cg = pocketed(P[k + "_cage"], x, b["n"], b["cage"][0] - 2, b["cage"][1] + 2, ball=b["d"] + 0.7)
    e.add(f"{label}, cage", cg, mat="34CrNiMo6", explode=ex, rotor=rotor, note="Silver plated steel, rides on the inner ring.", **kw)
    e.add(f"{label}, outer ring", xrev(P[k + "_or"]), mat="M50", explode=ex, note=note, **kw)


@cached
def slotted_nut(outline, n, w, depth, r_out, x0, x1):
    """Ring nut with spanner slots in its outside."""
    s = xrev(outline)
    return cut(s, *[ring_box(x0, x1, w, r_out - depth, r_out + 5).moved(q) for q in spokes(n, 0, 0)])


@cached
def stub_details(outline, drills):
    """Stub shaft with its bolt holes, 46 internal spline teeth and eight slanted vent holes into the bore."""
    s = xrev(outline)
    tooth = yz_prism([(-1.59, 55.5), (1.59, 55.5), (2.4, 58.4), (-2.4, 58.4)], 655.1, 732.9)
    s = fuse(s, *[turn(tooth, t) for t in even(46)])
    for d in drills:
        s = drill(s, *d)
    v = Solid.make_cylinder(6.0, 58, Plane(origin=(656.4, 0, 87.2), z_dir=(-0.883, 0, -0.469)))
    return cut(s, *[turn(v, t) for t in even(8, 22.5)])


def lp_shaft(e):
    s = e.s
    s.say("Fitting the front shaft. It carries 25 megawatts from the turbine out to the gearbox.")
    rot = dict(rotor="LP")
    ex = EX["stub"]
    st = stub_details(P["stub"], [(26, -161, -131, HS["bc"] / 2, HS["bolts"]), (13.5, 385, 403, 126, J3), (6, -150, -130, 69, 6)])
    e.add("LP front stub shaft", st, mat="34CrNiMo6", explode=ex, **rot,
          note="Drive flange in front for the coupling, middle flange for the compressor hub, bearing seats behind, and an internal spline that takes the drive from the long turbine shaft.")
    e.add("Stub shaft bore plug", holes(xrev(P["stub_plug"]), ring(6, 69, -154, back=True), 6.6, 12, csk=12.2), mat="6061", explode=EX["plug"], **rot, note="Keeps oil vapour in the hollow shaft away from the coupling.")
    e.add("Bore plug O-ring", xrev(P["stub_oring"]), mat="FKM", explode=EX["plug"], **rot)
    e.csk(6, 16, ring(6, 69, -154, back=True), explode=EX["plug"], rotor="LP")
    v = drilled(P["vent_seal"], [(13.5, 415, 423, 126, J3)])
    e.add("Rotating air seal", v, mat="TI64", explode=EX["seal"], **rot, note="Four teeth on a 459 mm circle. They keep compressor exit pressure off the inner part of the hub, which sets the shaft's end load.")
    e.bolts(12, ring(J3, 126, 386, back=True), 35.5, mat="IN718", explode=(-950, 0, 0), nut_explode=(-560, 0, 0), **rot)
    bx = EX["brg"]
    e.add("Front seal runner", xrev(P["runner_f"]), mat="42CrMo4", spec="42CrMo4, hard faced with chromium carbide", explode=bx, **rot, note="Carbon rings ride on it. The fin behind throws oil back into the chamber.")
    bearing(e, "no1", "No. 1 bearing", "Holds the LP rotor's end load, 15 kN with the balance piston working.", bx, "LP")
    e.add("No. 1 bearing lock washer", xrev(P["lp_nut1_lock"]), mat="A286", explode=bx, **rot)
    e.add("No. 1 bearing nut", drill(slotted_nut(P["lp_nut1"], 8, 8.0, 4.0, 114.0, 632.0, 643.0), 5, 633, 643, 104.5, 6), mat="42CrMo4", explode=bx, **rot, note="Clamps seal runner and inner ring against the shaft shoulder. Carries the oil separator.")
    e.add("Oil separator", drill(bore(xrev(P["oil_separator"]), 9, 106, 116, 652.8, 18), 5.5, 641, 647, 104.5, 6), mat="17-4PH", explode=bx, **rot,
          note="Turns with the shaft. Oil mist is flung back while clean air passes inward through slanted holes into the hollow shaft and out at the rear of the engine.")
    e.caps(5, ring(6, 104.5, 646), 3.5, 8.5, explode=bx, rotor="LP")
    bearing(e, "no2", "No. 2 bearing", "Floats on a 0.1 mm oil film in its housing, which damps the shaft as it passes through its critical speeds.", bx, "LP")
    x2 = BRG["no2"]["w"] - 6.04
    e.add("No. 2 bearing damper piston ring", xrev(P["no2_piston_ring"], 359, 0.5), [Location(), Location((x2, 0, 0))], mat="GJS-400", kind="buy", explode=bx, note="Seals the ends of the 0.1 mm oil film round the outer ring.")
    e.add("No. 2 bearing lock washer", xrev(P["lp_nut2_lock"]), mat="A286", explode=bx, **rot)
    e.add("No. 2 bearing nut", slotted_nut(P["lp_nut2"], 8, 6.0, 3.0, 77.5, 701.0, 707.0), mat="42CrMo4", explode=bx, **rot)
    e.add("LP shaft coupling nut", slotted_nut(P["lp_coupling_nut"], 6, 10.0, 4.0, 61.0, 615.0, 623.0), mat="42CrMo4", explode=EX["lpnut"], **rot,
          note="Reached with a long wrench through the hollow shaft. Pulls the turbine shaft tight into the spline.")


# ================================================================ front frame
STRUT = dict(le=655.0, te=865.0, m=0.42)
STRUTS = even(12)


def strut_wire(tmax, le, te, m, tail, z=0.0):
    """Symmetrical strut section as a closed wire: rounded nose, straight blunt tail."""
    c = te - le
    half = lambda q: tmax / 2 * math.sqrt(max(0.0, 1 - ((m - q) / m) ** 2)) if q < m else tail / 2 + (tmax - tail) / 2 * (1 - ((q - m) / (1 - m)) ** 2)
    qs = (0.012, 0.05, 0.12, 0.24, 0.42, 0.62, 0.82, 1.0)
    up = [(le + c * q, half(q)) for q in qs]
    pts = [Vector(x, y, z) for x, y in up[::-1]] + [Vector(le, 0, z)] + [Vector(x, -y, z) for x, y in up]
    return Wire([Edge.make_spline(pts), Edge.make_line(pts[-1], pts[0])])


@cached
def strut_solid(keep, tmax, le, te, m, tail, r0, r1):
    s = Solid.extrude(Face(strut_wire(tmax, le, te, m, tail, r0)), Vector(0, 0, r1 - r0))
    return _single(s.intersect(xrev(keep, 30, -15)))


@cached
def strut_part(keep, core, tmax, wall, cuts, le, te, m, window=None):
    """Hollow strut with an even wall. core trims the inside, cuts are (diameter, x, r0, r1) drillings along the strut, window an
    outline (x, r) cut right through both sides."""
    s = strut_solid(keep, tmax, le, te, m, 3.0, 150.0, 560.0)
    c, tail, pts = te - le, 3.0, []
    for q in np.linspace(0.002, 0.97, 400):
        h = tmax / 2 * math.sqrt(1 - ((m - q) / m) ** 2) if q < m else tail / 2 + (tmax - tail) / 2 * (1 - ((q - m) / (1 - m)) ** 2)
        d = tmax / 2 * (m - q) / m**2 / max(1e-6, math.sqrt(1 - ((m - q) / m) ** 2)) if q < m else -(tmax - tail) * (q - m) / (1 - m) ** 2
        t = math.atan(d / c)
        x, y = le + c * q + wall * math.sin(t), h - wall * math.cos(t)          # inside surface, one wall thickness in, square to the skin
        if y > (1.6 if q > m else 0.4) and (not pts or x > pts[-1][0]):
            pts.append((x, y))
    pick = [pts[int(i)] for i in (len(pts) - 1) * np.array([0, 0.02, 0.07, 0.16, 0.3, 0.45, 0.65, 0.83, 1.0])]
    x0 = pick[0][0] - 0.35
    v = [Vector(x, y, 150.0) for x, y in pick[::-1]] + [Vector(x0, 0, 150.0)] + [Vector(x, -y, 150.0) for x, y in pick]
    w = Wire([Edge.make_spline(v), Edge.make_line(v[-1], v[0])])
    s = cut(s, _single(Solid.extrude(Face(w), Vector(0, 0, 420.0)).intersect(xrev(core, 30, -15))))
    for d, x, r0, r1 in cuts:
        s = cut(s, Solid.make_cylinder(d / 2, r1 - r0).moved(Location((x, 0, r0))))
    if window:
        s = cut(s, Solid.extrude(xface(window), Vector(0, 60, 0)).moved(Location((0, -30, 0))))
    return s


WINDOW = (704.0, 834.0)                         # bleed air windows in the struts, inside the ring: x, foot above the duct wall, top
WIN_FOOT, WIN_TOP, WIN_TOP_MOUNT = 13.0, 536.0, 494.0


def window(top, r=14.0):
    """Window outline with rounded corners. Its foot follows the duct wall."""
    x0, x1 = WINDOW
    pts = [np.array(q) for q in ((x0, T(x0) + WIN_FOOT), (x1, T(x1) + WIN_FOOT), (x1, top), (x0, top))]
    o = []
    for a, b, c in zip(pts[-1:] + pts[:-1], pts, pts[1:] + pts[:1]):
        u, v = (a - b) / np.linalg.norm(a - b), (c - b) / np.linalg.norm(c - b)
        half = math.acos(float(u @ v)) / 2
        k = (u + v) / np.linalg.norm(u + v)
        p, q = b + u * r / math.tan(half), b + v * r / math.tan(half)
        m = b + k * (r / math.sin(half) - r)
        o += [tuple(f3(t) for t in p), ("a", tuple(f3(t) for t in m), tuple(f3(t) for t in q))]
    return tuple(o)


THICK, THICK6 = 22.0, 54.0
DOORS = even(12, 15)


@cached
def hub_body(outer, core, keep, keep6, thick, thick6, drills, pipes):
    """Frame hub: gooseneck inner wall, hollow ring with ribs under the struts, flanges."""
    s = cut(xrev(outer), xrev(core))
    ribs = [_single(box(580, 724, y - 2.5, y + 2.5, 268, 380).intersect(xrev(core, 20, -10))) for y in (-9.5, 9.5)]
    s = fuse(s, *[turn(q, t) for t in STRUTS if t != 180 for q in ribs])
    st = strut_solid(keep, thick, 655.0, 865.0, 0.42, 3.0, 150.0, 560.0)
    s6 = strut_solid(keep6, thick6, 655.0, 865.0, 0.42, 3.0, 150.0, 560.0)
    s = cut(s, *[turn(s6 if t == 180 else st, t) for t in STRUTS])
    for d in drills:
        s = drill(s, *d)
    for t, x in pipes:
        s = bore(s, 10.4, 262.0, 276.0, x, [t])
    return s


@cached
def outer_wall(outline, keep, keep6, thick, thick6, door, drills):
    """Gooseneck outer wall with strut and bleed door openings."""
    s = xrev(outline)
    st = strut_solid(keep, thick, 655.0, 865.0, 0.42, 3.0, 150.0, 560.0)
    s6 = strut_solid(keep6, thick6, 655.0, 865.0, 0.42, 3.0, 150.0, 560.0)
    hole = xrev([(door[0] - 0.4, 380), (door[1] + 0.4, 380), (door[1] + 0.4, 470), (door[0] - 0.4, 470)], 2 * door[2] + 0.12, -door[2] - 0.06)
    s = cut(s, *[turn(s6 if t == 180 else st, t) for t in STRUTS], *[turn(hole, t) for t in DOORS])
    for d in drills:
        s = drill(s, *d)
    return s


TRUN_X, RDS_X = L.ENGINE["trunnion_x"], L.ENGINE["igb"]
PORT_X, PORTS = 731.0, (45.0, -45.0)            # bleed outlets on the frame ring
PORT = dict(bore=220.0, neck=230.0, od=286.0, bc=262.0, n=16, d=11.0)   # and their flanges
DOOR_HALF, DOOR_OPEN = 10.0, 38.0               # bleed doors: half their arc, opening angle
JETS = [67.5, 187.5, 307.5]                     # oil jets of the No. 1 bearing, between bars of the spring cage
VBV_DRIVE = (23.0, 203.0)                       # angles of the two bleed actuator shafts, clear of doors, struts and outlets
FITTINGS = dict(oil_front=(clock(4), 700.0), oil_igb=(clock(8), 700.0))


@cached
def ring_body(outline, ribs, trun_x, rds_x, port_x, ports, drives, fits, port):
    """Outer ring of the front frame with trunnion bosses, bleed outlets and the pad for the radial drive shaft."""
    cyl = lambda d, x, r0, r1, y=0.0: Solid.make_cylinder(d / 2, r1 - r0).moved(Location((x, y, r0)))
    add = [turn(cyl(130, trun_x, 505, 560), t) for t in (90, 270)] + [turn(cyl(132, rds_x, 510, 568), 180)]
    add += [turn(q, t) for t in ports for q in (cyl(port["neck"], port_x, 545, 607), cyl(port["od"], port_x, 606, 618))]
    add += [turn(cyl(44, 664.0, 544, 582), t) for t in drives] + [turn(cyl(34, x, 552.1, 570), t) for t, x in fits]
    for k in range(12):
        g0, g1 = (3.0 if 30 * q % 360 == 180 else 1.3 for q in (k, k + 1))
        add += [xrev(o, 30 - g0 - g1, 30 * k + g0) for o in ribs]
    s = fuse(xrev(outline), *add)
    cuts = [turn(cyl(80, trun_x, 510, 565), t) for t in (90, 270)]
    cuts += [turn(cyl(12, trun_x + 54 * math.cos(a), 530, 565, 54 * math.sin(a)), t) for t in (90, 270) for a in np.radians(np.arange(22.5, 360, 45))]
    cuts += [turn(cyl(68, rds_x, 531, 575), 180), turn(cyl(56, rds_x, 500, 540), 180)]
    cuts += [turn(cyl(8, rds_x + 50 * math.cos(a), 546, 575, 50 * math.sin(a)), 180) for a in np.radians(np.arange(30, 390, 60))]
    cuts += [turn(cyl(port["bore"], port_x, 505, 625), t) for t in ports]
    cuts += [turn(cyl(port["d"], port_x + port["bc"] / 2 * math.cos(a), 600, 625, port["bc"] / 2 * math.sin(a)), t) for t in ports for a in np.radians(np.array(even(port["n"], 180 / port["n"])))]
    cuts += [turn(cyl(28, 664.0, 538, 590), t) for t in drives] + [turn(cyl(16, x, 538, 575), t) for t, x in fits]
    return cut(s, *cuts)


def frame_parts(e):
    s = e.s
    s.say("Welding up the front frame: twelve hollow struts tie the bearings to the outer ring that hangs on the front mounts.")
    ex = EX["front"]
    k, k6 = P["strut_keep"], P["strut_keep6"]
    hub = hub_body(P["frame_hub"], P["frame_hub_core"], k, k6, THICK, THICK6, [(8, 567, 584, 281, 36), (11, 675, 689, 252, even(24, 7.5)), (9, 861, 875, 161, even(20, 9))], ((FITTINGS["oil_front"][0], 640.0), (FITTINGS["oil_igb"][0], 700.0)))
    e.add("Front frame hub", hub, mat="17-4PH", explode=ex, ease=0.4, note="Casting. Its outside is the inner wall of the gooseneck that carries the air down to the core; inside it is the front bearing chamber.")
    door = (*G.DOOR, DOOR_HALF)
    ow = outer_wall(P["frame_outer"], k, k6, THICK, THICK6, door, [(9, 567, 581, 479.5, even(48, 3.75)), (9, 882, 896, 341, even(48, 3.75))])
    e.add("Front frame outer wall", ow, mat="17-4PH", explode=ex, ease=0.4, cover=True, note="Outer wall of the gooseneck. The passage area stays even while the radius drops by 150 mm.")
    fits = tuple(FITTINGS.values())
    rg = ring_body(P["frame_ring"], [P["frame_rib1"], P["frame_rib2"]], TRUN_X, RDS_X, PORT_X, PORTS, VBV_DRIVE, fits, PORT)
    e.add("Front frame outer ring", rg, mat="17-4PH", explode=ex, ease=0.4, cover=True,
          note="Box ring, 1,120 mm across. The bosses at 3 and 9 o'clock take the front mount trunnions; the space inside collects the air let out by the bleed doors.")
    keep_core = lambda dr: G.GH.run(-6.5 + dr, 640, 868) + [(868, 570), (640, 570)]
    piped = [round(t[0]) for t in FITTINGS.values()]
    a = [t for t in STRUTS if t not in (90, 180, 270) and round(t) not in piped]
    plain = strut_part(k, keep_core(5.0), THICK, 3.5, (), STRUT["le"], STRUT["te"], STRUT["m"], window(WIN_TOP))
    e.add("Front frame strut with oil line", strut_part(k, keep_core(5.0), THICK, 3.5, ((11.0, 700.0, 270.0, 320.0),), STRUT["le"], STRUT["te"], STRUT["m"], window(WIN_TOP)), on_axis([float(t) for t in piped]),
          mat="17-4PH", explode=ex, note="Same strut, drilled at the foot for the oil supply tube, which is brazed in airtight.")
    e.add("Front frame strut", plain, on_axis(a), mat="17-4PH", explode=ex, note="Hollow, electron beam welded to hub, wall and ring. Bled air passes through the window on its way round to the outlets.")
    m = strut_part(k, keep_core(5.0), THICK, 3.5, (), STRUT["le"], STRUT["te"], STRUT["m"], window(WIN_TOP_MOUNT))
    m = cut(m, Solid.make_cylinder(65, 60).moved(Location((TRUN_X, 0, 505))))
    e.add("Front frame mount strut", m, on_axis([90.0, 270.0]), mat="17-4PH", explode=ex, note="Welded straight into the trunnion boss, so the engine's weight goes from the bearings to the mount in a straight line.")
    s6 = strut_part(k6, [(640, 200), (640, 570), (868, 570), (868, 200)], THICK6, 4.0, (), STRUT["le"], STRUT["te"], STRUT["m"])
    s6 = cut(s6, Solid.make_cylinder(66, 60).moved(Location((RDS_X, 0, 510))))
    e.add("Front frame drive strut, 6 o'clock", s6, on_axis([180.0]), mat="17-4PH", explode=ex, note="Wide enough for the radial drive shaft. Oil from the bearing chamber drains down round the shaft into the accessory gearbox.")


def arcs(o, start, n=3):
    """A half ring as n equal segments: the segment and its placements. start is that of the casing half."""
    a = 180.0 / n
    return xrev(o, a - 0.07, 0.035), on_axis([start + a * i for i in range(n)])


def on_axis(angles):
    """Placements that only turn a part about the engine axis."""
    return [Location((0, 0, 0), (t, 0, 0)) for t in angles]


# ================================================================ front bearing chamber
@cached
def spring_cage(outline, n, w, x0, x1, r0, r1, drills):
    """Bearing support ring hung on n bars, milled from one piece."""
    s = xrev(outline)
    rm = (r0 + r1) / 2
    slot = 2 * math.pi * rm / n - w
    c = 4.0
    t = extrude_poly([(x0, -slot / 2 + c), (x0 + c, -slot / 2), (x1 - c, -slot / 2), (x1, -slot / 2 + c), (x1, slot / 2 - c), (x1 - c, slot / 2), (x0 + c, slot / 2), (x0, slot / 2 - c)], r1 - r0 + 6).moved(Location((0, 0, r0 - 3)))
    s = cut(s, *[t.moved(q) for q in spokes(even(n, 180 / n), 0, 0)])
    for d in drills:
        s = drill(s, *d)
    return s


CAGE = dict(n=24, w=8.0, x0=584.0, x1=648.0, r0=172.5, r1=180.0)


def sump(e):
    s = e.s
    s.say("Building the front bearing chamber: bearing supports, carbon oil seals and air seals.")
    ex = EX["brg"]
    c = drilled(P["front_cover"], [(9, 561, 569, 281, 36), (6.6, 553, 560, 145, 18)])
    e.add("Bearing chamber front cover", c, mat="321H", explode=EX["cover"], note="Closes the oil space. The forward sleeve holds the fixed half of the air seal.")
    e.add("Air seal honeycomb", xrev(P["vent_comb"]), mat="HONEYCOMB", explode=EX["cover"])
    e.bolts(8, ring(36, 281, 562, back=True), 6, nut=False, embed=14, explode=(-480, 0, 0))
    h = drilled(P["carbon_f_housing"], [(6, 558, 566, 145, 18)])
    e.add("Front carbon seal housing", h, mat="17-4PH", explode=ex)
    e.caps(6, ring(18, 145, 554, back=True), 5, 5.5, explode=(-480, 0, 0))
    seg = lambda o: xrev(o, 119.7, 0.15)
    for nm, q in (("front", "carbon_f1"), ("rear", "carbon_f2")):
        e.add(f"Front carbon seal ring segment, {nm}", seg(P[q]), on_axis([0, 120, 240]), mat="GRAPHITE", kind="buy", explode=ex, note="Three carbon segments held on the runner by a garter spring. Sealing air at slightly higher pressure keeps the oil in.")
    e.add("Front carbon seal spacer", xrev(P["carbon_f_spacer"]), mat="17-4PH", explode=ex)
    e.add("Front carbon seal retaining ring", xrev(P["carbon_f_ring"]), mat="17-4PH", explode=ex)
    b = CAGE
    g = spring_cage(P["no1_spring_cage"], b["n"], b["w"], b["x0"], b["x1"], b["r0"], b["r1"], [(11, 659, 669, 252, even(24, 7.5))])
    e.add("No. 1 bearing spring cage", g, mat="34CrNiMo6", explode=ex,
          note="The bearing hangs on 24 slim bars. They set how stiffly the shaft is held, which puts its critical speeds well away from running speed.")
    e.add("No. 1 bearing oil film sleeve", bore(xrev(P["no1_damper"]), 10.5, 160, 180, 640, JETS), mat="17-4PH", explode=ex, note="Fixed sleeve 0.15 mm outside the spring cage ring. The oil squeezed between them damps shaft vibration.")
    e.add("No. 1 bearing outer ring nut", xrev(P["no1_ring_nut"]), mat="42CrMo4", explode=ex)
    n2 = drilled(P["no2_support"], [(11, 667, 677, 252, even(24, 7.5)), (46, 660, 710, 172, even(10, 18))])
    e.add("No. 2 bearing support", n2, mat="17-4PH", explode=ex, note="Ten windows let oil and air pass.")
    e.add("No. 2 bearing outer ring clip", xrev(P["no2_snap"], 350, 5), mat="A286", explode=ex)
    e.bolts(10, ring(even(24, 7.5), 252, 660, back=True), 28, explode=(-450, 0, 0), nut_explode=(-375, 0, 0))


# ================================================================ inlet gearbox and HP front bearings
# Spiral bevel pair: 53 teeth on the HP shaft, 28 on the radial shaft. Outer transverse module 3.5, face 20, long and short addendum.
BEVEL = dict(z1=53, z2=28, m=3.5, b=20.0, beta=35.0, alpha=23.96, ha=(2.0, 3.95), hf=(4.61, 2.66), shift=0.279, backlash=0.14)


@cached
def bevel_teeth(which, z1, z2, m, b, beta, alpha, ha, hf, x, backlash):
    """All teeth of one member about the local X axis, apex at the origin, phased to mesh along the pinion's angle zero."""
    k = which
    z, zo = (z1, z2)[k], (z2, z1)[k]
    d = math.atan(z / zo)
    re, al = m / 2 * math.hypot(z1, z2), math.radians(alpha)
    inv = lambda a: math.tan(a) - a
    tan = math.tan(math.radians(beta)) * (1 if k == 0 else -1)
    rm = re - b / 2
    wires = []
    for r in (re - b, rm, re):
        q = r / re
        rv = r * math.tan(d)
        rb = rv * math.cos(al)
        s = m * q * (math.pi / 2 + (-2 if k == 0 else 2) * x * math.tan(al)) - backlash
        p0 = tan * math.log(r / rm) / math.sin(d)
        er, ep = Vector(0, -math.sin(p0), math.cos(p0)), Vector(0, -math.cos(p0), -math.sin(p0))
        flank = []
        for h in np.linspace(-hf[k] * q - 0.5, ha[k] * q, 5):
            ry = max(rv + h, rb)
            t = (rv + h) * (s / 2 / rv + inv(al) - inv(math.acos(min(1.0, rb / ry))))
            flank.append((Vector(r * math.cos(d) - h * math.sin(d), 0, 0) + er * (r * math.sin(d) + h * math.cos(d)), t))
        a = [c - ep * t for c, t in flank]
        c = [c + ep * t for c, t in flank][::-1]
        wires.append(Wire([Edge.make_spline(a), Edge.make_line(a[-1], c[0]), Edge.make_spline(c), Edge.make_line(c[-1], a[0])]))
    t = Solid.loft(wires, True)
    off = 0.5 if k and z1 % 2 == 0 else 0.0                       # a gear tooth or gap at the bottom needs the opposite on the pinion
    return Compound(children=[turn(t, 360 / z * (i + off)) for i in range(z)])


@cached
def bevel_gearshaft(outline, bevel, apex):
    t = bevel_teeth(0, *bevel).moved(Location((apex, 0, 0)))
    return fuse(xrev(outline), *t.solids())


@cached
def bevel_pinion(outline, bevel):
    return fuse(xrev(outline), *bevel_teeth(1, *bevel).solids())


# Radial drive line. Local X runs down from the engine axis, local Z points aft (toward the mesh), so outlines are (distance down, radius).
RDL = Location(Plane(origin=(RDS_X, 0, 0), x_dir=(0, 0, -1), z_dir=(1, 0, 0)))
PINION = [(76.1, 7), (76.1, 37.7), (94.0, 46.6), (98.6, 44.1), (101, 34), (105, 28), (107, 28), (107, 22.5), (123, 22.5), (123, 20), (175.4, 20), (175.4, 19), (185, 19),
          (187, 17.5), (187, 13), (138, 13), (134, 7)]
RDS = [(142, 8.5), (142, 13), (189, 13), (194, 19), (524, 19), (525, 22.5), (531, 22.5), (531, 20), (548, 20), (549, 19), (688, 19), (690, 15), (720, 15), (720, 8.5), (684, 8.5),
       (676, 14), (204, 14), (196, 8.5)]
RDS_CASE = [(546.2, 28), (546.2, 34), (568, 34), (568, 64), (579, 64), (579, 38), (584, 30), (671, 30), (673, 32), (678, 32), (678, 29.6), (682, 29.6), (682, 32), (690, 32), (690, 26),
            (560, 26), (552, 28)]


def small_ball(bore_, od, w, n, d, x):
    """Bought-in ball bearing: rings about local X centred on x, and the balls."""
    rb, ro, rm = bore_ / 2, od / 2, (bore_ + od) / 4
    g = 0.52 * d
    sh = d * 0.28
    hx = math.sqrt(g * g - sh * sh)
    ir = [(x - w / 2, rb), (x + w / 2, rb), (x + w / 2, rm - sh), (x + hx, rm - sh), ("a", (x, rm - g), (x - hx, rm - sh)), (x - w / 2, rm - sh)]
    orr = [(x - w / 2, ro), (x + w / 2, ro), (x + w / 2, rm + sh), (x + hx, rm + sh), ("a", (x, rm + g), (x - hx, rm + sh)), (x - w / 2, rm + sh)]
    return [xrev(ir), xrev(orr)], [Solid.make_sphere(d / 2, angle1=-90, angle2=90, angle3=360)], ring(n, rm, x)


def small_roller(bore_, od, w, n, d, l, x):
    rb, ro, rm = bore_ / 2, od / 2, (bore_ + od) / 4
    ir = [(x - w / 2, rb), (x + w / 2, rb), (x + w / 2, rm - d * 0.3), (x + l / 2 + 0.1, rm - d * 0.3), (x + l / 2 + 0.1, rm - d / 2), (x - l / 2 - 0.1, rm - d / 2), (x - l / 2 - 0.1, rm - d * 0.3), (x - w / 2, rm - d * 0.3)]
    orr = [(x - w / 2, ro), (x + w / 2, ro), (x + w / 2, rm + d / 2 + 0.02), (x - w / 2, rm + d / 2 + 0.02)]
    return [xrev(ir), xrev(orr)], [Solid.make_cylinder(d / 2, l).moved(Location((0, 0, -l / 2)))], ring(n, rm, x)


@cached
def igb_body(outline, x, drills):
    """Inlet gearbox housing: bearing ring with a boss below it for the radial pinion."""
    c = lambda r, a, b: Solid.make_cylinder(r, b - a, Plane(origin=(x, 0, -a), x_dir=(1, 0, 0), z_dir=(0, 0, -1)))
    s = fuse(xrev(outline), c(46, 104, 176), box(x + 20, 856, -15, 15, -176, -126))
    s = cut(s, c(37.5, 100, 123.2), c(33, 120, 161), c(34, 159.8, 180), *[c(2.5, 164, 178).moved(Location((40.5 * math.cos(a), 40.5 * math.sin(a), 0))) for a in np.radians(np.arange(30, 390, 60))])
    for d in drills:
        s = drill(s, *d)
    return s


def igb(e):
    s = e.s
    s.say("Cutting the bevel gears that turn the oil and fuel pumps off the core shaft, 53 teeth driving 28.")
    hp, ex, fr = dict(rotor="HP"), EX["igb"], (-335, 0, 0)
    bv = tuple(BEVEL[k] for k in ("z1", "z2", "m", "b", "beta", "alpha", "ha", "hf", "shift", "backlash"))
    g = bevel_gearshaft(P["gearshaft"], bv, RDS_X)
    e.add("HP bevel gearshaft, 53 teeth", g, mat="18CrNiMo7-6", explode=ex, **hp, note="Spiral bevel gear in one piece with the shaft that carries No. 3 bearing. The compressor's front shaft plugs into it, so the core comes out as a unit.")
    bearing(e, "no3b", "No. 3 ball bearing", "Holds the HP rotor lengthways.", ex, "HP")
    e.add("No. 3 bearing spacer", xrev(P["hp_spacer"]), mat="42CrMo4", explode=ex, **hp)
    bearing(e, "no3r", "No. 3 roller bearing", "Carries the front of the HP rotor. Lets it grow lengthways when hot.", ex, "HP")
    e.add("No. 3 roller bearing clip", xrev(P["no3r_snap"], 350, 5), mat="A286", explode=ex)
    e.add("Rear seal runner", xrev(P["runner_a"]), mat="42CrMo4", spec="42CrMo4, hard faced with chromium carbide", explode=ex, **hp)
    e.add("No. 3 bearing lock washer", xrev(P["hp_nut_lock"]), mat="A286", explode=ex, **hp)
    e.add("No. 3 bearing nut", slotted_nut(P["hp_nut_brg"], 8, 7.0, 3.5, 87.0, 903.0, 908.0), mat="42CrMo4", explode=ex, **hp)
    e.add("HP coupling nut", slotted_nut(P["hp_coupling_nut"], 8, 6.0, 3.0, 70.2, 803.0, 807.0), mat="42CrMo4", explode=(-372, 0, 0), **hp, note="Draws the compressor front shaft into the gearshaft. Reached from the front once the LP shaft is out.")
    h = igb_body(P["igb_ring"], RDS_X, [(9, 848, 863, 161, even(20, 9))])
    e.add("Inlet gearbox housing", h, mat="17-4PH", explode=fr, note="Holds No. 3 bearing and the radial pinion in line. Goes in from the front.")
    a = drilled(P["aft_seal_support"], [(9, 873, 881, 161, even(20, 9))])
    e.add("Rear carbon seal support", a, mat="17-4PH", explode=EX["aftseal"])
    seg = lambda o: xrev(o, 119.7, 0.15)
    for nm, q in (("front", "carbon_a1"), ("rear", "carbon_a2")):
        e.add(f"Rear carbon seal ring segment, {nm}", seg(P[q]), on_axis([0, 120, 240]), mat="GRAPHITE", kind="buy", explode=EX["aftseal"])
    e.add("Rear carbon seal spacer", xrev(P["carbon_a_spacer"]), mat="17-4PH", explode=EX["aftseal"])
    e.add("Rear carbon seal retaining ring", xrev(P["carbon_a_ring"]), mat="17-4PH", explode=EX["aftseal"])
    e.add("Core shaft air seal honeycomb", xrev(P["hp_lab_land"]), mat="HONEYCOMB", explode=EX["aftseal"], note="Three teeth on the shaft run 0.35 mm inside it.")
    e.bolts(8, ring(even(20, 9), 161, 880), 26, explode=(-235, 0, 0), nut_explode=(-362, 0, 0))

    # radial line
    dn = (-335, 0, -160)
    at = lambda q=None: RDL if q is None else [RDL * i for i in q]
    p = bevel_pinion(PINION, bv)
    e.add("Radial bevel pinion, 28 teeth", p, at(), mat="18CrNiMo7-6", explode=dn, note="Turns the drive from along the engine to straight down.")
    for nm, (rings, el, pl), what in (("Pinion ball bearing", small_ball(45, 75, 16, 13, 8.7, 115.0), "ball"), ("Pinion roller bearing", small_roller(40, 68, 15, 16, 7.5, 9.0, 167.4), "roller"),
                                      ("Radial shaft bearing", small_ball(40, 68, 15, 12, 7.9, 538.6), "ball")):
        x_ = (-390, 0, -420) if nm[0] == "R" else dn
        e.add(f"{nm}, rings", rings, at(), mat="M50", kind="buy", explode=x_, note="Halfway support. It keeps the long thin shaft from whirling." if nm[0] == "R" else "")
        e.add(f"{nm}, {what}", el[0], at(pl), mat="M50", kind="buy", explode=x_)
    e.add("Pinion bearing spacer", xrev([(123, 20), (159.9, 20), (159.9, 24), (123, 24)]), at(), mat="42CrMo4", explode=dn)
    e.add("Pinion nut", slotted_nut([(176.4, 19), (184.4, 19), (184.4, 27), (176.4, 27)], 6, 5.0, 2.5, 27.0, 181.0, 185.0), at(), mat="42CrMo4", explode=dn)
    e.add("Pinion lock washer", xrev([(174.9, 20), (176.4, 20), (176.4, 27), (174.9, 27)]), at(), mat="A286", explode=dn)
    k = xrev([(176, 30.5), (180, 30.5), (180, 45.5), (176, 45.5)])
    six = even(6, 30)
    k = drill(k, 5.5, 175, 181, 40.5, six)
    e.add("Pinion bearing retaining plate", k, at(), mat="17-4PH", explode=dn)
    e.std("SHCS-M5x12", "Socket head cap screw M5 x 12, A286, lockwired", lambda: lite(cap_screw(5, 12), 0.15, 1.05), at(ring(six, 40.5, 180)), mat="A286", explode=dn)
    dn = (-390, 0, -420)
    e.add("Radial drive shaft", xrev(RDS), at(), mat="34CrNiMo6", explode=dn, note="Splined at both ends. The lower end drops into the accessory gearbox at 1,230 mm above the concrete.")
    e.add("Radial shaft bearing clip", xrev([(546.2, 20), (547.8, 20), (547.8, 23.5), (546.2, 23.5)], 340, 10), at(), mat="A286", explode=dn)
    c = drill(xrev(RDS_CASE), 9, 567, 580, 50, even(6, 30))
    e.add("Radial shaft housing", c, at(), mat="17-4PH", explode=(-390, 0, -520), note="Guards the shaft and brings the drained oil down with it. The groove takes an O-ring for the accessory gearbox.")
    e.add("Radial shaft housing O-ring", xrev([(678.4, 29.6), (681.6, 29.6), (681.6, 32), (678.4, 32)]), at(), mat="FKM", explode=(-390, 0, -520))
    e.bolts(8, [RDL * q for q in ring(even(6, 30), 50, 579)], 11, nut=False, embed=14, explode=(-390, 0, -600))


# ================================================================ high pressure compressor rotor
def dove_pts(k, play=0.0):
    """Dovetail outline (across, radius) of an axially loaded blade root; with play it is the matching slot."""
    d = DOVE[k]
    n, b = d["wn"] / 2, d["wb"] / 2
    r0, r1, r2, r3 = d["r"]
    s = (r0 - r1) / (b - n)
    if play:
        q = [(n + play, d["rim"] + 6), (n + play, r0 - play * s), (b + play, r1 - play * s), (b + play, r2 - 0.4), (b - 1.6, d["slot"])]
    else:
        q = [(n, 240.0), (n, r0), (b, r1), (b, r2), (b - 1.8, r3)]
    return q + [(-y, r) for y, r in q[::-1]]


def yz_prism(pts, x0, x1):
    """Outline (across, radius) at the top of the engine, run along x from x0 to x1."""
    f = Face(Wire.make_polygon([Vector(x0, y, r) for y, r in pts], close=True))
    return Solid.extrude(f, Vector(x1 - x0, 0, 0))


@cached
def slotted(outline, slots, drills, radial=()):
    """Turned disc or spool with broached dovetail slots. slots: (points, x0, x1, count)."""
    s = xrev(outline)
    for pts, x0, x1, n in slots:
        t = yz_prism(pts, x0, x1)
        s = cut(s, *[turn(t, a) for a in even(n)])
    for d in drills:
        s = drill(s, *d)
    for d in radial:
        s = bore(s, *d)
    return s


@cached
def dove_blade(args, plat, plat_under, root, x0, x1, xm, angle):
    """Blade with an axial dovetail root: airfoil, platform and shank in one piece, in row coordinates (x from mid chord)."""
    r = yz_prism(root, x0 - xm, x1 - xm)
    r = _single(r.intersect(xrev(plat_under, 20, -10)))
    return fuse(foil(*args), xrev(plat, angle, -angle / 2), r)


@cached
def groove_blade(args, plat, root, angle, skew, pitch):
    """Blade whose root sits in a turned groove. Platform and root ends are cut at the skew angle, in step with the blade."""
    s = math.tan(math.radians(skew))

    def wedge(o, w):
        xs = [q[0] for q in o]
        a, b = min(xs) - 1, max(xs) + 1
        lo, hi = min(q[1] for q in o) - 2, max(q[1] for q in o) + 2
        p = extrude_poly([(a, -w / 2 - s * a), (b, -w / 2 - s * b), (b, w / 2 - s * b), (a, w / 2 - s * a)], hi - lo).moved(Location((0, 0, lo)))
        return _single(xrev(o, angle, -angle / 2).intersect(p))
    return fuse(foil(*args), wedge(plat, pitch[0]), wedge(root, pitch[1]))


SKEW = {4: 22.0, 5: 26.0, 6: 29.0, 7: 32.0, 8: 34.0, 9: 36.0}
JM, JR = 36, 36                                  # bolts at the stage 3 joint and at the rear flange
HOT = dict(rotor=12.0, case=12.0)                # flange thicknesses of the mating parts in the hot half


def hp_rotor(e):
    s = e.s
    s.say("Building the core compressor rotor: nine rows of blades that squeeze the air twelvefold at 14,200 rpm.")
    hp = dict(rotor="HP")
    ex = dict(shaft=EX["shaft"], spool=EX["spool"], disc=EX["disc3"], drum=EX["hpdrum"])
    f = drilled(P["front_shaft"], [(11, 1112, 1124, G.BOLT3, JM)], [(12.0, 78, 125, 1000.0, 12)])
    e.add("HP compressor front shaft", f, mat="TI64", explode=ex["shaft"], **hp, note="Trumpet shaped, so it is stiff and light. The holes feed booster air into the rotor bore to cool the discs.")
    sl = lambda k: (dove_pts(k, 0.12), DOVE[k]["x"][0] - 0.05, DOVE[k]["x"][1] + 0.05, R[f"hpc-r{k}"].count)
    sp = slotted(P["spool12"], [sl(1), sl(2)], [(11, 1122, 1132, G.BOLT3, JM)])
    e.add("HP spool, stages 1 and 2", sp, mat="TI17", explode=ex["spool"], **hp, note="Two discs in one forging, with slots for 41 and 50 blades.")
    d3 = slotted(P["disc3"], [sl(3)], [(11, 1130, 1148, G.BOLT3, JM)])
    e.add("HP disc, stage 3", d3, mat="TI17", explode=ex["disc"], **hp, note="The main rotor joint runs through its web: one ring of bolts holds shaft, spool, disc and drum together.")
    sl = []
    for k in range(4, 10):
        n, w, dp = GROOVE[k]
        rb, m = HPG[k]["rb"], R[f"hpc-r{k}"].count
        sl.append((HPG[k]["xm"], w, f3(2 * math.pi / m * (rb - dp) - 0.6), f3(math.tan(math.radians(SKEW[k]))), f3(rb - 0.18 * dp - (w - n) / 2 - 0.4), rb + 1, slot_angle(m, 40.0 + 120 * k)))
    dr = drum(P["drum"], [(11, 1146, 1156, G.BOLT3, JM), (11, 1387, 1401, 196, JR)], sl)
    e.add("HP drum, stages 4 to 9", dr, mat="IN718", explode=ex["drum"], **hp, note="Six discs inertia-welded into one drum. Blade roots go in at one loading slot per row, slide round, then shift half a pitch so no root sits at the slot. Heavy bores carry the pull of the rims.")
    for k in range(1, 10):
        r = R[f"hpc-r{k}"]
        xm = f3(r.x_le + r.axial / 2)
        a, b = HPR[k]
        gap = 0.5 if k < 5 else 0.45
        g = ex["spool"] if k < 3 else ex["disc"] if k == 3 else ex["drum"]
        if k < 4:
            x0, x1 = DOVE[k]["x"]
            plat = shift(G.band(H, a, b, -3.0), -xm)
            under = shift(G.follow(H, a - 1, b + 1, -1.2) + [(b + 1, 150), (a - 1, 150)], -xm)
            bl = dove_blade(foil_args(f"hpc-r{k}", -1.2, -gap), plat, under, dove_pts(k), x0 + 0.1, x1 - 0.1, xm, f3(360 / r.count * 0.994))
            nt = "Its dovetail root slides in from the front and is held by a ring on each side."
        else:
            n, w, dp = GROOVE[k]
            rb = HPG[k]["rb"]
            o = shift(P[f"hpc_foot{k}"], -xm)
            m = len(G.follow(H, a, b))
            plat = o[:m] + [(o[m - 1][0], rb), (o[0][0], rb)]
            root = [(f3(G.HPG[k]["xm"] - xm - n / 2 + 0.08), f3(rb + 0.6)), *shift(G.groove(HPG[k]["xm"], rb, n, w, dp, 0.08), -xm)[1:-1], (f3(HPG[k]["xm"] - xm + n / 2 - 0.08), f3(rb + 0.6))]
            pr = 2 * math.pi / r.count
            bl = groove_blade(foil_args(f"hpc-r{k}", -1.0, -gap), plat, root, 40.0, SKEW[k], (f3(pr * rb - 0.12), f3(pr * (rb - dp) - 0.6)))
            nt = "Goes in at the loading slot and slides round the drum groove."
        e.add(f"HP rotor blade, stage {k}", bl, spokes(r.count, 0, xm), mat="TI64" if k < 4 else "IN718", explode=g, **hp,
              note=f"{r.count} per row. Tip runs {gap:g} mm inside the rub land. {nt}")
        if k < 4:
            for q, nm in (("f", "front"), ("a", "rear")):
                e.add(f"HP blade retaining ring, stage {k} {nm}", xrev(P[f"ret{k}{q}"], 358.6, 0.7), mat="IN718", explode=g, **hp, note="Split spring ring in a hooked groove. Stops the blades sliding out of their slots.")
    e.bolts(10, ring(JM, G.BOLT3, 1115, back=True), 40, mat="IN718", explode=(-105, 0, 0), nut_explode=(14, 0, 0), **hp)
    e.bolts(10, ring(JR, 196, 1388, back=True), 12 + HOT["rotor"], mat="IN718", washer=True, explode=(10, 0, 0), nut_explode=(460, 0, 0), **hp)


# ================================================================ high pressure compressor cases
SPL_F = [((906, 1094), (299.0, 288.5), 317.0, 307.5, (958.0, 980.0, 1003.0, 1062.0, 1083.0)), ((1094, 1262), (284.5, 284.5), 304.0, 296.5, (1129.0, 1146.0, 1190.0, 1207.0, 1225.0)),
         ((1262, 1367), (340.0, 340.0), 366.0, 355.0, (1274.0, 1300.0, 1326.0, 1352.0))]     # x range, inner edge at both ends, outer edge, bolt line, bolt x
SPL_R = [((1291, 1391), (283.0, 283.0), 308.0, 298.0, (1304.0, 1330.0, 1356.0))]
PORTS5, PORT5_X = (25.0, 65.0, 205.0, 245.0), 1322.0                                # fifth stage bleed outlets
SCOPE_T = {}                                                                       # borescope port angles by stage, filled below


def _scope_angle(n, want=clock(5)):
    """Gap between two vanes of the lower half nearest the wanted angle."""
    lo = vane_angles(n)[1]
    g = [(a + b) / 2 for a, b in zip(lo, lo[1:])]
    return min(g, key=lambda t: abs(t - want))


for _k in (4, 6, 7, 8):                                                            # rear ports sit midway between two bleed outlets, room for a wrench
    SCOPE_T[_k] = f3(_scope_angle(R[f"hpc-s{_k}"].count, clock(5) if _k == 4 else 225.0))
for _k in (1, 2):
    SCOPE_T[_k] = f3(_scope_angle(R[f"hpc-s{_k}"].count))
SCOPE_D = {1: 9.0, 2: 8.0, 4: 8.0, 6: 7.0, 7: 6.5, 8: 6.5}


def vsv_angles(k):
    return vane_angles(R["hpc-igv" if k == 0 else f"hpc-s{k}"].count)


@cached
def hpc_front_half(outline, start, splits, t, rows, bleed, ports, scopes, drills, vert):
    """Half of the front compressor case. rows: vane spindle data; bleed: fifth stage holes; ports: manifold outlets; scopes: inspection holes."""
    up = start == UP
    s = xrev(outline, 180, start)
    add = []
    for (x0, x1), yi, y1, yb, xs in splits:
        add += split_flange(x0, x1, yi, (y1, y1), t, start)
    for a in ports:
        if upper(a) == up:
            add += [Solid.make_cylinder(37, 46).moved(q) for q in spokes([a], 341, PORT5_X)] + [Solid.make_cylinder(55, 10).moved(q) for q in spokes([a], 386, PORT5_X)]
    for x, d, r0, r1, a in scopes:
        if upper(a) == up:
            add += [Solid.make_cylinder(d, r1 - r0).moved(q) for q in spokes([a], r0, x)]
    for x, a, r0, w, r1 in vert:                                                   # pads for the vane drive brackets
        if upper(a) == up:
            add += [box(x - 13, x + 13, -w, w, r0, r1).moved(q) for q in spokes([a], 0, 0)]
    s = fuse(s, *add)
    cuts = []
    for x, btn, floor, hole, top, a_up, a_dn in rows:
        big = Solid.make_cylinder(btn / 2 + 0.2, 60).moved(Location((0, 0, floor - 60)))
        sm = Solid.make_cylinder(hole / 2, 70).moved(Location((0, 0, floor - 20)))
        cuts += [c.moved(q) for q in spokes(a_up if up else a_dn, 0, x) for c in (big, sm)]
    x, d, a_up, a_dn = bleed
    cuts += [Solid.make_cylinder(d / 2, 40).moved(q) for q in spokes(a_up if up else a_dn, 262, x)]
    for a in ports:
        if upper(a) == up:
            cuts += [Solid.make_cylinder(30, 80).moved(q) for q in spokes([a], 325, PORT5_X)]
            for b in np.radians(np.arange(30, 390, 60)):
                cuts += [Solid.make_cylinder(4.5, 20).moved(q * Location((45 * math.cos(b), 45 * math.sin(b), 0))) for q in spokes([a], 382, PORT5_X)]
    for x, d, r0, r1, a in scopes:
        if upper(a) == up:
            cuts += [Solid.make_cylinder(d / 2, r1 - 250).moved(q) for q in spokes([a], 252, x)]
    for x, a, r0, w, r1 in vert:
        if upper(a) == up:
            cuts += [Solid.make_cylinder(3, 16).moved(q * Location((dx, dy, r1 - 14))) for q in spokes([a], 0, x) for dx in (-7, 7) for dy in (-w + 7, w - 7)]
    for _, _, y1, yb, xs in splits:
        cuts += [Solid.make_cylinder(4.5, 2 * t + 4).moved(Location((q, m * yb, -t - 2))) for q in xs for m in (1, -1)]
    s = cut(s, *cuts)
    for d, x0, x1, r, a in drills:
        s = drill(s, d, x0, x1, r, [q for q in a if upper(q) == up or abs(abs((q + 180) % 360 - 180) - 90) < 1e-6])
    for x, d, r0, r1, a in scopes:                  # again, one at a time: in one big cut the kernel has been seen to skip a hole
        if upper(a) == up:
            s = cut(s, Solid.make_cylinder(d / 2, r1 - r0 + 24).moved(spokes([a], r0 - 14, x)[0]))
    return s


@cached
def hpc_rear_half(outline, start, splits, t, scopes, drills):
    up = start == UP
    s = xrev(outline, 180, start)
    add = []
    for (x0, x1), yi, y1, yb, xs in splits:
        add += split_flange(x0, x1, yi, (y1, y1), t, start)
    s = fuse(s, *add)
    cuts = [Solid.make_cylinder(4.5, 2 * t + 4).moved(Location((q, m * yb, -t - 2))) for _, _, y1, yb, xs in splits for q in xs for m in (1, -1)]
    for x, d, a in scopes:
        if upper(a) == up:
            cuts += [Solid.make_cylinder(d / 2, 50).moved(q) for q in spokes([a], 252, x)]
    s = cut(s, *cuts)
    for d, x0, x1, r, a in drills:
        s = drill(s, d, x0, x1, r, [q for q in a if upper(q) == up or abs(abs((q + 180) % 360 - 180) - 90) < 1e-6])
    return s


TS_T = {"upper": clock(2), "lower": clock(8)}                                       # torque shaft positions
TS_R, TS_BRG = 415.0, (996.0, 1226.0)
VSV_TL = {0: 5.0, 1: 4.5, 2: 4.0, 3: 3.5}                                           # lever thickness


def hpc_case(e):
    s = e.s
    s.say("Closing the core compressor case. The rear half of it is double walled, and the space between the walls collects cooling air.")
    rows = []
    for k in range(4):
        v = VSV[k]
        u, d = vsv_angles(k)
        rows.append((v["x"], v["btn"], f3(T(v["x"]) + v["dep"]), v["sp"] + 3.05, v["top"], u, d))
    n5 = R["hpc-s5"].count
    gaps = lambda a: [f3((p + q) / 2) for p, q in zip(a, a[1:])]
    u5, d5 = vane_angles(n5)
    x5 = HPS[5]["xm"]
    sc = [(VSV[k]["x"], SCOPE_D[k], VSV[k]["top"] - 6, VSV[k]["top"], SCOPE_T[k]) for k in (1, 2)] + [(HPS[4]["xm"], SCOPE_D[4], 284.0, 300.0, SCOPE_T[4])]
    sc += [(HPS[k]["xm"], SCOPE_D[k] + 5, 341.0, 354.0, SCOPE_T[k]) for k in (6, 7, 8)]
    pads = [(x, a, 294.5 if x < 1100 else 282.5, 26.0, 303.0 if x < 1100 else 297.0) for a in TS_T.values() for x in TS_BRG]
    pads += [(1276.0, f3(a + math.degrees(math.atan2(-ANCHOR[0], ANCHOR[1]))), 340.0, 26.0, 352.0) for a in TS_T.values()]
    dr = [(9, 894, 908, 341, even(48, 3.75)), (9, 1379, 1391, 360, even(60, 3.0))]
    for nm, st, ex in (("upper", UP, E_UP), ("lower", DOWN, E_DN)):
        c = hpc_front_half(P["hpc_case_f"], st, SPL_F, 13.0, rows, (x5, 7.0, gaps(u5), gaps(d5)), PORTS5, sc, dr, pads)
        e.add(f"HP compressor case, {nm} half", c, mat="A286", cover=True, explode=ex, tol=1.2, ang=1.25,
              note="The bosses hold the spindles of the turning vanes. The rear part is the outer wall of the fifth stage bleed manifold, with two outlets in each half.")
        r = hpc_rear_half(P["hpc_case_r"], st, SPL_R, 11.0, [(HPS[k]["xm"], SCOPE_D[k], SCOPE_T[k]) for k in (6, 7, 8)], [(9, 1389, 1401, 360, even(60, 3.0))])
        e.add(f"HP compressor rear inner case, {nm} half", r, mat="IN718", explode=tuple(0.62 * q for q in ex),
              note="Carries vane rows 6 to 9. Hung from the rear flange with a sliding fit in front, so it can grow with heat without bending the outer case.")
        for k in range(1, 10):
            e.add(f"HP rub land segment, stage {k}, {nm} half", *arcs(P[f"hpc_rub{k}"], st), mat="IN718", spec="Nickel graphite abradable, sprayed", rho=4500, finish="babbitt",
                  explode=ex if k < 6 else tuple(0.62 * q for q in ex))
    for _, _, y1, yb, xs in SPL_F:
        e.bolts(8, [Location((x, m * yb, 13)) for x in xs for m in (1, -1)], 26, explode=E_UP, nut_explode=E_DN)
    for _, _, y1, yb, xs in SPL_R:
        e.bolts(8, [Location((x, m * yb, 11)) for x in xs for m in (1, -1)], 22, mat="IN718", explode=(0, 0, 480), nut_explode=(0, 0, -480))
    for half, ex in ((True, E_UP), (False, E_DN)):
        a = [t for t in even(48, 3.75) if upper(t) == half]
        e.bolts(8, ring(a, 341, 907), 24, explode=ex)
    a = even(60, 3.0)                      # half a pitch round, so no bolt lands on the case split line
    e.bolts(8, ring(a, 360, 1380, back=True), 20 + HOT["case"], washer=True, explode=(-60, 0, 0), nut_explode=(520, 0, 0))
    for k in (1, 2, 4, 6, 7, 8):
        d = SCOPE_D[k]
        top = VSV[k]["top"] if k < 3 else 300.0 if k == 4 else 354.0
        tip = f3(T(HPS[k]["xm"] if k > 3 else VSV[k]["x"]) + 0.3)
        hx = {6.5: 13, 7.0: 13, 8.0: 13, 9.0: 16}[d]
        shank = d + 5 if k > 4 else d
        if k < 3:                                                                  # slim, with its head above the vane levers
            hb = {1: 336.0, 2: 330.0}[k]
            b = fuse(_hex_prism(hx, 9.0).moved(Location((0, 0, hb))), Solid.make_cylinder(d / 2, hb + 1 - tip).moved(Location((0, 0, tip))))
        else:
            b = fuse(_hex_prism(hx, 9.0).moved(Location((0, 0, top + 1.5))), Solid.make_cylinder(hx * 0.62, 1.5).moved(Location((0, 0, top))), Solid.make_cylinder(shank / 2, 22 if k > 4 else 1.0).moved(Location((0, 0, top - (22 if k > 4 else 1.0)))),
                     Solid.make_cylinder(d / 2 - (0.15 if k > 4 else 0.0), top - tip).moved(Location((0, 0, tip))))
        e.add(f"Borescope plug, stage {k}", b, spokes([SCOPE_T[k]], 0, VSV[k]["x"] if k < 3 else HPS[k]["xm"]), mat="A286", explode=(0, 0, -900),
              note="Undo it to look at the blades in front and behind with a borescope. Turn the rotor by hand and every blade passes the hole.")


def _hex_prism(af, h):
    r = af / math.sqrt(3)
    return extrude_poly([(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)], h)


# ================================================================ fixed core vanes, stages 4 to 9
def hpc_fixed(e):
    e.s.say("Sliding in the fixed core vanes, 763 of them, each with its own foot at both ends.")
    for k in range(4, 10):
        r, d = R[f"hpc-s{k}"], HPS[k]
        xm = f3(r.x_le + r.axial / 2)
        a_up, a_dn = vane_angles(r.count)
        pitch = 180 / len(a_up)
        dy = y_shift(r)
        v = platform_vane(foil_args(f"hpc-s{k}", -1.0, 1.0, dy), [shift(P[f"hpc_so{k}"], -xm), shift(P[f"hpc_si{k}"], -xm)], f3(pitch * 0.995))
        x_ = f3(d["xm"] - xm)
        if k == 5:                                                       # half a bleed hole in each edge
            v = bore(v, 7.0, 262, 292, f3(HPS[5]["xm"] - xm), [-pitch / 2, pitch / 2])
        mat = "A286" if k < 6 else "IN718"
        f = 1.0 if k < 6 else 0.62
        nt = f"{r.count} vanes in the row." + (" Holes between the vanes bleed air into the manifold for cooling the turbine." if k == 5 else " Last row: turns the air straight before the diffuser." if k == 9 else "")
        for nm, st, ex, aa in (("upper", UP, E_UP, a_up), ("lower", DOWN, E_DN, a_dn)):
            ex = tuple(f * q for q in ex)
            name = "HP exit guide vane" if k == 9 else f"HP stator vane, stage {k}"
            if nm == "lower" and k in SCOPE_T:
                w = [a for a in aa if abs(a - SCOPE_T[k]) < 0.75 * (aa[1] - aa[0])]
                aa = [a for a in aa if a not in w]
                g = f3((w[1] - w[0]) / 2)
                for q, (a, sg) in enumerate(zip(w, (1, -1))):
                    e.add(f"{name}, notched for the borescope, {'left' if q else 'right'}", bore(v, SCOPE_D[k], 255, 300, x_, [sg * g]), spokes([a], 0, xm), mat=mat, explode=ex)
            e.add(f"{name}, {nm} half", v, spokes(aa, 0, xm), mat=mat, explode=ex, note=nt)
            e.add(f"HP inner shroud segment, stage {k}, {nm} half", *arcs(P[f"hpc_sh{k}"], st), mat=mat, explode=ex)
            if k < 9:
                e.add(f"HP seal honeycomb segment, stage {k}, {nm} half", *arcs(P[f"hpc_hc{k}"], st), mat="HONEYCOMB", explode=ex)


# ================================================================ variable vanes
@cached
def variable_vane(args, x, btn, dep, sp, top, tl, th, ib, pin, tcase, hin, outer_keep, inner_keep):
    """Turning vane: airfoil between two buttons, outer spindle with two flats and a thread, inner pin."""
    c = lambda d, a, b: Solid.make_cylinder(d / 2, b - a).moved(Location((0, 0, a)))
    seat = top + 1.4
    ob = _single(c(btn, tcase - 12, tcase + dep - 1.3).intersect(xrev(outer_keep, 24, -12)))
    ibn = _single(c(ib, hin - 2.4, hin + 12).intersect(xrev(inner_keep, 24, -12)))
    flats = _single(c(sp - 0.05, seat - 0.2, seat + tl).intersect(box(-sp, sp, -th / 2 - 0.17, th / 2 + 0.17, seat - 1, seat + tl + 1)))
    return fuse(foil(*args), ob, ibn, c(sp - 0.05, tcase + dep - 1.4, seat), flats, c(th - 0.05, seat + tl - 0.1, seat + tl + MJ[th][4] + 1.6), c(pin - 0.05, hin - 11.5, hin - 2.3))


@cached
def lever(sp, th, lev, rt, tl, pin):
    rh = sp / 2 + 4.6
    a = [Edge.make_line((0, rh, 0), (lev, rt, 0)), Edge.make_three_point_arc((lev, rt, 0), (lev + rt, 0, 0), (lev, -rt, 0)), Edge.make_line((lev, -rt, 0), (0, -rh, 0)),
         Edge.make_three_point_arc((0, -rh, 0), (-rh, 0, 0), (0, rh, 0))]
    s = Solid.extrude(Face(Wire(a)), Vector(0, 0, tl))
    eye = _single(rod(sp, tl + 2).intersect(box(-sp, sp, -th / 2 - 0.2, th / 2 + 0.2, -1, tl + 3))).moved(Location((0, 0, -1)))
    return cut(s, eye, rod(pin, tl + 2).moved(Location((lev, 0, -1))))


@cached
def shroud_arc(outline, arc, x, floor, btn, hole, depth, angles, *screws):
    """Segment of a variable row's inner shroud, front or rear of the pin line, with half holes for the vane pins."""
    s = xrev(outline, arc - 0.07, 0.035)
    big = Solid.make_cylinder(btn / 2 + 0.2, 40).moved(Location((0, 0, floor)))
    sm = Solid.make_cylinder(hole / 2, depth + 1).moved(Location((0, 0, floor - depth)))
    s = cut(s, *[c.moved(q) for q in spokes(angles, 0, x) for c in (big, sm)])
    for d, r, x0, x1, aa in screws:
        s = drill(s, d, x0, x1, r, aa)
    return s


RING = {}                                       # unison ring: x, inner radius, half width
for _k in range(4):
    _v = VSV[_k]
    RING[_k] = dict(x=f3(_v["x"] + _v["lev"]), ri=f3(_v["top"] + 1.4 + VSV_TL[_k] + 1.2), w={0: 9.0, 1: 8.6, 2: 8.4, 3: 8.0}[_k], rt={0: 6.0, 1: 5.6, 2: 5.4, 3: 5.0}[_k],
                    pin={0: 6.0, 1: 6.0, 2: 5.0, 3: 5.0}[_k])


def ring_outline(k):
    q = RING[k]
    x, r, w = q["x"], q["ri"], q["w"]
    return [(x - w, r), (x + w, r), (x + w, r + 13), (x + w - 2.6, r + 13), (x + w - 2.6, r + 3), (x - w + 2.6, r + 3), (x - w + 2.6, r + 13), (x - w, r + 13)]


def hpc_variable(e):
    s = e.s
    s.say("Fitting the four rows of turning vanes, 223 of them, each on its own spindle so the angle can change with speed.")
    for k in range(4):
        v = VSV[k]
        name = "hpc-igv" if k == 0 else f"hpc-s{k}"
        word = "inlet row" if k == 0 else f"stage {k}"
        r, x = R[name], v["x"]
        xm = f3(r.x_le + r.axial / 2)
        tc, hin = T(x), H(x)
        tl = VSV_TL[k]
        ok = [(f3(a - x), f3(b)) for a, b in G.follow(T, f3(x - 40), f3(x + 40), -0.7)]
        ik = [(f3(a - x), f3(b)) for a, b in G.follow(H, f3(x - 30), f3(x + 30), 0.7)]
        vane = variable_vane(foil_args(name, 0.5, -0.5), x, v["btn"], v["dep"], v["sp"], v["top"], tl, v["th"], v["ib"], v["pin"], tc, hin, ok + [(40, 400), (-40, 400)],
                             ik + [(30, 100), (-30, 100)])
        up, dn = vsv_angles(k)
        mat = "17-4PH" if k < 2 else "A286"
        sh = VSH[k]
        w = RING[k]
        q = v["sp"]
        fl = f3(tc + v["dep"])
        bush = rev([(0, q / 2), (0, q / 2 + 4), (-1.2, q / 2 + 4), (-1.2, q / 2 + 1.5), (-13, q / 2 + 1.5), (-13, q / 2)], axis="z").moved(Location((0, 0, 1.2)))
        ibu = tube(v["pin"] + 2, v["pin"], 8.5)
        lv = lever(q, v["th"], v["lev"], w["rt"], tl, w["pin"])
        pin = fuse(rod(w["pin"], tl + 1.2 + 3.0 + 1.0).moved(Location((0, 0, -0.1))), Solid.make_cylinder(w["pin"] / 2 + 1.6, 1.4).moved(Location((0, 0, -1.4))))
        rb = cut(rev([(0, w["pin"] / 2 + 0.02), (0, w["pin"] / 2 + 2.6), (-0.8, w["pin"] / 2 + 2.6), (-0.8, w["pin"] / 2 + 1.4), (2.8, w["pin"] / 2 + 1.4), (2.8, w["pin"] / 2 + 0.02)], axis="z"))
        for nm, st, ex, aa in (("upper", UP, E_UP, up), ("lower", DOWN, E_DN, dn)):
            e.add(f"HP variable vane, {word}, {nm} half", vane, spokes(aa, 0, x), mat=mat, explode=ex,
                  note=f"{r.count} vanes in the row. Closed at start so the front stages do not stall, open at full speed.")
            e.add(f"Vane spindle bushing, {word}, {nm} half", bush, spokes(aa, v["top"], x) + [p * Location((0, 0, 0), (180, 0, 0)) for p in spokes(aa, fl, x)], mat="GRAPHITE", spec="Carbon fibre and polyimide bushing",
                  explode=ex, note="Two per vane. Runs dry, no oil.")
            e.add(f"Vane pin bushing, {word}, {nm} half", ibu, spokes(aa, f3(hin - 11.6), x), mat="GRAPHITE", spec="Carbon fibre and polyimide bushing", explode=ex)
            e.add(f"Vane lever, {word}, {nm} half", lv, spokes(aa, v["top"] + 1.4, x), mat="17-4PH", explode=ex, note="Fits on two flats, so it cannot be put on at the wrong angle.")
            e.std(f"FN-M{v['th']}", f"Self-locking 12-point flange nut MJ{v['th']}, A286, silver plated", lambda d=v["th"]: lite(flange_nut(d), 0.15, 1.05), spokes(aa, v["top"] + 1.42 + tl, x), mat="A286", explode=ex)
            e.add(f"Lever pin, {word}, {nm} half", pin, spokes(aa, v["top"] + 1.4, w["x"]), mat="A286", explode=ex)
            e.add(f"Unison ring bushing, {word}, {nm} half", rb, spokes(aa, w["ri"] - 0.05, w["x"]), mat="GRAPHITE", spec="Carbon fibre and polyimide bushing", explode=ex)
            n = len(aa)
            m = {12: 3, 11: 1, 27: 3, 33: 3, 40: 4}[n]                                 # segments in this half
            arc, per = 180.0 / m, n // m
            la = [f3(arc / per * (i + 0.5)) for i in range(per)]
            g = [f3(arc / per * j) for j in sorted({1, per // 2, per - 1} if per < 9 else {2, per // 2, per - 2} if per < 11 or per == 27 else {2, 4, 6, 8, 10} if n == 11 else {2, 5, 9})]
            seg = on_axis([st + arc * i for i in range(m)])
            rs = f3(sh["bot"] + 4.6)
            x0, x1 = sh["x"]
            e.add(f"HP inner shroud segment, {word}, front, {nm} half", shroud_arc(P[f"vsh{k}f"], arc, x, f3(hin - 2.5), v["ib"], v["pin"] + 2.05, 9.2, la, (5.0, rs, x - 9.0, x + 1, g)), seg, mat=mat, explode=ex,
                  note="Split along the vane pins, because the pins cannot be threaded into a closed ring.")
            e.add(f"HP inner shroud segment, {word}, rear, {nm} half", shroud_arc(P[f"vsh{k}a"], arc, x, f3(hin - 2.5), v["ib"], v["pin"] + 2.05, 9.2, la, (5.5, rs, x - 1, x1 + 1, g), (9.4, rs, f3(x1 - 5.4), x1 + 1, g)), seg, mat=mat, explode=ex)
            e.add(f"HP seal honeycomb segment, {word}, {nm} half", *arcs(P[f"vhc{k}"], st), mat="HONEYCOMB", explode=ex)
            l = int(x1 - 5.4 + 8.2 - x)
            e.std(f"SHCS-M5x{l}", f"Socket head cap screw M5 x {l}, A286, lockwired", lambda l=l: lite(cap_screw(5, l), 0.15, 1.05), [q * i for q in seg for i in ring(g, rs, f3(x1 - 5.4))], mat="A286", explode=ex)


# ================================================================ drive for the variable vanes
ARM = {0: 53.0, 1: 42.0, 2: 31.5, 3: 22.5}      # torque shaft arms: the front row turns most, the fourth least
LINK = 75.0                                     # drag link between arm and ring lug
ANCHOR = (-250.0, 400.0)                        # actuator anchor seen from the torque shaft: sideways, radius


def lug_polar(k):
    """Radius of the ring lug pin and its angle from the torque shaft."""
    z = TS_R - ARM[k]
    return f3(math.hypot(LINK, z)), f3(-math.degrees(math.atan2(LINK, z)))


@cached
def unison_half(outline, start, x, ri, w, pin, angles, sides, pads):
    """Half of a unison ring: open channel with a bushed hole for every lever pin and plain ones for the guide pads."""
    s = xrev(outline, 179.7, start + 0.15)
    s = bore(bore(s, pin + 2.85, ri - 2, ri + 6, x, angles), 5.5, ri - 2, ri + 6, x, pads)
    return drill(s, 5.4, x - w - 1, x + w + 1, ri + 8.5, sides)


def case_radius(x):
    """Outside radius of the front compressor case at x, between its bosses."""
    o = G.flat(P["hpc_case_f"])
    return max(a[1] + (x - a[0]) / (b[0] - a[0]) * (b[1] - a[1]) for a, b in zip(o, o[1:] + o[:1]) if a[0] != b[0] and (a[0] - x) * (b[0] - x) <= 0)


def guide_pad(x, ri):
    """Foot under a unison ring: shaped to the case with 0.4 mm to spare, shouldered under the ring and held by a nut inside it."""
    lo, hi = case_radius(x - 9) + 0.4, case_radius(x + 9) + 0.4
    z = lambda d, a, b: Solid.make_cylinder(d / 2, b - a).moved(Location((x, 0, a)))
    body = fuse(z(11, min(lo, hi) - 2, max(lo, hi) + 6), z(8, max(lo, hi) + 5, ri - 0.02), z(5, ri - 1, ri + 9.5))
    return cut(body, xrev([(x - 9, 200), (x + 9, 200), (x + 9, hi), (x - 9, lo)], 20, -10))


def plate_x(pts, t, x):
    """Flat plate square to the shaft: outline in (sideways, radius) of a spoke frame, thickness t centred on x."""
    f = Face(Wire.make_polygon([Vector(x - t / 2, a, b) for a, b in pts], close=True))
    return Solid.extrude(f, Vector(t, 0, 0))


def xcyl(d, x0, x1, y, z):
    return Solid.make_cylinder(d / 2, x1 - x0, Plane(origin=(x0, y, z), z_dir=X))


@cached
def eye_bar(p, q, r0, r1, t, x, h0, h1, relief=None):
    """Link or arm in the plane square to the shaft from p to q with eyes of radius r0, r1 and holes h0, h1."""
    d = np.subtract(q, p) / math.dist(p, q)
    n = np.array([-d[1], d[0]])
    a, b = min(r0, r1) * 0.8, 0
    web = plate_x([tuple(np.add(p, n * r0 * 0.75)), tuple(np.add(q, n * r1 * 0.75)), tuple(np.subtract(q, n * r1 * 0.75)), tuple(np.subtract(p, n * r0 * 0.75))], t, x)
    s = fuse(web, xcyl(2 * r0, x - t / 2, x + t / 2, *p), xcyl(2 * r1, x - t / 2, x + t / 2, *q))
    return cut(s, xcyl(h0, x - t, x + t, *p), xcyl(h1, x - t, x + t, *q))


@cached
def post(x, base_r, w, tx, h, top_r, boss, hole, screw):
    """Bracket on a machined pad: foot with four screw holes, post and a boss with a hole along the shaft."""
    s = fuse(box(x - 13, x + 13, -w, w, base_r, base_r + h), box(x - tx, x + tx, -12.5, 12.5, base_r, top_r), xcyl(boss, x - 13, x + 13, 0, top_r))
    c = [Solid.make_cylinder(screw / 2, h + 2).moved(Location((x + a, b, base_r - 1))) for a in (-7, 7) for b in (-w + 7, w - 7)]
    return cut(s, xcyl(hole, x - 14, x + 14, 0, top_r), *c)


def vsv_drive(e):
    s = e.s
    s.say("Linking the turning vanes together: four rings, two torque shafts and two hydraulic actuators move them in step.")
    for nm, st, ex, t0 in (("upper", UP, E_UP, TS_T["upper"]), ("lower", DOWN, E_DN, TS_T["lower"])):
        at = lambda a: spokes(a if isinstance(a, list) else [a], 0, 0)
        for k in range(4):
            q = RING[k]
            x, ri, w = q["x"], q["ri"], q["w"]
            up, dn = vsv_angles(k)
            r_l, dt = lug_polar(k)
            tl = t0 + dt
            mid_ = 0.0 if st == UP else 180.0
            joint = [mid_ - 90 + a for a in (1.5, 3.4)] + [mid_ + 90 - a for a in (1.5, 3.4)]
            off = math.degrees(11.0 / (ri + 8.5))
            va = up if st == UP else dn
            pa = [f3((va[i] + va[i + 1]) / 2) for i in (min(range(len(va) - 1), key=lambda i: abs((va[i] + va[i + 1]) / 2 - st - g)) for g in (36.0, 72.0, 108.0, 144.0))]
            u = unison_half(ring_outline(k), st, x, ri, w, q["pin"], va, joint + [tl - off, tl + off], pa)
            word = "inlet row" if k == 0 else f"stage {k}"
            e.add(f"Unison ring, {word}, {nm} half", u, mat="17-4PH", explode=ex, note="Turns a few degrees round the case and swings every vane in the row by the same amount.")
            e.add(f"Ring guide pad, {word}, {nm} half", guide_pad(x, ri), spokes(pa, 0, 0), mat="17-4PH", explode=ex, note="Slides on the case with 0.4 mm to spare and keeps the ring centred.")
            e.std("FN-M5", "Self-locking 12-point flange nut MJ5, A286, silver plated", lambda: lite(flange_nut(5), 0.15, 1.05), spokes(pa, ri + 3.02, x), mat="A286", explode=ex)
            th = round(2 * (w - 2.6) - 0.3, 2)
            lug = cut(plate_x([(-17, ri + 3), (17, ri + 3), (17, ri + 14), (9.5, r_l + 3), (6, r_l + 9), (-6, r_l + 9), (-9.5, r_l + 3), (-17, ri + 14)], th, x), xcyl(8, x - 20, x + 20, 0, r_l),
                      *[xcyl(5.4, x - 20, x + 20, y, ri + 8.5) for y in (-11, 11)])
            e.add(f"Ring lug, {word}, {nm}", lug, at(tl), mat="17-4PH", explode=ex)
            e.bolts(5, ring([tl - off, tl + off], ri + 8.5, x - w, back=True), 2 * w, explode=ex)
            arm = eye_bar((0.0, TS_R), (0.0, TS_R - ARM[k]), 22.0, 9.5 if k < 3 else 8.6, th, x, 28.0, 8.0)
            e.add(f"Torque shaft arm, {word}, {nm}", arm, at(t0), mat="17-4PH", explode=ex, note="Arms get shorter toward the rear, which gives each row its own travel." if k == 0 else "")
            lk = eye_bar((0.0, TS_R - ARM[k]), (LINK, TS_R - ARM[k]), 8.5, 8.5, 4.0, x, 8.0, 8.0)
            e.add(f"Drag link, {word}, {nm}", lk, [p * Location((dx, 0, 0)) for p in at(t0) for dx in (-(th / 2 + 2), th / 2 + 2)], mat="17-4PH", explode=ex)
            pin = fuse(xcyl(8, -(th / 2 + 4), th / 2 + 7, 0, 0), xcyl(12, -(th / 2 + 6.5), -(th / 2 + 4), 0, 0))
            e.add(f"Link pin, {word}, {nm}", pin, [p * Location((x, y, TS_R - ARM[k])) for p in at(t0) for y in (0.0, LINK)], mat="A286", explode=ex)
            jp = xrev([(x - w - 2.5, ri + 1), (x - w, ri + 1), (x - w, ri + 12.6), (x - w - 2.5, ri + 12.6)], 9.6, -4.8)
            jp = drill(jp, 5.4, x - w - 4, x - w + 1, ri + 8.5, [-3.4, -1.5, 1.5, 3.4])
            if st == UP:
                e.add(f"Unison ring joint plate, {word}", jp, [Location((dx, 0, 0), (a, 0, 0)) for a in (90, -90) for dx in (0.0, 2 * w + 2.5)], mat="17-4PH", explode=ex)
                a = [m + d for m in (90, 270) for d in (-3.4, -1.5, 1.5, 3.4)]
                e.bolts(5, ring(a, ri + 8.5, x - w - 2.5, back=True), 2 * w + 5, explode=ex)
        ts = cut(xcyl(28, 954, 1284, 0, TS_R), xcyl(18, 950, 1290, 0, TS_R))
        e.add(f"Vane torque shaft, {nm}", ts, at(t0), mat="17-4PH", explode=ex, note="One turn of this shaft moves all four rings together.")
        for x, r1 in zip(TS_BRG, (303.0, 297.0)):
            e.add(f"Torque shaft bracket at x {x:.0f}, {nm}", post(x, r1, 26.0, 10.0, 8.0, TS_R, 48.0, 34.0, 6.6), at(t0), mat="17-4PH", explode=ex)
            e.add(f"Torque shaft bushing at x {x:.0f}, {nm}", cut(xcyl(34, x - 13, x + 13, 0, TS_R), xcyl(28, x - 14, x + 14, 0, TS_R)), at(t0), mat="GRAPHITE", spec="Carbon fibre and polyimide bushing", explode=ex)
            e.caps(6, [p * Location((x + a, b, r1 + 8)) for p in at(t0) for a in (-7, 7) for b in (-19, 19)], 8, 12, explode=ex)
        xa = 1276.0
        pin = (0.0, TS_R + 60.0)
        e.add(f"Actuator lever, {nm}", eye_bar((0.0, TS_R), pin, 24.0, 12.0, 11.0, xa, 28.0, 10.0), at(t0), mat="17-4PH", explode=ex)
        ta = t0 + math.degrees(math.atan2(-ANCHOR[0], ANCHOR[1]))
        ra = math.hypot(*ANCHOR)
        e.add(f"Actuator anchor, {nm}", anchor_post(xa, 352.0, ra), at(ta), mat="17-4PH", explode=ex)
        e.caps(6, [p * Location((xa + a, b, 360.0)) for p in at(ta) for a in (-7, 7) for b in (-19, 19)], 8, 11, explode=ex)
        e.add(f"Vane actuator cylinder, {nm}", ram(pin, ANCHOR, xa, "cylinder"), at(t0), mat="17-4PH", kind="buy", explode=ex, note="Hydraulic. The control system sets the vane angle from speed and inlet temperature. If oil pressure is lost the vanes close, which is the safe side.")
        e.add(f"Vane actuator rod, {nm}", ram(pin, ANCHOR, xa, "rod"), at(t0), mat="17-4PH", kind="buy", explode=ex, finish="ground")
        p10 = fuse(xcyl(10, -13, 16, 0, 0), xcyl(15, -16, -13, 0, 0))
        e.add(f"Actuator pin, {nm}", p10, [p * Location((xa, *q)) for p in at(t0) for q in (pin, ANCHOR)], mat="A286", explode=ex)


@cached
def anchor_post(x, base, r):
    s = fuse(box(x - 13, x + 13, -26, 26, base, base + 8), plate_x([(-12.5, base + 4), (12.5, base + 4), (11, r), (-11, r)], 11, x), xcyl(24, x - 5.5, x + 5.5, 0, r))
    return cut(s, xcyl(10, x - 10, x + 10, 0, r), *[Solid.make_cylinder(3.3, 12).moved(Location((x + a, b, base - 1))) for a in (-7, 7) for b in (-19, 19)])


@cached
def ram(p, q, x, part):
    """Hydraulic actuator between pins p (rod end) and q (cylinder end), both ends forked. part: "cylinder" or "rod"."""
    p, q = np.array(p), np.array(q)
    l = float(math.dist(p, q))
    d = (p - q) / l
    f = frame((x, *q), z=(0, *d), x=(1, 0, 0))                                     # local Z from the anchor toward the rod end
    c = lambda dia, a, b: Solid.make_cylinder(dia / 2, b - a).moved(Location((0, 0, a)))
    fork = lambda z0, z1: [box(sx * 5.8 if sx > 0 else -12, 12 if sx > 0 else -5.8, -10, 10, z0, z1) for sx in (1, -1)]
    hole = Solid.make_cylinder(5, 40, Plane(origin=(-20, 0, 0), z_dir=X))
    eye = lambda z: [Solid.make_cylinder(10, 6.2, Plane(origin=(5.8 if sx > 0 else -12, 0, z), z_dir=X)) for sx in (1, -1)]
    if part == "rod":
        rd = fuse(c(18, 150, l - 24), c(26, l - 30, l - 20), *fork(l - 26, l), *eye(l))
        return cut(rd, hole.moved(Location((0, 0, l)))).moved(f)
    cyl = fuse(c(50, 26, 172), c(56, 26, 40), c(56, 158, 176), *fork(0, 30), *eye(0), box(-9, 9, 20, 36, 44, 62), box(-9, 9, 20, 36, 136, 154))
    return cut(cyl, hole, c(18, 150, 180), Solid.make_cylinder(5, 14, Plane(origin=(0, 25, 53), z_dir=(0, 1, 0))), Solid.make_cylinder(5, 14, Plane(origin=(0, 25, 145), z_dir=(0, 1, 0)))).moved(f)


# ================================================================ bleed doors between the two compressors
VR = dict(x=(622.0, 632.0), r=(512.0, 530.0))   # actuation ring


@cached
def bleed_door(outline, half, xl, zl, xh, zh):
    d = xrev(outline, 2 * half, -half)
    top = lambda x: f3(T(x) + 5)
    lug = plate_x([(-9, top(xl) - 2.5), (9, top(xl) - 2.5), (9, zl), (5, zl + 8), (-5, zl + 8), (-9, zl)], 8, xl)
    ears = [Solid.extrude(Face(Wire.make_polygon([Vector(a, y, b) for a, b in ((xh - 6, zh - 5), (xh + 6.4, zh - 5), (xh + 7.6, top(xh + 7.6) - 2), (xh + 22, top(xh + 22) - 2), (xh + 22, top(xh + 22) + 3), (xh + 7, zh + 6), (xh - 6, zh + 6))], close=True)), Vector(0, 8, 0)) for y in (-39, 31)]
    s = fuse(d, lug, *ears)
    return cut(s, xcyl(8, xl - 10, xl + 10, 0, zl), Solid.make_cylinder(4, 120, Plane(origin=(xh, -60, zh), z_dir=(0, 1, 0))))


@cached
def bellcrank(x0, xr, xd, y, z, up_, tw):
    """Shaft along the engine with a forked arm for the ring pin and an arm for the door link."""
    s = fuse(xcyl(14, xr - 4, xd + 4, y, z), xcyl(24, xr - 4, xr + 4, y, z), plate_x([(y - 8, z), (y + 8, z), (y + 8, z + up_ + 9), (y - 8, z + up_ + 9)], 8, xr),
             xcyl(24, xd - 4, xd + 4, y, z), plate_x([(y, z - 8), (y, z + 8), (0, z + 7), (0, z - 7)], 8, xd), xcyl(16, xd - 4, xd + 4, 0, z))
    return cut(s, xcyl(8, xd - 10, xd + 10, 0, z), plate_x([(y - 4.1, z + up_ - 8), (y + 4.1, z + up_ - 8), (y + 4.1, z + up_ + 12), (y - 4.1, z + up_ + 12)], 12, xr))


def bleed_valves(e):
    s = e.s
    s.say("Hanging twelve bleed doors in the duct between the two compressors. They open at part load so the front one does not stall.")
    xl, zl, xh = 655.0, f3(T(655) + 15), 608.0
    zh = f3(T(608) + 14)
    y0, z0 = 48.0, 497.0
    door = bleed_door(P["vbv_door"], DOOR_HALF, xl, zl, xh, zh)
    dl = spokes(DOORS, 0, 0)
    e.add("Bleed door", door, dl, mat="17-4PH", explode=EX["front"], note="Hinged in front. Opens 38 degrees outward into the ring space, letting surplus booster air leave through the two outlets on top.")
    br = [cut(Solid.extrude(Face(Wire.make_polygon([Vector(a, y, b) for a, b in ((xh - 5.5, T(xh) + 5.6), (xh + 5.5, T(xh) + 4.2), (xh + 5.5, zh + 6), (xh - 5.5, zh + 6))], close=True)), Vector(0, 6, 0)),
              Solid.make_cylinder(4, 120, Plane(origin=(xh, -60, zh), z_dir=(0, 1, 0)))) for y in (-46, 40)]
    e.add("Door hinge bracket", br, dl, mat="17-4PH", explode=EX["front"], note="Welded to the frame wall.")
    e.add("Door hinge pin", Solid.make_cylinder(4, 100, Plane(origin=(xh, -50, zh), z_dir=(0, 1, 0))), dl, mat="A286", explode=EX["front"])
    e.add("Door link plate", eye_bar((0.0, zl), (0.0, z0), 7.5, 7.5, 4.0, xl, 8.0, 8.0), [q * Location((dx, 0, 0)) for q in dl for dx in (-6.05, 6.05)], mat="17-4PH", explode=EX["front"])
    pin = fuse(xcyl(8, -8.1, 10.5, 0, 0), xcyl(12, -10.3, -8.1, 0, 0))
    e.add("Door link pin", pin, [q * Location((xl, 0, z)) for q in dl for z in (zl, z0)], mat="A286", explode=EX["front"])
    bc = bellcrank(0, 638.0, xl, y0, z0, 28.0, 0)
    e.add("Bleed door bellcrank", bc, dl, mat="17-4PH", explode=EX["front"], note="Turns the ring's sideways movement into lift at the door.")
    bk = fuse(plate_x([(y0 - 15, z0), (y0 + 15, z0), (y0 + 15, 549.6), (y0 - 15, 549.6)], 7, 646.6), xcyl(28, 643.1, 650.1, y0, z0))
    bk = _single(cut(bk, xcyl(14, 640, 655, y0, z0)).intersect(xrev([(630, 450), (660, 450), (660, 551.9), (630, 551.9)], 40, -20)))
    e.add("Bellcrank bracket", bk, dl, mat="17-4PH", explode=EX["front"], note="Welded inside the outer ring.")
    a = [t - math.degrees(math.atan2(y0, z0 + 28)) for t in DOORS]
    rp = math.hypot(y0, z0 + 28)
    g = xrev([(VR["x"][0], VR["r"][0]), (VR["x"][1], VR["r"][0]), (VR["x"][1], VR["r"][1]), (VR["x"][0], VR["r"][1])])
    rp = min(f3(rp), 525.5)
    g = bore(drill(g, 8, 620, 634, rp, a), 10, 505, 535, 627.0, list(VBV_DRIVE))
    e.add("Bleed door actuation ring", g, mat="17-4PH", explode=EX["front"], note="About 20 mm of turn opens all twelve doors together.")
    e.add("Actuation ring pin", xcyl(8, 622, 642.8, 0, 0), [q * Location((0, 0, rp)) for q in spokes(a, 0, 0)], mat="A286", explode=EX["front"])
    sh = cut(box(616, 638, -12, 12, 506, 553), box(621.8, 632.2, -13, 13, 500, 530.2))
    sh = _single(sh.intersect(xrev([(610, 450), (645, 450), (645, 551.9), (610, 551.9)], 20, -10)))
    e.add("Actuation ring guide shoe", sh, spokes(even(6), 0, 0), mat="17-4PH", explode=EX["front"], spec="17-4PH with carbon liner")
    # two actuators outside the ring, each turning a short radial shaft
    c = lambda d, x, y, r0, r1: Solid.make_cylinder(d / 2, r1 - r0).moved(Location((x, y, r0)))
    dr = spokes(list(VBV_DRIVE), 0, 0)
    u, y = 592.0, -45.0                                                            # radius and side offset of the actuator line
    inner = fuse(c(28, 664, 0, 536, u + 13), box(620, 664, -9, 9, 536, 544), c(18, 620, 0, 536, 544))
    inner = cut(inner, box(610, 634, -5.1, 5.1, 535, 545))
    e.add("Bleed drive shaft with inner lever", inner, dr, mat="17-4PH", explode=EX["front"], note="Passes through a sealed boss, so the actuator stays outside in the cool.")
    e.add("Ring drive pin", c(10, 627, 0, 513, 543), dr, mat="A286", explode=EX["front"])
    ol = cut(fuse(c(44, 664, 0, u - 5, u + 5), box(654, 674, y, 0, u - 5, u + 5), c(24, 664, y, u - 5, u + 5)), c(28, 664, 0, u - 9, u + 9), c(10, 664, y, u - 9, u + 9))
    e.add("Bleed drive outer lever", ol, dr, mat="17-4PH", explode=EX["front"])
    along_x = lambda d, x0, x1: Solid.make_cylinder(d / 2, x1 - x0, Plane(origin=(x0, y, u), z_dir=X))
    body = fuse(along_x(48, 716, 826), along_x(54, 704, 718), box(822, 848, y - 10, y + 10, u - 5, u + 5), c(24, 848, y, u - 5, u + 5), box(735, 751, y - 8, y + 8, u + 21, u + 35), box(795, 811, y - 8, y + 8, u + 21, u + 35))
    body = cut(body, c(10, 848, y, u - 19, u + 21), along_x(16, 700, 760), c(9, 743, y, u + 19, u + 41), c(9, 803, y, u + 19, u + 41))
    e.add("Bleed door actuator cylinder", body, dr, mat="17-4PH", explode=EX["front"], kind="buy", note="Hydraulic, one on each side.")
    rd = fuse(along_x(16, 690, 756), box(664, 692, y - 10, y + 10, u + 5.2, u + 13), box(664, 692, y - 10, y + 10, u - 13, u - 5.2), c(20, 664, y, u + 5.2, u + 13), c(20, 664, y, u - 13, u - 5.2), box(684, 694, y - 10, y + 10, u - 13, u + 13))
    rd = cut(rd, c(10, 664, y, u - 19, u + 21))
    e.add("Bleed door actuator rod", rd, dr, mat="17-4PH", explode=EX["front"], kind="buy", finish="ground")
    e.add("Bleed actuator pin", fuse(c(10, 664, y, u - 16, u + 16), c(15, 664, y, u + 16, u + 19)), dr, mat="A286", explode=EX["front"])
    an = fuse(c(10, 848, y, u - 9, u + 13), c(30, 848, y, 556, u - 5.5), c(15, 848, y, u + 13, u + 16))
    an = cut(an, xrev([(800, 500), (900, 500), (900, 560.02), (800, 560.02)], 30, -15))
    e.add("Bleed actuator anchor", an, dr, mat="17-4PH", explode=EX["front"], note="Welded to the frame ring.")


# ================================================================ oil supply
def oil(e):
    s = e.s
    s.say("Running oil lines through the hollow struts to jets aimed at each bearing and at the bevel gears.")
    tf, ti = FITTINGS["oil_front"][0], FITTINGS["oil_igb"][0]
    pl = lambda t: spokes([t], 0, 0)
    p1 = sweep_tube([(700, 0, 586), (700, 0, 284), (640, 0, 284), (640, 0, 212)], 10.0, 7.6, 14.0)
    e.add("Oil supply tube, No. 1 bearing", p1, pl(tf), mat="321H", explode=EX["front"], note="Comes in through the 4 o'clock strut.")
    man = Solid.make_torus(208, 5.0, Plane(origin=(640, 0, 0), z_dir=X))
    e.add("Oil jet manifold", man, mat="321H", explode=EX["front"], mass=0.9, note="Feeds three jets round the No. 1 bearing.")
    nz = fuse(Solid.make_cylinder(4.5, 62).moved(Location((640, 0, 141.5))), Solid.make_cylinder(7.5, 9).moved(Location((640, 0, 134))), Solid.make_cylinder(2.6, 9, Plane(origin=(636, 0, 138), z_dir=(-1, 0, -0.75))))
    nz = cut(nz, Solid.make_torus(208, 5.0, Plane(origin=(640, 0, 0), z_dir=X)))
    e.add("Oil jet, No. 1 bearing", nz, spokes(JETS, 0, 0), mat="321H", explode=EX["front"], note="Aims at the gap between inner ring and cage, 12 litres a minute in all.")
    p2 = sweep_tube([(700, 0, 586), (700, 0, 232), (716, 0, 206), (716, 0, 160)], 10.0, 7.6, 14.0)
    e.add("Oil supply tube, gearbox", p2, pl(ti), mat="321H", explode=EX["front"], note="Comes in through the 8 o'clock strut.")
    b = fuse(box(707, 727, -10, 10, 138, 161), Solid.make_cylinder(2.6, 14, Plane(origin=(709, 0, 142), z_dir=(-0.55, 0, -1))), Solid.make_cylinder(2.6, 14, Plane(origin=(725, 0, 144), z_dir=(1, 0, -0.62))),
             Solid.make_cylinder(2.6, 14, Plane(origin=(725, 0, 152), z_dir=(1, 0, -0.45))))
    b = cut(b, Solid.make_cylinder(5, 20).moved(Location((716, 0, 160))))
    e.add("Oil jet block, No. 2, No. 3 and gears", b, pl(ti), mat="321H", explode=EX["front"], note="One jet forward to No. 2 bearing, two back to the bevel gears and No. 3 bearing.")
    ft = cut(fuse(_hex_prism(27, 9).moved(Location((700, 0, 570))), Solid.make_cylinder(8, 20).moved(Location((700, 0, 552.4))), Solid.make_cylinder(10, 12).moved(Location((700, 0, 579)))), Solid.make_cylinder(5, 60).moved(Location((700, 0, 540))))
    e.add("Oil inlet fitting", ft, spokes([tf, ti], 0, 0), mat="316L", explode=EX["front"], note="Outer end for the engine oil supply line.")


# ================================================================ engineering checks
def group_line(e, names):
    """Mass, centre of gravity x, polar and diametral inertia of rotor parts whose names start with one of names."""
    rows = []
    for g in ("LP", "HP"):
        for pn, a, b in e.group.get(g, []):
            it = e.s.items[pn]
            if names and not it.name.startswith(names):
                continue
            v, c, t = e.vol.get(id(it.shape)) or props(it.shape)
            rho = it.mass / v
            for q in it.mats[a:b]:
                R3 = q[:3, :3]
                w = R3 @ c + q[:3, 3]
                I = rho * (R3 @ t @ R3.T)
                rows.append((it.mass, w[0] - L.X_ENG, w[1], w[2] - L.Z_CL, I[0, 0], I[1, 1], I[2, 2]))
    r = np.array(rows)
    m = r[:, 0].sum()
    x = (r[:, 0] * r[:, 1]).sum() / m
    jp = (r[:, 4] + r[:, 0] * (r[:, 2] ** 2 + r[:, 3] ** 2)).sum()
    jd = ((r[:, 5] + r[:, 6]) / 2 + r[:, 0] * ((r[:, 1] - x) ** 2 + (r[:, 2] ** 2 + r[:, 3] ** 2) / 2)).sum()
    return m, x / 1000, jp * 1e-6, jd * 1e-6


def checks(e):
    from ..calc import ratings, train
    from ..checks import Checks
    from . import _ec_calc as C
    b = json.loads((ROOT / "build" / "basis.json").read_text(encoding="utf-8"))
    c = Checks("engine_cold")
    n1, n2 = b["speeds"]["lp"], b["speeds"]["hp"]
    red1, red2 = ratings.N_LP_MAX, ratings.N_HP_MAX
    item = lambda name: next(i for i in e.s.items.values() if i.name == name)
    st = {(s["module"], s["n"]): s for s in b["aero"]["stages"]}

    # ---------------- blades
    ti, y64 = MAT["TI64"], 750.0                                                   # yield of Ti-6Al-4V bar at 150 C
    f, s1, stretch = C.blade_pull(R["lpc-r1"], taper(R["lpc-r1"]), ti.rho, red1, 0.8)
    c.add("LP stage 1 blade root pull stress", s1, 0.5 * y64, "MPa", basis=f"Centrifugal pull {f/1000:.1f} kN over the root section at the {red1:.0f} rpm speed limit; half of yield at 150 C, the rest kept for vibration and gas bending")
    f, s2, _ = C.blade_pull(R["hpc-r1"], THIN_R, ti.rho, red2, 0.5)
    c.add("HP stage 1 blade root pull stress", s2, 0.5 * y64, "MPa", basis=f"Same, {f/1000:.1f} kN at the {red2:.0f} rpm limit")
    it = item("HP rotor blade, stage 1")
    v, cg, _ = e.vol[id(it.shape)]
    pull = it.mass * cg[2] / 1000 * (red2 * math.pi / 30) ** 2
    d = DOVE[1]
    c.add("HP stage 1 dovetail neck stress", pull / (d["wn"] * (d["x"][1] - d["x"][0])), y64 / 2, "MPa", basis=f"Whole CAD blade, {it.mass*1000:.0f} g at radius {cg[2]:.0f} mm, pull {pull/1000:.1f} kN at the speed limit over the neck; half of yield")
    flank = math.hypot((d["wb"] - d["wn"]) / 2, d["r"][0] - d["r"][1])
    ang = math.atan2((d["wb"] - d["wn"]) / 2, d["r"][0] - d["r"][1])
    c.add("HP stage 1 dovetail flank pressure", pull / 2 / math.sin(ang) / (flank * (d["x"][1] - d["x"][0])), 0.6 * y64, "MPa", basis="Pull shared by two flanks, friction ignored; 0.6 x yield, copper-nickel-indium coated")
    for k in (1, 2):
        r = R[f"lpc-r{k}"]
        fr = C.solid_modes(r, taper(r), ti.rho, 114000.0, n1)[:5]
        o = fr * 60 / n1
        near = min(range(1, 9), key=lambda q: abs(o[0] / q - 1))
        c.add(f"LP stage {k} blade: first bending frequency away from a multiple of shaft speed", abs(o[0] / near - 1) * 100, 8, "%", "min",
              f"Solid finite elements on the drawn blade at {n1:.0f} rpm: {fr[0]:.0f} Hz against {near} x {n1/60:.1f} Hz. The 8 % is this project's own target, so the test engine needs strain gauges on this row")
        rows = {q: R[q].count for q in (("lpc-igv", "lpc-s1") if k == 1 else ("lpc-s1", "lpc-s2"))}
        gap, m, q = min((abs(o[m] / v - 1) * 100, m, v) for m in range(5) for v in rows.values())
        c.add(f"LP stage {k} blade: modes 1 to 5 away from the wakes of the vanes in front and behind", gap, 10, "%", "min",
              f"{' and '.join(str(v) for v in rows.values())} vanes. Modes at {', '.join(f'{v:.0f}' for v in fr)} Hz; closest is mode {m + 1} to {q} x {n1/60:.1f} = {q*n1/60:.0f} Hz. Same solid model as the independent review")

    # ---------------- discs
    cut_ = lambda key, x0, x1: C.clip(G.flat(P[key]), x0, x1)
    blade_f = lambda name, w: sum(i.mass * e.vol[id(i.shape)][1][2] / 1000 * len(i.mats) for i in e.s.items.values() if i.name == name) * (w * math.pi / 30) ** 2
    res = {}
    for k in (1, 2):
        r = R[f"lpc-r{k}"]
        load = C.blade_pull(r, taper(r), ti.rho, n1, 0.8)[0] * r.count
        x0, x1 = (62, 173) if k == 1 else (173, 270)
        res[f"LP {k}"] = dict(C.disc(cut_(f"blisk{k}", x0, x1), n1, ti.rho, 114000.0, load, (r.hub_in + r.hub_out) / 2 - 4), uts=895.0, n=n1, red=red1)
    mids = [1147.0] + [HPS[k]["xm"] for k in range(4, 9)] + [1400.0]
    for k in range(1, 10):
        load = blade_f(f"HP rotor blade, stage {k}", n2)
        if k < 4:
            p = cut_("spool12", 934, 1033.5) if k == 1 else cut_("spool12", 1033.5, 1123) if k == 2 else G.flat(P["disc3"])
            res[f"HP {k}"] = dict(C.disc(p, n2, MAT["TI17"].rho, 114000.0, load, DOVE[k]["slot"], DOVE[k]["slot"]), uts=1000.0, n=n2, red=red2)
        else:
            rr = HPG[k]["rb"] - GROOVE[k][2]
            res[f"HP {k}"] = dict(C.disc(cut_("drum", mids[k - 4], mids[k - 3]), n2, MAT["IN718"].rho, 200000.0, load, rr), uts=1100.0, n=n2, red=red2)
    for q in res.values():
        q["burst"] = q["n"] * math.sqrt(0.85 * q["uts"] / q["avg"]) / q["red"]
    w1 = min((k for k in res if k[:2] == "LP"), key=lambda k: res[k]["burst"])
    w2 = min((k for k in res if k[:2] == "HP"), key=lambda k: res[k]["burst"])
    q = res[w2]
    c.add(f"Worst HP compressor disc (stage {w2[3:]}): average hoop stress at 1.2 x running speed", q["avg"] * 1.44, 0.85 * q["uts"], "MPa",
          basis=f"Body force of the drawn section plus {q['load']/1000:.0f} kN of blades and posts; {q['avg']:.0f} MPa at {n2:.0f} rpm. Limit 85 % of the strength at rim temperature, {q['uts']:.0f} MPa")
    c.add(f"Worst HP compressor disc (stage {w2[3:]}): burst speed over the speed limit", q["burst"], 1.2, "x", "min", f"Average hoop criterion, against {red2:.0f} rpm")
    m = max((k for k in res if k[:2] == "HP" and int(k[3:]) > 3), key=lambda k: res[k]["bore"])
    c.add(f"HP drum bore hoop stress, stage {m[3:]}", res[m]["bore"], 980.0, "MPa", basis="Ring finite elements on the drawn section, elastic, spin only, 14,200 rpm; yield of Inconel 718 at 400 C. Thermal stress not included")
    q = res[w1]
    c.add(f"Worst LP disc (stage {w1[3:]} blisk): average hoop stress at 1.2 x running speed", q["avg"] * 1.44, 0.85 * q["uts"], "MPa", basis=f"Same method, {q['avg']:.0f} MPa at {n1:.0f} rpm, Ti-6Al-4V")
    c.add(f"Worst LP disc (stage {w1[3:]} blisk): burst speed over the speed limit", q["burst"], 1.2, "x", "min", f"Average hoop criterion, against {red1:.0f} rpm")

    # ---------------- cases
    p3, p5, amb = max(p["p"]["3"] for p in b["points"].values()), st[("hpc", 5)]["p0_out"], 101.3
    t9 = 287.4 - HPS[9]["r2"]
    c.add("Case hoop stress at stage 9", (p3 - amb) / 1000 * HPS[9]["r2"] / t9, 980.0 / 1.5, "MPa",
          basis=f"Thin cylinder, full delivery pressure {p3:.0f} kPa on the {t9:.1f} mm wall outside the vane slots, manifold pressure ignored; Inconel 718 yield at 560 C / 1.5")
    c.add("Bleed manifold shell hoop stress", (p5 - amb) / 1000 * 338 / 6.0, 550.0 / 1.5, "MPa", basis=f"Stage 5 pressure {p5:.0f} kPa, 6 mm wall; A286 yield at 360 C / 1.5")
    load = (p3 - p5) / 1000 * 277.0 * 26.0
    pre = 0.65 * 1034 * 36.6
    c.add("Rear case split line: bolt clamp over opening force", pre / load, 1.5, "x", "min", f"Hoop force {load/1000:.1f} kN per 26 mm pitch from delivery less manifold pressure; M8 Inconel 718 tightened to {pre/1000:.1f} kN")

    # ---------------- bearings
    dn = lambda k, n: BRG[k]["bore"] * n / 1e6
    c.add("No. 1 ball bearing speed factor", dn("no1", red1), 2.2, "million mm rpm", basis="200 mm bore at the speed limit; M50 with jet oil")
    c.add("No. 2 roller bearing speed factor", dn("no2", red1), 2.2, "million mm rpm", basis="140 mm bore")
    c.add("No. 3 ball and roller bearing speed factor", dn("no3b", red2), 2.5, "million mm rpm", basis="155 mm bore at 15,183 rpm; the usual ceiling for M50 main shaft bearings with silver plated cages")
    m_lpc, x_lpc, jp, jd = group_line(e, ("LP stage", "LP compressor hub", "Booster", "LP rotor blade", "Rotating air seal"))
    m_hp, x_hp, jph, jdh = group_line(e, ("HP rotor", "HP spool", "HP drum", "HP disc", "HP compressor front", "HP blade"))
    ts = C.TwoSpool((0.600, BRG["no2"]["x"] / 1000, 2.290), (x_lpc, m_lpc, jp, jd), (2.07, 342.0, 38.6, 20.5), (-0.20, 146.0, 2.14, 1.07), (x_hp, m_hp, jph, jdh), (1.79, 157.0, 7.1, 3.7), n2 / n1)
    g = CAGE
    k1 = C.cage_stiffness(g["n"], g["w"], g["r1"] - g["r0"], g["x1"] - g["x0"])
    worst, text = 1e9, []
    for k5 in (0.8e8, 1.5e8, 3.0e8):
        cr = [q for q in ts.criticals((k1, 1.0e8, k5), (5e4, 1e5, 4e4), 1.45 * n1) if q[0] > 600]        # the sweep's first point is not a peak
        worst = min([worst] + [abs(q / n1 - 1) * 100 for q, _ in cr])
        text.append("/".join(f"{q:.0f}" for q, _ in cr))
    c.add("LP shaft critical speeds: nearest one to running speed", worst, 15, "%", "min", f"Two-spool beam model with gyroscopic terms, spring cage {k1/1e6:.0f} MN/m, No. 2 film and housing 100 MN/m, oil film damping 50 and 100 kN s/m, No. 5 support 80, 150 and 300 MN/m: "
          + "; ".join(text) + " rpm. Those below running speed are passed during run-up", source="assumed")
    fr_, fa = max(ts.loads((k1, 1.0e8, 1.5e8))[0], 0.0), 15000.0
    l10, cap = train.ball_bearing(fa)
    pe = 0.37 * fr_ + 0.66 * fa
    c.add("No. 1 bearing rating life with thrust and rotor weight", (cap / pe) ** 3 * 1e6 / 60 / n1 * 3.0, 50000, "h", "min",
          f"ISO 281: {fa/1000:.0f} kN thrust and {fr_/1000:.1f} kN weight give {(cap/pe)**3*1e6/60/n1:,.0f} h basic; life factor 3 for clean oil and VIM-VAR M50 (the standard allows up to 50)", source="assumed")

    # ---------------- joints
    t_run, nb = 47.6, HS["bolts"]
    pre = 0.75 * 1100 * 353
    grip = nb * pre * 0.15 * HS["bc"] / 2 / 1e6
    c.add("Drive flange friction torque over the short circuit peak", grip / (1.3 * t_run), 1.5, "x", "min",
          f"{nb} x M24 class 12.9 at 75 % of yield, {pre/1000:.0f} kN each, friction 0.15: {grip:.1f} kNm against 1.3 x {t_run} kNm. The coupling side supplies the studs")
    lp_t = max(p["lpc_power"] for p in b["points"].values()) / (n1 * math.pi / 30)
    hp_t = max(p["hpt_power"] for p in b["points"].values()) / (n2 * math.pi / 30)
    j = lambda n, d_, r, fy: n * 0.65 * fy * {8: 36.6, 10: 58.0, 12: 84.3}[d_] * 0.15 * r / 1e6
    c.add("LP compressor hub joint: friction torque over 1.3 x drive torque", j(J3, 12, 126, 1034) / (1.3 * lp_t), 1.5, "x", "min", f"{J3} x M12 Inconel 718 on a 252 mm circle against {lp_t:.1f} kNm")
    c.add("HP drum rear flange: friction torque over drive torque", j(JR, 10, 196, 1034) / hp_t, 1.5, "x", "min", f"{JR} x M10 Inconel 718 on radius 196 against {hp_t:.1f} kNm")

    # ---------------- front frame
    th = b["thrust"]
    f_ax = max(p["lp"] for p in th.values()) + max(p["hp"] for p in th.values())
    w = 0.6 * 9.81 * 2900 + 0.083 * 0.42 * (red1 * math.pi / 30) ** 2              # weight share and one lost stage 1 blade
    c_, m_, tl = STRUT["te"] - STRUT["le"], STRUT["m"], 3.0
    qs = np.linspace(0.001, 0.999, 2000)
    half = lambda t, q: np.where(q < m_, t / 2 * np.sqrt(np.maximum(0, 1 - ((m_ - q) / m_) ** 2)), tl / 2 + (t - tl) / 2 * (1 - ((q - m_) / (1 - m_)) ** 2))
    o = 2 * half(THICK, qs)
    i_ = np.maximum(o - 7.0, 0) * ((qs * c_ > 3.5) & (qs * c_ < 180))
    dx = c_ * (qs[1] - qs[0])
    area = ((o - i_) * dx).sum()
    xb = ((o - i_) * qs * c_ * dx).sum() / area
    I = ((o - i_) * (qs * c_ - xb) ** 2 * dx).sum()
    arm = 130.0
    sig = f_ax / 12 * arm / 2 * max(xb, c_ - xb) / I + w / 6 / area
    c.add("Front frame strut stress with the balance piston lost", sig, 862 / 1.5, "MPa",
          basis=f"Both rotors' full gas load {f_ax/1000:.0f} kN lengthways bending 12 struts over {arm:.0f} mm, plus weight share and one lost blade, {w/1000:.0f} kN, on two struts; cast 17-4PH yield / 1.5")
    c.add("Front frame strut stress in normal running", 30000 / 12 * arm / 2 * max(xb, c_ - xb) / I + 17000 / 6 / area, 862 / 3, "MPa", basis="15 kN of end load on each spool and the weight share; yield / 3 for endless life")

    posts = []
    for side, edge in ((qs * c_ < WINDOW[0] - STRUT["le"], WINDOW[0]), (qs * c_ > WINDOW[1] - STRUT["le"], WINDOW[1])):
        a_ = ((o - i_) * side * dx)
        x_ = (a_ * qs * c_).sum() / a_.sum()
        posts.append(((a_ * (qs * c_ - x_) ** 2).sum(), np.abs((qs * c_ - x_)[side]).max(), WIN_TOP - T(edge) - WIN_FOOT))
    stiff = [i / h**3 for i, _, h in posts]
    sig = max(f_ax / 12 * k / sum(stiff) * h / 2 * z / i for k, (i, z, h) in zip(stiff, posts))
    c.add("Front frame strut stress beside the bleed window with the balance piston lost", sig, 862 / 1.5, "MPa",
          basis=f"Each strut's {f_ax/12000:.1f} kN carried past the window by the metal in front of and behind it, bending as a portal frame; the ring's own walls are ignored")

    # ---------------- bleed at synchronous no load
    p_t, t_b, p_ex = 247.0e3, 388.0, 117.0e3
    ann = math.pi * (T(638) ** 2 - H(638) ** 2) * 1e-6
    v_ = 48.0 / (p_t / 287.0 / t_b * ann)
    p_s = p_t * (1 - 0.2 * (v_ / math.sqrt(1.4 * 287 * t_b)) ** 2) ** 3.5
    l_, w_ = G.DOOR[1] - 608.0, math.radians(2 * DOOR_HALF) * T(638)                # door from hinge to edge, its width
    d_ = math.radians(DOOR_OPEN)
    door = min(w_ * (G.DOOR[1] - G.DOOR[0]), 2 * l_ * math.sin(d_ / 2) * w_ + l_**2 * math.sin(d_)) * 1e-6
    front = (STRUT["le"] - 607.0) * (552.0 - T(630) - 6) * 0.95e-6                   # past the struts' noses, less the actuation ring
    win = lambda top: ((top - WIN_FOOT) * (WINDOW[1] - WINDOW[0]) - sum(T(x) for x in np.linspace(*WINDOW, 25)) / 25 * (WINDOW[1] - WINDOW[0]) - 170) * 1e-6
    past = [front + (0.0 if t == 180 else win(WIN_TOP_MOUNT if t in (90, 270) else WIN_TOP)) for t in (30 * (k + 1) % 360 for k in range(12))]
    out = math.pi / 4 * (PORT["bore"] / 1000) ** 2
    flow, p_ = C.bleed_flow(p_s, t_b, 0.7 * door, [0.75 * q for q in past], {1: 0.85 * out, 10: 0.85 * out}, p_ex)
    choke = lambda a, p: float(C.orifice(a, p, 0.0, t_b))
    c.add("LP bleed doors: choked capacity", choke(12 * 0.7 * door, p_s), 20, "kg/s", "min", f"12 doors of {door*1e4:.0f} cm2 open {DOOR_OPEN:.0f} degrees, flow factor 0.7, {p_s/1000:.0f} kPa and 115 C in the duct at synchronous no load")
    c.add("LP bleed outlets: choked capacity", choke(2 * 0.85 * out, p_[1]), 20, "kg/s", "min", f"2 outlets of {PORT['bore']:.0f} mm bore, flow factor 0.85, at the {p_[1]/1000:.0f} kPa left in the ring beside them")
    c.add("LP bleed flow through doors, ring and outlets together", flow, 20, "kg/s", "min",
          f"Twelve sectors joined past the struts and through their windows, collector and duct at {p_ex/1000:.0f} kPa. Ring pressure {p_.min()/1000:.0f} to {p_.max()/1000:.0f} kPa. The machine needs 15 to 20 kg/s", source="assumed")

    # ---------------- clearances, gears, drive shaft, duct
    grow = res["LP 1"]["growth"]
    dt_r, dt_c = 25.0, 14.0
    a_ti, a_al = 9.0e-6, 23.6e-6
    rt = (R["lpc-r1"].tip_in + R["lpc-r1"].tip_out) / 2
    f, s_, st_ = C.blade_pull(R["lpc-r1"], taper(R["lpc-r1"]), ti.rho, n1, 0.8)
    rotor_ = grow + st_ / 114000 + a_ti * dt_r * rt
    case_ = a_al * dt_c * rt
    over = (red1 / n1) ** 2 - 1
    c.add("LP stage 1 tip gap left at the speed limit", 0.8 - (grow + st_ / 114000) * over, 0.4, "mm", "min",
          f"0.8 mm drawn at running speed. Rotor grows {grow:.2f} mm by spin, blade {st_/114000:.2f}, heat {a_ti*dt_r*rt:.2f}; case {case_:.2f}. Set the gap to {0.8+rotor_-case_:.2f} mm when building cold")
    ge = BEVEL
    re = ge["m"] / 2 * math.hypot(ge["z1"], ge["z2"])
    rm = (re - ge["b"] / 2) / re
    start = 400.0
    ft = start * 1000 / (ge["m"] * ge["z1"] / 2 * rm)
    c.add("Bevel gear tooth bending at start", ft / (ge["b"] * ge["m"] * rm) * 1.5 / 0.28, 600, "MPa", basis=f"{start:.0f} Nm starting torque at the HP shaft, geometry factor 0.28, load factors 1.5; carburised steel, few cycles", source="assumed")
    ratio = ge["z1"] / ge["z2"]
    k_ = math.sqrt(38**2 + 28**2) / 4000
    f1 = math.pi / 2 * k_ / 0.371**2 * math.sqrt(206e9 / 7850)
    c.add("Radial drive shaft whirling speed over the highest it can turn", f1 * 60 / (red2 * ratio), 1.25, "x", "min", f"38 x 28 mm tube, 371 mm between bearings, {f1*60:,.0f} rpm against {red2*ratio:,.0f}; runs at {n2*ratio:,.0f} rpm")
    ys, xs = [], np.linspace(G.GN0 + 4, G.GN1 - 4, 60)
    for x in xs:
        a = math.atan((H(x + 0.5) - H(x - 0.5)))
        lo, hi = 20.0, 220.0
        for _ in range(40):
            m__ = (lo + hi) / 2
            px, pr = x - math.sin(0.93 * a) * m__, H(x) + math.cos(0.93 * a) * m__
            lo, hi = (m__, hi) if pr < T(px) else (lo, m__)
        q = np.clip((x - math.sin(0.93 * a) * lo / 2 - STRUT["le"]) / c_, 0, 1)
        t = (11 * float(half(THICK, q)) + float(half(THICK6, q))) * 2 if 0 < q < 1 else 0.0
        ys.append(math.pi * (H(x) + pr) * lo - t * lo)
    ys = np.array(ys)
    lin = np.interp(xs, [xs[0], xs[-1]], [ys[0], ys[-1]])
    c.add("Gooseneck: passage area away from an even change", abs(ys / lin - 1).max() * 100, 10, "%", basis="Area square to the flow less the 12 struts, against a straight line from booster exit to core inlet")

    c.note(f"From the CAD: LP front rotor {e.inertia('LP')[0]:.0f} kg and {e.inertia('LP')[1]:.1f} kg m2 (the torsional model assumed 13), HP compressor rotor {e.inertia('HP')[0]:.0f} kg and {e.inertia('HP')[1]:.2f} kg m2, "
           f"stationary and rotating parts together {e.s.total_mass():.0f} kg.")
    c.note(f"The basis gives a net aft load of {max(p['hp'] for p in th.values())/1000:.0f} kN on the HP rotor. No. 3 ball bearing would last about {train.ball_bearing(max(p['hp'] for p in th.values()), 22, 22.225, 201.0, 35.0, n2)[0]:.0f} hours under it; it needs 15 kN or less. "
           "The engine maker balances this with the pressure behind the compressor; the cavity pressures must be confirmed.")
    c.note("Stages 3 to 5, the core compressor, bearings and gears stand for existing engine parts. Their real dimensions, materials and life limits belong to the engine maker.")
    c.note("Temperatures of discs and cases are estimates from the cycle. Thermal stress, slot and bolt hole peaks and fatigue life need finite element work.")
    c.note("The gap between neighbouring balls in No. 1 bearing is 2.5 mm, which leaves the cage only 1.7 mm of metal between pockets. A bearing maker may prefer 22 balls.")
    return c.save()


# ================================================================ what turns, for the viewer
TURNING = {"LP": ("blisk1", "blisk2", "lpc_hub", "booster_drum", "vent_seal", "stub", "stub_plug", "lp_nut1", "oil_separator"), "HP": ("front_shaft", "spool12", "disc3", "drum")}
LOOKS_TURNING = ("rotor", "blade", "blisk", "drum", "disc", "shaft", "spool", "runner", "rotating", "gear", "lock washer", "nut", "ball", "roller", "cage", "inner ring", "separator", "retaining ring")


def spinning(e):
    """Which placements turn with which shaft: {"lp": {part: "all" or [indices]}, "hp": ..., "lp_cage": ..., "hp_cage": ...}.

    Parts are marked when they are built. Hardware is then checked against geometry: a fastener turns if the metal just under its
    head or nut lies inside the outline of a turning part."""
    items = e.s.items
    turns = {}
    for g, rows in e.group.items():
        for pn, a, b in rows:
            cage = items[pn].name.endswith((", ball", ", roller", ", cage"))
            turns.setdefault(g.lower() + ("_cage" if cage else ""), {}).setdefault(pn, set()).update(range(a, b))

    def inside(poly, x, r):
        hit = False
        for (x1, r1), (x2, r2) in zip(poly, poly[1:] + poly[:1]):
            if (r1 > r) != (r2 > r) and x < x1 + (r - r1) / (r2 - r1) * (x2 - x1):
                hit = not hit
        return hit
    polys = {g: [G.flat(P[k]) for k in ks] for g, ks in TURNING.items()}
    polys["HP"].append([(1400.0, 183.0), (1400.0 + HOT["rotor"], 183.0), (1400.0 + HOT["rotor"], 208.0), (1400.0, 208.0)])       # flange of the hot half
    odd = []
    for pn, it in items.items():
        if it.kind != "std":
            continue
        for g in TURNING:
            geo = set()
            for i, m in enumerate(it.mats):
                q = m @ np.array([0, 0, -2.5, 1.0])
                x, r = q[0] - L.X_ENG, math.hypot(q[1], q[2] - L.Z_CL)
                if abs(m[0, 2]) > 0.9 and any(inside(o, x, r) for o in polys[g]):
                    geo.add(i)
            if geo != turns.get(g.lower(), {}).get(pn, set()):
                odd.append((pn, g, sorted(geo ^ turns.get(g.lower(), {}).get(pn, set()))[:6]))
    known = {pn for v in turns.values() for pn in v}
    missing = [f"{it.pn} {it.name}" for it in items.values() if it.pn not in known and it.kind != "std" and any(w in it.name.lower() for w in LOOKS_TURNING)]
    out = {k: {pn: "all" if len(v) == len(items[pn].mats) else sorted(v) for pn, v in turns.get(k, {}).items()} for k in ("lp", "hp", "lp_cage", "hp_cage")}
    return out, odd, missing


SECTIONS = dict(inlet=(100, inlet), lpc_static=(200, lpc_static), lpc_rotor=(300, lpc_rotor), lp_shaft=(400, lp_shaft), frame=(500, frame_parts), sump=(600, sump), igb=(700, igb), hp_rotor=(800, hp_rotor), hpc_case=(900, hpc_case), hpc_fixed=(1000, hpc_fixed), hpc_variable=(1100, hpc_variable), vsv_drive=(1200, vsv_drive),
                bleed=(1300, bleed_valves), oil=(1400, oil))


def build(only=None):
    s = ColdSub("engine_cold", "EC")
    e = Engine(s)
    for k, (n, fn) in SECTIONS.items():
        if only and k not in only:
            continue
        s.n = n
        fn(e)
    for g in sorted(e.group):
        print(g, "rotor mass %.1f kg, polar inertia %.2f kg m2" % e.inertia(g))
    if not only:
        checks(e)
    s.close()
    spin, odd, missing = spinning(e)
    (BUILD / s.key / "spin.json").write_text(json.dumps(spin), encoding="utf-8")
    print("turning parts:", {k: len(v) for k, v in spin.items()}, "| marking disagrees with geometry:", odd or "nowhere")
    if "-v" in sys.argv:
        print("not turning, by name worth a look:", *missing, sep="\n  ")
    return e


if __name__ == "__main__":
    build([a for a in sys.argv[1:] if a != "-v"])

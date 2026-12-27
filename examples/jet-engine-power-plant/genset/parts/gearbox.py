"""Main reduction gearbox: 37/103 double helical gears, tilting pad and sleeve bearings, split casing, oil system, main oil pump, barring gear.

Two shaft axes run along X at the split height Z = 1950: the pinion at Y = 0 and the wheel at Y = 700. Most parts are drawn about
their own axis and then placed. Angles are in degrees from +Y (toward the wheel) turning toward +Z (up), right-handed about +X.
The engine turns the pinion the falling-angle way, so the wheel turns the rising-angle way and the teeth in mesh move down.
"""
from __future__ import annotations

import hashlib

from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from build123d import GeomType

from ..kit import *
from ..kit import _hex, _single
from .. import layout as L
from .. import live


class Lite(Sub):
    """The usual part registry with lighter display meshes. The CAD solids are the same; only the triangles shown on screen are fewer."""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.look = {}

    def add(self, name, shape, at=None, *, ang=0.6, fine_r=(), snug=(), **kw):
        """ang: largest turn between neighbouring facets, radians. fine_r: bores along X that another part fills exactly, as (radius, y, z).
        On screen only, they are drawn smoothly and 0.25 mm large, so the two surfaces do not flicker through each other in a cut view.
        snug: diameters of bolt holes in any direction to draw 0.2 mm large for the same reason; otherwise a stud in a tapped hole looks like an empty hole."""
        self.look[kw.get("pn") or f"{self.prefix}-{self.n + 1}"] = (ang, fine_r, snug)
        return super().add(name, shape, at, **kw)

    def _publish(self, it):
        ang, fine_r, snug = self.look.get(it.pn, (0.5, (), ()))
        tol = it.tol or min(max(it.shape.bounding_box().diagonal / 1500, 0.06), 2.5)
        if fine_r:
            for f in it.shape.faces():
                if f.geom_type == GeomType.CYLINDER and any(abs(f.radius - r[0]) < 0.02 for r in fine_r):
                    BRepMesh_IncrementalMesh(f.wrapped, 0.05, False, 0.12, False)
        bores = []
        for f in it.shape.faces() if snug else ():
            if f.geom_type == GeomType.CYLINDER and any(abs(2 * f.radius - d) < 0.02 for d in snug):
                BRepMesh_IncrementalMesh(f.wrapped, 0.05, False, 0.25, False)
                c = BRepAdaptor_Surface(f.wrapped).Cylinder().Axis()
                p, d = c.Location(), c.Direction()
                bores.append((f.radius, np.array([p.X(), p.Y(), p.Z()]), np.array([d.X(), d.Y(), d.Z()])))
        v, n, t = live.mesh(it.shape, tol, ang)
        for r, p, d in bores:
            q = v - p
            q = q - np.outer(q @ d, d)
            m = np.linalg.norm(q, axis=1)
            on = abs(m - r) < 0.02
            v[on] += q[on] / m[on, None] * 0.2
        for r, y, z in fine_r:
            d = np.hypot(v[:, 1] - y, v[:, 2] - z)
            on = abs(d - r) < 0.02
            v[on, 1:] = (v[on, 1:] - (y, z)) * ((r + 0.25) / r) + (y, z)
        live.write_part(self.key, it.pn, dict(name=it.name, spec=it.spec, finish=it.finish, mass=round(it.mass, 5), note=it.note, cover=it.cover, explode=it.explode), v, n, t, it.mats)
        it.dirty = False


G = L.GEAR
ZC, YP, YW = L.Z_CL, L.Y_ENG, L.Y_GEN
AT_P, AT_W = Location((0, YP, ZC)), Location((0, YW, ZC))
STEEL = "A572-50"
# Strength of the sections as they really are, tensile and yield in MPa. A thick forging never reaches the values of a small test bar.
CORE = (900.0, 600.0)                                   # 18CrNiMo7-6 below the case, sections of 200 to 390 mm, about 28 HRC
FORGED = (800.0, 550.0)                                 # 34CrNiMo6 quenched and tempered, 500 to 750 mm diameter
BLOCK = 290.0                                           # yield of plate 100 to 150 mm thick, where ASTM A572 stops at grade 42
BASIS = json.loads((BUILD / "basis.json").read_text(encoding="utf-8"))

# how far each layer lifts when the model is pulled apart
UP_HOOD, UP_CAP, UP_BRG, UP_ROTOR, UP_LOWBRG = (0, 0, 2100), (0, 0, 1500), (0, 0, 1150), (0, 0, 700), (0, 0, 330)

# ---------------------------------------------------------------- teeth
J_BN = 0.40                                             # normal backlash as drawn, mm
THIN = J_BN / math.cos(math.radians(G.alpha_n)) / 2     # taken off the normal tooth thickness of each gear, mm

# ---------------------------------------------------------------- journal bearings, as solved in calc/bearings.py
BX = L.PINION_BRG_X[1]                                  # 480, all four bearings
_ld = BASIS["gear"]["loads"]
A_PIN = round(180 - math.degrees(math.atan2(_ld["ft"], _ld["fr"])), 2)                                             # up and away from the wheel
A_WHL = round(math.degrees(math.atan2(-_ld["ft"] / 2 - BASIS["lateral"]["wheel"]["mass"] * 9.81 / 2, _ld["fr"] / 2)), 2)     # down and away
R_HSG = 190.0                                           # one housing bore for all four bearings, 380 dia
HSG = (369.2, 590.8)                                    # housing and cap width along X
PAD_ARC, PAD_PIV = 60.0, 0.58
PIVOTS = [A_PIN + 36 + 72 * i for i in range(5)]
GAPS = [p - 31.2 for p in PIVOTS]                       # middle of the space after each pad
SPLIT_P = PIVOTS[4] - 72 - 18                           # carrier joint 18 degrees clear of the nearest pivots, 14 degrees off level
SPLIT_W = A_WHL + 90                                    # sleeve joint square to the load


# ================================================================ drawing helpers
def pol(r, a):
    return r * math.cos(math.radians(a)), r * math.sin(math.radians(a))


def loop(items, x=0.0) -> Wire:
    """Closed outline in a plane across the shafts. Items are (y, z) corners, or ((y, z) on the arc, (y, z) end) for arcs."""
    v = lambda p: Vector(x, p[0], p[1])
    cur, edges = items[0], []
    for it in list(items[1:]) + [items[0]]:
        if isinstance(it[0], tuple):
            edges.append(Edge.make_three_point_arc(v(cur), v(it[0]), v(it[1])))
            cur = it[1]
        else:
            if math.dist(cur, it) > 1e-6:
                edges.append(Edge.make_line(v(cur), v(it)))
            cur = it
    return Wire(edges)


def prism(x0, x1, outer, holes_=()) -> Solid:
    """Plate or bar of constant section along X. Outlines as in loop(); a hole may also be (y, z, diameter)."""
    inner = [Wire.make_circle(h[2] / 2, Plane((x0, h[0], h[1]), x_dir=(0, 1, 0), z_dir=(1, 0, 0))) if len(h) == 3 and not isinstance(h[0], tuple) else loop(h, x0)
             for h in holes_]
    return Solid.extrude(Face(loop(outer, x0), inner), Vector(x1 - x0, 0, 0))


def sector(x0, x1, r0, r1, a0, a1, c0=(0.0, 0.0), c1=(0.0, 0.0)) -> Solid:
    """Curved block between two radii and two angles. c0 and c1 shift the centres of the inner and outer arcs."""
    p = lambda r, a, c: (c[0] + pol(r, a)[0], c[1] + pol(r, a)[1])
    am = (a0 + a1) / 2
    return prism(x0, x1, [p(r0, a0, c0), p(r1, a0, c1), (p(r1, am, c1), p(r1, a1, c1)), p(r0, a1, c0), (p(r0, am, c0), p(r0, a0, c0))])


def disc(x0, x1, r1, r0=0.0, y=0.0, z=0.0) -> Solid:
    """Round or ring along X."""
    return tube(2 * r1, 2 * r0, x1 - x0).moved(frame((x0, y, z), (1, 0, 0)))


def radial(x, a, r0, r1, d) -> Solid:
    """Round bar pointing outward from the axis at angle a."""
    y, z = pol(1, a)
    return rod(d, r1 - r0).moved(frame((x, y * r0, z * r0), (0, y, z)))


def out_from(x, a, r) -> Location:
    """Placement on a cylinder about the axis, +Z outward."""
    y, z = pol(1, a)
    return frame((x, y * r, z * r), (0, y, z))


def half(shape, a, upper=True):
    """The part of a ring on one side of a joint plane through the axis; a is the angle of the joint."""
    b = shape.bounding_box()
    r = 2 * max(abs(b.min.Y), abs(b.max.Y), abs(b.min.Z), abs(b.max.Z))
    k = box(b.min.X - 1, b.max.X + 1, -r, r, 0 if upper else -r, r if upper else 0).moved(Location((0, 0, 0), (a, 0, 0)))
    return _single(shape.intersect(k))


FIT = 0.2                                               # added to the diameter of seats cut at an angle, so neighbours do not share a face exactly


def seats(shape, locs, d, depth, head, up):
    """Screw seats inside a part: a hole of diameter d below each seat and a pocket for the head above it."""
    tool = fuse(rod(d, depth).moved(Location((0, 0, -depth))), rod(head, up + 0.05).moved(Location((0, 0, -0.05))))
    return cut(shape, *[tool.moved(q) for q in locs])


def spin(a) -> Location:
    return Location((0, 0, 0), (a, 0, 0))


NUT_HIGH = {24: 23.9, 30: 28.6}                         # height of ISO 4033 high nuts. Above M16 a class 12 nut exists only in this height


def strong_nuts(s, d, locs, grade, explode=None):
    """Hardened washers with nuts of the class that belongs to the bolt: class 10 for 10.9, class 12 for 12.9. Placements on the seat, +Z outward. Returns the height."""
    wt = ISO[d][5]
    s.std(f"W-M{d}-300HV", f"Washer M{d}, ISO 7089, 300 HV", lambda: washer(d), locs, mat="42CrMo4", explode=explode)
    up = [q * Location((0, 0, wt)) for q in locs]
    s.look[f"N-M{d}-{12 if grade == '12.9' else 10}"] = (0.5, (), (d,))
    if grade == "12.9":
        h = NUT_HIGH[d]
        s.std(f"N-M{d}-12", f"High nut M{d}, ISO 4033, class 12", lambda: cut(_hex(ISO[d][1], h), rod(d, h + 2).moved(Location((0, 0, -1)))), up, mat="12.9", explode=explode)
        return wt + h
    s.std(f"N-M{d}-10", f"Hex nut M{d}, ISO 4032, class 10", lambda: hex_nut(d), up, mat="10.9", explode=explode)
    return wt + ISO[d][3]


def strong_studs(s, d, locs, grip, embed, grade, explode=None):
    """Studs in tapped holes with matching nuts, one and a half threads standing out of the nut. Placements on the nut seat, +Z outward."""
    ln = math.ceil(embed + grip + strong_nuts(s, d, locs, grade, explode) + 1.5 * ISO[d][0])
    s.std(f"ST-M{d}x{ln}-{grade}", f"Stud M{d} x {ln}", lambda: stud(d, ln), [q * Location((0, 0, -(grip + embed))) for q in locs], mat=grade, explode=explode)
    return ln


def polar_inertia(shape, rho=7850.0) -> float:
    """About the X axis through the origin of the part, kg m2."""
    from OCP.BRepGProp import BRepGProp
    from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt
    from OCP.GProp import GProp_GProps
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, g)
    return g.MomentOfInertia(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0))) * 1e-15 * rho


# ================================================================ teeth
def tooth_space(z, mn, beta, alpha_n, ha, hf, rho, thin_n, shift=0.0, n_inv=9, n_tro=15):
    """Half of a tooth space in the plane of rotation, as cut by a hob: the fillet left by the rounded hob tip (a true trochoid), then the involute.

    The hob is a rack with pressure angle alpha_n in the normal plane. Rolling the pitch line without slip, a rack point cuts the gear
    where its surface normal passes through the pitch point. Returns [(radius, angle)] for fillet and flank, and the radii."""
    cb = math.cos(beta)
    an = math.radians(alpha_n)
    at = math.atan(math.tan(an) / cb)
    r = z * mn / cb / 2
    rb, ra = r * math.cos(at), r + (ha + shift) * mn
    w0 = (math.pi * mn / 2 + thin_n) / 2                                     # half width of the hob tooth on its datum line
    hc = (hf - rho) * mn                                                     # depth of the centre of the tip radius
    xc = w0 - hc * math.tan(an) - rho * mn / math.cos(an)
    if xc < 0 or hc + rho * mn * math.sin(an) - shift * mn > r * math.sin(at) ** 2:
        raise ValueError("hob tip radius does not fit, or the root would be undercut")
    fillet = []
    for psi in np.linspace(math.pi / 2, an, n_tro):
        xt, h = (xc + rho * mn * math.cos(psi)) / cb, hc + rho * mn * math.sin(psi) - shift * mn
        roll = h * math.cos(psi) * cb / math.sin(psi) - xt                   # rack travel at which this point cuts
        fillet.append((math.hypot(r - h, xt + roll), math.atan2(xt + roll, r - h) - roll / r))
    inv = lambda a: math.tan(a) - a
    st = (math.pi * mn / 2 - thin_n + 2 * shift * mn * math.tan(an)) / cb    # tooth thickness on the pitch circle
    flank = [(R, math.pi / z - (st / (2 * r) + inv(at) - inv(math.acos(rb / R)))) for R in np.linspace(fillet[-1][0], ra, n_inv)]
    return fillet, flank, dict(r=r, rb=rb, ra=ra, rf=r - (hf - shift) * mn, form=fillet[-1][0], st=st)


def gear_face(z, bore, first, args, fine=True) -> Face:
    """Full toothed section across the axis at X = 0. first is the angle of the middle of one tooth space, radians."""
    fillet, flank, d = tooth_space(z, *args) if fine else tooth_space(z, *args, n_inv=6, n_tro=8)
    at = lambda R, a: Vector(0, R * math.cos(a), R * math.sin(a))
    fit = (lambda pts: Edge.make_spline_approx(pts, tol=0.002, max_deg=8)) if fine else Edge.make_spline
    edges, p = [], 2 * math.pi / z
    for k in range(z):
        c = first + k * p
        a0, a1 = c + flank[-1][1], c + p - flank[-1][1]
        f1, f2 = [at(R, c - a) for R, a in reversed(fillet)], [at(R, c + a) for R, a in fillet]
        edges += [fit([at(R, c - a) for R, a in reversed(flank)]), fit(f1), Edge.make_line(f1[-1], f2[0]), fit(f2), fit([at(R, c + a) for R, a in flank]),
                  Edge.make_three_point_arc(at(d["ra"], a0), at(d["ra"], (a0 + a1) / 2), at(d["ra"], a1))]
    inner = [Wire.make_circle(bore / 2, Plane((0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))] if bore else []
    return Face(Wire(edges), inner)


def tip_break(x, side, ra, c):
    """Tool that chamfers the tooth tips at an end face x whose outside is toward side."""
    return rev([(x + side * 2, ra - c - 2), (x - side * (c + 2), ra + 2), (x + side * 2, ra + 2)])


@memo
def toothed(z, bore, first, hand, face, gap, chamfer, args):
    """The two helices of one gear, mirrored about X = 0, with chamfered tooth ends. hand +1: right hand on the +X side.
    args: module, helix angle (radians), pressure angle, addendum, dedendum and hob tip radius factors, thinning."""
    d = tooth_space(z, *args)[2]
    twist = math.degrees(face * math.tan(args[1]) / d["r"]) * hand
    h = Solid.extrude_linear_with_rotation(gear_face(z, bore, first, args), (0, 0, 0), (face, 0, 0), twist).moved(Location((gap / 2, 0, 0)))
    h = cut(h, tip_break(gap / 2 + face, 1, d["ra"], chamfer), tip_break(gap / 2, -1, d["ra"], chamfer))
    return Compound(children=[h, h.mirror(Plane.YZ)])


TEETH = (G.mn, float(G.beta), G.alpha_n, G.ha, G.hf, G.rho, THIN)


# ================================================================ rotating parts
@memo
def pinion_solid(teeth_args, r_neck, bore, hs, x_face, flange_t, dims):
    """Pinion, shaft and coupling flange in one piece. A tooth is centred on +Y at the inner end of each helix, toward the wheel."""
    x_out, x_clutch, x_journal, x_step = dims
    b, z, end = bore / 2, 37, 295.0
    t = toothed(z, bore, math.pi / z, 1, 250.0, 90.0, 3.0, teeth_args)
    r_gap = tooth_space(z, *teeth_args)[2]["rf"] - 1.5
    left = rev([(-x_out, b), (-x_out, 62), (-x_out + 3, 65), (-x_clutch, 65), (-x_clutch, 88), (-x_clutch + 2, 90), (-x_journal, 90), (-x_journal, 107), (-x_journal + 3, 110),
                (-x_step, 110), (-x_step, 130), (-end, 130), (-end, 160), (-end + 4, 160), (-end + 4, b)], radii={3: 3, 6: 5, 9: 5, 11: 8})
    mid = rev([(-45, b), (-45, r_gap), (45, r_gap), (45, b)])
    f0 = x_face - flange_t
    right = rev([(end - 4, b), (end - 4, 160), (end, 160), (end, 130), (x_step, 130), (x_step, 110), (x_journal - 3, 110), (x_journal, 107), (x_journal, r_neck), (f0, r_neck),
                 (f0, hs["od"] / 2 - 1.5), (f0 + 1.5, hs["od"] / 2), (x_face - 1.5, hs["od"] / 2), (x_face, hs["od"] / 2 - 1.5), (x_face, hs["spigot"] / 2 + 1),
                 (x_face - 1, hs["spigot"] / 2), (x_face - 6, hs["spigot"] / 2), (x_face - 6, b)], radii={3: 8, 5: 5, 8: 4, 9: 6})
    p = fuse(*t.solids(), left, mid, right)
    holes_f = [axial(f0 - 1, x_face + 1, *pol(hs["bc"] / 2, 360 / hs["bolts"] * i), 25.0) for i in range(hs["bolts"])]
    plugs = [axial(-x_out - 1, -x_out + 16, 0, 0, 72.0), axial(x_face - 20, x_face, 0, 0, 72.0)]
    ends = [axial(-x_out - 1, -x_out + 28, *pol(49, 60 * i + 30), 12.0) for i in range(6)]
    notch = box(-690, -676, 86.5, 95, -6, 6)
    return cut(p, *holes_f, *plugs, *ends, notch)


def axial(x0, x1, y, z, d) -> Solid:
    return rod(d, x1 - x0).moved(frame((x0, y, z), (1, 0, 0)))


@memo
def wheel_shaft_solid(ls, x_face, flange_t, dims, seat):
    """Wheel shaft with its coupling flange and thrust collar forged on. The rim is shrunk onto the middle against the shoulder at X = -295."""
    r_neck, x_journal, x_jp, x_step, collar, r_collar, r_tail, x_end = dims
    r_seat = seat / 2
    f0 = x_face + flange_t
    o, sp = ls["od"] / 2, ls["spigot"] / 2
    s = rev([(x_face - 8, 0), (x_face - 8, sp - 1), (x_face - 7, sp), (x_face, sp), (x_face, o - 2), (x_face + 2, o), (f0 - 2, o), (f0, o - 2), (f0, r_neck), (-x_journal, r_neck),
             (-x_journal, 140), (-x_step, 140), (-x_step, 200), (-311, 200), (-311, r_seat + 13), (-309, r_seat + 15), (-295, r_seat + 15), (-295, r_seat), (289, r_seat), (292, r_seat - 3),
             (292, 200), (x_step, 200), (x_step, 140), (x_jp, 140), (x_jp, 120), (collar[0], 120), (collar[0], r_collar - 1), (collar[0] + 1, r_collar),
             (collar[1] - 1, r_collar), (collar[1], r_collar - 1), (collar[1], r_tail), (x_end - 3, r_tail), (x_end, r_tail - 3), (x_end, 0)],
            radii={8: 25, 10: 8, 11: 8, 13: 20, 20: 20, 22: 8, 24: 6, 25: 4, 30: 6})
    bolt = [axial(x_face - 1, f0 + 1, *pol(ls["bc"] / 2, 360 / ls["bolts"] * i), 43.0) for i in range(ls["bolts"])]
    spl = axial(x_end - 62, x_end + 1, 0, 0, 56.0)
    notch = box(-690, -676, r_neck - 3.5, r_neck + 5, -6, 6)
    return cut(s, *bolt, spl, notch)


@memo
def rim_solid(teeth_args, seat):
    """Wheel rim: a carburised ring with both helices. A tooth space is centred on -Y at the inner end of each helix, where the pinion tooth sits."""
    z = 103
    t = toothed(z, seat, math.pi, -1, 250.0, 90.0, 3.0, teeth_args)
    r_gap = tooth_space(z, *teeth_args)[2]["rf"] - 3.0
    r = fuse(*t.solids(), rev([(-45, seat / 2), (-45, r_gap), (45, r_gap), (45, seat / 2)]))
    lift = [axial(a, b, *pol(410, 90 * i + 45), 30.0) for i in range(4) for a, b in ((-296, -250), (250, 296))]
    bal = [axial(a, b, *pol(445, 15 * i), 16.0) for i in range(24) for a, b in ((-296, -273), (273, 296))]
    lead = rev([(-296, seat / 2 - 1), (-296, seat / 2 + 5), (-290, seat / 2 - 1)]), rev([(296, seat / 2 - 1), (296, seat / 2 + 5), (290, seat / 2 - 1)])
    return cut(r, *lift, *bal, *lead)


HS_FLANGE_T, WHEEL_FLANGE_T = 40.0, 48.0                # coupling flanges of pinion and wheel. No thicker, or a nut would not pass between the stud ends and the end cover
PINION_DIMS = (775.0, 700.0, 606.0, 346.0)                    # shaft end, clutch seat, journal end, journal shoulder (|X|)
WHEEL_DIMS = (165.0, 615.0, 611.5, 350.0, (635.0, 675.0), 200.0, 100.0, 742.0)
SEAT = 640.0


def tooth_span(z):
    """Base tangent length for checking tooth thickness with a flange micrometer: (teeth spanned, mm)."""
    inv = lambda a: math.tan(a) - a
    an, at = math.radians(G.alpha_n), float(G.alpha_t)
    k = round(z * inv(at) / inv(an) * G.alpha_n / 180 + 0.5)
    return k, G.mn * math.cos(an) * (math.pi * (k - 0.5) + z * inv(at)) - THIN * math.cos(an)


def rotors(s: Sub):
    s.say("Cutting the pinion: 37 teeth in two opposite helices, ground after hardening.")
    s.add("Pinion with integral shaft", pinion_solid(TEETH, 102.5, 60.0, L.HS_FLANGE, L.HS_FLANGE_X, HS_FLANGE_T, PINION_DIMS), AT_P, mat="18CrNiMo7-6", tol=0.5, ang=0.7, snug=(25,), explode=UP_ROTOR,
          note="37 teeth, module 9, 25.84 degree helix, both hands. One forging with its shaft and coupling flange, so nothing can slip at 5,011 rpm. "
               f"It is left free to float endways so the two helices share the load. Span over {tooth_span(37)[0]} teeth {tooth_span(37)[1]:.2f} mm.")
    s.add("Pinion bore plug", rev([(0, 0), (0, 36), (12, 36), (12, 0)]), [AT_P * Location((-775 + 3, 0, 0)), AT_P * Location((790 - 19, 0, 0))], mat="42CrMo4", explode=UP_ROTOR,
          note="Seals the 60 mm centre bore. Oil trapped in a hollow shaft would throw it out of balance.")
    s.say("Cutting the wheel: 103 teeth. No pair of teeth meets again until every other pair has met.")
    s.add("Wheel rim", rim_solid(TEETH, SEAT), AT_W, mat="18CrNiMo7-6", tol=0.5, ang=0.7, fine_r=((SEAT / 2, 0.0, 0.0),), explode=UP_ROTOR,
          note="103 teeth. A separate ring, because a solid 4 tonne blank would not harden evenly. Heated to 160 C and shrunk onto the shaft, then the teeth are ground on the shaft's own journals. " f"Span over {tooth_span(103)[0]} teeth {tooth_span(103)[1]:.2f} mm.")
    s.add("Wheel shaft", wheel_shaft_solid(L.LS_FLANGE, L.LS_FLANGE_X, WHEEL_FLANGE_T, WHEEL_DIMS, SEAT), AT_W, mat="34CrNiMo6", snug=(43,), explode=UP_ROTOR,
          note="Carries the shrunk rim, the generator coupling flange and the thrust collar. The far end drives the main oil pump.")


# ================================================================ pinion bearings: five tilting pads
R_J, CB_P, CP_P = 110.0, 0.21, 0.28                     # journal radius, film at the pivot, film the pad is bored for (preload 0.25)
R_BACK, R_BORE = 144.0, 149.0                           # back of the pads, bore of the carrier
R_BALL, R_CUP, R_TOUCH = 60.0, 60.5, 139.0              # pivot ball and socket radii; where they touch
CAR, PLATE = 111.0, 14.0                                # half length of the bearing body, thickness of the end plates
LEAD, TRAIL = PAD_ARC * PAD_PIV, -PAD_ARC * (1 - PAD_PIV)       # pad ends measured from the pivot; the leading edge is at the larger angle


@memo
def pad_parts(rj, cb, cp, r_back, lead, trail, r_touch, r_cup):
    """One pad with its pivot on local +Y: babbitt, steel back and hardened socket."""
    off, ri = cb - cp, rj + cp                          # the pad bore is centred slightly past the shaft centre, which gives the preload
    lining = sector(-110, 110, ri, ri + 2.5, trail, lead, (off, 0), (off, 0))
    back = sector(-110, 110, ri + 2.5, r_back, trail, lead, (off, 0), (0, 0))
    a_t = lead - 0.75 * (lead - trail)
    back = cut(back, radial(0, 0, r_back - 14, r_back + 5, 48.0), *[axial(x0, x0 + 72, *pol(118.5, a_t), 6.5) for x0 in (-111, 39)],
               radial(0, 0, r_back - 22, r_back, 8.0))
    socket = cut(radial(0, 0, r_back - 14, r_back + 0.5, 48.0), Solid.make_sphere(r_cup).moved(Location((0, r_touch + r_cup, 0))))
    return Compound(children=[lining, back, socket])


def joint_frames(split, r, h, x):
    """Seats of screws that hold two bearing halves together, heads in the upper half, on both sides of the shaft."""
    e, n = pol(1, split), pol(1, split + 90)
    return [frame((xx, sg * e[0] * r + n[0] * h, sg * e[1] * r + n[1] * h), (0, *n)) for sg in (1, -1) for xx in x]


def body_joint(ring, split, r):
    """Screw, dowel, locating pin and end plate holes shared by the tilting pad carrier and the sleeve bearing. Returns both halves."""
    up, lo = half(ring, split, True), half(ring, split, False)
    q = joint_frames(split, r, 35.0, (-70, 70))
    up = seats(up, q, 17.5, 60, 26, 80)
    lo = holes(lo, q, 16.0 + FIT, 35 + 28)
    pins = [rod(12 + FIT, 40.2).moved(f * Location((0, 0, -0.1))) for f in dowel_frames(split, r)]
    up, lo = cut(up, *pins, radial(60, 90, R_HSG - 13, R_HSG + 1, 20 + FIT)), cut(lo, *pins)
    scr = [axial(x0, x0 + 17, *pol(170, split + 22.5 + 45 * i), 8.0 + FIT) for i in range(8) for x0 in (-CAR - 0.5, CAR - 16.5)]
    return cut(up, *scr[:8]), cut(lo, *scr[8:])


def dowel_frames(split, r):
    e, n = pol(1, split), pol(1, split + 90)
    return [frame((x, sg * e[0] * r - n[0] * 20, sg * e[1] * r - n[1] * 20), (0, *n)) for sg, x in ((1, 95), (-1, -95))]


@memo
def carrier(pivots, gaps, split, r_bore, r_out, half_len):
    """Split ring that holds the five pivots and feeds the five spray bars from a groove round its outside."""
    c = cut(disc(-half_len, half_len, r_out, r_bore), disc(-12, 12, r_out + 1, r_out - 9))
    c = cut(c, *[radial(0, a, r_bore - 6, r_bore + 14, 40 + FIT) for a in pivots], *[radial(0, a, r_bore - 6, r_out - 5, 12 + FIT) for a in gaps])
    return Compound(children=list(body_joint(c, split, 169.5)))


@memo
def end_plate(r_in, r_out, t, split, ports, notches, side):
    """Split ring that closes one end of a bearing. It overlaps the housing face, which holds the bearing endways.
    ports: (radius, angle, diameter) drain holes. notches: (radius, angle, width) open slots at the bore for wires and oil. side: the end it fits, +1 or -1."""
    c = disc(0, t, r_out, r_in)
    c = cut(c, *[axial(-1, t + 1, *pol(r, a), d) for r, a, d in ports],
            *[box(-1, t + 1, r_in - 4, r, -w / 2, w / 2).moved(spin(a)) for r, a, w in notches])
    c = holes(c, [frame((t if side > 0 else 0, *pol(170, split + 22.5 + 45 * i)), (side, 0, 0)) for i in range(8)], 9.0, t + 1, cbore=(15, 8.5))
    return Compound(children=[half(c, split, True), half(c, split, False)])


@memo
def spray_bar(r0, r_bore, reach):
    """Oil bar between two pads, pivot direction local +Y, with its feed stem screwed into the carrier."""
    b = fuse(axial(-reach, reach, r0, 0, 14), radial(0, 0, r0, r_bore + 16, 12))
    b = cut(b, axial(-reach + 6, reach - 6, r0, 0, 8), radial(0, 0, r0, r_bore + 17, 7))
    return cut(b, *[radial(x, 180, -r0, -r0 + 9, 2.5) for x in np.linspace(-reach + 14, reach - 14, 8)])


def bearing_places(at):
    return [at * Location((x, 0, 0)) for x in L.PINION_BRG_X]


def pinion_bearings(s: Sub):
    s.say("Building the pinion bearings: five pads each, free to tilt so the oil film stays steady at high speed.")
    at = bearing_places(AT_P)
    lining, back, socket = pad_parts(R_J, CB_P, CP_P, R_BACK, LEAD, TRAIL, R_TOUCH, R_CUP).solids()
    ball = _single(radial(0, 0, R_TOUCH - 4, R_BORE + 12, 40).intersect(Solid.make_sphere(R_BALL).moved(Location((0, R_TOUCH + R_BALL, 0)))))
    shim = radial(0, 0, R_BORE + 12, R_BORE + 14, 40)
    for nm, ang, ex in (("upper", [PIVOTS[4] - 72, PIVOTS[4], PIVOTS[0]], UP_BRG), ("lower", [PIVOTS[1], PIVOTS[2]], UP_LOWBRG)):
        ex = tuple(np.array(ex) * 0.93)
        q = [a * spin(t) for a in at for t in ang]
        s.add(f"Pinion bearing pad, {nm} half", back, q, mat="42CrMo4", explode=ex,
              note="Carries the pinion on an oil film 0.05 mm thick. Each pad rocks on its pivot, so the oil can never start the shaft whirling. The pivot sits 58 % along the pad, which lets the film carry more.")
        s.add(f"Pad babbitt lining, {nm} half", lining, q, mat="BABBITT", explode=ex, note="2.5 mm of soft tin alloy. It will take a scratch without hurting the shaft.")
        s.add(f"Pad pivot socket, {nm} half", socket, q, mat="M50", explode=ex)
        s.add(f"Pad pivot, {nm} half", ball, q, mat="M50", explode=ex, note="Hardened ball end. The shim under it sets the bearing clearance, 0.42 mm on diameter.")
        s.add(f"Pivot shim, {nm} half", shim, q, mat="304L", explode=ex)
    up, lo = sorted(carrier(tuple(PIVOTS), tuple(GAPS), SPLIT_P, R_BORE, R_HSG, CAR).solids(), key=lambda q: -q.center().Z)
    s.add("Pinion bearing carrier, upper half", up, at, mat="42CrMo4", explode=UP_BRG,
          note="Split 14 degrees off level so that no pivot sits on the joint. The bearing is bolted up around the journal and lowered in with the pinion.")
    s.add("Pinion bearing carrier, lower half", lo, at, mat="42CrMo4", explode=UP_LOWBRG)
    ports = tuple((128.0, a, 18.0) for a in GAPS)
    notch = tuple((125.0, a - 10.2, 10.0) for a in (PIVOTS[0], PIVOTS[4]))
    for nm, sd, x in (("engine end", 1, CAR + 0.05), ("generator end", -1, -CAR - PLATE - 0.05)):
        eu, el = sorted(end_plate(R_J + 1.0, 205.0, PLATE, SPLIT_P, ports, notch, sd).solids(), key=lambda q: -q.center().Z)
        ends = [a * Location((x, 0, 0)) for a in at]
        s.add(f"Pinion bearing end plate, {nm}, upper half", eu, ends, mat="A36", explode=UP_BRG, finish="steel", note="Overlaps the housing faces and holds the bearing endways. Hot oil leaves through the holes, one behind each pad.")
        s.add(f"Pinion bearing end plate, {nm}, lower half", el, ends, mat="A36", explode=UP_LOWBRG, finish="steel")
    s.add("Pad spray bar", spray_bar(128.0, R_BORE, 100.0), [a * spin(g) for a in at for g in GAPS], mat="316L", explode=tuple(np.array(UP_BRG) * 0.93),
          note="Puts cool oil straight onto the shaft ahead of each pad instead of flooding the whole bearing. 96 L/min for each bearing.")
    body_hardware(s, at, SPLIT_P, 169.5, [(a, sg) for a in at for sg in (1, -1)])


def body_hardware(s, at, split, r, plates):
    """plates: (bearing placement, end) of every end plate."""
    bolts(s, 16, [a * f for a in at for f in joint_frames(split, r, 35.0, (-70, 70))], L=60, nut=False, washers=False, cap=True, grade="10.9", explode=UP_BRG)
    s.std("DP-12x40", "Dowel pin 12 x 40, ISO 8734", lambda: dowel(12, 40), [a * f for a in at for f in dowel_frames(split, r)], mat="M50", explode=UP_LOWBRG)
    s.std("DP-20x55", "Bearing locating pin 20 x 55", lambda: dowel(20, 55), [a * out_from(60, 90, R_HSG - 12) for a in at], mat="42CrMo4", explode=UP_CAP,
          note="Stops the bearing turning in its housing.")
    seat = [a * frame((sg * (CAR + PLATE - 8.45), *pol(170, split + 22.5 + 45 * i)), (sg, 0, 0)) for a, sg in plates for i in range(8)]
    bolts(s, 8, seat, L=20, nut=False, washers=False, cap=True, grade="10.9", explode=UP_BRG)


# ================================================================ wheel bearings: two-lobe sleeves
R_W, CB_W, CP_W = 140.0, 0.20, 0.40


@memo
def sleeve_parts(rj, cb, cp, load, r_out, half_len):
    """Both halves of the wheel bearing: steel shells and babbitt. Each half is bored 0.2 mm off centre, which makes the two-lobe shape."""
    split, ri, r_b = load + 90, rj + cp, rj + cp + 3.0
    ring = cut(disc(-half_len, half_len, r_out, r_b), disc(-12, 12, r_out + 1, r_out - 8), disc(-half_len - 1, -105, 150), disc(105, half_len + 1, 150))
    ring = cut(ring, *[radial(0, load + sg * 90 + d, r_b - 5, r_out - 4, 14) for sg in (1, -1) for d in (-8, 8)],
               *[radial(x, load + d, r_b + 2, r_out + 1, 8) for d in (-14, 14) for x in (-70, 70)])
    pocket = [sector(-85, 85, rj - 8, r_b + 3, load + sg * 90 - 15, load + sg * 90 + 15) for sg in (1, -1)]
    ring = cut(ring, *pocket)
    up, lo = body_joint(ring, split, 172.0)
    lin = []
    for d in (load + 180, load):
        c = pol(cb - cp, d)
        lin.append(cut(sector(-105, 105, ri, r_b, d - 90, d + 90, c, (0, 0)), *pocket))
    return Compound(children=[up, lo, *lin])


def wheel_bearings(s: Sub):
    at = [AT_W * Location((x, 0, 0)) for x in L.WHEEL_BRG_X]
    up, lo, lu, ll = sleeve_parts(R_W, CB_W, CP_W, A_WHL, R_HSG, CAR).solids()
    s.add("Wheel bearing shell, upper half", up, at, mat="42CrMo4", fine_r=((R_W + CP_W + 3.0, 0.0, 0.0),), explode=UP_BRG,
          note="Plain oil film sleeve, 280 dia by 210. Turned in its housing so the joint sits square to the load and the oil comes in at both joints.")
    s.add("Wheel bearing shell, lower half", lo, at, mat="42CrMo4", fine_r=((R_W + CP_W + 3.0, 0.0, 0.0),), explode=UP_LOWBRG)
    s.add("Wheel bearing babbitt, upper half", lu, at, mat="BABBITT", explode=UP_BRG)
    s.add("Wheel bearing babbitt, lower half", ll, at, mat="BABBITT", explode=UP_LOWBRG,
          note=f"Takes {BASIS['lateral']['wheel']['bearing']['unit_load'] * 280 * 210 / 1000:.0f} kN: the push from the teeth plus half the weight of the wheel. Oil film 0.03 mm.")
    notch = tuple((149.0, a, 22.0) for a in (-45, -78, -110))
    for nm, sd, x, use in (("engine end", 1, CAR + 0.05, at[:1]), ("generator end", -1, -CAR - PLATE - 0.05, at)):       # the thrust pad plate closes the fourth end
        eu, el = sorted(end_plate(R_W + 1.0, 205.0, PLATE, SPLIT_W, (), notch, sd).solids(), key=lambda q: -q.center().Z)
        ends = [a * Location((x, 0, 0)) for a in use]
        s.add(f"Wheel bearing end plate, {nm}, upper half", eu, ends, mat="A36", explode=UP_BRG, finish="steel")
        s.add(f"Wheel bearing end plate, {nm}, lower half", el, ends, mat="A36", explode=UP_LOWBRG, finish="steel")
    body_hardware(s, at, SPLIT_W, 172.0, [(at[0], 1), (at[0], -1), (at[1], -1)])


# ================================================================ thrust bearing on the wheel shaft
Y_THR = 662.0                                           # oil pipe to the thrust bearing, between the pump adapter screws and the wheel bearing pipe
A_THR = -90 - math.degrees(math.asin((YW - Y_THR) / 205.0))     # where it meets the two pad plates
R_COL, R_THB = 200.0, 206.0                             # thrust collar and the bore of its housing
COLLAR = WHEEL_DIMS[4]


@memo
def thrust_parts(r0, r1, arc, n, first):
    """Pad set facing a collar at u = 0, running away along +X: babbitt, steel pads, buttons. 0.25 mm of oil gap each side of the collar."""
    a = [first + 360 / n * i for i in range(n)]
    lining = sector(0.25, 2.25, r0, r1, -arc / 2, arc / 2)
    pad = cut(sector(2.25, 21, r0, r1, -arc / 2, arc / 2), axial(15, 22, (r0 + r1) / 2, 0, 19), radial(11.6, 0, r1 - 16, r1 + 5, 6.5))
    button = _single(axial(15, 30, (r0 + r1) / 2, 0, 18).intersect(Solid.make_sphere(60).moved(Location((75, (r0 + r1) / 2, 0)))))
    return Compound(children=[lining, pad, button])


@memo
def thrust_plate(kind, r_mid, first, split, a_oil):
    """Plate behind the pads. The inner one is split and also closes the end of the wheel bearing; the outer one is a full ring."""
    a = [first + 45 * i for i in range(8)]
    if kind == "inner":
        c = cut(disc(-44, -24, 205, 141), *[axial(-30, -23, *pol(r_mid, t), 18 + FIT) for t in a], axial(-45, -23, *pol(198, -90), 12 + FIT),
                radial(-32.5, a_oil, 138, 210, 12))
        f = joint_frames(split, 180.0, 16.0, (-34,))
        up, lo = half(c, split, True), half(c, split, False)
        return Compound(children=[seats(up, f, 9.0, 40, 15, 70), holes(lo, f, 8.0 + FIT, 32)])
    c = cut(disc(24, 40, 205.8, 128), *[axial(23, 30, *pol(r_mid, t), 18 + FIT) for t in a], axial(23, 41, *pol(198, -90), 12 + FIT), *[axial(23, 41, *pol(192, t), 16) for t in (45, 135)], radial(32, a_oil, 124, 210, 12))
    return c


def thrust_bearing(s: Sub):
    s.say("Fitting the thrust bearing, which fixes the wheel shaft endways. The pinion follows it through the teeth.")
    lining, pad, button = thrust_parts(128.0, 182.0, 36.0, 8, 22.5).solids()
    inn, out = AT_W * Location((COLLAR[0], 0, 0), (0, 0, 180)), AT_W * Location((COLLAR[1], 0, 0))
    a_in = [SPLIT_W + 22.5 + 45 * i for i in range(8)]
    ex_out = (560, 0, 0)
    # seen from its own side the inner set is turned over, so an angle a becomes 180 - a
    for nm, q, ex in (("inner side, upper", [inn * spin(180 - t) for t in a_in[:4]], UP_BRG), ("inner side, lower", [inn * spin(180 - t) for t in a_in[4:]], UP_LOWBRG),
                      ("outer side", [out * spin(22.5 + 45 * i) for i in range(8)], ex_out)):
        s.add(f"Thrust pad, {nm}", pad, q, mat="42CrMo4", explode=ex, note="Eight pads on each face of the collar, each free to tilt on its button. Rated 50 kN either way.")
        s.add(f"Thrust pad babbitt, {nm}", lining, q, mat="BABBITT", explode=ex)
        s.add(f"Thrust pad button, {nm}", button, q, mat="M50", explode=ex)
    at = AT_W * Location((COLLAR[0], 0, 0))
    up, lo = sorted(thrust_plate("inner", 155.0, SPLIT_W + 22.5, SPLIT_W, A_THR).solids(), key=lambda q: -q.center().Z)
    s.add("Thrust pad plate, inner upper half", up, at, mat="42CrMo4", explode=UP_BRG, note="Bears on the end face of the bearing housing, and closes the end of the wheel bearing.")
    s.add("Thrust pad plate, inner lower half", lo, at, mat="42CrMo4", explode=UP_LOWBRG)
    bolts(s, 8, [at * f for f in joint_frames(SPLIT_W, 180.0, 16.0, (-34,))], L=30, nut=False, washers=False, cap=True, grade="10.9", explode=UP_BRG)
    s.add("Thrust pad plate, outer", thrust_plate("outer", 155.0, 22.5, 0.0, A_THR), out, mat="42CrMo4", explode=ex_out)
    s.add("Thrust bearing shim", cut(disc(40, 44, 205.8, 150), *[axial(39, 45, *pol(192, a), 16) for a in (45, 135)], axial(39, 45, *pol(198, -90), 13)), out, mat="304L", explode=(620, 0, 0), note="Ground to give the wheel shaft 0.5 mm of end play.")
    s.std("DP-12x30", "Dowel pin 12 x 30, ISO 8734", lambda: dowel(12, 30), [at * frame((-60, *pol(198, -90)), (1, 0, 0)), out * frame((26, *pol(198, -90)), (1, 0, 0))], mat="M50")


# ================================================================ casing
XE, XW, XF = 625.0, 650.0, 690.0                        # end wall inside and outside, edge of the end flanges
YA, YB = (-270.0, -292.0, -352.0), (1244.0, 1266.0, 1330.0)     # each side: wall inside, wall outside, flange edge
LOW_OUT = [(YA[1], ZC), (YA[1], 1420.0), (-258.0, 1350.0), (-258.0, 1198.0), (1185.0, 1198.0), (1185.0, 1440.0), (YB[1], 1600.0), (YB[1], ZC)]
LOW_IN = [(YA[0], ZC), (YA[0], 1424.5), (-236.0, 1354.5), (-236.0, 1198.0), (1163.0, 1198.0), (1163.0, 1444.5), (YB[0], 1604.5), (YB[0], ZC)]
HOOD_OUT = [(YA[1], ZC), (YA[1], 2215.0), (430.0, 2520.0), (985.0, 2520.0), (YB[1], 2200.0), (YB[1], ZC)]
SIDE_BOLT_X = [-600.0 + 150 * i for i in range(9)]
SIDE_BOLT_Y = (-322.0, 1298.0)
END_BOLT_Y = {-1: (-262.0, 245.0, 330.0, 408.0, 992.0, 1075.0, 1155.0, 1235.0), 1: (-262.0, 245.0, 330.0, 383.0, 1017.0, 1090.0, 1165.0, 1240.0)}
CAP_STUD_Y, CAP_STUD_X = 222.0, 60.0
CAP_EMBED, CAP_HOLE = 75.0, 92.0                        # thread in the casing, and depth of the drilled hole
FOOT_D, FOOT_HOLE = 42, 48.0
FEED_LEG_Z, FEED_Y = 1500.0, -190.0                     # oil pipes inside the casing
SPRAY = (170.0, 205.0)                                  # spray bars: Y, and height above and below the shaft plane
GUARD_LS = [(421.0, a) for a in (30, 75, 105, 150, 210, 255, 285, 330)]        # bosses for the coupling guards (radius, angle)
GUARD_HS = [(245.0, a) for a in (68, 112, 248, 292)]


def inset(poly, t):
    """Closed outline moved inward by t (outline runs clockwise in the Y-Z plane, as HOOD_OUT does), open side left on the split."""
    p = [np.array(q, float) for q in poly]
    ln = []
    for a, b in zip(p[:-1], p[1:]):
        d = (b - a) / np.linalg.norm(b - a)
        n = np.array([d[1], -d[0]])
        ln.append((a + n * t, d))
    out = [(ln[0][0][0], poly[0][1])]
    for (a, d), (b, e) in zip(ln[:-1], ln[1:]):
        k = np.linalg.solve(np.array([d, -e]).T, b - a)[0]
        out.append(tuple(a + d * k))
    return [tuple(map(float, q)) for q in out] + [(float(ln[-1][0][0]), poly[-1][1])]


@memo
def lower_casing(low_out, low_in, ya, yb, xe, xw, xf, foot, side_bolts, end_bolts, studs_yx, hsg, r_hsg, thrust_r, oil, spray, guard_ls, guard_hs, nozzles, shroud_bolts, rtd, bracket, y_thr):
    """Lower half of the casing: one weldment in global coordinates, machined after stress relief."""
    zc, yw = low_out[0][1], 700.0
    feet, foot_hole = foot
    p = []
    # shell
    side_a = [q for q in low_out[:4]] + [q for q in low_in[:4]][::-1]
    side_b = [q for q in low_out[4:]] + [q for q in low_in[4:]][::-1]
    p += [prism(-xw, xw, side_a), prism(-xw, xw, side_b), prism(xe, xw, low_out), prism(-xw, -xe, low_out)]
    # floor and feet
    floor = [(-xw, low_out[2][0] - 14), (-xw, low_out[4][0] + 14), (xw, low_out[4][0] + 14), (xw, low_out[2][0] - 14)]
    p += [extrude_poly(floor, 38).moved(Location((0, 0, 1160)))]
    p += [prism(-xe - 2, xe + 2, [(low_in[3][0] - 2, 1196), (low_in[4][0] + 2, 1196), (low_in[4][0] + 2, 1212), (low_in[3][0] - 2, 1198)])]         # floor falls 14 mm to the drain side
    for x, y in feet:
        sg = -1 if y < 0 else 1
        y0, y1 = (y - 90, low_out[2][0] + 5) if sg < 0 else (low_out[4][0] - 5, y + 90)
        p += [box(x - 95, x + 95, y0, y1, 1160, 1198), box(x - 90, x + 90, y - 75, y + 75, 1150, 1161)]
        g = [(-258, 1198), (y0 + 12, 1198), (y0 + 12, 1230), (-292, 1480), (-292, 1420), (-258, 1350)] if sg < 0 else \
            [(1185, 1198), (y1 - 12, 1198), (y1 - 12, 1230), (1266, 1680), (1266, 1600), (1185, 1440)]
        p += [prism(x + d - 10, x + d + 10, g) for d in (-74, 74)]
    # two bearing walls at each end, with openings at the floor so the oil can run to the drain
    for a, b in ((hsg[0], hsg[0] + 30), (hsg[1] - 30, hsg[1])):
        w = prism(a, b, low_in)
        r = 50
        for y0, y1 in ((150.0, 430.0), (800.0, 1080.0)):
            w = cut(w, prism(a - 1, b + 1, [(y0, 1197), (y0, 1425 - r), ((y0 + r * 0.2929, 1425 - r * 0.2929), (y0 + r, 1425)), (y1 - r, 1425), ((y1 - r * 0.2929, 1425 - r * 0.2929), (y1, 1425 - r)), (y1, 1197)]))
        w = cut(w, prism(a - 1, b + 1, [(-300, 1197), (-300, 1425), (-r, 1425), ((-r * 0.2929, 1425 - r * 0.2929), (0, 1425 - r)), (0, 1197)]))
        p += [w, w.mirror(Plane.YZ)]
    # bearing saddles: half ring, bolt blocks and the pad for the oil pipe flange
    for sg in (1, -1):
        x0, x1 = sorted((sg * hsg[0], sg * hsg[1]))
        for y in (0.0, yw):
            p += [sector(x0, x1, r_hsg - 5, 235, 180, 360).moved(Location((0, y, zc))),
                  box(x0, x1, y - 262 if y else ya[0] - 2, y + 262, zc - 150, zc), box(sg * 480 - 50, sg * 480 + 50, y - 50, y + 50, 1700, 1735)]
    # split line flange
    fl = Face(Wire.make_polygon([(-xf, ya[2], 0), (xf, ya[2], 0), (xf, yb[2], 0), (-xf, yb[2], 0)], close=True),
              [Wire.make_polygon([(-xe, ya[0], 0), (xe, ya[0], 0), (xe, yb[0], 0), (-xe, yb[0], 0)], close=True)])
    p += [Solid.extrude(fl, Vector(0, 0, 55)).moved(Location((0, 0, zc - 55)))]
    # thrust bearing housing on the pump end
    r0, r1, r2, x2 = thrust_r
    at_w = Location((0, yw, zc))
    p += [sector(xw - 2, x2, r0 - 4, r1, 180, 360).moved(at_w), sector(x2 - 22, x2, r0 - 4, r2, 180, 360).moved(at_w)]
    p += [box(xw - 2, x2, yw + a, yw + b, zc - 45, zc) for a, b in ((-292, -r0), (r0, 292))]
    p += [box(xw - 2, x2 - 4, yw - 10, yw + 10, 1640, 1730)]
    # stiffeners
    p += [prism(x - 8, x + 8, [(-292, 1450), (-345, 1530), (-345, 1897), (-292, 1897)]) for x in (-255, 255)]
    p += [prism(x - 8, x + 8, [(1266, 1640), (1322, 1720), (1322, 1897), (1266, 1897)]) for x in (-255, 255)]
    # lifting eyes, two each side, reaching past the flange so a shackle hangs clear
    p += [prism(x - 20, x + 20, [(-292, 1700), (-420, 1815), (-420, 1880), (-400, 1897), (-292, 1897)], [(-385, 1845, 50)]) for x in (-375, 375)]
    p += [prism(x - 20, x + 20, [(1266, 1700), (1392, 1815), (1392, 1880), (1372, 1897), (1266, 1897)], [(1358, 1845, 50)]) for x in (-375, 375)]
    # bosses for the coupling guards, and a pad for the vibration sensor
    p += [axial(-xf, -xw + 5, yw + pol(r, a)[0], zc + pol(r, a)[1], 36) for r, a in guard_ls if a > 180]
    p += [axial(xw - 5, xf, pol(r, a)[0], zc + pol(r, a)[1], 30) for r, a in guard_hs if a > 180]
    p += [box(460, 500, -300, -290, 1780, 1820)]
    c = fuse(*p)
    # machining
    cuts = []
    for sg in (1, -1):
        for y in (0.0, yw):
            cuts.append(axial(*sorted((sg * (hsg[0] - 30), sg * (hsg[1] + 20))), y, zc, 2 * r_hsg))
            cuts.append(rod(30, 80).moved(Location((sg * 480, y, 1690))))                       # oil way up into the bearing
        cuts.append(axial(*sorted((sg * (xe - 1), sg * (xf + 1))), 0, zc, 330))                         # pinion shaft openings
        cuts.append(axial(*sorted((sg * xw, sg * (xf + 1))), 0, zc, 424))
    cuts += [axial(-xw - 1, -xe + 1, yw, zc, 430), axial(-xf - 1, -xw, yw, zc, 528), axial(xe - 1, x2 + 1, yw, zc, 2 * r0)]
    cuts += [box(xw, xf + 1, yw + a, yw + b, zc - 56, zc - 45) for a, b in ((-292, -r1), (r1, 292))]
    c = cut(c, *cuts)
    dn = lambda x, y, z=zc: Location((x, y, z))
    c = holes(c, [dn(x, y) for x in side_bolts[0] for y in side_bolts[1]], 33, 60)
    c = holes(c, [dn(sg * 670, y) for sg in (1, -1) for y in end_bolts[sg]], 20, 45)
    c = holes(c, [dn(sg * 480 + dx, y + dy) for sg in (1, -1) for y in (0.0, yw) for dx in (-studs_yx[1], studs_yx[1]) for dy in (-studs_yx[0], studs_yx[0])], 36, studs_yx[2])
    c = holes(c, [dn(sg * 480, y + dy) for sg in (1, -1) for y in (0.0, yw) for dy in (-232, 232)], 20, 25)
    c = holes(c, [dn(x, y) for x, y in ((-525, side_bolts[1][0]), (525, side_bolts[1][1]))], 25, 60)
    c = holes(c, [dn(x, yw + dy) for x in (668, 710) for dy in (-264, 264)], 16, 36)
    c = holes(c, [Location((x, y, 1198)) for x, y in feet], foot_hole, 60)
    ends = [frame((-xf, yw + pol(r, a)[0], zc + pol(r, a)[1]), (-1, 0, 0)) for r, a in guard_ls if a > 180] + \
           [frame((xf, pol(r, a)[0], zc + pol(r, a)[1]), (1, 0, 0)) for r, a in guard_hs if a > 180]
    c = holes(c, ends, 12, 28)
    # seal cover, thrust cover and oil pipe flange screws
    c = holes(c, [frame((sg * xw, *(np.array(pol(188, a)) + (0, zc))), (sg, 0, 0)) for sg in (1, -1) for a in (215, 242, 270, 298, 325)], 16, 26)
    c = holes(c, [frame((-xw, *(np.array(pol(239, a)) + (yw, zc))), (-1, 0, 0)) for a in (213, 237, 258, 282, 303, 327)], 16, 26)
    c = holes(c, [frame((x2, *(np.array(pol(230, a)) + (yw, zc))), (1, 0, 0)) for a in (195, 225, 255, 285, 315, 345)], 16, 34)
    c = holes(c, [frame((-xw, y, z), (-1, 0, 0)) for y, z in bracket], 20, 26)
    c = holes(c, [Location((sg * 480 + a, y + b, 1700), (180, 0, 0)) for sg in (1, -1) for y in (0.0, yw) for a in (-35, 35) for b in (-35, 35)], 12, 22)
    # pipes through the walls
    z_leg, y_head = oil
    n1, n2 = nozzles
    along_y = lambda x, z, y0, y1, d: rod(d, y1 - y0).moved(frame((x, y0, z), (0, 1, 0)))
    pipes = [along_y(n1[0], n1[1], -300, -230, n1[2]), along_y(n2[0], n2[1], -300, -200, n2[2])]
    pipes += [axial(*sorted((sg * (hsg[0] - 2), sg * (hsg[0] + 32))), y_head, z_leg, 92) for sg in (1, -1)]
    pipes += [axial(*sorted((sg * (hsg[0] - 2), sg * (hsg[0] + 32))), spray[0], zc - spray[1], 50) for sg in (1, -1)]
    pipes += [axial(hsg[1] - 32, xw + 2, y_thr, 1640, 22), rod(21.4, 80).moved(Location((707, y_thr, 1690)))]
    pipes += [axial(560, 594, yw, zc - 198, 12)]
    pipes += [axial(*sorted((sg * (hsg[0] - 2), sg * (hsg[0] + 32))), y + pol(r, a)[0], zc + pol(r, a)[1], 13.5) for sg in (1, -1) for y, r, a in shroud_bolts]
    pipes += [radial(sg * 550, a, r_hsg - 5, 240, 8).moved(Location((0, yw, zc))) for sg in (1, -1) for a in rtd]
    pipes += [along_y(sg * x, z, -300, -260, 22) for sg in (1, -1) for x, z in ((614, 1800), (550, 1560))]
    return cut(c, *pipes)


NOZ1 = (L.NOZZLE["GB-N1 oil supply"][0][0], L.NOZZLE["GB-N1 oil supply"][0][2], OD[4])
NOZ2 = (L.NOZZLE["GB-N2 oil drain"][0][0], L.NOZZLE["GB-N2 oil drain"][0][2], OD[8])
THRUST_R = (R_THB, 234.0, 252.0, 728.0)


BRACKET_BOLTS = tuple((y, z) for y in (-165.0, -36.0, 93.0) for z in (1575.0, 1690.0))         # barring gear bracket on the generator end wall
RTD_W = (A_WHL - 14, A_WHL + 14)                         # angles of the two temperature elements in each wheel bearing
SHROUD_BOLTS = tuple((YW, 500.0, a) for a in (-20.0, -62.0, -105.0, -145.0)) + tuple((YP, 300.0, a) for a in (230.0, 290.0))


def casing_args():
    return dict(low_out=tuple(LOW_OUT), low_in=tuple(LOW_IN), ya=YA, yb=YB, xe=XE, xw=XW, xf=XF, foot=(tuple(L.GB_FEET), FOOT_HOLE),
                side_bolts=(tuple(SIDE_BOLT_X), SIDE_BOLT_Y), end_bolts=END_BOLT_Y, studs_yx=(CAP_STUD_Y, CAP_STUD_X, CAP_HOLE), hsg=HSG, r_hsg=R_HSG, thrust_r=THRUST_R,
                oil=(FEED_LEG_Z, FEED_Y), spray=SPRAY, guard_ls=tuple(GUARD_LS), guard_hs=tuple(GUARD_HS), nozzles=(NOZ1, NOZ2), shroud_bolts=SHROUD_BOLTS, rtd=RTD_W, bracket=BRACKET_BOLTS, y_thr=Y_THR)


def lower_half(s: Sub):
    s.say("Welding up the lower half of the gearbox casing around the four bearing seats.")
    c = lower_casing(**casing_args())
    s.add("Gearbox casing, lower half", c, mat=STEEL, tol=1.2, ang=0.7, fine_r=((R_HSG, YP, ZC), (R_HSG, YW, ZC)), snug=(36,),
          note="Welded from plate, stress relieved, then machined. All four bearing seats are bored to 380 in one setup so the two shafts stay parallel to 0.02 mm. The blocks under the bearings are 150 mm Grade 42 plate.")


CAP_OUT = [(-262, 0), (-262, 150), (-185, 150), (-122, 245), (122, 245), (185, 150), (262, 150), (262, 0)]


@memo
def bearing_cap(outline, hsg, r_hsg, stud_y, stud_x):
    """Bearing cap about its own shaft, centred on X = 0."""
    w = (hsg[1] - hsg[0]) / 2
    c = cut(prism(-w, w, outline), axial(-w - 1, w + 1, 0, 0, 2 * r_hsg))
    c = holes(c, [Location((x, y, 150)) for x in (-stud_x, stud_x) for y in (-stud_y, stud_y)], 39, 160)
    c = holes(c, [Location((0, y, 20)) for y in (-232, 232)], 20 + FIT, 21)
    return holes(cut(c, radial(60, 90, r_hsg - 2, 250, 20 + FIT)), [Location((-60, 0, 245))], 20, 32)


def bearing_caps(s: Sub):
    s.say("Bolting the bearing caps down. The teeth push the pinion up with 13 tonnes on each bearing, so its caps do real work.")
    at = [q * Location((x, 0, 0)) for q in (AT_P, AT_W) for x in (-BX, BX)]
    c = bearing_cap(CAP_OUT, HSG, R_HSG, CAP_STUD_Y, CAP_STUD_X)
    s.add("Bearing cap", c, at, mat=STEEL, spec="Forged block, ASTM A668 Class E, normalised and tempered, painted", fine_r=((R_HSG, 0.0, 0.0),), explode=UP_CAP,
          note="Separate from the cover, so the teeth can be inspected without disturbing a bearing. The pinion lifts against its caps in normal running.")
    strong_studs(s, 36, [a * Location((x, y, 150)) for a in at for x in (-CAP_STUD_X, CAP_STUD_X) for y in (-CAP_STUD_Y, CAP_STUD_Y)], 150, CAP_EMBED, "10.9", UP_CAP)
    s.std("DP-20x40", "Dowel pin 20 x 40, ISO 8734", lambda: dowel(20, 40), [a * Location((0, y, -21)) for a in at for y in (-232, 232)], mat="M50", explode=UP_LOWBRG)
    s.std("DP-20x-plug", "Pin retaining plug M20", lambda: rod(20, 11), [a * Location((60, 0, 233)) for a in at], mat="8.8", explode=UP_CAP)


INSPECT_Y, INSPECT = 95.0, (520.0, 260.0)               # middle of the inspection opening on the sloping roof; opening along X and up the slope
_a, _b = np.array(HOOD_OUT[1]), np.array(HOOD_OUT[2])
SLOPE = (_b - _a) / np.linalg.norm(_b - _a)
AT_INSPECT = Location(Plane(origin=(0, INSPECT_Y, float(_a[1] + (INSPECT_Y - _a[0]) * SLOPE[1] / SLOPE[0])), x_dir=(1, 0, 0), z_dir=(0, -float(SLOPE[1]), float(SLOPE[0]))))
BREATHER_AT = (0.0, 720.0, 2520.0)
SHROUD_W, SHROUD_P = 540.0, 210.0                       # outside radius of the wheel and pinion windage shrouds


def _foot(y0, a, b):
    """Foot of the perpendicular from a shaft axis onto a flat of the cover, and the outward normal there."""
    a, b, o = np.array(a), np.array(b), np.array((y0, ZC))
    d = (b - a) / np.linalg.norm(b - a)
    q = a + d * ((o - a) @ d)
    n = (q - o) / np.linalg.norm(q - o)
    return tuple(round(float(v), 4) for v in (*q, *n))


# bolts through the cover that carry the upper shrouds: Y, Z on the outside face and the outward normal. First three wheel, last two pinion
HANGERS = [(700.0, 2520.0, 0.0, 1.0), (500.0, 2520.0, 0.0, 1.0), _foot(YW, HOOD_OUT[3], HOOD_OUT[4]), (YA[1], 2060.0, -1.0, 0.0), _foot(YP, HOOD_OUT[1], HOOD_OUT[2])]
LUG_L = [(400, 2500), (425, 2620), (505, 2620), (535, 2516)]
LUG_R = [(880, 2516), (905, 2620), (985, 2620), (1012, 2485)]
SEAL_BOLT_P, SEAL_BOLT_W = (35, 62, 90, 118, 145), (33, 57, 78, 102, 123, 147)


@memo
def hood_solid(outline, ya, yb, xe, xw, xf, side_bolts, end_bolts, at_insp, opening, breather, hang, lugs, seal_bolts, guard_ls, guard_hs, thrust_r):
    """Top half of the casing in global coordinates: a light welded cover. The bearing loads never reach it."""
    zc, yw = outline[0][1], 700.0
    inner = inset(outline, 14.0)
    core = prism(-xe, xe, inner)
    p = [cut(prism(-xw, xw, outline), core)]
    fl = Face(Wire.make_polygon([(-xf, ya[2], 0), (xf, ya[2], 0), (xf, yb[2], 0), (-xf, yb[2], 0)], close=True),
              [Wire.make_polygon([(-xe, ya[0], 0), (xe, ya[0], 0), (xe, yb[0], 0), (-xe, yb[0], 0)], close=True)])
    p.append(Solid.extrude(fl, Vector(0, 0, 45)).moved(Location((0, 0, zc))))
    rib = cut(prism(-6, 6, inset(outline, -42.0)), prism(-7, 7, inset(outline, 1.0)))
    p += [rib.moved(Location((x, 0, 0))) for x in (-390, 390)]
    p += [prism(x - 15, x + 15, g, [(*h, 50)]) for x in (-390, 390) for g, h in ((lugs[0], (465, 2580)), (lugs[1], (945, 2580)))]
    loc = frame(at_insp[0], at_insp[1], (1, 0, 0))
    ox, oy = opening
    p.append(box(-ox / 2 - 60, ox / 2 + 60, -oy / 2 - 60, oy / 2 + 60, -10, 20).moved(loc))
    p.append(rod(190, 28).moved(Location((breather[0], breather[1], breather[2] - 8))))
    p += [axial(-xf, -xw + 5, yw + pol(r, a)[0], zc + pol(r, a)[1], 36) for r, a in guard_ls if a < 180]
    p += [axial(xw - 5, xf, pol(r, a)[0], zc + pol(r, a)[1], 30) for r, a in guard_hs if a < 180]
    c = fuse(*p)
    r0, r1 = thrust_r[0], thrust_r[1]
    cuts = [axial(*sorted((sg * (xe - 1), sg * (xf + 1))), 0, zc, 330) for sg in (1, -1)] + [axial(*sorted((sg * xw, sg * (xf + 1))), 0, zc, 424) for sg in (1, -1)]
    cuts += [axial(-xw - 1, -xe + 1, yw, zc, 430), axial(-xf - 1, -xw, yw, zc, 528), axial(xe - 1, xw + 1, yw, zc, 2 * r0), box(xw, xf + 1, yw - 293, yw + 293, zc - 1, zc + 46)]
    cuts += [box(-ox / 2, ox / 2, -oy / 2, oy / 2, -60, 30).moved(loc), rod(88, 80).moved(Location((breather[0], breather[1], breather[2] - 50)))]
    c = cut(c, *cuts)
    dn = lambda x, y, z: Location((x, y, z))
    c = holes(c, [dn(x, y, zc + 45) for x in side_bolts[0] for y in side_bolts[1]], 33, 50)
    c = holes(c, [dn(sg * 670, y, zc + 45) for sg in (1, -1) for y in end_bolts[sg]], 22, 50)
    c = holes(c, [dn(x, y, zc + 45) for x, y in ((-525, side_bolts[1][0]), (525, side_bolts[1][1]))], 25, 50)
    c = holes(c, [dn(x, y, zc + 45) for x in (-225, 225) for y in side_bolts[1]], 20, 50)
    c = holes(c, [loc * q for q in inspect_screws(opening, 20)], 12 + FIT, 24)
    c = holes(c, circle(8, 75, (breather[0], breather[1], breather[2] + 20), (0, 0, 1), (1, 0, 0), 22.5), 10 + FIT, 22)
    c = holes(c, [frame((sg * xw, *(np.array(pol(188, a)) + (0, zc))), (sg, 0, 0)) for sg in (1, -1) for a in seal_bolts[0]], 16, 26)
    c = holes(c, [frame((-xw, *(np.array(pol(239, a)) + (yw, zc))), (-1, 0, 0)) for a in seal_bolts[1]], 16, 26)
    ends = [frame((-xf, yw + pol(r, a)[0], zc + pol(r, a)[1]), (-1, 0, 0)) for r, a in guard_ls if a < 180] + \
           [frame((xf, pol(r, a)[0], zc + pol(r, a)[1]), (1, 0, 0)) for r, a in guard_hs if a < 180]
    c = holes(c, ends, 12, 28)
    return holes(c, [frame((x, y, z), (0, ny, nz)) for x in (-200, 200) for y, z, ny, nz in hang], 13.5, 20)


def inspect_screws(opening, z):
    """Screw positions round the inspection opening, in its own plane."""
    a, b = opening[0] / 2 + 30, opening[1] / 2 + 30
    xs = [-a + 2 * a / 6 * i for i in range(7)]
    return [Location((x, y, z)) for x in xs for y in (-b, b)] + [Location((x, y, z)) for x in (-a, a) for y in (-b / 3, b / 3)]


def cover_bolts(s, d, locs, L, explode):
    """Hex screws with washers that hold a cover. Their washers get a number of their own, so they hide with the cover and the rest stay."""
    wt = ISO[d][5]
    s.std(f"W-M{d}-C", f"Washer M{d}, ISO 7089", lambda: washer(d), locs, mat="8.8", explode=explode)
    bolts(s, d, [q * Location((0, 0, wt)) for q in locs], L=L, nut=False, washers=False, grade="8.8", explode=explode)
    _mark_cover(s, f"W-M{d}-C", f"HB-M{d}x{L}-8.8")


def _mark_cover(s, *prefixes):
    """Fasteners that only hold covers hide with them."""
    for pn, it in s.items.items():
        if any(pn.startswith(q) for q in prefixes):
            it.cover = it.dirty = True


def hood(s: Sub):
    s.say("Lowering the top cover on. It only keeps the oil in and the noise down, so it can come off in an hour.")
    at = AT_INSPECT.position, AT_INSPECT.z_axis.direction
    c = hood_solid(tuple(HOOD_OUT), YA, YB, XE, XW, XF, (tuple(SIDE_BOLT_X), SIDE_BOLT_Y), END_BOLT_Y, (tuple(at[0]), tuple(at[1])), INSPECT, BREATHER_AT,
                   tuple(HANGERS), (tuple(LUG_L), tuple(LUG_R)), (SEAL_BOLT_P, SEAL_BOLT_W), tuple(GUARD_LS), tuple(GUARD_HS), THRUST_R)
    s.add("Gearbox casing, upper half", c, mat=STEEL, tol=1.2, ang=0.7, cover=True, explode=UP_HOOD,
          note="14 mm plate with a machined 45 mm flange. No bearing load passes through it. The joint is sealed with compound, not a gasket, so it stays metal to metal.")
    bolts(s, 30, [Location((x, y, ZC + 45)) for x in SIDE_BOLT_X for y in SIDE_BOLT_Y], grip=100, grade="8.8", explode=UP_HOOD)
    bolts(s, 20, [Location((sg * 670, y, ZC + 45)) for sg in (1, -1) for y in END_BOLT_Y[sg]], L=80, nut=False, washers=False, cap=True, grade="8.8", explode=UP_HOOD)
    s.std("TP-25x100", "Taper dowel 25 x 100, ISO 2339", lambda: dowel(25, 100), [Location((x, y, ZC - 55)) for x, y in ((-525, SIDE_BOLT_Y[0]), (525, SIDE_BOLT_Y[1]))], mat="42CrMo4", explode=UP_HOOD,
          note="Two pins bring the cover back to the same place every time.")
    s.std("JS-M20x45", "Jacking screw M20 x 45", lambda: hex_bolt(20, 45), [Location((x, y, ZC + 47)) for x in (-225, 225) for y in SIDE_BOLT_Y], mat="8.8", explode=UP_HOOD, note="Turned down to push the cover off the sealed joint.")
    # inspection cover
    ox, oy = INSPECT
    ring = lambda t: holes(cut(box(-ox / 2 - 55, ox / 2 + 55, -oy / 2 - 55, oy / 2 + 55, 0, t), box(-ox / 2, ox / 2, -oy / 2, oy / 2, -1, t + 1)), inspect_screws(INSPECT, t), 13.5, t + 1)
    s.add("Inspection cover gasket", ring(3), AT_INSPECT * Location((0, 0, 20.05)), mat="FKM", cover=True, explode=(0, -300, 2700))
    lid = holes(box(-ox / 2 - 55, ox / 2 + 55, -oy / 2 - 55, oy / 2 + 55, 0, 14), inspect_screws(INSPECT, 14), 13.5, 15)
    grips = [sweep_tube([(x, -60, 10), (x, -60, 58), (x, 60, 58), (x, 60, 10)], 14, r=18) for x in (-170, 170)]
    s.add("Inspection cover", fuse(lid, *grips), AT_INSPECT * Location((0, 0, 23.1)), mat=STEEL, cover=True, explode=(0, -300, 2700), note="Opens straight onto the place where the teeth meet, to look at the contact marks.")
    cover_bolts(s, 12, [AT_INSPECT * q for q in inspect_screws(INSPECT, 37.15)], 35, (0, -300, 2700))
    breather(s)
    _mark_cover(s, "HB-M30", "N-M30", "W-M30", "SHCS-M20", "TP-25", "JS-M20")


def breather(s: Sub):
    at = Location((BREATHER_AT[0], BREATHER_AT[1], BREATHER_AT[2] + 20))
    ex = (0, 0, 2700)
    base = holes(cut(fuse(rod(186, 16), tube(100, 88, 70)), rod(88, 20).moved(Location((0, 0, -1)))), circle(8, 75, (0, 0, 16), (0, 0, 1), (1, 0, 0), 22.5), 11, 17)
    s.add("Breather base", base, at, mat=STEEL, cover=True, explode=ex)
    can = cut(rev([(60, 50), (60, 86), (64, 90), (200, 90), (210, 80), (210, 0), (206, 0), (206, 78), (198, 86), (66, 86), (66, 50)], axis="z"), *[radial_z(a, 75, 95, 130, 12) for a in range(0, 360, 30)])
    s.add("Breather housing", can, at, mat="304L", cover=True, explode=ex, note="Lets the casing breathe. The mesh inside catches oil mist and drips it back.")
    s.add("Breather mesh", rev([(74, 50.5), (74, 84), (196, 84), (196, 50.5)], axis="z"), at, mat="FILTER", cover=True, explode=ex)
    cover_bolts(s, 10, [at * q for q in circle(8, 75, (0, 0, 16), (0, 0, 1), (1, 0, 0), 22.5)], 35, ex)


def radial_z(a, r0, r1, z, d):
    """Bar across a vertical axis at height z."""
    y, x = math.sin(math.radians(a)), math.cos(math.radians(a))
    return rod(d, r1 - r0).moved(frame((x * r0, y * r0, z), (x, y, 0)))


# ================================================================ shaft end covers and seals
@memo
def end_cover(r_sh, r_open, r_fl, r_bolt, angles, r_joint, probes):
    """Split cover with a groove for the seal ring, drawn for the +X end. probes: (x, angle) of radial sensor holes. Returns upper and lower halves."""
    a, b = r_sh + 2, r_sh + 22
    c = rev([(627, r_sh + 8), (627, r_open - 1), (628, r_open), (650, r_open), (650, r_fl), (688, r_fl), (690, r_fl - 2), (690, a), (658, a), (658, b), (632, b), (632, r_sh + 8)])
    c = holes(c, [frame((690, *pol(r_bolt, t)), (1, 0, 0)) for t in [q for q in angles] + [360 - q for q in angles]], 17.5, 45, cbore=(26, 17))
    c = cut(c, *[radial(x, t, a - 2, r_fl + 5, 10) for x, t in probes], *[radial(x, t, r_fl - 4, r_fl + 5, 24) for x, t in probes], box(626, 640, -10, 10, -b - 6, -r_sh))
    q = [frame((672, sg * r_joint, 30), (0, 0, 1)) for sg in (1, -1)]
    return Compound(children=[seats(half(c, 0, True), q, 13.5, 40, 20, 300), holes(half(c, 0, False), q, 12 + FIT, 30 + 24)])


@memo
def seal_ring(r_sh):
    """Five-tooth labyrinth in two halves, 0.4 mm off the shaft."""
    pts, x = [(632, r_sh + 22), (632, r_sh + 0.4)], 632.0
    for i in range(5):
        x0 = 632 + 5.85 * i
        pts += [(x0 + 1.3, r_sh + 0.4), (x0 + 1.9, r_sh + 5), (x0 + 5.25, r_sh + 5)] if i < 4 else [(658, r_sh + 0.4)]
        if i < 4:
            pts += [(x0 + 5.85, r_sh + 0.4)]
    pts += [(658, r_sh + 22)]
    c = rev([p for k, p in enumerate(pts) if k == 0 or math.dist(p, pts[k - 1]) > 1e-6])
    return Compound(children=[half(c, 0, True), half(c, 0, False)])


COVERS = {  # placement, shaft radius, wall opening, flange radius, screw circle, screw angles, joint screw radius, radial probe holes
    "engine side": (AT_P, 102.5, 165.0, 210.0, 188.0, SEAL_BOLT_P, 180.0, ((668.0, 45.0), (668.0, 135.0))),
    "barring gear side": (AT_P * Location((0, 0, 0), (0, 0, 180)), 90.0, 165.0, 210.0, 188.0, SEAL_BOLT_P, 180.0, ((666.0, 45.0), (666.0, 135.0), (683.0, 76.0))),
    "generator side": (AT_W * Location((0, 0, 0), (0, 0, 180)), 165.0, 215.0, 262.0, 239.0, SEAL_BOLT_W, 232.0, ((666.0, 45.0), (666.0, 135.0), (683.0, 90.0)))}


def shaft_ends(s: Sub):
    s.say("Closing the shaft openings with labyrinth seals that never touch the shaft.")
    for nm, (at, r_sh, r_open, r_fl, r_b, ang, r_j, probes) in COVERS.items():
        sg = 1 if nm == "engine side" else -1
        up, lo = end_cover(r_sh, r_open, r_fl, r_b, ang, r_j, probes).solids()
        ex_u, ex_l = (sg * 260, 0, 1900), (sg * 260, 0, 0)
        s.add(f"Shaft end cover, {nm}, upper half", up, at, mat="GJS-400", cover=True, explode=ex_u)
        s.add(f"Shaft end cover, {nm}, lower half", lo, at, mat="GJS-400", explode=ex_l)
        a, b = seal_ring(r_sh).solids()
        s.add(f"Shaft seal ring, {nm}, upper half", a, at, mat="6061", cover=True, explode=ex_u, note="Five fine teeth 0.4 mm off the shaft. Oil that gets past a tooth drains back through a slot at the bottom.")
        s.add(f"Shaft seal ring, {nm}, lower half", b, at, mat="6061", explode=ex_l)
        for half_, sign, ex in (("U", 1, ex_u), ("L", -1, ex_l)):
            seats = [at * frame((690 - 17, *pol(r_b, sign * t)), (1, 0, 0)) for t in ang]
            bolts(s, 16, seats, L=45 if sign > 0 else 50, nut=False, washers=False, cap=True, grade="8.8", explode=ex)
        bolts(s, 12, [at * frame((672, k * r_j, 30), (0, 0, 1)) for k in (1, -1)], L=50, nut=False, washers=False, cap=True, grade="8.8", explode=ex_u)
    _mark_cover(s, "SHCS-M16x45-8.8", "SHCS-M12x50")


# ================================================================ thrust bearing cap
PROBE_THR = 666.0                                       # X of the two radial probes over the thrust collar: far enough out that their heads clear the end wall


@memo
def thrust_cap_solid(xw, thrust_r, collar_x, rtd_x, bolt_a):
    """Upper half of the thrust bearing housing about the wheel axis."""
    r0, r1, r2, x2 = thrust_r
    p = [sector(xw, x2, r0, r1, 0, 180), sector(x2 - 22, x2, r0, r2, 0, 180)] + [box(xw, x2, a, b, 0, 40) for a, b in ((-292, -r0), (r0, 292))]
    p += [radial(collar_x, a, r1 - 6, r1 + 14, 34) for a in (45, 135)] + [radial(rtd_x, a, r1 - 6, r1 + 14, 30) for a in (67.5, 112.5)]
    c = cut(fuse(*p), axial(xw - 1, x2 + 1, 0, 0, 2 * r0), *[radial(collar_x, a, r0 - 5, r1 + 20, 10) for a in (45, 135)], *[radial(rtd_x, a, r0 - 5, r1 + 20, 9) for a in (67.5, 112.5)],
            box(xw - 60, xw, -400, 400, -10, 400))
    c = holes(c, [Location((x, y, 40)) for x in (668, 710) for y in (-264, 264)], 17.5, 41)
    return holes(c, [frame((x2, *pol(230, a)), (1, 0, 0)) for a in bolt_a], 16, 34)


THRUST_RTD_X = COLLAR[1] + 11.6


def thrust_cap(s: Sub):
    ex = (150, 0, 1700)
    s.add("Thrust bearing cap", thrust_cap_solid(XW, THRUST_R, PROBE_THR, THRUST_RTD_X, (15, 45, 75, 105, 135, 165)), AT_W, mat=STEEL, cover=True, explode=ex)
    cover_bolts(s, 16, [AT_W * Location((x, y, 40)) for x in (668, 710) for y in (-264, 264)], 70, ex)


# ================================================================ windage shrouds
@memo
def shroud(y, r, r_in, a0, a1, posts, ears, slots, zc):
    """Sheet metal channel round part of a gear, 12 mm clear of the teeth, in global coordinates.

    posts: hangers that run up to the cover (Y, Z, normal). ears: (radius, angle) of side posts that reach the bearing walls. slots: angles of oil outlets."""
    g = [sector(-308, 308, r - 4, r, a0, a1)] + [sector(*x, r_in, r - 3.9, a0, a1) for x in ((-308, -304), (304, 308))]
    for rr, a in ears:
        for x0, x1 in ((304, 369.2), (-369.2, -304)):
            g.append(axial(x0, x1, *pol(rr, a), 28))
        if rr > r:
            g += [box(x0, x1, r - 20, rr + 16, -22, 22).moved(spin(a)) for x0, x1 in ((-308, -304), (304, 308))]
    for py, pz, ny, nz in posts:
        for x in (-200, 200):
            seat = np.array((py - y, pz - zc)) - 14 * np.array((ny, nz))
            reach = 400.0
            g.append(_outer_piece(rod(28, reach).moved(frame((x, *(seat - reach * np.array((ny, nz)))), (0, ny, nz))), 2 * (r - 3.5), seat))
    c = fuse(*g)
    c = cut(c, *[box(x - 62, x + 62, r - 12, r + 8, -34, 34).moved(spin(a)) for a in slots for x in (-196, 0, 196)])
    for rr, a in ears:
        c = holes(c, [frame((sg * 369.2, *pol(rr, a)), (sg, 0, 0)) for sg in (1, -1)], 12, 34)
    for py, pz, ny, nz in posts:
        c = holes(c, [frame((x, py - y - 14 * ny, pz - zc - 14 * nz), (0, ny, nz)) for x in (-200, 200)], 12, 13)
    return c.moved(Location((0, y, zc)))


def _outer_piece(bar, d, seat):
    """What is left of a bar outside a cylinder about X, on the side of the given (y, z) point."""
    q = bar.cut(axial(-400, 400, 0, 0, d)).solids()
    return min(q, key=lambda k: math.dist((k.center().Y, k.center().Z), seat))


def shrouds(s: Sub):
    s.say("Wrapping the gears in sheet metal shrouds. At 97 m/s the teeth would otherwise churn the air into heat.")
    n = "Runs 12 mm clear of the teeth. Cuts the power lost to stirring air and oil mist, and steers the oil down to the drain."
    ears_w = tuple((r, a) for y, r, a in SHROUD_BOLTS if y == YW)
    ears_p = tuple((r, a) for y, r, a in SHROUD_BOLTS if y == YP)
    s.add("Wheel shroud, lower", shroud(YW, SHROUD_W, 352.0, -150.0, -5.0, (), ears_w, (-92.0, -128.0), ZC), mat="304L", explode=UP_LOWBRG, note=n)
    s.add("Pinion shroud, lower", shroud(YP, SHROUD_P, 140.0, 183.0, 292.0, (), ears_p, (262.0,), ZC), mat="304L", explode=UP_LOWBRG, note=n)
    s.add("Wheel shroud, upper", shroud(YW, SHROUD_W, 352.0, 5.0, 150.0, tuple(HANGERS[:3]), (), (), ZC), mat="304L", cover=True, explode=UP_HOOD, note=n)
    s.add("Pinion shroud, upper", shroud(YP, SHROUD_P, 140.0, 65.0, 177.0, tuple(HANGERS[3:]), (), (), ZC), mat="304L", cover=True, explode=UP_HOOD, note=n)
    seats = [frame((sg * (HSG[0] + 30), y + pol(r, a)[0], ZC + pol(r, a)[1]), (sg, 0, 0)) for sg in (1, -1) for y, r, a in SHROUD_BOLTS]
    bolts(s, 12, seats, L=60, nut=False)
    cover_bolts(s, 12, [frame((x, y, z), (0, ny, nz)) for x in (-200, 200) for y, z, ny, nz in HANGERS], 25, UP_HOOD)


# ================================================================ oil system inside the casing
FLOW = dict(pinion=BASIS["lateral"]["pinion"]["bearing"]["oil_lpm"], wheel=BASIS["lateral"]["wheel"]["bearing"]["oil_lpm"], thrust=35.0, mesh_in=120.0, mesh_out=240.0)     # L/min each
Y_SPR, H_SPR = SPRAY
JET_X = [sg * (60 + 44 * i) for sg in (1, -1) for i in range(6)]


def _pipework(runs, extra=(), bores=()):
    """Welded pipe assembly: the outsides joined, then every bore cut through. runs: (points, outside, inside, bend radius)."""
    o = [sweep_tube(p, od, 0, r) for p, od, idd, r in runs]
    i = [sweep_tube(p, idd, 0, r) for p, od, idd, r in runs]
    return cut(fuse(*o, *extra), *i, *bores)


@memo
def oil_manifold(z, y_head, y_in, x_leg, z_saddle, spray, zc, yw, sizes, y_up, z_up, thrust):
    """Main oil pipe inside the lower casing, in global coordinates: inlet stub, header, a leg along each bearing wall and its risers."""
    (o4, i4), (o3, i3), (o15, i15), (o05, i05) = sizes
    ys, hs = spray
    runs = [([(0, y_in, z), (0, y_head, z)], o4, i4, 1), ([(-x_leg, y_head, z), (x_leg, y_head, z)], o3, i3, 1)]
    extra, bores = [], []
    for sg in (1, -1):
        x = sg * x_leg
        runs.append(([(x, y_head, z), (x, yw + 45, z)], o3, i3, 1))
        for y in (0.0, yw):
            runs.append(([(x, y, z), (x, y, z_saddle - 1)], o15, i15, 1))
            extra.append(box(x - 48, x + 48, y - 48, y + 48, z_saddle - 20, z_saddle))
        runs.append(([(x, y_up, z), (x, y_up, z_up - 1)], o15, i15, 1))
        extra.append(box(x - 42, x + 42, y_up - 42, y_up + 42, z_up - 16, z_up))
        xb = sg * (x_leg - 30)
        runs.append(([(xb, ys, z + 20), (xb, ys, zc - hs)], o15, i15, 1))
        extra.append(axial(xb - 28, xb + 28, ys, zc - hs, 60))
        bores.append(axial(xb - 30, xb + 30, ys, zc - hs, o15 + FIT))
        bores += [rod(i15, 30).moved(Location((x, y, z_saddle - 28))) for y in (0.0, yw)] + [rod(i15, 30).moved(Location((x, y_up, z_up - 28)))]
        extra += [rod(o3, 6).moved(frame((x, yw + 45, z), (0, 1, 0))), rod(o3, 6).moved(frame((x, y_head - i3 / 2 - 6, z), (0, 1, 0)))]
    yt, zt, xs_t = thrust
    runs.append(([(x_leg, yt, z), (x_leg, yt, zt), (xs_t[1], yt, zt), (xs_t[1], yt, zc - 208)], o05, i05, 32))
    runs.append(([(xs_t[0], yt, zt), (xs_t[0], yt, zc - 202.5)], o05, i05, 32))
    bores += [rod(i05, 12).moved(Location((xs_t[0], yt, zc - 210))), rod(i05, 12).moved(Location((xs_t[1], yt, zc - 214)))]
    c = _pipework(runs, extra, bores)
    c = holes(c, [Location((sg * x_leg + a, y + b, z_saddle)) for sg in (1, -1) for y in (0.0, yw) for a in (-35, 35) for b in (-35, 35)], 13.5, 21)
    c = holes(c, [Location((sg * x_leg + a, y_up + b, z_up)) for sg in (1, -1) for a in (-31, 31) for b in (-31, 31)], 10, 17)
    return holes(c, [Location((sg * (x_leg - 30) + a, ys + 38, zc - hs), (-90, 0, 0)) for sg in (1, -1) for a in (0,)], 8, 16)


@memo
def spray_bars(x_leg, y_up, z_up, spray, zc, size, jets, half_len):
    """The two bars that oil the teeth: the upper loop over the mesh and the straight lower bar. Global coordinates."""
    ys, hs = spray
    o, i = size
    z = zc + hs
    pts = [(x_leg, y_up, z_up + 1), (x_leg, y_up, z), (338, y_up, z), (338, ys, z), (-338, ys, z), (-338, y_up, z), (-x_leg, y_up, z), (-x_leg, y_up, z_up + 1)]
    feet = [box(sg * x_leg - 42, sg * x_leg + 42, y_up - 42, y_up + 42, z_up, z_up + 14) for sg in (1, -1)]
    seat = [frame((x, ys, z - o / 2 + 2), (0, 0, -1)) for x in jets]
    up = _pipework([(pts, o, i, 57)], feet, [rod(20 + FIT, 10).moved(q * Location((0, 0, -8))) for q in seat] + [rod(i, 20).moved(Location((sg * x_leg, y_up, z_up - 1))) for sg in (1, -1)])
    up = holes(up, [Location((sg * x_leg + a, y_up + b, z_up + 14)) for sg in (1, -1) for a in (-31, 31) for b in (-31, 31)], 11, 15)
    lo = _pipework([([(-half_len, ys, zc - hs), (half_len, ys, zc - hs)], o, i, 1)], [axial(a, b, ys, zc - hs, o) for a, b in ((-half_len - 6, -half_len), (half_len, half_len + 6))],
                   [rod(20 + FIT, 10).moved(frame((x, ys, zc - hs + o / 2 - 2), (0, 0, 1)) * Location((0, 0, -8))) for x in jets] + [rod(i * 0.9, 24).moved(Location((sg * (x_leg - 30), ys, zc - hs - 30))) for sg in (1, -1)])
    return Compound(children=[up, lo])


def nozzle(d_jet):
    """Spray nozzle: threaded shank, hexagon and a tip drilled to size. Seat at z = 0, jet along +Z."""
    n = fuse(rod(20, 6).moved(Location((0, 0, -6))), _hex(27, 10), rod(16, 20))
    return cut(n, rod(12, 20).moved(Location((0, 0, -7))), rod(d_jet, 40).moved(Location((0, 0, -7))))


PIPE4, PIPE3, PIPE15, PIPE05 = ((OD[n], OD[n] - 2 * WALL["40"][n]) for n in (4, 3, 1.5, 0.5))
Z_SADDLE, Y_UP, Z_UP = 1700.0, 350.0, ZC + 60.0

JET_D = (3.8, 5.4)


def oil_system(s: Sub):
    s.say("Piping oil to every bearing and to the spray bars above and below the teeth.")
    n1, d1, nps1, _ = L.NOZZLE["GB-N1 oil supply"]
    n2, d2, nps2, _ = L.NOZZLE["GB-N2 oil drain"]
    s.add("Oil supply flange GB-N1", flange(4), frame(n1, d1), mat="A105", kind="buy")
    m = oil_manifold(FEED_LEG_Z, FEED_Y, n1[1] + flange_len(4), BX, Z_SADDLE, SPRAY, ZC, YW, (PIPE4, PIPE3, PIPE15, PIPE05), Y_UP, Z_UP, (Y_THR, 1640.0, (602.5, 707.0)))
    s.add("Oil supply manifold", m, mat="A106B", explode=(0, -900, 0), note=f"{2 * FLOW['pinion'] + 2 * FLOW['wheel'] + FLOW['thrust'] + FLOW['mesh_in'] + FLOW['mesh_out']:.0f} L/min at 1.7 bar comes in at the side and splits to four bearings, the thrust bearing and two spray bars.")
    bolts(s, 12, [Location((sg * BX + a, y + b, Z_SADDLE - 20), (180, 0, 0)) for sg in (1, -1) for y in (YP, YW) for a in (-35, 35) for b in (-35, 35)], L=40, nut=False)
    for nm, y, q in (("pinion", YP, FLOW["pinion"]), ("wheel", YW, FLOW["wheel"])):
        d = round(orifice(q, 0.7), 1)
        s.add(f"Metering orifice, {nm} bearing", tube(PIPE15[1], d, 5), [Location((sg * BX, y, Z_SADDLE - 5.5)) for sg in (1, -1)], mat="316L", explode=(0, -900, 0),
              note=f"{d} mm hole. Passes {q:.0f} L/min to each bearing with a 0.7 bar drop.")
    up, lo = spray_bars(BX, Y_UP, Z_UP, SPRAY, ZC, PIPE15, tuple(JET_X), BX).solids()
    s.add("Upper spray bar", up, mat="A106B", explode=tuple(np.array(UP_CAP) * 1.15), note="Feeds a film of oil into the teeth just before they meet. Stands on the lower half, so lifting the cover breaks no pipe.")
    s.add("Lower spray bar", lo, mat="A106B", explode=(0, 0, 200), note="Two thirds of the gear oil goes here, onto the teeth as they part, to carry the heat away.")
    bolts(s, 10, [Location((sg * BX + a, Y_UP + b, Z_UP + 14)) for sg in (1, -1) for a in (-31, 31) for b in (-31, 31)], L=30, nut=False, explode=tuple(np.array(UP_CAP) * 1.15))
    r = PIPE15[0] / 2 + 0.05
    s.add("Spray nozzle, upper", nozzle(JET_D[0]), [frame((x, Y_SPR, ZC + H_SPR - r), (0, 0, -1)) for x in JET_X], mat="316L", explode=tuple(np.array(UP_CAP) * 1.15), note="3.8 mm jet, 10 L/min.")
    s.add("Spray nozzle, lower", nozzle(JET_D[1]), [frame((x, Y_SPR, ZC - H_SPR + r), (0, 0, 1)) for x in JET_X], mat="316L", explode=(0, 0, 200), note="5.4 mm jet, 20 L/min.")
    y_in = -232.0
    y0 = n2[1] + flange_len(8)
    s.add("Oil drain flange GB-N2", flange(8), frame(n2, d2), mat="A105", kind="buy")
    s.add("Oil drain nozzle pipe", tube(OD[8], OD[8] - 2 * WALL["40"][8], y_in - y0).moved(frame((n2[0], y0, n2[2]), (0, 1, 0))), mat="A106B", note="Runs less than a third full, so air can pass back over the oil and the casing never floods.")


# ================================================================ shaft driven main oil pump
PG = dict(m=7.0, z=12, shift=0.36, b=121.0, x0=840.0)   # gear pump: module, teeth, profile shift (enough that the root is not undercut), tooth width, start
PUMP_TEETH = (PG["m"], 0.0, 20.0, 1.0, 1.25, 0.30, 0.10, PG["shift"])


def pump_centres():
    """Working centre distance of the two shifted pump gears."""
    inv = lambda a: math.tan(a) - a
    a0 = math.radians(20)
    target = inv(a0) + 2 * math.tan(a0) * 2 * PG["shift"] / (2 * PG["z"])
    lo, hi = a0, math.radians(40)
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if inv(mid) < target else (lo, mid)
    return round(PG["m"] * PG["z"] * math.cos(a0) / math.cos(lo), 2)


A_PUMP = pump_centres()                                 # 88.3; the idler sits on the pinion side, which puts suction at the bottom
PUMP_BODY = (86.0, 70.0)                                # outside radius of the pump body round each gear, and radius of the tie bolts


PUMP_TIE = (-38, 0, 38, 142, 180, -142)                  # clear of the two port channels


def pump_flow():
    """Swept volume of the gear pair, cm3 per turn."""
    ra, rw = PG["m"] * (PG["z"] / 2 + 1 + PG["shift"]), A_PUMP / 2
    return 2 * math.pi * PG["b"] * (ra**2 - rw**2 - (math.pi * PG["m"] * math.cos(math.radians(20))) ** 2 / 12) / 1000


def stadium(r, a):
    return [(-a, r), (0, r), ((r, 0), (0, -r)), (-a, -r), ((-a - r, 0), (-a, r))]


@memo
def pump_parts(a, x0, b, teeth, z, noz_x, p1, p2, x_flange, ties, body_r):
    """Pump about the wheel axis: adapter, front plate, body, rear plate, both gears and the drive quill. Gears turn with the wheel; suction is below."""
    r_ch, (r_out, r_tie) = teeth[0] * (z / 2 + 1 + teeth[7]) + 0.15, body_r
    x1 = x0 + b
    tie = [(r_tie * math.cos(math.radians(t)) - (a if abs(t) > 90 else 0), r_tie * math.sin(math.radians(t))) for t in ties]
    adapter = rev([(x_flange - 9, 150), (x_flange - 9, 205.8), (x_flange, 205.8), (x_flange, 252), (x_flange + 22, 252), (x_flange + 22, 118), (x_flange + 45, 98), (790, 98), (790, 122),
                   (806, 122), (806, 80), (x_flange + 24, 80), (x_flange + 17, 115), (x_flange, 115), (x_flange, 150)], radii={5: 8, 7: 6})
    adapter = holes(adapter, [frame((x_flange + 22, *pol(230, 15 + 30 * i)), (1, 0, 0)) for i in range(12)], 17.5, 40)
    adapter = cut(adapter, *[axial(x_flange - 10, x_flange + 30, *pol(192, t), 11) for t in (45, 135)], axial(x_flange - 10, x_flange + 6, *pol(198, -90), 12.2))
    ring = [pol(108, 22.5 + 45 * i) for i in range(8)]
    adapter = cut(holes(adapter, [frame((790, *q), (-1, 0, 0)) for q in ring], 13.5, 17), *[axial(774, 790, *q, 20.5) for q in ring])
    front = fuse(prism(806, x0, stadium(r_out, a)), disc(806, x0 - 8, 122))
    front = cut(front, axial(805, x0 + 1, 0, 0, 54), axial(808, x0 + 1, -a, 0, 54), *[axial(805, 832, *q, 12) for q in ring], *[axial(x0 - 30, x0 + 1, *q, 16) for q in tie])
    # body with its two nozzles
    n6, n4 = flange(6), flange(4)
    zs, zd = p1 - 1950.0, p2 - 1950.0
    y6, y4 = flange_len(6), flange_len(4)
    # the suction neck changes from round to oval as it rises, so it clears the front plate and its screws
    oval = lambda hx, hy, z: Wire.make_ellipse(hy, hx, Plane((noz_x, 0, z), x_dir=(0, 1, 0), z_dir=(0, 0, 1)))
    ring_ = lambda r, z: Wire.make_circle(r, Plane((noz_x, 0, z), x_dir=(0, 1, 0), z_dir=(0, 0, 1)))
    z6 = zs + y6
    neck = lambda r, hx, hy, top: [Solid.make_loft([ring_(r, z6), oval(hx, hy, -126)]), Solid.extrude(Face(oval(hx, hy, -126.0)), Vector(0, 0, top + 126))]
    body = fuse(prism(x0, x1, stadium(r_out, a)), *neck(OD[6] / 2, 60.5, 82, -60), prism(x0 + 1, x1 - 1, [(-a, 60), (62, 60), (62, 100), (-a, 100)]), rod(OD[4], zd - y4 - 90).moved(Location((noz_x, 0, 90))))
    port_lo = [*neck(77.0, 52, 73, -88), box(x0 + 12, x1 - 12, -a / 2 - 26, 45, 10 - r_out, -34), box(x0 + 12, x1 - 12, -30, 45, -96, 14 - r_out)]
    port_hi = [rod(102.3, 120).moved(Location((noz_x, 0, 86))), box(x0 + 12, x1 - 12, -a / 2 - 26, 45, 34, 90)]
    body = cut(body, axial(x0 - 1, x1 + 1, 0, 0, 2 * r_ch), axial(x0 - 1, x1 + 1, -a, 0, 2 * r_ch), *port_lo, *port_hi, *[axial(x0 - 1, x1 + 1, *q, 17.5) for q in tie])
    body = fuse(body, n6.moved(Location((noz_x, 0, zs), (180, 0, 0))), n4.moved(Location((noz_x, 0, zd))))
    rear = prism(x1, x1 + 40, stadium(r_out, a))
    rear = fuse(rear, disc(x1 + 38, x1 + 46, 44, y=-a / 2))
    rear = cut(rear, axial(x1 - 1, x1 + 32, 0, 0, 54), axial(x1 - 1, x1 + 32, -a, 0, 54), *[axial(x1 - 1, x1 + 41, *q, 17.5) for q in tie], *[axial(x1 + 30, x1 + 41, *q, 34) for q in tie])
    # rotors
    g = lambda first: Solid.extrude(gear_face(z, 0, first, teeth, fine=False), Vector(b - 0.12, 0, 0)).moved(Location((x0 + 0.06, 0, 0)))
    drive = fuse(g(math.pi + math.pi / z), rev([(766, 0), (766, 19), (768, 21), (x0 + 1, 21), (x0 + 1, 0)]), rev([(x1 - 1, 0), (x1 - 1, 21), (x1 + 30, 21), (x1 + 30, 0)]))
    idle = fuse(g(0.0), rev([(810, 0), (810, 21), (x0 + 1, 21), (x0 + 1, 0)]), rev([(x1 - 1, 0), (x1 - 1, 21), (x1 + 30, 21), (x1 + 30, 0)]))
    quill = rev([(684, 0), (684, 26), (686, 28), (728, 28), (730, 26), (734, 13), (752, 13), (760, 32), (802, 32), (802, 21), (764, 21), (764, 0)])
    valve_ = rev([(x1 + 46, 0), (x1 + 46, 38), (x1 + 88, 38), (x1 + 88, 20), (x1 + 102, 20), (x1 + 102, 0)])
    return Compound(children=[adapter, front, body, rear, drive, idle, quill, valve_])


PUMP_X = THRUST_R[3]


def oil_pump(s: Sub):
    s.say("Fitting the main oil pump on the end of the wheel shaft. If the power fails, the shaft itself keeps the oil flowing.")
    p1, p2 = L.NOZZLE["GB-P1 shaft driven pump suction"][0], L.NOZZLE["GB-P2 shaft driven pump discharge"][0]
    adapter, front, body, rear, drive, idle, quill, rv = pump_parts(A_PUMP, PG["x0"], PG["b"], PUMP_TEETH, PG["z"], p1[0], p1[2], p2[2], PUMP_X, PUMP_TIE, PUMP_BODY).solids()
    e = lambda x: (x, 0, 0)
    x1 = PG["x0"] + PG["b"]
    s.add("Pump adapter", adapter, AT_W, mat="GJS-400", explode=e(720), note="Carries the pump and closes the thrust bearing.")
    bolts(s, 16, [AT_W * frame((PUMP_X + 22, *pol(230, 15 + 30 * i)), (1, 0, 0)) for i in range(12)], L=45, nut=False, washers=False, grade="8.8", explode=e(780))
    s.add("Oil pump front plate", front, AT_W, mat="GJS-400", explode=e(860))
    bolts(s, 12, [AT_W * frame((790, *pol(108, 22.5 + 45 * i)), (-1, 0, 0)) for i in range(8)], L=40, nut=False, washers=False, cap=True, grade="8.8", explode=e(800))
    s.add("Oil pump body", body, AT_W, mat="GJS-400", tol=0.6, explode=e(1120), note=f"Gear pump, {pump_flow():.0f} cm3 a turn: about {pump_flow() * 1.8 * 0.93:.0f} L/min at 5 bar and 1,800 rpm, a fifth more than the machines need. Suction GB-P1 is below, discharge GB-P2 on top.")
    s.add("Oil pump rear plate", rear, AT_W, mat="GJS-400", explode=e(1380))
    tie = [(PUMP_BODY[1] * math.cos(math.radians(t)) - (A_PUMP if abs(t) > 90 else 0), PUMP_BODY[1] * math.sin(math.radians(t))) for t in PUMP_TIE]
    bolts(s, 16, [AT_W * frame((x1 + 30, *q), (1, 0, 0)) for q in tie], L=180, nut=False, washers=False, grade="8.8", explode=e(1450))
    s.add("Oil pump drive gear", drive, AT_W, mat="18CrNiMo7-6", tol=0.25, explode=e(1000))
    s.add("Oil pump idler gear", idle, AT_W * Location((0, -A_PUMP, 0)), mat="18CrNiMo7-6", tol=0.25, explode=e(1000))
    s.add("Oil pump bushing", tube(54, 42, 30), [AT_W * frame((x, y, 0), (1, 0, 0)) for x in (809, x1 + 1) for y in (0, -A_PUMP)], mat="BRONZE", explode=e(1000))
    s.add("Oil pump drive quill", quill, AT_W, mat="42CrMo4", explode=e(620), note="Splined at both ends. It lets the wheel shaft move in its bearings without loading the pump. The 26 mm neck is the weak point on purpose: if the pump ever seized, the neck would break and the shaft would keep turning. Splines are not drawn.")
    s.add("Oil pump relief valve", rv, AT_W * Location((0, -A_PUMP / 2, 0)), mat="WCB", kind="buy", explode=e(1500), note="Opens at 7 bar and returns oil to suction inside the pump.")


# ================================================================ barring gear on the free end of the pinion
XB = -868.0                                             # middle of the worm wheel
A_WORM = 157.5                                          # worm to worm wheel: module 6.3, two starts, 40 teeth
BAR_Z, BAR_A = (17, 55), 74.0                           # helical pair between motor and worm, module 2. No common factor, so the teeth wear evenly
BAR_BETA = math.acos(sum(BAR_Z) / BAR_A)
BAR_TEETH = (2.0, BAR_BETA, 20.0, 1.0, 1.25, 0.30, 0.08)
BAR_RATIO = BAR_Z[1] / BAR_Z[0] * 40 / 2                # 64.7 in all
Y_MOTOR, Z_MOTOR = YP - A_WORM + BAR_A, ZC + 222.0
LID_BOLTS = [18 + 36 * i for i in range(10)]
CASE_BOLTS = tuple((round(80 * math.cos(math.radians(a)), 2), round(80 * math.sin(math.radians(a)), 2)) for a in (-90, -140, -40, -190, 10)) + ((-56.0, 66.0), (56.0, 66.0), (0.0, 120.0))     # from the worm axis


def _hull(r1, r2, a, z0, z1) -> Solid:
    """Plate round two circles, r1 at the origin and r2 at Y = a."""
    k = math.asin((r1 - r2) / a)
    p = lambda r, y, q: Vector(r * math.cos(q), y + r * math.sin(q), z0)
    e = [Edge.make_three_point_arc(p(r1, 0, math.pi - k), p(r1, 0, -math.pi / 2), p(r1, 0, k)), Edge.make_line(p(r1, 0, k), p(r2, a, k)),
         Edge.make_three_point_arc(p(r2, a, k), p(r2, a, math.pi / 2), p(r2, a, math.pi - k)), Edge.make_line(p(r2, a, math.pi - k), p(r1, 0, math.pi - k))]
    return Solid.extrude(Face(Wire(e)), Vector(0, 0, z1 - z0))


@memo
def barring_parts(xb, aw, lid_bolts, case_bolts):
    """Overrunning clutch and worm reducer about the pinion axis (X as in the machine)."""
    inner = rev([(-776, 65), (-776, 82.5), (-700, 82.5), (-700, 70), (-705, 65)])
    plate = holes(disc(-792, -776, 78), [frame((-792, *pol(49, 60 * i + 30)), (-1, 0, 0)) for i in range(6)], 13.5, 17, cbore=(20, 12.5))
    sprag = prism(-763, -713, [(82.6, -3.2), ((82.55, 0.4), (82.6, 3.8)), (90, 2.6), (99.7, 5.6), ((99.95, 1.8), (99.8, -2.0)), (92, -2.4)])
    cage = fuse(disc(-768, -764, 96, 87), disc(-712, -708, 96, 87), *[axial(-766, -710, *pol(91.5, 360 / 28 * (i + 0.5)), 5) for i in range(28)])
    cup = rev([(-704, 100), (-704, 126), (-706, 128), (-814, 128), (-816, 126), (-816, 50), (-822, 45), (-914, 45), (-916, 43), (-916, 0), (-802, 0), (-802, 94), (-796, 100)], radii={11: 4})
    cup = cut(cup, box(-890, -846, 40, 48, -7, 7))
    # worm wheel: hub, web and a rim whose tip follows the worm. One tooth space faces the worm
    rim = [(-26, 104), (-26, 126), (-17, 134.5), (-math.sqrt(25.2**2 - 23**2), 134.5)]
    arc = [(x, 157.5 - math.sqrt(25.2**2 - x * x)) for x in np.linspace(rim[-1][0], -rim[-1][0], 9)[1:-1]]
    half_ = [(-22, 45), (-22, 77), (-12, 80), (-12, 100), *rim]
    ww = rev([(xb + x, r) for x, r in half_ + arc + [(-x, r) for x, r in half_[::-1]]])
    space = Solid.extrude(Face(Wire.make_polygon([(-32, 117.5, -3.0), (-32, 126, -5.6), (-32, 138, -10.6), (-32, 138, 10.6), (-32, 126, 5.6), (-32, 117.5, 3.0)], close=True)), Vector(64, 0, 0))
    tilt = -math.degrees(math.atan(0.2))
    ww = cut(ww, *[space.moved(Location((xb, 0, 0)) * spin(9 * i) * Location((0, 0, 0), (0, tilt, 0))) for i in range(40)], box(xb - 25, xb + 25, 40, 50, -7, 7), *[axial(xb - 25, xb + 25, *pol(90, 60 * i), 18) for i in range(6)])
    # worm on a vertical shaft, two threads cut as helical grooves
    wz = [(0, -140), (17.5, -140), (17.5, -122), (22, -122), (22, -64), (37.8, -59), (37.8, 59), (22, 64), (22, 128), (17.5, 128), (17.5, 171), (15, 171), (15, 200), (0, 200)]
    blank = Solid.revolve(Face(Wire.make_polygon([(r, 0, z) for r, z in wz], close=True)), 360, Axis.Z)
    lead, tall = 2 * math.pi * 6.3, 130.0
    side = [(r, (2.35 + (r - 23.94) * 0.3636) * 2 * math.pi / lead) for r in np.linspace(23.94, 40, 7)]                 # half the groove, 20 degree flanks, as an angle across the worm
    pt = lambda r, a: Vector(r * math.cos(a), r * math.sin(a), 0)
    (r0, a0), (r1, a1) = side[0], side[-1]
    groove = Face(Wire([Edge.make_spline([pt(r, a) for r, a in side]), Edge.make_three_point_arc(pt(r1, a1), pt(r1, 0), pt(r1, -a1)),
                        Edge.make_spline([pt(r, -a) for r, a in side[::-1]]), Edge.make_three_point_arc(pt(r0, -a0), pt(r0, 0), pt(r0, a0))]))
    g = Solid.extrude_linear_with_rotation(groove, (0, 0, 0), (0, 0, tall), 360 * tall / lead)
    worm = _single(cut(blank, *[g.moved(Location((0, 0, -tall / 2), (0, 0, 180 * k - 180 * tall / lead))) for k in (0, 1)]))
    if worm.volume > blank.volume - 120e3:
        raise ValueError("the worm thread was not cut")
    at_w = Location((xb, -aw, 0))
    # housing: worm wheel chamber open toward the outer cover, worm chamber beside it, and the seat of the first gear stage on top
    o = fuse(disc(-918, -820, 160), box(-918, -820, -aw - 62, -aw + 62, -150, 150), box(-918, -820, -aw - 62, 148, -162, -128), box(-918, -820, -aw - 90, 178, -162, -148),
             box(-918, -820, -aw, -44, 90, 150), _hull(70, 40, 74, 126, 149).moved(at_w), _hull(88, 54, 74, 148, 160).moved(at_w))
    h = cut(o, disc(-919, -829, 137), box(-908, -829, -aw - 50, -aw + 50, -138, 116), rod(78, 60).moved(at_w * Location((0, 0, 101))))
    h = fuse(h, disc(-842, -828.5, 82, 70), rod(84, 28).moved(at_w * Location((0, 0, -140))))
    h = cut(h, axial(-845, -819, 0, 0, 140), rod(62, 40).moved(at_w * Location((0, 0, -140))), disc(xb - 27, xb + 27, 136))
    h = holes(h, [Location((x, y, -148)) for x in (-902, -836) for y in (-aw - 76, 163)], 14, 20)
    h = holes(h, [at_w * Location((x, y, 160)) for x, y in case_bolts], 8, 13)
    h = holes(h, [at_w * Location((x, y, 160)) for x, y in ((31.8, 31.8), (-31.8, 31.8), (-31.8, -31.8), (31.8, -31.8))], 6, 15)
    h = holes(h, [frame((-918, *pol(148.5, a)), (-1, 0, 0)) for a in lid_bolts], 8, 9)
    lid = rev([(-930, 0), (-930, 158), (-928, 160), (-918, 160), (-918, 136.8), (-913, 136.8), (-913, 129), (-918, 127), (-918, 104), (-896, 100), (-896, 90), (-914, 90), (-914, 82), (-920, 82), (-920, 0)])
    lid = holes(lid, [frame((-930, *pol(148.5, a)), (-1, 0, 0)) for a in lid_bolts], 9, 13)
    brg = lambda x0, x1, r0, r1: disc(x0, x1, r1, r0)
    return Compound(children=[inner, plate, sprag, cage, cup, ww, worm.moved(at_w), h, lid, brg(-842, -824, 45, 70), brg(-914, -896, 45, 90)])


@memo
def barring_stage(teeth_args, z, a, case_bolts):
    """First gear stage of the barring gear, drawn about the worm axis with Z up. The motor stands on the case at Y = a."""
    up = Location((0, 0, 0), (0, -90, 0))                                    # turns the X axis of the gear drawings to Z
    d1, d2 = (tooth_space(n, *teeth_args, n_inv=6, n_tro=8)[2] for n in z)
    helical = lambda n, bore, first, face, r, hand: Solid.extrude_linear_with_rotation(gear_face(n, bore, first, teeth_args, fine=False), (0, 0, 0), (face, 0, 0),
                                                                                       math.degrees(face * math.tan(teeth_args[1]) / r) * hand).moved(up)
    wheel = helical(z[1], 30, 0.0, 22.0, d2["r"], -1).moved(Location((0, 0, 171)))
    pinion = fuse(helical(z[0], 0, math.pi + math.pi / z[0], 22.0, d1["r"], 1).moved(Location((0, a, 171))), rod(28, 18).moved(Location((0, a, 192))))
    nut = cut(rod(44, 7), rod(30, 9).moved(Location((0, 0, -1)))).moved(Location((0, 0, 193)))
    carrier_ = Solid.revolve(Face(Wire.make_polygon([(31, 0, 118), (39, 0, 118), (39, 0, 160), (52, 0, 160), (52, 0, 168.5), (24, 0, 168.5), (24, 0, 146), (31, 0, 146)], close=True)), 360, Axis.Z)
    carrier_ = holes(carrier_, [Location((x, y, 168.5)) for x in (31.8, -31.8) for y in (31.8, -31.8)], 6.6, 9, cbore=(11, 6.5))
    case = fuse(_hull(72, 38, a, 160, 222), _hull(88, 54, a, 160, 170), rod(208, 20).moved(Location((0, a, 202))))
    case = cut(case, _hull(64, 30, a, 159, 202), rod(72, 30).moved(Location((0, a, 200))), rod(130.4, 6).moved(Location((0, a, 217.8))))
    case = holes(case, [Location((x, y, 170)) for x, y in case_bolts], 9, 11)
    case = holes(case, [Location((0, a, 222)) * q for q in circle(4, 82.5, axis=(0, 0, 1), ref=(1, 0, 0), start=45)], 12, 18)
    return Compound(children=[wheel, pinion, nut, carrier_, case])


@memo
def vertical_motor(d, length, spigot, flange_od, bc):
    """Flange mounted motor standing on z = 0, shaft pointing down."""
    r = d * 0.44
    frame_ = fuse(rod(2 * r, length * 0.72).moved(Location((0, 0, 14 + length * 0.10))), *[box(r - 2, d / 2, -1.6, 1.6, length * 0.16, length * 0.80).moved(Location((0, 0, 0), (0, 0, 10 * i))) for i in range(36)])
    fl = fuse(rod(flange_od, 14), rev([(12, 0), (12, flange_od * 0.40), (16 + length * 0.10, r + 4), (16 + length * 0.10, 0)], axis="z"), rod(spigot, 4).moved(Location((0, 0, -3.5))))
    fl = holes(fl, circle(4, bc / 2, (0, 0, 14), (0, 0, 1), (1, 0, 0), 45), 13.5, 15)
    fl = _single(fl.cut(frame_, *[rod(27, 42).moved(q) for q in circle(4, bc / 2, (0, 0, 14), (0, 0, 1), (1, 0, 0), 45)]))
    cowl = cut(rod(d + 3, length * 0.24).moved(Location((0, 0, length * 0.80))), rod(d + 0.6, length * 0.24 - 3).moved(Location((0, 0, length * 0.80 - 0.01))),
               *[rod(16, 10).moved(Location((40 * math.cos(t), 40 * math.sin(t), length * 1.04 - 5))) for t in np.linspace(0, 2 * math.pi, 9)[:-1]],
               *[rod(16, 10).moved(Location((78 * math.cos(t), 78 * math.sin(t), length * 1.04 - 5))) for t in np.linspace(0, 2 * math.pi, 15)[:-1]])
    shaft = rod(38, 8.4).moved(Location((0, 0, -12)))
    tb = _single(box(r - 6, d / 2 + 62, -58, 58, length * 0.36, length * 0.62).cut(frame_))
    return Compound(children=[frame_, fl, cowl, shaft, tb])


def barring_gear(s: Sub):
    s.say("Adding the barring motor, which turns the shafts slowly while they cool so they do not bend.")
    inner, plate, sprag, cage, cup, ww, worm, housing, lid, b1, b2 = barring_parts(XB, A_WORM, tuple(LID_BOLTS), CASE_BOLTS).solids()
    wheel1, pinion1, nut1, carrier1, case1 = barring_stage(BAR_TEETH, BAR_Z, BAR_A, CASE_BOLTS).solids()
    e = lambda x, z=0: (x, 0, z)
    s.add("Clutch inner ring", inner, AT_P, mat="M50", explode=e(-120, 700))
    s.add("Clutch end plate", plate, AT_P, mat="42CrMo4", explode=e(-220, 700))
    bolts(s, 12, [AT_P * frame((-779.5, *pol(49, 60 * i + 30)), (-1, 0, 0)) for i in range(6)], L=25, nut=False, washers=False, cap=True, grade="10.9", explode=e(-220, 700))
    s.add("Clutch sprag", sprag, [AT_P * spin(360 / 28 * i) for i in range(28)], mat="M50", explode=e(-420), note="28 sprags grip when the motor drives and let go when the turbine overtakes it. Above 700 rpm they lift clear, so nothing rubs at full speed.")
    s.add("Clutch cage", cage, AT_P, mat="17-4PH", explode=e(-420))
    s.add("Clutch outer ring with drive shaft", cup, AT_P, mat="42CrMo4", explode=e(-560), note="Wider than the sprags, so the pinion can still float endways.")
    s.add("Barring gear worm wheel", ww, AT_P, tol=0.6, ang=1.1, mat="BRONZE", spec="CuSn12Ni2-GC centrifugally cast bronze, EN 1982", kind="buy", explode=e(-700),
          note=f"40 teeth on a two-start worm. With the helical pair above it, {BAR_RATIO:.1f} to 1 in all: the pinion turns at {1750 / BAR_RATIO:.0f} rpm and the generator at {1750 / BAR_RATIO / G.u:.0f}.")
    s.add("Barring gear worm", worm, AT_P, tol=0.8, ang=1.0, mat="18CrNiMo7-6", kind="buy", explode=e(-700, 260))
    s.add("Barring gear housing", housing, AT_P, snug=(6, 8, 62, 78), mat="GJL-250", kind="buy", finish="blue", explode=e(-860))
    s.add("Barring gear housing cover", lid, AT_P, mat="GJL-250", kind="buy", finish="blue", explode=e(-1000))
    bolts(s, 8, [AT_P * frame((-930, *pol(148.5, a)), (-1, 0, 0)) for a in LID_BOLTS], L=20, nut=False, washers=False, explode=e(-1000))
    s.add("Barring gear bearing, clutch side", b1, AT_P, mat="M50", kind="buy", explode=e(-640), note="Ball bearing, drawn as a ring.")
    s.add("Barring gear bearing, outer", b2, AT_P, mat="M50", kind="buy", explode=e(-920), note="Ball bearing, drawn as a ring.")
    at_1 = AT_P * Location((XB, -A_WORM, 0))
    s.add("Worm shaft bearing", tube(62, 35, 18), snug=(35,), at=[at_1 * Location((0, 0, z)) for z in (-140, 128)], mat="M50", kind="buy", pn="GB-270", explode=e(-700, 260), note="35 x 62 x 18 taper roller bearing, drawn as a ring.")
    s.add("Worm bearing carrier", carrier1, at_1, snug=(62,), mat="GJL-250", kind="buy", pn="GB-271", explode=e(-780, 330), note="Comes out with the bearing, which leaves a hole big enough for the worm.")
    bolts(s, 6, [at_1 * Location((x, y, 162)) for x in (31.8, -31.8) for y in (31.8, -31.8)], L=16, nut=False, washers=False, cap=True, grade="8.8", explode=e(-780, 330))
    s.add("Barring gear first stage wheel", wheel1, at_1, snug=(30,), mat="18CrNiMo7-6", kind="buy", pn="GB-272", tol=0.5, ang=1.1, explode=e(-820, 380), note="55 teeth, module 2, helical.")
    s.add("Barring gear first stage lock nut", nut1, at_1, snug=(30,), mat="8.8", kind="buy", pn="GB-273", explode=e(-820, 420))
    s.add("Barring gear first stage case", case1, at_1, snug=(12,), mat="GJL-250", kind="buy", finish="blue", pn="GB-274", explode=e(-860, 460))
    bolts(s, 8, [at_1 * Location((x, y, 170)) for x, y in CASE_BOLTS], L=20, nut=False, washers=False, cap=True, grade="8.8", explode=e(-860, 460))
    s.add("Barring motor pinion", pinion1, at_1, mat="18CrNiMo7-6", kind="buy", pn="GB-275", tol=0.5, ang=1.1, explode=e(-860, 490), note="17 teeth. Its shank is fixed in the end of the motor shaft.")
    at_m = Location((XB, Y_MOTOR, Z_MOTOR), (0, 0, -90))
    for (nm, mat, share), q in zip((("frame", "GJL-250", 0.80), ("flange end shield", "GJL-250", 0.10), ("fan cowl", "PANEL", 0.03), ("shaft end", "42CrMo4", 0.04), ("terminal box", "A356", 0.03)),
                                   vertical_motor(MOTOR[132][1], MOTOR[132][2], 130, 200, 165).solids()):
        s.add(f"Barring motor: {nm}", q, at_m, mat=mat, kind="buy", mass=MOTOR[132][7] * share, finish="blue" if mat == "GJL-250" else None, explode=e(-860, 500), note="7.5 kW, 1,750 rpm, IEC frame 132, standing on its flange.")
    bolts(s, 12, [at_m * q for q in circle(4, 82.5, (0, 0, 14), (0, 0, 1), (1, 0, 0), 45)], L=30, nut=False, washers=False, explode=e(-860, 500))
    # bracket on the lower casing
    y0, y1 = YP - A_WORM - 92, YP + 180
    z_sh = ZC - 162
    gus = [(-670, 1540), (-670, 1725), (-700, 1725), (-700, z_sh - 20), (-925, z_sh - 20), (-925, z_sh - 48)]
    web = [extrude_poly(gus, 16).moved(Location(Plane(origin=(0, y + 8, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))) for y in (y0 + 50, y1 - 50)]
    br = fuse(box(-670, -650, y0, y1, 1540, 1725), box(-928, -700, y0, y1, z_sh - 20, z_sh), *web)
    pos = BRACKET_BOLTS
    feet = [(x, YP + y) for x in (-902, -836) for y in (-A_WORM - 76, 163)]
    br = holes(br, [frame((-670, y, z), (-1, 0, 0)) for y, z in pos], 22, 21)
    br = holes(br, [Location((x, y, z_sh)) for x, y in feet], 14, 21)
    s.add("Barring gear bracket", br, mat=STEEL, explode=e(-860), note="Bolted to the lower half only, so the cover lifts off without touching the barring gear.")
    bolts(s, 20, [frame((-670, y, z), (-1, 0, 0)) for y, z in pos], L=45, nut=False, washers=False, explode=e(-900))
    bolts(s, 12, [Location((x, y, z_sh + 14)) for x, y in feet], grip=34, explode=e(-860))
    guard = fuse(tube(296, 288, 126).moved(frame((-819.5, 0, 0), (1, 0, 0))), tube(314, 288, 5).moved(frame((-819.5, 0, 0), (1, 0, 0))))
    s.add("Clutch cover", guard, AT_P, mat=STEEL, cover=True, explode=e(-480, 420), note="Encloses the clutch, which runs in a mist of oil from the bearing.")


# ================================================================ instruments and wiring
def probe_parts(reach):
    """Proximity probe: tip at z = 0 facing the shaft, seat of the lock nut at z = reach. Holder, then the head with its cable gland."""
    body = fuse(rod(8, 6), rod(9.8, reach + 1).moved(Location((0, 0, 5))))
    nut = cut(_hex(19, 7).moved(Location((0, 0, reach))), rod(9.8, 20).moved(Location((0, 0, reach - 5))))
    head = cut(fuse(rod(30, 34), _hex(19, 12).moved(Location((0, 0, 34))), rod(12, 12).moved(Location((0, 0, 46)))), rod(9.8, 12).moved(Location((0, 0, -6)))).moved(Location((0, 0, reach + 7)))
    return body, nut, head


def rtd_parts(insert):
    """Spring loaded temperature element: seat at z = 0, tip along -Z."""
    return rod(6, insert).moved(Location((0, 0, -insert))), fuse(_hex(17, 9), rod(13, 26), rod(18, 14).moved(Location((0, 0, 22))))


def lead(pts, d=8.0, r=22.0):
    return sweep_tube(pts, d, 0, r)


def instruments(s: Sub):
    s.say("Wiring the sensors: shaft movement at every bearing, oil film temperature, and casing vibration.")
    gap = 1.25
    heads = {}
    # ---- radial probes, two at 90 degrees at each bearing, and one phase probe on each shaft
    for nm, (at, r_sh, _, r_fl, *_, probes) in COVERS.items():
        ex = (260 if nm == "engine side" else -260, 0, 1900)
        reach = r_fl - 4 - (r_sh + gap)
        q = [at * out_from(x, a, r_sh + gap) for x, a in probes[:2]]
        body, nut, head = probe_parts(reach)
        s.add(f"Shaft vibration probe, {nm}", body, q, mat="316L", kind="buy", explode=ex, note="Eddy current probe, 1.25 mm from the shaft. Two at right angles show the full orbit of the shaft in its bearing.")
        heads[nm] = [at * out_from(x, a, r_fl - 4 + 7 + 58) for x, a in probes[:2]]
        s.std("PRB-nut", "Probe lock nut", lambda: probe_parts(50.0)[1].moved(Location((0, 0, -50.0))), [f * Location((0, 0, reach)) for f in q], mat="316L", kind="buy", explode=ex)
        s.std("PRB-head", "Probe head with cable gland", lambda: probe_parts(50.0)[2].moved(Location((0, 0, -50.0))), [f * Location((0, 0, reach)) for f in q], mat="316L", kind="buy", explode=ex)
        if len(probes) > 2:
            x, a = probes[2]
            f = at * out_from(x, a, r_sh + gap)
            s.add(f"Phase reference probe, {'pinion' if r_sh < 100 else 'wheel'}", body, f, mat="316L", kind="buy", explode=ex, note="Sees one notch in the shaft each turn, which gives the speed and the angle of any imbalance.")
            s.std("PRB-nut", "", None, f * Location((0, 0, reach)), mat="316L")
            s.std("PRB-head", "", None, f * Location((0, 0, reach)), mat="316L")
            heads[nm].append(at * out_from(x, a, r_fl - 4 + 7 + 58))
    # ---- probes over the thrust collar: two radial, two axial
    r_top = THRUST_R[1] + 14
    ex = (150, 0, 1700)
    q = [AT_W * out_from(PROBE_THR, a, R_COL + gap) for a in (45, 135)]
    s.add("Shaft vibration probe, thrust end", probe_parts(r_top - R_COL - gap)[0], q, mat="316L", kind="buy", explode=ex)
    seats_r = [f * Location((0, 0, r_top - R_COL - gap)) for f in q]
    ax = [AT_W * frame((COLLAR[1] + gap, *pol(192, a)), (1, 0, 0)) for a in (45, 135)]
    r_ax = PUMP_X + 22 - COLLAR[1] - gap
    s.add("Axial position probe", probe_parts(r_ax)[0], ax, mat="316L", kind="buy", explode=(780, 0, 0), note="A pair watching the thrust collar. If both see it move too far, the machine trips.")
    seats_ax = [f * Location((0, 0, r_ax)) for f in ax]
    s.std("PRB-nut", "", None, seats_r, mat="316L")
    s.std("PRB-head", "", None, seats_r, mat="316L")
    s.std("PRB-nut-A", "Probe lock nut, axial", lambda: probe_parts(50.0)[1].moved(Location((0, 0, -50.0))), seats_ax, mat="316L", kind="buy", explode=(780, 0, 0))
    s.std("PRB-head-A", "Probe head with cable gland, axial", lambda: probe_parts(50.0)[2].moved(Location((0, 0, -50.0))), seats_ax, mat="316L", kind="buy", explode=(780, 0, 0))
    # ---- temperature elements
    el, hd = rtd_parts(r_top - 166.5)
    q = [AT_W * out_from(THRUST_RTD_X, a, r_top) for a in (67.5, 112.5)]
    s.add("Thrust bearing temperature element", el, q, mat="316L", kind="buy", explode=ex, note="Tip sits in the pad, 5 mm behind the babbitt.")
    s.add("Temperature element head", hd, q, mat="316L", kind="buy", explode=ex)
    el, hd = rtd_parts(236 - 146.0)
    q = [AT_W * out_from(sg * 550, a, 236) for sg in (1, -1) for a in RTD_W]
    s.add("Wheel bearing temperature element", el, q, mat="316L", kind="buy", explode=(0, 0, -260), note="Two in the loaded half of each bearing, 2 mm behind the babbitt.")
    s.add("Temperature element head, wheel bearing", hd, q, mat="316L", kind="buy", explode=(0, 0, -260))
    glands = []
    for sg in (1, -1):
        for k, a in enumerate(RTD_W):
            y0, z0 = pol(236 + 36, a)
            y0, z0 = y0 + YW, z0 + ZC
            zt = 1553 + 14 * k
            s.add("Temperature lead, wheel bearing", lead([(sg * 550, y0, z0), (sg * 550, y0 + pol(24, a)[0], z0 + pol(24, a)[1]), (sg * (546 + 8 * k), y0 + pol(24, a)[0] - 30, zt), (sg * (546 + 8 * k), -259.5, zt)], 4.0, 9), mat="HOSE", explode=(0, 0, -260))
        for k, piv in enumerate((PIVOTS[0], PIVOTS[4])):
            a = piv - 10.2
            y0, z0 = pol(118.5, a)
            way = [(sg * 524, y0, ZC + z0), (sg * 614, y0, ZC + z0)]
            if k == 0:
                way += [(sg * 614, -165, ZC + 150), (sg * 614, -232, ZC + 60), (sg * 614, -232, 1796), (sg * 614, -259.5, 1796)]
            else:
                way += [(sg * 614, *(np.array(pol(216, a)) + (0, ZC))), (sg * 614, -100, ZC + 226), (sg * 614, -246, ZC + 110), (sg * 614, -246, 1806), (sg * 614, -259.5, 1806)]
            s.add(f"Pinion bearing temperature element, {'left' if k == 0 else 'top'} pad", lead(way, 4.0, 9), mat="316L", kind="buy", explode=tuple(np.array(UP_BRG) * 0.93),
                  note="In the two pads that carry the load, 2 mm behind the babbitt. The lead runs out through the end plate.")
        glands += [frame((sg * 614, YA[1], 1800), (0, -1, 0)), frame((sg * 550, YA[1], 1560), (0, -1, 0))]
    gl = fuse(rod(22, 32).moved(Location((0, 0, -32))), _hex(30, 12), rod(24, 24))
    s.add("Lead gland through the casing wall", gl, glands, mat="316L", kind="buy", note="Potted so oil cannot creep along the wires.")
    # ---- casing vibration
    acc = fuse(_hex(25, 22), rod(24, 48), rod(14, 60))
    s.add("Casing accelerometer", acc, frame((480, -300, 1800), (0, -1, 0)), mat="316L", kind="buy", note="Hears tooth and bearing trouble weeks before the shaft probes do.")
    # ---- junction boxes on the operator side, below the flange bolts
    w, h, d = 230.0, 216.0, 130.0
    z_box, y_c, z_c = 1618.0, -378.0, 1648.0
    hub = y_c - (YA[1] - 8)                                                        # conduit height above the back of the box, negative Y
    box_ = cut(box(-w / 2, w / 2, 0, d - 3, 0, h), box(-w / 2 + 2, w / 2 - 2, 2, d, 2, h - 2), *[rod(34, 30).moved(frame((sg * w / 2 - 15, -hub, z_c - z_box), (1, 0, 0))) for sg in (1, -1)])
    door = fuse(box(-w / 2, w / 2, d - 3, d, 0, h), *[box(w / 2 - 14, w / 2 - 6, d, d + 9, z, z + 26) for z in (40, h - 66)])
    turn = Location((0, 0, 0), (0, 0, 180))
    ats = {n: Location((x, YA[1] - 8, z_box)) * turn for n, x in (("vibration", 126.0), ("temperature", -126.0))}
    for n, q in ats.items():
        s.add(f"Junction box, {n}", box_, q, mat="316L", kind="buy", note="Stainless weatherproof box." + (" Holds the probe drivers." if n == "vibration" else ""))
        s.add(f"Junction box door, {n}", door, q, mat="316L", kind="buy", cover=True)
    s.add("Junction box foot", box(-12, 12, -8, 0, -12, 12), [q * Location((x, 0, z)) for q in ats.values() for x in (-85, 85) for z in (25, h - 25)], mat="316L", note="Welded to the casing.")
    s.add("Probe driver", box(-11, 11, 2, 60, -28, 28), [ats["vibration"] * Location((x, 0, z)) for x in (-75, -45, -15, 15, 45, 75) for z in (90, 165)], mat="6061", kind="buy")
    s.add("Terminal strip", box(-88, 88, 2, 44, -14, 14), [ats["temperature"] * Location((0, 0, z)) for z in (80, 125, 170)], mat="EPOXY", kind="buy", finish="grey")
    # ---- rigid conduit from the boxes to a pull box at each end of the casing
    xb = 595.0
    for sg in (1, -1):
        x0 = sg * (126 + w / 2 - 6)
        s.add("Conduit", tube(33.4, 26.6, xb + 6 - abs(x0)).moved(frame((x0, y_c, z_c), (sg, 0, 0))), mat="GALV", kind="buy", note="1 inch rigid steel conduit.")
    nut = cut(_hex(46, 8), rod(33.6, 10).moved(Location((0, 0, -1))))
    s.add("Conduit lock nut", nut, [frame((sg * x, y_c, z_c), (sg * k, 0, 0)) for sg in (1, -1) for x, k in ((126 + w / 2, 1), (126 + w / 2 - 2, -1), (xb, -1))], mat="GALV", kind="buy")
    pull = cut(box(0, 112, -35, 35, -35, 35), box(3, 109, -32, 32, -32, 36), rod(34, 10).moved(frame((-2, 0, 0), (1, 0, 0))), rod(18, 20).moved(Location((25, 0, -40))))
    s.add("Conduit pull box", pull, [Location((xb, y_c, z_c)), Location((-xb, y_c, z_c)) * turn], mat="A356", kind="buy")
    slots = [(65 + 12 * (k % 2), 18 - 12 * (k // 2)) for k in range(8)]
    lid = box(0, 112, -35, 35, 36.05, 40)
    lids = {1: holes(lid, [Location((x, y, 40)) for x, y in slots] , 8.6, 10), -1: holes(lid, [Location((x, -y, 40)) for x, y in slots[:6]], 8.6, 10)}
    for sg, nm in ((1, "engine end"), (-1, "generator end")):
        s.add(f"Conduit pull box lid, {nm}", holes(lids[sg], [Location((19, 0, 40))], 12.6, 10), Location((sg * xb, y_c, z_c)) * (turn if sg < 0 else Location()), mat="A356", kind="buy")
    s.add("Conduit support", box(-10, 10, y_c - 14, YA[1], z_c + 16.75, z_c + 22.75), [Location((x, 0, 0)) for x in (-450, 450)], mat="A36", note="Welded to the casing wall; the conduit is strapped under it.")
    for sg in (1, -1):
        s.add("Pull box bracket", box(0, 6, y_c + 35.05, YA[1], z_c - 25, z_c + 25), Location((sg * (xb + 50) - 3, 0, 0)), mat="A36", note="Welded to the casing wall.")
    wiring(s, heads, seats_r, seats_ax, r_top, xb, y_c, z_c, slots)
    for it in s.items.values():
        if it.pn in ("PRB-nut", "PRB-head") or it.name in ("Temperature element head", "Thrust bearing temperature element") or it.name.startswith(("Shaft vibration probe", "Phase reference probe")):
            it.cover = it.dirty = True


def roof(y):
    """Height of the cover's outline at y."""
    return float(np.interp(y, [HOOD_OUT[1][0], HOOD_OUT[2][0], HOOD_OUT[3][0], HOOD_OUT[4][0]], [HOOD_OUT[1][1], HOOD_OUT[2][1], HOOD_OUT[3][1], HOOD_OUT[4][1]]))


def wiring(s, heads, seats_r, seats_ax, r_top, xb, y_c, z_c, slots):
    """Armoured leads from the pull box up beside the split flange, along the cover's end wall in tidy lanes, then down to each sensor.

    Leads are taken in order of distance and the furthest one runs in the highest lane, so none of them cross."""
    pt = lambda f, up=0.0: np.array(tuple((f * Location((0, 0, up))).position))
    top = 58.0 + 7                                                                  # cable exit above a probe seat
    ends = {1: [(pt(f), pt(f, 28)) for f in heads["engine side"]], -1: [(pt(f), pt(f, 28)) for f in heads["barring gear side"] + heads["generator side"]]}
    ends[1] += [(pt(f, top), pt(f, top + 28)) for f in seats_r + seats_ax]
    ends[1] += [(pt(AT_W * out_from(THRUST_RTD_X, a, r_top + 36)), pt(AT_W * out_from(THRUST_RTD_X, a, r_top + 36 + 28))) for a in (67.5, 112.5)]
    clips = []
    for sg, lst in ends.items():
        lst.sort(key=lambda q: q[0][1])
        lanes = (len(lst) + 1) // 2
        for k, (a, b) in enumerate(lst):
            sx, sy = slots[k]
            x, y = sg * (xb + sx), y_c + sy
            lane = lanes - 1 - k // 2                                               # lanes below the outermost one
            drop = 30 + 12 * lane
            line = lambda q: roof(q) - drop * 1.085
            y_in = -262.0
            axial_ = abs(b[0]) > 720                                                # the axial probes point away from the casing
            y_d = b[1] + (0 if not axial_ else -34 if b[1] < YW else 34)
            way = [(x, y, z_c + 37), (x, y, 2085 - 12 * lane), (x, y_in, line(y_in))]
            if y_d > HOOD_OUT[2][0] + 6:
                way.append((x, HOOD_OUT[2][0], line(HOOD_OUT[2][0])))
            if y_d > HOOD_OUT[3][0]:
                y_d = b[1]
            way.append((x, y_d, line(y_d)))
            if axial_:
                way += [(x, y_d, 2300), (float(b[0]), y_d, 2150), (float(b[0]), float(b[1]), float(b[2]))]
            else:
                way.append((x if abs(x - b[0]) < 1 else float(b[0]), float(b[1]), float(b[2])))
            way.append(tuple(map(float, a)))
            clean = [way[0]] + [q for p_, q in zip(way, way[1:]) if math.dist(p_, q) > 6]
            s.add("Armoured lead", lead(clean, 8.0, 16), mat="HOSE", kind="buy", explode=(sg * 260, 0, 1900), finish="black", cover=True, ang=0.9)
        for y in (-150.0, 120.0, 390.0):
            if any(q[0][1] > y + 40 for q in lst):
                clips.append((sg, y, lanes))
    for sg, y, lanes in clips:
        n = 12 * (lanes - 1) + 34
        c = float(roof(y)) - (30 + 6 * (lanes - 1)) * 1.085
        plate = box(sg * XW if sg > 0 else -XW - 34, XW + 34 if sg > 0 else -XW, -10, 10, -n / 2, n / 2)
        ang = math.degrees(math.atan2(SLOPE[1], SLOPE[0])) if y < HOOD_OUT[2][0] else 0.0
        tool = [rod(9.4, 24).moved(frame((sg * (xb + q), -12, 12 * (j - (lanes - 1) / 2)), (0, 1, 0))) for q in (65, 77) for j in range(lanes)]
        s.add("Lead clamp", cut(plate, *tool), Location((0, y, c), (ang, 0, 0)), mat="6061", kind="buy", explode=(0, 0, 2100), cover=True, note="Held by studs welded to the cover.")
    # temperature leads come out through the wall and into the same pull box
    for sg in (1, -1):
        a = (sg * 614.0, YA[1] - 24, 1800.0)
        s.add("Armoured lead, pinion bearing temperature", lead([a, (a[0], y_c, 1800.0), (a[0], y_c, z_c + 37)], 12, 24), mat="HOSE", kind="buy", finish="black", ang=0.9)
        b = (sg * 550.0, YA[1] - 24, 1560.0)
        s.add("Armoured lead, wheel bearing temperature", lead([b, (b[0], y_c, 1560.0), (sg * (xb + 25), y_c, 1560.0), (sg * (xb + 25), y_c, z_c - 33)], 12, 24), mat="HOSE", kind="buy", finish="black", ang=0.9)


# ================================================================ hold-down and small fittings
@memo
def lettering(lines, h):
    """Raised letters for a nameplate, standing on z = 1.5."""
    out = []
    for i, (txt, size) in enumerate(lines):
        f = Compound.make_text(txt, font_size=size, font="Arial").moved(Location((0, h / 2 - 24 - 25 * i, 1.5)))
        out += [Solid.extrude(q, Vector(0, 0, 0.6)) for q in f.faces()]
    return Compound(children=out)


def fittings(s: Sub):
    studs(s, FOOT_D, [Location((x, y, 1198)) for x, y in L.GB_FEET], 48, 50, grade="8.8")
    at, w, h = frame((0, YA[1], 2112), (0, -1, 0), (1, 0, 0)), 260.0, 124.0
    lines = (("MAIN REDUCTION GEAR", 15), ("25 MW   5011 / 1800 RPM", 12), ("TEETH 37 / 103   MODULE 9", 12), ("OIL VG 32   630 L/MIN   10.1 t", 12))
    pins = [(x, y) for x in (-w / 2 + 8, w / 2 - 8) for y in (-h / 2 + 8, h / 2 - 8)]
    s.add("Nameplate", box(-w / 2, w / 2, -h / 2, h / 2, 0, 1.5), at, mat="304L", cover=True, explode=UP_HOOD)
    s.add("Nameplate lettering", lettering(lines, h), at, mat="304L", finish="black", cover=True, explode=UP_HOOD, ang=1.0, tol=0.3)
    s.add("Nameplate rivet", rev([(0, 0), (0, 3.6), (0.9, 3.2), (1.9, 1.6), (1.9, 0)], axis="z"),
          [at * Location((x, y, 1.5)) for x, y in pins], mat="304L", cover=True, explode=UP_HOOD)
    boss = cut(rod(34, 22), rod(12, 18).moved(Location((0, 0, 6))))
    s.add("Earthing boss", boss, [frame((sg * XW, 1060, 1262), (sg, 0, 0)) for sg in (1, -1)], mat="304L", note="Tapped M12 for the earth cable.")


# ================================================================ engineering checks
E_MOD, NU, G_MOD, ALPHA = 206000.0, 0.30, 79300.0, 11.5e-6                   # MPa, MPa, 1/K
PROOF = {"8.8": 640.0, "10.9": 940.0, "12.9": 1100.0}                       # yield, MPa
AS_ = {8: 36.6, 10: 58, 12: 84.3, 16: 157, 20: 245, 24: 353, 30: 561, 36: 817, 42: 1121}       # tensile stress area, mm2


def preload(d, grade, share=0.70):
    """Bolt preload in N at a share of yield."""
    return share * PROOF[grade] * AS_[d]


def turning(items, y0, keep):
    """Mass (kg), polar inertia about the shaft axis at Y = y0 (kg m2) and centre of gravity along X of the parts whose number keep(item) accepts."""
    m = j = mx = 0.0
    for it in items:
        idx = keep(it)
        for k in idx:
            q = it.mats[k]
            rho = it.mass / (it.shape.volume * 1e-9)
            from OCP.gp import gp_Trsf
            tr = gp_Trsf()
            tr.SetValues(*[float(v) for v in q[:3].ravel()])
            sh = Location((0, -y0, -ZC)) * Location(tr)
            moved = it.shape.moved(sh)
            m += it.mass
            j += polar_inertia(moved, rho)
            mx += it.mass * moved.center().X
    return m, j, mx / m


def reach(it, y0):
    """For each placement of a part, the corners of its display mesh as (X, distance from the shaft axis at Y = y0)."""
    v = np.asarray(live.mesh(it.shape, 1.0, 0.6)[0], float).reshape(-1, 3)
    for m in it.mats:
        w = v @ m[:3, :3].T + m[:3, 3]
        yield w[:, 0], np.hypot(w[:, 1] - y0, w[:, 2] - ZC)


def write_spin(key, turns):
    """turns: {shaft: {part number: [placements]}} over all parts. Saved for the viewer, which runs the machine; "all" when every placement turns."""
    out = {shaft: {pn: "all" if len(k) == n else k for pn, (k, n) in rows.items() if k} for shaft, rows in turns.items()}
    (BUILD / key / "spin.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    print(f"[{key}] turning: " + ", ".join(f"{sum(len(k) for k, n in rows.values())} pieces of {sum(bool(k) for k, n in rows.values())} designs with {shaft}" for shaft, rows in turns.items()))


PINION_SET = ("Pinion with", "Pinion bore plug", "Clutch inner ring", "Clutch end plate", "Clutch sprag", "Clutch cage")
WHEEL_SET = ("Wheel rim", "Wheel shaft", "Oil pump drive quill", "Oil pump drive gear")


def spinning(s: Sub):
    """The rotors by name, and any other part that lies wholly inside the outline of a rotor, such as the screws of the clutch end plate."""
    turns = {}
    for shaft, y0, names in (("lp", YP, PINION_SET), ("gen", YW, WHEEL_SET)):
        grid = np.arange(-1000.0, 1100.0, 1.0)
        out = np.zeros(len(grid))                                            # largest radius of the rotor in each millimetre of X
        for it in s.items.values():
            if it.name.startswith(names):
                v, _, tri = live.mesh(it.shape, 1.0, 0.3)
                v, tri = np.asarray(v, float).reshape(-1, 3), np.asarray(tri).reshape(-1, 3)
                for m in it.mats:
                    w = v @ m[:3, :3].T + m[:3, 3]
                    x, r = w[tri][:, :, 0], np.hypot(w[tri][:, :, 1] - y0, w[tri][:, :, 2] - ZC).max(1)
                    a, b = np.floor(x.min(1) + 1000).astype(int), np.ceil(x.max(1) + 1000).astype(int)
                    for i, j, q in zip(a, b, r):
                        out[i:j + 1] = np.maximum(out[i:j + 1], q)
        rows = {}
        for it in s.items.values():
            inside = lambda x, r: (r <= out[np.clip(np.round(x + 1000).astype(int), 0, len(out) - 1)] + 0.5).all()
            k = list(range(len(it.mats))) if it.name.startswith(names) else [i for i, (x, r) in enumerate(reach(it, y0)) if inside(x, r)]
            rows[it.pn] = (k, len(it.mats))
        turns[shaft] = rows
    write_spin(s.key, turns)


def shaft_safety(d, bore, m_nm, t_nm, kb, kt, su, sy, t_alt=0.10):
    """Fatigue safety of a turning shaft section (Goodman, bending fully reversed, torque steady plus a small alternating share) and yield safety."""
    z = math.pi * (d**4 - bore**4) / (32 * d) / 1e9                          # m3
    sb, tm = m_nm / z / 1e6, t_nm / (2 * z) / 1e6
    se = 0.5 * min(su, 1400) * 4.51 * su**-0.265 * 1.51 * d**-0.157 * 0.814 if d > 51 else 0.5 * su      # ground or fine turned, size, 99 % reliability
    se = min(se, 0.5 * su * 0.9 * 1.51 * d**-0.157 * 0.814)
    a = math.hypot(kb * sb, math.sqrt(3) * kt * tm * t_alt)
    mean = math.sqrt(3) * tm
    return 1 / (a / se + mean / su), sy / math.sqrt((sb) ** 2 + 3 * (tm * (1 + t_alt)) ** 2)


def step_factor(big, d, r):
    """Stress raisers of a shoulder fillet in bending and in twist (Peterson's charts as fitted by Norton), taken in full without credit for notch sensitivity."""
    bend = ((1.01, 0.91938, -0.17032), (1.02, 0.96048, -0.17711), (1.03, 0.98061, -0.18381), (1.05, 0.98137, -0.19653), (1.07, 0.97527, -0.20958), (1.10, 0.95120, -0.23757),
            (1.20, 0.97098, -0.21796), (1.50, 0.93836, -0.25759), (2.00, 0.90879, -0.28598), (3.00, 0.89334, -0.30860))
    twist = ((1.09, 0.90337, -0.12692), (1.20, 0.83425, -0.21649), (1.33, 0.84897, -0.23161), (2.00, 0.86331, -0.23865))
    return tuple(float(np.interp(big / d, [q[0] for q in tab], [q[1] * (r / d) ** q[2] for q in tab])) for tab in (bend, twist))


def orifice(lpm, dp_bar, cd=0.62, rho=865.0):
    """Hole diameter in mm that passes lpm at a pressure drop."""
    return math.sqrt(4 * lpm / 60000 / (cd * math.sqrt(2 * dp_bar * 1e5 / rho)) / math.pi) * 1000


def measured_backlash():
    """Least gap between the pinion and wheel solids over a short length of face, both flanks, and the overlap volume. Cached: it takes a few seconds."""
    key = hashlib.sha1(repr((TEETH, PINION_DIMS, SEAT)).encode()).hexdigest()[:12]
    f = CACHE / f"gb-backlash-{key}.json"
    if f.exists():
        return json.loads(f.read_text())
    a = pinion_solid(TEETH, 102.5, 60.0, L.HS_FLANGE, L.HS_FLANGE_X, HS_FLANGE_T, PINION_DIMS).moved(AT_P)
    b = rim_solid(TEETH, SEAT)
    out = {}
    for x0 in (60.0, 270.0, -290.0):
        win = box(x0, x0 + 5, 120, 240, ZC - 140, ZC + 140)
        one = lambda s_: _single(s_.intersect(win))
        pa = one(a)
        gaps = []
        for turn in (0.0, 0.4, -0.4):                                       # fraction of the half backlash; a centred wheel gives equal gaps each way
            r = math.degrees(turn * THIN / math.cos(G.beta) / (G.d2 / 2))
            gaps.append(pa.distance_to(one(b.moved(AT_W * spin(r)))))
        out[str(x0)] = gaps
    f.write_text(json.dumps(out))
    return out


def rotor_model(sections, disks, x1, x2, which, soft=1.0):
    """Unbalance response of a rotor on the solved oil film stiffness. sections: (length, outside, bore) in mm; disks: (x, kg, kg m2) in mm from the left end.
    soft: share of the film stiffness left when the bearing's own give is counted."""
    from ..calc import rotor
    brg = BASIS["lateral"][which]["bearing"]
    rpm = BASIS["lateral"][which]["rpm"]
    b = rotor.Beam([(a / 1000, d / 1000, i / 1000, 1, 0) for a, d, i in sections], 0.05)
    for x, m, j in disks:
        b.disk(x / 1000, m, j)
    sup = [(x / 1000, np.array(brg["K"]) * 1e6 * soft, np.array(brg["C"]) * 1e3 * soft**2) for x in (x1, x2)]
    mid = (x1 + x2) / 2000
    end = b.x[-1]
    grade = 2.5e-3 / (rpm * np.pi / 30) * b.mass
    rpms = np.arange(rpm * 0.15, rpm * 1.45, rpm / 150)
    crit = []
    for ub in ([(mid, grade)], [(mid, grade / 2), (end - 0.02, grade / 2)]):
        amp = b.response(sup, ub, [x1 / 1000, mid, x2 / 1000, end - 0.02], rpms)
        for k in range(4):
            crit += rotor.peaks(rpms, amp[:, k])
        run = amp[int(np.argmin(abs(rpms - rpm)))]
    return b.mass, crit, max(run[:3]), b.damped_modes(sup, rpm, 3), rpm


def checks(s: Sub):
    from ..calc import bearings
    from ..checks import Checks
    c = Checks("gearbox")
    b, g, ld = BASIS, BASIS["gear"], BASIS["gear"]["loads"]
    rated = ld["t2"]                                                        # N m at the generator at 25 MW, its nameplate and the control limit. basis.json strikes the fault at 22.8 MW, which is 9 % easier
    cp = BUILD / "couplings" / "rotors.json"
    half = json.loads(cp.read_text()) if cp.exists() else dict(hs=dict(mass=220.0, j=3.5), ls=dict(mass=523.0, j=40.6))
    f3 = {**b["faults"]["three-phase"], **half.get("peak", {})}             # the larger of basis.json and the model rebuilt with the drawn couplings
    t1, t2 = ld["t1"], ld["t2"]                                             # N m at 25 MW
    ls_pk, mesh_pk, hs_pk = f3["ls"] * rated, f3["mesh"] * rated, f3["hs"] * rated / g["u"]
    items = {it.pn: it for it in s.items.values()}
    by = lambda text: next(it for it in s.items.values() if it.name.startswith(text))

    # ------------------------------------------------ teeth
    gaps = measured_backlash()
    jn = 2 * min(v[0] for v in gaps.values())
    c.add("Tooth backlash measured on the drawn gears, square to the flank", jn, 0.35, "mm", "min", "Least distance between the pinion and wheel solids at three places across the face, doubled")
    c.add("Tooth backlash, upper limit", jn, 0.45, "mm", "max", "Same measurement")
    c.add("Difference between the gaps on the two flanks", max(abs(v[1] - v[2]) for v in gaps.values()) * 1000, 10, "um", "max", "Wheel turned equally each way: equal gaps show the teeth sit in the middle of the spaces")
    grow = 700 * ALPHA * 25
    c.add("Backlash left with the gears 25 K hotter than the casing", jn - 2 * grow * math.sin(g["alpha_t"]) * math.cos(g["beta_b"]), 0.15, "mm", "min", "Centre distance falls behind the growth of the gears by 0.20 mm")
    c.add("Clearance from tooth tip to root", 700 - (g["da1"] + g["df2"]) / 2, 0.2 * g["mn"], "mm", "min", "Centre 700 less tip and root radii, ISO 53 profile")
    c.add("Teeth in contact in the plane of rotation", g["eps_a"], 1.2, "", "min", "Transverse contact ratio from tip and base circles, drawn tip diameters 388 and 1048")
    c.add("Overlap of each helix", g["eps_b"], 1.0, "", "min", "Face width x sin(helix) / (pi x module)")
    sn = math.pi * g["mn"] / 2 - THIN
    c.note(f"Drawn tooth thickness is {sn:.3f} mm square to the tooth on the pitch circle for both gears (nominal 14.137 less {THIN:.3f} for backlash). The lead correction and the 0.045 mm tip relief "
           "in basis.json are ground in after hardening and are too small to draw.")

    # ------------------------------------------------ shrunk rim
    a_, b_ = SEAT / 2, g["df2"] / 2
    p_of = lambda dia: E_MOD * dia / 2 * (b_**2 - a_**2) / (2 * a_ * b_**2)
    lo, hi = 0.660, 0.790
    w = b["speeds"]["gen"] * b["overspeed"]["limit"] * math.pi / 30
    rho = 7.85e-9
    grow_r = rho * w**2 * a_ / (4 * E_MOD) * ((3 + NU) * b_**2 + (1 - NU) * a_**2) - (1 - NU) * rho * w**2 * a_**3 / (4 * E_MOD)
    lost = 2 * (grow_r + a_ * ALPHA * 15)
    p_min, p_max = p_of(lo - lost), p_of(hi)
    slip = 0.12 * p_min * math.pi * SEAT**2 / 2 * 587 / 1000
    c.add("Shrunk rim: torque it can hold against the peak in a short circuit", slip / mesh_pk, 2.0, "x", "min",
          f"Lame, 640 H7/u6, least interference 0.66 mm less {lost:.2f} for trip speed and a rim 15 K hotter, friction 0.12, peak {mesh_pk/1000:.0f} kNm")
    ring = lambda p: math.sqrt((p * (b_**2 + a_**2) / (b_**2 - a_**2) + rho * w**2 / 4 * ((3 + NU) * b_**2 + (1 - NU) * a_**2)) ** 2 + p**2 + p * p * (b_**2 + a_**2) / (b_**2 - a_**2))
    c.add("Shrunk rim: stress at the bore", ring(p_max), CORE[1] / 2, "MPa", "max", f"Greatest interference 0.79 mm plus trip speed, von Mises, against half the core yield of {CORE[1]:.0f} MPa")
    pull = p_max * 2 * a_**2 / (b_**2 - a_**2) + rho * w**2 / 4 * ((3 + NU) * a_**2 + (1 - NU) * b_**2)
    c.add("Wheel tooth bending safety with the pull from the shrink fit", g["bend"][1]["s_f"] * (1 - pull / CORE[0]), 1.7, "", "min", f"ISO 6336-3 result reduced for {pull:.0f} MPa steady hoop tension at the root circle")
    c.add("Heating the rim for assembly", 20 + (hi + 0.25) / (ALPHA * SEAT), 170, "C", "max", "0.25 mm of room over the greatest interference; hardened steel tempered at 180 C must stay below that")

    # ------------------------------------------------ shafts
    span = BX - 295.0
    rp = math.hypot(ld["ft"], ld["fr"]) / 2
    w_wh = (by("Wheel rim").mass + by("Wheel shaft").mass) * 9.81 / 2
    rw = math.hypot(ld["ft"] / 2 + w_wh, ld["fr"] / 2)
    for nm, d, bore, big, r, m_, tq, (su, sy) in (
            ("Pinion shaft beside the teeth", 260, 60, g["df1"], 8, rp * span / 1000, t1, CORE),
            ("Pinion journal shoulder", 220, 60, 260, 5, rp * (BX - 346) / 1000, t1, CORE),
            ("Pinion neck at the coupling flange", 205, 60, L.HS_FLANGE["od"], 6, 0.0, t1, CORE),
            ("Wheel shaft beside the rim", 400, 0, SEAT, 20, rw * span / 1000, t2, FORGED),
            ("Wheel journal shoulder", 280, 0, 400, 8, rw * (BX - 350) / 1000, t2, FORGED)):
        kb, kt = step_factor(big, d, r)
        c.add(f"{nm}: fatigue safety", shaft_safety(d, bore, m_, tq, kb, kt, su, sy)[0], 2.0, "", "min",
              f"{d} dia, {r} mm fillet, stress raisers {kb:.2f} in bending and {kt:.2f} in twist (Peterson), {m_:.0f} Nm bending, {tq/1000:.0f} kNm at 25 MW, tensile strength {su:.0f} MPa; Goodman, endless life, 10 % alternating torque")
    tau = 16 * ls_pk * 1000 / (math.pi * 280**3)
    c.add("Wheel journal in a generator short circuit: yield safety", FORGED[1] / (math.sqrt(3) * tau), 2.0, "", "min", f"{ls_pk/1000:.0f} kNm peak torque, fault at 25 MW; yield {FORGED[1]:.0f} MPa for this size of forging")
    tau1 = 16 * hs_pk * 1000 * 205 / (math.pi * (205**4 - 60**4))
    c.add("Pinion neck in a generator short circuit: yield safety", CORE[1] / (math.sqrt(3) * tau1), 2.0, "", "min", f"{hs_pk/1000:.0f} kNm peak torque, fault at 25 MW; core yield {CORE[1]:.0f} MPa")

    # ------------------------------------------------ pad pivots: their give softens the pinion bearing
    f_piv = rp / (2 * math.cos(math.radians(36)))
    r_eff = R_BALL * R_CUP / (R_CUP - R_BALL)
    es = E_MOD / (2 * (1 - NU**2))
    a_c = (3 * f_piv * r_eff / (4 * es)) ** (1 / 3)
    k_piv = 1.5 * f_piv / (a_c**2 / r_eff) / 1000                           # MN/m
    k_pad = b["lateral"]["pinion"]["bearing"]["K"][1][1] / (2 * math.cos(math.radians(36)) ** 2)
    soft = 1 / (1 + k_pad / k_piv)

    # ------------------------------------------------ rotor vibration with the drawn shafts and couplings
    pin = [(75, 130, 60), (94, 180, 60), (260, 220, 60), (51, 260, 60), (590, 366, 60), (51, 260, 60), (260, 220, 60), (184 - HS_FLANGE_T, 205, 60), (HS_FLANGE_T, 330, 60)]
    m, crit, run, modes, rpm = rotor_model(pin, [(40, 9.0, 0.05), (1555, half["hs"]["mass"] / 2, half["hs"]["j"] / 2)], 775 - BX, 775 + BX, "pinion", soft)
    sep = min([abs(x / rpm - 1) * 100 for x, _ in crit] or [45.0])
    c.add("Pinion critical speed separation", sep, 20, "%", "min", "Beam model of the drawn shaft with half the coupling, oil film from basis.json softened by the pad pivots; none found up to 1.45 x running speed" if not crit else "Same model")
    c.add("Pinion vibration at running speed", run, 25.4 * math.sqrt(12000 / rpm) / 2 * 0.5, "um", "max", "Balanced to G2.5, half the API 613 shaft limit")
    wh = [(WHEEL_FLANGE_T, 590, 0), (210 - WHEEL_FLANGE_T, 330, 0), (265, 280, 0), (55, 400, 0), (590, 1005, 0), (55, 400, 0), (261, 280, 0), (24, 240, 0), (40, 400, 0), (67, 200, 0)]
    m, crit, run, modes, rpm = rotor_model(wh, [(5, half["ls"]["mass"] / 2, half["ls"]["j"] / 2)], 825 - BX, 825 + BX, "wheel")
    sep = min([abs(x / rpm - 1) * 100 for x, _ in crit] or [45.0])
    c.add("Wheel critical speed separation", sep, 20, "%", "min", "Same method with half the low speed coupling" + ("; none found up to 1.45 x running speed" if not crit else ""))
    c.add("Wheel vibration at running speed", run, 25.4 * math.sqrt(12000 / rpm) / 2 * 0.5, "um", "max", "Balanced to G2.5, half the API 613 shaft limit")

    # ------------------------------------------------ bearings, caps, casing
    lining = pad_parts(R_J, CB_P, CP_P, R_BACK, LEAD, TRAIL, R_TOUCH, R_CUP).solids()[0]
    c.add("Pinion bearing clearance on diameter, measured on the drawn parts", 2 * lining.distance_to(disc(-100, 100, R_J)), 0.415, "mm", "min", "Least gap between one pad and the journal, doubled; the oil film was solved for 0.42")
    lining = sleeve_parts(R_W, CB_W, CP_W, A_WHL, R_HSG, CAR).solids()[3]
    c.add("Wheel bearing clearance on diameter, measured on the drawn parts", 2 * lining.distance_to(disc(-100, 100, R_W)), 0.395, "mm", "min", "Least gap between the loaded half and the journal, doubled; the oil film was solved for 0.40")
    ft_pk = 2 * mesh_pk * 1000 / g["d2"]
    up = ft_pk / 2
    c.add("Pinion cap studs: clamp force against the lift in a short circuit", 4 * preload(36, "10.9") / up, 4.0, "x", "min", f"4 x M36 10.9 at 70 % of yield; {up/1000:.0f} kN lift on each bearing (129 kN in normal running)")
    wsec = (HSG[1] - HSG[0]) * (245 - R_HSG) ** 2 / 6
    c.add("Pinion cap bending stress", up * (CAP_STUD_Y / 2 - R_HSG / 4) / wsec, BLOCK / 2, "MPa", "max", f"Cap taken as a simple beam between studs, load spread over the bore; half the {BLOCK:.0f} MPa yield of so thick a block")
    c.add("Pad pivot contact stress", 1.5 * f_piv / (math.pi * a_c**2), 2000, "MPa", "max", f"Hertz, ball 60 in socket 60.5, {f_piv/1000:.0f} kN on each loaded pad, hardened tool steel")
    c.add("Pad pivot stiffness against the oil film of one pad", k_piv / k_pad, 2.0, "x", "min",
          f"Hertz: pivot {k_piv:.0f} MN/m, film {k_pad:.0f}. The film solution assumes rigid pivots, so the critical speed check above uses the two in series")
    area = 2 * ((2 * XF) * 60 + 1682 * 45)
    clamp = 18 * preload(30, "8.8") + 16 * preload(20, "8.8")
    c.add("Split line clamping pressure", clamp / area, 3.0, "MPa", "min", "18 x M30 and 16 x M20 class 8.8 at 70 % of yield; the joint only has to stay oil tight, because the bearing caps are separate")
    lever = L.GB_FEET[1][1] - L.GB_FEET[0][1]
    weight, cg = s.total_mass() * 9.81, s.cg()
    for nm, tq, lim in (("at 25 MW", t1 + t2, 4.0), ("in a generator short circuit", ls_pk + hs_pk, 4.0)):
        lift = tq * 1000 / lever - weight * (L.GB_FEET[1][1] - cg[1]) / lever
        c.add(f"Hold-down studs {nm}: clamp force against the lift on the pinion side", 3 * preload(FOOT_D, "8.8", 0.6) / max(lift, 1.0), lim, "x", "min",
              f"Casing reacts {tq/1000:.0f} kNm (both shaft torques add) over {lever:.0f} mm; weight counted; 3 x M42 class 8.8 at 60 % of yield")
    c.add("Pressure under a foot", (preload(FOOT_D, "8.8", 0.6) + (ls_pk + hs_pk) * 1000 / lever / 3 + weight / 6) / (180 * 150 - math.pi * 24**2), 100, "MPa", "max", "Stud load plus fault reaction on the 180 x 150 machined pad")

    strip = lambda f, d, le: f / (0.5 * math.pi * d * le)
    c.add("Hold-down studs: shear in the threads of the baseplate pad", strip(preload(FOOT_D, "8.8", 0.6), FOOT_D, 50), 345 * 0.577 / 1.25, "MPa", "max", "50 mm of thread in S355 plate, half the cylinder effective")
    c.add("Cap studs: shear in the threads of the casing", strip(preload(36, "10.9"), 36, CAP_EMBED), BLOCK * 0.577 / 1.25, "MPa", "max", f"{CAP_EMBED:.0f} mm of thread in the 150 mm bearing block, half the cylinder effective")

    # ------------------------------------------------ thrust bearing
    fa = 50000.0
    a_pad = math.pi * (182**2 - 128**2) * 36 / 360
    u_ = 2 * math.pi * 30 * 0.155
    bl, ll = 0.054, 0.155 * math.radians(36)
    mu = float(bearings.viscosity(60))
    h0 = math.sqrt(0.1602 * 0.22 * mu * u_ * bl * ll**2 / (fa / 8))
    c.add("Thrust pad pressure", fa / 8 / a_pad, 2.0, "MPa", "max", "50 kN design load: engine growth through the high speed coupling, generator magnetic pull and the low speed coupling; eight 36 degree pads", "assumed")
    c.add("Thrust bearing oil film", h0 * 1e6, 25, "um", "min", "Plane slider with side leakage, ISO VG 32 at 60 C, 29 m/s", "calculated")
    p_thr = mu * u_ * 8 * bl * ll * (1 / (1.5 * h0) + 1 / 450e-6) * u_ / 1000 + 1.0
    c.add("Thrust bearing oil flow", FLOW["thrust"], p_thr * 1000 / (865 * 1950 * 15) * 60000, "L/min", "min", f"{p_thr:.0f} kW carried off at 15 K rise")

    # ------------------------------------------------ oil
    heat = sum(g["losses"].values())
    need = heat * 1000 / (865 * 1950 * 15) * 60000
    mesh = FLOW["mesh_in"] + FLOW["mesh_out"]
    total = 2 * FLOW["pinion"] + 2 * FLOW["wheel"] + FLOW["thrust"] + mesh
    c.add("Oil on the teeth", mesh, need, "L/min", "min", f"{heat:.0f} kW of tooth, windage and jet losses at 15 K rise; 120 into the mesh, 240 out of it")
    jets = 24
    for nm, q, d in (("upper", FLOW["mesh_in"], JET_D[0]), ("lower", FLOW["mesh_out"], JET_D[1])):
        got = 12 * 0.80 * math.pi / 4 * (d / 1000) ** 2 * math.sqrt(2 * 1.5e5 / 865) * 60000
        c.add(f"Flow through the {nm} spray nozzles", got, q, "L/min", "min", f"12 jets of {d} mm at 1.5 bar, coefficient 0.80")
    vel = lambda lpm, n: lpm / 60000 / (math.pi / 4 * ((OD[n] - 2 * WALL["40"][n]) / 1000) ** 2)
    c.add("Oil speed in the supply pipe GB-N1", vel(total, 4), 2.0, "m/s", "max", f"{total:.0f} L/min in all: pinion bearings 2 x {FLOW['pinion']:.0f}, wheel bearings 2 x {FLOW['wheel']:.0f}, thrust {FLOW['thrust']:.0f}, teeth {mesh:.0f}")
    r_, s_ = (OD[8] / 2 - WALL["40"][8]) / 1000, 1 / 24
    fill = next(h for h in np.linspace(0.02, 0.98, 400) if _open_flow(r_, h, s_) >= total / 60000)
    c.add("Drain pipe GB-N2 running full by", fill * 100, 50, "%", "max", "Manning, NPS 8 falling 1 in 24, API 614 rule of not more than half full")
    gen = 2 * b["lateral"]["generator"]["bearing"]["oil_lpm"]
    pumped = pump_flow() * b["speeds"]["gen"] / 1000 * 0.93
    c.add("Shaft driven oil pump delivery", pumped, 1.2 * (total + gen), "L/min", "min",
          f"Gear pump, two gears of {PG['z']} teeth, module {PG['m']:.0f}, {PG['b']:.0f} wide: {pump_flow():.0f} cm3 a turn at 1,800 rpm, 93 % volumetric. Gearbox {total:.0f} plus generator bearings {gen:.0f} L/min need {total + gen:.0f}; 20 % spare, the same as the standby pump")
    r_tip = PG["m"] * (PG["z"] / 2 + 1 + PG["shift"])
    c.add("Oil pump tooth tip speed", 2 * math.pi * r_tip / 1000 * 30, 12, "m/s", "max", "Limit for suction without cavitation")
    t_pump = 7e5 * pump_flow() * 1e-6 / (2 * math.pi) / 0.90                 # N m with the relief valve open at 7 bar
    kw = lambda bar: pump_flow() * 1e-6 * 30 * bar * 1e5 / 0.90 / 1000
    c.add("Oil pump drive quill: shear in its neck with the relief valve open", 16 * t_pump * 1000 / (math.pi * 26**3), 650 * 0.577 / 2, "MPa", "max", f"{t_pump:.0f} Nm at 7 bar, 26 mm neck, 42CrMo4, half of shear yield. The pump takes {kw(5):.1f} kW from the wheel shaft at 5 bar and {kw(7):.1f} at 7")
    c.add("Oil pump bushings: load on the bearing area with the relief valve open", 0.7 * 2 * r_tip * PG["b"] * 0.85 / (2 * 30 * 42), 5.5, "MPa", "max", "7 bar on the side of one gear, carried by two bushings 42 x 30; usual limit for cast bronze C93200")
    # ------------------------------------------------ barring gear
    w_gen = b["lateral"]["generator"]["mass"] * 9.81
    brk = 0.15 * (w_gen * 0.170 + 2 * w_wh * 0.140) / g["u"] + 0.15 * by("Pinion with").mass * 9.81 * 0.110
    lead_, mu_w, ca = 0.2, 0.03, math.cos(math.radians(20))                  # tangent of the two-start worm's lead angle, friction while running
    start = (ca - mu_w * lead_) / (ca + mu_w / lead_) * 0.98 - 0.30          # worm and helical pair running; from rest, before oil is drawn in, a worm loses about 30 points more
    t_bar = 2.3 * 7500 / (1750 * math.pi / 30) * BAR_RATIO * start
    c.add("Barring motor starting torque against breakaway friction", t_bar / brk, 1.25, "x", "min",
          f"7.5 kW with 2.3 x starting torque, {BAR_RATIO:.1f} to 1, {start*100:.0f} % efficient from rest (30 points below running); {t_bar/1000:.1f} kNm against {brk/1000:.1f} at the pinion with babbitt friction 0.15 and no jacking oil. Still turns the shafts at 90 % voltage", "assumed")
    c.add("Barring worm wheel: shear at the root of the teeth while starting", 2 * t_bar / 0.252 / (52 * 6.3), 180 * 0.577 / 1.25, "MPa", "max", "One tooth's worth of root 52 x 6.3 mm, as DIN 3996 counts it; bronze CuSn12Ni2 yielding at 180 MPa", "assumed")
    nrm = t_bar / (0.0825 * 28) / math.tan(math.radians(4.0))
    c.add("Clutch sprag contact stress while the barring motor starts", 0.418 * math.sqrt(nrm / 50 * E_MOD * (1 / 12 + 1 / 82.5)), 3500, "MPa", "max", "Hertz line contact, 28 sprags at a 4 degree wedge angle, hardened races", "assumed")

    # ------------------------------------------------ numbers for the vibration model
    rows = list(s.items.values())
    al = lambda it: range(len(it.mats))
    pr = turning(rows, YP, lambda it: al(it) if it.name.startswith(PINION_SET) else ())
    wr = turning(rows, YW, lambda it: al(it) if it.name.startswith(WHEEL_SET) else ())
    data = dict(pinion=dict(mass=pr[0], j=pr[1], cg_x=pr[2]), wheel=dict(mass=wr[0], j=wr[1], cg_x=wr[2]))
    (BUILD / "gearbox" / "rotors.json").write_text(json.dumps(data, indent=1))
    print("  rotating parts:", {k: {a: round(v, 2) for a, v in q.items()} for k, q in data.items()})
    c.note(f"Rotating masses as drawn: pinion {pr[0]:.0f} kg, polar inertia {pr[1]:.2f} kg m2; wheel {wr[0]:.0f} kg, {wr[1]:.0f} kg m2 (couplings not included).")
    c.note("The rim is a separate ring shrunk on the shaft: a solid carburised blank of 1,048 dia x 590 would be 4 t, would not harden through at the roots and would distort more. The fit holds many times the fault torque.")
    c.note("Axial float: the pinion can move 6 mm each way in its bearings. Only the wheel has a thrust bearing.")
    c.note("Supplier to confirm: thrust load (50 kN assumed), oil film data of the finished bearings, probe positions, the sprag clutch for 5,011 rpm overrunning, and that the barring gear starts against "
           f"{brk/1000:.1f} kNm at the pinion (babbitt friction 0.15 from rest).")
    c.note(f"Strengths are those of the real section: wheel shaft {FORGED[0]:.0f} MPa tensile and {FORGED[1]:.0f} yield at 500 to 750 mm, gear cores {CORE[0]:.0f} and {CORE[1]:.0f}, bearing blocks {BLOCK:.0f} yield. Small test bars give a third more.")
    c.save()
    return c


def _open_flow(r, h, slope, n=0.012):
    """Flow in a part-full pipe, m3/s. h is the share of the bore that is filled."""
    th = 2 * math.acos(1 - 2 * h)
    a, p = r**2 / 2 * (th - math.sin(th)), r * th
    return a * (a / p) ** (2 / 3) * math.sqrt(slope) / n


GROUPS = [rotors, pinion_bearings, wheel_bearings, thrust_bearing, lower_half, oil_system, bearing_caps, shaft_ends, shrouds, oil_pump, barring_gear, instruments, fittings, thrust_cap, hood]


def build():
    s = Lite("gearbox", "GB")
    for g in GROUPS:
        g(s)
    s.close()
    spinning(s)
    checks(s)
    return s


if __name__ == "__main__":
    build()

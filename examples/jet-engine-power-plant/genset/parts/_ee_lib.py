"""Helpers for engine_ext: positions on the engine, the tube router, clamps and brackets, tube fittings, gears and bearings.

Angles follow the engine files: zero is up, positive toward -Y. x is engine-local (add 2450 for global X), r is the radius.
"""
from __future__ import annotations

import json

from ..kit import *
from ..kit import _hex, _single
from .. import layout as L

X0, ZC = L.X_ENG, L.Z_CL
BASIS = json.loads((ROOT / "build" / "basis.json").read_text(encoding="utf-8"))


# ================================================================ positions
def out(th):
    """Unit vector pointing away from the engine axis at angle th."""
    a = math.radians(th)
    return (0.0, -math.sin(a), math.cos(a))


def pt(x, r, th):
    """Package coordinates of a point given by engine station, radius and angle."""
    o = out(th)
    return (X0 + x, o[1] * r, ZC + o[2] * r)


def polar(p):
    """Radius and angle of a package point about the engine axis."""
    y, z = p[1], p[2] - ZC
    return math.hypot(y, z), math.degrees(math.atan2(-y, z)) % 360


def plus(a, b, k=1.0):
    return tuple(float(u) + k * float(v) for u, v in zip(a, b))


def unit(a, b):
    d = np.subtract(b, a).astype(float)
    return tuple(d / np.linalg.norm(d))


# ================================================================ tube router
LINES: list[dict] = []


def corner_room(pts, r):
    """Bend radius that really fits at every corner (kit.path3d shrinks a bend that has no room) and the angle turned there."""
    p = [np.array(q, float) for q in pts]
    out_ = []
    for i in range(1, len(p) - 1):
        u, v = p[i - 1] - p[i], p[i + 1] - p[i]
        lu, lv = np.linalg.norm(u), np.linalg.norm(v)
        a = math.acos(max(-1, min(1, float(u @ v / lu / lv))))
        if abs(math.pi - a) < 1e-4:
            continue
        rr = r[i - 1] if isinstance(r, (list, tuple)) else r
        room = min(lu * (1 if i == 1 else 0.5), lv * (1 if i == len(p) - 2 else 0.5))
        out_.append((min(rr, (room - 0.01) * math.tan(a / 2)), rr, math.pi - a, i))
    return out_


def route(s: Sub, name, pts, od, wall, *, mat="321H", r=None, note="", explode=None, at=None, kind="make", duty=None, least=1.5, cover=False, finish=None, tol=None):
    """One bent tube through the given points. Refuses a bend tighter than `least` diameters, records length, bends and bore volume."""
    pts = [tuple(float(v) for v in q) for q in pts]
    r = r if r is not None else (2.0 * od if od < 45 else 1.5 * od)
    corners = corner_room(pts, r)
    for got, want, turn, i in corners:
        if got < least * od - 0.02:
            raise ValueError(f"{name}: corner {i} at {np.round(pts[i]).tolist()} only has room for R{got:.0f}, needs {least * od:.0f}")
    shape = sweep_tube(pts, od, od - 2 * wall, r)
    straight = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    length = straight - sum(2 * g * math.tan(t / 2) - g * t for g, _, t, _ in corners)
    want = math.pi / 4 * (od**2 - (od - 2 * wall) ** 2) * length
    if abs(shape.volume / want - 1) > 0.02:
        raise ValueError(f"{name}: swept volume {shape.volume:.0f} is not what {length:.0f} mm of tube should have, {want:.0f}")
    it = s.add(name, shape, at, mat=mat, note=note, explode=explode, kind=kind, cover=cover, finish=finish, tol=tol or min(1.0, max(0.12, od / 60)))
    LINES.append(dict(name=name, od=od, wall=wall, pts=pts, r=r, length=length, bends=len(corners), rmin=min([g for g, *_ in corners], default=None), bore_l=math.pi / 4 * (od - 2 * wall) ** 2 * length * 1e-6,
                      n=len(it.mats), mat=mat, duty=duty))
    return it


def line(name):
    return next(q for q in LINES if q["name"] == name)


# ================================================================ tube fittings
#  tube od: thread on the male fitting, across flats of the nut
FIT = {6.35: (12, 14), 9.53: (16, 19), 12.7: (22, 27), 19.05: (30, 36), 25.4: (39, 46), 31.75: (48, 55), 38.1: (56, 65)}


def hexagon(af, h):
    return _hex(af, h)


@memo
def nut_shape(thread, od, af, grip, tail):
    """Union nut. Local z = 0 is the end face of the male fitting, +Z runs along the tube."""
    b = _hex(af, grip + tail).moved(Location((0, 0, -grip)))
    return cut(b, rod(thread, grip + 1).moved(Location((0, 0, -grip - 1))), rod(od, tail + 2).moved(Location((0, 0, -0.5))))


def tube_nut(s: Sub, locs, od, thread=None, af=None, explode=None, mat="316L"):
    """Union nuts that hold tube ends on male fittings. Placements: origin on the fitting's end face, +Z along the tube."""
    t, a = FIT[od]
    t, a = thread or t, af or (a if not thread else math.ceil(thread * 1.27))
    grip, tail = round(min(0.42 * t + 3, 15.0), 1), round(0.32 * t + 4, 1)
    s.std(f"TN-{t:g}-{od:g}", f"Tube nut and sleeve, {od:g} mm tube on M{t:g} thread", lambda: nut_shape(t, od, a, grip, tail), locs, mat=mat, explode=explode, kind="buy")


@memo
def male_shape(thread, od, af, body, length, bore):
    b = fuse(_hex(af, body), rod(thread, length).moved(Location((0, 0, body - 0.01))))
    return cut(b, rod(bore, body + length + 2).moved(Location((0, 0, -1))))


def male(s: Sub, locs, od, body=None, bore=None, explode=None, mat="316L"):
    """Male tube adapters screwed or welded onto a face. Placements on that face, +Z outward. Returns the end face placements."""
    locs = [locs] if isinstance(locs, Location) else list(locs)
    t, a = FIT[od]
    h, l = body or round(0.35 * t + 3, 1), round(min(0.42 * t + 3, 15.0), 1) + 2.0
    s.std(f"TA-{t:g}-{od:g}-{h:g}", f"Male tube adapter, {od:g} mm tube, M{t:g} thread", lambda: male_shape(t, od, a - 1, h, l, bore or od - 3.0), locs, mat=mat, explode=explode, kind="buy")
    return [q * Location((0, 0, h + l)) for q in locs]


@memo
def tee_shape(od, thread, reach, hx):
    """Tee block with three male ends, run along local X, branch along +Z. Its end faces are `reach` from the middle."""
    b = box(-hx, hx, -hx, hx, -hx, hx)
    x = rod(thread, 2 * reach).moved(Location((-reach, 0, 0), (0, 90, 0)))
    z = rod(thread, reach).moved(Location((0, 0, 0)))
    b = fuse(b, x, z)
    d = od - 3.0
    return cut(b, rod(d, 2 * reach + 2).moved(Location((-reach - 1, 0, 0), (0, 90, 0))), rod(d, reach + 2))


def tee(s: Sub, loc, od, explode=None):
    """Tube tee. Returns end placements: run +X, run -X, branch +Z of the given placement."""
    t, a = FIT[od]
    hx, reach = round(t / 2 + 2, 1), round(t / 2 + 2 + min(0.42 * t + 3, 15.0) + 2, 1)
    s.std(f"TT-{t:g}-{od:g}", f"Tube tee, {od:g} mm tube, three M{t:g} ends", lambda: tee_shape(od, t, reach, hx), loc, mat="316L", explode=explode, kind="buy")
    e = [loc * Location((reach, 0, 0), (0, 90, 0)), loc * Location((-reach, 0, 0), (0, -90, 0)), loc * Location((0, 0, reach))]
    return e


def at_of(loc: Location):
    """Origin and Z direction of a placement as plain tuples."""
    p, z = loc.position, (loc * Location((0, 0, 1))).position - loc.position
    return (p.X, p.Y, p.Z), (z.X, z.Y, z.Z)


# ================================================================ clamps and brackets
HANG: list = []                 # M6 screws of the tube clips, drawn in one go at the end


@memo
def clip_shape(od, w, t):
    """Loop clamp. Tube along local X at the origin; the tab hangs along -Z with its hole across Y."""
    ring_ = tube(od + 2 * t, od, w).moved(Location((-w / 2, 0, 0), (0, 90, 0)))
    tab = box(-w / 2, w / 2, -t, t, -(od / 2 + 23), -(od / 2 + t * 0.4))
    return cut(fuse(ring_, tab), rod(6.6, 20).moved(Location((0, 10, -(od / 2 + 14)), (90, 0, 0))), rod(od, w + 2).moved(Location((-w / 2 - 1, 0, 0), (0, 90, 0))))


@memo
def strip_shape(length, w, t, hole):
    """Flat bar bracket from local z = 0 (its welded foot) up to z = length, hole near the top."""
    b = box(-w / 2, w / 2, 0, t, 0, length)
    return cut(b, rod(hole, 20).moved(Location((0, 10 + t, length - 9), (90, 0, 0))))


def hang(s: Sub, p, t, base, od, *, explode=None, w=18.0, th=5.0, flipy=False, mat="321H"):
    """Clip a tube to a flat bar bracket that is welded to something real.

    p: point on the tube centre line. t: direction of the tube there. base: where the bar is welded on."""
    p, base, t = np.array(p, float), np.array(base, float), np.array(t, float) / np.linalg.norm(t)
    d = p - base
    along_ = float(d @ t)
    z = d - t * along_
    dist = float(np.linalg.norm(z))
    if abs(along_) > 0.06 * dist + 2:
        raise ValueError(f"bracket at {np.round(p).tolist()} leans {along_:.0f} mm along the tube; move its foot")
    f = frame(tuple(p), tuple(z / dist), tuple(t))
    if flipy:
        f = f * Location((0, 0, 0), (0, 0, 180))
    od_ = round(od, 2)
    s.std(f"PC-{od_:g}", f"Cushioned loop clamp for {od_:g} mm tube", lambda: clip_shape(od_, 14.0, 1.5), f, mat="321H", explode=explode, kind="buy")
    n = round(dist - (od / 2 + 5.0), 1)
    if n < 14:
        raise ValueError(f"bracket at {np.round(p).tolist()} is only {n:.0f} mm long")
    s.std(f"BK-{w:g}x{th:g}x{n:g}-{mat}", f"Tube bracket, flat bar {w:g} x {th:g} x {n:.0f}", lambda: strip_shape(n, w, th, 6.6), f * Location((0, 1.5, -dist)), mat=mat, explode=explode, kind="make", note="Welded at its foot, drilled for one M6 screw at the clamp.")
    HANG.append((f * frame((0, -1.5, -(od / 2 + 14)), (0, -1, 0)), th + 3.0, explode))


def flush_hang(s: Sub):
    """Draw the clip screws, grouped by grip and pull-apart direction."""
    by = {}
    for q, grip, ex in HANG:
        by.setdefault((grip, ex), []).append(q)
    for (grip, ex), locs in by.items():
        bolts(s, 6, locs, grip, grade="A2-70", explode=ex)
    HANG.clear()


@memo
def band_shape(x0, x1, r, t, lip, ear):
    """Half of a clamp band that sits on the rim of a flange pair. Lips stop it sliding off. Built about the X axis, centred on angle zero."""
    b = rev([(x0 - lip, r - lip), (x0 - lip, r + t), (x1 + lip, r + t), (x1 + lip, r - lip), (x1, r - lip), (x1, r), (x0, r), (x0, r - lip)], 180.0)
    b = b.moved(Location((0, 0, 0), (-90, 0, 0)))
    gap = 2.0
    ears = []
    for sg in (1, -1):
        e = box(x0 - lip, x1 + lip, sg * (r + t * 0.3) if sg > 0 else -(r + t + ear), sg * (r + t + ear) if sg > 0 else -(r + t * 0.3), gap, gap + 12)
        ears.append(e)
    b = fuse(b, *ears)
    b = cut(b, box(x0 - 30, x1 + 30, -(r + 200), r + 200, -30, gap))
    xc = (x0 + x1) / 2
    k = (x1 - x0) / 2 - 4
    for sg in (1, -1):
        for dx in ((-k, k) if x1 - x0 > 28 else (0,)):
            b = cut(b, rod(9, 60).moved(Location((xc + dx, sg * (r + t + ear / 2 + 1), -20))))
    return b


def band(s: Sub, name, x0, x1, r, turn_=0.0, t=10.0, lip=3.0, ear=22.0, mat="A286", explode=None, note=""):
    """Two half bands and their screws round the rim of an engine flange pair. turn_ is the angle of the middle of the first half."""
    h = band_shape(x0, x1, r, t, lip, ear)
    base = Location((X0, 0, ZC))
    q = [base * Location((0, 0, 0), (turn_ + a, 0, 0)) for a in (0, 180)]
    s.add(name, h, q, mat=mat, explode=explode, note=note, tol=0.5)
    xc, k = (x0 + x1) / 2, (x1 - x0) / 2 - 4
    seats = [q[0] * Location((xc + dx, sg * (r + t + ear / 2 + 1), 14.0)) for sg in (1, -1) for dx in ((-k, k) if x1 - x0 > 28 else (0,))]
    bolts(s, 8, seats, 28.0, grade="A2-70", explode=explode)
    return r + t


# ================================================================ block clamps for pipes that must slide
@memo
def block_half(od, w, gap):
    h = od / 2 + 12
    b = box(-w / 2, w / 2, -(od / 2 + 24), od / 2 + 24, 0.6, h)
    return cut(b, rod(od + gap, w + 2).moved(Location((-w / 2 - 1, 0, 0), (0, 90, 0))), *[rod(9, 200).moved(Location((0, sg * (od / 2 + 13), -100))) for sg in (1, -1)])


def block_clamp(s: Sub, p, t, up, od, seat, *, gap=1.0, explode=None, note="Lined with PTFE and 1 mm slack, so the pipe can creep as the engine warms up."):
    """Two-part block clamp on a flat seat of thickness `seat` below it. Returns the point on that seat under the pipe centre."""
    f = frame(p, up, t)
    od_ = round(od, 2)
    w = 36.0
    s.std(f"BC-{od_:g}", f"Sliding block clamp half for {od_:g} mm pipe", lambda: block_half(od_, w, gap), [f, f * Location((0, 0, 0), (180, 0, 0))], mat="6061", explode=explode, kind="buy", note=note)
    h = od / 2 + 12
    bolts(s, 8, [f * Location((0, sg * (od / 2 + 13), h)) for sg in (1, -1)], 2 * h + seat, grade="8.8", explode=explode)
    return plus(p, unit((0, 0, 0), up), -h)


# ================================================================ gears
def _inv(a):
    return math.tan(a) - a


def _profile(z, m, alpha, backlash, ha=1.0, hf=1.25, n=4):
    """Corner points of every tooth of a spur gear, tooth number zero centred on angle zero."""
    al = math.radians(alpha)
    rp, rb = z * m / 2, z * m / 2 * math.cos(al)
    ra, rf = rp + ha * m, rp - hf * m
    s = math.pi * m / 2 - backlash
    half = lambda r: s / (2 * rp) + _inv(al) - _inv(math.acos(min(1.0, rb / r)))
    r0 = max(rb, rf + 0.15 * m)
    rr = np.linspace(r0, ra, n)
    side = [(r, half(r)) for r in rr]
    root = (rf, min(half(r0) + 0.22 * m / rf, math.pi / z * 0.92))
    pts = []
    for i in range(z):
        c = 2 * math.pi * i / z
        pts += [(root[0], c - root[1])] + [(r, c - h) for r, h in side] + [(r, c + h) for r, h in side[::-1]] + [(root[0], c + root[1])]
    return [(r * math.cos(a), r * math.sin(a)) for r, a in pts], ra, rf


@memo
def spur(z, m, b, bore_, web, hub, alpha=20.0, backlash=0.12, nholes=6):
    """Spur gear along local Z, middle of the face at z = 0. web: thickness of the thinned part (0 for a solid blank), hub: its hub diameter."""
    pts, ra, rf = _profile(z, m, alpha, backlash)
    g = extrude_poly(pts, b).moved(Location((0, 0, -b / 2)))
    ri = rf - 1.6 * m
    if web and ri - hub / 2 > 10:
        d = (b - web) / 2
        for z0 in (web / 2, -b / 2 - 1):
            g = cut(g, tube(2 * ri, hub, d + 1).moved(Location((0, 0, z0))))
        rm, dh = (ri + hub / 2) / 2, min(0.62 * (ri - hub / 2), 24.0)
        if nholes and dh > 8:
            g = cut(g, *[rod(dh, b + 2).moved(Location((rm * math.cos(a), rm * math.sin(a), -b / 2 - 1))) for a in np.arange(nholes) * 2 * math.pi / nholes])
    return cut(g, rod(bore_, b + 2).moved(Location((0, 0, -b / 2 - 1)))) if bore_ else g


def mesh_phase(phi1, z1, z2, theta):
    """Phase of gear 2 (angle of its tooth zero) that meshes with gear 1 when gear 2 sits in direction theta from gear 1. Radians."""
    return theta + math.pi + (theta - phi1) * z1 / z2 - math.pi / z2


@memo
def bevel_teeth(which, z1, z2, m, b, beta, alpha, ha, hf, shift, backlash):
    """All teeth of one member of a spiral bevel pair about its own local X axis, apex at the origin. Same construction as the pair inside
    the engine. The gear (which = 0) has a tooth at angle zero (local Z), the pinion (which = 1) a gap there."""
    k = which
    z, zo = (z1, z2)[k], (z2, z1)[k]
    d = math.atan(z / zo)
    re, al = m / 2 * math.hypot(z1, z2), math.radians(alpha)
    tan = math.tan(math.radians(beta)) * (1 if k == 0 else -1)
    rm = re - b / 2
    wires = []
    for r in (re - b, rm, re):
        q = r / re
        rv = r * math.tan(d)
        rb = rv * math.cos(al)
        s = m * q * (math.pi / 2 + (-2 if k == 0 else 2) * shift * math.tan(al)) - backlash
        p0 = tan * math.log(r / rm) / math.sin(d)
        er, ep = Vector(0, -math.sin(p0), math.cos(p0)), Vector(0, -math.cos(p0), -math.sin(p0))
        flank = []
        for h in np.linspace(-hf[k] * q - 0.4, ha[k] * q, 5):
            ry = max(rv + h, rb)
            t = (rv + h) * (s / 2 / rv + _inv(al) - _inv(math.acos(min(1.0, rb / ry))))
            flank.append((Vector(r * math.cos(d) - h * math.sin(d), 0, 0) + er * (r * math.sin(d) + h * math.cos(d)), t))
        a = [c - ep * t for c, t in flank]
        c = [c + ep * t for c, t in flank][::-1]
        wires.append(Wire([Edge.make_spline(a), Edge.make_line(a[-1], c[0]), Edge.make_spline(c), Edge.make_line(c[-1], a[0])]))
    t = Solid.loft(wires, True)
    off = 0.5 if k else 0.0
    return Compound(children=[t.moved(Location((0, 0, 0), (360 / z * (i + off), 0, 0))) for i in range(z)])


# ================================================================ rolling bearings
#  bore, outside, width, balls, ball diameter
BRG = {"6204": (20, 47, 14, 8, 7.94), "6205": (25, 52, 15, 9, 7.94), "6206": (30, 62, 16, 9, 9.53), "6207": (35, 72, 17, 9, 11.11), "6208": (40, 80, 18, 9, 12.0), "6008": (40, 68, 15, 12, 7.94)}


@memo
def ball_rings(d, D, B, ball):
    """Inner and outer ring about the local Z axis, centred on z = 0."""
    rm = (d + D) / 4
    g, sh = 0.52 * ball, 0.30 * ball
    zs = [q * math.sqrt(g * g - sh * sh) for q in np.linspace(-1, 1, 7)]
    inner = [(-B / 2, d / 2), (-B / 2, rm - sh)] + [(z, rm - math.sqrt(g * g - z * z)) for z in zs] + [(B / 2, rm - sh), (B / 2, d / 2)]
    outer = [(-B / 2, D / 2), (-B / 2, rm + sh)] + [(z, rm + math.sqrt(g * g - z * z)) for z in zs] + [(B / 2, rm + sh), (B / 2, D / 2)]
    return Compound(children=[rev(inner, axis="z"), rev(outer, axis="z")])


def ball_bearing(s: Sub, code, locs, explode=None, note=""):
    """Deep groove ball bearings: rings and balls. Placements: centre of the bearing, +Z along the shaft. The cage is not drawn."""
    d, D, B, n, ball = BRG[code]
    locs = [locs] if isinstance(locs, Location) else list(locs)
    s.std(f"BB-{code}", f"Ball bearing {code}, {d} x {D} x {B}, rings", lambda: ball_rings(d, D, B, ball), locs, mat="M50", explode=explode, kind="buy", note=note)
    rm = (d + D) / 4
    s.std(f"BBB-{code}", f"Ball bearing {code}, ball", lambda: Solid.make_sphere(ball / 2, angle1=-90, angle2=90, angle3=360), [q * Location((rm * math.cos(a), rm * math.sin(a), 0)) for q in locs for a in np.arange(n) * 2 * math.pi / n], mat="M50", explode=explode, kind="buy")


def _sphere_r(d, D, B):
    return min(D / 2 - 0.09 * D, math.hypot(d / 2 + 0.06 * d, B / 2))


@memo
def sph_ball(d, D, B, R):
    """Ball of a spherical plain bearing, bore along local Z."""
    b = _single(Solid.make_sphere(R, angle1=-90, angle2=90, angle3=360).intersect(rod(4 * D, B).moved(Location((0, 0, -B / 2)))))
    return cut(b, rod(d, B + 2).moved(Location((0, 0, -B / 2 - 1))))


@memo
def sph_ring(d, D, B, C, R):
    """Outer ring, line to line on the ball."""
    return cut(tube(D, d, C).moved(Location((0, 0, -C / 2))), Solid.make_sphere(R, angle1=-90, angle2=90, angle3=360))


def spherical(s: Sub, code, dims, balls, rings, explode=None, note=""):
    """Spherical plain bearings. The ball lines up with its pin and the ring with its housing; the two may lean against each other."""
    nm, R = code.replace("EE-", ""), round(_sphere_r(*dims[:3]), 3)
    s.std(f"{code}-B", f"Spherical plain bearing {nm}, ball", lambda: sph_ball(*dims[:3], R), balls, mat="42CrMo4", kind="buy", explode=explode, note=note)
    s.std(f"{code}-R", f"Spherical plain bearing {nm}, outer ring", lambda: sph_ring(*dims, R), rings, mat="42CrMo4", kind="buy", explode=explode)


# ================================================================ flanges and small parts
@memo
def round_flange(od, bore_, t, bc, n, hole, start, hub, hub_l):
    """Flat round flange. Mating face at local z = 0, metal toward +Z, hub (weld socket) on the far side."""
    b = tube(od, bore_, t)
    if hub_l:
        b = fuse(b, tube(hub, bore_, t + hub_l))
    return holes(b, circle(n, bc / 2, (0, 0, t), (0, 0, 1), (1, 0, 0), start), hole, depth=t + 1)


@memo
def vband_flange(od, bore_, tube_od, t, l):
    """My half of a V-band joint: face at z = 0, tube weld end at z = l."""
    return rev([(0, bore_ / 2), (0, od / 2), (3.5, od / 2), (3.5 + (od - tube_od) / 2 * 0.9, tube_od / 2), (l, tube_od / 2), (l, bore_ / 2)], axis="z")


@memo
def vband_clamp(od, width):
    """Clamp ring over both flange edges with its tangent bolt lugs."""
    r = od / 2
    ring_ = rev([(-width / 2, r - 2.2), (-width / 2, r + 3.0), (width / 2, r + 3.0), (width / 2, r - 2.2), (width / 2 - 1.8, r - 2.2), (width / 2 - 3.2, r + 0.05), (-width / 2 + 3.2, r + 0.05), (-width / 2 + 1.8, r - 2.2)], axis="z")
    lugs = [box(r + 1, r + 19, sg * 2.0 if sg > 0 else -9.0, 9.0 if sg > 0 else -2.0, -width / 2, width / 2) for sg in (1, -1)]
    b = fuse(ring_, *lugs)
    return cut(b, box(r - 4, r + 40, -2.0, 2.0, -width, width), rod(6.6, 60).moved(Location((r + 11, 30, 0), (90, 0, 0))))


def hull(circles, grow=0.0):
    """Outline round a set of circles [(y, z, r)], as edges in the local XY plane: arcs joined by tangent lines."""
    c = np.array(circles, float)
    n = 7200
    phi = np.arange(n) * 2 * math.pi / n
    sup = c[:, 0][:, None] * np.cos(phi) + c[:, 1][:, None] * np.sin(phi) + c[:, 2][:, None]
    who = sup.argmax(0)
    k0 = next(i for i in range(n) if who[i] != who[i - 1])
    who, ph = np.roll(who, -k0), np.unwrap(np.roll(phi, -k0))
    cuts = [0] + [i for i in range(1, n) if who[i] != who[i - 1]] + [n]
    seg = []
    for a, b in zip(cuts, cuts[1:]):
        i = who[a]
        seg.append([i, ph[a], ph[b] if b < n else ph[0] + 2 * math.pi])
    def exact(i, j, near):
        """Angle at which circles i and j support the outline equally."""
        dy, dz, dr = c[i, 0] - c[j, 0], c[i, 1] - c[j, 1], c[j, 2] - c[i, 2]
        base, w = math.atan2(dz, dy), math.acos(max(-1, min(1, dr / math.hypot(dy, dz))))
        return min((base + sg * w + 2 * math.pi * k for sg in (1, -1) for k in range(-3, 4)), key=lambda a: abs(a - near))
    m = len(seg)
    for q in range(m):
        a = exact(seg[q - 1][0], seg[q][0], seg[q][1])
        seg[q][1] = a
        seg[q - 1][2] = a if q else a + 2 * math.pi
    P_ = lambda i, a: Vector(c[i, 0] + (c[i, 2] + grow) * math.cos(a), c[i, 1] + (c[i, 2] + grow) * math.sin(a), 0)
    edges = []
    for q in range(m):
        i, a, b = seg[q]
        edges.append(Edge.make_three_point_arc(P_(i, a), P_(i, (a + b) / 2), P_(i, b)))
        j, a2, _ = seg[(q + 1) % m]
        if (P_(j, a2) - P_(i, b)).length > 1e-4:
            edges.append(Edge.make_line(P_(i, b), P_(j, a2)))
    return Face(Wire(edges))


def hull_at(circles, grow, ang):
    """Point of the outline whose outward normal points at angle ang (degrees), and that normal."""
    c = np.array(circles, float)
    u = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
    i = int((c[:, :2] @ u + c[:, 2]).argmax())
    return c[i, :2] + u * (c[i, 2] + grow), u


def prism_yz(pts, x0, x1):
    """Flat plate square to the engine axis: outline in (Y, Z), from x0 to x1."""
    return Solid.extrude(Face(Wire.make_polygon([Vector(x0, float(a), float(b)) for a, b in pts], close=True)), Vector(x1 - x0, 0, 0))


def prism_xz(pts, y0, y1):
    return Solid.extrude(Face(Wire.make_polygon([Vector(float(a), y0, float(b)) for a, b in pts], close=True)), Vector(0, y1 - y0, 0))


def bar(d, a, b, idd=0.0):
    """Round bar or tube between two points."""
    n = math.dist(a, b)
    return tube(d, idd, n).moved(frame(a, unit(a, b)))


# ================================================================ small frame solver for hot tubes
def flex(pts, od, idd, move, e=1.7e5, nu=0.3, r=None):
    """Highest bending stress (MPa) when the far end of a bent tube is moved by `move` mm with both ends held fast.
    Straight beam elements along the drawn centre line, bends included as short chords. Bend softening is left out (safe side for load)."""
    path = path3d(pts, r if r is not None else 2 * od)
    n = 0
    P = []
    for ed in path.edges():
        k = 5 if ed.geom_type.name != "LINE" else max(1, int(ed.length // 60))
        for j in range(k):
            q = ed.position_at(j / k)
            P.append((q.X, q.Y, q.Z))
    q = path.edges()[-1].position_at(1.0)
    P.append((q.X, q.Y, q.Z))
    P = np.array(P)
    keep = [0] + [i for i in range(1, len(P)) if np.linalg.norm(P[i] - P[i - 1]) > 1e-3]
    P = P[keep]
    if np.linalg.norm(P[0] - np.array(pts[0])) > 1e-3:
        P = P[::-1]
    n = len(P)
    A, I = math.pi / 4 * (od**2 - idd**2), math.pi / 64 * (od**4 - idd**4)
    J, G = 2 * I, e / 2 / (1 + nu)
    K = np.zeros((6 * n, 6 * n))
    els = []
    for i in range(n - 1):
        d = P[i + 1] - P[i]
        l = np.linalg.norm(d)
        x = d / l
        up = np.array([0, 0, 1.0]) if abs(x[2]) < 0.9 else np.array([1.0, 0, 0])
        y = np.cross(up, x); y /= np.linalg.norm(y)
        R3 = np.stack([x, y, np.cross(x, y)])
        T = np.zeros((12, 12))
        for j in range(4):
            T[3 * j:3 * j + 3, 3 * j:3 * j + 3] = R3
        k = np.zeros((12, 12))
        for a, v in (((0, 6), e * A / l), ((3, 9), G * J / l)):
            k[np.ix_(a, a)] += v * np.array([[1, -1], [-1, 1]])
        for (a, b, c, d_), sg in (((1, 5, 7, 11), 1), ((2, 4, 8, 10), -1)):
            m = e * I / l**3 * np.array([[12, 6 * l * sg, -12, 6 * l * sg], [6 * l * sg, 4 * l * l, -6 * l * sg, 2 * l * l], [-12, -6 * l * sg, 12, -6 * l * sg], [6 * l * sg, 2 * l * l, -6 * l * sg, 4 * l * l]])
            k[np.ix_((a, b, c, d_), (a, b, c, d_))] += m
        kg = T.T @ k @ T
        ix = list(range(6 * i, 6 * i + 12))
        K[np.ix_(ix, ix)] += kg
        els.append((ix, T, k))
    u = np.zeros(6 * n)
    u[6 * (n - 1):6 * (n - 1) + 3] = move
    fixed = list(range(6)) + list(range(6 * (n - 1), 6 * n))
    free = [i for i in range(6 * n) if i not in fixed]
    u[free] = np.linalg.solve(K[np.ix_(free, free)], -K[np.ix_(free, fixed)] @ u[fixed])
    worst = 0.0
    for ix, T, k in els:
        f = k @ (T @ u[ix])
        for a in (0, 6):
            m = math.sqrt(f[a + 4] ** 2 + f[a + 5] ** 2 + f[a + 3] ** 2)
            worst = max(worst, m * od / 2 / I + abs(f[a]) / A)
    force = float(np.linalg.norm((K @ u)[-6:-3]))
    return worst, force

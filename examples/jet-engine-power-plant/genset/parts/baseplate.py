"""Common baseplate: two welded skid halves bolted together at X = 1000, with the main oil tank built into the driven half.

Girder lines, plate sizes, supports and tank connections come from calc/skid.py, where the same numbers go through the
frame model. Plates are drawn as separate pieces, the way they are cut, with their weld preparations.
"""
from __future__ import annotations

from ..kit import *
from .. import layout as L
from ..calc import skid as D
from ..checks import Checks

FAR = 2500.0                                   # how far the turbine half moves when the model is pulled apart
E_A, E_B, E_J = (0, 0, 0), (FAR, 0, 0), (FAR / 2, 0, 0)
E_UP, E_COVER = (0, 0, 900), (0, 0, 650)
STEEL = "A572-50"
ZB, ZT, TF = D.ZB, D.ZT, D.TF                  # 80, 720, 30
Y1, Y2, Y3, Y4 = (D.GIRDER[k][0] for k in (1, 2, 3, 4))
HW = D.TW / 2                                  # half a girder web
T_DECK = D.ROOF_PLATE


# ================================================================ plate work, shared with structure.py
def _loop(h):
    """Hole outline in plate coordinates: ("c", u, v, d) round; ("r", u, v, w, h, r) rounded rectangle; ("o", u, v, d, length, axis) slot
    with overall length along "u" or "v"; ("p", [(u, v), ...]) polygon."""
    k = h[0]
    if k == "c":
        return Wire.make_circle(h[3] / 2, Plane(origin=(h[1], h[2], 0)))
    if k == "p":
        return Wire.make_polygon([(a, b, 0) for a, b in h[1]], close=True)
    line = lambda a, b: Edge.make_line((*a, 0), (*b, 0))
    arc = lambda a, b, c: Edge.make_three_point_arc((*a, 0), (*b, 0), (*c, 0))
    if k == "o":
        _, u, v, d, ln, axis = h
        r, q = d / 2, (ln - d) / 2
        if axis == "u":
            e = [line((u - q, v - r), (u + q, v - r)), arc((u + q, v - r), (u + q + r, v), (u + q, v + r)),
                 line((u + q, v + r), (u - q, v + r)), arc((u - q, v + r), (u - q - r, v), (u - q, v - r))]
        else:
            e = [line((u + r, v - q), (u + r, v + q)), arc((u + r, v + q), (u, v + q + r), (u - r, v + q)),
                 line((u - r, v + q), (u - r, v - q)), arc((u - r, v - q), (u, v - q - r), (u + r, v - q))]
        return Wire(e)
    _, u, v, w, hh, r = h
    x0, x1, y0, y1, q = u - w / 2, u + w / 2, v - hh / 2, v + hh / 2, r * (1 - math.sqrt(0.5))
    return Wire([line((x0 + r, y0), (x1 - r, y0)), arc((x1 - r, y0), (x1 - q, y0 + q), (x1, y0 + r)), line((x1, y0 + r), (x1, y1 - r)),
                 arc((x1, y1 - r), (x1 - q, y1 - q), (x1 - r, y1)), line((x1 - r, y1), (x0 + r, y1)), arc((x0 + r, y1), (x0 + q, y1 - q), (x0, y1 - r)),
                 line((x0, y1 - r), (x0, y0 + r)), arc((x0, y0 + r), (x0 + q, y0 + q), (x0 + r, y0))])


def rect(u0, u1, v0, v1):
    return [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]


def _plate(plane, t, outer, hole_list):
    w = outer if isinstance(outer, Wire) else Wire.make_polygon([(a, b, 0) for a, b in outer], close=True)
    s = Solid.extrude(Face(w, [_loop(h) for h in hole_list]), Vector(0, 0, t))
    return s.moved(Location(plane))


def flat(z0, t, outer, holes=()):
    """Plate lying flat, from z0 up. Outline and holes in (x, y)."""
    return _plate(Plane(origin=(0, 0, z0)), t, outer, holes)


def wall_x(y0, t, outer, holes=()):
    """Upright plate running along X, between y0 and y0 + t. Outline in (x, z)."""
    return _plate(Plane(origin=(0, y0 + t, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)), t, outer, holes)


def wall_y(x0, t, outer, holes=()):
    """Upright plate running along Y, between x0 and x0 + t. Outline in (y, z)."""
    return _plate(Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)), t, outer, holes)


def snip(u0, u1, v0, v1, c=30.0, at="ll lh rl rh"):
    """Rectangle with corners cut off so long welds run through. Corners: l or r for the low or high u edge, l or h for low or high v."""
    p = []
    for u, v, su, sv, k in ((u0, v0, 1, 1, "ll"), (u1, v0, -1, 1, "rl"), (u1, v1, -1, -1, "rh"), (u0, v1, 1, -1, "lh")):
        if k in at.split():
            a, b = (u + su * c, v), (u, v + sv * c)
            p += [b, a] if k in ("ll", "rh") else [a, b]
        else:
            p.append((u, v))
    return p


def bar(length, w, t, b0=False, b1=False, land=3.0):
    """Flat bar along +X from the origin, centred on Y, bottom at z = 0. b0, b1: double bevel weld preparation on that end."""
    c = (t - land) / 2
    p = [(c, 0), (0, c), (0, t - c), (c, t)] if b0 else [(0, 0), (0, t)]
    q = [(length - c, t), (length, t - c), (length, c), (length - c, 0)] if b1 else [(length, t), (length, 0)]
    return _plate(Plane(origin=(0, w / 2, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)), w, (p + q)[::-1], ())


def slots(shape, spots):
    """Cut upright slots or round holes through a flat piece. spots are hole outlines in (x, y)."""
    b = shape.bounding_box()
    return cut(shape, *[flat(b.min.Z - 1, b.max.Z - b.min.Z + 2, _loop(h)) for h in spots])


class Bin:
    """Collects identical pieces so that each design is drawn once and placed many times."""

    def __init__(self, s):
        self.s, self.d = s, {}

    def put(self, name, key, make, loc=None, **kw):
        k = (name, repr(key), repr(sorted(kw.items())))
        if k not in self.d:
            self.d[k] = (name, make(), [], kw)
        self.d[k][2].append(loc or Location())

    def flush(self):
        for name, shape, locs, kw in self.d.values():
            self.s.add(name, shape, locs, **kw)
        self.d.clear()


def at(x=0.0, y=0.0, z=0.0, rz=0.0):
    return Location((x, y, z), (0, 0, rz))


ALONG_Y = 90.0


@memo
def grating(length, width, depth=30.0, bar_t=5.0, pitch=30.0, rod=8.0, rod_pitch=100.0):
    """Welded bar grating panel. Bearing bars run along X (length), panel centred on the origin, top at z = 0."""
    a, b = length / 2, width / 2
    n = max(1, round((width - 2 * bar_t) / pitch))
    step = (width - bar_t) / n
    gaps = [("p", [(-a + bar_t, -b + bar_t + i * step), (a - bar_t, -b + bar_t + i * step), (a - bar_t, -b + (i + 1) * step), (-a + bar_t, -b + (i + 1) * step)])
            for i in range(n)]
    s = flat(-depth, depth, rect(-a, a, -b, b), gaps)
    m = max(1, round(length / rod_pitch) - 1)
    rods = [box(-a + (k + 1) * length / (m + 1) - rod / 2, -a + (k + 1) * length / (m + 1) + rod / 2, -b + 1, b - 1, -rod, 0) for k in range(m)]
    return fuse(s, *rods)


# ================================================================ helpers for this skid
def e_of(x):
    return E_B if x > D.XS else E_A


def half(x):
    return "turbine skid" if x > D.XS else "driven skid"


KEY = (120.0, 60.0)                                                # guide key, length by width
T_PAD = 60.0                                                       # machined inserts under the engine towers
Z_PAD = L.BASE_TOP - T_PAD
PAD_Y = {1: (-1350.0, -700.0), 3: (700.0, 1390.0)}
NOZ = [(k, p, nps) for k, (p, d, nps, cls) in D.TANK_NOZZLES.items() if d[1] == -1]
S_FACE = -1450.0                                                   # flange faces on the -Y side
DRAINS = {"D-1 walkway pan and gearbox trays": ((895.0, S_FACE, 475.0), (0, -1, 0), 2, 150),
          "D-2 pans under the engine": ((1730.0, S_FACE, 276.0), (0, -1, 0), 2, 150)}     # clear of the engine's way out, X 2300 to 4980
PAN_DRAIN, BAY_DRAIN = ((p[0], p[2]) for p, *_ in DRAINS.values())
TRAY_DRAINS = [(-350.0, 670.0), (280.0, 670.0)]                    # gearbox tray drains through girder 2
D_NPS = 2
SILL_A, SILL_B = (-6560.0, 910.0), (2340.0, 4975.0)                # the enclosure sills stand outside these X lines, on fixed plate
JACK = lambda x: x + D.jack_dx(x)


def inserts(g):
    return [(b - D.W_BOX / 2, b + D.W_BOX / 2) for b in D.BOXES] if g in (1, 3) else []


# ================================================================ girders
def girders(s: Sub, b: Bin):
    for g, x0, x1 in D.girder_runs():
        yw, lo, hi = D.GIRDER[g]
        drv = x1 < D.XS
        ex, nm = e_of((x0 + x1) / 2), half((x0 + x1) / 2)
        ins = [] if drv else inserts(g)
        # ---- web
        top = [(x1, ZT)]
        for a, c in reversed(ins):
            top += [(c, ZT), (c, Z_PAD), (a, Z_PAD), (a, ZT)]
        hl = []
        if drv and g in (1, 2):
            hl += [("c", p[0], p[2], OD[nps] + 20) for _, p, nps in NOZ]
        if drv and g == 1:
            hl += [("c", *PAN_DRAIN, OD[D_NPS] + 12)]
        if drv and g == 2:
            hl += [("c", x, z, 48.3) for x, z in TRAY_DRAINS]
        if not drv and g == 1:
            hl += [("c", *BAY_DRAIN, OD[D_NPS] + 12)]
        if g in (1, 4):
            hl += [("c", x, 400.0, TRUNNION[0]) for x in (D.LIFT_A if drv else D.LIFT_B)]
        s.add(f"Main girder {g}, web, {nm}", wall_x(yw - HW, D.TW, [(x0, ZB), (x1, ZB)] + top + [(x0, ZT)], hl), mat=STEEL, explode=ex,
              note=f"Girder {g} is 700 deep: 16 mm web between 30 mm flanges, fillet welded on both sides. Depth was chosen for stiffness; the stress is low.")
        # ---- flanges
        f0 = x0 if not (g == 3 and drv) else D.CROSS_A[6] + D.W_CROSS / 2
        f1 = x1 if not (g == 2 and not drv) else D.G2B_END - D.W_CROSS / 2
        yc, w = yw + (hi - lo) / 2, lo + hi
        bev = lambda q: abs(abs(q - D.XS) - D.T_SPLICE) < 1 or any(abs(q - v) < 1 for r in ins for v in r) or (g in (2, 3) and abs(q) > 0 and q in (f0, f1) and q not in (x0, x1))
        plate = bar(f1 - f0, w, TF, bev(f0), bev(f1)).moved(Location((f0, yc, D.Z0)))
        if g in D.ANCHOR_Y:
            y_a = D.ANCHOR_Y[g]
            spots = [("o", x, y_a, 48, 72, "u") for x in (D.ANCHOR_A if drv else D.ANCHOR_B)]
            spots += [("c", JACK(x), y_a, 30) for x in (D.ANCHOR_A if drv else D.ANCHOR_B)]
            if drv:
                spots += [("c", D.X_FIX + q, y_a, 40) for q in (-70, 70)]
            plate = slots(plate, spots)
        s.add(f"Main girder {g}, bottom flange, {nm}", plate, mat=STEEL, explode=ex,
              note="Anchor bolt holes are slotted lengthwise so the skid can grow with heat." if g in (1, 4) else "")
        cuts = [f0] + [v for r in ins for v in r] + [f1]
        for a, c in zip(cuts[::2], cuts[1::2]):
            tapped = [(x, y, 20) for x, y in STOOL_BOLTS] + [(x + u, y + v, d) for x, y in L.GEN_FEET for u, v, d in D.GEN_FOOT_BOLTS]
            tapped += [(x + u, y + v, d) for x in D.LEG_X for y in sorted({q for _, q in L.GEN_FEET}) for u, v, d in D.GEN_LEG_BOLTS]
            tapped = [("c", x, y, d) for x, y, d in tapped if a < x < c and yc - w / 2 < y < yc + w / 2]
            p_ = bar(c - a, w, TF, bev(a), bev(c)).moved(Location((a, yc, ZT)))
            if tapped:
                p_ = slots(p_, tapped)
            s.add(f"Main girder {g}, top flange, {nm}", p_, mat=STEEL, explode=ex,
                  note="Ends are bevelled from both sides for full penetration butt welds." if bev(a) or bev(c) else "")


def seams(s: Sub):
    """The long fillet welds between girder webs and flanges."""
    leg = 10.0
    for g, x0, x1 in D.girder_runs():
        yw = D.GIRDER[g][0]
        ins = [] if x1 < D.XS else inserts(g)
        cuts = [x0] + [v for r in ins for v in r] + [x1]
        runs = [(x0, x1, ZB, (0, 90))] + [(a, c, ZT, (180, 270)) for a, c in zip(cuts[::2], cuts[1::2])]
        for a, c, z, turns in runs:
            bead = extrude_poly([(0, 0), (leg, 0), (0, leg)], c - a)      # local z along the seam
            q = []
            for t in turns:
                sg = 1 if t in (0, 270) else -1
                up = 1 if t in (0, 90) else -1
                x_dir, z_dir = ((0, sg, 0), (sg * up, 0, 0))
                q.append(Location(Plane(origin=(a if z_dir[0] > 0 else c, yw + sg * HW, z), x_dir=x_dir, z_dir=z_dir)))
            s.add(f"Weld seam, girder {g}, {half((x0 + x1) / 2)}", bead, q, mat=STEEL, explode=e_of((x0 + x1) / 2), finish="steel", spec="10 mm continuous fillet weld, E7018, AWS D1.1")


TRUNNION = (219.1, 139.1)


def tank_opening(i):
    """Centre of the access opening in tank cross member i (1 to 5): they alternate from side to side."""
    return (1250.0, 448.0) if i % 2 else (150.0, 400.0)            # the right hand ones sit higher, clear of the sloped floor


def cross_members(s: Sub, b: Bin):
    g = D.GIRDER
    face = lambda k, sg: g[k][0] + sg * HW
    edge = lambda k, sg: g[k][0] + (g[k][2] if sg > 0 else -g[k][1])
    for x in D.CROSS_A + D.CROSS_B:
        drv, nm, ex, is_box = x < D.XS, half(x), e_of(x), x in D.BOXES
        w, t = (D.W_BOX if is_box else D.W_CROSS), D.web_t(x)
        i = D.CROSS_A.index(x) if x in D.CROSS_A else -1
        if drv:
            bays = [(2, 4)] if i < 7 else [(2, 3), (3, 4)]
        else:
            bays = [(1, 2), (2, 3), (3, 4)] if x < D.G2B_END else [(1, 3), (3, 4)]
        for a, c in bays:
            y0, y1, e0, e1 = face(a, 1), face(c, -1), edge(a, 1), edge(c, -1)
            hl, note = [], ""
            if 0 <= i <= 6:                                       # forms the tank ends and baffles
                out = snip(y0, y1, ZB, ZT, 12)
                if 1 <= i <= 5:
                    yo, zo = tank_opening(i)
                    mw, mh, mr = D.MANHOLE
                    rt = D.MANHOLE_RING[1]
                    zl = D.TANK_Z[0] + i * D.FLOOR_STEP
                    hl = [("r", yo, zo, mw + 2 * rt, mh + 2 * rt, mr + rt), ("o", 300 if i % 2 else 700, 690, 36, 150, "u"), ("o", 660 if i % 2 else 1100, 690, 36, 150, "u"), ("c", -290, zl + 34, 60)]
                    note = "Doubles as a tank baffle. Openings alternate left and right so oil has to cross the tank each time; slots at the top let air through and a hole at the bottom lets it drain."
                    b.put("Access opening frame", "ring", _ring, Location((x, yo, zo)), mat=STEEL,
                          note="Puts back the strength lost to the opening, which is big enough to climb through.")
            elif is_box:
                if (a, c) == (1, 3):
                    p1, p3 = PAD_Y[1][1], PAD_Y[3][0]
                    out = [(y0 + 20, ZB), (y1 - 20, ZB), (y1, ZB + 20), (y1, Z_PAD), (p3, Z_PAD), (p3, ZT), (p1, ZT), (p1, Z_PAD), (y0, Z_PAD), (y0, ZB + 20)]
                    e0, e1 = p1, p3
                    hl = [("c", HEAD_Y, head_z(x), 76)]
                else:
                    out = [(y0 + 20, ZB), (y1 - 20, ZB), (y1, ZB + 20), (y1, ZT - 20), (y1 - 20, ZT), (e0, ZT), (e0, Z_PAD), (y0, Z_PAD), (y0, ZB + 20)]
            else:
                out = snip(y0, y1, ZB, ZT, 20)
                if a == 1 and BAY_DRAIN[0] < x < 4300:
                    hl = [("c", HEAD_Y, head_z(x), 76)]
            webs = [x - D.BOX_WEB, x + D.BOX_WEB] if is_box else [x]
            tag = "tank" if 0 <= i <= 6 else "box" if is_box else "plain"
            key = (tag, a, c, t, i if 1 <= i <= 5 else 0, tuple(hl))
            for q in webs:
                b.put(f"Cross member web, {nm}", key, lambda out=out, t=t, hl=hl: wall_y(-t / 2, t, out, hl), at(q), mat=STEEL, explode=ex, note=note)
            b.put(f"Cross member top flange, {nm}", (e1 - e0, w), lambda n=e1 - e0, w=w: bar(n, w, TF, True, True), at(x, e0, ZT, ALONG_Y), mat=STEEL, explode=ex,
                  note="Both ends bevelled for full penetration welds to the girder flanges.")
            f0, f1 = edge(a, 1), edge(c, -1)
            b.put(f"Cross member bottom flange, {nm}", (f1 - f0, w), lambda n=f1 - f0, w=w: bar(n, w, TF, True, True), at(x, f0, D.Z0, ALONG_Y), mat=STEEL, explode=ex)
        if drv:                                                    # shallow outrigger to girder 1, below the walkway pan
            y0, y1, zt = face(1, 1), face(2, -1), D.OUT_TOP - TF
            b.put("Outrigger web", "w", lambda: wall_y(-D.TC / 2, D.TC, snip(y0, y1, ZB, zt, 20, "ll rl")), at(x), mat=STEEL,
                  note="Ties the outer girder to the generator girder. It is shallower so the drain pan and pipes pass above it.")
            b.put("Outrigger top flange", "t", lambda: bar(y1 - y0, D.W_CROSS, TF, True, True), at(x, y0, zt, ALONG_Y), mat=STEEL)
            b.put("Outrigger bottom flange", "b", lambda: bar(edge(2, -1) - edge(1, 1), D.W_CROSS, TF, True, True), at(x, edge(1, 1), D.Z0, ALONG_Y), mat=STEEL)
            b.put("Girder stiffener above outrigger", 1, lambda: wall_y(-6, 12, snip(y0, y0 + 107, D.OUT_TOP, ZT, 20, "lh")), at(x), mat=STEEL)
            b.put("Girder stiffener above outrigger", 2, lambda: wall_y(-6, 12, snip(y1 - 107, y1, D.OUT_TOP, ZT, 20, "rh")), at(x), mat=STEEL)
    for q in D.BOXES:
        x0, x1 = q - D.W_BOX / 2, q + D.W_BOX / 2
        for k, (y0, y1) in PAD_Y.items():
            sg = -1 if k == 1 else 1
            c = (T_PAD - 3) / 2
            s.add("Engine tower pad", tower_pad(x0, x1, y0, y1, sg, q), mat=STEEL, explode=E_B, finish="steel",
                  note="60 mm insert butt welded into the girder and box flanges, then milled flush at Z 750 after the skid is stress relieved.")
        for y in (-900.0, 900.0):
            b.put("Box girder diaphragm", "d", lambda: wall_x(-8, 16, snip(-D.BOX_WEB + D.TB / 2, D.BOX_WEB - D.TB / 2, ZB, Z_PAD, 20)), at(q, y), mat=STEEL, explode=E_B,
                  note="Sits under the middle of the engine tower.")


def tower_pad(x0, x1, y0, y1, sg, q):
    p = flat(Z_PAD, T_PAD, rect(x0, x1, y0, y1))
    return slots(p, [("c", q + a, sg * 900.0 + c, d) for a, c, d in D.TOWER_BOLTS])


@memo
def _ring_shape(w, h, r, wide, t):
    a = _plate(Plane(origin=(-wide / 2, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)), wide, _loop(("r", 0, 0, w + 2 * t, h + 2 * t, r + t)), [("r", 0, 0, w, h, r)])
    return a


def _ring():
    return _ring_shape(*D.MANHOLE, *D.MANHOLE_RING)


# ================================================================ ends and splice
def splice_pattern():
    ys = [Y1 - 200, Y1 - 95, Y1 + 95, Y2 - 95, Y2 + 95, Y3 - 95, Y3 + 95, Y4 - 95, Y4 + 95, Y4 + 200]
    return dict(bolt=[(y, z) for y in ys for z in (140.0, 250.0, 550.0, 660.0)], fitted=[(y, 400.0) for y in ys[1:-1]], dowel=[(ys[0], 400.0), (ys[-1], 400.0)])


def ends(s: Sub, b: Bin):
    y0, y1 = L.BASE_Y
    out = rect(y0, y1, D.Z0, D.Z1)
    s.add("End plate, generator end", wall_y(D.X_A[0], D.T_END, out), mat=STEEL)
    s.add("End plate, exhaust end", wall_y(D.X_B[1] - D.T_END, D.T_END, out), mat=STEEL, explode=E_B)
    p = splice_pattern()
    hl = [("c", y, z, clearance(36)) for y, z in p["bolt"]] + [("c", y, z, 36) for y, z in p["fitted"]] + [("c", y, z, 50) for y, z in p["dowel"]]
    strap = lambda q: [frame((D.XS + q, y, 600), (0, sg, 0)) for sg, y in ((-1, y0), (1, y1))]
    s.add("Splice plate, driven skid", holes(wall_y(D.XS - D.T_SPLICE, D.T_SPLICE, out, hl), strap(-28), 12, 32), mat=STEEL, finish="steel",
          note="40 mm, milled flat after welding. The two plates are drilled and reamed together so the halves go back in the same place on site.")
    s.add("Splice plate, turbine skid", holes(wall_y(D.XS, D.T_SPLICE, out, hl), strap(28), 12, 32), mat=STEEL, finish="steel", explode=E_B)
    seat = [frame((D.XS + D.T_SPLICE, y, z), (1, 0, 0)) for y, z in p["bolt"] + p["fitted"]]
    bolts(s, 36, seat, grip=2 * D.T_SPLICE, grade="10.9", explode=E_J)
    s.add("Splice dowel, 50 dia", dowel(50, 86), [frame((D.XS - D.T_SPLICE - 3, y, z), (1, 0, 0)) for y, z in p["dowel"]], mat="42CrMo4", explode=E_J,
          note="Goes in first and brings the two halves back into line before the bolts are tightened.")
    # diaphragms that keep the long end plates from drumming
    for y in (350.0, 1050.0):
        b.put("End bay diaphragm, driven skid", "a", lambda: wall_x(-6, 12, [(-6630, ZB), (-6300, ZB), (-6300, ZT), (-6394, ZT), (-6394, 740), (-6630, 740)]), at(0, y), mat=STEEL)
    for y in (-425.0, 425.0):
        b.put("End bay diaphragm, turbine skid", "b", lambda: wall_x(-6, 12, [(6506, ZB), (7130, ZB), (7130, 740), (6600, 740), (6600, ZT), (6506, ZT)]), at(0, y), mat=STEEL,
              explode=E_B)
    # copper earth strap across the joint, on the edge of the splice plates
    for sg, y in ((-1, y0), (1, y1)):
        s.add("Earth strap across the splice", holes(box(-50, 50, -20, 20, 0, 3), [at(q, 0, 3) for q in (-28, 28)], 13), frame((D.XS, y, 600), (0, sg, 0), (1, 0, 0)), mat="CU", note="Keeps both halves at the same earth potential.")
        bolts(s, 12, [frame((D.XS + q, y + sg * 3, 600), (0, sg, 0)) for q in (-28, 28)], L=30, nut=False, grade="A2-70")


# ================================================================ stiffeners, anchor chairs, supports
def stiffeners(b: Bin):
    """Full depth web stiffeners where loads come in and no cross member is there to take them."""
    def put(g, x, sg, reach, t=16.0, c=30.0, z1=ZT, hole=()):
        yw = D.GIRDER[g][0]
        u0, u1 = sorted((yw + sg * HW, yw + sg * reach))
        crn = "ll lh" if sg > 0 else "rl rh"
        b.put(f"Girder stiffener, {half(x)}", (g, sg, reach, t, z1, hole), lambda: wall_y(-t / 2, t, snip(u0, u1, ZB, z1, c, crn), hole), at(x), mat=STEEL, explode=e_of(x))
    for x in (D.ANCHOR_A[0], -420.0, 720.0):
        put(1, x, 1, 115)
        put(4, x, -1, 120)
    for x in (1350.0, 2740.0, 6100.0, 6950.0):
        put(1, x, 1, 130, hole=(("c", HEAD_Y, head_z(x), 76),) if x == 2740.0 else ())
        put(4, x, -1, 130)
    x = L.GB_FEET[0][0]                                            # first gearbox foot stands between cross members
    for g, sg, r in ((2, -1, 115), (2, 1, 115), (3, -1, 115), (3, 1, 115)):
        put(g, x, sg, r)
    for x, y in D.PLENUM_FEET + D.COLLECTOR_FEET:
        if y < 0:
            if min(abs(x - q) for q in D.LIFT_B) > 160:                 # otherwise the side plate of the lifting trunnion does this job
                put(1, x, -1, 280)
            put(1, x, 1, 130, hole=(("c", HEAD_Y, head_z(x), 76),) if BAY_DRAIN[0] < x < 4300 else ())
        else:
            put(3, x, -1, 140)
            put(3, x, 1, 130)


def chairs(s: Sub, b: Bin):
    """Anchor bolt chairs, jacking screws, shims and sole plates under the outside of girders 1 and 4."""
    snug = lambda sg: (lambda u0, u1: (min(u0, u1), max(u0, u1)))(sg * HW, sg * 280.0)
    for g, sg in ((1, -1), (4, 1)):
        yw, ya = D.GIRDER[g][0], D.ANCHOR_Y[g]
        u0, u1 = snug(sg)
        for x in D.ANCHOR_A + D.ANCHOR_B:
            ex, nm = e_of(x), half(x)
            zt = Z_PAD if g == 1 and x in D.BOXES else ZT
            for q in (-110.0, 110.0):
                b.put(f"Anchor chair rib, {nm}", (sg, zt), lambda u0=u0, u1=u1, zt=zt, sg=sg: wall_y(-8, 16, snip(u0, u1, ZB, zt, 30, "rl rh" if sg < 0 else "ll lh")),
                      at(x + q, yw), mat=STEEL, explode=ex)
            b.put(f"Anchor chair top plate, {nm}", sg, lambda u0=u0, u1=u1, sg=sg: flat(0, 40, rect(-102, 102, u0, u1), [("o", 0, sg * 160.0, 48, 72, "u")]), at(x, yw, 360), mat=STEEL, explode=ex,
                  note="Lifts the nut 350 mm above the skid base so the bolt is long enough to stretch and stay tight.")
            b.put(f"Jacking screw boss, {nm}", 0, lambda: tube(70, 30, 45), at(JACK(x), ya, ZB), mat=STEEL, explode=ex, note="Tapped M30.")
    scr, nut = [], []
    for g in (1, 4):
        for x in D.ANCHOR_A + D.ANCHOR_B:
            scr.append((at(JACK(x), D.ANCHOR_Y[g], 165), e_of(x)))
            nut.append((at(JACK(x), D.ANCHOR_Y[g], 125), e_of(x)))
    for ex, tag in ((E_A, "A"), (E_B, "B")):
        s.add(f"Jacking screw M30 x 120, {'driven' if tag == 'A' else 'turbine'} skid", hex_bolt(30, 120), [q for q, e in scr if e == ex], mat="8.8", kind="std", explode=ex,
              note="Used to lift and level the skid while the shims go in, then backed off.")
        s.add(f"Jacking screw lock nut M30, {'driven' if tag == 'A' else 'turbine'} skid", hex_nut(30), [q for q, e in nut if e == ex], mat="8.8", kind="std", explode=ex)


SOLE_Y = lambda sg: tuple(sorted((sg * 160.0, -sg * 200.0)))       # outer sole plates end 10 mm inside the skid edge


def sole_plates(s: Sub):
    """Levelled and grouted first; the skid lands on them. They belong to the foundation, so they stay put when the model is pulled apart."""
    for g, sg in ((1, -1), (4, 1)):
        yc = D.ANCHOR_Y[g] - sg * 40.0
        for hand, (u0, u1) in ((1, (-150, 230)), (-1, (-230, 150))):
            s.add(f"Foundation sole plate, {'left' if g == 1 else 'right'} side", flat(0, 20, rect(u0, u1, *SOLE_Y(sg)), [("c", 0, sg * 40.0, 50)]),
                  [at(x, yc, 25) for x in D.ANCHOR_A + D.ANCHOR_B if D.jack_dx(x) * hand > 0], mat=STEEL, finish="steel",
                  note="Set level to 0.1 mm and grouted before the skid arrives. The jacking screw bears on its long end.")
        slot = lambda t, sg=sg: slots(flat(0, t, rect(-100, 100, *sorted((sg * 115.0, -sg * 175.0)))), [("o", 0, sg * 117.0, 46, 260, "v")])
        for t, z in ((3.0, 45.0), (1.0, 48.0), (1.0, 49.0)):
            s.add(f"Slide shim {t:.0f} mm, {'left' if g == 1 else 'right'} side", slot(t), [at(x, yc + sg * 30.0, z) for x in D.ANCHOR_A + D.ANCHOR_B], mat="304L",
                  note="Stainless, graphite faced. Slides in round the bolt from outside, and lets the skid creep when it warms up.")
    s.add("Foundation sole plate, inner", flat(0, 20, rect(-150, 150, -140, 140)), [at(x, D.GIRDER[g][0], 25) for g, x in D.INNER], mat=STEEL,
          note="Carries the generator, gearbox and engine loads straight down. No bolt here: the weight holds it.")
    for t, z in ((3.0, 45.0), (1.0, 48.0), (1.0, 49.0)):
        s.add(f"Shim {t:.0f} mm, inner", flat(0, t, rect(-110, 110, -110, 110)), [at(x, D.GIRDER[g][0], z) for g, x in D.INNER], mat="304L")
    a, c = D.LEG_GROUT
    s.add("Foundation sole plate, under a generator end leg", flat(0, 20, rect(-a / 2, a / 2, -c / 2, c / 2)), [at(x, D.GIRDER[g][0], 25) for g, x in D.LEGS], mat=STEEL,
          note="Stands under the generator's end plates, which carry the bearings. Without these four the machine would sway close to its running speed.")
    for t, z in ((3.0, 45.0), (1.0, 48.0), (1.0, 49.0)):
        s.add(f"Shim {t:.0f} mm, under a generator end leg", flat(0, t, rect(-a / 2 + 20, a / 2 - 20, -110, 110)), [at(x, D.GIRDER[g][0], z) for g, x in D.LEGS], mat="304L")
    # fixed point
    for g, sg in ((1, -1), (4, 1)):
        yc = D.ANCHOR_Y[g] - sg * 40.0
        hl = [("c", q, sg * 40.0, 40) for q in (-70, 70)]
        s.add(f"Fixed point sole plate, {'left' if g == 1 else 'right'} side", flat(0, 25, rect(-150, 150, *SOLE_Y(sg)), hl), at(D.X_FIX, yc, 25), mat=STEEL,
              note="The one place where the skid cannot slide lengthwise. It grows from here in both directions, so the gearbox stays put.")
    s.add("Fixed point dowel, 40 dia", dowel(40, 82), [at(D.X_FIX + q, D.ANCHOR_Y[g], 25) for g in (1, 4) for q in (-70, 70)], mat="42CrMo4", note="Reamed on site through the flange and sole plate after alignment.")


# ================================================================ lifting
def trunnions(s: Sub, b: Bin):
    od, idd = TRUNNION
    for g, sg in ((1, -1), (4, 1)):
        yw = D.GIRDER[g][0]
        for x in D.LIFT_A + D.LIFT_B:
            q = at(x, yw, 0, 0 if sg < 0 else 180)
            ex, nm = e_of(x), half(x)
            kw = dict(mat=STEEL, explode=ex)
            b.put(f"Lifting trunnion, {nm}", 0, lambda: tube(od, idd, 478).moved(Location((0, HW, 400), (90, 0, 0))), q, mat="A105", explode=ex, kind="make",
                  note="Forged tube through the girder web and an outer plate, so the sling load is held at two points. Four per half, 1.35 dynamic factor.")
            b.put(f"Trunnion sling keeper, {nm}", 0, lambda: tube(300, 0, 20).moved(Location((0, -470, 400), (90, 0, 0))), q, **kw)
            b.put(f"Trunnion web doubler, {nm}", 0, lambda: tube(262, od, 16).moved(Location((0, -HW, 400), (90, 0, 0))), q, **kw)
            b.put(f"Trunnion outer plate, {nm}", 0, lambda: wall_x(-280, 20, rect(-150, 150, ZB, ZT), [("c", 0, 400, od), ("c", 0, 100, 25)]), q, **kw)
            for u in (-142.0, 142.0):
                b.put(f"Trunnion side plate, {nm}", 0, lambda: wall_y(-8, 16, snip(-260, -HW, ZB, ZT, 30, "rl rh")), q * at(u), **kw)


# ================================================================ machine pads
def pedestal(s: Sub, b: Bin):
    x0, x1 = D.PED_X
    z0, z1 = L.BASE_TOP, L.GB_FEET_Z - D.PED_PAD[2] - D.PED_TOP
    ys, xs = sorted({y for _, y in L.GB_FEET}), sorted({x for x, _ in L.GB_FEET})
    w = D.PLINTH_W - 8
    for y in ys:
        side = "left" if y < 0 else "right"
        for sg in (-1, 1):
            yy = y + sg * D.PLINTH_W
            b.put("Gearbox plinth side plate", 0, lambda: wall_x(-8, 16, rect(x0, x1, z0, z1)), at(0, yy), mat=STEEL)
        for x in xs:
            b.put("Gearbox plinth diaphragm", 0, lambda: wall_y(-10, 20, snip(-w, w, z0, z1, 20)), at(x, y), mat=STEEL,
                  note="Stands directly over a girder stiffener so the foot load goes straight down.")
        for xe in (x0 + 8, x1 - 8):
            b.put("Gearbox plinth end plate", 0, lambda: wall_y(-8, 16, rect(-w, w, z0, z1)), at(xe, y), mat=STEEL)
        hl = [(x + a, c, d) for x in xs for a, c, d in D.GB_FOOT_BOLTS]
        b.put("Gearbox plinth top plate", 0, lambda: flat(z1, D.PED_TOP, rect(x0, x1, -120, 120), [("c", *q) for q in hl]), at(0, y), mat=STEEL)
    a, c, t = D.PED_PAD
    s.add("Gearbox machined pad", flat(-t, t, rect(-a / 2, a / 2, -c / 2, c / 2), [("c", *q) for q in D.GB_FOOT_BOLTS]), [at(x, y, L.GB_FEET_Z) for x, y in L.GB_FEET], mat=STEEL, finish="steel",
          note="Welded on, then all six are milled in one setup so they lie in one plane at Z 1150, and drilled and tapped.")
    ya, yb = ys[0] + D.PLINTH_W + 8, ys[1] - D.PLINTH_W - 8
    ym, zm = (ya + yb) / 2, (z0 + z1) / 2
    s.add("Gearbox pedestal tie plate", wall_y(-6, 12, rect(ya, yb, z0, z1 - 12), [("r", ym, zm - 6, 900, 190, 60)]), [at(x) for x in xs], mat=STEEL,
          note="Ties the two plinths together sideways. The opening passes oil pipes.")
    s.add("Tie plate edge flange", flat(z1 - 12, 12, rect(-45, 45, ya, yb)), [at(x) for x in xs], mat=STEEL, note="Stops the thin tie plate from humming at generator speed.")


def generator_soles(s: Sub):
    """Machined plates under the generator: a short one under each middle foot, a long one under each end foot and end leg together."""
    a, c, t = D.SOLE
    xs, ys = sorted({x for x, _ in L.GEN_FEET}), sorted({y for _, y in L.GEN_FEET})
    note = "Welded all round to the girder flange over the web, then all six are milled level at Z 795 and tapped M42."
    s.add("Generator sole plate, middle foot", flat(0, t, rect(-a / 2, a / 2, -c / 2, c / 2), [("c", *q) for q in D.GEN_FOOT_BOLTS]), [at(xs[1], y, L.BASE_TOP) for y in ys], mat=STEEL, finish="steel", note=note)
    p0, p1 = D.END_PAD[1]                                            # drawn for the drive end; the exciter end is the same plate turned round
    xm = (p0 + p1) / 2
    hl = [("c", xs[2] - xm + u, v, d) for u, v, d in D.GEN_FOOT_BOLTS] + [("c", D.LEG_X[1] - xm + u, v, d) for u, v, d in D.GEN_LEG_BOLTS]
    s.add("Generator sole plate, end foot and leg", flat(0, t, rect(p0 - 10 - xm, p1 + 10 - xm, -c / 2, c / 2), hl),
          [at(xm, y, L.BASE_TOP) for y in ys] + [at(sum(D.END_PAD[0]) / 2, y, L.BASE_TOP, 180) for y in ys], mat=STEEL, finish="steel", note=note + " Reaches out under the end plate that carries the bearing.")
    for th, z in ((3.0, t), (1.0, t + 3), (1.0, t + 4)):
        s.add(f"Generator foot shim {th:.0f} mm", flat(0, th, rect(-210, 210, -110, 110), [("c", x, y, d + 4) for x, y, d in D.GEN_FOOT_BOLTS]), [at(x, y, L.BASE_TOP + z) for x, y in L.GEN_FEET],
              mat="304L", note="5 mm of stainless shims under each foot, changed to line the generator up with the gearbox.")
        s.add(f"Generator end leg shim {th:.0f} mm", flat(0, th, rect(-140, 140, -110, 110), [("c", x, y, d + 4) for x, y, d in D.GEN_LEG_BOLTS]), [at(x, y, L.BASE_TOP + z) for x in D.LEG_X for y in ys], mat="304L")


def push_screws(s: Sub):
    """Brackets with screws that nudge the generator and the gearbox into line before the hold-down bolts are tightened."""
    xs, ys = sorted({x for x, _ in L.GEN_FEET}), sorted({y for _, y in L.GEN_FEET})
    #  where the screw tip touches, direction it pushes from (outward), distance to the bracket, bracket thickness, seat height, screw height
    gen = [((x, y), (sg, 0), 10.0, 40.0) for x, sg in ((D.END_PAD[0][0], -1), (D.END_PAD[1][1], 1)) for y in ys]
    gen += [((x, ys[1] + sg * 120.0), (0, sg), 20.0, 30.0) for x in (xs[0], xs[-1]) for sg in (-1, 1)]
    gx, gy = sorted({x for x, _ in L.GB_FEET}), sorted({y for _, y in L.GB_FEET})
    gb = [((sg * 655.0, y), (sg, 0), 5.0, 30.0) for sg in (-1, 1) for y in gy] + [((x, y), (0, sg), 5.0, 25.0) for x in (gx[0], gx[-1]) for y, sg in ((-420.0, -1), (1330.0, 1))]
    for nm, rows, z0, z1, zs in (("Generator", gen, L.BASE_TOP, 845.0, 825.0), ("Gearbox", gb, L.GB_FEET_Z, 1198.0, 1179.0)):
        by = {}
        for (x, y), (ux, uy), gap, t in rows:
            by.setdefault((gap, t), []).append(frame((x, y, zs), (ux, uy, 0), (0, 0, 1)))        # local Z outward along the screw, local X up
        for (gap, t), q in by.items():
            blk = cut(box(z0 - zs, z1 - zs, -35, 35, gap, gap + t), rod(20, 200).moved(at(0, 0, -20)))
            s.add(f"{nm} alignment bracket", blk, q, mat=STEEL, note="Holds a screw against the edge of the foot. Turning it moves the machine by hundredths of a millimetre.")
            ln = round(gap + t + 20.0)
            s.add(f"{nm} alignment screw M20 x {ln}", hex_bolt(20, ln), [f * at(0, 0, ln) for f in q], mat="8.8", kind="std")
            s.add(f"{nm} alignment screw lock nut M20", hex_nut(20), [f * at(0, 0, gap + t) for f in q], mat="8.8", kind="std")


STOOL = (200.0, 180.0)
STOOL_BOLTS = [(x + a, y + c) for x, y in D.PLENUM_FEET + D.COLLECTOR_FEET for a in (-75, 75) for c in ((-50, 50) if y < 0 else (-40, 50))]


def stools(s: Sub):
    """Feet for the inlet plenum (underside at Z 880) and slide feet for the hot exhaust collector (underside at Z 800)."""
    a, c = STOOL
    zt = L.PLENUM[2][0]
    hl = lambda y: [("c", u, v, 22) for u in (-75, 75) for v in ((-50, 50) if y < 0 else (-40, 50))]
    def plate(z, t, y, extra=()):
        return flat(z, t, rect(-a / 2, a / 2, -c / 2 + (10 if y > 0 else 0), c / 2), list(hl(y)) + list(extra))
    for sg in (-1, 1):
        side = "left" if sg < 0 else "right"
        pl = [at(x, y) for x, y in D.PLENUM_FEET if y * sg > 0]
        ex = [at(x, y) for x, y in D.COLLECTOR_FEET if y * sg > 0]
        s.add(f"Plenum stool, base plate, {side}", plate(750, 20, sg), pl, mat="A36", explode=E_B)
        s.add(f"Plenum stool, post, {side}", hss(100, 100, 8, zt - 20 - 770), [q * at(0, 5 if sg > 0 else 0, 770) for q in pl], mat="A500C", explode=E_B)
        s.add(f"Plenum stool, top plate, {side}", flat(zt - 20, 20, rect(-a / 2, a / 2, -80, 90), [("o", u, 5 if sg > 0 else 0, 18, 34, "v") for u in (-75, 75)]), pl, mat="A36", explode=E_B,
              note="Slotted holes let the plenum be moved into line with the engine bellmouth.")
        s.add(f"Collector foot, base plate, {side}", plate(750, 25, sg), ex, mat="A36", explode=E_B)
        s.add(f"Collector foot, graphite slide plate, {side}", flat(775, 5, rect(-50, 50, -80, 80)), ex, mat="GRAPHITE", explode=E_B,
              note="The hot exhaust box grows several millimetres; it slides on this instead of pushing the engine.")
        s.add(f"Collector foot, slide shoe, {side}", flat(780, 20, rect(-50, 50, -80, 80)), ex, mat="304L", explode=E_B, note="Welded to the exhaust collector frame on site.")
        for y in {y for x, y in D.PLENUM_FEET if y * sg > 0}:
            spots = [(x + u, y + v) for x, yy in D.PLENUM_FEET if yy == y for u in (-75, 75) for v in ((-50, 50) if y < 0 else (-40, 50))]
            bolts(s, 20, [at(u, v, 770) for u, v in spots], L=45, nut=False, explode=E_B)
            spots = [(x + u, y + v) for x, yy in D.COLLECTOR_FEET if yy == y for u in (-75, 75) for v in ((-50, 50) if y < 0 else (-40, 50))]
            bolts(s, 20, [at(u, v, 775) for u, v in spots], L=50, nut=False, explode=E_B)


# ================================================================ oil tank
def tank(s: Sub, b: Bin):
    y0, y1 = D.TANK_Y
    z0 = D.TANK_Z[0]
    t = D.TANK_T
    rise = (y1 - y0 - 2 * t) * D.FLOOR_FALL
    for i in range(6):
        c0, c1 = D.CROSS_A[i], D.CROSS_A[i + 1]
        a, c = c0 + D.web_t(c0) / 2, c1 - D.web_t(c1) / 2
        zl = z0 + i * D.FLOOR_STEP
        hl = [("c", p[0], p[2], OD[n]) for _, p, n in NOZ if a < p[0] < c]
        s.add("Oil tank wall, left", wall_x(y0, t, rect(a, c, zl, ZT), hl), mat="A36", note="6 mm. Stands 12 mm clear of the girder so hot oil does not heat the main steel directly.")
        s.add("Oil tank wall, right", wall_x(y1 - t, t, rect(a, c, zl + rise, ZT)), mat="A36")
        s.add("Oil tank floor", wall_y(a, c - a, [(y0 + t, zl), (y1 - t, zl + rise), (y1 - t, zl + rise + t), (y0 + t, zl + t)]), mat="A36",
              note="Falls 1 in 24 to the left wall, and each compartment steps 4 mm lower toward the drain, so water and dirt collect at one corner.")
        under = lambda y: zl + (y - y0 - t) * D.FLOOR_FALL         # underside of the floor
        hb, tb = D.FLOOR_BAR
        for y in D.FLOOR_BARS:
            u, v = y - tb / 2, y + tb / 2
            b.put("Tank floor stiffener", (round(c - a, 1), y, i), lambda: wall_y(a, c - a, [(u, under(u) - hb), (v, under(v) - hb), (v, under(v)), (u, under(u))]), mat="A36",
                  note="Runs the short way between cross members, so the 6 mm floor never spans more than 520 mm.")
        # roof panels, flush with the girder flanges
        r0, r1 = c0 + D.W_CROSS / 2, c1 - D.W_CROSS / 2
        roof = flat(L.BASE_TOP - T_DECK, T_DECK, rect(r0, r1, Y2 + 150, Y4 - 150), roof_holes(r0, r1))
        s.add("Oil tank roof plate", roof, mat="A36", cover=True, explode=E_COVER, note="10 mm, let in flush between the flanges and seal welded, so spilled oil runs off to the walkway pan.")
    manways(s)
    tank_nozzles(s)
    tank_internals(s)


MANWAY = (450.0, 600.0, 100.0)
MANWAYS = [(-5922.0, 700.0), (-1150.0, 500.0)]


def roof_holes(a, c):
    h = [("r", x, y, *MANWAY) for x, y in MANWAYS if a < x < c]
    return h + [("c", p[0], p[1], OD[n]) for p, d, n, _ in D.TANK_NOZZLES.values() if d[2] == 1 and a < p[0] < c]


def manways(s: Sub):
    w, h, r = MANWAY
    m = 70.0
    ring = _loop(("r", 0, 0, w + 2 * m, h + 2 * m, r + m))
    n = []
    for u, v in [(-1, -1), (-1, 1), (1, -1), (1, 1)]:                # corners, then the sides
        n.append((u * (w / 2 + 35 - r * 0.293 - 10), v * (h / 2 + 35 - r * 0.293 - 10)))
    n += [(sg * (w / 2 + 35), y) for sg in (-1, 1) for y in (-170, -57, 57, 170)] + [(x, sg * (h / 2 + 35)) for sg in (-1, 1) for x in (-95, 0, 95)]
    spots = [("c", x, y, 12) for x, y in n]
    loose = [("c", x, y, 13.5) for x, y in n]
    pl = [at(x, y, L.BASE_TOP) for x, y in MANWAYS]
    s.add("Manway frame", _plate(Plane(origin=(0, 0, 0)), 16, ring, [("r", 0, 0, w, h, r)] + spots), pl, mat="A36", note="Raised 16 mm so spilled oil and water stay out when the cover is off.")
    s.add("Manway gasket", _plate(Plane(origin=(0, 0, 16)), 3, _loop(("r", 0, 0, w + 2 * m, h + 2 * m, r + m)), [("r", 0, 0, w, h, r)] + loose), pl, mat="FKM", explode=(0, 0, 250))
    s.add("Manway cover", _plate(Plane(origin=(0, 0, 19)), 10, _loop(("r", 0, 0, w + 2 * m, h + 2 * m, r + m)), loose + [("c", 0, sg * 200, 12) for sg in (-1, 1)]), pl, mat="A36",
          cover=True, explode=E_COVER, note="One at each end of the tank. The two tapped holes take lifting eyes; it weighs 34 kg.")
    bolts(s, 12, [q * at(x, y, 29) for q in pl for x, y in n], L=30, nut=False, explode=E_COVER)


def tank_nozzles(s: Sub):
    """Stub pipes from the tank out through both girder webs, each ending in a weld neck flange."""
    y_in = D.TANK_Y[0] + D.TANK_T
    for k, p, nps in NOZ:
        tag = k.split(" ", 1)
        x, yf, z = p
        yw = yf + flange_len(nps)
        inside = 190.0 if nps == 8 else 0.0                       # oil inlet and outlet reach into the tank
        od, idd = OD[nps], OD[nps] - 2 * WALL["40"][nps]
        s.add(f"{tag[0]} stub pipe, {tag[1]}", tube(od, idd, y_in + inside - yw).moved(Location((x, yw, z), (-90, 0, 0))), mat="A106B",
              note="Passes through the girder webs with clearance, so heat movement of the tank does not load the steel.")
        s.std(f"FLG-{nps}-150-40-A105", f"Weld neck flange NPS {nps} Class 150, ASME B16.5", lambda nps=nps: flange(nps), frame((x, yf, z), (0, -1, 0)), mat="A105")
        s.add(f"Web opening ring, NPS {nps}", tube(od + 20 + 2 * max(28, od * 0.28), od + 20, 12), [frame((x, Y1 - HW, z), (0, -1, 0))], mat=STEEL,
              note="Makes up the web area lost to the hole.")
    for k, (p, d, nps, cls) in D.TANK_NOZZLES.items():
        if d[2] != 1:
            continue
        tag = k.split(" ", 1)
        z0, z1 = L.BASE_TOP - T_DECK, p[2] - flange_len(nps)
        s.add(f"{tag[0]} stub pipe, {tag[1]}", tube(OD[nps], OD[nps] - 2 * WALL["40"][nps], z1 - z0), at(p[0], p[1], z0), mat="A106B")
        s.std(f"FLG-{nps}-150-40-A105", f"Weld neck flange NPS {nps} Class 150, ASME B16.5", lambda nps=nps: flange(nps), at(*p), mat="A105")


RETURN_BOX = (320.0, 1100.0, 330.0, 636.0)                          # width X, length Y, bottom, top


def tank_internals(s: Sub):
    # return box: slows the oil and lets air out at the surface
    x, _, z = D.TANK_NOZZLES["T-N2 oil return"][0]
    w, ln, zb, zt = RETURN_BOX
    y0 = D.TANK_Y[0] + D.TANK_T
    y1 = y0 + ln
    s.add("Oil return box, side", wall_y(-2.5, 5, rect(y0, y1, zb, zt)), [at(x - w / 2 + 2.5), at(x + w / 2 - 2.5)], mat="A36",
          note="Returning oil is full of air. It slows down in this box and spills over near the surface, where the bubbles can escape.")
    s.add("Oil return box, floor", flat(zb, 5, rect(x - w / 2 + 5, x + w / 2 - 5, y0, y1 - 5), [("c", x, y0 + 60, 20)]), mat="A36")
    s.add("Oil return box, end", wall_x(y1 - 5, 5, rect(x - w / 2 + 5, x + w / 2 - 5, zb, zt)), mat="A36")
    nx, ny = 5, 15
    hl = [("c", x + (i - (nx - 1) / 2) * 56, y0 + ln / 2 + (j - (ny - 1) / 2) * 68, 32) for i in range(nx) for j in range(ny)]
    s.add("Oil return box, spill plate", flat(zt, 4, rect(x - w / 2, x + w / 2, y0, y1), hl), mat="304L", note="Perforated. Breaks up the flow so air separates.")
    zf = lambda y, i: D.TANK_Z[0] + i * D.FLOOR_STEP + 6 + (y - y0) * D.FLOOR_FALL
    leg = lambda yy: wall_x(yy - 4, 8, rect(x - 60, x + 60, zf(yy + 4, 0), zb))
    s.add("Oil return box, support", leg(y0 + ln - 120), mat="A36")
    s.add("Oil return box, support, wall end", leg(y0 + 300), mat="A36")
    # suction: plate over the mouth stops a vortex pulling air down
    x, _, z = D.TANK_NOZZLES["T-N1 pump suction"][0]
    od = OD[8]
    s.add("Suction anti-vortex plate", flat(z + od / 2 + 60, 6, rect(x - 240, x + 240, y0, y0 + 460)), mat="A36", note="Stops a whirlpool forming over the suction pipe and drawing air into the pumps.")
    s.add("Suction plate bracket", wall_y(-3, 6, [(y0, z + od / 2 + 60), (y0, z - 60), (y0 + 60, z - 60), (y0 + 420, z + od / 2 + 60)]), [at(x - 160), at(x + 160)], mat="A36")


# ================================================================ deck, grating, pans
def ledge(b, x0, x1, y0, y1, zt, t=10.0, ex=E_A, name="Grating ledge"):
    b.put(f"{name}, {half((x0 + x1) / 2)}", (x1 - x0, y1 - y0, t), lambda: flat(0, t, rect(0, x1 - x0, 0, y1 - y0)), at(x0, y0, zt - t), mat="A36", explode=ex)


def pan_x(x0, x1, y0, y1, z0, z1, top, t=4.0, w=3.0):
    """Folded sheet pan falling along X: floor from z0 at x0 to z1 at x1, upright sides to top."""
    fl = lambda x: z0 + (z1 - z0) * (x - x0) / (x1 - x0)
    outer = wall_x(y0, y1 - y0, [(x0, z0), (x1, z1), (x1, top), (x0, top)])
    inner = wall_x(y0 + w, y1 - y0 - 2 * w, [(x0 + w, fl(x0 + w) + t), (x1 - w, fl(x1 - w) + t), (x1 - w, top + 1), (x0 + w, top + 1)])
    return cut(outer, inner), fl


def pan_y(x0, x1, y0, y1, z0, z1, top, t=4.0, w=3.0):
    """The same, falling along Y: floor from z0 at y0 to z1 at y1."""
    fl = lambda y: z0 + (z1 - z0) * (y - y0) / (y1 - y0)
    outer = wall_y(x0, x1 - x0, [(y0, z0), (y1, z1), (y1, top), (y0, top)])
    inner = wall_y(x0 + w, x1 - x0 - 2 * w, [(y0 + w, fl(y0 + w) + t), (y1 - w, fl(y1 - w) + t), (y1 - w, top + 1), (y0 + w, top + 1)])
    return cut(outer, inner), fl


GRATE = dict(mat="GRATING", cover=True, spec="ASTM A1011 bar grating, galvanised (bearing bars 30 x 5 at 30)")
PLATE_SPEC = "ASTM A786 raised pattern plate, painted"


def walkway(s: Sub, b: Bin):
    """Grating walkway on the left side of the driven skid with a sloped pan below it."""
    x0, x1 = SILL_A
    xa, xb = D.X_A[0] + D.T_END, D.XS - D.T_SPLICE
    ya, yb = Y1 + 150, Y2 - 150
    zd = L.BASE_TOP - T_DECK
    for a, c in ((xa, x0), (x1, xb)):                              # fixed plate where the enclosure wall stands
        s.add("Deck plate under enclosure wall", flat(zd, T_DECK, rect(a, c, ya, yb)), mat="A36")
    ledge(b, x0, x1, ya - 30, ya + 40, ZT)
    ledge(b, x0, x1, yb - 40, yb + 30, ZT)
    n = 8
    ln = (x1 - x0) / n
    s.add("Walkway grating panel", grating(yb - ya - 6, ln - 6), [at(x0 + ln * (i + 0.5), (ya + yb) / 2, L.BASE_TOP, 90) for i in range(n)], explode=E_UP,
          note="Lifts out for access to the pipes, drain pan and splice bolts below.", **GRATE)
    # pan hung under the ledges, falling toward the splice
    pan, fl = pan_x(xa + 5, xb - 25, ya - 10, yb + 10, 686.0, 600.0, ZT - 10)
    (x_d, _, z_d), *_ = DRAINS["D-1 walkway pan and gearbox trays"]
    y_d, od, idd = ya + 60, OD[2], OD[2] - 2 * WALL["40"][2]
    pan = cut(pan, *[tube(OD[1.5], 0, 60).moved(Location((x, yb - 20, z), (-90, 0, 0))) for x, z in TRAY_DRAINS], tube(od, 0, 60).moved(at(x_d, y_d, fl(x_d) - 20)))
    s.add("Walkway drain pan", pan, mat="304L", note="Catches oil from the bearing pipes and the gearbox trays. Falls 1 in 85 to a drain near the splice.")
    s.add("Walkway pan drain pipe", sweep_tube([(x_d, S_FACE + flange_len(2), z_d), (x_d, y_d, z_d), (x_d, y_d, fl(x_d) + 1)], od, idd, r=30), mat="A106B")
    s.std("FLG-2-150-40-A105", "Weld neck flange NPS 2 Class 150, ASME B16.5", lambda: flange(2), frame((x_d, S_FACE, z_d), (0, -1, 0)), mat="A105")
    # deck between the generator end plate and the tank
    s.add("Deck plate, generator end", flat(zd, T_DECK, rect(xa, D.CROSS_A[0] - 100, Y2 + 150, Y4 - 150)), mat="A36", cover=True, explode=E_COVER, spec=PLATE_SPEC)


HEAD_Y = -975.0                                                    # drain header under the engine bays
head_z = lambda x: BAY_DRAIN[1] + (x - BAY_DRAIN[0]) * 0.0175


def gearbox_trays(s: Sub, b: Bin):
    """Sloped trays between girders 2 and 3 under the gearbox, and a lift-out pan at the splice."""
    ya, yb = Y2 + HW, Y3 - HW
    zlo, zhi = 640.0, 690.0
    od, idd = OD[1.5], OD[1.5] - 2 * WALL["40"][1.5]
    xs = [D.CROSS_A[6] + 6, D.CROSS_A[7] - 6, D.CROSS_A[7] + 6, D.CROSS_A[8] - 6]
    for a, c, (xd, zd) in ((xs[0], xs[1], TRAY_DRAINS[0]), (xs[2], xs[3], TRAY_DRAINS[1])):
        tray = wall_y(a, c - a, [(ya, zlo), (yb, zhi), (yb, zhi + 5), (ya, zlo + 5)])
        q = L.GB_FEET[0][0]
        if a < q < c:                                              # fits round the stiffeners under the first gearbox foot
            tray = cut(tray, box(q - 9, q + 9, ya - 1, ya + 109, 600, 720), box(q - 9, q + 9, yb - 109, yb + 1, 600, 720))
        s.add("Gearbox drip tray", tray, mat="A36", note="Catches seal drips from the gearbox and drains into the walkway pan.")
        s.add("Drip tray drain spout", tube(od, idd, 176).moved(Location((xd, Y2 - 168, zd), (-90, 0, 0))), mat="A106B")
    # between the gearbox and the splice: grating over a lift-out pan, so the splice bolts can be reached
    x0, x1, xb = D.CROSS_A[8] + 100, SILL_A[1], D.XS - D.T_SPLICE
    y0, y1 = Y2 + 150, Y3 - 150
    zt = ZT - 3
    s.add("Deck plate under enclosure wall, middle", flat(L.BASE_TOP - T_DECK, T_DECK, rect(x1, xb, y0, y1)), mat="A36")
    ledge(b, x0 - 30, x0 + 40, y0, y1, zt)
    b.put("Grating support angle", 1, lambda: fuse(flat(0, 8, rect(-40, 10, y0, y1)), wall_y(2, 8, rect(y0, y1, 0, L.BASE_TOP - T_DECK - zt + 8))), at(x1, 0, zt - 8), mat="A36",
          note="Hangs from the fixed plate at the splice and carries the edge of the grating.")
    s.add("Coupling end grating panel", grating(x1 - x0 - 6, y1 - y0 - 6), at((x0 + x1) / 2, (y0 + y1) / 2, L.BASE_TOP), explode=E_UP, **GRATE)
    u0, u1, v0, v1 = x0 + 44, x1 - 44, y0 + 6, y1 - 6
    pan = cut(box(u0, u1, v0, v1, 640, zt), box(u0 + 2, u1 - 2, v0 + 2, v1 - 2, 642, zt + 1))
    rim = flat(zt, 2, rect(x0 + 4, x1 - 4, v0, v1), [("p", rect(u0 + 2, u1 - 2, v0 + 2, v1 - 2))])
    s.add("Lift-out drip pan under the high speed coupling", fuse(pan, rim), mat="304L", explode=(0, 0, 450), note="Hangs from its rim under the grating. Lift it out to reach the splice bolts.")


def plus(a, c):
    return tuple(p + q for p, q in zip(a, c))


def deck(s: Sub, b: Bin):
    """Deck plates and the grated engine bays of the turbine skid."""
    zd = L.BASE_TOP - T_DECK
    y0, y1 = Y3 + 150, Y4 - 150                                    # narrow strip between girders 3 and 4
    for a, c in ((-606.0, -100.0), (100.0, 460.0), (SILL_A[1], 960.0), (1720.0, 2100.0), (2300.0, 3010.0), (3410.0, 3875.0), (4075.0, 4540.0), (4940.0, 5600.0),
                 (5800.0, 6400.0), (6600.0, 7130.0)):
        s.add(f"Deck plate, welded, {half(a)}", flat(zd, T_DECK, rect(a, c, y0, y1)), mat="A36", cover=True, explode=plus(e_of(a), E_COVER), spec=PLATE_SPEC)
    plate_bolted(s, b, 660.0, SILL_A[1], y0, y1)                   # these come off to reach the splice bolts
    for v0, v1 in ((Y1 + 150, Y2 - 150), (Y2 + 150, Y3 - 150), (y0, y1)):
        plate_bolted(s, b, 1040.0, 1520.0, v0, v1)
    for a, c, v0, v1 in ((1720.0, 2100.0, Y1 + 150, Y2 - 150), (1720.0, 2100.0, Y2 + 150, Y3 - 150), (4940.0, 5600.0, Y1 + 150, Y3 - 150), (5800.0, 6400.0, Y1 + 150, Y3 - 150),
                         (6600.0, 7130.0, Y1 + 150, Y3 - 150)):
        s.add("Deck plate, welded, turbine skid", flat(zd, T_DECK, rect(a, c, v0, v1)), mat="A36", cover=True, explode=plus(E_B, E_COVER), spec=PLATE_SPEC)
    engine_bays(s, b)


def plate_bolted(s, b, a, c, y0, y1):
    """Removable deck plate on ledges welded inside the flange edges."""
    ex, nm, zl = e_of(a), half(a), L.BASE_TOP - T_DECK
    for v0 in (y0, y1 - 40):
        b.put(f"Deck plate ledge, {nm}", c - a, lambda: flat(0, 10, rect(0, c - a, 0, 40), [("c", q, 20, 10) for q in _along(c - a)]), at(a, v0, zl - 10), mat="A36", explode=ex)
    pts = [(a + q, y) for q in _along(c - a) for y in (y0 + 20, y1 - 20)]
    p = holes(flat(zl, T_DECK, rect(a + 2, c - 2, y0 + 2, y1 - 2)), [at(x, y, L.BASE_TOP) for x, y in pts], 11, csk=20)
    s.add(f"Deck plate, bolted, {nm}", p, mat="A36", cover=True, explode=plus(ex, E_COVER), spec=PLATE_SPEC, note="Comes off to reach the splice bolts.")
    s.std(f"CSK-M10x20-{'B' if ex == E_B else 'A'}", "Countersunk screw M10 x 20, ISO 10642", lambda: _csk(10, 20), [at(x, y, L.BASE_TOP) for x, y in pts], mat="A2-70", explode=plus(ex, E_COVER))


def _along(n, end=60.0, pitch=260.0):
    k = max(1, round((n - 2 * end) / pitch))
    return [end + (n - 2 * end) * i / k for i in range(k + 1)]


def _csk(d, ln):
    body = rev([(0, 0), (0, d - 0.3), (-(d / 2 - 0.3), d / 2), (-ln + 1, d / 2), (-ln, d / 2 - 1), (-ln, 0)], axis="z")
    r = 0.6 * d / math.sqrt(3)
    return cut(body, extrude_poly([(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)], 5).moved(at(0, 0, -4)))


BAYS = [(SILL_B[0], 3010.0), (3410.0, 3875.0), (4075.0, 4540.0)]   # openings under the engine, between cross member flanges


def engine_bays(s: Sub, b: Bin):
    y0, y1 = Y1 + 150, Y3 - 150
    od, idd = OD[2], OD[2] - 2 * WALL["40"][2]
    e = D.G2B_END + D.W_CROSS / 2
    s.add("Flange widening bar", flat(ZT, TF, rect(e, SILL_B[0], y0, y1)), mat="A36", explode=E_B, note="Gives the turbine room wall solid steel to stand on.")
    (x_d, _, z_d), *_ = DRAINS["D-2 pans under the engine"]
    slope = 0.0175
    axis = lambda x: (x, HEAD_Y, head_z(x))
    x_hi = (BAYS[-1][0] + BAYS[-1][1]) / 2 + 60
    run = tube(od, 0, x_hi - x_d + 600).moved(frame(axis(x_d - 300), (1, 0, slope)))
    for a, c in BAYS:
        for x, sg in ((a, 1), (c, -1)):
            if x in (3010.0, 3410.0, 4540.0):                      # the thick tower pads are in the way of a lapped ledge, so this one butts
                b.put("Grating ledge at box girder", 0, lambda: flat(0, 10, rect(0, 40, 0, y1 - y0)), at(min(x, x + sg * 40), y0, ZT - 10), mat="A36", explode=E_B)
            else:
                ledge(b, *sorted((x - sg * 30, x + sg * 40)), y0, y1, ZT, ex=E_B)
        m = (y0 + y1) / 2
        for ya, yb in ((y0, m), (m, y1)):
            s.add("Engine bay grating panel", grating(c - a - 6, yb - ya - 6), at((a + c) / 2, (ya + yb) / 2, L.BASE_TOP), explode=plus(E_B, E_UP), **GRATE)
        pan, fl = pan_y(a + 15, c - 15, y0 - 5, y1 + 5, 622.0, 678.0, ZT - 10)
        xd, yd = (a + c) / 2, y0 + 60
        s.add("Engine bay drain pan", cut(pan, tube(od, 0, 80).moved(at(xd, yd, fl(yd) - 20))), mat="304L", explode=E_B,
              note="Catches fuel, oil and wash water below the engine. Falls 1 in 36 to a drain at the left.")
        drop = sweep_tube([(xd, yd, fl(yd) + 1), (xd, yd, 520), (xd, HEAD_Y, 520 - abs(HEAD_Y - yd)), (xd, HEAD_Y, head_z(xd))], od, idd, r=40)
        s.add("Engine bay drain drop pipe", cut(drop, run), mat="A106B", explode=E_B)
    s.add("Engine bay drain header", sweep_tube([axis(x_hi), axis(x_d), (x_d, S_FACE + flange_len(2), z_d)], od, idd, r=70), mat="A106B", explode=E_B,
          note="Collects the three pans and leaves through the left side. Falls 1 in 57.")
    s.add("Drain header end cap", tube(od, 0, 5).moved(frame(axis(x_hi), (1, 0, slope))), mat="A106B", explode=E_B)
    s.add("Weld neck flange NPS 2, engine bay drain", flange(2), frame((x_d, S_FACE, z_d), (0, -1, 0)), mat="A105", explode=E_B, kind="std")


# ================================================================ small items
def fittings(s: Sub, b: Bin):
    x0, x1 = D.X_A[0], D.X_B[1]
    y0, y1 = L.BASE_Y
    # drip lip along both long edges
    for a, c, ex, nm in ((x0, D.XS - 30, E_A, "driven skid"), (D.XS + 30, x1, E_B, "turbine skid")):
        for y in (y0 - 6, y1):
            s.add(f"Drip lip, {nm}", wall_x(y, 6, rect(a, c, 695, 750)), mat="A36", explode=ex, note="Rain drips off here instead of running back under the flange onto the anchor chairs.")
    # guide plates across both ends, each with a slot that rides on a key in the foundation
    for (x, y), (xa, xb), ex, nm in ((D.GUIDES[0], (-6630.0, -6394.0), E_A, "generator end"), (D.GUIDES[1], (6860.0, 7130.0), E_B, "exhaust end")):
        half_w = 344.0 if y > 0 else 419.0
        s.add(f"Guide plate, {nm}", flat(D.Z0, TF, rect(xa, xb, y - half_w, y + half_w), [("o", x, y, KEY[1] + 0.4, KEY[0] + 80, "u")]), mat=STEEL, explode=ex,
              note="Its slot slides on a key set in the foundation, on the shaft centre line. The skid can grow lengthwise but not wander sideways.")
    # earthing bosses
    for x in (-4250.0, 4350.0):
        for g, sg in ((1, -1), (4, 1)):
            yw = D.GIRDER[g][0] + sg * HW
            b.put(f"Earthing boss, {half(x)}", 0, lambda: cut(box(-40, 40, -30, 30, 0, 20), rod(12, 30).moved(at(-20, 0, -5)), rod(12, 30).moved(at(20, 0, -5))),
                  frame((x, yw, 180), (0, sg, 0), (1, 0, 0)), mat="316L", explode=e_of(x), note="Two M12 holes for the site earth cable.")
    s.add("Nameplate backing", box(-130, 130, -90, 90, 0, 3), frame((-3240, Y1 - HW, 470), (0, -1, 0), (1, 0, 0)), mat="304L")
    s.add("Nameplate", nameplate(), frame((-3240, Y1 - HW - 3, 470), (0, -1, 0), (1, 0, 0)), mat="304L", tol=0.8, finish="aluminium")
    s.add("Nameplate rivet 4 mm", rev([(0, 0), (0, 4), (1.6, 2.5), (2, 0)], axis="z"), [frame((-3240 + u, Y1 - HW - 5, 470 + v), (0, -1, 0), (1, 0, 0)) for u in (-112, 112) for v in (-72, 72)], mat="A2-70", kind="std")




@memo
def nameplate():
    from build123d import Text, extrude
    base = box(-120, 120, -80, 80, 0, 2)
    rows = [("GENERATOR PACKAGE BASEPLATE", 11, 58), ("BP-100   DRIVEN SKID", 9, 36), ("OIL TANK 5700 L   ISO VG 32", 9, 16), ("LIFT AT FOUR TRUNNIONS ONLY", 9, -4),
            ("MAX LIFT WITH MACHINES 95 t", 9, -24), ("ANCHOR BOLTS M42   300 kN EACH", 9, -44)]
    t = []
    for txt, size, y in rows:
        t += extrude(Text(txt, font_size=size, font="Arial"), 0.6).moved(at(0, y, 1.9)).solids()
    return fuse(base, *t)


# ================================================================ weights
def halves(s: Sub):
    """Weight and centre of gravity of each finished skid half, saved for the strength model."""
    out = {}
    skip = ("Foundation sole", "Slide shim", "Shim", "Fixed point", "Splice dowel", "Earth strap", "Hex bolt M36", "Hex nut M36", "Washer M36", "Generator foot shim")
    for tag, lo, hi in (("A", -1e9, D.XS), ("B", D.XS, 1e9)):
        m, c = 0.0, np.zeros(3)
        for i in s.items.values():
            if i.name.startswith(skip):
                continue
            q = i.shape.center()
            for mt in i.mats:
                p = (mt @ np.array([q.X, q.Y, q.Z, 1.0]))[:3]
                if lo < p[0] <= hi:
                    m += i.mass
                    c += p * i.mass
        out[tag] = dict(mass=m, cg=(c / m).tolist())
    (BUILD / "baseplate_halves.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    return out


def build():
    s = Sub("baseplate", "BP")
    b = Bin(s)
    s.say("Building the baseplate: four deep steel girders in two halves that bolt together.")
    girders(s, b)
    cross_members(s, b)
    b.flush()
    seams(s)
    ends(s, b)
    stiffeners(b)
    b.flush()
    s.say("Adding anchor bolt chairs, levelling screws and lifting trunnions.")
    chairs(s, b)
    sole_plates(s)
    trunnions(s, b)
    b.flush()
    s.say("Adding the raised gearbox pedestal and the machined pads for the generator and engine.")
    pedestal(s, b)
    generator_soles(s)
    push_screws(s)
    stools(s)
    b.flush()
    s.say("Building the 5,700 litre oil tank into the generator end, with baffles, manways and pipe connections.")
    tank(s, b)
    s.say("Fitting drain pans, grating and deck plates.")
    walkway(s, b)
    gearbox_trays(s, b)
    deck(s, b)
    fittings(s, b)
    b.flush()
    for k, v in halves(s).items():
        print(f"  skid half {k}: {v['mass']:.0f} kg, CG {np.round(v['cg']).tolist()}")
    s.say("Checking the finished baseplate for strength, lifting and vibration.")
    a = D.analyse()
    D.report(a)
    c = Checks("baseplate")
    D.record(c, a)
    c.save()
    s.close()


if __name__ == "__main__":
    build()

"""Foundation and outdoor support steel: concrete block and slab, grout, anchor bolts, columns, beams, braces, platforms, stair, ladders.

Positions and sections come from calc/steelwork.py, where the same frame is checked for wind and earthquake.
"""
from __future__ import annotations

import hashlib
import inspect

from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid
from OCP.TopoDS import TopoDS

from ..kit import *
from .. import layout as L
from .. import live
from ..calc import skid as D
from ..calc import steelwork as W
from ..checks import Checks
from .baseplate import KEY, SOLE_Y, Bin, at, flat, grating, rect, snip, wall_x, wall_y, _loop, _plate

ST, PL = "A992", "A572-50"
E_CIV, E_TOPS, E_FLOOR, E_TOWER = (0, 0, -1800), (0, 0, 900), (0, 0, 1700), (0, 0, 2600)
YL, YR, TOS = W.YL, W.YR, W.TOS
ONE = Location()


# ================================================================ shop drawings: pieces and the bolts that join them
class Shop:
    """Steel pieces with their bolt holes. A joint drills every piece it passes through; pieces that come out alike are drawn once."""

    def __init__(self, s):
        self.s, self.p, self.b = s, {}, {}

    def piece(self, key, name, sig, make, loc=ONE, **kw):
        if key in self.p:
            raise ValueError(f"piece {key} exists")
        self.p[key] = dict(name=name, sig=sig, make=make, loc=loc, holes=[], kw=kw)
        return key

    def bolt(self, d, spots, grip, keys, *, grade="8.8", clear=None, explode=None, nut=True, L=None, washers=True):
        """Bolts with their heads at the given placements, through the listed pieces."""
        spots = list(spots)
        self.b.setdefault((d, round(grip, 1), grade, explode, nut, L, washers), []).extend(spots)
        for k in keys:
            self.p[k]["holes"] += [(q, clear or (clearance(d) if nut else d), grip) for q in spots]

    def drill(self, d, spots, depth, keys):
        for k in keys:
            self.p[k]["holes"] += [(q, d, depth) for q in spots]

    def flush(self):
        groups = {}
        for e in self.p.values():
            inv = e["loc"].inverse()
            hl = sorted((tuple((np.round(live.loc_matrix(inv * q)[:3, [2, 3]], 1) + 0.0).ravel().tolist()), d, round(g, 1)) for q, d, g in e["holes"])
            k = (e["name"], repr(e["sig"]), repr(hl), repr(sorted(e["kw"].items())))
            groups.setdefault(k, (e, inv, []))[2].append(e["loc"])
        for e, inv, locs in groups.values():
            shape = e["make"]()
            if e["holes"]:
                shape = cut(shape, *[Solid.make_cylinder(d / 2, g + 2).moved(inv * q * Location((0, 0, -g - 1))) for q, d, g in e["holes"]])
            self.s.add(e["name"], shape, locs, **e["kw"])
        for (d, grip, grade, explode, nut, ln, wash), q in self.b.items():
            sub = Tagged(self.s, explode)
            bolts(sub, d, q, grip=grip, grade=grade, nut=nut, L=ln, washers=wash)
        self.p.clear()
        self.b.clear()


class Tagged:
    """Standard hardware that moves with the parts it holds when the model is pulled apart."""
    names = {None: "", E_CIV: "-C", E_TOPS: "-U", E_FLOOR: "-F", E_TOWER: "-T"}

    def __init__(self, s, explode):
        self.s, self.e = s, explode

    def std(self, pn, name, make, locs, *, mat, explode=None, kind="std", note=""):
        pn += self.names[self.e]
        if pn in self.s.items:
            name = self.s.items[pn].name
        return self.s.std(pn, name, make, locs, mat=mat, explode=self.e, kind=kind, note=note)


def beam(dims, length, cope0=None, cope1=None):
    """W section along local Z, depth along local Y. cope: (length, top depth, bottom depth) cut from an end."""
    s = ibeam(dims, length)
    d, b = dims[0], dims[1]
    tools = []
    for z0, z1, c in ((-1, None, cope0), (None, length + 1, cope1)):
        if c:
            ln, top, bot = c
            a, e = (z0, ln) if z0 is not None else (length - ln, z1)
            if top:
                tools.append(box(-b, b, d / 2 - top, d / 2 + 1, a, e))
            if bot:
                tools.append(box(-b, b, -d / 2 - 1, -d / 2 + bot, a, e))
    return cut(s, *tools)


def x_beam(sh, key, name, dims, x0, x1, y, top, **kw):
    c = {k: kw.pop(k, None) for k in ("cope0", "cope1")}
    q, ln = along((x0, y, top - dims[0] / 2), (x1, y, top - dims[0] / 2))
    return sh.piece(key, name, (dims, round(ln, 2), tuple(c.values())), lambda: beam(dims, ln, **c), q, mat=ST, spec=f"AISC {W.SHAPE_NAME[dims]}, ASTM A992, blasted and painted", **kw)


def y_beam(sh, key, name, dims, y0, y1, x, top, **kw):
    c = {k: kw.pop(k, None) for k in ("cope0", "cope1")}
    q, ln = along((x, y0, top - dims[0] / 2), (x, y1, top - dims[0] / 2))
    return sh.piece(key, name, (dims, round(ln, 2), tuple(c.values())), lambda: beam(dims, ln, **c), q, mat=ST, spec=f"AISC {W.SHAPE_NAME[dims]}, ASTM A992, blasted and painted", **kw)


def column(sh, key, name, dims, x, y, z0, z1, **kw):
    q, ln = along((x, y, z0), (x, y, z1), up=(0, 1, 0))
    return sh.piece(key, name, (dims, round(ln, 2)), lambda: beam(dims, ln), q, mat=ST, spec=f"AISC {W.SHAPE_NAME[dims]}, ASTM A992, blasted and painted", **kw)


def plate(sh, key, name, sig, make, loc=ONE, **kw):
    kw.setdefault("mat", PL)
    return sh.piece(key, name, sig, make, loc, **kw)


def web_stiffeners(b: Bin, dims, spots, name="Web stiffener", explode=(0, 0, 0), t=10.0):
    """Pairs of full depth stiffeners. spots are placements at the beam's centre line, local X along the beam, local Z up."""
    d, bf, tf, tw, k = dims
    for sg in (-1, 1):
        u0, u1 = sorted((sg * tw / 2, sg * (bf / 2 - 6)))
        for q in spots:
            b.put(name, (dims, sg, t), lambda: wall_y(-t / 2, t, snip(u0, u1, -d / 2 + tf, d / 2 - tf, 20, "rl rh" if sg < 0 else "ll lh")), q, mat=PL, explode=explode)


# ================================================================ foundation
def anchor_layout():
    """Every bolt cast into the block: (x, y, kind)."""
    sk = [(x, D.ANCHOR_Y[g]) for g in (1, 4) for x in D.ANCHOR_A + D.ANCHOR_B]
    col = [(x + a, y + c) for x, y in W.COL_IN + W.COL_ST for a, c in W.foot_of(x)[1]]
    gd = [(x + a, y + c) for x, y in D.GUIDES for a in (-85, 85) for c in (-95, 95)]
    return sk, col, gd


SLEEVE = (110.0, 3.0, 350.0)
Z_SK = (-850.0, 470.0)                         # skid anchor bolt, bottom and top
Z_CB = (-480.0, 116.0)                         # column anchor bolt


def drilled(d, h):
    """Hole for a bar of diameter d in concrete, drawn six sided to keep the mesh light. Rises h from z = 0."""
    r = d / 2 / math.cos(math.radians(30))
    return extrude_poly([(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)], h)


def anchor_tools():
    """Everything that takes the place of concrete around the cast-in bolts."""
    sk, col, gd = anchor_layout()
    od, t, dep = SLEEVE
    a = fuse(rod(od, dep + 1).moved(at(0, 0, -dep)), drilled(42, 600).moved(at(0, 0, -880)), box(-80, 80, -80, 80, -830, -800), box(-38, 38, -38, 38, -800, -765), box(-38, 38, -38, 38, -865, -830))
    c = fuse(drilled(24, 490).moved(at(0, 0, -485)), box(-40, 40, -40, 40, -460, -444), box(-21, 21, -21, 21, -482, -460))
    return [a.moved(at(x, y)) for x, y in sk] + [c.moved(at(x, y)) for x, y in col] + [drilled(20, 301).moved(at(x, y, -300)) for x, y in gd]


def rebar_lines(others):
    """Bar positions of the top and bottom mats, moved aside where an anchor bolt or sleeve is in the way."""
    (x0, x1), (y0, y1), (z0, _) = W.BLOCK
    sk, col, gd = anchor_layout()
    r, cov = 10.0, 75.0

    def spread(a, b, axis):
        n = round((b - a) / 200.0)
        out = []
        for i in range(n + 1):
            p = a + (b - a) * i / n
            for q in sorted(range(-100, 101, 5), key=abs):
                v = p + q
                if a <= v <= b and all(abs(v - s[axis]) > 70 for s in sk) and all(abs(v - s[axis]) > 56 for s in col) and all(abs(v - s[axis]) > 22 for s in gd) \
                        and all(abs(v - s[axis]) > 12 + s[3] / 2 for s in others):
                    out.append(v)
                    break
            else:
                out.append(None)
        return sorted({round(v, 1) for v in out if v is not None})
    ys = spread(y0 + cov + r + 25, y1 - cov - r - 25, 1)
    xs = spread(x0 + cov + r + 25, x1 - cov - r - 25, 0)
    return xs, ys


@memo
def concrete_block(bl, xs, ys, up, others, sizes, recipe):
    """sizes and recipe only make the cache notice when a bolt, a sleeve or the way a hole is cut changes."""
    (x0, x1), (y0, y1), (z0, z1) = bl
    s = box(x0, x1, y0, y1, z0, z1)
    cut_out = anchor_tools()
    cut_out += [box(D.X_FIX - 70, D.X_FIX + 70, y - 180, y + 180, -65, 1) for y in FIX_Y]
    cut_out += rebar_voids(bl, xs, ys, up)
    cut_out += [drilled(d, 1 - z).moved(at(x, y, z)) for x, y, z, d in others]
    y, z, d = W.EARTH_SLEEVE
    cut_out.append(rod(d, x1 - x0 + 2).moved(frame((x0 - 1, y, z), (1, 0, 0))))
    return cut(s, *cut_out)


def _recipe(*fns):
    return hashlib.sha1("".join(inspect.getsource(f) for f in fns).encode()).hexdigest()[:12]


FIX_Y = tuple(D.ANCHOR_Y[g] - sg * 40.0 for g, sg in ((1, -1), (4, 1)))       # middle of the fixed point sole plates


def upright_bars(bl, xs, ys, others):
    """Upright 16 mm bars that tie the two mats together: about every 400 mm round the edge, and every 1.2 m inside to carry the top mat."""
    (x0, x1), (y0, y1), _ = bl
    mid = lambda v: [(a + b) / 2 for a, b in zip(v[:-1], v[1:]) if b - a > 60]
    mx, my = mid(xs), mid(ys)
    e = 75.0 + 8.0
    q = [(x, y) for x in mx[::2] for y in (y0 + e, y1 - e)] + [(x, y) for y in my[::2] for x in (x0 + e, x1 - e)] + [(x, y) for x in mx[3:-3:6] for y in my[3:-3:6]]
    sk, col, gd = anchor_layout()
    solid = [(a, c, 95.0) for a, c in sk] + [(a, c, 42.0) for a, c in col] + [(a, c, 22.0) for a, c in gd] + [(a[0], a[1], a[3]) for a in others]
    ye = W.EARTH_SLEEVE[0]
    keep = [(x, y) for x, y in q if all(math.hypot(x - a, y - c) > r + 12 for a, c, r in solid) and abs(y - ye) > 32 and not any(abs(x - D.X_FIX) < 82 and abs(y - f) < 192 for f in FIX_Y)]
    return sorted({(round(x, 1), round(y, 1)) for x, y in keep})


def rebar_voids(bl, xs, ys, up=()):
    """Six sided holes for the bars, flat side up, which keeps the block light to draw."""
    (x0, x1), (y0, y1), (z0, z1) = bl
    c, r = 75.0, 10.0 / math.cos(math.radians(30))
    ring = [(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)]
    px, py = extrude_poly(ring, x1 - x0 - 2 * c), extrude_poly(ring, y1 - y0 - 2 * c)
    zt, zb = z1 - c - 10, z0 + c + 10
    pz = extrude_poly([(0.8 * a, 0.8 * b) for a, b in ring], z1 - z0 - 2 * c)
    return [pz.moved(at(x, y, z0 + c)) for x, y in up] + [px.moved(frame((x0 + c, y, z), (1, 0, 0))) for y in ys for z in (zt - 21, zb + 21)] + [py.moved(frame((x, y0 + c, z), (0, 1, 0))) for x in xs for z in (zt, zb)]


def foundation(s: Sub, sh: Shop, b: Bin):
    (x0, x1), (y0, y1), (z0, z1) = W.BLOCK
    others = tuple(q for q in foreign_anchors() if x0 < q[0] < x1 and y0 < q[1] < y1)
    xs, ys = rebar_lines(others)
    up = upright_bars(W.BLOCK, xs, ys, others)
    s.add("Foundation block, reinforced concrete", concrete_block(W.BLOCK, tuple(xs), tuple(ys), tuple(up), others, (SLEEVE, Z_SK, Z_CB, D.GUIDES, D.ANCHOR_A + D.ANCHOR_B, tuple(W.COL_IN), D.X_FIX, FIX_Y, W.EARTH_SLEEVE), _recipe(rebar_voids, anchor_tools, anchor_layout, drilled)), mat="CONCRETE", cover=True, explode=E_CIV, tol=2.0,
          note="114 cubic metres in one pour, on compacted gravel. More than three times the weight of the turning machines, so their vibration has little to move.")
    c = 75.0
    zt, zb = z1 - c - 10, z0 + c + 10
    kw = dict(mat="A36", kind="make", spec="Reinforcing bar 20 mm, ASTM A615 Grade 60", explode=E_CIV, finish="steel")
    s.add("Reinforcing bar, lengthwise", rod(20, x1 - x0 - 2 * c), [frame((x0 + c, y, z), (1, 0, 0)) for y in ys for z in (zt - 21, zb + 21)], **kw, note="Top and bottom mats at about 200 mm, moved aside where an anchor bolt passes.")
    s.add("Reinforcing bar, crosswise", rod(20, y1 - y0 - 2 * c), [frame((x, y0 + c, z), (0, 1, 0)) for x in xs for z in (zt, zb)], **kw)
    s.add("Reinforcing bar, upright", rod(16, z1 - z0 - 2 * c), [at(x, y, z0 + c) for x, y in up], mat="A36", spec="Reinforcing bar 16 mm, ASTM A615 Grade 60", explode=E_CIV, finish="steel",
          note="Ties the two mats together round the edge, and holds the top mat up while the concrete is poured.")
    y, z, d = W.EARTH_SLEEVE
    s.add("Earth conductor sleeve", tube(d, d - 6, x1 - x0), frame((x0, y, z), (1, 0, 0)), mat="RUBBER", kind="buy", explode=E_CIV, spec="PVC conduit, cast in", note="Lets the site's buried earth conductor pass through the block.")
    # a soft joint round it, so vibration cannot pass into the slab
    h0, h1 = -W.SLAB_T, 0.0
    j = W.JOINT
    s.add("Isolation joint filler", flat(h0, h1 - h0 - 12, rect(x0 - j, x1 + j, y0 - j, y1 + j), [("p", rect(x0, x1, y0, y1))]), mat="RUBBER", explode=E_CIV, spec="Fibre joint filler, ASTM D1751",
          note="25 mm gap all round the block, so machine vibration stays out of the slab.")
    s.add("Isolation joint sealant", flat(-12, 12, rect(x0 - j, x1 + j, y0 - j, y1 + j), [("p", rect(x0, x1, y0, y1))]), mat="RUBBER", explode=E_CIV, spec="Polyurethane sealant, ASTM C920")


def hollow(solid, boxes):
    """The solid with closed box shaped cavities in it. Much quicker than cutting them one by one."""
    b = BRepBuilderAPI_MakeSolid(TopoDS.Shell(solid.shells()[0].wrapped))
    for q in boxes:
        b.Add(TopoDS.Shell(q.shells()[0].wrapped.Reversed()))
    return Solid(b.Solid())


DOWEL = (20.0, 450.0, 300.0)                   # smooth dowels across the slab joints: diameter, length, spacing
Z_DOWEL = -125.0
Z_BARS = dict(x=(-56.0, -169.0), y=(-69.0, -156.0))      # middle of the bars that run along X and along Y, top and bottom face


def in_line(a, b, step, taken, reach):
    """Positions from a to b no more than step apart, each moved aside by up to half a step where something is taken: [(place, radius)]."""
    n = max(1, math.ceil((b - a) / step - 1e-6))
    out = []
    for i in range(n + 1):
        p0 = a + (b - a) * i / n
        for q in sorted(range(-int(step / 2), int(step / 2) + 1, 5), key=abs):
            v = p0 + q
            if a - 1 <= v <= b + 1 and all(abs(v - t) > r + reach for t, r in taken) and (not out or v - out[-1] > 2 * reach):
                out.append(v)
                break
        else:
            print(f"  slab bar or dowel left out at {p0:.0f}: an anchor group is in the way")
    return out


@memo
def slab_panel(x0, x1, y0, y1, h, sides, dowels, anchors, bars, recipe):
    """One panel. sides: shared edges as (axis, position, from, to). dowels: (axis, joint position, place along the joint).
    anchors: (x, y, bottom, diameter). bars: (axis, place, z, from, to). recipe only makes the cache notice a change of method."""
    tools = []
    for ax, v, lo, hi in sides:                                         # half of the 6 mm saw cut
        b = (v - 3, v + 3, lo - 1, hi + 1, -60, 1)
        tools.append(box(*b) if ax == "x" else box(b[2], b[3], b[0], b[1], b[4], b[5]))
    r = DOWEL[0] / 2
    for ax, v, q in dowels:
        c = (v - DOWEL[1] / 2 - 1, v + DOWEL[1] / 2 + 1, q - r, q + r)
        tools.append(box(*(c if ax == "x" else (c[2], c[3], c[0], c[1])), Z_DOWEL - r, Z_DOWEL + r))
    tools += [drilled(d, 1 - z).moved(at(x, y, z)) for x, y, z, d in anchors]
    slab = cut(box(x0, x1, y0, y1, -h, 0), *tools)
    r = W.SLAB_BAR[0] / 2
    return hollow(slab, [box(*((a, b, q - r, q + r) if ax == "x" else (q - r, q + r, a, b)), z - r, z + r) for ax, q, z, a, b in bars])


def yard_slab(s: Sub):
    """The slab comes last, when every post and ladder has said where its anchors go."""
    d_bar, step = W.SLAB_BAR
    spots = [(x, y, z) for (x, y), z in ANCHORED]
    holes_ = [(round(x, 1), round(y, 1), -125.0, 16.0) for x, y, _ in spots] + foreign_anchors()
    joints = W.panel_joints()
    far = min((min(abs((x if ax == "x" else y) - v) for ax, v, lo, hi in joints if lo < (y if ax == "x" else x) < hi) if any(lo < (y if ax == "x" else x) < hi for ax, v, lo, hi in joints) else 1e9, x, y) for x, y, *_ in holes_)
    print(f"  slab: {len(holes_)} anchors, the closest to a joint is {far[0]:.0f} mm away at X {far[1]:.0f}, Y {far[2]:.0f}")
    dowels = []
    for ax, v, lo, hi in joints:
        near = [((y if ax == "x" else x), d / 2) for x, y, z, d in holes_ if abs((x if ax == "x" else y) - v) < DOWEL[1] / 2 + 15 and z < Z_DOWEL + DOWEL[0] / 2 + 3]
        dowels += [(ax, v, round(q, 1)) for q in in_line(lo + 150, hi - 150, DOWEL[2], near, DOWEL[0] / 2 + 5)]
    rods = {}
    for x0, x1, y0, y1 in W.PANELS:
        inside = tuple(sorted(q for q in holes_ if x0 < q[0] < x1 and y0 < q[1] < y1))
        bars = []
        for ax, (a, b), (c, d) in (("x", (x0, x1), (y0, y1)), ("y", (y0, y1), (x0, x1))):
            for k, z in enumerate(Z_BARS[ax]):
                near = [((q[1] if ax == "x" else q[0]), q[3] / 2) for q in inside if q[2] < z + d_bar / 2 + 3]
                for p_ in in_line(c + 60, d - 60, step, near, d_bar / 2 + 4):
                    bars.append((ax, round(p_, 1), z, a + 50, b - 50))
        for ax, p_, z, a, b in bars:
            rods.setdefault(round(b - a), []).append(frame((a, p_, z), (1, 0, 0)) if ax == "x" else frame((p_, a, z), (0, 1, 0)))
        sides = tuple(q for q in joints if (q[1] in (x0, x1) and q[2] >= y0 and q[3] <= y1 if q[0] == "x" else q[1] in (y0, y1) and q[2] >= x0 and q[3] <= x1))
        mine = tuple(q for q in dowels if (q[1] in (x0, x1) and y0 < q[2] < y1 if q[0] == "x" else q[1] in (y0, y1) and x0 < q[2] < x1))
        s.add("Yard slab panel, 250 mm", slab_panel(x0, x1, y0, y1, W.SLAB_T, sides, mine, inside, tuple(bars), _recipe(slab_panel.__wrapped__, hollow, drilled)), mat="CONCRETE", explode=E_CIV, tol=2.0,
              note="Carries the oil, fuel, water and electrical modules, and the trolley that takes the engine away. Joints run between the modules, never under one.")
    for ln, q in sorted(rods.items()):
        s.add(f"Slab reinforcing bar 12 mm x {ln}", rod(d_bar, ln), q, mat="A36", kind="make", explode=E_CIV, finish="steel", spec="Reinforcing bar 12 mm, ASTM A615 Grade 60",
              note="Both faces, both ways, at about 180 mm. Stops short of the joints and steps aside for anchors.")
    s.add("Slab joint dowel 20 x 450", rod(DOWEL[0], DOWEL[1]), [frame((v - DOWEL[1] / 2, q, Z_DOWEL), (1, 0, 0)) if ax == "x" else frame((q, v - DOWEL[1] / 2, Z_DOWEL), (0, 1, 0)) for ax, v, q in dowels], mat="A36", kind="buy", explode=E_CIV, finish="steel",
          spec="Smooth steel, ASTM A36, greased on one half", note="Lets the panels shrink apart but keeps them level when a wheel crosses the joint.")
    for ln in sorted({round(hi - lo) for _, _, lo, hi in joints}):
        s.add(f"Slab joint sealant, {ln} long", box(0, ln, -3, 3, -14, -2), [frame((v, lo, 0), (0, 0, 1), (0, 1, 0)) if ax == "x" else at(lo, v) for ax, v, lo, hi in joints if round(hi - lo) == ln], mat="RUBBER", explode=E_CIV, spec="Polyurethane sealant, ASTM C920")
    s.add("Bonded anchor M16 x 200", stud(16, 200), [at(x, y, -125) for x, y, _ in spots], mat="8.8", kind="std", note="Set in resin in a drilled hole.")
    s.add("Washer M16, bonded anchor", washer(16), [at(x, y, z) for x, y, z in spots], mat="8.8", kind="std")
    s.add("Hex nut M16, bonded anchor", hex_nut(16), [at(x, y, z + 3) for x, y, z in spots], mat="8.8", kind="std")


def foreign_anchors():
    """Anchors that other subsystems have drawn into the slab: (x, y, bottom, diameter), read from their finished parts."""
    out = []
    for f in sorted(BUILD.glob("*/items.json")):
        if f.parent.name in ("structure", "baseplate") or f.parent.name.startswith("_"):
            continue
        try:
            items = json.loads(f.read_text(encoding="utf-8"))["items"]
        except (OSError, ValueError):
            continue                                               # that subsystem is being rebuilt just now
        for i in items:
            if "anchor" not in i["name"].lower():
                continue
            try:
                b = import_brep(f.parent / f"{i['pn']}.brep").bounding_box()
            except (OSError, ValueError):
                continue
            for m in np.array(i["matrices"]):
                c = np.array(np.meshgrid([b.min.X, b.max.X], [b.min.Y, b.max.Y], [b.min.Z, b.max.Z])).reshape(3, -1)
                q = m[:3, :3] @ c + m[:3, 3:4]
                lo, hi = q.min(1), q.max(1)
                if lo[2] < -5 and hi[0] - lo[0] < 60:
                    out.append((round(float(lo[0] + hi[0]) / 2, 1), round(float(lo[1] + hi[1]) / 2, 1), round(float(lo[2]), 1), round(float(hi[0] - lo[0]), 2)))
    return out


ANCHORED = []                                  # ((x, y), top of the plate) for every bonded anchor in the slab


def shoulder_pad(x0, x1, y0, y1, h, foot=25.0, holes_=()):
    """Grout pad with sloping sides."""
    top, bot = rect(x0, x1, y0, y1), rect(x0 - foot, x1 + foot, y0 - foot, y1 + foot)
    lo = Wire.make_polygon([(a, c, 0) for a, c in bot], close=True)
    hi = Wire.make_polygon([(a, c, h) for a, c in top], close=True)
    p = Solid.loft([lo, hi], True)
    return cut(p, *[rod(d, h + 2).moved(at(a, c, -1)) for a, c, d in holes_])


def skid_seats(s: Sub):
    """Grout, sleeves and anchor bolts under the baseplate."""
    kw = dict(mat="GROUT", explode=E_CIV)
    for g, sg in ((1, -1), (4, 1)):
        ya = D.ANCHOR_Y[g]
        yc = ya - sg * 40.0
        for hand, (u0, u1) in ((1, (-150, 230)), (-1, (-230, 150))):
            s.add(f"Epoxy grout pad, {'left' if g == 1 else 'right'} side", shoulder_pad(u0, u1, *SOLE_Y(sg), 25, 5, holes_=[(0, sg * 40.0, 104)]),
                  [at(x, yc) for x in D.ANCHOR_A + D.ANCHOR_B if D.jack_dx(x) * hand > 0], **kw, note="25 mm of epoxy grout beds each sole plate fully on the concrete.")
        s.add(f"Epoxy grout pad, fixed point, {'left' if g == 1 else 'right'}", cut(fuse(shoulder_pad(-150, 150, *SOLE_Y(sg), 25, 5), box(-70, 70, -180, 180, -65, 0)), box(-30, 30, -150, 150, -45, 26)),
              at(D.X_FIX, yc), **kw)
        s.add(f"Fixed point shear key, {'left' if g == 1 else 'right'}", box(-30, 30, -150, 150, -45, 25), at(D.X_FIX, yc), mat=PL, explode=E_CIV, note="Welded under the sole plate and grouted into a pocket. Holds the skid lengthwise at this one point.")
    s.add("Epoxy grout pad, inner", shoulder_pad(-150, 150, -140, 140, 25), [at(x, D.GIRDER[g][0]) for g, x in D.INNER], **kw)
    a, c = D.LEG_GROUT
    s.add("Epoxy grout pad, under a generator end leg", shoulder_pad(-a / 2, a / 2, -c / 2, c / 2, 25, 5), [at(x, D.GIRDER[g][0]) for g, x in D.LEGS], **kw)
    sk = anchor_layout()[0]
    od, t, dep = SLEEVE
    s.add("Anchor bolt sleeve", tube(od, od - 2 * t, dep), [at(x, y, -dep) for x, y in sk], mat="A36", explode=E_CIV, note="Leaves the top of the bolt free to bend 30 mm sideways when the skid is set down, and to stretch when tightened.")
    s.add("Anchor bolt M42 x 1320", stud(42, Z_SK[1] - Z_SK[0]), [at(x, y, Z_SK[0]) for x, y in sk], mat="8.8", explode=E_CIV, note="Thirty of these, each tightened to 300 kN, hold the skid through a generator short circuit.")
    s.add("Anchor plate 160 x 160 x 30", flat(-830, 30, rect(-80, 80, -80, 80), [("c", 0, 0, 42)]), [at(x, y) for x, y in sk], mat=PL, explode=E_CIV)
    nut = hex_nut(42)
    s.add("Hex nut M42, cast in", nut, [at(x, y, -800) for x, y in sk] + [Location((x, y, -830), (180, 0, 0)) for x, y in sk], mat="8.8", kind="std", explode=E_CIV)
    s.add("Anchor bolt washer plate", flat(400, 20, rect(-60, 60, -45, 45), [("c", 0, 0, 44)]), [at(x, y) for x, y in sk], mat=PL, note="Bridges the slotted hole in the chair.")
    s.add("Hex nut M42", nut, [at(x, y, 420) for x, y in sk], mat="8.8", kind="std")
    # guide keys under both ends
    gd = anchor_layout()[2]
    a = [(u, v) for u in (-85, 85) for v in (-95, 95)]
    s.add("Guide key sole plate", flat(25, 25, rect(-115, 115, -130, 130), [("c", u, v, 20) for u, v in a]), [at(x, y) for x, y in D.GUIDES], mat=PL,
          note="Grouted last, with the finished skid sitting in line, so the key ends up exactly where the slot is.")
    s.add("Guide key", box(-KEY[0] / 2, KEY[0] / 2, -KEY[1] / 2, KEY[1] / 2, 50, 95), [at(x, y) for x, y in D.GUIDES], mat="42CrMo4", note="Stands up into the slotted guide plate of the skid with 0.2 mm clearance each side.")
    s.add("Guide key grout pad", shoulder_pad(-115, 115, -130, 130, 25, holes_=[(u, v, 20) for u, v in a]), [at(x, y) for x, y in D.GUIDES], **kw)
    s.add("Guide key anchor rod M20 x 348", stud(20, 348), [at(x, y, -300) for x, y in gd], mat="8.8", explode=E_CIV, note="Set in resin and plug welded flush with the plate, because the skid leaves no room above it for a nut.")


# ================================================================ lower steel
def column_feet(s: Sub, sh: Shop):
    cols = W.COL_IN + W.COL_ST
    col = anchor_layout()[1]
    for narrow in (False, True):
        mine = [(x, y) for x, y in cols if (x == W.X_F) == narrow]
        (a0, a1, b0, b1), sp = W.foot_of(mine[0][0])
        s.add("Column grout pad" + (", front stack columns" if narrow else ""), shoulder_pad(a0, a1, b0, b1, W.GROUT_T, 4 if narrow else 30, holes_=[(a, c, 24) for a, c in sp]), [at(x, y) for x, y in mine], mat="GROUT", explode=E_CIV)
        for x, y in mine:
            plate(sh, f"foot {x} {y}", f"Column base plate {a1 - a0:.0f} x {b1 - b0:.0f} x 30", narrow, lambda q=(a0, a1, b0, b1), sp=sp: flat(0, W.BASE_T, rect(*q), [("c", a, c, 28) for a, c in sp]), at(x, y, W.GROUT_T),
                  note="Kept narrow so that nothing stands in the way when the engine is rolled out." if narrow else "")
            column(sh, f"col {x} {y}", "Column", W.W10C, x, y, W.Z_FOOT, W.Z_COL, note="Stands over the thick foundation block, so the ducts above and the machines below move together.")
            plate(sh, f"cap {x} {y}", "Column cap plate", 0, lambda: flat(0, W.CAP, rect(-150, 150, -150, 150)), at(x, y, W.Z_COL))
    ln = Z_CB[1] - Z_CB[0]
    s.add(f"Anchor bolt M24 x {ln:.0f}", stud(24, ln), [at(x, y, Z_CB[0]) for x, y in col], mat="8.8", explode=E_CIV)
    zt = W.Z_FOOT
    s.add("Washer M24, anchor", washer(24), [at(x, y, zt) for x, y in col], mat="8.8", kind="std")
    s.add("Hex nut M24, anchor", hex_nut(24), [at(x, y, zt + 4) for x, y in col], mat="8.8", kind="std")
    s.add("Anchor plate 80 x 80 x 16", flat(-460, 16, rect(-40, 40, -40, 40), [("c", 0, 0, 24)]), [at(x, y) for x, y in col], mat=PL, explode=E_CIV)
    s.add("Hex nut M24, cast in", hex_nut(24), [Location((x, y, -460), (180, 0, 0)) for x, y in col], mat="8.8", kind="std", explode=E_CIV)


def portals(s: Sub, sh: Shop, b: Bin):
    dc, dp = W.W10C, W.W10B
    face = dc[0] / 2
    t = 20.0
    zt = W.Z_COL
    zb = zt - dp[0]
    rows = (zt - dp[2] - 42, zt - dp[2] - 42 - 75, zb + dp[2] + 42, zb - 38)
    for x in W.PORTALS:
        y0, y1 = YL + face + t, YR - face - t
        k = y_beam(sh, f"portal {x}", "Portal beam", dp, y0, y1, x, zt, note="Bolted rigidly to both columns, which makes the frame stiff against sideways wind.")
        for yc, sg in ((YL, 1), (YR, -1)):
            ye = yc + sg * face
            pl = plate(sh, f"portal end {x} {yc}", "Portal beam end plate", 0, lambda: wall_y(-10, 20, rect(-105, 105, zb - 75, zt)), Location(Plane(origin=(x, ye + sg * t / 2, 0), x_dir=(0, sg, 0), z_dir=(0, 0, 1))))
            sh.bolt(20, [frame((x + u, ye + sg * t, z), (0, sg, 0), (1, 0, 0)) for u in (-55, 55) for z in rows], t + dc[2], [pl, f"col {x} {yc}"])


def long_beams(s: Sub, sh: Shop, b: Bin):
    """The beams that lie on top of the portals, with their bearing plates, stiffeners and bolts."""
    d = W.W12
    zb = TOS - d[0]
    for i, (nm, y, x0, x1) in enumerate(W.LONG):
        kw = {}
        if nm == "stack seat beam":
            kw["cope0"] = (d[1] / 2 - 16.4 + 14, 31, 31)
        key = f"long {i}"
        lab = {"left inlet beam": "Filter house support beam, left", "right inlet beam": "Filter house support beam, right", "silencer beam": "Silencer support beam", "elbow beam": "Elbow support beam",
               "left stack beam": "Stack support beam, left", "right stack beam": "Stack support beam, right", "stack seat beam": "Stack seat beam"}[nm]
        x_beam(sh, key, lab, d, x0, x1, y, TOS, explode=E_TOPS, **kw)
        on_col = [x for x, yy in W.COL_IN + W.COL_ST if yy == y and x0 < x < x1]
        for x in on_col:                                                   # bolted down through the column cap
            sh.bolt(24, [at(x + u, y + v, zb + d[2]) for u in (-75, 75) for v in (-70, 70)], d[2] + W.CAP, [key, f"cap {x} {y}"], explode=E_TOPS)
        on_portal = [x for x in W.PORTALS if x0 < x < x1] if abs(y) < 1500 else []
        for x in on_portal:
            k = plate(sh, f"bear {x} {y}", "Bearing plate 200 x 200 x 20", 0, lambda: flat(0, W.CAP, rect(-100, 100, -100, 100)), at(x, y, W.Z_COL))
            sh.bolt(20, [at(x + u, y + v, zb + d[2]) for u in (-60, 60) for v in (-65, 65)], d[2] + W.CAP + W.W10B[2], [key, k, f"portal {x}"], explode=E_TOPS)
        web_stiffeners(b, d, [at(x, y, TOS - d[0] / 2) for x in on_col + on_portal], "Beam web stiffener", E_TOPS, 12.0)
    web_stiffeners(b, W.W10B, [Location((x, y, W.Z_COL - W.W10B[0] / 2), (0, 0, 90)) for x in W.PORTALS for nm, y, x0, x1 in W.LONG if abs(y) < 1500 and x0 < x < x1], "Portal beam web stiffener")


def tab(sh, key, name, h, reach, t, loc, **kw):
    """Shear tab standing out from a web. Local X is the direction it reaches, local Z up, plate from local y = 0 to t."""
    return plate(sh, key, name, (h, reach, t), lambda: wall_x(0, t, rect(0, reach, -h / 2, h / 2)), loc, **kw)


def cross_ties(s: Sub, sh: Shop, b: Bin):
    """Cross beams level with the long beams: the inlet end tie and the stack cross beam."""
    ln = {nm + str(y): f"long {i}" for i, (nm, y, *_) in enumerate(W.LONG)}
    tw = W.W12[3] / 2
    # end tie, W10x33, held by long tabs so its flanges stay whole
    d, x = W.W10B, W.X_TIE
    off = W.W12[1] / 2 + 12
    k = y_beam(sh, "end tie", "End tie beam", d, YL + off, YR - off, x, TOS, explode=E_TOPS, note="Joins the ends of the two long beams above the turbine room.")
    zc = TOS - d[0] / 2
    for yc, sg, host in ((YL, 1, ln[f"left inlet beam{YL}"]), (YR, -1, ln[f"right inlet beam{YR}"])):
        q = Location(Plane(origin=(x + (d[3] / 2 if sg > 0 else -d[3] / 2), yc + sg * tw, zc), x_dir=(0, sg, 0), z_dir=(0, 0, 1)))
        # local y of this frame points toward -X for sg > 0
        kt = tab(sh, f"tie tab {yc}", "Shear tab, end tie", 170, off + 85 - tw, 10, q * Location((0, -10, 0)), explode=E_TOPS)
        side = 1 if sg > 0 else -1
        sh.bolt(20, [frame((x + side * (d[3] / 2 + 10), yc + sg * (off + 45), zc + z), (side, 0, 0)) for z in (-45, 45)], 10 + d[3], [kt, k], explode=E_TOPS)
    for yb in (-1450.0, 1450.0):                                           # elbow beams end on the tie
        host = ln[f"elbow beam{yb}"]
        xe = x - d[3] / 2
        reach = W.X_TIE - 2447.0 + 85 - d[3] / 2
        q = Location(Plane(origin=(xe, yb + W.W12[3] / 2, zc), x_dir=(-1, 0, 0), z_dir=(0, 0, 1)))
        kt = tab(sh, f"elbow tab {yb}", "Shear tab, elbow beam", 170, reach, 10, q * Location((0, -10, 0)), explode=E_TOPS)
        sh.bolt(20, [frame((2447.0 - 45, yb + W.W12[3] / 2 + 10, zc + z), (0, 1, 0)) for z in (-45, 45)], 10 + W.W12[3], [kt, host], explode=E_TOPS)
    # stack cross beam, W12x53, coped both ends
    d, x = W.W12, W.X_TB
    gap = tw + 12
    cp = (d[1] / 2 - gap + 14, 31, 31)
    k = y_beam(sh, "stack cross", "Stack cross beam", d, YL + gap, YR - gap, x, TOS, cope0=cp, cope1=cp, explode=E_TOPS, note="Sits forward of the columns because the exhaust box fills the space between them.")
    zc = TOS - d[0] / 2
    zs = (-75, 0, 75)
    for yc, sg, host in ((YL, 1, ln[f"left stack beam{YL}"]), (YR, -1, ln[f"right stack beam{YR}"])):
        q = Location(Plane(origin=(x + sg * d[3] / 2, yc + sg * tw, zc), x_dir=(0, sg, 0), z_dir=(0, 0, 1)))
        kt = tab(sh, f"cross tab {yc}", "Shear tab, stack beams", 230, 110, 12, q * Location((0, -12, 0)), explode=E_TOPS)
        sh.bolt(20, [frame((x + sg * (d[3] / 2 + 12), yc + sg * (tw + 65), zc + z), (sg, 0, 0)) for z in zs], 12 + d[3], [kt, k], explode=E_TOPS)
    for yb in (-1450.0, 1450.0):
        host = ln[f"stack seat beam{yb}"]
        q = Location(Plane(origin=(x + d[3] / 2, yb - d[3] / 2, zc), x_dir=(1, 0, 0), z_dir=(0, 0, 1)))
        kt = tab(sh, f"seat tab {yb}", "Shear tab, stack beams", 230, 110, 12, q * Location((0, -12, 0)), explode=E_TOPS)
        sh.bolt(20, [frame((x + d[3] / 2 + 65, yb - d[3] / 2 - 12, zc + z), (0, -1, 0)) for z in zs], 12 + d[3], [kt, host], explode=E_TOPS)


# ================================================================ braces
def tube_brace(sh: Shop, key, name, size, p, q, trim_p, trim_q, normal, explode=(0, 0, 0)):
    """Square tube brace between work points p and q. trim: distance from the work point to the tube end. Knife plates 10 mm thick are
    welded into slots in the tube ends and bolted to gussets. normal is the direction square to the brace plane.
    Returns, for both ends, the knife plate and the middle of its bolt group."""
    a, t = W.HSS[size]
    p, q = np.array(p, float), np.array(q, float)
    ln = np.linalg.norm(q - p)
    u = (q - p) / ln
    lt = ln - trim_p - trim_q
    slot, tk, w, out = 130.0, 10.0, a - 2.5 * t, 135.0
    base = Location(Plane(origin=tuple(p + u * trim_p), x_dir=Vector(*normal), z_dir=tuple(u)))
    tb = lambda: cut(hss(a, a, t, lt), box(-tk / 2, tk / 2, -a, a, -1, slot), box(-tk / 2, tk / 2, -a, a, lt - slot, lt + 1))
    sh.piece(key, name, (size, round(lt, 1)), tb, base, mat="A500C", explode=explode, spec=f"HSS {a:.0f} x {a:.0f} x {t:.1f}, ASTM A500 Grade C, painted")
    ends = []
    for e, z0 in ((0, 0.0), (1, lt)):
        sg = 1 if e == 0 else -1
        z_a, z_b = sorted((z0 + sg * slot, z0 - sg * out))
        k = plate(sh, f"{key} knife {e}", "Brace knife plate", (size, "k"), lambda w=w: wall_y(-tk / 2, tk, rect(-w / 2, w / 2, -(slot + out) / 2, (slot + out) / 2)), base * Location((0, 0, (z_a + z_b) / 2)), explode=explode)
        ends.append((k, base * Location((0, 0, z0 - sg * 75.0))))
    return ends


def corner_gusset(sh, key, name, corner, h, v, work, tip, n, end, explode=None, hw=55.0, t=10.0, snip_h=0.0):
    """Gusset filling the corner between an upright and a level face. corner: where the faces meet, h and v: unit directions along the
    level face and along the upright, work: a point on the brace line, tip: distance from it to the gusset's far edge.
    The plate lies against the +n side of the knife plate, and the four brace bolts go in with it."""
    c, h, v, w, n = (np.array(q, float) for q in (corner, h, v, work, n))
    k, mid = end
    u = np.array([*(mid.position - Vector(*w))])
    u = u / np.linalg.norm(u)
    a, b = float(u @ h), float(u @ v)
    T = w + u * tip - c
    x, y = float(T @ h), float(T @ v)
    pts = [(snip_h, 0.0), (x + hw * b, 0.0), (x + hw * b, y - hw * a), (x - hw * b, y + hw * a), (0.0, y + hw * a), (0.0, snip_h)] if snip_h else \
          [(0.0, 0.0), (x + hw * b, 0.0), (x + hw * b, y - hw * a), (x - hw * b, y + hw * a), (0.0, y + hw * a)]
    z = np.cross(h, v)
    sg = 1.0 if z @ n > 0 else -1.0                                # local z runs along or against n
    o = c + n * (5.0 if sg > 0 else 5.0 + t)
    q = Location(Plane(origin=tuple(o), x_dir=tuple(h), z_dir=tuple(z)))
    kw = {} if explode is None else dict(explode=explode)
    g = plate(sh, key, name, tuple((round(i, 1), round(j, 1)) for i, j in pts), lambda: _plate(Plane.XY, t, pts, ()), q, **kw)
    side = np.cross(n, u)
    spots = [frame(tuple(np.array([*mid.position]) + n * (5.0 + t) + side * i + u * j), tuple(n)) for i in (-21, 21) for j in (-28, 28)]
    sh.bolt(16, spots, 10.0 + t, [k, g], explode=explode)
    return g


def braces_lower(s: Sub, sh: Shop):
    """Diagonals in the planes of the two column rows, knee braces on the left, and the chevron behind the exhaust."""
    dc = W.W10C
    w0, f0 = dc[3] / 2, dc[0] / 2
    zf, zc = W.Z_FOOT, W.Z_COL
    X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
    neg = lambda q: tuple(-c for c in q)
    # ---- from the foot of one column to the head of the next, against the column webs
    for nm, size, xa, xb, y in [("Inlet diagonal brace", "HSS89", 600.0, 2650.0, YR)] + [("Stack diagonal brace", "HSS102", W.X_F, 7400.0, y) for y in (YL, YR)]:
        p, q = (xa, y, zf + 130.0), (xb, y, zc - 130.0)
        e = tube_brace(sh, f"{nm} {y}", nm, size, p, q, 480.0, 480.0, Y)
        corner_gusset(sh, f"{nm} {y} g0", "Brace gusset, column foot", (xa + w0, y, zf), X, Z, p, 460.0, Y, e[0])
        corner_gusset(sh, f"{nm} {y} g1", "Brace gusset, column head", (xb - w0, y, zc), neg(X), neg(Z), q, 460.0, Y, e[1])
    # ---- knees on the left row, column web to the underside of the long beam
    zu = TOS - W.W12[0]
    host = next(f"long {i}" for i, v in enumerate(W.LONG) if v[0] == "left inlet beam")
    for x, sg in ((-6500.0, 1), (-2400.0, -1), (-2400.0, 1), (600.0, -1)):
        p, q = (x, YL, W.KNEE_Z), (x + sg * W.KNEE_X, YL, zu - 12.0)
        hx = (sg, 0, 0)
        e = tube_brace(sh, f"knee {x} {sg}", "Knee brace", "HSS76", p, q, 330.0, 330.0, Y)
        corner_gusset(sh, f"knee {x} {sg} g0", "Knee brace gusset, column", (x + sg * w0, YL, W.KNEE_Z - 60.0), hx, Z, p, 310.0, Y, e[0], hw=48.0)
        corner_gusset(sh, f"knee {x} {sg} g1", "Knee brace gusset, beam", (q[0] + sg * 60.0, YL, zu - 12.0), neg(hx), neg(Z), q, 310.0, Y, e[1], hw=48.0)
        c = q[0] - sg * 85.0
        f = plate(sh, f"knee {x} {sg} f", "Knee brace seat plate", 0, lambda: flat(-12, 12, rect(-160, 160, -80, 80)), at(c, YL, zu))
        sh.bolt(16, [at(c + a, YL + b, zu + W.W12[2]) for a in (-130, 130) for b in (-55, 55)], W.W12[2] + 12, [f, host])
    # ---- chevron behind the exhaust box, in the plane of the last portal
    x, ym, zp = 7400.0, (YL + YR) / 2, zc - W.W10B[0]
    tops = []
    for yc, sg in ((YL, 1), (YR, -1)):
        hy = (0, sg, 0)
        p, q = (x, yc + sg * 60.0, zf + 60.0), (x, ym - sg * 60.0, zp - 40.0)
        e = tube_brace(sh, f"chevron {yc}", "Rear chevron brace", "HSS102", p, q, 520.0, 420.0, X)
        corner_gusset(sh, f"chevron {yc} g0", "Rear brace gusset, column foot", (x, yc + sg * f0, zf), hy, Z, p, 500.0, X, e[0])
        tops.append((e[1], q))
    (k0, m0), (k1, m1) = (t[0] for t in tops)
    a = np.array([*(Vector(*tops[0][1]) - m0.position)])
    u = a / np.linalg.norm(a)                                      # one plate takes both braces
    tip = np.array(tops[0][1]) - u * 400.0
    pts = [(-330.0, 0.0), (330.0, 0.0)]
    ay, az = tip[1] - ym, tip[2] - zp
    l1, l2 = (ay - 55 * u[2], az + 55 * u[1]), (ay + 55 * u[2], az - 55 * u[1])
    pts = [(-330.0, 0.0), l1, l2, (-l2[0], l2[1]), (-l1[0], l1[1]), (330.0, 0.0)]
    g = plate(sh, "chevron top", "Rear brace gusset, beam", 0, lambda: _plate(Plane.XY, 10, pts, ()), Location(Plane(origin=(x + 5.0, ym, zp), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    for (k, m), sgn in ((tops[0][0], 1), (tops[1][0], -1)):
        uu = np.array([0, sgn * u[1], u[2]])
        side = np.cross((1, 0, 0), uu)
        sh.bolt(16, [frame(tuple(np.array([*m.position]) + np.array([15.0, 0, 0]) + side * i + uu * j), (1, 0, 0)) for i in (-21, 21) for j in (-28, 28)], 20.0, [k, g])


# ================================================================ seats for the equipment above
def seats(s: Sub, sh: Shop, b: Bin):
    ln = {nm + str(y): f"long {i}" for i, (nm, y, *_) in enumerate(W.LONG)}
    tf = W.W12[2]
    # clips that hold the filter house beams down. Its flanges are 165 wide and 10.2 thick; these beams are 254 wide, so nothing has to be drilled in the house.
    xs = [-6560.0, -6330.0, -5400.0, -5100.0, -4300.0, -4000.0, -3130.0, -2830.0, -2100.0, -1700.0]       # clear of the floor beams that cross the house beams
    spots = [(x, y, sg) for x in xs for y in (YL, YR) for sg in (-1, 1)]
    s.add("Filter house hold-down clip", clip(), [Location((x, y + sg * 100.0, TOS), (0, 0, 0 if sg > 0 else 180)) for x, y, sg in spots], mat=PL, explode=E_TOPS,
          note="Grips the edge of the filter house beam. No holes are needed in the house, and it can still slide a little along the steel when the sun warms it.")
    for y in (YL, YR):
        k = ln[("left" if y == YL else "right") + f" inlet beam{y}"]
        sh.bolt(16, [at(x, yy + sg * 100.0, TOS + 22) for x, yy, sg in spots if yy == y], 22 + tf, [k], explode=E_TOPS)
    # elbow brackets: a shelf under the side stiffener of the elbow at Z 4146
    zs = 4146.0
    for yb in (-1450.0, 1450.0):
        sg = 1 if yb < 0 else -1
        for x in W.ELBOW_X:
            q = Location((x, yb, 0), (0, 0, 0 if sg > 0 else 180))
            y0, y1 = W.W12[3] / 2, 190.0
            b.put("Elbow bracket shelf", 0, lambda: flat(zs - 12, 12, rect(-75, 75, y0, y1)), q, mat=PL, explode=E_TOPS,
                  note="Carries the intake elbow by its side stiffener. Without it the elbow would hang from the silencer flange and lift the silencer off its front feet.")
            b.put("Elbow bracket rib", 0, lambda: wall_y(-5, 10, [(y0, zs - 12), (y0, TOS - W.W12[0] + tf + 12), (y0 + 12, TOS - W.W12[0] + tf), (W.W12[1] / 2 - 6, TOS - W.W12[0] + tf), (y1 - 5, zs - 24), (y1 - 5, zs - 12)]), q, mat=PL, explode=E_TOPS)
    # stack seats: a slide plate on top of the seat beam, web stiffened below
    for x, y in W.STACK_SEATS:
        k = plate(sh, f"seat {x} {y}", "Stack seat plate", 0, lambda: flat(0, 17, rect(-110, 110, -110, 110)), at(x, y, TOS), explode=E_TOPS,
                  note="The stack stands here on four feet at Z 4370. Slotted holes in its feet let it grow with heat.")
        s_ = (x, y)
        b.put("Stack seat slide sheet", 0, lambda: flat(0, 3, rect(-90, 90, -90, 90), [("c", u, v, 24) for u in (-70, 70) for v in (-70, 70)]), at(x, y, TOS + 17), mat="GRAPHITE", explode=E_TOPS)
        sh.drill(22, [at(x + u, y + v, TOS + 17) for u in (-70, 70) for v in (-70, 70)], 17 + tf, [k, ln[f"stack seat beam{y}"]])
    web_stiffeners(b, W.W12, [at(x + q, y, TOS - W.W12[0] / 2) for x, y in W.STACK_SEATS for q in (-28, 28)], "Beam web stiffener", E_TOPS, 12.0)


def clip():
    """Clamp for a 10.2 mm flange edge: plate with a heel."""
    p = [(-17.5, 10.4), (-17.5, 22.0), (27.0, 22.0), (27.0, 0.0), (-9.0, 0.0), (-9.0, 10.4)]
    return holes(wall_y(-30, 60, p[::-1]), [at(0, 0, 22)], 17.5)


# ================================================================ handrails
POST, RAIL, MID, TOE = (48.3, 3.7), 1070.0, 535.0, (100.0, 6.0)
GR_SPEC = "ASTM A1011 bar grating, galvanised (bearing bars 30 x 5 at 30)"
RAIL_SPEC = "Steel pipe NPS 1.5 schedule 40, ASTM A53, galvanised"


def _unit(a, b):
    v = np.array(b, float) - np.array(a, float)
    return v / np.linalg.norm(v)


def railing(s: Sub, sh: Shop, b: Bin, tag, path, z, posts, foot, inside, explode, name="Platform"):
    """Handrail along a level path of (x, y) points at floor height z: posts, top rail, middle rail and toe board.
    posts: positions as (leg number, distance along the leg). foot: ("top", height of the steel) for posts standing on a flange, or
    ("side", height) for posts bolted to the face of a channel whose top is at that height. inside: +1 if the floor lies to the left of the path."""
    r = POST[0] / 2
    legs = [(np.array(p, float), np.array(q, float)) for p, q in zip(path[:-1], path[1:])]
    where = []
    for leg, d in posts:
        p, q = legs[leg]
        u = _unit(p, q)
        where.append((leg, p + u * d, u))
    z0 = foot[1] if foot[0] == "top" else foot[1] - 150.0
    zr = z + RAIL - r
    h = zr - z0
    top = foot[0] == "top"
    col = dict(mat="A106B", explode=explode, spec=RAIL_SPEC, finish="yellow")

    def post():
        return cut(tube(POST[0], POST[0] - 2 * POST[1], h - (10 if top else 0)).moved(at(0, 0, 10 if top else 0)), tube(POST[0], 0, 400).moved(Location((-200, 0, h), (0, 90, 0))))
    for i, (leg, c, u) in enumerate(where):
        ang = math.degrees(math.atan2(u[1], u[0]))
        q = at(c[0], c[1], z0, ang + (0 if inside > 0 else 180))           # local X along the rail, local Y toward the floor
        b.put("Handrail post", (foot[0], round(h, 1)), post, q, **col)
        k = f"{tag} foot {i}"
        if top:
            plate(sh, k, "Handrail post foot", "top", lambda: flat(0, 10, rect(-65, 65, -34, 34)), q, mat="A36", explode=explode)
        else:
            plate(sh, k, "Handrail post foot, side", "side", lambda: wall_x(r, 10, rect(-60, 60, 0, 140)), q, mat="A36", explode=explode)
        yield_pts = [q * Location((a, 0, 10)) for a in (-46, 46)] if top else [q * Location((a, r, 70), (90, 0, 0)) for a in (-42, 42)]
        FEET.append((k, yield_pts, top, explode))
    s.add(f"{name} handrail, top rail", sweep_tube([(*p, zr) for p in path], POST[0], POST[0] - 2 * POST[1], r=90) if len(path) > 2 else sweep_tube([(*p, zr) for p in path], POST[0], POST[0] - 2 * POST[1]), **col,
          note="1,070 mm above the floor, as OSHA 1910.29 requires.")
    zm = z + MID
    for (l0, c0, u0), (l1, c1, u1) in zip(where[:-1], where[1:]):
        ln = np.linalg.norm(c1 - c0)
        if l0 == l1:
            ang = math.degrees(math.atan2(u0[1], u0[0]))

            def seg(ln=ln):                                                # cut square between the posts and welded all round
                return tube(33.4, 26.6, ln - 2 * r).moved(Location((r, 0, 0), (0, 90, 0)))
            b.put("Handrail middle rail", round(ln, 1), seg, at(c0[0], c0[1], zm, ang), mat="A106B", explode=explode, spec="Steel pipe NPS 1 schedule 40, galvanised", finish="yellow")
        else:
            pts = [c0 + u0 * r, *[legs[k][1] for k in range(l0, l1)], c1 - u1 * r]
            s.add("Handrail middle rail, corner", sweep_tube([(*p, zm) for p in pts], 33.4, 26.6, r=80), mat="A106B", explode=explode, spec="Steel pipe NPS 1 schedule 40, galvanised", finish="yellow")
    # toe board on the floor side of the posts
    off = r + TOE[1] / 2
    nrm = [np.array([-u[1], u[0]]) * inside for u in (_unit(p, q) for p, q in legs)]
    for i, (p, q) in enumerate(legs):
        u = _unit(p, q)
        a, c = p + nrm[i] * off, q + nrm[i] * off
        if i > 0:
            a = a - u * 0 + u * (float((legs[i - 1][1] + nrm[i - 1] * off - a) @ u) + TOE[1] / 2)
        if i < len(legs) - 1:
            c = c + u * (float((legs[i + 1][0] + nrm[i + 1] * off - c) @ u) + TOE[1] / 2)
        ln = float((c - a) @ u)
        b.put("Toe board", round(ln, 1), lambda: box(0, ln, -TOE[1] / 2, TOE[1] / 2, 0, TOE[0]), at(a[0], a[1], z + 5, math.degrees(math.atan2(u[1], u[0]))), mat="A36", explode=explode, finish="yellow",
              note="Stops tools and bolts rolling off the edge.")


FEET = []                                      # post feet waiting for their bolts: (piece, spots, on top, explode)


def spaced(length, first, last, pitch=1500.0):
    if length - first - last < 250:            # too short for two feet side by side
        return [first]
    n = max(1, math.ceil((length - first - last) / pitch - 1e-6))
    return [first + (length - first - last) * i / n for i in range(n + 1)]


def chan(dims, p0, p1, toes, cope=0.0, web=False):
    """Channel from p0 to p1 (level) with its back on the line, web upright and toes pointing along toes. p are at the top of the back.
    cope: length of flange cut away at both ends, web: cut the edges of the web there too."""
    d, bf, tf, tw = dims
    p0, p1, t = (np.array(v, float) for v in (p0, p1, toes))
    if np.cross((p1 - p0) / np.linalg.norm(p1 - p0), t)[2] < 0:
        p0, p1 = p1, p0
    ln = float(np.linalg.norm(p1 - p0))
    c = channel(d, bf, tf, tw, ln)
    if cope:
        c = cut(c, *[box(-1 if web else tw, bf + 1, sg * d / 2 - (tf + 8 if sg > 0 else 1), sg * d / 2 + (1 if sg > 0 else tf + 8), *z) for sg in (-1, 1) for z in ((-1, cope), (ln - cope, ln + 1))])
    o = p0 - np.array([0, 0, d / 2])
    return c, Location(Plane(origin=tuple(o), x_dir=tuple(t), z_dir=tuple((p1 - p0) / ln)))


C8, C6 = (203.0, 57.0, 9.9, 5.6), (152.0, 49.0, 8.7, 5.1)


# ================================================================ floors at Z 4532: filter house platform, stair head, exhaust end landing
def joist_floor(s, sh, b, tag, xs, y0, y1, hosts, explode, ends=(True, True)):
    """Joists W6x15 along Y lying on the long beams, with end beams between them. hosts: {y of the long beam: its piece}."""
    d = W.W6
    keys = []
    for x in xs:
        k = y_beam(sh, f"{tag} joist {x}", "Floor joist", d, y0, y1, x, W.Z_JOIST, explode=explode)
        keys.append(k)
        for y, host in hosts.items():
            sh.bolt(16, [at(x + u, y + v, TOS + d[2]) for u in (-45, 45) for v in (-80, 80)], d[2] + W.W12[2], [k, host], explode=explode)
    for y, on in zip((y0, y1), ends):
        if not on:
            continue
        sg = 1 if y == y0 else -1
        yc = y + sg * d[1] / 2
        for xa, xb in zip(xs[:-1], xs[1:]):
            c = (d[1] / 2 - d[3] / 2 + 8, d[2] + 10, d[2] + 10)
            x_beam(sh, f"{tag} end {y} {xa}", "Floor end beam", d, xa + d[3] / 2, xb - d[3] / 2, yc, W.Z_JOIST, cope0=c, cope1=c, explode=explode, note="Welded between the joists.")
    return keys


def panels(s, x0, x1, y0, y1, along, n, ztop, explode, name, gap=5.0):
    """n equal grating panels over a rectangle, bearing bars along x or y."""
    if along == "x":
        w = (y1 - y0) / n
        s.add(name, grating(round(x1 - x0 - gap, 1), round(w - gap, 1)), [at((x0 + x1) / 2, y0 + w * (i + 0.5), ztop) for i in range(n)], mat="GRATING", explode=explode, spec=GR_SPEC)
    else:
        w = (x1 - x0) / n
        s.add(name, grating(round(y1 - y0 - gap, 1), round(w - gap, 1)), [at(x0 + w * (i + 0.5), (y0 + y1) / 2, ztop, 90) for i in range(n)], mat="GRATING", explode=explode, spec=GR_SPEC)


def filter_platform(s: Sub, sh: Shop, b: Bin):
    ln = {nm + str(y): f"long {i}" for i, (nm, y, *_) in enumerate(W.LONG)}
    x0, x1, y0, y1 = W.PLAT_F
    ja, jb = W.JOIST_F
    zj, zf = W.Z_JOIST, W.Z_FLOOR
    e = E_FLOOR
    joist_floor(s, sh, b, "F", [ja, jb], y0, y1, {YL: ln[f"left inlet beam{YL}"], YR: ln[f"right inlet beam{YR}"]}, e)
    panels(s, ja + 4, x1, y0 + 80, y1 - 80, "x", 6, zf, e, "Filter house platform grating")
    # stair head on two posts of its own
    hx, (h0, h1) = W.HEAD_X, W.HEAD_Y
    d = W.W6
    y_beam(sh, "head joist", "Floor joist", d, h0, h1, hx, zj, explode=e)
    c = (d[1] / 2 - d[3] / 2 + 8, d[2] + 10, d[2] + 10)
    x_beam(sh, "head end", "Floor end beam", d, hx + d[3] / 2, ja - d[3] / 2, h1 - d[1] / 2, zj, cope0=c, cope1=c, explode=e, note="Welded between the joists.")
    cs, cq = chan(C6, (hx + d[3] / 2, h0, zj), (ja - d[3] / 2, h0, zj), (0, 1, 0), cope=d[1] / 2 + 6, web=True)
    sh.piece("head channel", "Stair head channel C6x8.2", 0, lambda: cs, cq, mat="A36", explode=e, spec="AISC C6x8.2, ASTM A36, galvanised", note="The stair hangs from this.")
    panels(s, hx + 4, ja - 4, h0 + 2, h1 - 80, "x", 1, zf, e, "Stair head grating")
    a, t = 101.6, 6.35
    z0, z1 = 52.0, TOS - 12.0
    s.add("Stair head post", hss(a, a, t, z1 - z0), [at(hx, y, z0) for y in (h0 + 110, h1 - 110)], mat="A500C", spec="HSS 102 x 102 x 6.4, ASTM A500 Grade C, painted")
    for i, y in enumerate((h0 + 110, h1 - 110)):
        k = plate(sh, f"head cap {i}", "Stair head post cap", 0, lambda: flat(0, 12, rect(-75, 75, -100, 100)), at(hx, y, z1), mat="A36")
        sh.bolt(16, [at(hx + u, y + v, TOS + d[2]) for u in (-50, 50) for v in (-74, 74)], d[2] + 12, ["head joist", k], explode=e)
    post_feet(s, [(hx, h0 + 110), (hx, h1 - 110)])
    # rails: left end and outer edge, then round the stair head
    r = 40.0
    p1 = [(x1 - 20, y0 - 0 + d[1] / 2 - r), (ja - r, y0 + d[1] / 2 - r), (ja - r, h0 - 60)]
    l1, l2 = p1[0][0] - p1[1][0], p1[2][1] - p1[1][1]
    railing(s, sh, b, "F1", p1, zf, [(0, q) for q in spaced(l1, 40, 130)] + [(1, q) for q in spaced(l2, 130, 40)], ("top", zj), -1, e)
    p2 = [(hx - r, h0 + 40), (hx - r, h1 - d[1] / 2 + r), (x1 - 20, h1 - d[1] / 2 + r)]
    l1, l2 = p2[1][1] - p2[0][1], p2[2][0] - p2[1][0]
    railing(s, sh, b, "F2", p2, zf, [(0, q) for q in spaced(l1, 40, 130, 900)] + [(1, q) for q in spaced(l2, 130, 40)], ("top", zj), -1, e)


def post_feet(s, pts):
    """Base plate, grout and bonded anchors for light posts on the slab."""
    four = [(u, v) for u in (-80, 80) for v in (-80, 80)]
    s.add("Light post base plate", flat(40, 12, rect(-110, 110, -110, 110), [("c", u, v, 18) for u, v in four]), [at(x, y) for x, y in pts], mat="A36")
    s.add("Light post grout", shoulder_pad(-110, 110, -110, 110, 40, 25, holes_=[(u, v, 16) for u, v in four]), [at(x, y) for x, y in pts], mat="GROUT")
    ANCHORED.extend(((x + u, y + v), 52.0) for x, y in pts for u, v in four)


def landing(s: Sub, sh: Shop, b: Bin):
    """Landing behind the stack, between the two ladders."""
    ln = {nm + str(y): f"long {i}" for i, (nm, y, *_) in enumerate(W.LONG)}
    x0, x1, y0, y1 = W.LAND
    zj, zf, e, d = W.Z_JOIST, W.Z_FLOOR, E_FLOOR, W.W6
    xs = list(W.JOIST_L)
    joist_floor(s, sh, b, "L", xs, y0, y1, {1450.0: ln["stack seat beam1450.0"], YR: ln[f"right stack beam{YR}"]}, e)
    for a, c in zip(xs[:-1], xs[1:]):
        panels(s, a + 4, c - 4, y0 + 80, y1 - 80, "x", 2, zf, e, "Exhaust end landing grating")
    r = 40.0
    ye, yf = y0 + d[1] / 2 - r, y1 - d[1] / 2 + r
    gx0, gx1 = LAD1[0] - 330, LAD1[0] + 330                            # opening for the lower ladder
    p1 = [(gx0, ye), (x0 - r, ye), (x0 - r, yf), (x1 + r, yf), (x1 + r, ye), (gx1, ye)]
    lens = [abs(q[0] - p[0]) + abs(q[1] - p[1]) for p, q in zip(p1[:-1], p1[1:])]
    pp = [(0, v) for v in spaced(lens[0], 30, 130)] + [(1, v) for v in spaced(lens[1], 130, 130)] + [(2, v) for v in spaced(lens[2], 130, 130)] + [(3, v) for v in spaced(lens[3], 130, 130)] + [(4, lens[4] - 30)]
    railing(s, sh, b, "L1", p1, zf, pp, ("top", zj), -1, e, "Landing")


# ================================================================ stair
STAIR = dict(risers=(12, 13), going=250.0, x0=-8912.0, x1=-8050.0, t=12.0)


def stair(s: Sub, sh: Shop, b: Bin):
    e = E_FLOOR
    zt, yt = W.Z_FLOOR, W.HEAD_Y[0]
    n1, n2 = STAIR["risers"]
    g, t, x0, x1 = STAIR["going"], STAIR["t"], STAIR["x0"], STAIR["x1"]
    r = zt / (n1 + n2)
    m = r / g
    zm = zt - n1 * r
    ya = yt - (n1 - 1) * g                                         # landing begins
    yb = ya - 1000.0
    ye = yb - (n2 - 1) * g
    nose1, nose2 = (lambda y: zt - (yt - y) * m), (lambda y: zm - (yb - y) * m)
    inv1, inv2 = (lambda z: yt - (zt - z) / m), (lambda z: yb - (zm - z) / m)
    up, dn = 60.0, 290.0
    ys = yt - 10.0
    pts = [(ys, nose1(ys) + up), (inv1(zm + 106 - up), zm + 106), (inv2(zm + 106 - up), zm + 106), (ye - 30, nose2(ye - 30) + up), (ye - 30, 12.0), (inv2(12 + dn), 12.0), (inv2(zm - 190 + dn), zm - 190),
           (inv1(zm - 190 + dn), zm - 190), (ys, nose1(ys) - dn)]
    for i, x in enumerate((x0, x1 - t)):
        plate(sh, f"stringer {i}", "Stair stringer", ("s",), lambda: wall_y(0, t, pts), at(x), mat="A36", explode=e, spec="Plate 12 mm, ASTM A36, galvanised",
              note="25 steps of 181 mm in two flights with a landing half way.")
        k = plate(sh, f"stringer end {i}", "Stair stringer end plate", i, lambda i=i: wall_x(0, 10, rect(*((-10, 90) if i == 0 else (t - 90, t + 10)), W.Z_JOIST - 145, W.Z_JOIST - 5)), at(x, ys), mat="A36", explode=e)
        xc = x + (50 if i == 0 else t - 50)
        sh.bolt(16, [frame((xc, ys, z), (0, -1, 0)) for z in (W.Z_JOIST - 45, W.Z_JOIST - 107)], 10 + C6[3], [k, "head channel"], explode=e)
        b.put("Stair foot plate", 0, lambda: flat(0, 12, rect(-60, 60, -100, 100), [("c", u, 0, 18) for u in (-38, 38)]), at(x + t / 2, (ye - 30 + inv2(12 + dn)) / 2, 0), mat="A36", explode=e)
        ANCHORED.extend(((x + t / 2 + u, (ye - 30 + inv2(12 + dn)) / 2), 12.0) for u in (-38, 38))
    # treads
    lc = x1 - x0 - 2 * t                                           # clear width between stringers
    treads = [(yt - g * (k - 0.5), zt - k * r) for k in range(1, n1)] + [(yb - g * (k - 0.5), zm - k * r) for k in range(1, n2)]
    xm = (x0 + x1) / 2
    for i, (y, z) in enumerate(treads):
        k = plate(sh, f"tread {i}", "Stair tread", 0, lambda: tread(lc, g), at(xm, y, z), mat="GRATING", explode=e, spec=GR_SPEC, note="Grating with a solid checkered nosing, bolted so a worn one can be changed.")
        for j, (x, sg) in enumerate(((x0, -1), (x1, 1))):
            sh.bolt(12, [frame((x, y + v, z - 46), (sg, 0, 0)) for v in (-50, 50)], t + 5, [k, f"stringer {j}"], explode=e)
    # landing
    s.add("Stair landing grating", grating(round(lc - 6, 1), 996.0), at(xm, (ya + yb) / 2, zm), mat="GRATING", explode=e, spec=GR_SPEC)
    ledge_ = [Location(Plane(origin=(x0 + t, yb + 2, zm - 30), x_dir=(1, 0, 0), z_dir=(0, 1, 0))), Location(Plane(origin=(x1 - t, ya - 2, zm - 30), x_dir=(-1, 0, 0), z_dir=(0, -1, 0)))]
    s.add("Stair landing ledge angle", angle(50, 50, 6, 996), ledge_, mat="A36", explode=e)
    # posts under the landing
    ps, ph = [(x0 + t / 2, (ya + yb) / 2), (x1 - t / 2, (ya + yb) / 2)], zm - 190
    s.add("Stair landing post", hss(76.2, 76.2, 6.35, ph - 12 - 52), [at(x, y, 52) for x, y in ps], mat="A500C", spec="HSS 76 x 76 x 6.4, ASTM A500 Grade C, painted")
    s.add("Stair landing post cap", flat(0, 12, rect(-60, 60, -60, 60)), [at(x, y, ph - 12) for x, y in ps], mat="A36")
    post_feet(s, ps)
    p, q = (ps[0][0] + 38.1, 300.0), (ps[1][0] - 38.1, 1500.0)
    flat_brace = wall_x(-5, 10, [(p[0], p[1]), (p[0], p[1] + 70), (q[0], q[1]), (q[0], q[1] - 70)])
    s.add("Stair post brace", flat_brace, at(0, ps[0][1]), mat="A36")
    # sloping handrails on both sides, posts bolted to the outside of the stringers
    for i, (x, sg) in enumerate(((x0, -1), (x1, 1))):
        xr = x + sg * (10 + POST[0] / 2)
        h = 920.0
        line = [(xr, yt - 60, nose1(yt - 60) + h), (xr, inv1(zm + 60), zm + 60 + h), (xr, inv2(zm + 60), zm + 60 + h), (xr, ye - 10, nose2(ye - 10) + h)]
        rail = dict(mat="A106B", explode=e, spec=RAIL_SPEC, finish="yellow")
        top = sweep_tube(line, POST[0], POST[0] - 2 * POST[1], r=150)
        s.add("Stair handrail", top, **rail, note="920 mm above the step noses.")
        at_y = [yt - g, yt - 6 * g, yt - 10 * g, (ya + yb) / 2, yb - g, yb - 6 * g, yb - 11 * g]        # on the riser lines, between the tread bolts
        floor_ = lambda y: nose1(y) if y > inv1(zm + 60) else zm + 60 if y > inv2(zm + 60) else nose2(y)
        ks = []
        for j, y in enumerate(at_y):
            zc = floor_(y)
            z0 = zc - 190.0 if abs(zc - zm - 60) > 1 else zm - 190
            solid = tube(POST[0], POST[0] - 2 * POST[1], zc + h + 60 - z0).moved(at(xr, y, z0))
            sl = m if abs(zc - zm - 60) > 1 else 0.0
            cutter = tube(POST[0], 0, 600).moved(frame((xr, y - 300 / math.hypot(1, sl), zc + h - 300 * sl / math.hypot(1, sl)), (0, 1, sl)))
            lid = extrude_poly([(-80, -80 * sl), (80, 80 * sl), (80, 400), (-80, 400)], 120).moved(Location(Plane(origin=(xr - 60, y, zc + h), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
            s.add("Stair handrail post", cut(solid, cutter, lid), **rail)
            k = plate(sh, f"stair foot {i} {j}", "Handrail post foot, stair", 0, lambda: wall_y(-5, 10, rect(-60, 60, 0, 140)), at(x + sg * 5, y, z0 + 5), mat="A36", explode=e)
            sh.bolt(12, [frame((x + sg * 10, y + v, z0 + 75), (sg, 0, 0)) for v in (-42, 42)], 10 + t, [k, f"stringer {i}"], explode=e)
            ks.append((y, zc))
        hm = 460.0
        lm = [(xr, at_y[0], nose1(at_y[0]) + hm), (xr, inv1(zm + 60), zm + 60 + hm), (xr, inv2(zm + 60), zm + 60 + hm), (xr, at_y[-1], nose2(at_y[-1]) + hm)]
        mid = sweep_tube(lm, 33.4, 26.6, r=150)
        s.add("Stair handrail, middle rail", _biggest(cut(mid, *[tube(POST[0], 0, 400).moved(at(xr, y, zc + hm - 200)) for y, zc in ks]), 6), mat="A106B", explode=e, spec="Steel pipe NPS 1 schedule 40, galvanised", finish="yellow")


def _biggest(shape, n):
    """The n largest solids, dropping slivers a cut leaves behind."""
    v = sorted(shape.solids(), key=lambda q: -q.volume)[:n]
    return Compound(children=v) if len(v) > 1 else v[0]


@memo
def tread(width, going):
    """Grating stair tread with end plates and a solid nosing. Top at z = 0, front edge toward -Y."""
    body = grating(width - 10, going - 4)
    nose = box(-width / 2 + 5, width / 2 - 5, -going / 2 + 2, -going / 2 + 34, -30, 0)
    ends = [box(sg * width / 2 - (0 if sg < 0 else 5), sg * width / 2 + (5 if sg < 0 else 0), -going / 2 + 2, going / 2 - 2, -65, 0) for sg in (-1, 1)]
    return fuse(body, nose, *ends)


# ================================================================ ladders
LAD1 = (8500.0, 984.0)                         # lower ladder: middle x, y of the rungs; climbed facing +Y
LAD2 = (8400.0, 1900.0)                        # upper ladder: x of the rungs, middle y; climbed facing -X


def ladder(s: Sub, b: Bin, q: Location, z0, z1, brackets, explode, tag, reach):
    """Caged ladder. Local frame at the foot: rungs along X, climber on the -Y side, z up. z1 is the floor it serves.
    brackets: heights of the stand-off arms, reach: how far behind the rungs the steel is that they bolt to."""
    w = 450.0
    kw = dict(mat="A36", explode=explode, finish="yellow")
    n = int((z1 - z0 - 150) // 300)
    first = z1 - z0 - 300 * n
    s.add(f"Ladder side rail, {tag}", box(-5, 5, -32.5, 32.5, 0, z1 - z0 + 20), [q * at(sg * (w / 2 + 5)) for sg in (-1, 1)], **kw)
    s.add(f"Ladder rung, 20 mm, {tag}", rod(20, w).moved(Location((-w / 2, 0, 0), (0, 90, 0))), [q * at(0, 0, first + 300 * i) for i in range(n + 1)], **kw, note="300 mm apart, with a non-slip coating.")
    s.add(f"Ladder stand-off, {tag}", box(-5, 5, 32.5, reach, -30, 30), [q * at(sg * (w / 2 + 5), 0, z - z0) for z in brackets for sg in (-1, 1)], **kw)
    # grab rails past the floor, spread so a person can step through
    xg = w / 2 + 10 + 16.7
    top_ = z1 - z0 + RAIL - POST[0] / 2
    g = [(xg, 0, z1 - z0 - 260), (xg, 0, z1 - z0 + 20), (322, 0, z1 - z0 + 160), (322, 0, top_), (322, reach, top_)]
    rail = sweep_tube(g, 33.4, 26.6, r=90)
    s.add(f"Ladder grab rail, {tag}", rail, q, **kw)
    s.add(f"Ladder grab rail, {tag}, other hand", rail.mirror(Plane.YZ), q, **kw)
    # cage
    hoops = [2300.0]
    end = z1 - z0 + RAIL
    k = math.ceil((end - 2300.0) / 1150.0)
    hoops = [2300.0 + (end - 50 - 2300.0) * i / k for i in range(k + 1)]
    hoops = [z1 - z0 - 340.0 if z1 - z0 - 340 < h < z1 - z0 else h for h in hoops]        # clear of the foot of the grab rails
    R, t, d = 350.0, 6.0, 330.0

    def hoop(a):
        """U shaped flat bar whose ends meet the rails at x = +-a: straight sides, then a half round."""
        def loop(r_, a_):
            ln = lambda p, q: Edge.make_line((*p, 0), (*q, 0))
            return Face(Wire([ln((a_, 0), (r_, -110)), ln((r_, -110), (r_, -d)), Edge.make_three_point_arc((r_, -d, 0), (0, -d - r_, 0), (-r_, -d, 0)), ln((-r_, -d), (-r_, -110)),
                              ln((-r_, -110), (-a_, 0)), ln((-a_, 0), (a_, 0))]))
        return cut(Solid.extrude(loop(R + t, a + t), Vector(0, 0, 50)), Solid.extrude(loop(R, a), Vector(0, 0, 52)).moved(at(0, 0, -1)))
    low, high = [h for h in hoops if h < z1 - z0], [h for h in hoops if h >= z1 - z0]
    s.add(f"Ladder cage hoop, {tag}", hoop(w / 2 + 10), [q * at(0, 0, h) for h in low], **kw)
    s.add(f"Ladder cage hoop above the floor, {tag}", hoop(322 + 16.7), [q * at(0, 0, h) for h in high], **kw)
    c = R - 3.2
    pos = [(c, -230, 0), (-c, -230, 0)] + [(c * math.cos(math.radians(th)), -d + c * math.sin(math.radians(th)), th) for th in (-20, -55, -90, -125, -160)]
    s.add(f"Ladder cage bar, {tag}", box(-2.5, 2.5, -20, 20, hoops[0], hoops[-1] + 50), [q * at(x, y, 0, th) for x, y, th in pos], **kw)
    s.add(f"Ladder safety cable, {tag}", rod(10, z1 - z0 + 900), q * at(0, -26, 60), mat="316L", explode=explode, kind="buy",
          note="A climber clips a sliding arrester to this cable. New ladders above 7.3 m need one; a cage alone no longer satisfies OSHA 1910.28.")


def gate(s, q, explode, tag):
    """Self-closing gate across a ladder opening. Local X across the opening, hinge at the left post, z = 0 on the floor."""
    w = 560.0
    up = [tube(33.4, 26.6, RAIL - 24.0 - MID + 50).moved(at(x, 0, MID - 25)) for x in (0.0, w)]
    solid = [rod(33.4, 1500).moved(at(x, 0, 0)) for x in (0.0, w)]
    g = fuse(*up, *[cut(tube(33.4, 26.6, w).moved(Location((0, 0, z), (0, 90, 0))), *solid) for z in (MID, RAIL - 24.0)])
    s.add(f"Self-closing gate, {tag}", g, q, mat="A106B", explode=explode, finish="yellow", note="Springs shut behind the climber.")


def ladders(s: Sub, sh: Shop, b: Bin):
    x, y = LAD1
    y_face = W.LAND[2]                                             # flange tip of the landing's end beam
    z0 = 12.0
    ladder(s, b, at(x, y, z0), z0, W.Z_FLOOR, [W.Z_JOIST - 76.0], E_FLOOR, "lower", y_face - y)
    foot = fuse(flat(-12, 12, rect(0, 90, -50, 50), [("c", 55, 0, 18)]), wall_y(0, 10, rect(-50, 50, 0, 90)))
    s.add("Ladder foot angle", foot, [at(x + 235, y, z0), at(x - 235, y, z0, 180)], mat="A36", explode=E_FLOOR)
    ANCHORED.extend(((x + sg * 290.0, y), z0) for sg in (-1, 1))
    gate(s, at(x - 280, W.LAND[2] + W.W6[1] / 2 - 40, W.Z_FLOOR), E_FLOOR, "landing")
    x, y = LAD2
    q = Location(Plane(origin=(x, y, W.Z_FLOOR), x_dir=(0, 1, 0), z_dir=(0, 0, 1)))        # the climber's side, local -Y, is +X
    ladder(s, b, q, W.Z_FLOOR, W.Z_TOP, [7640.0, W.TOS_T - 100.0], E_TOWER, "upper", x - W.TOWER[1])
    gate(s, Location(Plane(origin=(W.TOWER[1] + 34.15, y + 280, W.Z_TOP), x_dir=(0, -1, 0), z_dir=(0, 0, 1))), E_TOWER, "sampling platform")
    # half way stay: a tube arm from the tower column, carrying a cross bar behind the ladder
    a, t = W.HSS["HSS76"]
    zc = 7640.0
    xf = 7400.0 + W.W8[1] / 2
    xb = x - (x - W.TOWER[1]) - a / 2                              # cross bar centre
    s.add("Ladder stay, arm", hss(a, a, t, xb - a / 2 - 12 - 7400.0 - W.W8[3] / 2), Location(Plane(origin=(7400.0 + W.W8[3] / 2 + 12, YR, zc), x_dir=(0, 1, 0), z_dir=(1, 0, 0))), mat="A500C", explode=E_TOWER)
    s.add("Ladder stay, end plate", wall_y(0, 12, rect(-70, 70, -70, 70)), at(7400.0 + W.W8[3] / 2, YR, zc), mat="A36", explode=E_TOWER, note="Welded to the column web.")
    s.add("Ladder stay, cross bar", hss(a, a, t, YR + 60 - (y - 260)), Location(Plane(origin=(xb, y - 260, zc), x_dir=(1, 0, 0), z_dir=(0, 1, 0))), mat="A500C", explode=E_TOWER, note="Steadies the ladder half way up.")


# ================================================================ sampling tower
def tower(s: Sub, sh: Shop, b: Bin):
    """Light columns on top of the stack beams, carrying the sampling platform at Z 10500."""
    e = E_TOWER
    d = W.W8
    ln = {nm + str(y): f"long {i}" for i, (nm, y, *_) in enumerate(W.LONG)}
    x0, x1, y0, y1 = W.TOWER
    zt = W.TOS_T
    zb = TOS + 20.0
    for x, y in W.COL_ST:
        host = ln[("left" if y == YL else "right") + f" stack beam{y}"]
        k = plate(sh, f"tfoot {x} {y}", "Tower column base plate", 0, lambda: flat(0, 20, rect(-175, 175, -122, 122)), at(x, y, TOS), explode=e)
        sh.bolt(20, [at(x + u, y + v, zb) for u in (-140, 140) for v in (-75, 75)], 20 + W.W12[2], [k, host], explode=e)
        column(sh, f"tcol {x} {y}", "Tower column", d, x, y, zb, W.Z_COL2, explode=e)
        plate(sh, f"tcap {x} {y}", "Tower column cap plate", 0, lambda: flat(0, 16, rect(-130, 130, -110, 110)), at(x, y, W.Z_COL2), explode=e)
    # arms across the column heads
    ft, tw = C8[1], C8[3]
    ends = lambda a, c: (a + ft + 12, c - ft - 12)
    arms = [("arm L", W.X_F, *ends(y0, W.INNER[1]), [YL]), ("arm R", W.X_F, *ends(W.INNER[2], y1), [YR]), ("arm X", 7400.0, *ends(y0, y1), [YL, YR])]
    for k, x, a, c, on in arms:
        y_beam(sh, k, "Platform arm", d, a, c, x, zt, explode=e)
        for y in on:
            sh.bolt(16, [at(x + u, y + v, zt - d[0] + d[2]) for u in (-65, 65) for v in (-60, 60)], d[2] + 16, [k, f"tcap {x} {y}"], explode=e)
        web_stiffeners(b, d, [Location((x, y, zt - d[0] / 2), (0, 0, 90)) for y in on], "Platform arm stiffener", e)
    # edge channels, backs outward
    ch = dict(mat="A36", explode=e, spec="AISC C8x11.5, ASTM A36, galvanised")
    cp = ft + 5

    def edge(key, p0, p1, toes, cope=0.0):
        c, q = chan(C8, (*p0, zt), (*p1, zt), toes, cope)
        sh.piece(key, "Platform edge channel C8x11.5", (key,), lambda: c, q, **ch)
    edge("ch yl", (x0 + tw, y0), (x1 - tw, y0), (0, 1, 0))
    edge("ch yr", (x0 + tw, y1), (x1 - tw, y1), (0, -1, 0))
    edge("ch xo", (x1, y0), (x1, y1), (-1, 0, 0), cp)
    xi = 7400.0 - d[1] / 2 - 12
    edge("ch il", (x0 + tw, W.INNER[1]), (xi, W.INNER[1]), (0, -1, 0))
    edge("ch ir", (x0 + tw, W.INNER[2]), (xi, W.INNER[2]), (0, 1, 0))
    edge("ch el", (x0, y0), (x0, W.INNER[1]), (1, 0, 0), cp)
    edge("ch er", (x0, W.INNER[2]), (x0, y1), (1, 0, 0), cp)
    # shear tabs: arms to channels, inner channels to the cross arm
    zc = zt - d[0] / 2
    for arm, x, a, c, _ in arms:
        for y_end, y_web, host, sg in ((a, None, None, -1), (c, None, None, 1)):
            web = {(-1, "arm L"): y0 + tw, (1, "arm L"): W.INNER[1] - tw, (-1, "arm R"): W.INNER[2] + tw, (1, "arm R"): y1 - tw, (-1, "arm X"): y0 + tw, (1, "arm X"): y1 - tw}[(sg, arm)]
            reach = abs(web - y_end) + 75
            q = Location(Plane(origin=(x + (d[3] / 2 if sg < 0 else -d[3] / 2), web, zc), x_dir=(0, -sg, 0), z_dir=(0, 0, 1)))
            k = tab(sh, f"ttab {arm} {sg}", "Shear tab, platform", 130, round(reach, 1), 8, q * Location((0, -8, 0)), explode=e)
            side = 1 if sg < 0 else -1
            sh.bolt(16, [frame((x + side * (d[3] / 2 + 8), y_end - sg * 38, zc + z), (side, 0, 0)) for z in (-32, 32)], 8 + d[3], [k, arm], explode=e)
    for key, y, sg in (("ch il", W.INNER[1], -1), ("ch ir", W.INNER[2], 1)):
        yw = y + sg * tw
        q = Location(Plane(origin=(7400.0 - d[3] / 2, yw + (0 if sg > 0 else 0), zc), x_dir=(-1, 0, 0), z_dir=(0, 0, 1)))
        # local y of this frame is -Y; the tab lies on the toe side of the web
        k = tab(sh, f"itab {key}", "Shear tab, platform", 130, d[1] / 2 + 12 + 75 - d[3] / 2, 8, q * Location((0, -8 if sg > 0 else 0, 0)), explode=e)
        sh.bolt(16, [frame((xi - 38, yw + sg * 8, zc + z), (0, sg, 0)) for z in (-32, 32)], 8 + tw, [k, key], explode=e)
    # floor
    zf = W.Z_TOP
    panels(s, x0 + 8, W.INNER[0] - 3, y0 + 8, W.INNER[1] - 8, "y", 3, zf, e, "Sampling platform grating")
    panels(s, x0 + 8, W.INNER[0] - 3, W.INNER[2] + 8, y1 - 8, "y", 3, zf, e, "Sampling platform grating, right")
    panels(s, W.INNER[0] + 3, x1 - 8, y0 + 8, y1 - 8, "x", 5, zf, e, "Sampling platform grating, rear")
    kick = dict(mat="A36", explode=e, finish="yellow", note="Closes the edge next to the stack.")
    s.add("Kick plate round the stack", box(x0 + 8, W.INNER[0] - 3, -3, 3, 0, 100), [at(0, y, zf) for y in (W.INNER[1] - 12, W.INNER[2] + 12)], **kick)
    s.add("Kick plate round the stack, rear", box(-3, 3, W.INNER[1] - 9, W.INNER[2] + 9, 0, 100), at(W.INNER[0] + 9, 0, zf), **kick)
    # struts and diagonals
    a4, t4 = W.HSS["HSS102"]
    zm = W.Z_MID
    for y in (YL, YR):
        g0, g1 = W.X_F + d[3] / 2, 7400.0 - d[3] / 2
        s.add("Tower strut, along", hss(a4, a4, t4, g1 - g0 - 24), Location(Plane(origin=(g0 + 12, y, zm), x_dir=(0, 1, 0), z_dir=(1, 0, 0))), mat="A500C", explode=e)
        for x, sg in ((g0, 1), (g1, -1)):
            k = plate(sh, f"strut end {x} {y}", "Tower strut end plate", "x", lambda: wall_y(-6, 12, rect(-80, 80, -85, 85)), at(x + sg * 6, y, zm), mat="A36", explode=e)
            sh.bolt(16, [frame((x + sg * 12, y + u, zm + v), (sg, 0, 0)) for u in (-63, 63) for v in (-66, 66)], 12 + d[3], [k, f"tcol {W.X_F if sg > 0 else 7400.0} {y}"], explode=e)
    f0 = d[0] / 2
    s.add("Tower strut, across", hss(a4, a4, t4, YR - YL - 2 * f0 - 24), Location(Plane(origin=(7400.0, YL + f0 + 12, zm), x_dir=(1, 0, 0), z_dir=(0, 1, 0))), mat="A500C", explode=e)
    for y, sg in ((YL + f0, 1), (YR - f0, -1)):
        k = plate(sh, f"strut end {y}", "Tower strut end plate, across", 0, lambda: wall_x(-6, 12, rect(-85, 85, -85, 85)), at(7400.0, y + sg * 6, zm), mat="A36", explode=e)
        sh.bolt(16, [frame((7400.0 + u, y + sg * 12, zm + v), (0, sg, 0)) for u in (-66, 66) for v in (-66, 66)], 12 + d[2], [k, f"tcol 7400.0 {YL if sg > 0 else YR}"], explode=e)
    X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
    neg = lambda q: tuple(-c for c in q)
    h4 = a4 / 2
    w8 = d[3] / 2
    for y in (YL, YR):
        lo, hi = zm - h4, zm + h4
        p, q = (W.X_F, y, lo - 40.0), (7400.0, y, zb + 60.0)
        n = f"tdiag {y} low"
        en = tube_brace(sh, n, "Tower diagonal brace", "HSS89", p, q, 420.0, 420.0, Y, e)
        corner_gusset(sh, n + " g0", "Tower brace gusset", (W.X_F + w8, y, lo), X, neg(Z), p, 400.0, Y, en[0], e, snip_h=52.0)
        corner_gusset(sh, n + " g1", "Tower brace gusset", (7400.0 - w8, y, zb), neg(X), Z, q, 400.0, Y, en[1], e)
        p, q = (W.X_F, y, hi + 40.0), (7400.0, y, W.Z_COL2 - 60.0)
        n = f"tdiag {y} high"
        en = tube_brace(sh, n, "Tower diagonal brace", "HSS89", p, q, 420.0, 420.0, Y, e)
        corner_gusset(sh, n + " g0", "Tower brace gusset", (W.X_F + w8, y, hi), X, Z, p, 400.0, Y, en[0], e, snip_h=52.0)
        corner_gusset(sh, n + " g1", "Tower brace gusset", (7400.0 - w8, y, W.Z_COL2), neg(X), neg(Z), q, 400.0, Y, en[1], e)
    for (ya, za, zha, sa), (yb_, zb_, zhb, sb), nm in (((YL, zb + 60.0, zb, 1), (YR, zm - h4 - 40.0, zm - h4, -1), "low"), ((YR, zm + h4 + 40.0, zm + h4, -1), (YL, W.Z_COL2 - 60.0, W.Z_COL2, 1), "high")):
        p, q = (7400.0, ya + sa * 40.0, za), (7400.0, yb_ + sb * 40.0, zb_)
        en = tube_brace(sh, f"tdiag across {nm}", "Tower diagonal brace, across", "HSS102", p, q, 460.0, 460.0, X, e)
        corner_gusset(sh, f"tdiag across {nm} g0", "Tower brace gusset, across", (7400.0, ya + sa * f0, zha), (0, sa, 0), Z, p, 440.0, X, en[0], e, snip_h=52.0 if nm == "high" else 0.0)
        corner_gusset(sh, f"tdiag across {nm} g1", "Tower brace gusset, across", (7400.0, yb_ + sb * f0, zhb), (0, sb, 0), neg(Z), q, 440.0, X, en[1], e, snip_h=52.0 if nm == "low" else 0.0)
    # handrails, with a gap where the ladder comes up
    o = POST[0] / 2 + 10
    gy0, gy1 = LAD2[1] - 357.0, LAD2[1] + 357.0
    p1 = [(x0 - o, W.INNER[1] - 25), (x0 - o, y0 - o), (x1 + o, y0 - o), (x1 + o, gy0)]
    p2 = [(x1 + o, gy1), (x1 + o, y1 + o), (x0 - o, y1 + o), (x0 - o, W.INNER[2] + 25)]
    along_x = [v - (x0 - o) for v in (5000.0, 6070.0, 7140.0, 8070.0)]
    n1, n2, rear = p1[0][1] - p1[1][1], p2[2][1] - p2[3][1], p1[3][1] - p1[2][1]
    railing(s, sh, b, "T1", p1, zf, [(0, 70), (0, n1 - 150)] + [(1, v) for v in along_x] + [(2, v) for v in spaced(rear, 150, 30, 1300)], ("side", zt), 1, e, "Sampling platform")
    ln_x = x1 - x0 + 2 * o
    railing(s, sh, b, "T2", p2, zf, [(0, 30)] + [(1, ln_x - v) for v in reversed(along_x)] + [(2, 150), (2, n2 - 70)], ("side", zt), 1, e, "Sampling platform")


def bolt_feet(sh: Shop):
    """Fix the handrail feet to whatever steel lies under or behind them."""
    hosts = [(k, e) for k, e in sh.p.items() if any(w in e["name"] for w in ("joist", "end beam", "edge channel"))]
    for k, spots, top, explode in FEET:
        for q in spots:
            c, zdir = np.array([*q.position]), np.array([*(q * Location((0, 0, 1))).position]) - np.array([*q.position])
            probe = c - zdir * 12.5                                # just inside the steel behind the foot
            best = None
            for hk, he in hosts:
                bb = he.setdefault("bb", he["make"]().moved(he["loc"]).bounding_box())
                if bb.min.X - .1 <= probe[0] <= bb.max.X + .1 and bb.min.Y - .1 <= probe[1] <= bb.max.Y + .1 and bb.min.Z - .1 <= probe[2] <= bb.max.Z + .1:
                    best = hk
                    break
            if best is None:
                raise ValueError(f"handrail foot {k} at {np.round(c)} has no steel behind it")
            t = W.W6[2] if top else C8[3]
            sh.bolt(12, [q], 10 + t, [k, best], explode=explode)
    FEET.clear()


# ================================================================ build
def build():
    s = Sub("structure", "ST")
    sh, b = Shop(s), Bin(s)
    s.say("Pouring the foundation: a concrete block under the machines and a thinner slab around it.")
    foundation(s, sh, b)
    skid_seats(s)
    s.say("Raising the support steel for the air filter house and the exhaust stack.")
    column_feet(s, sh)
    portals(s, sh, b)
    long_beams(s, sh, b)
    cross_ties(s, sh, b)
    braces_lower(s, sh)
    seats(s, sh, b)
    s.say("Adding the platforms, stair and ladders that people use to reach the filters and the stack.")
    filter_platform(s, sh, b)
    stair(s, sh, b)
    tower(s, sh, b)
    landing(s, sh, b)
    ladders(s, sh, b)
    bolt_feet(sh)
    sh.flush()
    b.flush()
    yard_slab(s)
    s.say("Checking the steel for storm wind and earthquake, and the foundation for vibration.")
    m, cg = steel_weight(s)
    print(f"  support steel {m/1000:.1f} t, centre of gravity {np.round(cg).tolist()} mm")
    a = W.analyse((m, tuple(cg / 1000)))
    W.report(a)
    c = Checks("structure")
    W.record(c, a)
    c.save()
    s.close()


def steel_weight(s: Sub):
    """Weight and centre of gravity of everything above the concrete."""
    m, c = 0.0, np.zeros(3)
    for i in s.items.values():
        if i.mat in ("CONCRETE", "GROUT") or i.explode == E_CIV:
            continue
        q = i.shape.center()
        for t in i.mats:
            m += i.mass
            c += (t @ np.array([q.X, q.Y, q.Z, 1.0]))[:3] * i.mass
    return m, c / m


if __name__ == "__main__":
    build()

"""Acoustic enclosures, their ventilation, and the fire and gas protection inside them.

Two rooms stand on the baseplate. The turbine room (X 2221 to 4980) has 100 mm walls. The driven room (X -6650 to 1000) covers the
generator and gearbox and is built lighter, with 75 mm walls. The inlet plenum between them closes both: the turbine room is sealed
to the plenum aft wall, the driven room to the plenum front wall.

Walls are laid out as bays between frame posts. A panel, door or plate fills one bay and is screwed to the frame around it.
Wall axes: x to the right and y up as seen by someone facing the wall, z toward that person, z = 0 on the face of the frame.
Everything is worked out first (bays, screws, holes) and drawn afterwards, so a screw always meets a hole in the frame.
"""
from __future__ import annotations

from collections import defaultdict
from types import SimpleNamespace as NS


from ..kit import *
from .. import layout as L
from ..checks import Checks

BASIS = json.loads((BUILD / "basis.json").read_text(encoding="utf-8"))

# ================================================================ sizes
# T: wall thickness, g: gasket, s: outer sheet, f, fi: panel edge lying on the frame (outside and inside panels), H, t: post size and
# wall, d, Ls: panel screw, x0..y1: outer faces of the frame, xi0..yi1: inner faces, zr, ze, zt: bottom rail top, eave beam underside and top
TC = NS(tag="T", room="turbine room", T=100.0, g=6.0, s=3.0, f=40.0, fi=40.0, H=101.6, t=6.4, d=10, Ls=25, x0=2230.0, x1=4971.0, y0=-1341.0, y1=1841.0,
        xi0=2331.6, xi1=4869.4, yi0=-1239.4, yi1=1739.4, z0=750.0, zr=851.6, ze=3676.8, zt=3880.0, eave=(101.6, 203.2, 9.5))
DC = NS(tag="D", room="driven room", T=75.0, g=5.0, s=2.0, f=30.0, fi=25.0, H=76.2, t=4.8, d=8, Ls=20, x0=-6643.0, x1=993.0, y0=-1342.8, y1=2042.8,
        xi0=-6566.8, xi1=916.8, yi0=-1266.6, yi1=1966.6, z0=750.0, zr=826.2, ze=3433.0, zt=3560.0, eave=(76.2, 127.0, 4.8))
A, B = 1010.0, 466.9                          # the two standard panel widths
PITCH = {"T": 340.0, "D": 420.0}              # largest screw spacing round a panel
RIVNUT = {6: (9.0, 13.0, 1.0, 14.0), 8: (11.0, 16.0, 1.5, 16.0), 10: (13.0, 19.0, 1.5, 18.0), 12: (16.0, 23.0, 2.0, 22.0)}  # body, flange dia, flange, length

# Bays along X. The engine mount towers stand at X 3210 and 4740, so the right hand turbine room door sits between them.
# On the left the service pipes fill that space, so the door is narrower and sits ahead of the front tower.
TB_R = [(2331.6, 3341.6), (3443.2, 4453.2), (4554.8, 4869.4)]
TB_L = [(2331.6, 3128.0), (3229.6, 3757.8), (3859.4, 4869.4)]
DB_R = [(-6566.8, -6393.25), (-6317.05, -5307.05), (-5230.85, -4763.95), (-4687.75, -3134.65), (-3058.45, -2048.45), (-1972.25, -962.25),
        (-886.05, 123.95), (200.15, 667.05), (743.25, 916.8)]
DB_L = [(-6566.8, -5600.4), (-5524.2, -4823.1), (-4746.9, -3428.0), (-3351.8, -2341.8), (-2265.6, -1255.6), (-1179.4, -652.5), (-576.3, 373.7), (449.9, 916.8)]
DB_E = [(-1241.2, -231.2), (-155.0, 855.0), (931.2, 1941.2)]            # end wall, along Y
DOOR_H = 2100.0
SILL_H = 2802.2                                # top of the sill under the hot air opening in the left wall
ROOF_D = (-6643.0, -5717.5, -4785.0, -2560.0, -2250.0, -900.0, 450.0, 993.0)     # joints between roof sections, driven room
GB_FAN = (-190.0, 2900.0)                     # gearbox end extract fan, x and z
# cable entries in the right walls: middle x, middle z, width, height
TRAY = {"driven, gearbox end": (-680.0, 3150.0, 300.0, 200.0), "driven, exciter end": (-4997.4, 3150.0, 300.0, 200.0), "turbine": (2600.0, 3300.0, 300.0, 200.0)}
CPL = (-723.8, 1029.8)                        # opening in the gearbox end wall, along Y: coupling, oil pump and its pipes
BLEED_Y, BLEED_Z = (-305.0, 305.0), 3150.0     # bleed air sleeves from the exhaust collector through the rear wall
BLEED_OD, BLEED_R = 486.0, 285.0              # sleeve over its insulation jacket as drawn in parts/exhaust.py, radius of the hole in the panel
BLEED_PINS = [(float(y), z) for y in (-630, -420, -210, 0, 210, 420, 630) for z in (2838.0, 3462.0)] + [(sg * 630.0, z) for sg in (-1, 1) for z in (3046.0, 3254.0)] + [(0.0, 2940.0), (0.0, 3360.0)]
RUN_X = 3980.0                                # hoist beam
OPEN_R = 700.0                                # exhaust opening in the rear wall

# Pipe openings. Each is wider than the pipe flanges, so a flanged pipe section can be drawn out once the cover strips are off.
# cut: (middle x, middle z, width, height); out: outline of the strips; split: joints between strips, which run through the pipe
# centres (axis "z": level joints); pipes: (x, z, NPS at the wall, seal: 0 full ring, 1 thin ring, 2 boot on a bend); pins: strip screws. The oil pipes of the driven room
# are where parts/lube.py brings them through the wall, which is not at the bearing nozzles: they share a rack inside the room.
SERV = {
    "engine oil and start": NS(e=TC, side="-Y", axis="z", cut=(3497.0, 1200.0, 490.0, 270.0), out=(3225.0, 3762.0, 1035.0, 1365.0), split=(1150.0, 1250.0),
        pipes=[(3300.0, 1250.0, 1.5, 0), (3450.0, 1150.0, 2, 0), (3600.0, 1250.0, 1, 0), (3700.0, 1150.0, 1.5, 0)],
        pins=[(x, z) for z in (1050.0, 1350.0) for x in (3265.0, 3410.0, 3555.0, 3700.0)] + [(3241.0, 1200.0), (3749.0, 1200.0)]),
    "fuel gas and water": NS(e=TC, side="-Y", axis="z", cut=(4135.0, 1562.5, 410.0, 405.0), out=(3900.0, 4370.0, 1330.0, 1795.0), split=(1450.0, 1650.0),
        pipes=[(4050.0, 1650.0, 3, 0), (4250.0, 1450.0, 1.5, 0)],
        pins=[(x, z) for z in (1345.0, 1780.0) for x in (3930.0, 4135.0, 4340.0)] + [(x, z) for x in (3915.0, 4355.0) for z in (1510.0, 1590.0)]),
    "oil supply": NS(e=DC, side="-Y", axis="z", cut=(-3980.0, 2200.0, 236.0, 236.0), out=(-4123.0, -3837.0, 2057.0, 2343.0), split=(2200.0,),
        pipes=[(-3980.0, 2200.0, 4, 0)], pins=[(x, z) for x in (-4090.0, -3980.0, -3870.0) for z in (2069.0, 2331.0)], tubes=[(-4075.0, 2115.0), (-3885.0, 2115.0)]),        # tubes: jacking oil to the generator bearings
    "shaft-driven pump line": NS(e=DC, side="-Y", axis="z", cut=(-4315.0, 2580.0, 230.0, 236.0), out=(-4442.0, -4172.0, 2437.0, 2723.0), split=(2580.0,),
        pipes=[(-4360.0, 2580.0, 4, 1)], pins=[(x, z) for x in (-4400.0, -4315.0, -4230.0) for z in (2449.0, 2711.0)]),
    "pump suction": NS(e=DC, side="-Y", axis="z", cut=(222.0, 1000.0, 288.0, 288.0), out=(53.0, 380.0, 831.5, 1169.0), split=(985.0,),
        pipes=[(250.0, 985.0, 6, 2)], pins=[(x, z) for x in (100.0, 222.0, 344.0) for z in (843.0, 1157.0)]),
    "cooler pipes, left": NS(e=DC, side="-Y", axis="z", cut=(-876.0, 951.25, 400.0, 237.5), out=(-1101.0, -657.0, 822.0, 1095.0), split=(895.0,),
        pipes=[(-785.0, 895.0, 4, 1), (-960.0, 895.0, 4, 1)], pins=[(x, 1082.5) for x in (-1060.0, -876.0, -692.0)] + [(-1089.0, 862.0), (-665.0, 862.0)]),
    "cooler pipes, right": NS(e=DC, side="+Y", axis="x", cut=(-761.0, 1145.0, 230.0, 506.0), out=(-890.0, -621.0, 867.0, 1423.0), split=(-785.0,),
        pipes=[(-785.0, 1010.0, 4, 0), (-785.0, 1280.0, 4, 0)], pins=[(x, z) for x in (-835.0, -720.0) for z in (879.5, 1410.5)] + [(-633.0, z) for z in (980.0, 1145.0, 1310.0)]),
}
BUS = (-4580.0, -3220.0, 1470.0, 2530.0)      # outside of the generator bus duct where it crosses the right wall: x, z
TRUNNION = (-4500.0, -2750.0, 2780.0)         # lifting trunnions on the right side of the generator frame: two x, z
DRAIN = (-5925.0, 1003.5, 12)                 # gravity drain header: x, z, NPS. Welded pipe, so its hole is only just larger
ROOF_VENT = (-1045.0, 1868.0, 3)              # oil mist vent through the roof: x, y, NPS
CO2_PIPE = [(4640.0, 1), (4790.0, 0.75)]      # main and extended discharge: x, NPS. Schedule 80, Class 600 like the lines from the rack
CO2_LOW, CO2_HIGH = 1450.0, 3000.0            # height of the wall sleeves, and of the flanges that meet the pipes from the rack

SIDES = {"+Y": ((0, 1, 0), (-1, 0, 0)), "-Y": ((0, -1, 0), (1, 0, 0)), "-X": ((-1, 0, 0), (0, -1, 0)), "+X": ((1, 0, 0), (0, 1, 0))}
OUTWARD = {"+Y": (0, 1300, 0), "-Y": (0, -1300, 0), "-X": (-1300, 0, 0), "+X": (450, 0, 0), "front": (-450, 0, 0)}
UP = (0, 0, 2200)


class Enclosure(Sub):
    """Subsystem drawn with a lighter screen mesh: small holes show 6 sides on screen. The saved CAD keeps true circles."""

    def _publish(self, it):
        tol = it.tol or min(max(it.shape.bounding_box().diagonal / 1000, 0.06), 2.5)
        v, n, t = live.mesh(it.shape, tol, 1.05)
        live.write_part(self.key, it.pn, dict(name=it.name, spec=it.spec, finish=it.finish, mass=round(it.mass, 5), note=it.note, cover=it.cover, explode=it.explode), v, n, t, it.mats)
        it.dirty = False


class Tag:
    """Standard hardware with its own part number suffix, so it hides and travels with the covers it holds."""

    def __init__(self, s, tag, explode=(0, 0, 0), cover=True):
        self.s, self.tag, self.explode, self.cover = s, tag, explode, cover

    def std(self, pn, name, make, locs, *, mat, explode=None, kind="std", note=""):
        it = self.s.std(f"{pn}-{self.tag}", name, make, locs, mat=mat, explode=self.explode, kind=kind, note=note)
        if it is not None:
            it.cover = self.cover
        return it


# ================================================================ placement on walls
def at(e, side, u, v, w=0.0, inside=False) -> Location:
    """Point on a wall face of the frame. u is the global X or Y along the wall, v the height, w the distance toward the viewer."""
    n, x = SIDES[side]
    k = "xy"[abs(n[1])]
    c = getattr(e, k + ("1" if n[0] + n[1] > 0 else "0"))
    if inside:
        c -= e.H * (n[0] + n[1])
        n, x = tuple(-a for a in n), tuple(-a for a in x)
    c += w * (n[0] + n[1])
    return frame((c, u, v) if k == "x" else (u, c, v), n, x)


def lx(side, inside=False):
    """+1 when local x runs with the global axis along the wall."""
    x = SIDES[side][1]
    return (x[0] + x[1]) * (-1 if inside else 1)


def spread(length, pitch):
    """Evenly spaced values centred on zero, no further apart than pitch."""
    n = max(1, math.ceil(length / pitch - 1e-6))
    return [round(-length / 2 + length * i / n, 3) for i in range(n + 1)]


def around(w, h, pitch, x0=0.0, y0=0.0):
    """Points round a w x h rectangle, one on every corner."""
    p = [(x, y) for y in (-h / 2, h / 2) for x in spread(w, pitch)]
    p += [(x, y) for x in (-w / 2, w / 2) for y in spread(h, pitch)[1:-1]]
    return [(round(x + x0, 3), round(y + y0, 3)) for x, y in p]


# ================================================================ sheet metal shapes
def rring(o, i, z0, z1) -> Solid:
    """Flat rectangular ring. o and i are (x0, x1, y0, y1)."""
    w = lambda r: Wire.make_polygon([(r[0], r[2], z0), (r[1], r[2], z0), (r[1], r[3], z0), (r[0], r[3], z0)], close=True)
    return Solid.extrude(Face(w(o), [w(i)]), Vector(0, 0, z1 - z0))


def grow(r, d):
    return (r[0] - d, r[1] + d, r[2] - d, r[3] + d)


def yz(pts, x0, x1) -> Solid:
    """Prism from an outline in (Y, Z), between two X positions."""
    return Solid.extrude(Face(Wire.make_polygon([(x0, y, z) for y, z in pts], close=True)), Vector(x1 - x0, 0, 0))


def xz(pts, y0, y1) -> Solid:
    """Prism from an outline in (X, Z), between two Y positions."""
    return Solid.extrude(Face(Wire.make_polygon([(x, y0, z) for x, z in pts], close=True)), Vector(0, y1 - y0, 0))


def bar(d, p, n, length) -> Solid:
    """Round bar of diameter d from p along n."""
    return rod(d, length).moved(frame(p, n))


def _tool(c, z0, z1, off=0.0):
    """Solid that cuts an opening. c is ("c", x, y, dia, 0) or ("r", x, y, width, height). ("p", x, y, dia, depth) is a round pocket in
    the room side of an outside panel."""
    k, x, y, a, b = c
    if k == "c":
        return Solid.make_cylinder(a / 2 + off, z1 - z0).moved(Location((x, y, z0)))
    return box(x - a / 2 - off, x + a / 2 + off, y - b / 2 - off, y + b / 2 + off, z0, z1)


def _collar(c, z0, z1, t=2.0):
    """Sheet lining an opening through the depth of a panel."""
    k, x, y, a, b = c
    if k == "c":
        return tube(a + 2 * t, a, z1 - z0).moved(Location((x, y, z0)))
    r = (x - a / 2, x + a / 2, y - b / 2, y + b / 2)
    return rring(grow(r, t), r, z0, z1)


def stiff_at(h):
    """Heights of the stiffeners across a panel, no more than 640 mm apart."""
    n = max(1, math.ceil(h / 640))
    return [round(-h / 2 + h * i / n, 2) for i in range(1, n)]


# ================================================================ wall panels
#  Outside panels: the outer sheet laps the frame and is screwed on from outside.
#  Inside panels: for walls with another machine close behind them; an inner flange laps the frame and is screwed from the room.
def _levels(T, g, s, inside):
    """Panel levels along z: outer sheet from, outer sheet to, room side face."""
    return (g + 3.5 - T, g + 3.5 - T + s, g + 3.5) if inside else (g, g + s, g + s - T)


def _webs(a, stiff, base, d, keep):
    """L shaped stiffeners standing on the outer sheet at z = base and reaching keep along d."""
    out = []
    for y in stiff:
        p, q = sorted((base, base + d * keep))
        out.append(box(-a, a, y - 1, y + 1, p, q))
        p, q = sorted((base + d * keep, base + d * (keep - 2)))
        out.append(box(-a, a, y + 1, y + 25, p, q))
    return out


@memo
def panel_case(w, h, T, g, s, f, inside, stiff, cuts, screws, dh, extra=()):
    """Welded casing of one wall panel: outer sheet, edge channels, stiffeners and collars round openings."""
    a, b = w / 2 - 2, h / 2 - 2
    body, big = (-a, a, -b, b), (-w / 2 - f, w / 2 + f, -h / 2 - f, h / 2 + f)
    z0, z1, zr = _levels(T, g, s, inside)
    lip = min(22.0, a - 25, b - 25)
    if inside:
        parts = [box(-a, a, -b, b, z0, z1), rring(body, grow(body, -2), z1, g + 2), rring(big, grow(body, -lip), g, g + 2)]
        parts += _webs(a - 1, stiff, z1, 1, T - 30)
        c0, c1 = z1, g + 2
    else:
        parts = [box(*big, z0, z1), rring(body, grow(body, -2), zr + 1.5, z0), rring(grow(body, -1), grow(body, -lip), zr + 1.5, zr + 3.5)]
        parts += _webs(a - 1, stiff, z0, -1, T - 30)
        c0, c1 = zr + 1.5, z0
    r = fuse(*parts)
    pockets, cuts = [c for c in cuts if c[0] == "p"], [c for c in cuts if c[0] != "p"]
    if pockets:
        r = cut(r, *[Solid.make_cylinder(c[3] / 2 + 3, c[4] + 8).moved(Location((c[1], c[2], zr - 5))) for c in pockets])
    if cuts:
        r = cut(r, *[_tool(c, min(z0, zr) - 5, max(z1, zr) + 5) for c in cuts])
        r = fuse(r, *[_collar(c, c0, c1) for c in cuts])
    r = holes(r, [Location((x, y, 30)) for x, y in screws], dh, depth=60)
    return holes(r, [Location((x, y, 30)) for x, y, _ in extra], extra[0][2], depth=60) if extra else r


@memo
def panel_wool(w, h, T, g, s, inside, stiff, cuts, extra=()):
    """Mineral wool slab, cut round the stiffeners, openings and the rivet nuts of whatever is screwed to the outer sheet."""
    a, b = w / 2 - 4, h / 2 - 4
    z0, z1, zr = _levels(T, g, s, inside)
    lo, hi = (z1, g) if inside else (zr + 3.5, z0)
    webs = _webs(w, stiff, z1 if inside else z0, 1 if inside else -1, T - 30)
    pits = [Solid.make_cylinder(7, 24).moved(Location((x, y, hi - 23))) for x, y, _ in extra]
    pits += [Solid.make_cylinder(c[3] / 2 + 2, c[4] + 7).moved(Location((c[1], c[2], zr - 5))) for c in cuts if c[0] == "p"]
    cuts = [c for c in cuts if c[0] != "p"]
    return cut(box(-a, a, -b, b, lo, hi), *webs, *pits, *[_tool(c, lo - 1, hi + 1, 2.0) for c in cuts])


@memo
def panel_liner(w, h, T, g, s, inside, cuts):
    """Perforated inner sheet, drawn without its holes."""
    a, b = w / 2 - 2, h / 2 - 2
    zr = _levels(T, g, s, inside)[2]
    lo, hi = (zr - 1.5, zr) if inside else (zr, zr + 1.5)
    r = cut(box(-a, a, -b, b, lo, hi), *[Solid.make_cylinder(c[3] / 2, 9).moved(Location((c[1], c[2], lo - 3))) if c[0] == "p" else _tool(c, lo - 1, hi + 1) for c in cuts])
    cups = [f for c in cuts if c[0] == "p" for f in (tube(c[3] + 3, c[3], c[4]).moved(Location((c[1], c[2], zr))), rod(c[3] + 3, 1.5).moved(Location((c[1], c[2], zr + c[4]))))]
    return fuse(r, *cups) if cups else r


@memo
def edge_gasket(w, h, g, f, screws, dh):
    """Closed cell rubber strip between panel edge and frame."""
    r = (-w / 2, w / 2, -h / 2, h / 2)
    q = dh / 2
    return cut(rring(grow(r, f - 2), grow(r, 1), 0, g), *[box(x - q, x + q, y - q, y + q, -1, g + 1) for x, y in screws])


@memo
def tube_member(a, b, t, ln, hl):
    """Hollow section along +Z with rivet nut holes. hl holds (x, y, z, nx, ny, hexagon point along the tube or across it, thread)."""
    tools = [nut_hole(d, t).moved(frame((x, y, z), (nx, ny, 0), (0, 0, 1) if up else (-ny, nx, 0))) for x, y, z, nx, ny, up, d in hl]
    return cut(hss(a, b, t, ln), *tools)


def hexagon(af, h) -> Solid:
    r = af / math.sqrt(3)
    return extrude_poly([(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)], h)


def nut_hole(d, t) -> Solid:
    """Hexagon hole through a wall of thickness t behind local z = 0. The hexagon stops the rivet nut turning."""
    return hexagon(RIVNUT[d][0], t + 6).moved(Location((0, 0, -t - 5)))


def rivet_nut(d):
    od, fl, tf, ln = RIVNUT[d]
    body = hexagon(od, ln).moved(Location((0, 0, -ln))) if d > 6 else rod(od, ln).moved(Location((0, 0, -ln)))
    return cut(fuse(body, rod(fl, tf)), rod(d, ln + tf + 2).moved(Location((0, 0, -ln - 1))))


class Walls:
    """Collects bays, screws and frame holes for both rooms before anything is drawn."""

    def __init__(self):
        self.panels, self.seats, self.nuts, self.members, self.caps = {}, defaultdict(list), defaultdict(list), [], []

    def screw(self, e, loc, stack, d=None, ln=None):
        """One screw into a rivet nut set in the frame. loc is on the frame face; stack is the thickness clamped on it."""
        d = d or e.d
        self.nuts[d].append(loc)
        self.seats[(d, ln or e.Ls)].append(loc * Location((0, 0, stack)))

    def panel(self, e, side, u0, u1, v0, v1, what="Wall panel", cuts=(), inside=False, note="", extra=(), skip=None):
        """Fill the bay u0 to u1, v0 to v1. cuts and extra holes are given in global wall positions."""
        w, h = round(u1 - u0, 2), round(v1 - v0, 2)
        uc, vc, k = (u0 + u1) / 2, (v0 + v1) / 2, lx(side, inside)
        lc = tuple((c[0], round(k * (c[1] - uc), 2), round(c[2] - vc, 2), *c[3:]) for c in cuts)
        ex = tuple((round(k * (p - uc), 2), round(q - vc, 2), d) for p, q, d in extra)
        loc = at(e, side, uc, vc, inside=inside)
        f = e.fi if inside else e.f
        pts = tuple(around(w + f, h + f, PITCH[e.tag]))
        if skip:                                               # (u, v) of a corner where something else is in the way of the screw
            pts = tuple(q for q in pts if math.hypot(q[0] - k * (skip[0] - uc), q[1] - (skip[1] - vc)) > 40)
        for x, y in pts:
            self.screw(e, loc * Location((x, y, 0)), e.g + (2.0 if inside else e.s))
        self.panels.setdefault((e.tag, side, inside, w, h, lc, ex, what, note), (e, pts, []))[2].append(loc)

    def member(self, name, sec, p0, p1, up=(0, 0, 1), note="", **kw):
        """Hollow section from p0 to p1. sec is (width, depth along up, wall)."""
        self.members.append((name, sec, p0, p1, up, note, kw))

    def cap(self, name, p, n, a, b, t=10.0):
        """Plate closing a tube end. p is the middle of its outer face, n outward, b its height."""
        self.caps.append((name, frame(p, n, (n[1], -n[0], 0) if n[1] else (0, n[0], 0)), a, b, t))

    # ------------------------------------------------ drawing
    def draw_frame(self, s):
        """Cut every member's rivet nut holes, then give members that come out identical one part number."""
        pts = [(q, d) for d, lst in self.nuts.items() for q in lst]
        P = np.array([tuple(q.position) for q, _ in pts])
        N = np.array([tuple((q * Location((0, 0, 1))).position - q.position) for q, _ in pts])
        X = np.array([tuple((q * Location((1, 0, 0))).position - q.position) for q, _ in pts])
        thread = [d for _, d in pts]
        used, group = np.zeros(len(pts), int), {}
        for name, (a, b, t), p0, p1, up, note, kw in self.members:
            loc, ln = along(p0, p1, up)
            M = live.loc_matrix(loc)
            q, n, h = (P - M[:3, 3]) @ M[:3, :3], N @ M[:3, :3], X @ M[:3, :3]
            on_x = (abs(abs(q[:, 0]) - a / 2) < 0.05) & (q[:, 0] * n[:, 0] > 0.45 * a) & (abs(q[:, 1]) < b / 2)
            on_y = (abs(abs(q[:, 1]) - b / 2) < 0.05) & (q[:, 1] * n[:, 1] > 0.45 * b) & (abs(q[:, 0]) < a / 2)
            on = (q[:, 2] > 0) & (q[:, 2] < ln) & (on_x | on_y)
            used += on
            hl = tuple(sorted((*(round(float(v), 1) for v in q[i]), round(float(n[i, 0])), round(float(n[i, 1])), int(abs(h[i, 2]) > 0.5), thread[i]) for i in np.flatnonzero(on)))
            group.setdefault((name, a, b, t, round(ln, 2), hl, note, tuple(sorted(kw.items()))), []).append(loc)
        lids = {}
        for name, loc, a, b, t in self.caps:
            M = live.loc_matrix(loc)
            q, n = (P - M[:3, 3]) @ M[:3, :3], N @ M[:3, :3]
            on = (abs(q[:, 2]) < 0.05) & (n[:, 2] > 0.9) & (abs(q[:, 0]) < a / 2) & (abs(q[:, 1]) < b / 2)
            used += on
            lids.setdefault((name, a, b, t, tuple(sorted((round(float(q[i, 0]), 1), round(float(q[i, 1]), 1), thread[i]) for i in np.flatnonzero(on)))), []).append(loc)
        lost = np.flatnonzero(used != 1)
        if len(lost):
            raise ValueError("screws that miss the frame or hit two members: " + "; ".join(f"{P[i].round(1).tolist()} on {used[i]}" for i in lost[:12]))
        for (name, a, b, t, ln, hl, note, kw), locs in group.items():
            s.add(name, tube_member(a, b, t, ln, hl), locs, mat="A500C", note=note, spec=f"HSS {a:.0f} x {b:.0f} x {t:g}, ASTM A500 Grade C, painted", **dict(kw))
        for (name, a, b, t, hl), locs in lids.items():
            s.add(name, cut(box(-a / 2, a / 2, -b / 2, b / 2, -t, 0), *[nut_hole(d, t).moved(Location((x, y, 0))) for x, y, d in hl]), locs, mat="A36")

    def draw_panels(self, s):
        for (tag, side, inside, w, h, lc, ex, what, note), (e, pts, locs) in self.panels.items():
            st, size = tuple(stiff_at(h)), f"{w:.0f} x {h:.0f}"
            kw = dict(cover=True, explode=OUTWARD["front" if (tag == "T" and side == "-X") else side])
            why = f"{e.s:g} mm outer sheet with welded edge channels, for the {e.room}."
            if inside:
                why += " Screwed on from inside, because there is no room to reach it from outside."
            s.add(f"{what} {size}: casing", panel_case(w, h, e.T, e.g, e.s, e.fi if inside else e.f, inside, st, lc, pts, clearance(e.d), ex), locs, mat="PANEL", note=note or why, **kw)
            wool, lin = panel_wool(w, h, e.T, e.g, e.s, inside, st, lc, ex), panel_liner(w, h, e.T, e.g, e.s, inside, lc)
            if what == "Exhaust opening panel":                 # room for the ring that the seal clamps to
                wool = cut(wool, tube(2 * 744.5, 2 * 711.5, 20).moved(Location((0, 0, e.g + 3.5 - 14))))
                lin = holes(lin, circle(36, 728, origin=(0, 0, 20), axis=(0, 0, 1), ref=(0, 1, 0)), 11, depth=40)
            elif inside and ex:
                lin = holes(lin, [Location((x, y, 20)) for x, y, _ in ex], RIVNUT[6][0], depth=40)
            s.add(f"{what} {size}: mineral wool", wool, locs, mat="WOOL", **kw)
            s.add(f"{what} {size}: perforated liner", lin, locs, mat="GALV", mass=lin.volume * 7850e-9 * 0.67,
                  note="Perforated with 3 mm holes on 5 mm centres, 33 % open, so sound reaches the wool. The holes are not drawn.", **kw)
            s.add(f"{what} {size}: edge gasket", edge_gasket(w, h, e.g, e.fi if inside else e.f, pts, RIVNUT[e.d][1] + 1), locs, mat="RUBBER", **kw)

    def draw_screws(self, s):
        for d, locs in self.nuts.items():
            s.std(f"RN-M{d}", f"Rivet nut M{d}, flat head, hexagon body", lambda: rivet_nut(d), locs, mat="8.8", note="Set in the frame tube so a panel screw has a full thread to pull on.")
        for (d, ln), locs in self.seats.items():
            bolts(Tag(s, "PN"), d, locs, L=ln, nut=False)          # panel screws hide together with the panels


# ================================================================ frame and bays
WELD = "Shop welded into the wall frame. The bottom rail is seal welded to the top of the baseplate."
EXIT = ("Comes off for an engine change. Take off first: high speed coupling spacer, both inlet cone halves, bellmouth with its seal, exhaust seal and diffuser adapter ring, "
        "left engine mount and pipe spools. Then the middle of the front left post. The engine keeps its front stub shaft, is 2,556 mm long and has 40 mm or more to spare at each end.")
CORNER_Z = (1000.0, 3230.0)                   # joints of the front left post: its middle part unbolts to let the front stub shaft past
BACK = (2186.0, 2216.0, -1395.0, -1245.0)     # bar in the gap before the plenum that carries the corner while the post is out
LOOSE = "Undo the splice plates on the room side and lift it away. " + EXIT
STUD = "Gives the inside panels an edge to screw to, clear of the side wall."


def turbine_frame(w: Walls):
    e, sq = TC, (TC.H, TC.H, TC.t)
    hh, m = e.H / 2, w.member
    ya, yb = e.y0 + hh, e.y1 - hh
    xa, xb = e.x0 + hh, e.x1 - hh
    zb, zc = e.z0 + hh, (e.ze + e.zt) / 2
    for y in (ya, yb):
        m("Turbine room bottom rail, long", sq, (e.xi0, y, zb), (e.xi1, y, zb), note=WELD)
        m("Turbine room eave beam", e.eave, (e.x0 + 10, y, zc), (e.x1 - 10, y, zc), note="Spans the full length so the whole left wall below it can be opened. Carries the roof and one end of the hoist beam.")
        for x in (xa, xb):
            if x == xa and y == ya:
                za, zc_ = CORNER_Z
                m("Front left post, foot", sq, (x, y, e.z0), (x, y, za), (0, 1, 0), note=WELD)
                m("Front left post, removable", sq, (x, y, za), (x, y, zc_), (0, 1, 0), note=LOOSE)
                m("Front left post, head", sq, (x, y, zc_), (x, y, e.ze), (0, 1, 0), note="Welded to the eave beam and the front portal. Stays when the middle part comes out.")
            else:
                m("Turbine room corner post", sq, (x, y, e.z0), (x, y, e.ze), (0, 1, 0), note=WELD)
            w.cap("Eave beam end cap, turbine room", (e.x0 if x == xa else e.x1, y, zc), (-1 if x == xa else 1, 0, 0), *e.eave[:2])
    for x in (xa, xb):
        m("Turbine room bottom rail, cross", sq, (x, e.yi0, zb), (x, e.yi1, zb), note=WELD)
    for x in (xa, 2697.0, 3808.6, xb):
        m("Turbine room roof beam", sq, (x, e.yi0, e.zt - hh), (x, e.yi1, e.zt - hh), note="The three roof sections meet over the two middle beams.")
    # front portal against the plenum aft wall
    m("Front portal post", sq, (xa, 1190.8, e.zr), (xa, 1190.8, e.zt - e.H), (0, 1, 0), note="The inlet plenum aft wall closes the opening beside this post.")
    m("Front portal header", sq, (xa, e.yi0, 3395.8), (xa, 1140.0, 3395.8))
    m("Corner stud", (e.H, 50.8, e.t), (xa, e.yi0 + 25.4, 3446.6), (xa, e.yi0 + 25.4, e.zt - e.H), (0, 1, 0), note=STUD)
    for y, z0, z1 in ((e.yi0 + 25.4, e.zr, 1864.0), (e.yi0 + 25.4, 1961.0, e.zt - e.H), (e.yi1 - 25.4, e.zr, e.zt - e.H)):
        m("Corner stud", (e.H, 50.8, e.t), (xb, y, z0), (xb, y, z1), (0, 1, 0), note=STUD)       # gap on the left: a rail splice plate sits there
    # rear wall, framed round the exhaust opening
    for y in (-800.8, 800.8):
        m("Rear wall post", sq, (xb, y, e.zr), (xb, y, e.zt - e.H), (0, 1, 0))
    for z in (1149.2, 2750.8):
        m("Rear wall rail", sq, (xb, -750.0, z), (xb, 750.0, z))
    # right wall
    for x in (3392.4, 4504.0):
        m("Right wall post", sq, (x, yb, e.zr), (x, yb, e.ze), (0, 1, 0))
    m("Rail over right door", sq, (3443.2, yb, 3002.4), (4453.2, yb, 3002.4))
    # left wall: everything between the corner posts comes out
    for x in (3178.8, 3808.6):
        m("Left wall post, removable", sq, (x, ya, e.zr), (x, ya, e.ze), (0, 1, 0), note=LOOSE)
    for (x0, x1), z in ((TB_L[0], 3002.4), (TB_L[1], 1912.4), (TB_L[2], 1912.4)):
        m("Left wall rail, removable", sq, (x0, ya, z), (x1, ya, z), note=LOOSE)


def turbine_splices(w: Walls, s=None):
    """Plates on the room side that hold the removable posts and rails. First call collects the screws, second draws."""
    e = TC
    jobs = [("Post splice plate", (90, 200), [(0, -78), (0, -35), (0, 35), (0, 78)], [(x, z) for x in (3178.8, 3808.6) for z in (e.zr, e.ze)] + [(2285.8, z) for z in CORNER_Z]),
            ("Rail splice plate", (180, 90), [(-72, 0), (-32, 0), (32, 0), (72, 0)], [(2331.6, 3002.4), (3128.0, 3002.4), (3229.6, 1912.4), (4869.4, 1912.4)]),
            ("Rail splice plate, double", (312, 90), [(-131, 0), (-86, 0), (-25, 0), (25, 0), (86, 0), (131, 0)], [(3808.6, 1912.4)])]
    for name, (a, b), hl, spots in jobs:
        locs = [at(e, "-Y", x, z, inside=True) for x, z in spots]
        if s is None:
            for q in locs:
                for x, y in hl:
                    w.screw(e, q * Location((x, y, 0)), 8.0, 12, 30)
        else:
            p = holes(box(-a / 2, a / 2, -b / 2, b / 2, 0, 8), [Location((x, y, 8)) for x, y in hl], 24.0)
            s.add(name, p, locs, mat="A36", note="Two screws each side of the joint. On the room side, so nothing is in the way of the outside panels.")


def turbine_panels(w: Walls):
    e, p = TC, w.panel
    lo, up = (e.zr, 1861.6), (1963.2, e.ze)
    # right wall
    p(e, "+Y", *TB_R[0], e.zr, e.ze, cuts=[("r", *TRAY["turbine"])], extra=entry_pins("turbine"), note="Has the cable entry for the turbine room near its top.")
    p(e, "+Y", *TB_R[1], 3053.2, e.ze)
    p(e, "+Y", *TB_R[2], e.zr, e.ze, cuts=[("c", x, CO2_LOW, OD[n] + 40, 0) for x, n in CO2_PIPE], note="Two carbon dioxide pipes pass through sealed sleeves low in this panel.")
    # left wall, all removable
    out = EXIT + " "
    p(e, "-Y", *TB_L[0], 3053.2, e.ze, note=out + "Fits over the narrow door.")
    p(e, "-Y", *TB_L[1], *lo, **opening(SERV["engine oil and start"]), note=out + "Opening for the engine oil and hydraulic start pipes.")
    p(e, "-Y", *TB_L[1], *up, note=out)
    p(e, "-Y", *TB_L[2], *lo, **opening(SERV["fuel gas and water"]), note=out + "Opening for the fuel gas and water pipes.")
    p(e, "-Y", *TB_L[2], *up, note=out)
    # front, beside and above the plenum
    p(e, "-X", 1241.6, e.yi1, e.zr, e.zt - e.H, what="Front wall panel")
    p(e, "-X", e.yi0 + 50.8, 1140.0, 3446.6, e.zt - e.H, what="Front wall panel", inside=True)
    # rear, screwed from the room: the exhaust collector stands 20 mm behind this wall
    zt = e.zt - e.H
    p(e, "+X", e.yi0 + 50.8, -851.6, e.zr, zt, what="Rear wall panel", inside=True)
    p(e, "+X", 851.6, e.yi1 - 50.8, e.zr, zt, what="Rear wall panel", inside=True)
    p(e, "+X", -750.0, 750.0, e.zr, 1098.4, what="Rear wall panel", inside=True)
    p(e, "+X", -750.0, 750.0, 2801.6, zt, what="Rear wall panel", inside=True, cuts=[("c", y, BLEED_Z, 2 * BLEED_R, 0) for y in BLEED_Y], extra=[(y, z, RIVNUT[6][0]) for y, z in BLEED_PINS],
      note="Two sleeves carry the engine's bleed air through this panel to the exhaust collector.")
    p(e, "+X", -750.0, 750.0, 1200.0, 2700.0, what="Exhaust opening panel", inside=True, cuts=[("c", L.Y_ENG, L.Z_CL, 2 * OPEN_R, 0)],
      extra=[(a, L.Z_CL + b, 11.0) for a, b in ((728.0, 0.0), (-728.0, 0.0), (0.0, 728.0), (0.0, -728.0))],
      note="The engine exhaust passes through the 1400 mm opening. The flexible seal closes the gap round it.")


def opening(sv):
    """Panel arguments for a pipe opening: the hole itself and the rivet nut holes for its cover strips."""
    return dict(cuts=[("r", *sv.cut)], extra=[(x, z, RIVNUT[6][0]) for x, z in sv.pins])


def entry_pins(k):
    """Rivet nut holes for a cable entry frame."""
    x, z = TRAY[k][:2]
    return [(x + a, z + b, RIVNUT[6][0]) for a, b in TRANSIT_PINS]


# ---------------------------------------------------------------- driven room
def driven_frame(w: Walls):
    e, sq = DC, (DC.H, DC.H, DC.t)
    hh, m = e.H / 2, w.member
    ya, yb = e.y0 + hh, e.y1 - hh
    xa, xb = e.x0 + hh, e.x1 - hh
    zb, zc = e.z0 + hh, (e.ze + e.zt) / 2
    corner = (e.H, 101.6, e.t)
    for y in (ya, yb):
        m("Driven room bottom rail, long", sq, (e.xi0, y, zb), (e.xi1, y, zb), note=WELD)
        for a, b in ([(e.x0, e.x1)] if y == yb else [(e.x0, DB_L[2][0]), (DB_L[2][1], e.x1)]):      # the hot air duct passes through the gap on the left
            m("Driven room eave beam", e.eave, (a + 6, y, zc), (b - 6, y, zc))
            for x, n in ((a, -1), (b, 1)):
                w.cap("Eave beam end cap, driven room", (x, y, zc), (n, 0, 0), *e.eave[:2], 6.0)
    m("Sill under the hot air opening", sq, (DB_L[2][0], ya, SILL_H - hh), (DB_L[2][1], ya, SILL_H - hh), note="Ties the two posts beside the hot air opening. The wall above it is left out so the duct can pass under the support steel.")
    m("Trimmer beam at the hot air box", e.eave, (DB_L[2][0], 1590.0, zc), (-3058.1, 1590.0, zc), note="Carries the roof edge beside the hot air box.")
    for x in (xa, xb):
        for y in (e.y0 + 50.8, e.y1 - 50.8):
            m("Driven room corner post", corner, (x, y, e.z0), (x, y, e.ze), (0, 1, 0), note=WELD)
    m("Driven room bottom rail, end", sq, (xa, DB_E[0][0], zb), (xa, DB_E[2][1], zb), note=WELD)
    for y0, y1 in ((DB_E[0][0], CPL[0] - e.H), (CPL[1] + e.H, DB_E[2][1])):
        m("Driven room bottom rail, gearbox end", sq, (xb, y0, zb), (xb, y1, zb), note="Stops each side of the coupling and oil pump opening.")
    for x in (xa, xb, *ROOF_D[1:-1], -3020.0):
        m("Driven room roof beam", e.eave, (x, e.yi0, zc), (x, e.yi1, zc))
    for bays, y, nm in ((DB_R, yb, "Right"), (DB_L, ya, "Left")):
        for (_, a), (b, _) in zip(bays, bays[1:]):
            m("Driven room wall post", sq, ((a + b) / 2, y, e.zr), ((a + b) / 2, y, e.ze), (0, 1, 0), note=WELD)
    for (_, a), (b, _) in zip(DB_E, DB_E[1:]):
        m("Driven room wall post", sq, (xa, (a + b) / 2, e.zr), (xa, (a + b) / 2, e.ze), (0, 1, 0), note=WELD)
    top = e.zr + DOOR_H + hh
    for a, b in (DB_R[1], DB_R[5]):
        m("Driven room rail over door", sq, (a, yb, top), (b, yb, top))
    m("Driven room rail over door", sq, (xa, DB_E[0][0], top), (xa, DB_E[0][1], top))
    for z in (1411.9, 2588.1):
        m("Rail at generator leads", sq, (DB_R[3][0], yb, z), (DB_R[3][1], yb, z), note="Frames the opening for the line and neutral bus duct.")
    for y in (CPL[0] - hh, CPL[1] + hh):
        m("Coupling opening post", sq, (xb, y, e.z0), (xb, y, e.ze), (0, 1, 0), note="The plenum front wall closes this opening. It leaves room for the high speed coupling and the shaft driven oil pump.")
    m("Coupling opening header", sq, (xb, CPL[0], 2688.1), (xb, CPL[1], 2688.1))


def driven_panels(w: Walls):
    e, p = DC, w.panel
    over = e.zr + DOOR_H + e.H
    for i, (a, b) in enumerate(DB_R):
        if i in (1, 5):
            p(e, "+Y", a, b, over, e.ze)
        elif i == 3:
            p(e, "+Y", a, b, e.zr, 1373.8)
            p(e, "+Y", a, b, 2626.2, e.ze, cuts=[("p", TRUNNION[0], TRUNNION[2], 250.0, 48.0)], note="A pocket in the lining clears the generator's lifting trunnion.")
        elif i == 6:
            p(e, "+Y", a, b, e.zr, e.ze, cuts=[("c", GB_FAN[0], GB_FAN[1], 520, 0), ("r", *TRAY["driven, gearbox end"]), ("r", *SERV["cooler pipes, right"].cut)],
              extra=[(x, z, RIVNUT[6][0]) for x, z in SERV["cooler pipes, right"].pins] + [(GB_FAN[0] + x, GB_FAN[1] + z, RIVNUT[6][0]) for x, z in GB_FAN_PINS] + entry_pins("driven, gearbox end"), note="Carries the gearbox end extract fan, a cable entry and the opening for the oil cooler pipes.")
        elif i == 2:
            p(e, "+Y", a, b, e.zr, e.ze, cuts=[("r", *TRAY["driven, exciter end"])], extra=entry_pins("driven, exciter end"), note="Cable entry for the exciter and generator instruments.")
        elif i == 4:
            p(e, "+Y", a, b, e.zr, e.ze, cuts=[("p", TRUNNION[1], TRUNNION[2], 250.0, 48.0)], note="A pocket in the lining clears the generator's lifting trunnion.")
        else:
            p(e, "+Y", a, b, e.zr, e.ze)
    holes_in = {2: ["shaft-driven pump line", "oil supply"], 5: ["cooler pipes, left"], 6: ["pump suction"]}
    for i, (a, b) in enumerate(DB_L):
        sv = [SERV[k] for k in holes_in.get(i, [])]
        if i == 0:
            p(e, "-Y", a, b, e.zr, e.ze, cuts=[("c", DRAIN[0], DRAIN[1], OD[DRAIN[2]] + 12, 0)], note="The main oil drain pipe passes through a sealed hole. The panel goes on before that pipe is welded.")
        elif sv:
            p(e, "-Y", a, b, e.zr, SILL_H - e.H if i == 2 else e.ze, cuts=[("r", *q.cut) for q in sv], extra=[(x, z, RIVNUT[6][0]) for q in sv for x, z in q.pins],
              note="Oil pipe opening: " + ", ".join(holes_in[i]) + ".")
        else:
            p(e, "-Y", a, b, e.zr, e.ze)
    p(e, "-X", *DB_E[0], over, e.ze)
    for q in DB_E[1:]:
        p(e, "-X", *q, e.zr, e.ze)
    p(e, "+X", DB_E[0][0], CPL[0] - e.H, e.zr, e.ze, what="Gearbox end wall panel", inside=True)
    p(e, "+X", CPL[1] + e.H, DB_E[2][1], e.zr, e.ze, what="Gearbox end wall panel", inside=True, skip=(CPL[1] + e.H, e.zr))         # a pipe support beam ends at this corner
    p(e, "+X", *CPL, 2726.2, e.ze, what="Gearbox end wall panel", inside=True)


# ================================================================ doors
#  Door axes: x to the right seen from outside, y up from the bottom of the bay, z outward from the face of the frame plate.
#  hand is +1 with the hinges on the +x side. All doors open outward, with the flow of people and against the fan suction.
SILL, HEAD, LEAF = 27.0, 2037.0, 70.0         # clear opening from and to, leaf thickness
DOORS = [NS(name="right", e=TC, side="+Y", bay=TB_R[1], v=TC.zr, hand=-1, jamb=65.0), NS(name="right", e=DC, side="+Y", bay=DB_R[1], v=DC.zr, hand=-1, jamb=65.0),
         NS(name="right", e=DC, side="+Y", bay=DB_R[5], v=DC.zr, hand=-1, jamb=65.0), NS(name="end", e=DC, side="-X", bay=DB_E[0], v=DC.zr, hand=1, jamb=65.0),
         NS(name="left", e=TC, side="-Y", bay=TB_L[0], v=TC.zr, hand=1, jamb=47.0)]
HINGE_Y = (135.0, 1050.0, 1965.0)               # between the frame screws
WIN = (-150.0, 150.0, 1350.0, 1750.0)


def _mx(h, x0, x1, y0, y1, z0, z1):
    """Box mirrored in x for the other hand."""
    a, b = sorted((h * x0, h * x1))
    return box(a, b, y0, y1, z0, z1)


def door_at(d) -> Location:
    return at(d.e, d.side, sum(d.bay) / 2, d.v, d.e.g + d.e.s)


def door_screws(w: Walls):
    for d in DOORS:
        bw = d.bay[1] - d.bay[0]
        base = at(d.e, d.side, sum(d.bay) / 2, d.v)
        for x, y in around(bw + d.e.f, DOOR_H + d.e.f, PITCH[d.e.tag], 0, DOOR_H / 2):
            w.screw(d.e, base * Location((x, y, 0)), d.e.g + d.e.s)


@memo
def door_case(bw, T, s, f, jamb, hand, screws, dh, hinge_y):
    """Welded door frame: face plate lapping the posts, and a hollow jamb round the opening."""
    a, cx, h = bw / 2 - 2, bw / 2 - jamb, 2100.0
    clear, body = (-cx, cx, SILL, HEAD), (-a, a, 2, h - 2)
    r = fuse(rring((-bw / 2 - f, bw / 2 + f, -f, h + f), clear, -s, 0), rring(body, grow(body, -2), -T + 2, -s), rring(grow(clear, 2), clear, -T + 2, -s), rring(body, clear, -T, -T + 2))
    r = holes(r, [Location((x, y, 20)) for x, y in screws], dh, depth=40)
    return holes(r, [Location((hand * (cx + 56), y + q, 5)) for y in hinge_y for q in (-40, 40)], 8, depth=20)


@memo
def door_leaf(lw, win, part):
    """Leaf casing, wool or liner. lw is half the leaf width; the outer skin laps the frame by 28 mm to press on the seal."""
    body, x0 = (-lw, lw, 36.0, 2031.0), 8.0 - LEAF
    zi = 10.0 - LEAF
    c = ("r", (win[0] + win[1]) / 2, (win[2] + win[3]) / 2, win[1] - win[0], win[3] - win[2])
    ribs = (520.0, 1000.0, 1880.0)
    webs = [box(-lw + 1, lw - 1, y - 1, y + 1, -42, 8) for y in ribs] + [box(-lw + 1, lw - 1, y + 1, y + 25, -42, -40) for y in ribs]
    if part == "case":
        r = fuse(box(-lw - 28, lw + 28, 34, 2059, 8, 10), rring(body, grow(body, -2), zi + 1.5, 8), rring(grow(body, -1), grow(body, -22), zi + 1.5, zi + 3.5), *webs)
        return fuse(cut(r, _tool(c, -80, 20)), _collar(c, zi + 1.5, 8))
    if part == "wool":
        q = grow(body, -4)
        return cut(box(*q, zi + 3.5, 8), *webs, _tool(c, -80, 20, 2.0))
    return cut(box(*body, zi, zi + 1.5), _tool(c, -80, 20))


@memo
def hinge_parts(hand):
    """Three-knuckle lift-off hinge. Pin along local Y at (0, 0). Returns frame leaf, door leaf."""
    knob = lambda y0, y1: Solid.make_cylinder(10, y1 - y0).moved(frame((0, y0, 0), (0, 1, 0)))
    bore = Solid.make_cylinder(5, 200).moved(frame((0, -100, 0), (0, 1, 0)))
    door = cut(fuse(_mx(hand, -88, -11, -60, 60, -11, -6), _mx(hand, -11, 0, -19.5, 19.5, -11, -6), knob(-19.5, 19.5)), bore)
    fr = [_mx(hand, 11, 46, -60, 60, -21, -4)] + [_mx(hand, 0, 11, y0, y1, -10, -4) for y0, y1 in ((-60, -20.5), (20.5, 60))] + [knob(-60, -20.5), knob(20.5, 60)]
    fr = holes(cut(fuse(*fr), bore), [Location((hand * 30, y, -4)) for y in (-40, 40)], 8)
    return Compound(children=[fr, door])


def doors(s):
    sets = defaultdict(list)
    for d in DOORS:
        sets[d.name].append(d)
    for name, grp in sets.items():
        d0 = grp[0]
        out, hand, bw = OUTWARD[d0.side], d0.hand, round(d0.bay[1] - d0.bay[0], 2)
        cx = bw / 2 - d0.jamb
        lw, q = cx - 6, [door_at(d) for d in grp]
        tag = f"{name} door" + ("s" if len(grp) > 1 else "")
        wide = tuple(1.35 * v for v in out)
        fr, lf = dict(cover=True, explode=out), dict(cover=True, explode=wide)
        put = lambda nm, shape, mat, loc=None, **k: s.add(f"{nm}, {tag}", shape, [a * b for a in q for b in (loc or [Location()])], mat=mat, **{**lf, **k})
        for e in {id(d.e): d.e for d in grp}.values():
            qe = [door_at(d) for d in grp if d.e is e]
            pts = tuple(around(bw + e.f, DOOR_H + e.f, PITCH[e.tag], 0, DOOR_H / 2))
            nm = f"{tag}, {e.room}" if len({d.e.tag for d in grp}) > 1 else tag
            body = (-bw / 2 + 4, bw / 2 - 4, 4, DOOR_H - 4)
            s.add(f"Door frame, {nm}", door_case(bw, e.T, e.s, e.f, d0.jamb, hand, pts, clearance(e.d), HINGE_Y), qe, mat="PANEL", note=f"Clear opening {2 * cx:.0f} x {HEAD - SILL:.0f} mm.", **fr)
            s.add(f"Door frame wool, {nm}", rring(body, (-cx - 2, cx + 2, SILL - 2, HEAD + 2), -e.T + 2, -13), qe, mat="WOOL", **fr)
            s.add(f"Door frame gasket, {nm}", edge_gasket(bw, DOOR_H, e.g, e.f, tuple((x, round(y - DOOR_H / 2, 3)) for x, y in pts + (tuple((hand * (cx + 56), y + q_) for y in HINGE_Y for q_ in (-40, 40)) if cx + 56 > bw / 2 else ())), RIVNUT[e.d][1] + 1).moved(Location((0, DOOR_H / 2, -e.g - e.s))), qe, mat="RUBBER", **fr)
            s.add(f"Door threshold, {nm}", box(-cx, cx, SILL, SILL + 3, -e.T, 0), qe, mat="304L", **fr)
            s.add(f"Door closer track, {nm}", _mx(hand, lw - 430, lw - 60, 2044, 2066, -e.T - 26, -e.T), qe, mat="6061", kind="buy", **fr)
            arm = fuse(_mx(hand, lw - 350, lw - 170, 2030, 2036, -e.T - 24, -e.T - 6), rod(16, 32).moved(frame((hand * (lw - 180), 2004, -e.T - 15), (0, 1, 0))), rod(14, 14).moved(frame((hand * (lw - 340), 2030, -e.T - 15), (0, 1, 0))))
            s.add(f"Door closer arm, {nm}", arm, qe, mat="42CrMo4", kind="buy", **lf)
            root = DOOR_H + e.H / 2
            lip = [(-e.g - e.s, 0), (200, -36), (212, -62), (216, -61), (203.5, -32), (-e.g - e.s, 4)]
            can = Solid.extrude(Face(Wire.make_polygon([(-bw / 2 - 20, root + y, z) for z, y in lip], close=True)), Vector(bw + 40, 0, 0))
            s.add(f"Rain canopy, {nm}", can, qe, mat="A36", note="Welded to the rail above the door, in the strip between the two panel edges.", **fr)
        put("Door leaf casing", door_leaf(lw, WIN, "case"), "PANEL", note="70 mm thick. The fan suction pulls the skin onto the seal, so the seal gets tighter as the fans work harder.")
        put("Door leaf mineral wool", door_leaf(lw, WIN, "wool"), "WOOL")
        lin = door_leaf(lw, WIN, "liner")
        put("Door leaf perforated liner", lin, "GALV", mass=lin.volume * 7850e-9 * 0.67)
        x0, x1, y0, y1 = WIN
        put("Door window glass", box(x0 + 2, x1 - 2, y0 + 2, y1 - 2, 0, 10), "GLASS", [Location(), Location((0, 0, -60))], kind="buy", note="Two panes of 10 mm laminated safety glass with an air gap, so the window blocks as much noise as the wall.")
        put("Door window spacer", rring((x0 + 2, x1 - 2, y0 + 2, y1 - 2), (x0 + 12, x1 - 12, y0 + 12, y1 - 12), -50, 0), "6061")
        put("Door window bead", rring((x0 - 18, x1 + 18, y0 - 18, y1 + 18), (x0 + 12, x1 - 12, y0 + 12, y1 - 12), 0, 3), "PANEL", [Location((0, 0, 10)), Location((0, 0, -63))])
        so, si = cx + 19, cx + 5
        put("Door seal", extrude_poly([(-so, 34), (-si, 34), (-si, HEAD + 5), (si, HEAD + 5), (si, 34), (so, 34), (so, HEAD + 19), (-so, HEAD + 19)], 8), "RUBBER", kind="buy")
        put("Door bottom sweep", box(-lw, lw, 30, 36, -30, -18), "RUBBER", kind="buy")
        hx = hand * (cx + 26)
        knuckle = [Location((hx, y, 21)) for y in HINGE_Y]
        a, b = hinge_parts(hand).solids()
        a, b = (a, b) if a.volume > b.volume else (b, a)
        s.add(f"Hinge, frame leaf, {tag}", a, [g * k for g in q for k in knuckle], mat="42CrMo4", kind="buy", **fr)
        put("Hinge, door leaf", b, "42CrMo4", knuckle, kind="buy", note="Welded to the door skin.")
        put("Hinge pin", fuse(rod(10, 122).moved(frame((0, -61, 0), (0, 1, 0))), rod(15, 4).moved(frame((0, 61, 0), (0, 1, 0)))), "A2-70", knuckle, kind="buy", note="Lifts out so the leaf can be taken off.")
        bolts(Tag(s, f"D{name[0].upper()}", out), 8, [g * Location((hand * (cx + 56), y + o, 17)) for g in q for y in HINGE_Y for o in (-40, 40)], L=25, nut=False, washers=False, cap=True)
        # panic bar: push anywhere on it and both latches let go
        put("Panic bar latch case", _mx(hand, -lw + 20, -lw + 90, 910, 1100, -105, -60), "304L", kind="buy")
        put("Panic bar end bracket", _mx(hand, lw - 90, lw - 40, 975, 1035, -105, -60), "304L", kind="buy")
        put("Panic bar push pad", _mx(hand, -lw + 90, lw - 90, 985, 1025, -100, -72), "304L", kind="buy", finish="red", note="Push anywhere along it and the door opens. No key or handle is needed from inside.")
        put("Panic bar top rod", rod(12, 825).moved(frame((-hand * (lw - 55), 1100, -82), (0, 1, 0))), "304L", kind="buy")
        put("Panic bar top latch", fuse(_mx(hand, -lw + 30, -lw + 80, 1925, 2015, -100, -60), _mx(hand, -lw + 45, -lw + 65, 2015, 2034, -95, -75)), "304L", kind="buy")
        put("Panic bar side bolt", _mx(hand, -lw - 4, -lw + 20, 990, 1020, -95, -75), "304L", kind="buy")
        s.add(f"Latch strike, top, {tag}", _mx(hand, -lw + 35, -lw + 75, 2019, HEAD, -74.5, -64), q, mat="304L", kind="buy", **fr)
        s.add(f"Latch strike, side, {tag}", _mx(hand, -cx, -cx + 14, 975, 1035, -74.5, -64), q, mat="304L", kind="buy", **fr)
        put("Outside handle plate", _mx(hand, -lw + 30, -lw + 80, 900, 1120, 10, 18), "304L", kind="buy")
        lev = sweep_tube([(-hand * (lw - 55), 1040, 18), (-hand * (lw - 55), 1040, 58), (-hand * (lw - 185), 1040, 58)], 18, r=22)
        put("Outside handle", fuse(lev, rod(22, 6).moved(Location((-hand * (lw - 55), 950, 18)))), "304L", kind="buy", note="Lever and lock cylinder. The lock never stops anyone getting out.")
        put("Door closer body", _mx(hand, lw - 300, lw - 60, 1945, 2004, -118, -60), "A356", kind="buy")
        s.add(f"Door switch, {tag}", _mx(hand, -120, -50, 2017, HEAD, -84, -62), q, mat="A356", kind="buy", note="Shows in the control room that the door is open.", **fr)


# ================================================================ roofs
#  Each roof is a row of sections. The underside is level, the outer skin falls toward the gutter side. The support steel crosses
#  over some sections, so the joints are placed to leave the ones that have to come off clear: the turbine room hatch with the air
#  intake on it, and the two sections over the low speed coupling and the gearbox.
#  Section ends stand up 35 mm and are bolted face to face through a rubber strip, with a cap over the joint.
TR = NS(e=TC, y0=-1350.0, y1=1850.0, zb=TC.zt + TC.g, high=4032.0, fall=-0.015, s=3.0, skirt=3735.0, pin=3800.0, up=35.0, joints=(2697.0, 3808.6), ends=(2221.0, 4980.0), end_skirt=3826.0, ring=110.0)
DR = NS(e=DC, y0=-1349.8, y1=2049.8, zb=DC.zt + DC.g, high=3640.0, fall=0.02, s=2.0, skirt=3480.0, pin=3520.0, up=35.0, joints=ROOF_D[1:-1], ends=(-6650.0, 1000.0), end_skirt=3480.0, ring=85.0)
T_IN = (2790.0, 3716.0, -1196.0, 1696.0)      # roof opening for the turbine room air intake: x from, to, y from, to
T_OUT = (3880.0, 4560.0, 3.0, 897.0)          # roof opening to the extract fans, just forward of the stack cross beam at X 4710
D_IN = (-5600.0, -4900.0, -300.0, 1700.0)     # generator air comes in from the filter house
D_OUT = (-4125.0, -3125.0, -50.0, 1450.0)     # hot air from the generator
CURB_T, CURB_F, CURB_D = 4085.0, 4385.0, 3750.0     # flange faces of the roof curbs: air intake, extract fans, generator air
HOT_O = (-4700.0, -3064.0, -1236.0, 1545.0)   # roof opening round the generator hot air box; it runs on to the left edge from X -4700 to -3433
CURB_H = 3751.0                               # its flange face


def ztop(r, y):
    return r.high + r.fall * (y - r.y0)


def sections(r):
    """X range of every roof section, 5 mm clear of the joint line."""
    x = [r.ends[0], *[v + q for v in r.joints for q in (-5, 5)], r.ends[1]]
    return list(zip(x[::2], x[1::2]))


@memo
def roof_case(ln, r, open_, curb, rim, ends, pins, dh):
    """Welded casing of one roof section, x from 0 to ln. r: (y0, y1, zb, high, fall, sheet, skirt, upstand, end skirt, ring width)."""
    y0, y1, zb, high, fall, t, skirt, up, es, rw = r
    z = lambda y, q=0.0: high + fall * (y - y0) + q
    shell = yz([(y0, skirt), (y0, z(y0)), (y1, z(y1)), (y1, skirt), (y1 - t, skirt), (y1 - t, z(y1 - t, -t)), (y0 + t, z(y0 + t, -t)), (y0 + t, skirt)], 0, ln)
    parts = [shell]
    for y, sg in ((y0, -1), (y1, 1)):                         # drip edges throw rain clear of the wall
        parts.append(yz([(y, skirt), (y + sg * 22, skirt - 12), (y + sg * 22, skirt - 12 + t), (y, skirt + t)], 0, ln))
    for x, lap in ((0, ends[0]), (ln - t, ends[1])):
        parts.append(yz([(y0, zb), (y1, zb), (y1, z(y1, 0 if lap else up)), (y0, z(y0, 0 if lap else up))], x, x + t))
        if lap:
            parts.append(yz([(y0, es), (y1, es), (y1, zb), (y0, zb)], x, x + t))
    parts.append(rring((t, ln - t, y0 + t, y1 - t), (rw, ln - rw, y0 + rw + 40, y1 - rw - 40), zb, zb + 3))
    n = max(2, math.ceil((y1 - y0) / 640))
    for i in range(1, n):                                     # stiffeners from joint to joint
        y = y0 + (y1 - y0) * i / n
        parts += [yz([(y - 1.25, zb + 30), (y + 1.25, zb + 30), (y + 1.25, z(y + 1.25, -t)), (y - 1.25, z(y - 1.25, -t))], t, ln - t), box(t, ln - t, y + 1.25, y + 26, zb + 30, zb + 32)]
    s = fuse(*parts)
    if open_:
        a, b, c, d = open_
        s = cut(s, box(a, b, c, d, zb - 5, high + 200))
        lip = rring((a - rim, b + rim, c - rim, d + rim), open_, curb - 6, curb)
        s = fuse(s, rring(grow(open_, 3), open_, zb, curb - 6), lip)
    return cut(s, *[rod(dh, 60).moved(frame(p, n)) for p, n in pins])


@memo
def roof_wool(ln, r, open_, ends):
    y0, y1, zb, high, fall, t, skirt, up, es, rw = r
    z = lambda y: high + fall * (y - y0) - t
    a, b = y0 + t + 1, y1 - t - 1
    tools, n = [], max(2, math.ceil((y1 - y0) / 640))
    for i in range(1, n):
        y = y0 + (y1 - y0) * i / n
        tools += [box(0, ln, y - 1.25, y + 1.25, zb + 30, high + 100), box(0, ln, y + 1.25, y + 26, zb + 30, zb + 32)]
    if open_:
        o = grow(open_, 3)
        tools.append(box(o[0], o[1], o[2], o[3], zb - 5, high + 200))
    return cut(yz([(a, zb + 4.5), (b, zb + 4.5), (b, z(b)), (a, z(a))], t + 1, ln - t - 1), *tools)


def roof_flat(ln, r, open_, z0, z1, d):
    """Level sheet or strip under a section: d is how far it reaches past the clear underside."""
    y0, y1, zb, high, fall, t, skirt, up, es, rw = r
    q = (rw - d, ln - rw + d, y0 + rw + 40 - d, y1 - rw - 40 + d)
    s = box(*q, z0, z1)
    return cut(s, box(*grow(open_, 3), z0 - 1, z1 + 1)) if open_ else s


VENT_BOX = (ROOF_VENT[0] - 100, ROOF_VENT[0] + 100, ROOF_VENT[1] - 100, ROOF_VENT[1] + 97)       # wider than the flange on the vent pipe


def vent_cover(s):
    """Split cover on the curb where the oil mist vent passes the roof."""
    x, y, n = ROOF_VENT
    z, r = 3752.0, OD[n] / 2
    o = grow(VENT_BOX, 22)
    pins = [(a, b) for a in (o[0] + 9, o[1] - 9) for b in (y - 70, y + 70)]
    hole = Solid.make_cylinder(r + 5, 40).moved(Location((x, y, z - 10)))
    for nm, a, b in (("front", o[0], x - 0.5), ("rear", x + 0.5, o[1])):
        half = holes(cut(box(a, b, o[2], o[3], z, z + 4), hole), [Location((p, q, z + 4)) for p, q in pins if a < p < b], 9, depth=8)
        s.add(f"Roof vent cover, {nm} half", half, mat="PANEL", cover=True, explode=UP, note="Comes off in halves round the vent pipe. The opening is wider than the pipe flange, so the roof section can still be lifted away.")
    s.add("Roof vent seal ring", rev([(-6, r), (-6, r + 5), (4, r + 5), (4, r + 16), (9, r + 4), (9, r)], axis="z").moved(Location((x, y, z))), mat="RUBBER", kind="buy", cover=True, explode=UP)
    bolts(Tag(s, "RF", UP), 8, [Location((p, q, z + 4)) for p, q in pins], grip=10)


def roof_layout(r):
    return (r.y0, r.y1, r.zb, r.high, r.fall, r.s, r.skirt, r.up, r.end_skirt, r.ring)


def skirt_pins(r, x0, x1):
    """Skirt screws of one section: (x along the section, side)."""
    ln, m = x1 - x0, 60.0
    return [round(ln / 2 + q, 2) for q in spread(ln - 2 * m, PITCH[r.e.tag])]


def roof_screws(w: Walls):
    for r in (TR, DR):
        e = r.e
        for x0, x1 in sections(r):
            for x in skirt_pins(r, x0, x1):
                for side in ("+Y", "-Y"):
                    if not (r is DR and side == "-Y" and -4760 < x0 + x < -3415):
                        w.screw(e, at(e, side, x0 + x, r.pin), e.g + r.s)
    for y in np.linspace(DC.yi0 + 80, DC.yi1 - 80, 9):
        w.screw(DC, at(DC, "-X", float(round(y, 1)), DR.pin), DC.g + DR.s)


ROOF_NAMES = {"T": ["Front roof section", "Removable roof hatch with air intake", "Roof section with extract fans"],
              "D": ["Roof section over the exciter", "Roof section with generator air inlet", "Roof section over the generator, with hot air outlet",
                    "Narrow roof section", "Removable roof section", "Removable roof section", "Roof section at the inlet plenum"]}
ROOF_NOTE = {"Front roof section": "Stays in place. The support steel for the air inlet passes just above it.",
             "Removable roof hatch with air intake": "Lifts straight out with the whole air intake on it and leaves an opening of 1010 x 2979 mm over the front half of the engine.",
             "Removable roof section": "One over the low speed coupling, one over the gearbox. Hang it from the silencer beams by its four lugs, raise it 100 mm and slide it out to the right.",
             "Roof section over the generator, with hot air outlet": "The lid of the hot air box stays below the support steel, so lid, box and section can be drawn out to the right."}


def roofs(s):
    """Both roofs without the equipment on them. Matching sections share one design."""
    for r, room in ((TR, "turbine room"), (DR, "driven room")):
        e, lay, secs = r.e, roof_layout(r), sections(r)
        openings = {"T": {1: (T_IN, CURB_T, 50.0), 2: (T_OUT, CURB_F, 50.0)}, "D": {1: (D_IN, CURB_D, 80.0), 2: (HOT_O, CURB_H, 40.0), 4: (VENT_BOX, 3752.0, 25.0)}}[e.tag]
        group = {}
        for i, (x0, x1) in enumerate(secs):
            o, curb, rim = openings.get(i, (None, 0.0, 0.0))
            ends = (i == 0, i == len(secs) - 1)
            key = (round(x1 - x0, 2), ends, (round(o[0] - x0, 2), round(o[1] - x0, 2), o[2], o[3]) if o else None, curb, rim)
            group.setdefault(key, []).append((ROOF_NAMES[e.tag][i], x0))
        for (ln, ends, o, curb, rim), lst in group.items():
            nm, locs = lst[0][0], [Location((x0, 0, 0)) for _, x0 in lst]
            pins = [((x, y, r.pin), (0, sg, 0)) for x in skirt_pins(r, 0, ln) for y, sg in ((r.y0 - 30, 1), (r.y1 + 30, -1)) if not (curb == CURB_H and sg == 1 and x < 1370)]
            if o and curb == CURB_H:
                pins += [((round(x - lst[0][1], 2), y, curb - 15), (0, 0, 1)) for x, y in HOT_PTS]
            if ends[0] and e is DC:
                pins += [((-30, float(round(y, 1)), r.pin), (1, 0, 0)) for y in np.linspace(DC.yi0 + 80, DC.yi1 - 80, 9)]
            if o and curb == 3752.0:
                v = grow(VENT_BOX, 13)
                pins += [((round(a - lst[0][1], 2), b, curb - 15), (0, 0, 1)) for a in v[:2] for b in (ROOF_VENT[1] - 70, ROOF_VENT[1] + 70)]
            if o and curb == CURB_D:
                pins += [((round(x - lst[0][1], 2), y, curb - 15), (0, 0, 1)) for x, y in COLLAR_PTS]
            if e is TC and o:
                pins += [((round(x - lst[0][1], 2), y, curb - 15), (0, 0, 1)) for x, y in flange_pts((T_IN, T_OUT)[curb == CURB_F], 25.0, (290.0, 260.0)[curb == CURB_F])]
            joint = [round(v, 1) for v in np.linspace(r.y0 + 90, r.y1 - 90, 9)]
            for x, lap in ((-20.0, ends[0]), (ln - 40.0, ends[1])):
                pins += [] if lap else [((x, y, round(ztop(r, y) + 18, 2)), (1, 0, 0)) for y in joint]
            up = dict(cover=True, explode=UP)
            hot = o and curb == CURB_H
            a_, b_ = HOT_X[0] - 2 - lst[0][1], HOT_X[1] + 2 - lst[0][1]
            slot = fuse(box(a_, b_, -1345, HOT_O[2] + 2, 3300, 3900), box(a_ - 12, b_ + 12, -1450, -1340, 3300, 3900)) if hot else None
            case = roof_case(ln, lay, o, curb, rim, ends, tuple(pins), clearance(e.d))
            if hot:
                case = fuse(cut(case, slot), *[box(q, q + 3, -1344, HOT_O[2], r.zb, CURB_H) for q in (a_ - 3, b_)])
            s.add(f"{nm}: casing", case, locs, mat="PANEL",
                  note=ROOF_NOTE.get(nm, f"{r.s:g} mm skin falling {abs(r.fall) * 100:g} % to the gutter, level underside."), **up)
            wide = box(a_ - 3, b_ + 3, -1450, HOT_O[2] + 2, 3300, 3900) if hot else None
            trim = (lambda q: cut(q, wide)) if hot else (lambda q: q)
            s.add(f"{nm}: mineral wool", trim(roof_wool(ln, lay, o, ends)), locs, mat="WOOL", **up)
            lin = trim(roof_flat(ln, lay, o, r.zb + 3, r.zb + 4.5, 12.0))
            s.add(f"{nm}: perforated liner", lin, locs, mat="GALV", mass=lin.volume * 7850e-9 * 0.67, **up)
            seat = (0.5 if ends[0] else 1.0, ln - (0.5 if ends[1] else 1.0), r.y0 + r.s + 1, r.y1 - r.s - 1)
            reach = e.H / 2 - 4                                 # gasket on the half of a shared beam, or on the whole end beam
            inner = (e.xi0 - lst[0][1] - 1 if ends[0] else reach, e.xi1 - lst[0][1] + 1 if ends[1] else ln - reach, e.yi0 + 1, e.yi1 - 1)
            lo = {TR.e.tag: (TC.x0, TC.x1, TC.y0, TC.y1), DR.e.tag: (DC.x0, DC.x1, DC.y0, DC.y1)}[e.tag]
            x0 = lst[0][1]
            seat = (max(1.0, lo[0] - x0 + 2), min(ln - 1.0, lo[1] - x0 - 2), lo[2] + 2, lo[3] - 2)
            seat_ = rring(seat, inner, e.zt, r.zb)
            if hot:
                seat_ = cut(seat_, box(DB_L[2][0] - x0, DB_L[2][1] - x0, -1400, -1200, 3500, 3600))
            s.add(f"{nm}: seat gasket", seat_, locs, mat="RUBBER", **up)
        # joints between sections
        strip = yz([(r.y0 + 5, r.zb + 4), (r.y1 - 5, r.zb + 4), (r.y1 - 5, ztop(r, r.y1 - 5) + 30), (r.y0 + 5, ztop(r, r.y0 + 5) + 30)], -5, 5)
        joint = [round(v, 1) for v in np.linspace(r.y0 + 90, r.y1 - 90, 9)]
        jl = [Location((x, 0, 0)) for x in r.joints]
        s.add(f"Roof joint strip, {room}", cut(strip, *[box(-6, 6, y - 6, y + 6, ztop(r, y) + 12, ztop(r, y) + 24) for y in joint]), jl, mat="RUBBER", cover=True, explode=UP)
        q, t2 = 5 + r.s, 2.0
        capz = lambda d: [(r.y0, ztop(r, r.y0) + d[0]), (r.y1, ztop(r, r.y1) + d[0]), (r.y1, ztop(r, r.y1) + d[1]), (r.y0, ztop(r, r.y0) + d[1])]
        cap = fuse(yz(capz((r.up, r.up + t2)), -q - t2, q + t2), yz(capz((4, r.up)), -q - t2, -q), yz(capz((4, r.up)), q, q + t2))
        s.add(f"Roof joint cap, {room}", cut(cap, *[rod(clearance(e.d), 60).moved(frame((-30, y, ztop(r, y) + 18), (1, 0, 0))) for y in joint]), jl, mat="PANEL", cover=True, explode=UP,
              note="Covers the joint between two roof sections. The joint bolts go through it.")
        bolts(Tag(s, "RF", UP), e.d, [frame((x + q + t2, y, ztop(r, y) + 18), (1, 0, 0)) for x in r.joints for y in joint], grip=2 * (q + t2))


def roof_lugs(s):
    """Lifting lugs. Each stands along X so it sits level on the sloping skin."""
    p = [(-60, 0), (60, 0), (60, 22), (34, 88), (-34, 88), (-60, 22)]
    lug = holes(Solid.extrude(Face(Wire.make_polygon([(x, -6, z) for x, z in p], close=True)), Vector(0, 12, 0)), [frame((0, -20, 56), (0, -1, 0))], 34, depth=60)
    spots = []
    for x0, x1 in sections(DR)[4:6]:
        for x in (x0 + 260, x1 - 260):
            for y in (-1150.0, 1150.0):
                spots.append(Location((x, y, max(ztop(DR, y - 6), ztop(DR, y + 6)))))
    s.add("Roof lifting lug", lug, spots, mat="A36", cover=True, explode=UP, note="Four on each removable section, straight below the silencer support beams.")


# ================================================================ turbine room air intake, on the middle roof section
#  Air goes in under the lid on three sides, down through eight filters, between sound baffles, through the fire damper and past guide
#  vanes that throw it forward and down both sides of the engine.
UP_IN, UP_OUT = (0, 0, 3300), (0, 0, 3000)
TWR = (2787.0, 3719.0, -1199.0, 1699.0)       # outside of the intake tower walls
Z_SIL, Z_FIL, Z_EDGE, Z_LID = 4640.0, 4643.0, 5225.0, 5535.0
N_BAFFLE = 12


def flange_pts(o, d, pitch):
    """Bolt points round a duct flange, d outside the opening o."""
    x0, x1, y0, y1 = grow(o, d)
    return around(x1 - x0, y1 - y0, pitch, (x0 + x1) / 2, (y0 + y1) / 2)


def duct_joint(s, o, z, rim, pitch, t_low, t_up, d=10, explode=UP_IN, name=""):
    """Gasket and bolts of a level duct joint at height z (top face of the lower flange)."""
    pts = flange_pts(o, rim / 2, pitch)
    g = cut(rring(grow(o, rim), o, z, z + 3), *[box(x - 6, x + 6, y - 6, y + 6, z - 1, z + 4) for x, y in pts])
    s.add(f"Duct gasket, {name}", g, mat="RUBBER", cover=True, explode=explode)
    bolts(Tag(s, "IN" if explode == UP_IN else "FN", explode), d, [Location((x, y, z + 3 + t_up)) for x, y in pts], grip=t_low + 3 + t_up)
    return pts


@memo
def filter_media(w, ln, d, n):
    """Pleated media: n folds across width w (local x), ln long (local y), d deep (local z)."""
    x = np.linspace(-w / 2, w / 2, 2 * n + 1)
    up = [(float(a), (d - 2) / 2 * (1 if i % 2 else -1)) for i, a in enumerate(x)]
    pts = [(a, b + 0.8) for a, b in up] + [(a, b - 0.8) for a, b in reversed(up)]
    return Solid.extrude(Face(Wire.make_polygon([(a, -ln / 2, b) for a, b in pts], close=True)), Vector(0, ln, 0))


def wire_guard(w, h, pitch=30.0, d=3.0):
    """Welded wire guard, two layers of straight wires, centred on the origin in local xy."""
    nx, ny = int(w // pitch), int(h // pitch)
    a = [box(-w / 2 + pitch * (i + 0.5) + (w - nx * pitch) / 2 - d / 2, -w / 2 + pitch * (i + 0.5) + (w - nx * pitch) / 2 + d / 2, -h / 2, h / 2, 0, d) for i in range(nx)]
    b = [box(-w / 2, w / 2, -h / 2 + pitch * (i + 0.5) + (h - ny * pitch) / 2 - d / 2, -h / 2 + pitch * (i + 0.5) + (h - ny * pitch) / 2 + d / 2, d, 2 * d) for i in range(ny)]
    return Compound(children=a + b)


def damper(s, name, o, n, explode, note):
    """Multi-blade fire damper inside a roof curb. Blades turn about X and are drawn open."""
    x0, x1, y0, y1 = o
    z0, z1, zc = 3900.0, 4050.0, 3975.0
    fr = (x0 + 1, x1 - 1, y0 + 1, y1 - 1)
    p = (y1 - y0 - 10) / n
    ys = [y0 + 5 + p * (i + 0.5) for i in range(n)]
    kw = dict(explode=explode, cover=True)
    frame_ = cut(rring(fr, grow(fr, -4), z0, z1), *[bar(18, (x0 - 5, y, zc), (1, 0, 0), x1 - x0 + 10) for y in ys])
    s.add(f"{name} frame", frame_, mat="304L", note="Seam welded into the roof curb.", **kw)
    ln = x1 - x0
    blade = cut(fuse(box(34, ln - 10, -1.5, 1.5, -(p + 6) / 2, (p + 6) / 2), rod(20, ln - 44).moved(frame((34, 0, 0), (1, 0, 0)))), rod(12, ln).moved(frame((0, 0, 0), (1, 0, 0))))
    s.add(f"{name} blade", blade, [Location((x0, y, zc)) for y in ys], mat="304L", note=note, **kw)
    s.add(f"{name} shaft", rod(12, ln - 2).moved(frame((1, 0, 0), (1, 0, 0))), [Location((x0, y, zc)) for y in ys], mat="316L", **kw)
    s.add(f"{name} bush", tube(18, 12, 4), [frame((x, y, zc), (1, 0, 0)) for y in ys for x in (x0 + 1, x1 - 5)], mat="BRONZE", kind="buy", **kw)
    crank = holes(cut(fuse(box(0, 4, -10, 10, -12, 62), rod(26, 9).moved(frame((0, 0, 0), (1, 0, 0)))), rod(12, 40).moved(frame((-5, 0, 0), (1, 0, 0)))), [frame((4, 0, 52), (1, 0, 0))], 8, depth=20)
    s.add(f"{name} crank", crank, [Location((x0 + 20, y, zc)) for y in ys], mat="304L", **kw)
    link = holes(box(x0 + 14, x0 + 20, ys[0] - 15, ys[-1] + 15, zc + 42, zc + 62), [frame((x0 + 20, y, zc + 52), (1, 0, 0)) for y in ys], 8, depth=20)
    s.add(f"{name} link bar", link, mat="304L", note="Moves all the blades together.", **kw)
    s.add(f"{name} link pin", rod(8, 11).moved(frame((0, 0, 0), (1, 0, 0))), [Location((x0 + 13.5, y, zc + 52)) for y in ys], mat="316L", **kw)
    # actuator below the frame, reaches the link bar through a drop arm
    ya = (ys[n // 2] + ys[n // 2 - 1]) / 2 if n % 2 == 0 else ys[n // 2] + p / 2
    s.add(f"{name} actuator", fuse(box(x0 + 24, x0 + 114, ya - 60, ya + 60, 3745, 3845), rod(80, 130).moved(frame((x0 + 69, ya + 60, 3795), (0, 1, 0)))), mat="ASSY", kind="buy", mass=11.0, explode=explode,
          note="Holds the blades open against a spring. Carbon dioxide pressure from the release line, a fire signal or loss of power lets the spring shut them.")
    s.add(f"{name} drop arm", fuse(box(x0 + 8, x0 + 14, ya - 12, ya + 12, 3780, zc + 62), box(x0 + 14, x0 + 24, ya - 8, ya + 8, 3786, 3804)), mat="304L", explode=explode)
    seat = cut(box(x0 + 1, x0 + 114, ya - 70, ya + 70, 3845, 3853), box(x0, x0 + 20, ya - 18, ya + 18, 3840, 3860))
    s.add(f"{name} actuator bracket", fuse(seat, *[box(x0 + 1, x0 + 5, a, b, 3853, z0) for a, b in ((ya - 70, ya - 24), (ya + 24, ya + 70))]), mat="A36", explode=explode)
    return ys


def air_intake(s):
    x0, x1, y0, y1 = T_IN
    kw = dict(cover=True, explode=UP_IN)
    damper(s, "Intake fire damper", T_IN, 19, UP, "Drawn open. Shuts when carbon dioxide is released, so the gas stays in the room.")
    # guide vanes under the damper
    vane = box(-1.5, 1.5, y0 + 20, y1 - 20, -55, 55)
    s.add("Air guide vane", vane, [Location((x, 0, 3828), (0, a, 0)) for x, a in ((3010, 38), (3160, 26), (3310, 12), (3460, 0))], mat="GALV", explode=UP,
          note="Throws the incoming air forward and down, so it sweeps the floor before it reaches the extract opening in the roof at the other end.")
    s.add("Guide vane carrier", cut(box(x0 + 2, x1 - 2, -3, 3, 3766, 3890), *[vane.moved(Location((x, 0, 3828), (0, a, 0))) for x, a in ((3010, 38), (3160, 26), (3310, 12), (3460, 0))]),
          [Location((0, y, 0)) for y in (y0 + 21, -460.0, 960.0, y1 - 21)], mat="GALV", explode=UP)
    s.add("Intake blanking plate", cut(box(3560, x1 - 1, y0 + 26, y1 - 26, 3880, 3883), *[box(3550, x1, y - 4, y + 4, 3870, 3890) for y in (-460.0, 960.0)]), mat="GALV", explode=UP, note="Closes the rear strip of the opening so fresh air cannot slip straight across to the extract fans.")
    # silencer section
    ring_ = lambda z: rring(grow(T_IN, 50), T_IN, z, z + 8)
    p1 = duct_joint(s, T_IN, CURB_T, 50.0, 290.0, 6.0, 8.0, name="intake to roof")
    p2 = duct_joint(s, T_IN, Z_SIL, 50.0, 290.0, 8.0, 8.0, name="intake silencer to filters")
    hz = lambda sh, pts, z: holes(sh, [Location((x, y, z + 20)) for x, y in pts], 11, depth=40)
    body = fuse(hz(ring_(CURB_T + 3), p1, CURB_T), hz(ring_(Z_SIL - 8), p2, Z_SIL - 8), rring(TWR, T_IN, CURB_T + 11, Z_SIL - 8))
    s.add("Intake silencer casing", body, mat="PANEL", **kw)
    rib = box(-2.5, 2.5, -40, 0, CURB_T + 11, Z_SIL - 8)
    spots = [Location((x, TWR[2], 0)) for x in (3090.0, 3416.0)] + [Location((x, TWR[3], 0), (0, 0, 180)) for x in (3090.0, 3416.0)]
    spots += [Location((TWR[0], y, 0), (0, 0, -90)) for y in (-920.0, -340.0, 250.0, 830.0, 1410.0)] + [Location((TWR[1], y, 0), (0, 0, 90)) for y in (-920.0, -340.0, 250.0, 830.0, 1410.0)]
    s.add("Intake casing rib", rib, spots, mat="A36", **kw)
    pitch = (y1 - y0) / N_BAFFLE
    ys = [y0 + pitch * (i + 0.5) for i in range(N_BAFFLE)]
    zb, zt = CURB_T + 45, Z_SIL - 65
    prof = lambda h: Face(Wire([Edge.make_line((0, -h, zb + 50 - h), (0, h, zb + 50 - h)), Edge.make_line((0, h, zb + 50 - h), (0, h, zt)), Edge.make_three_point_arc((0, h, zt), (0, 0, zt + h), (0, -h, zt)), Edge.make_line((0, -h, zt), (0, -h, zb + 50 - h))]))
    ext = lambda h, a, b: Solid.extrude(prof(h), Vector(b - a, 0, 0)).moved(Location((a, 0, 0)))
    core = ext(49.0, x0 + 2, x1 - 2)
    s.add("Intake baffle core", core, [Location((0, y, 0)) for y in ys], mat="WOOL", **kw)
    skin = cut(ext(50.0, x0 + 1, x1 - 1), core)
    s.add("Intake baffle skin", skin, [Location((0, y, 0)) for y in ys], mat="GALV", mass=skin.volume * 7850e-9 * 0.70, note="Perforated 30 %. Twelve baffles, 100 mm thick with 141 mm air gaps.", **kw)
    rail = extrude_poly([(0, 0), (30, 0), (30, 3), (3, 3), (3, 30), (0, 30)], y1 - y0 - 4)
    s.add("Baffle support rail", rail, [Location(Plane(origin=(x0, y0 + 2, zb), x_dir=(1, 0, 0), z_dir=(0, 1, 0))), Location(Plane(origin=(x1, y1 - 2, zb), x_dir=(-1, 0, 0), z_dir=(0, -1, 0)))], mat="GALV", **kw)
    # filter section
    body = fuse(hz(ring_(Z_FIL), p2, Z_FIL), rring(TWR, T_IN, Z_FIL + 8, Z_EDGE))
    body = cut(body, *[bar(62, (x0 - 15, y, GAS_IN_Z), (1, 0, 0), 20) for y in GAS_IN_Y])
    s.add("Intake filter casing", body, mat="PANEL", **kw)
    half = (y1 - y0) / 8
    vert = [y0 + half * k for k in range(9)]
    low = [Location((0, y, 0)) for y in vert[2:-1:2]]
    s.add("Filter rail, lower", box(x0 + 1, x1 - 1, -20, 20, 4655, 4675), low, mat="GALV", **kw)
    s.add("Filter rail, wall", box(x0 + 1, x1 - 1, 0.5, 20, 4655, 4675), [Location((0, y0, 0)), Location((x0 + x1, y1, 0), (0, 0, 180))], mat="GALV", **kw)
    s.add("Filter rail, upper", box(x0 + 1, x1 - 1, -20, 20, 5206, 5222), [Location((0, y, 0)) for y in vert[1::2]], mat="GALV", **kw)
    th = 58.0
    spots = []
    for k in range(8):
        lowy, sg = (vert[k], 1) if k % 2 == 0 else (vert[k + 1], -1)
        c, sn = math.cos(math.radians(th)), math.sin(math.radians(th))
        o = ((x0 + x1) / 2, lowy + sg * (26 + 296 * c), 4688 + 296 * sn)
        spots.append(Location(Plane(origin=o, x_dir=(0, sg * c, sn), z_dir=(0, -sg * sn, c))))
    s.add("Intake filter frame", rring((-296, 296, -459, 459), (-276, 276, -439, 439), -24, 24), spots, mat="GALV", kind="buy", mass=1.6, **kw)
    s.add("Intake filter media", filter_media(552, 878, 44, 24), spots, mat="FILTER", kind="buy", spec="Pleated synthetic media, ISO 16890 Coarse 80 %", mass=1.1,
          note="Eight coarse filters set in a zigzag. The large area keeps the pressure loss low, so the doors can still be opened with a fan running.", **kw)
    # lid in two halves, open below on three sides
    xf, ya, yb = 2467.0, -1499.0, 1999.0
    lidz = lambda x, q=0.0: Z_LID + 0.02 * (x - xf) + q
    for nm, a, b, end in (("left", ya, 249.0, ya), ("right", 251.0, yb, yb)):
        sheet = xz([(xf, 5080), (xf, lidz(xf)), (x1 + 6, lidz(x1 + 6)), (x1 + 6, lidz(x1 + 6, -3)), (xf + 3, lidz(xf + 3, -3)), (xf + 3, 5083), (xf + 22, 5083), (xf + 22, 5080)], a, b)
        e0, e1 = (end, end + 3) if end < 0 else (end - 3, end)
        cheek = xz([(xf, 5080), (x1 + 6, 5080), (x1 + 6, lidz(x1 + 6)), (xf, lidz(xf))], e0, e1)
        back = box(x1 + 3, x1 + 6, a, b, Z_EDGE - 60, lidz(x1 + 3, -1))
        seam = b if end < 0 else a
        q0, q1 = (seam - 3, seam) if end < 0 else (seam, seam + 3)
        stand = xz([(xf, lidz(xf)), (x1 + 6, lidz(x1 + 6)), (x1 + 6, lidz(x1 + 6, 30)), (xf, lidz(xf, 30))], q0, q1)
        ribs = [xz([(x0 - 260, lidz(x0 - 260, -43)), (x1 - 40, lidz(x1 - 40, -43)), (x1 - 40, lidz(x1 - 40, -3)), (x0 - 260, lidz(x0 - 260, -3))], y - 2, y + 2) for y in (a + 560, a + 1160)]
        lug = lambda x, y: cut(xz([(x - 30, lidz(x - 30, -1)), (x + 30, lidz(x + 30, -1)), (x + 30, lidz(x, 24)), (x + 16, lidz(x, 44)), (x - 16, lidz(x, 44)), (x - 30, lidz(x, 24))], y - 4, y + 4), bar(16, (x, y - 9, lidz(x, 27)), (0, 1, 0), 18))
        lid = fuse(sheet, cheek, back, stand, *ribs, *[lug(x, y) for x in (2700.0, 3440.0) for y in (a + 560, a + 1160)])
        lid = holes(lid, [frame((x, seam, lidz(x, 18)), (0, 1, 0)) * Location((0, 0, 20)) for x in np.linspace(xf + 60, x1 - 60, 5)], 9, depth=40)
        s.add(f"Intake lid, {nm} half", lid, mat="PANEL", cover=True, explode=(0, 0, 4300), note="Rain hood and filter access in one: unbolt it and lift it off by its four lugs to change the filters. Air turns upward under its edge at about 3 m/s, too slowly to carry rain in.")
    bolts(Tag(s, "LD", (0, 0, 4300)), 8, [frame((x, 254, lidz(x, 18)), (0, 1, 0)) for x in np.linspace(xf + 60, x1 - 60, 5)], grip=8)
    s.add("Intake lid gasket", xz([(xf + 1, lidz(xf + 1, -3)), (x1 + 5, lidz(x1 + 5, -3)), (x1 + 5, lidz(x1 + 5, 30)), (xf + 1, lidz(xf + 1, 30))], 249, 251).cut(*[bar(9, (x, 240, lidz(x, 18)), (0, 1, 0), 20) for x in np.linspace(xf + 60, x1 - 60, 5)]),
          mat="RUBBER", cover=True, explode=(0, 0, 4300))
    zpost = lidz(x0 + 4, -3)
    s.add("Intake lid post", tube_sq(50, 4, zpost - Z_EDGE), [Location((x0 + 25, y, Z_EDGE)) for y in (y0 + 25, y0 + 25 + 722, 227.0, y1 - 25 - 722, y1 - 25)], mat="A500C", **kw)
    g1, g2 = wire_guard(yb - ya - 10, x0 - 3 - xf - 25), wire_guard(x1 - x0 + 2, 296)
    ear = xz([(-50, 5105), (50, 5105), (50, 5252), (24, 5288), (-24, 5288), (-50, 5252)], -10, 0).cut(bar(26, (0, -15, 5256), (0, 1, 0), 20))
    s.add("Intake tower lifting lug", ear, [Location((x, TWR[2], 0)) for x in (2950.0, 3550.0)] + [Location((x, TWR[3], 0), (0, 0, 180)) for x in (2950.0, 3550.0)], mat="A36", note="Take the lid off first. These four then lift the intake together with the roof hatch below it.", **kw)
    s.add("Bird guard, front", g1, Location(Plane(origin=((xf + 22 + x0 - 3) / 2, (ya + yb) / 2, 5084), x_dir=(0, 1, 0), z_dir=(0, 0, 1))), mat="304L", kind="buy", **kw)
    s.add("Bird guard, end", g2, [Location(((x0 + x1) / 2, y, 5084)) for y in ((ya + 3 + TWR[2]) / 2, (yb - 3 + TWR[3]) / 2)], mat="304L", kind="buy", **kw)


def tube_sq(a, t, ln) -> Solid:
    return hss(a, a, t, ln)


GAS_IN_Y, GAS_IN_Z = (-834.5, 611.5), 4760.0  # intake gas detectors, front wall of the tower, below two filter peaks


# ================================================================ turbine room extract fans, on the rear roof section
#  One box over the roof opening feeds two full-size fans, so the air leaves the room at the same place whichever fan is running.
FAN_X, FAN_Z, FAN_ID = 4230.0, 4860.0, 806.0      # the fans clear the top of the stack cross beam, Z 4350
BOX_T = (3800.0, 4660.0, 0.0, 900.0, 5330.0)  # suction box: x from, to, y from, to, top
FAN_N, FAN_KW = 8, 5.5                        # blades, motor
Z_FLEX, Z_DAMP, Z_FAN, Z_ATT, Z_COWL = 8.0, 108.0, 308.0, 888.0, 1368.0      # stations along the air flow from the box wall
FAN_RING = [(430.0 * math.cos(math.radians(15 + 30 * i)), 430.0 * math.sin(math.radians(15 + 30 * i))) for i in range(12)]
GAS_OUT_Y = (200.0, 450.0, 700.0)             # gas detectors in the lid of the suction box


def fan_ring(z, t=8.0, od=906.0, idd=FAN_ID) -> Solid:
    return holes(tube(od, idd, t).moved(Location((0, 0, z))), [Location((x, y, z + t)) for x, y in FAN_RING], 11, depth=t + 1)


@memo
def fan_blade(r0, r1, hub):
    """Cast blade, root at the hub. Axis of the fan is local Z, blade runs along local X. Setting falls from 45 to 21 degrees."""
    def sec(r, c, a, t):
        ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
        p = [(-c / 2, 0), (-c * 0.25, t / 2), (c * 0.15, t / 2), (c / 2, 0.6), (c / 2, -0.6), (c * 0.15, -t / 2 + 1), (-c * 0.25, -t / 2 + 1), (-c / 2, -1.2)]
        return Wire.make_polygon([(r, u * ca - v * sa, u * sa + v * ca) for u, v in p], close=True)
    b = Solid.loft([sec(r0 - 12, 150, 45, 15), sec((r0 + r1) / 2, 138, 30, 11), sec(r1, 122, 21, 8)], ruled=True)
    tip = tube(2 * r1 + 200, 2 * r1 - 1.0, 240).moved(Location((0, 0, -120)))
    return cut(b, Solid.make_cylinder(hub, 200).moved(Location((0, 0, -100))), tip)


def _one(r):
    """The solid out of a boolean result."""
    r = r if isinstance(r, (list, tuple)) else r.solids()
    return max(r, key=lambda q: q.volume)


def extract_fans(s):
    x0, x1, y0, y1 = T_OUT
    kw = dict(cover=True, explode=UP_OUT)
    damper(s, "Extract fire damper", T_OUT, 5, UP, "Drawn open. Shuts when carbon dioxide is released.")
    p = duct_joint(s, T_OUT, CURB_F, 50.0, 260.0, 6.0, 8.0, explode=UP_OUT, name="suction box to roof")
    bx0, bx1, by0, by1, bz = BOX_T
    base = holes(rring((min(bx0, T_OUT[0] - 50), max(bx1, T_OUT[1] + 50), by0 - 47, by1 + 47), T_OUT, CURB_F + 3, CURB_F + 11), [Location((x, y, CURB_F + 20)) for x, y in p], 11, depth=40)
    zc = FAN_Z
    walls = rring((bx0, bx1, by0, by1), (bx0 + 3, bx1 - 3, by0 + 3, by1 - 3), CURB_F + 11, bz)
    walls = cut(walls, bar(FAN_ID, (FAN_X, by0 - 10, zc), (0, 1, 0), by1 - by0 + 20))
    trains = [Location(Plane(origin=(FAN_X, by1, zc), x_dir=(-1, 0, 0), z_dir=(0, 1, 0))), Location(Plane(origin=(FAN_X, by0, zc), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))]
    s.add("Extract suction box", fuse(base, walls, *[fan_ring(0).moved(q) for q in trains]), mat="PANEL", note="Draws from the top of the room at the hot end, so light gas cannot gather. Three gas detectors watch the air here.", **kw)
    lid = fuse(box(bx0 - 12, bx1 + 12, by0 - 12, by1 + 12, bz, bz + 3), rring((bx0 - 12, bx1 + 12, by0 - 12, by1 + 12), (bx0 - 9, bx1 + 9, by0 - 9, by1 + 9), bz - 30, bz))
    lid = holes(lid, [Location((FAN_X, y, bz + 3)) for y in GAS_OUT_Y], 62, depth=6)
    s.add("Suction box cover", lid, mat="PANEL", cover=True, explode=(0, 0, 3700))
    loop = [Location((x, y, bz + 3)) for x, y in ((bx0 + 60, by0 + 60), (bx1 - 60, by0 + 60), (bx0 + 60, by1 - 60), (bx1 - 60, by1 - 60))]
    s.add("Suction box cover handle", fuse(*[box(q - 5, q + 5, -5, 5, 0, 40) for q in (-45, 45)], box(-50, 50, -5, 5, 40, 50)), loop, mat="304L", cover=True, explode=(0, 0, 3700))
    put = lambda nm, sh, mat, loc=None, **k: s.add(nm, sh, [t * q for t in trains for q in (loc or [Location()])], mat=mat, **{**kw, **k})
    ID, R = FAN_ID, FAN_ID / 2
    # soft connection
    put("Fan flexible connector", tube(ID + 8, ID, Z_DAMP - 8 - Z_FLEX - 60).moved(Location((0, 0, Z_FLEX + 30))), "FABRIC", kind="buy", note="Stops fan vibration reaching the roof.")
    put("Fan connector spigot", fuse(fan_ring(Z_DAMP - 8), tube(ID + 16, ID + 8, 32).moved(Location((0, 0, Z_DAMP - 40)))), "PANEL")
    put("Fan connector inner spigot", tube(ID + 16, ID + 8, 32).moved(Location((0, 0, Z_FLEX))), "PANEL")
    # backdraft damper: four blades hung from their top edges, with a fixed piece above and below
    step, rows = 165.0, (330.0, 165.0, 0.0, -165.0)
    zh = Z_DAMP + 30
    chord = lambda y, r: math.sqrt(r * r - y * y)
    reach = (0, 40, 80, 120, 165, 170)
    wide = lambda y, q: min(chord(y - q, R - 5), chord(y - 0.31 * q, R - 5))                    # half width: shut, and swung up 72 degrees
    blade = lambda y, less, h: extrude_poly([(wide(y, q) - less, -q) for q in reach] + [(less - wide(y, q), -q) for q in reversed(reach)], h)
    seg = [cut(rod(ID + 2, 3).moved(Location((0, 0, zh - 12))), box(-500, 500, -331.0, 157.0, 0, 900), *[cut(blade(y, 12, 40), box(-500, 500, -8, 5, -1, 50)).moved(Location((0, y, zh - 30))) for y in rows[:2]])]
    cas = fuse(fan_ring(Z_DAMP), fan_ring(Z_FAN - 8), tube(ID + 12, ID, Z_FAN - Z_DAMP - 16).moved(Location((0, 0, Z_DAMP + 8))), *seg)
    cas = cut(cas, *[bar(10, (-chord(y, R + 5), y, zh), (1, 0, 0), 2 * chord(y, R + 5)) for y in rows])
    put("Backdraft damper casing", cas, "GALV")
    note = "Light blades hung from their top edges. The air of the running fan lifts them; those of the idle fan hang shut, so air cannot run backward through it."
    for i, y in enumerate(rows):
        c = chord(y, R)
        strip = blade(y, 0, 2).moved(Location((0, 0, -1)))
        flap = cut(fuse(strip, rod(16, 2 * c - 26).moved(frame((-c + 13, 0, 0), (1, 0, 0)))), rod(10, 1000).moved(frame((-500, 0, 0), (1, 0, 0))))
        for k, (nm, tilt) in enumerate((("running", -72), ("standby", -4.5))):
            s.add(f"Backdraft damper blade {i + 1}, {nm} fan", flap, trains[k] * Location((0, y, zh), (tilt, 0, 0)), mat="6061", note=note, **kw)
        put(f"Backdraft damper hinge pin {i + 1}", rod(9.6, 2 * c + 8).moved(frame((-c - 4, 0, 0), (1, 0, 0))), "304L", [Location((0, y, zh))])
    # fan
    mh, _, ml, msd, msl, ma, mb, _ = MOTOR[132]                 # shaft height, length, shaft, foot spacing
    shelf_y = -mh - 10.0
    half = math.sqrt((R - 1) ** 2 - shelf_y**2) + 3
    zm = Z_FAN + 170.0                                          # motor shaft shoulder
    shell = fuse(tube(ID + 12, ID, Z_ATT - Z_FAN - 16).moved(Location((0, 0, Z_FAN + 8))), fan_ring(Z_FAN), fan_ring(Z_ATT - 8))
    put("Fan casing", shell, "A36")
    foot = [(sx * ma / 2, zm + ml / 2 + sz * mb / 2) for sx in (-1, 1) for sz in (-1, 1)]
    shelf = cut(box(-half + 6, half - 6, shelf_y, shelf_y + 10, zm + 70, zm + 330), *[bar(12, (x, shelf_y - 20, z), (0, 1, 0), 50) for x, z in foot])
    put("Fan motor shelf", shelf, "A36", note="Welded across the casing. The motor stands on it on its own feet.")
    bolts(Tag(s, "FN", UP_OUT), 12, [t * frame((x, shelf_y, z), (0, -1, 0)) for t in trains for x, z in foot], L=25, nut=False)
    to_axis = Location(Plane(origin=(0, 0, zm), x_dir=(0, 0, -1), z_dir=(0, 1, 0)))
    s0 = len(s.items)
    add_motor(s, 132, [t * to_axis for t in trains], label="Extract fan motor", kw=f"{FAN_KW:g} kW, 1750 rpm, 480 V, for a zone where gas may be present")
    mine = list(s.items.values())[s0:]
    for it in mine:
        if "terminal box" in it.name:
            it.shape = cut(it.shape, mine[0].shape)
        it.cover, it.explode, it.dirty = True, tuple(float(v) for v in UP_OUT), True
    hub = cut(rev([(zm - 110, 0), (zm - 110, 90), (zm - 85, 150), (zm - 5, 150), (zm - 5, 0)], axis="z"), rod(msd, msl + 4).moved(Location((0, 0, zm - msl))))
    put("Fan hub", hub, "A356", kind="buy")
    put("Fan blade", fan_blade(150.0, 400.0, 150.0), "A356", [Location((0, 0, zm - 48), (0, 0, 360 / FAN_N * i)) for i in range(FAN_N)], kind="buy",
        note="Cast aluminium against a steel casing with a 3 mm tip gap. The mix does not spark if a blade ever rubs.")
    # outlet silencer
    za, zb = Z_ATT + 52, Z_COWL - 52                            # body of the silencer; a neck at each end leaves room for the flange bolts
    neck = lambda z: tube(ID + 12, ID, 44).moved(Location((0, 0, z)))
    wall = lambda z: tube(946, ID, 6).moved(Location((0, 0, z)))
    put("Fan silencer shell", fuse(fan_ring(Z_ATT), neck(Z_ATT + 8), wall(za), tube(946, 940, zb - za - 12).moved(Location((0, 0, za + 6))), wall(zb - 6), neck(zb), fan_ring(Z_COWL - 8)), "PANEL")
    put("Fan silencer wool", tube(940, ID + 2, zb - za - 12).moved(Location((0, 0, za + 6))), "WOOL")
    face = tube(ID + 2, ID, zb - za - 12).moved(Location((0, 0, za + 6)))
    put("Fan silencer facing", face, "GALV", mass=face.volume * 7850e-9 * 0.7)
    pod = lambda r, q: rev([(Z_ATT + 62 + q, 0), (Z_ATT + 62 + q, r * 0.6), (Z_ATT + 100, r), (Z_COWL - 90, r), (Z_COWL - 30 - q, r * 0.35), (Z_COWL - 30 - q, 0)], axis="z")
    put("Fan silencer pod core", pod(128.0, 2.0), "WOOL")
    sk = cut(pod(130.0, 0.0), pod(128.0, 2.0))
    put("Fan silencer pod skin", sk, "GALV", mass=sk.volume * 7850e-9 * 0.7, note="Fills the dead space behind the motor and doubles the lined surface.")
    put("Fan silencer pod arm", box(130.0, R - 0.4, -2, 2, Z_ATT + 130, Z_COWL - 130), "304L", [Location((0, 0, 0), (0, 0, a)) for a in (90, 210, 330)])
    # weather cowl
    ctop, cbot = 222.0, 50.0
    cowl = fuse(tube(ID + 6, ID, ctop).moved(Location((0, 0, Z_COWL + 8))), fan_ring(Z_COWL))
    a = math.atan((ctop - cbot) / (ID + 6))
    slant = extrude_poly([(-900, 0), (900, 0), (900, 900), (-900, 900)], 1400).moved(Location(Plane(origin=(-700, -R - 3, Z_COWL + 8 + cbot), x_dir=(0, math.cos(a), math.sin(a)), z_dir=(1, 0, 0))))
    put("Fan weather cowl", cut(cowl, slant), "PANEL", note="Cut on a slant with the top overhanging, so rain cannot fall into the fan.")
    put("Fan outlet guard", wire_disc(R - 1, 40.0, 3.0).moved(Location((0, 0, Z_COWL + 30))), "304L", kind="buy")
    # joints
    for z, t1, t2 in ((Z_DAMP, 8, 8), (Z_FAN, 8, 8), (Z_ATT, 8, 8), (Z_COWL, 8, 8)):
        bolts(Tag(s, "FN", UP_OUT), 10, [t * Location((x, y, z + t2)) for t in trains for x, y in FAN_RING], grip=t1 + t2)
    # cradles on rubber pads
    pads = []
    for zz, r in ((Z_FAN + 60, R + 6), (Z_ATT - 45, R + 6)):         # both under the fan casing, inside the roof edge
        for t, nm in zip(trains, ("running", "standby")):
            y = (t * Location((0, 0, zz))).position.Y
            bot = max(ztop(TR, y - 40), ztop(TR, y + 40)) + 12 - FAN_Z
            cr = cut(box(-330, 330, bot + 8, -r * 0.72, zz - 5, zz + 5), rod(2 * r, 60).moved(Location((0, 0, zz - 30))))
            ft = [box(sx * 270 - 60, sx * 270 + 60, bot, bot + 8, zz - 40, zz + 40) for sx in (-1, 1)]
            s.add(f"Fan cradle, {nm} fan", fuse(cr, *ft), t, mat="A36", **kw)
            pads += [t * Location((sx * 270, bot - 12, zz)) for sx in (-1, 1)]
    s.add("Fan cradle pad", box(-60, 60, 0, 12, -40, 40), pads, mat="RUBBER", kind="buy", **kw)


def wire_disc(r, pitch, d):
    """Round wire guard in local xy, two layers."""
    n = int(r // pitch)
    out = []
    for i in range(-n, n + 1):
        q = i * pitch
        h = math.sqrt(max(r * r - (abs(q) + d / 2) ** 2, 1))
        out += [box(q - d / 2, q + d / 2, -h, h, 0, d), box(-h, h, q - d / 2, q + d / 2, d, 2 * d)]
    return Compound(children=out)


# ================================================================ generator hot air outlet
#  Generator top flange (Z 3150), soft connector, box through the roof, out over the sill in the left wall and under the support steel,
#  along a lined duct below the filter house and up a lined stack beside it. The right side has no room: 750 mm between a column and the
#  generator cables, and the two roof sections over the gearbox slide out there.
HOT_X = (-4698.0, -3435.0)                    # duct where it passes the wall, x
HOT_D = (-3230.0, -1930.0, 2806.0, 3926.0)    # duct along the package: y, z
HOT_S = (-1100.0, 200.0)                      # stack, x
LID_Z, STACK_Z, NOZ = 3997.0, 10000.0, 1100.0 # top of the box, top of the stack, clear width of its nozzle
JOINT_FREE = 156.0                            # free fabric between the straps of the expansion joint at the wall
UP_HOT, OUT_HOT = (0, 0, 3000), (0, -2600, 600)
FLEX = (3150.0, 3244.0)                       # generator flange face, flange under the box
HOT_PTS = ([(float(x), HOT_O[3] + 20) for x in np.linspace(HOT_O[0] - 20, HOT_O[1] + 20, 6)] + [(HOT_O[0] - 20, float(y)) for y in np.linspace(-1210, 1220, 8)]
           + [(HOT_O[1] + 20, float(y)) for y in np.linspace(-1210, 1220, 8)] + [(-3400.0, HOT_O[2] - 20), (-3044.0 - 60, HOT_O[2] - 20)])
ARM_X = (-4790.0, -2800.0)                    # hangers below the long beam of the support steel
RIG_X = (HOT_S[0] - 115.0, HOT_S[1] + 115.0)  # beams that carry the stack


def lined(b, opens, stub=None):
    """Shell, wool and perforated facing of a box duct b = (x0, x1, y0, y1, z0, z1). opens: (axis, sign, box limits of the opening).
    stub: box of a short neck in front of an opening."""
    def body(q):
        x0, x1, y0, y1, z0, z1 = [v + (q if i % 2 == 0 else -q) for i, v in enumerate(b)]
        parts = [box(x0, x1, y0, y1, z0, z1)]
        for ax, sg, o in opens:
            o = [v + (q if i % 2 == 0 else -q) for i, v in enumerate(o)]
            f = b[2 * ax + (sg > 0)]
            o[2 * ax], o[2 * ax + 1] = (f - q - 1, f + 90) if sg > 0 else (f - 90, f + q + 1)
            parts.append(box(*o))
        return fuse(*parts)
    out = fuse(box(*b), box(*stub)) if stub else box(*b)
    b2, b49, b50 = body(2.5), body(49.0), body(50.0)
    return cut(out, b2), cut(_one(out.intersect(b2)), b49), cut(_one(out.intersect(b49)), b50)


def ring3(o, i, ax, a, b):
    """Rectangular ring in the plane across axis ax, from a to b along it. o and i: the four limits in the other two axes."""
    k = lambda r, p, q: (p, q, *r) if ax == 0 else ((r[0], r[1], p, q, r[2], r[3]) if ax == 1 else (*r, p, q))
    return cut(box(*k(o, a, b)), box(*k(i, a - 1, b + 1)))


def arc_vane(c, r, a0, along_, lo, hi, t=2.0):
    """Quarter circle sheet. c: centre in the plane across the axis along_, a0: start angle."""
    n = 10
    p = [(c[0] + q * math.cos(math.radians(a0 + 90 * i / n)), c[1] + q * math.sin(math.radians(a0 + 90 * i / n))) for q, seq in ((r, range(n + 1)), (r + t, range(n, -1, -1))) for i in seq]
    if along_ == "x":
        return yz(p, lo, hi)
    return xz(p, lo, hi) if along_ == "y" else extrude_poly(p, hi - lo).moved(Location((0, 0, lo)))


def hot_air_outlet(s, w=None):
    """First call collects the wall screws, second draws."""
    e = DC
    wall = [(-4762.0, 2900.0), (-4762.0, 3300.0), (-3413.0, 2900.0), (-3413.0, 3300.0), (-4500.0, 2787.0), (-4066.0, 2787.0), (-3650.0, 2787.0)]
    if w is not None:
        for x, z in wall:
            w.screw(e, at(e, "-Y", x, z), e.g + 3.0)
        return
    o, up = D_OUT, dict(cover=True, explode=UP_HOT)
    # soft connector on the generator
    z0, z1 = FLEX
    pts = around(o[1] - o[0] + 60, o[3] - o[2] + 60, 160.0, (o[0] + o[1]) / 2, (o[2] + o[3]) / 2)
    ring_ = lambda z: holes(rring(grow(o, 60), o, z, z + 6), [Location((x, y, z + 6)) for x, y in pts], 14, depth=7)
    s.add("Hot air connector gasket", cut(rring(grow(o, 60), o, z0, z0 + 3), *[box(x - 8, x + 8, y - 8, y + 8, z0 - 1, z0 + 4) for x, y in pts]), mat="RUBBER", explode=(0, 0, 500))
    s.add("Hot air connector flange", ring_(z0 + 3), mat="A36", explode=(0, 0, 700), note="Bolts to the top of the generator frame: M12 holes on a rectangle 30 mm outside the 1000 x 1500 opening.")
    bolts(Tag(s, "HG", (0, 0, 1100), cover=False), 12, [Location((x, y, z0 + 9)) for x, y in pts], L=30, nut=False)
    s.add("Hot air soft connector", rring(grow(o, 4), o, z0 + 9, z1), mat="FABRIC", kind="buy", explode=(0, 0, 900), note="Fabric sleeve. It keeps generator vibration out of the roof and lets the frame grow as it warms.")
    # box: tub through the roof, lid above it
    x0, x1, y1 = HOT_O[0] + 2, HOT_O[1] - 2, HOT_O[3] - 2
    prof = lambda q: [(y1 - q, 3250 + q), (y1 - q, LID_Z - q), (HOT_O[2] + q, LID_Z - q), (HOT_O[2] + q, HOT_D[2] + q), (-900, HOT_D[2] + q), (-480, 3125 + q), (-150, 3250 + q)]
    inside = fuse(yz(prof(2), x0 + 2, x1 - 2), box(HOT_X[0] + 2, HOT_X[1] - 2, -1500, HOT_O[2] + 5, HOT_D[2] + 2, LID_Z - 2))
    shell = cut(fuse(yz(prof(0), x0, x1), box(*HOT_X, -1352, HOT_O[2] + 1, HOT_D[2], LID_Z)), inside, box(*o, 3200, 3300))
    zf = CURB_H + 6
    lip = [box(a, b, c, d, 0, 3) for a, b, c, d in ((x0 - 42, x1 + 42, y1 - 1, y1 + 42), (x0 - 42, x0 + 1, HOT_O[2] - 2, y1), (x1 - 1, x1 + 42, HOT_O[2] - 42, y1), (HOT_X[1] + 8, x1, HOT_O[2] - 42, HOT_O[2] + 1))]
    drill = lambda q, z: holes(q, [Location((x, y, z + 3)) for x, y in HOT_PTS], 9, depth=4)
    lips = lambda z: drill(fuse(*[q.moved(Location((0, 0, z))) for q in lip]), z)
    spig = ring3((*HOT_X, *HOT_D[2:]), (HOT_X[0] + 2, HOT_X[1] - 2, HOT_D[2] + 2, HOT_D[3] - 2), 1, -1395, -1351)
    tub = fuse(cut(shell, box(-5000, -3000, -1360, 1600, zf, 4100)), lips(CURB_H + 3), cut(spig, box(-5000, -3000, -1500, -1300, zf, 4100)))
    s.add("Hot air box, lower part", tub, mat="PANEL", note="Takes the generator's hot air to the left, over the sill in the wall. Hangs in the roof opening by its flange.", **up)
    s.add("Hot air box flange under the floor", ring_(z1), mat="A36", note="Welded under the box. The soft connector is clamped to it.", explode=UP_HOT)
    lid = fuse(cut(shell, box(-5000, -3000, -1360, 1600, 2700, zf + 3)), lips(zf + 3), cut(spig, box(-5000, -3000, -1500, -1300, 2700, zf + 3)), box(HOT_X[0] + 1, HOT_X[1] - 1, -1352, -1350, HOT_D[3] - 2, LID_Z - 1))
    s.add("Hot air box, lid", lid, mat="PANEL", note="Low enough to slide out to the right under the support steel.", **up)
    for z in (CURB_H, zf):
        s.add("Hot air box gasket", cut(fuse(*[q.moved(Location((0, 0, z))) for q in lip]), yz(prof(0), x0, x1), *[box(x - 6, x + 6, y - 6, y + 6, z - 1, z + 4) for x, y in HOT_PTS]), mat="RUBBER", **up)
    bolts(Tag(s, "HT", UP_HOT), 8, [Location((x, y, zf + 6)) for x, y in HOT_PTS], grip=18)
    s.add("Hot air box lagging", box(x0 + 60, x1 - 60, HOT_O[2] + 60, y1 - 60, LID_Z, LID_Z + 40), mat="WOOL", spec="Mineral wool in a sheet jacket, 40 mm", **up)
    a_, b_ = (x1 - 3, -600.0), (HOT_X[1] - 3, HOT_O[2] + 3)
    guide = extrude_poly([a_, b_, (b_[0] - 2, b_[1] + 1), (a_[0] - 2, a_[1] + 1)], 1300).moved(Location((0, 0, 2700)))
    s.add("Hot air flow guide", _one(guide.intersect(inside)), mat="GALV", note="Leads the air past the corner of the box.", **up)
    r = 95.0
    ps = [(-50 + 1500 * k / 8, 3262 + 725 * k / 8) for k in range(1, 8)]
    s.add("Turning vane, hot air box", fuse(*[arc_vane((y - .707 * r, z - .707 * r), r, 0, "x", o[0], o[1]) for y, z in ps], *[yz([(-20, 3262), (1440, 3967), (1440, 3987), (-20, 3282)], a, a + 3) for a in (o[0] - 3, o[1])]), mat="GALV",
          note="Seven curved sheets on two rails. They turn the air with less loss than a plain corner.", **up)
    # wall frame and flexible joint
    u = lambda q0, q1, g: cut(box(-4777 + g, -3398 - g, -q1, -q0, 2772 + g, 3470), box(HOT_X[0] - .5, HOT_X[1] + .5, -1400, -1300, HOT_D[2] - .5, 3500))
    s.add("Hot air wall flange", holes(u(1347.8, 1350.8, 0), [at(e, "-Y", x, z, 8.0) for x, z in wall], 9, depth=5), mat="PANEL", cover=True, explode=OUTWARD["-Y"], note="Closes the wall round the duct.")
    s.add("Hot air wall gasket", cut(u(1342.8, 1347.8, 2), *[box(x - 9, x + 9, -1350, -1340, z - 9, z + 9) for x, z in wall]), mat="RUBBER", cover=True, explode=OUTWARD["-Y"])
    out = dict(cover=True, explode=OUT_HOT)
    oo = lambda g: (HOT_X[0] - g, HOT_X[1] + g, HOT_D[2] - g, HOT_D[3] + g)
    s.add("Hot air expansion joint", ring3(oo(4), oo(0), 1, -1572, -1358), mat="FABRIC", kind="buy", note="Fabric sleeve. The room stands on the baseplate and the duct hangs from the support steel, so each can move alone.", **out)
    s.add("Expansion joint strap", ring3(oo(6), oo(4), 1, -10, 10), [Location((0, y, 0)) for y in (-1374, -1374 - JOINT_FREE - 20)], mat="304L", kind="buy", **out)
    # duct and stack: four lined boxes
    dy0, dy1, dz0, dz1 = HOT_D
    sx0, sx1 = HOT_S
    zm, xj, xk, zj = 6960.0, HOT_X[1] + 60, sx0 - 60, dz1 + 94          # joints: middle of the stack, after the first bend, before and above the second
    pieces = [("Hot air duct, first bend", (*HOT_X, dy0, -1530.0, dz0, dz1), [(1, 1, None), (0, 1, (0, 0, dy0, dy1, dz0, dz1))]),
              ("Hot air duct, straight", (xj + 1.5, xk - 1.5, dy0, dy1, dz0, dz1), [(0, -1, None), (0, 1, None)]),
              ("Hot air duct, second bend", (sx0, sx1, dy0, dy1, dz0, zj - 1.5), [(0, -1, (0, 0, dy0, dy1, dz0, dz1)), (2, 1, None)]),
              ("Hot air stack, lower part", (sx0, sx1, dy0, dy1, zj + 1.5, zm - 1.5), [(2, -1, None), (2, 1, None)]),
              ("Hot air stack, upper part", (sx0, sx1, dy0, dy1, zm + 1.5, STACK_Z - 300), [(2, -1, None), (2, 1, None)])]
    drain = (120.0, -2000.0)
    note = {"Hot air duct, first bend": "Passes under the support steel and turns the air along the package.", "Hot air duct, second bend": "Turns the air up. Rain that falls in while the set stands still leaves by the drain at its low corner.",
            "Hot air stack, lower part": "Stands on two beams across the support steel. Releases the generator's hot air 2.6 m above the filter house roof, clear of every air intake.",
            "Hot air stack, upper part": "Lined with 50 mm of wool behind perforated sheet, which takes out the fan noise."}
    for nm, b, op in pieces:
        op = [(ax, sg, q or b) for ax, sg, q in op]
        sh, wl, fc = lined(b, op, {"Hot air duct, first bend": (HOT_X[1] - 5, xj - 1.5, dy0, dy1, dz0, dz1), "Hot air duct, second bend": (xk + 1.5, sx0 + 5, dy0, dy1, dz0, dz1)}.get(nm))
        if "second bend" in nm:
            sh, wl, fc = [cut(q, rod(60.5, 80).moved(Location((*drain, dz0 - 10)))) for q in (sh, wl, fc)]
        s.add(nm, sh, mat="PANEL", spec="Galvanised sheet 2.5 mm, painted", note=note.get(nm, "Runs below the lowest weather hoods, 560 mm clear of them."), **out)
        s.add(f"{nm}: wool", wl, mat="WOOL", **out)
        s.add(f"{nm}: facing", fc, mat="GALV", mass=fc.volume * 7850e-9 * 0.7, **out)
    # flanged joints
    def joint(ax, at_, lim):
        g = (lim[0] - 40, lim[1] + 40, lim[2] - 40, lim[3] + 40)
        c = ((lim[0] + lim[1]) / 2, (lim[2] + lim[3]) / 2)
        q = around(lim[1] - lim[0] + 44, lim[3] - lim[2] + 44, 220.0, *c)
        n = [(1, 0, 0), (0, 1, 0), (0, 0, 1)][ax]
        P = lambda a, d: [(d, *a), (a[0], d, a[1]), (*a, d)][ax]
        hole = [frame(P(a, at_ + 20), n) for a in q]
        s.add("Duct joint flange", holes(ring3(g, lim, ax, at_ - 6.5, at_ - 1.5), hole, 11, depth=40), mat="A36", **out)
        s.add("Duct joint flange", holes(ring3(g, lim, ax, at_ + 1.5, at_ + 6.5), hole, 11, depth=40), mat="A36", **out)
        s.add("Duct joint gasket", holes(ring3(g, lim, ax, at_ - 1.5, at_ + 1.5), hole, 12, depth=40), mat="RUBBER", **out)
        bolts(Tag(s, "HD", OUT_HOT), 10, [frame(P(a, at_ + 6.5), n) for a in q], grip=13)
    joint(0, xj, (dy0, dy1, dz0, dz1))
    joint(0, xk, (dy0, dy1, dz0, dz1))
    joint(2, zj, (sx0, sx1, dy0, dy1))
    joint(2, zm, (sx0, sx1, dy0, dy1))
    # turning vanes in both bends
    r = 150.0
    d2 = [(HOT_X[1] - 50 + (HOT_X[0] - HOT_X[1] + 100) * k / 8, dy1 - 50 + (dy0 - dy1 + 100) * k / 8) for k in range(1, 8)]
    s.add("Turning vane, first bend", Compound(children=[arc_vane((x + .707 * r, y + .707 * r), r, 180, "z", dz0 + 50.5, dz1 - 50.5) for x, y in d2]), mat="GALV", explode=OUT_HOT, note="Seven sheets welded between floor and roof of the duct.")
    d3 = [(sx0 + 50 + (sx1 - sx0 - 100) * k / 8, dz1 - 50 + (dz0 - dz1 + 100) * k / 8) for k in range(1, 8)]
    s.add("Turning vane, second bend", Compound(children=[arc_vane((x - .707 * r, z + .707 * r), r, 270, "y", dy0 + 50.5, dy1 - 50.5) for x, z in d3]), mat="GALV", explode=OUT_HOT)
    # nozzle and guard
    c = ((sx0 + sx1) / 2, (dy0 + dy1) / 2)
    sqr = lambda h, z: Wire.make_polygon([(c[0] + a * h, c[1] + b * h, z) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))], close=True)
    loft_ = lambda q: Solid.make_loft([sqr(650 - q, STACK_Z - 297), sqr(NOZ / 2 + 2.5 - q, STACK_Z)], True)
    s.add("Hot air stack nozzle", fuse(cut(loft_(0), loft_(2.5)), rring((sx0 - 25, sx1 + 25, dy0 - 25, dy1 + 25), (sx0 + 4, sx1 - 4, dy0 + 4, dy1 - 4), STACK_Z - 300, STACK_Z - 296)), mat="PANEL", note="Speeds the air up to 11 m/s, so it rises clear and rain cannot fall in while the set runs.", **out)
    s.add("Hot air stack bird guard", wire_guard(NOZ + 30, NOZ + 30, 50.0), Location((*c, STACK_Z)), mat="304L", kind="buy", **out)
    # drain
    s.add("Hot air stack drain pipe", sweep_tube([(*drain, dz0 + 48), (*drain, 180), (drain[0], drain[1] - 160, 180)], 60.3, 52.5, r=76), mat="GALV", explode=OUT_HOT, note="Empties onto the yard slab.")
    s.add("Drain pipe foot", fuse(box(-75, 75, -75, 75, 0, 10), rod(48, 139).moved(Location((0, 0, 10)))), Location((*drain, 0)), mat="A36", explode=OUT_HOT)
    # hangers below the long beam
    ho = dict(explode=(0, -2600, 1400))
    zb = 4044.0
    for x, ys, nm in ((ARM_X[0], (-2100.0, -3060.0), "first bend"), (ARM_X[1], (dy1 - 80, dy0 + 80), "straight duct")):
        arm = cut(hss(64, 64, 5, 1700).moved(frame((x, -1590, zb - 32), (0, -1, 0))), *[rod(18, 120).moved(Location((x, y, zb - 90))) for y in ys])
        s.add(f"Duct hanger arm, {nm}", arm, mat="A500C", note="Clamped under the long beam of the support steel. No holes are drilled in the beam.", **ho)
        if nm == "first bend":
            lug, z_, ln = [box(x - 28, HOT_X[0], y - 30, y + 30, 3790, 3800) for y in ys], 3770, 300
            lug = [cut(q, rod(18, 40).moved(Location((x, y, 3780)))) for q, y in zip(lug, ys)]
            nz = (3790 - 14.8, 3800, zb)
        else:
            lug, z_, ln = [box(x - 18, x + 40, y - 40, y + 40, dz1, dz1 + 10) for y in ys], dz1 + 10, zb + 26 - dz1 - 10
            nz = (zb - 64 - 14.8, zb)
        s.add(f"Duct hanger lug, {nm}", Compound(children=lug), mat="A36", **ho)
        s.add(f"Hanger rod M16, {nm}", rod(16, ln), [Location((x, y, z_)) for y in ys], mat="8.8", **ho)
        s.std("EN-HNUT", "Hanger nut M16", lambda: hex_nut(16), [Location((x, y, z)) for y in ys for z in nz], mat="8.8", explode=ho["explode"])
        yc = [(-1877.0 - 20, 1), (-1623.0 + 20, -1)]
        for y, sg in yc:
            s.add("Hanger clamp plate, upper", cut(fuse(box(-75, 75, -30, 60, 14.6, 28.6), box(-75, 75, -30, 18, 0, 14.6)), *[rod(18, 60).moved(Location((a, 0, -5))) for a in (-50, 50)]), Location((x, y, zb), (0, 0, 0 if sg > 0 else 180)), mat="A36", **ho)
            s.add("Hanger clamp plate, lower", cut(box(-75, 75, -30, 30, -76, -64), *[rod(18, 60).moved(Location((a, 0, -90))) for a in (-50, 50)]), Location((x, y, zb)), mat="A36", **ho)
        bolts(s, 16, [Location((x + a, y, zb + 28.6)) for y, _ in yc for a in (-50, 50)], grip=104.6, explode=ho["explode"])
    # two beams across the support steel carry the stack
    zt, (d, bf, tf, tw, _) = 4350.0, WSHAPE["W8x31"]
    beam = ibeam("W8x31", 2430).moved(along((0, -985, zt + d / 2), (0, -3415, zt + d / 2))[0])
    beam = cut(beam, box(-150, 150, -1330, -900, zt + 82, zt + 300))
    beam = fuse(beam, box(-51, 51, -1420, -985, zt + 72, zt + 82))
    clampy = [(-1897.0, 1), (-1603.0, -1), (-1297.0, 1), (-1003.0, -1)]
    seat_y = (-3000.0, -2160.0)
    beam = holes(beam, [Location((a, y, zt + tf)) for y, _ in clampy for a in (-60, 60)], 22, depth=30)
    beam = holes(beam, [Location((a, y, zt + d)) for y in seat_y for a in (-60, 60)], 22, depth=20)
    s.add("Stack support beam W8x31", beam, [Location((x, 0, 0)) for x in RIG_X], mat="A992", note="Lies on the filter house beam and the silencer beam and is clamped to both, so the stack cannot tip. Cut down at the inner end to pass under the silencer.", **ho)
    for y, sg in clampy:
        s.add("Stack beam clamp", cut(fuse(box(-90, 90, -30, 60, -28.6, -14.6), box(-90, 90, -30, 18, -14.6, 0)), *[rod(22, 60).moved(Location((a, 0, -40))) for a in (-60, 60)]), [Location((x, y, zt), (0, 0, 0 if sg > 0 else 180)) for x in RIG_X], mat="A36", **ho)
    bolts(s, 20, [Location((x + a, y, zt + tf)) for x in RIG_X for y, _ in clampy for a in (-60, 60)], grip=tf + 28.6, explode=ho["explode"])
    s.add("Stack beam end tie", hss(100, 100, 6, RIG_X[1] - RIG_X[0] - tw).moved(frame((RIG_X[0] + tw / 2, -3360, zt + d / 2), (1, 0, 0))), mat="A500C", note="Welded between the two support beams.", **ho)
    br = fuse(box(0, 210, -70, 70, 0, 16), *[xz([(0, 16), (165, 16), (165, 30), (20, 260), (0, 260)], a, a + 10) for a in (-60, 50)])
    br = holes(br, [Location((115 + a, 0, 16)) for a in (-60, 60)], 22, depth=20)
    spots = [Location((sx1, y, zt + d)) for y in seat_y] + [Location((sx0, y, zt + d), (0, 0, 180)) for y in seat_y]
    s.add("Stack bracket", br, spots, mat="A36", note="Welded to the stack through a pad behind the lining.", **ho)
    bolts(s, 20, [q * Location((115 + a, 0, 16)) for q in spots for a in (-60, 60)], grip=16 + tf, explode=ho["explode"])


# ================================================================ small wall and roof equipment
@memo
def cover_strip(out, lo, hi, axis, pipes, pins, tubes=()):
    """One piece of a pipe opening cover, local z from 0 to 6."""
    x0, x1, z0, z1 = out
    r = box(x0, x1, lo, hi, 0, 6) if axis == "z" else box(lo, hi, z0, z1, 0, 6)
    tools = [Solid.make_cylinder(OD[n] / 2 + (12, 5, 28)[thin], 20).moved(Location((x, z, -5))) for x, z, n, thin in pipes]
    tools += [Solid.make_cylinder(3.3, 20).moved(Location((x, z, -5))) for x, z in pins]
    tools += [Solid.make_cylinder(5.5, 20).moved(Location((x, z, -5))) for x, z in tubes if z0 < z < z1 and x0 < x < x1]
    return cut(r, *tools)


@memo
def grommet(od, thin):
    """Rubber ring held in the edge of the cover strips and closing on the pipe."""
    r = od / 2
    if thin:
        return rev([(0, r), (0, r + 5), (6, r + 5), (6, r + 9), (10, r + 9), (10, r)], axis="z")
    return rev([(-5, r), (-5, r + 16), (0, r + 16), (0, r + 12), (6, r + 12), (6, r + 20), (11, r + 20), (11, r)], axis="z")


def pipe_covers(s):
    """Split covers over the pipe openings."""
    for name, sv in SERV.items():
        e, k = sv.e, lx(sv.side)
        base = at(e, sv.side, 0, 0, e.g + e.s)                         # local x runs along +X on the left wall, along -X on the right
        out = OUTWARD[sv.side]
        flip_ = lambda r: (r[0], r[1], *r[2:]) if k > 0 else (-r[1], -r[0], *r[2:])
        ow, sp = flip_(sv.out), sv.split if sv.axis == "z" or k > 0 else tuple(-q for q in reversed(sv.split))
        pipes, pins = tuple((k * x, *q) for x, *q in sv.pipes), tuple((k * x, z) for x, z in sv.pins)
        cx, cz, cw, ch = k * sv.cut[0], *sv.cut[1:]
        g = cut(rring(ow, (cx - cw / 2, cx + cw / 2, cz - ch / 2, cz + ch / 2), 0, 3), *[box(x - 7, x + 7, z - 7, z + 7, -1, 4) for x, z in pins])
        kw = dict(cover=True, explode=out)
        s.add(f"Pipe opening gasket, {name}", g, base, mat="RUBBER", **kw)
        ends = [ow[2], *sp, ow[3]] if sv.axis == "z" else [ow[0], *sp, ow[1]]
        for i, (a, b) in enumerate(zip(ends, ends[1:])):
            a, b = a + (0.5 if i else 0), b - (0.5 if i < len(ends) - 2 else 0)
            s.add(f"Pipe opening cover {i + 1}, {name}", cover_strip(ow, a, b, sv.axis, pipes, pins, tuple((k * x, z) for x, z in getattr(sv, "tubes", ()))), base * Location((0, 0, 3)), mat="A36", finish="white",
                  note="The joints between the strips run through the pipe centres, so they come off around the pipes. The hole behind is wider than the pipe flanges.", **kw)
        for x, z, n, thin in pipes:
            if thin == 2:                                      # the pipe is still bending upward here: radius 228.6 about Y -1271.4, Z 771.4
                bend = Solid.revolve(Face(Wire.make_circle(OD[n] / 2 + 0.3, Plane((x, -1271.4, 771.4 + 228.6), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))), 90, Axis((x, -1271.4, 771.4), (1, 0, 0)))
                pad = (base * Location((x, z, 9))) * Location()
                s.add(f"Pipe seal boot, {name}", cut(rod(2 * (OD[n] / 2 + 45), 6).moved(pad), bend), mat="RUBBER", kind="buy", note="Split rubber boot cut to the pipe, which is still in its bend where it passes the wall.", **kw)
                continue
            pn = f"EN-GROM-{n:g}{'T' if thin else ''}{'' if k > 0 else 'R'}"
            s.std(pn, f"Pipe seal ring NPS {n:g}, split", lambda n=n, thin=thin: grommet(OD[n], thin), base * Location((x, z, 3)), mat="RUBBER", kind="buy", explode=out, note="Lets the pipe move as it warms, and keeps noise and fire gas inside.")
            s.items[pn].cover = True
        spots, hw = [base * Location((x, z, 0)) for x, z in pins], Tag(s, "WL" if k > 0 else "WR", out)
        hw.std("RN-M6", "Rivet nut M6, flat head", lambda: rivet_nut(6), spots, mat="8.8")
        bolts(hw, 6, [q * Location((0, 0, 9)) for q in spots], L=20, nut=False)
    x, z, n = DRAIN
    r, q = OD[n] / 2, DC.g + DC.s
    ring_ = rev([(-55, r - 20), (-55, r + 5.9), (q, r + 5.9), (q, r + 15), (q + 5, r + 15), (q + 5, r - 20)], axis="z").moved(at(DC, "-Y", x, z))
    s.add("Drain pipe wall seal", cut(ring_, rod(2 * r + 4, 400).moved(frame((x, -1150.0, z + 7.6), (0, -1, -0.04)))), mat="RUBBER", kind="buy", cover=True, explode=OUTWARD["-Y"], note="Silicone ring bonded into the wall panel. Its lips are drawn 2 mm clear of the pipe.")


def bus_duct_surround(s, w=None):
    """Aluminium plates that close the wall round the generator bus duct (parts/_el_cubicle.py: X -4580 to -3220, Z 1470 to 2530)."""
    x0, x1 = DB_R[3]
    z0, z1, f = 1450.0, 2550.0, DC.f
    xm, zm = (x0 + x1) / 2, (z0 + z1) / 2
    pts = around(x1 - x0 + f, z1 - z0 + f, PITCH["D"])
    base = at(DC, "+Y", xm, zm)
    if w is not None:
        for a, b in pts:
            w.screw(DC, base * Location((a, b, 0)), DC.g + 3.0)
        return
    lo, hi = xm - BUS[1], xm - BUS[0]                                   # duct edges in local x, which runs along -X
    hole = (lo - 10, hi + 10, BUS[2] - 10 - zm, BUS[3] + 10 - zm)
    big = ((x0 - x1) / 2 - f, (x1 - x0) / 2 + f, (z0 - z1) / 2 - f, (z1 - z0) / 2 + f)
    plate = holes(rring(big, hole, DC.g, DC.g + 3), [Location((a, b, 20)) for a, b in pts], clearance(8), depth=30)
    mid = (lo + hi) / 2
    kw = dict(cover=True, explode=OUTWARD["+Y"])
    for nm, a, b in (("left", mid + 0.5, 2000.0), ("right", -2000.0, mid - 0.5)):
        s.add(f"Bus duct surround, {nm} half", _one(plate.intersect(box(a, b, -900, 900, -5, 50))), base, mat="6061", note="Aluminium, because the field round the generator leads would heat a steel plate. In two halves so it fits round the duct.", **kw)
    body = ((x0 - x1) / 2, (x1 - x0) / 2, (z0 - z1) / 2, (z1 - z0) / 2)
    q = RIVNUT[8][1] / 2 + 0.5
    s.add("Bus duct surround gasket", cut(rring(grow(body, f - 2), grow(body, 1), 0, DC.g), *[box(a - q, a + q, b - q, b + q, -1, 9) for a, b in pts]), base, mat="RUBBER", **kw)
    s.add("Bus duct seal", rring(hole, (lo, hi, BUS[2] - zm, BUS[3] - zm), -16, DC.g + 6), base, mat="RUBBER", kind="buy", note="Soft rubber round the duct. The duct moves with the generator, the wall does not.", **kw)


TRANSIT_PINS = [(-168.0, -118.0), (-168.0, 118.0), (168.0, -118.0), (168.0, 118.0), (0.0, -118.0), (0.0, 118.0), (-168.0, 0.0), (168.0, 0.0)]


def panel_handles(s):
    """Grab handles on the removable left wall of the turbine room."""
    h = fuse(sweep_tube([(-90, 0, 4), (-90, 0, 50), (90, 0, 50), (90, 0, 4)], 14, r=18), *[rod(38, 4).moved(Location((x, 0, 0))) for x in (-90, 90)])
    spots = []
    for (x0, x1), zs in ((TB_L[0], (3365.0,)), (TB_L[1], (1700.0, 2318.0, 3400.0)), (TB_L[2], (980.0, 2250.0, 3400.0))):
        for z in zs:
            c, d = (x0 + x1) / 2, min((x1 - x0) / 2 - 130, 330.0)
            spots += [at(TC, "-Y", c + sg * d, z, TC.g + TC.s) for sg in ((-1, 1) if d > 150 else (0,))]
    s.add("Panel handle", h, spots, mat="304L", kind="buy", cover=True, explode=OUTWARD["-Y"], note="Welded to the panel sheet. The heaviest panel of this wall weighs about 90 kg, so it is steadied by the handles while a crane or the hoist takes the weight.")


def cable_entries(s):
    """Frames with rubber packing blocks where cables pass the right hand walls."""
    fr = fuse(rring((-180, 180, -130, 130), (-142, 142, -92, 92), 0, 6), rring((-148, 148, -98, 98), (-142, 142, -92, 92), -70, 0))
    fr = cut(holes(fr, [Location((x, y, 6)) for x, y in TRANSIT_PINS], 6.6, depth=10), *[rod(14, 2.2).moved(Location((x, y, -1))) for x, y in TRANSIT_PINS])
    locs, pins = [], []
    for k, (x, z, w, h) in TRAY.items():
        e = TC if k == "turbine" else DC
        q = at(e, "+Y", x, z, e.g + e.s)
        locs.append(q)
        pins += [q * Location((a, b, 0)) for a, b in TRANSIT_PINS]
    kw = dict(cover=True, explode=OUTWARD["+Y"])
    s.add("Cable entry frame", fr, locs, mat="304L", kind="buy", note="Cables from the control house pass here in rubber blocks peeled to fit each cable, which hold back fire, gas and noise.", **kw)
    blk = cut(box(-35.2, 35.2, -29, 29, -60, 0), rod(34, 62).moved(Location((0, 0, -61))))
    cells = [(-105.75 + 70.5 * i, -62.0 + 58.5 * j) for i in range(4) for j in range(3)]
    s.add("Cable packing block", blk, [q * Location((x, y, 0)) for q in locs for x, y in cells], mat="RUBBER", kind="buy", **kw)
    s.add("Cable packing plug", rod(34, 60).moved(Location((0, 0, -60))), [q * Location((x, y, 0)) for q in locs for x, y in cells], mat="RUBBER", kind="buy", finish="blue", note="Taken out when a cable goes in.", **kw)
    s.add("Cable packing wedge", box(-141, 141, 84.5, 91.5, -60, 0), locs, mat="304L", kind="buy", **kw)
    hw = Tag(s, "WR", OUTWARD["+Y"])
    hw.std("RN-M6", "Rivet nut M6, flat head", lambda: rivet_nut(6), pins, mat="8.8")
    bolts(hw, 6, [q * Location((0, 0, 6)) for q in pins], L=16, nut=False)


GB_FAN_PINS = around(540.0, 540.0, 200.0)


def gearbox_fan(s):
    """Small wall fan that pulls air past the couplings and the gearbox, which the generator's own air flow does not reach."""
    q = at(DC, "+Y", GB_FAN[0], GB_FAN[1], DC.g + DC.s)
    kw = dict(cover=True, explode=OUTWARD["+Y"])
    plate = holes(cut(box(-285, 285, -285, 285, 0, 4), rod(500, 20).moved(Location((0, 0, -5)))), [Location((x, y, 4)) for x, y in GB_FAN_PINS], 6.6, depth=6)
    plate = cut(plate, *[rod(14, 2.2).moved(Location((x, y, -1))) for x, y in GB_FAN_PINS])
    s.add("Gearbox end fan casing", fuse(plate, tube(506, 500, 160).moved(Location((0, 0, -160)))), q, mat="PANEL", kind="buy", note="Moves 1 m3/s of the filtered air past the couplings and gearbox and out through this wall.", **kw)
    s.add("Gearbox end fan motor", fuse(rod(150, 190).moved(Location((0, 0, -320))), rod(60, 60).moved(Location((0, 0, -130)))), q, mat="GJL-250", kind="buy", mass=14.0, finish="blue", note="0.55 kW.", **kw)
    s.add("Gearbox end fan motor arm", box(75.6, 249.0, -10, 10, -156, -150), [q * Location((0, 0, 0), (0, 0, a)) for a in (30, 150, 270)], mat="A36", kind="buy", **kw)
    s.add("Gearbox end fan hub", cut(rod(120, 60).moved(Location((0, 0, -100))), rod(60, 40).moved(Location((0, 0, -110)))), q, mat="A356", kind="buy", **kw)
    s.add("Gearbox end fan blade", fan_blade(60.0, 246.0, 60.0), [q * Location((0, 0, -72), (0, 0, 72 * i)) for i in range(5)], mat="A356", kind="buy", **kw)
    fr = rring((-262, 262, -262, 262), (-252, 252, -252, 252), 4, 60)
    s.add("Gearbox end fan shutter frame", fr, q, mat="GALV", kind="buy", **kw)
    fl = fuse(box(-250, 250, -103, 0, -0.75, 0.75), rod(8, 504).moved(frame((-252, 0, 0), (1, 0, 0))))
    s.add("Gearbox end fan shutter blade", fl, [q * Location((0, 245 - 100 * i, 16), (-24, 0, 0)) for i in range(5)], mat="6061", kind="buy", note="Lifted by the air flow. Falls shut when the fan stops.", **kw)
    side = lambda pts, a, b: Solid.extrude(Face(Wire.make_polygon([(a, y, z) for z, y in pts], close=True)), Vector(b - a, 0, 0))
    top = side([(4, 284), (64, 284), (420, 60), (420, -60), (418, -60), (418, 58.5), (63, 282), (4, 282)], -285, 285)
    cheek = [(4, 284), (64, 284), (420, 60), (420, -60), (64, -284), (4, -284)]
    s.add("Gearbox end fan hood", fuse(top, side(cheek, -285, -283), side(cheek, 283, 285)), q, mat="PANEL", **kw)
    pins = [q * Location((x, y, 0)) for x, y in GB_FAN_PINS]
    hw = Tag(s, "WR", OUTWARD["+Y"])
    hw.std("RN-M6", "Rivet nut M6, flat head", lambda: rivet_nut(6), pins, mat="8.8")
    bolts(hw, 6, [p * Location((0, 0, 4)) for p in pins], L=16, nut=False)


COLLAR_PTS = around(D_IN[1] - D_IN[0] + 132, D_IN[3] - D_IN[2] + 132, 260.0, (D_IN[0] + D_IN[1]) / 2, (D_IN[2] + D_IN[3]) / 2)


def collar_clamps(s):
    """Clamps that hold the foot of the filter house air sleeve on the roof curb. Its flange is 50 wide and 6 thick on a 3 mm gasket."""
    x0, x1, y0, y1 = D_IN
    dog = holes(fuse(box(-28, 14, -20, 20, 9, 17), box(6, 14, -20, 20, 0, 9)), [Location((0, 0, 17))], 9, depth=20)
    locs = []
    for x, y in COLLAR_PTS:
        n = (1, 0) if x > x1 else (-1, 0) if x < x0 else (0, 1) if y > y1 else (0, -1)
        if (x > x1 or x < x0) and (y > y1 or y < y0):
            continue                                            # none at the corners
        locs.append(Location(Plane(origin=(x, y, CURB_D), x_dir=(*n, 0), z_dir=(0, 0, 1))))
    s.add("Air sleeve clamp", dog, locs, mat="A36", cover=True, explode=UP, note="Grips the flange of the soft sleeve from the filter house. Slack it off and the sleeve lifts away.")
    bolts(Tag(s, "RF", UP), 8, [q * Location((0, 0, 17)) for q in locs], grip=23)


# ================================================================ inside the turbine room
def hoist(s):
    """Runway beam across the room under the eave beams, with a hand chain hoist. Nothing electrical hangs in the gas zone."""
    y0, y1 = TC.yi0 + 75.0, TC.yi1 - 14.4                        # the left bracket leaves room for the end of the outside extension
    ztp = TC.ze
    d, b, tf, tw, _ = WSHAPE["W8x48"]
    loc, ln = along((RUN_X, y0, ztp - d / 2), (RUN_X, y1, ztp - d / 2))
    hl = [(sx * 60.0, yy) for sx in (-1, 1) for yy in (TC.yi0 + 105, TC.yi0 + 165, TC.yi1 - 90, TC.yi1 - 150)]
    spare = [(sx * 60.0, TC.yi0 + 45) for sx in (-1, 1)]          # for the extension
    beam = holes(ibeam("W8x48", ln).moved(loc), [Location((RUN_X + x, y, ztp)) for x, y in hl], 22, depth=30)
    stops = [(yy, sg) for yy, sg in ((y0 + 18, 1), (y1 - 18, -1))]
    beam = holes(beam, [frame((RUN_X + 10, yy + sg * 26, ztp - d + tf + 45), (1, 0, 0)) for yy, sg in stops], 17.5, depth=30)
    s.add("Hoist beam W8x48", beam, mat="A992", note="Runs across the room above the engine. For an engine change the left wall comes off. An extension beam with its own outer leg then passes under the eave, bolts to the two spare holes in the left bracket, and the engine travels out sideways on the hoist.")
    br = []
    for f, sg, reach in ((TC.yi0, 1, 196.0), (TC.yi1, -1, 180.0)):
        ys = lambda a, b_: sorted((f + sg * a, f + sg * b_))
        seat = box(RUN_X - 120, RUN_X + 120, *ys(0, reach), ztp, ztp + 20)
        back = box(RUN_X - 120, RUN_X + 120, *ys(0, 16), ztp + 20, ztp + 190)
        gus = [yz([(f + sg * 16, ztp + 20), (f + sg * (reach - 4), ztp + 20), (f + sg * (reach - 4), ztp + 40), (f + sg * 40, ztp + 180), (f + sg * 16, ztp + 180)], RUN_X + x - 6, RUN_X + x + 6) for x in (-96, 96)]
        br.append(holes(fuse(seat, back, *gus), [Location((RUN_X + x, y, ztp + 20)) for x, y in hl + spare if abs(y - f) < 200], 22, depth=30))
    s.add("Hoist beam bracket, left", br[0], mat="A572-50", note="Welded to the inside face of the eave beam. The hoist beam hangs from it on four M20 bolts. The two free holes take the extension beam during an engine change.")
    s.add("Hoist beam bracket, right", br[1], mat="A572-50", note="Welded to the inside face of the eave beam. The hoist beam hangs from it on four M20 bolts.")
    bolts(s, 20, [Location((RUN_X + x, y, ztp + 20)) for x, y in hl], grip=20 + tf)
    z0 = ztp - d + tf
    for sx in (-1, 1):
        q = fuse(box(*sorted((sx * tw / 2, sx * (tw / 2 + 55))), -8, 8, z0, z0 + 90), box(*sorted((sx * tw / 2, sx * (tw / 2 + 12))), 8, 48, z0, z0 + 90))
        q = cut(q, bar(16, (sx * tw / 2, -20, z0), (0, 1, 0), 90))           # clears the rolled corner of the beam
        s.add("Trolley end stop", holes(q, [frame((60, 26, z0 + 45), (1, 0, 0))], 17.5, depth=120), [Location((RUN_X, yy, 0), (0, 0, 0 if sg > 0 else 180)) for yy, sg in stops], mat="A36")
    bolts(s, 16, [frame((RUN_X + tw / 2 + 12, yy + sg * 26, z0 + 45), (1, 0, 0)) for yy, sg in stops], grip=tw + 24)
    # trolley and hoist, parked at the right end
    p = Location((RUN_X, 1330.0, ztp - d))                      # underside of the beam
    zw = tf + 62.5
    plate = [box(sx * 112 if sx > 0 else -124, 124 if sx > 0 else -112, -170, 170, -75, 125) for sx in (-1, 1)]
    plate = [cut(q, *[bar(36, (-140, yy, zw), (1, 0, 0), 280) for yy in (-105, 105)], bar(45, (-140, 0, -42), (1, 0, 0), 280)) for q in plate]
    for q in plate:
        s.add("Hoist trolley side plate", q, p, mat="A572-50", kind="buy")
    wheel = rev([(60, 18), (60, 62.5), (103.5, 62.5), (103.5, 73), (110, 73), (110, 18)])
    s.add("Hoist trolley wheel", wheel, [p * Location((0, yy, zw)) for yy in (-105, 105)] + [p * Location((0, yy, zw), (0, 0, 180)) for yy in (-105, 105)], mat="BRONZE", kind="buy", note="Bronze, so it cannot strike sparks on the beam.")
    s.add("Hoist trolley axle", bar(36, (60, 0, 0), (1, 0, 0), 76), [p * Location((0, yy, zw)) for yy in (-105, 105)] + [p * Location((0, yy, zw), (0, 0, 180)) for yy in (-105, 105)], mat="42CrMo4", kind="buy")
    s.add("Hoist load shaft", bar(45, (-138, 0, -42), (1, 0, 0), 276), p, mat="42CrMo4", kind="buy")
    body = fuse(bar(230, (-105, 0, -190), (1, 0, 0), 210), bar(170, (105, 0, -190), (1, 0, 0), 50), *[box(x - 9, x + 9, -45, 45, -120, -10) for x in (-60, 60)])
    s.add("Chain hoist 5 t, body", cut(body, bar(45, (-140, 0, -42), (1, 0, 0), 280), *[bar(12, (x, 0, -400), (0, 0, 1), 110) for x in (-45, 45)]), p, mat="GJS-400", kind="buy", mass=62.0, finish="yellow", note="Hand chain hoist for 5 t. The engine weighs less than half of that.")
    s.add("Chain hoist load chain", fuse(*[bar(12, (x, 0, -395), (0, 0, 1), 98) for x in (-45, 45)]), p, mat="42CrMo4", kind="buy", note="Drawn as plain bars.")
    s.add("Chain hoist bottom block", fuse(box(-70, 70, -38, 38, -480, -395), rod(70, 40).moved(Location((0, 0, -520)))), p, mat="42CrMo4", kind="buy", finish="yellow")
    arc = [(62 * math.cos(math.radians(a)), 0.0, -640 + 62 * math.sin(math.radians(a))) for a in (110, 60, 10, -40, -90, -140, -185)]
    s.add("Chain hoist hook", sweep_tube([(0, 0, -520), (0, 0, -560)] + arc, 32, r=24), p, mat="42CrMo4", kind="buy", note="Turns on a bearing, so the engine can be swung round as it leaves.")
    s.add("Chain hoist hand chain", fuse(*[bar(7, (130, yy, -1750), (0, 0, 1), 1474) for yy in (-55, 55)], sweep_tube([(130, -55, -1750), (130, -55, -1805), (130, 55, -1805), (130, 55, -1750)], 7, r=50)), p, mat="A36", kind="buy", finish="steel")


@memo
def grating(w, ln, pitch=30.0, cross=200.0):
    """Bar grating, bearing bars along Y, origin at one corner, top face at z = 0."""
    n, m = int((w - 10) // pitch), max(1, int((ln - 10) // cross))
    x0, y0 = (w - (n - 1) * pitch) / 2, (ln - (m - 1) * cross) / 2
    bars = [box(x0 + i * pitch - 2.5, x0 + i * pitch + 2.5, 5, ln - 5, -32, 0) for i in range(n)]
    rods = [box(5, w - 5, y0 + j * cross - 3, y0 + j * cross + 3, -6, 0) for j in range(m)]
    band = rring((0, w, 0, ln), (5, w - 5, 5, ln - 5), -32, 0)
    return fuse(band, *bars, *rods)


FLOOR = [(2342.0, 2985.0, 620.0, 1714.0), (2987.0, 3434.0, 1120.0, 1714.0), (3436.0, 3975.0, 620.0, 1714.0), (3977.0, 4516.0, 620.0, 1714.0), (4518.0, 4846.0, 1120.0, 1714.0),
         (2342.0, 2985.0, -1214.0, -620.0), (3436.0, 3975.0, -1214.0, -620.0), (3977.0, 4516.0, -1214.0, -620.0)]
Z_WALK = 845.5                                # top of the grating, just below the door sills


def floor(s):
    """Grating walkways both sides of the engine, left open round the mount towers."""
    size = defaultdict(list)
    for x0, x1, y0, y1 in FLOOR:
        size[(x1 - x0, y1 - y0)].append(Location((x0, y0, Z_WALK)))
    for (a, b), locs in size.items():
        s.add(f"Floor grating {a:.0f} x {b:.0f}", grating(a, b), locs, mat="GRATING", explode=(0, 0, 250))
    for ys, (a, b) in (((1150.0, 1690.0), (2342.0, 4846.0)), ((650.0, -650.0, -1190.0), (2342.0, 2985.0)), ((650.0, -650.0, -1190.0), (3436.0, 4516.0))):
        s.add("Floor bearer", hss(38.1, 63.5, 4.8, b - a), [along((a, y, 781.75), (b, y, 781.75))[0] for y in ys], mat="A500C", spec="HSS 64 x 38 x 4.8, ASTM A500 Grade C, galvanised", note="Lies on the cross beams of the baseplate and lifts the walkway 95 mm, so spills drain away under it.")


def seals(s):
    """Seals to the inlet plenum on both sides of it, and the flexible seal round the engine exhaust."""
    # turbine room to the plenum aft wall
    for nm, a, b in (("foot", 851.6, CORNER_Z[0]), ("removable", *CORNER_Z), ("head", CORNER_Z[1], 3345.0)):
        s.add(f"Seal land, front left post, {nm}", box(2230, 2238, -1239.4, -1189.4, a, b), mat="A36", note="Welded to the post. Gives the plenum seal a flat face.")
    bar_ = fuse(box(*BACK, 820, 3400), *[box(BACK[1], 2230, -1341, BACK[3], a, b) for a, b in ((850, 985), (3245, 3400))])
    s.add("Front left corner bar", bar_, mat="A572-50", note="Welded to the head and foot of the front left post. It carries that corner of the roof and the hoist while the middle of the post is out, so no prop is needed.")
    s.add("Seal land, sill", box(2230, 2238, -1189.4, 1140, 851.6, 942), mat="A36")
    ring_ = Solid.extrude(Face(Wire.make_polygon([(2180, -1234, 892), (2180, 1190, 892), (2180, 1190, 3416), (2180, -1234, 3416)], close=True),
                               [Wire.make_polygon([(2180, -1194, 932), (2180, 1150, 932), (2180, 1150, 3376), (2180, -1194, 3376)], close=True)]), Vector(50, 0, 0))
    strip_ = box(2170, 2240, -1240, -1193, 932, 3376)
    s.add("Plenum seal, left strip", _one(ring_.intersect(strip_)), mat="RUBBER", kind="buy", spec="Closed cell silicone rubber, fire rated, squeezed 30 %", explode=(-250, 0, 0), note="Pulled out for an engine change.")
    ring_ = cut(ring_, strip_)
    s.add("Plenum seal, turbine room", ring_, mat="RUBBER", kind="buy", spec="Closed cell silicone rubber, fire rated, squeezed 30 %", explode=(-250, 0, 0), note="The plenum aft wall is the front wall of this room. This frame of soft rubber closes the 50 mm gap.")
    # driven room to the plenum front wall
    y0, y1, x1 = CPL[0] - 50, CPL[1] + 50, 1036.0
    ho = lambda x, a, b, c, d: [(x, a, c), (x, b, c), (x, b, d), (x, a, d)]
    frame_ = lambda x, dx, o, i: Solid.extrude(Face(Wire.make_polygon(ho(x, *o), close=True), [Wire.make_polygon(ho(x, *i), close=True)]), Vector(dx, 0, 0))
    collar = fuse(box(993, x1, y0, y0 + 4, 750, 2700), box(993, x1, y1 - 4, y1, 750, 2700), box(993, x1, y0 + 4, y1 - 4, 2696, 2700), frame_(x1, 6, (y0 - 18, y1 + 18, 750, 2718), (y0 + 22, y1 - 22, 930, 2678)))
    s.add("Coupling opening collar", collar, mat="A36", note="Carries the seal back to the plenum wall, past the clamp on the oil pump's suction pipe. Welded to the wall frame and to the baseplate.")
    s.add("Plenum seal, driven room", frame_(x1 + 6, 1080 - x1 - 6, (y0 - 16, y1 + 16, 884, 2716), (y0 + 20, y1 - 20, 928, 2680)), mat="RUBBER", kind="buy", spec="Closed cell silicone rubber, fire rated, squeezed 30 %", explode=(250, 0, 0),
          note="The coupling tunnel and the shaft driven oil pump sit in this opening. The plenum front wall closes it, and this seal fills the gap.")
    # engine exhaust
    xw = TC.xi1 - TC.g - 3.5                                     # room side of the exhaust opening panel
    xf = L.eng(L.ENGINE["exhaust_flange"][0])
    rf = L.ENGINE["exhaust_flange_od"]
    ax = Location((0, L.Y_ENG, L.Z_CL))
    clamp = holes(rev([(xw - 13, 709), (xw - 13, 746), (xw - 5, 746), (xw - 5, 709)]), circle(36, 728, origin=(xw - 13, 0, 0), axis=(-1, 0, 0)), 11, depth=20)
    s.add("Exhaust seal clamp ring", clamp, ax, mat="321H", explode=(-300, 0, 0))
    out_ = [(xw - 5, 746), (xw - 5, 692), (xw + 18, 688.4), (xf + 3, 684.9), (xf - 4, 684.9), (xf - 4, 680.4), (xf + 4, 680.4), (xw + 25, 686.4), (xw, 697), (xw, 746)]
    s.add("Exhaust seal fabric", holes(rev(out_), circle(36, 728, origin=(xw - 5, 0, 0), axis=(-1, 0, 0)), 11, depth=20), ax, mat="FABRIC", kind="buy", explode=(-150, 0, 0),
          spec="Layered glass and ceramic fabric with stainless foil, 5 mm", note="Folded loose, so the engine can grow 8 mm aft and settle on its mounts without pulling on the wall.")
    s.add("Exhaust seal rope", Solid.revolve(Face(Wire.make_circle(10, Plane((xf, 0, rf + 10), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))), 360, Axis.X), ax, mat="CERAMIC", kind="buy", explode=(-150, 0, 0),
          spec="Ceramic fibre rope in Inconel wire braid, 1000 C", note="Rests on the rim of the engine exhaust flange.")
    s.add("Exhaust seal strap", tube(2 * 686.5, 2 * 685.2, 7).moved(frame((xf - 4, 0, 0), (1, 0, 0))), ax, mat="304L", kind="buy", explode=(-150, 0, 0), note="Spring strap that keeps the rope pressed on the flange.")
    q = [ax * k for k in circle(36, 728, origin=(xw - 13, 0, 0), axis=(-1, 0, 0))]
    bolts(s, 10, q, L=25, nut=False, explode=(-300, 0, 0))
    s.add("Exhaust seal backing ring", holes(rev([(xw + 3.6, 712), (xw + 3.6, 744), (xw + 13.6, 744), (xw + 13.6, 712)]), circle(36, 728, origin=(xw + 3, 0, 0), axis=(-1, 0, 0)), 10, depth=20), ax, mat="A36", note="Tapped ring behind the panel lining. The clamp ring screws into it.")


def bleed_seals(s):
    """Flexible seals round the two bleed air sleeves. The fabric is clamped to the panel and strapped to each sleeve inside the hole."""
    xw, r = TC.xi1 - TC.g - 3.5, BLEED_OD / 2
    ex = dict(explode=(-300, 0, 0))
    ax = [Location((0, y, BLEED_Z)) for y in BLEED_Y]
    sheet = lambda a, b, rr: cut(box(a, b, -650, 650, 2818, 3482), *[bar(2 * rr, (a - 5, y, BLEED_Z), (1, 0, 0), 30) for y in BLEED_Y])
    drill = lambda q, d: cut(q, *[bar(d, (xw - 30, y, z), (1, 0, 0), 60) for y, z in BLEED_PINS])
    cuff = rev([(xw - 5, 284), (xw, 283), (xw + 16, r + 4.4), (xw + 48, r + 4.4), (xw + 48, r + .4), (xw + 13, r + .4), (xw - 5, 276)])
    s.add("Bleed sleeve seal fabric", drill(fuse(sheet(xw - 5, xw, 281), *[cuff.moved(q) for q in ax]), 15), mat="FABRIC", kind="buy", spec="Layered glass and ceramic fabric with stainless foil, 5 mm", note="Lets both sleeves move as the exhaust collector grows, and keeps fire gas inside the room.", **ex)
    s.add("Bleed sleeve seal clamp plate", drill(sheet(xw - 9, xw - 5, 280), 7), mat="321H", **ex)
    s.add("Bleed sleeve seal strap", tube(2 * r + 11.2, 2 * r + 8.8, 12).moved(frame((xw + 28, 0, 0), (1, 0, 0))), ax, mat="304L", kind="buy", note="Spring strap that holds the fabric on the sleeve.", **ex)
    spots = [at(TC, "+X", y, z, TC.g + 3.5, inside=True) for y, z in BLEED_PINS]
    hw = Tag(s, "BS", (-300, 0, 0), cover=False)
    hw.std("RN-M6", "Rivet nut M6, flat head", lambda: rivet_nut(6), spots, mat="8.8")
    bolts(hw, 6, [q * Location((0, 0, 9)) for q in spots], L=20, nut=False)


# ================================================================ booster fans for the generator air, in the roof opening below the filter house
#  Each fan: z down with the air, z = 0 on the underside of the deck plate.
BOOST_Y, BOOST_ID, BOOST_KW, BOOST_HUB, BOOST_N = (36.0, 700.0, 1364.0), 644.0, 7.5, 130.0, 9
BOOST_Z = 3690.0
CLEAN_ROOM = (290.0, 470.0)                   # suction left in the room by the filter house, clean filters and at the change alarm, Pa


def booster_fans(s):
    xm, up = (D_IN[0] + D_IN[1]) / 2, dict(explode=(0, 0, -500))
    R, n = BOOST_ID / 2, BOOST_N
    t = [Location(Plane(origin=(xm, y, BOOST_Z), x_dir=(1, 0, 0), z_dir=(0, 0, -1))) for y in BOOST_Y]
    put = lambda nm, sh, mat, loc=None, **k: s.add(nm, sh, [q * a for q in t for a in (loc or [Location()])], mat=mat, **{**up, **k})
    pin = [(a, b) for a in (-318.0, 318.0) for b in (-300.0, 300.0)]
    deck = cut(box(D_IN[0], D_IN[1], D_IN[2], D_IN[3], BOOST_Z, BOOST_Z + 8), *[rod(BOOST_ID, 30).moved(Location((xm, y, BOOST_Z - 10))) for y in BOOST_Y])
    s.add("Booster fan deck", holes(deck, [q * Location((a, b, 0)) for q in t for a, b in pin], 11, depth=30), mat="A36", note="Welded inside the roof opening. The three fans are bolted on from below.", **up)
    shell = fuse(tube(BOOST_ID + 8, BOOST_ID, 412).moved(Location((0, 0, 8))), cut(box(-345, 345, -327, 327, 0, 8), rod(BOOST_ID, 20).moved(Location((0, 0, -5)))))
    put("Booster fan casing", holes(shell, [Location((a, b, 8)) for a, b in pin], 11, depth=10), "A36", note="Three equal fans push filter house air into the room and hold it 30 Pa above the outside air. If one stops, the other two speed up and the generator keeps running.")
    bolts(Tag(s, "BF", up["explode"], cover=False), 10, [q * Location((a, b, 8)) for q in t for a, b in pin], grip=16)
    # motor in the hub, on a shelf across the casing
    mh, _, ml, msd, msl, ma, mb, _ = MOTOR[132]
    zm, sy = 150.0, -mh - 10.0
    half = math.sqrt((R - 1) ** 2 - sy**2) + 2
    foot = [(a * ma / 2, zm + ml / 2 + b * mb / 2) for a in (-1, 1) for b in (-1, 1)]
    shelf = cut(box(-half + 6, half - 6, sy, sy + 10, zm + 65, 415), *[bar(12, (x, sy - 20, z), (0, 1, 0), 50) for x, z in foot if z < 440])
    put("Booster fan motor shelf", shelf, "A36", note="Welded across the casing.")
    bolts(Tag(s, "BF", up["explode"], cover=False), 12, [q * frame((x, sy, z), (0, -1, 0)) for q in t for x, z in foot], L=25, nut=False)
    s0 = len(s.items)
    add_motor(s, 132, [q * Location(Plane(origin=(0, 0, zm), x_dir=(0, 0, -1), z_dir=(0, 1, 0))) for q in t], label="Booster fan motor", kw=f"{BOOST_KW:g} kW, two pole, 480 V, on a variable speed drive that follows the room pressure")
    mine = list(s.items.values())[s0:]
    for it in mine:
        if "terminal box" in it.name:
            it.shape = cut(it.shape, mine[0].shape)
        it.explode, it.dirty = tuple(float(v) for v in up["explode"]), True
    h = BOOST_HUB
    put("Booster fan hub", cut(rev([(zm - 110, 0), (zm - 110, 70), (zm - 85, h), (zm - 5, h), (zm - 5, 0)], axis="z"), rod(msd, msl + 4).moved(Location((0, 0, zm - msl)))), "A356", kind="buy")
    put("Booster fan blade", fan_blade(h, R - 3, h), "A356", [Location((0, 0, zm - 48), (0, 0, 360 / n * i)) for i in range(n)], kind="buy")
    # shutters on top of the deck
    fr = cut(box(-345, 345, -328, 328, -148, -8), box(-342, 342, -325, 325, -160, 0))
    for a, b in pin:
        fr = cut(fr, rod(24, 30).moved(Location((a, b, -30))))
    put("Booster fan shutter frame", fr, "GALV", note="The flaps swing down in the air stream and close when their fan stops, so air cannot run back through it.")
    put("Booster fan shutter flap", fuse(box(-1, 1, -322, 322, 0, 126), bar(10, (0, -324, 0), (0, 1, 0), 648)), "6061", [Location((x, 0, -138)) for x in (-272, -136, 0, 136, 272)], kind="buy")
    s.add("Room pressure sensor", fuse(box(-35, 35, -50, 50, 0, 45), rod(8, 20).moved(frame((0, -50, 22), (0, -1, 0)))), at(DC, "+Y", -5268.95, 1700.0, inside=True), mat="A356", kind="buy", mass=0.8, note="Sets the speed of the booster fans. Alarm below zero.")


def extract_hood(s):
    """Plate under the extract opening that makes the fans draw from the hot end of the ceiling."""
    x0, x1, y0, y1 = 3862.0, 4600.0, -1040.0, 1380.0
    z = 3702.0
    s.add("Extract collecting plate", fuse(box(x0, x1, y0, y1, z, z + 2), box(x0, x0 + 2, y0, y1, z + 2, TR.zb - 1), *[box(x0 + 2, x0 + 340, a, a + 2, z + 2, TR.zb - 1) for a in (y0, y1 - 2)], box(x1 - 2, x1, y0, y1, z - 25, z)),
          mat="GALV", explode=UP, note="Closed at the front and open at the back, so air has to cross the whole room and leaves from the hottest part of the ceiling. Gas from any leak rises to the same place.")
    s.add("Collecting plate hanger", rod(10, TR.zb + 3 - z - 2), [Location((x, y, z + 2)) for x in (4250.0, 4570.0) for y in (-980.0, -80.0, 1080.0, 1300.0)], mat="304L", explode=UP)


# ================================================================ carbon dioxide, detectors, alarms, lights
CO2_WALL_Y, CO2_IN_Y, CO2_FACE_Y = 1930.0, 1660.0, 2070.0      # outside pipe plane, inside riser plane, flange faces for the rack pipes
CO2_VALVE_Z = 1800.0
CO2_TOP, CO2_SIDE = 3725.0, 3350.0            # height of the main header (under the ceiling) and of the extended discharge line
SMLS = dict(mat="A106B", finish="red")


def co2_nozzle(d) -> Solid:
    """Horn nozzle, inlet at the origin, blowing toward +Z."""
    return cut(rev([(0, 0), (0, d / 2 + 5), (28, d / 2 + 5), (34, 16), (40, 16), (150, 46), (150, 0)], axis="z"),
               rev([(-1, 0), (-1, d / 2), (26, d / 2), (30, 4), (40, 4), (44, 13), (151, 43.5), (151, 0)], axis="z"))


def co2(s, w=None):
    """Two separate pipe systems: a main discharge that floods the room within a minute and an extended one that holds it for twenty."""
    names = ("main", "extended")
    struts = (1950.0, 2700.0, 3500.0)
    pins = [at(TC, "+Y", x, z, inside=True) for z in struts for x in (4484.0, 4524.0)]
    if w is not None:
        for q in pins:
            w.screw(TC, q, 41.0, 10, 60)
        return
    st = holes(fuse(box(-190, 190, -20.5, 20.5, 0, 2.5), box(-190, 190, -20.5, -18, 0, 41), box(-190, 190, 18, 20.5, 0, 41), box(-190, 190, -20.5, -12, 38.5, 41), box(-190, 190, 12, 20.5, 38.5, 41)),
               [Location((x - 4650.0, 0, 41)) for x in (4484.0, 4524.0)], 24, depth=60)
    s.add("Pipe strut", st, [at(TC, "+Y", 4650.0, z, inside=True) for z in struts], mat="GALV", kind="buy", note="Slotted steel channel, 41 x 41, screwed to the wall post.")
    s.add("Pipe strut spacer", tube(22, 11, 39.5).moved(Location((0, 0, 1.5))), pins, mat="GALV", kind="buy", note="Keeps the channel from being crushed by its screw.")
    for (x, nps), nm in zip(CO2_PIPE, names):
        lab = f"Carbon dioxide pipe, {nm} discharge"
        what = "Two 45 kg cylinders empty through this line in under a minute." if nm == "main" else "Feeds gas slowly for twenty minutes to make up what leaks out while the engine cools."
        # flange for the pipe from the cylinder rack, elbow, down to the lockout valve
        face = frame((x, CO2_FACE_Y, CO2_HIGH), (0, 1, 0), (1, 0, 0))
        s.std(f"FLG-{nps:g}-600-80-A105", f"Weld neck flange NPS {nps:g} Class 600, ASME B16.5", lambda: flange(nps, 600, "80"), face, mat="A105", note="Meets the pipe from the carbon dioxide cylinder rack.")
        fl = flange_len(nps, 600)
        v = frame((x, CO2_WALL_Y, CO2_VALVE_Z), (0, 0, 1), (1, 0, 0))
        up, dn = add_valve(s, nps, v, cls=600, kind="ball", tag="Lockout valve. It is shut and padlocked before anyone goes in, and a switch on it shows the control room that the room is safe to enter.")
        top, bot = up.position, dn.position
        s.add(lab + ", outside upper", pipe([(x, CO2_FACE_Y - fl, CO2_HIGH), (x, CO2_WALL_Y, CO2_HIGH), tuple(top)], nps, "80"), note=what, **SMLS)
        zl = CO2_LOW
        if nm == "main":
            run = [tuple(bot), (x, CO2_WALL_Y, zl), (x, CO2_IN_Y, zl), (x, CO2_IN_Y, CO2_TOP), (x, 1500.0, CO2_TOP), (x, -1060.0, CO2_TOP)]
            cross = [(x, 1440.0, CO2_TOP), (2480.0, 1440.0, CO2_TOP), (2480.0, -1060.0, CO2_TOP)]
            noz = [(x, 1250.0), (x, -1000.0), (2480.0, 1250.0), (2480.0, -1000.0)]
        else:
            run = [tuple(bot), (x, CO2_WALL_Y, zl), (x, CO2_IN_Y, zl), (x, CO2_IN_Y, CO2_SIDE), (x, 1590.0, CO2_SIDE), (2760.0, 1590.0, CO2_SIDE)]
            cross = None
            noz = [(4250.0, 1590.0), (2900.0, 1590.0)]
        z = CO2_TOP if nm == "main" else CO2_SIDE
        od = OD[nps]
        main_ = pipe(run, nps, "80")
        s.add(lab + ", into the room", main_, note=what, **SMLS)
        if cross:
            s.add(lab + ", front branch", cut(pipe(cross, nps, "80"), Solid.make_cylinder(od / 2, 400).moved(frame((x, 1640, z), (0, -1, 0)))), **SMLS)
        ends = [(run[-1], (0, -1, 0) if nm == "main" else (-1, 0, 0))] + ([(cross[-1], (0, -1, 0))] if cross else [])
        s.std(f"EN-CAP-{nps:g}", f"Pipe cap NPS {nps:g}", lambda: cut(rev([(-10, 0), (-10, od / 2 + 5), (14, od / 2 + 5), (20, od / 2), (20, 0)], axis="z"), rod(od, 40).moved(Location((0, 0, -40)))),
              [frame(p, n) for p, n in ends], mat="A105", kind="buy")
        # drops with nozzles
        drop = 90.0
        for q in noz:
            ax = (0, 1, 0) if nm == "main" else (1, 0, 0)
            base = frame((q[0], q[1], z), (0, 0, -1), ax)
            s.std(f"EN-BOSS-{nps:g}", f"Weld-on outlet NPS {nps:g} x 1/2", lambda: cut(rod(38, od / 2 + 20), Solid.make_cylinder(od / 2, 80).moved(frame((-40, 0, 0), (1, 0, 0))), rod(OD[0.5], 40).moved(Location((0, 0, od / 2 + 6)))),
                  base, mat="A105", kind="buy")
            s.std("EN-DROP", "Nozzle drop pipe NPS 1/2", lambda: tube(OD[0.5], OD[0.5] - 2 * WALL["80"][0.5], drop), base * Location((0, 0, od / 2 + 6)), mat="A106B", kind="buy")
            s.items["EN-DROP"].finish = "red"
            s.std("EN-NOZ", "Carbon dioxide nozzle", lambda: cut(co2_nozzle(OD[0.5]), rod(OD[0.5], 21).moved(Location((0, 0, -1)))), base * Location((0, 0, od / 2 + 6 + drop - 20)), mat="BRONZE", kind="buy",
                  note="Four on the main line, one over each corner, and two on the extended line.")
        # wall sleeve seals
        q = at(TC, "+Y", x, zl)
        s.std(f"EN-SLV-{nps:g}", f"Wall seal for pipe NPS {nps:g}", lambda: rev([(-60, od / 2), (-60, od / 2 + 20), (TC.g + TC.s, od / 2 + 20), (TC.g + TC.s, od / 2 + 42), (TC.g + TC.s + 5, od / 2 + 42), (TC.g + TC.s + 5, od / 2)], axis="z"),
              q, mat="RUBBER", kind="buy", explode=OUTWARD["+Y"], note="Silicone sleeve bonded into the panel.")
        # clamps on the struts
        yb = TC.yi1 - 41.0
        s.std(f"EN-CLP-{nps:g}", f"Pipe clamp NPS {nps:g}", lambda: cut(box(-od / 2 - 12, od / 2 + 12, -od / 2 - 8, yb - CO2_IN_Y, -12, 12), rod(od, 40).moved(Location((0, 0, -20)))),
              [Location((x, CO2_IN_Y, zz)) for zz in struts if zz < z - 60], mat="6061", kind="buy")
        if nm == "main":
            hang = lambda a: fuse(cut(box(-20, 20, -8, 8, -od / 2 - 8, od / 2 + 8), Solid.make_cylinder(od / 2, 40).moved(frame((0, -20, 0), (0, 1, 0)))), box(-3, 3, -8, 8, od / 2 + 8, a))
            up_t = TR.zb + 3 - z
            s.std("EN-HGR-A", "Pipe hanger, long", lambda: hang(up_t), [Location((xx, yy, z)) for xx in (x, 2480.0) for yy in (400.0, -700.0)], mat="304L", kind="buy", note="Hung from the roof lining.")
            s.std("EN-HGR-B", "Pipe hanger, short", lambda: hang(TC.zt - TC.H - z), [Location((xx, 1440.0, z), (0, 0, 90)) for xx in (2697.0, 3808.6)], mat="304L", kind="buy", note="Hung from a roof beam.")
        else:
            arm = lambda: fuse(cut(box(-14, 14, -od / 2 - 8, od / 2 + 8, -od / 2 - 8, od / 2 + 8), Solid.make_cylinder(od / 2, 60).moved(frame((-30, 0, 0), (1, 0, 0)))), box(-14, 14, od / 2 + 8, TC.yi1 - 1590.0, -4, 4))
            s.std("EN-HGR-C", "Pipe bracket", arm, [Location((xx, 1590.0, z)) for xx in (3392.4, 4504.0)], mat="304L", kind="buy", note="Welded to the wall post.")


def aim(p, target) -> Location:
    d = Vector(*target) - Vector(*p)
    return frame(p, tuple(d), (d.Y, -d.X, 0))


def fire_and_gas(s):
    """Gas, flame and heat detectors, alarms, manual release stations and signs."""
    buy = dict(kind="buy")
    # infrared gas detectors: probe along +Z of the placement, head behind
    probe = fuse(rod(60, 110).moved(Location((0, 0, -10))), rod(76, 12).moved(Location((0, 0, -12))), rod(46, 40).moved(Location((0, 0, -50))))
    head = fuse(box(-55, 55, -55, 55, -130, -50), rod(24, 30).moved(frame((0, -85, -90), (0, 1, 0))))
    x0 = TWR[0]
    lid = BOX_T[4] + 3
    inlet = [frame((x0, y, GAS_IN_Z), (1, 0, 0), (0, 1, 0)) for y in GAS_IN_Y]
    outlet = [Location((FAN_X, y, lid), (180, 0, 0)) for y in GAS_OUT_Y]
    s.add("Gas detector at the air intake", Compound(children=[probe, cut(head, rod(46, 60).moved(Location((0, 0, -55))))]), inlet, mat="316L", mass=3.2, explode=UP_IN, cover=True, **buy,
          note="Two infrared detectors. Gas from outside is caught before it is drawn into the room: the engine trips and the dampers shut.")
    s.add("Gas detector in the extract air", Compound(children=[probe, cut(head, rod(46, 60).moved(Location((0, 0, -55))))]), outlet, mat="316L", mass=3.2, explode=(0, 0, 3700), cover=True, **buy,
          note="Three infrared detectors, and any two must agree. Alarm at 3 % and trip at 8 % of the lowest flammable concentration.")
    # detectors inside, hung from the eave beams
    fire = (4050.0, 0.0, 1950.0)
    pts = [(2480.0, -1), (4720.0, -1), (2480.0, 1), (4540.0, 1)]
    bk = box(-40, 40, 0, 6, -40, 40)
    plates, eyes = [], []
    for x, sg in pts:
        yb = TC.yi0 if sg < 0 else TC.yi1
        plates.append(Location((x, yb, 3790.0), (0, 0, 0 if sg < 0 else 180)))
        ball = Vector(x, yb - sg * 95.0, 3688.0)               # swivel ball under the bracket
        eyes.append(aim(tuple(ball + (Vector(*fire) - ball).normalized() * 98), fire))
    s.add("Flame detector bracket", fuse(bk, box(-20, 20, 6, 100, -3, 3), box(-20, 20, 90, 100, -80, -3)), plates, mat="304L", **buy)
    eye = fuse(rod(100, 118).moved(Location((0, 0, -70))), rod(116, 10).moved(Location((0, 0, 48))), rod(30, 40).moved(Location((0, 0, -100))), Solid.make_sphere(21.9).moved(Location((0, 0, -98))))
    s.add("Flame detector", cut(eye, rod(70, 8).moved(Location((0, 0, 52)))), eyes, mat="316L", mass=3.0, finish="red", **buy,
          note="Looks for the ultraviolet and infrared light of a flame. One in each upper corner, aimed at the combustor; two that agree release the carbon dioxide.")
    s.add("Flame detector window", rod(70, 4).moved(Location((0, 0, 52))), eyes, mat="GLASS", **buy)
    heat = fuse(rod(70, 14).moved(Location((0, 0, -14))), rod(24, 90).moved(Location((0, 0, -104))), rod(44, 8).moved(Location((0, 0, -60))))
    ht = [(2697.0, -700.0), (2697.0, 1130.0)]
    s.add("Heat detector", heat, [Location((x, y, TC.zt - TC.H)) for x, y in ht] + [Location((4450.0, y, 3702.0)) for y in (-650.0, 950.0)] + [Location((x, y, DC.ze)) for x, y in ((-5717.5, 300.0), (-2560.0, 1200.0), (-900.0, 100.0), (450.0, 900.0))], mat="304L", mass=0.6, **buy,
          note="Trips at 160 C in the turbine room and 90 C in the driven room, whatever the smoke or steam in the air.")
    s.add("Gas detector above the fuel pipes", Compound(children=[probe, cut(head, rod(46, 60).moved(Location((0, 0, -55))))]), [Location((x, TC.yi0 + 62, 3560.0), (180, 0, 0)) for x in (4260.0,)], mat="316L", mass=3.2, **buy)
    s.add("Gas detector bracket", box(4215, 4305, TC.yi0, TC.yi0 + 5, 3610, 3790), mat="304L", **buy)
    # smoke detectors where the generator air leaves
    s.add("Smoke detector", fuse(rod(110, 22).moved(Location((0, 0, -22))), rod(80, 26).moved(Location((0, 0, -48)))), [Location((-3900.0, 1606.0, DC.ze)), Location((-3020.0, 1650.0, DC.ze))], mat="A356", mass=0.5, finish="white", **buy)
    # outside: alarm light and horn, manual release, signs. (enclosure, side, x or y, base height)
    sites = [(TC, "+Y", 3180.0, 2560.0), (TC, "-Y", 3493.7, 2560.0)]
    calm = [(DC, "+Y", -5120.0, 2560.0), (DC, "+Y", -2200.0, 2560.0), (DC, "-X", 110.0, 2560.0)]
    on = lambda q, z: at(q[0], q[1], q[2], z, q[0].g + q[0].s)
    for grp, side in (("right", "+Y"), ("left", "-Y"), ("end", "-X")):
        both_, tc = [q for q in sites + calm if q[1] == side], [q for q in sites if q[1] == side]
        kw = dict(cover=True, explode=OUTWARD[side], **buy)
        s.add(f"Alarm light base, {grp}", box(-55, 55, -55, 55, 0, 60), [on(q, 2700.0) for q in both_], mat="A356", mass=0.9, finish="red", **kw)
        s.add(f"Alarm light, {grp}", rev([(60, 0), (60, 42), (110, 42), (135, 28), (140, 0)], axis="z"), [on(q, 2700.0) for q in both_], mat="GLASS", mass=0.3, finish="red", note="Flashes with the horn for 30 seconds before the gas is released, so anyone inside can leave." if tc else "Flashes with the horn when the fire system alarms.", **kw)
        s.add(f"Alarm horn, {grp}", fuse(box(-50, 50, -50, 50, 0, 50), rev([(50, 0), (50, 22), (90, 34), (130, 60), (150, 80), (150, 74), (128, 52), (92, 26), (62, 0)], axis="z")),
              [on(q, 2480.0) for q in both_], mat="A356", mass=1.6, finish="red", **kw)
        if tc:
            s.add(f"Manual release station, {grp}", fuse(box(-65, 65, -65, 65, 0, 80), box(-45, 45, -30, 30, 80, 84)), [on(q, 2050.0) for q in tc], mat="A356", mass=1.5, finish="red", note="Lift the cover, pull the handle: carbon dioxide is released after the 30 second warning.", **kw)
            s.add(f"Manual release handle, {grp}", fuse(rod(14, 26).moved(Location((0, 10, 84))), box(-32, 32, 2, 18, 110, 120)), [on(q, 2050.0) for q in tc], mat="304L", finish="white", **kw)
            s.add(f"Release sign, {grp}", box(-110, 110, -45, 45, 0, 2), [on(q, 2190.0) for q in tc], mat="6061", finish="red", **kw)
    for d in DOORS:
        if d.e is TC:
            q = door_at(d) * Location((0, 1210, 10))
            s.add(f"Carbon dioxide warning sign, {d.name} door", box(-150, 150, -80, 80, 0, 2), q, mat="6061", finish="yellow", cover=True, explode=tuple(1.35 * v for v in OUTWARD[d.side]),
                  note="Carbon dioxide protects this room and will suffocate anyone in it. Leave at once when the alarm sounds. Lock the valve shut before going in.")


def lights(s):
    """Sealed LED lights on the wall posts."""
    body = fuse(box(-280, 280, -45, 45, 18, 78), *[box(sx * 30 - 14, sx * 30 + 14, -30, 30, 0, 18) for sx in (-1, 1)])
    lens = box(-265, 265, -36, 36, 78, 84)
    spots = [at(TC, "+Y", 3392.4, 3180.0, inside=True), at(TC, "-X", 300.0, 3374.0, inside=True)] + [at(TC, "-Y", x, 3180.0, inside=True) for x in (3178.8, 3808.6)]
    spots += [at(DC, "+Y", x, 3120.0, inside=True) for x in (-5268.95, -2010.35)] + [at(DC, "-Y", x, 3120.0, inside=True) for x in (-5562.3, -2303.7, -614.4)] + [at(DC, "+Y", -3096.5, 3260.0, inside=True)]
    s.add("LED light", body, spots, mat="A356", kind="buy", mass=4.5, note="Sealed for a space where gas may be present. The ones nearest the doors have a battery and stay on for 90 minutes after a power cut.")
    s.add("LED light lens", lens, spots, mat="GLASS", kind="buy")


def cable_tray(s):
    """Small tray along the right wall for the detector, light and engine instrument cables."""
    x0, x1, zb = 2470.0, 4570.0, 3380.0
    tray = fuse(box(x0, x1, 1636, 1736, zb, zb + 1.5), box(x0, x1, 1636, 1637.5, zb, zb + 40), box(x0, x1, 1734.5, 1736, zb, zb + 40))
    s.add("Cable tray, turbine room", tray, mat="GALV", kind="buy", note="Runs from the cable entry to the hot end. The cables themselves are not drawn.")
    shelf = yz([(1739.4, zb - 60), (1739.4, zb), (1632, zb), (1632, zb - 6)], -3, 3)
    s.add("Cable tray bracket", shelf, [Location((x, 0, 0)) for x in (3357.0, 4468.0)], mat="GALV")
    s.add("Cable tray hanger", fuse(shelf, box(-15, 15, 1736.4, 1739.4, zb - 60, 3780)), Location((2600.0, 0, 0)), mat="GALV", note="Hung from the eave beam.")


# ================================================================ gutters, landings and steps
def gutters(s):
    """A gutter along the low edge of each roof, with downpipes that empty beside the baseplate."""
    def run(nm, r, yb, sg, zt, x0, x1, n, pipes):
        zb, w, t = zt - 82, 100.0, 1.5
        q = lambda a: yb + sg * a
        sec = [(q(0), zt), (q(0), zb), (q(w), zb), (q(w), zt - 10), (q(w - t), zt - 10), (q(w - t), zb + t), (q(t), zb + t), (q(t), zt)]
        step = (x1 - x0) / n
        end = [(q(0), zb), (q(w), zb), (q(w), zt - 10), (q(0), zt)]
        for i in range(n):
            a, b = x0 + step * i, x0 + step * (i + 1)
            parts = [yz(sec, a, b)] + ([yz(end, a, a + t)] if i == 0 else []) + ([yz(end, b - t, b)] if i == n - 1 else [])
            g = cut(fuse(*parts), *[rod(76, 40).moved(Location((x, q(50), zb - 20))) for x in pipes if a < x < b])
            s.add(f"Gutter, {nm}", g, mat="GALV", cover=True, explode=(0, sg * 1300, 0))
        xs = np.linspace(x0 + 200, x1 - 200, max(3, int((x1 - x0) / 900)))
        off = r                                                             # wall skin
        br = yz([(off, zb - 50), (off, zb), (q(w), zb), (q(w), zb - 5), (off + sg * 8, zb - 40)], -2.5, 2.5)
        s.add(f"Gutter bracket, {nm}", br, [Location((float(x), 0, 0)) for x in xs if all(abs(x - p) > 60 for p in pipes)], mat="GALV", cover=True, explode=(0, sg * 1300, 0))
        yo = q(50) + sg * 190
        dp = sweep_tube([(0, q(50), zb), (0, q(50), 930.0), (0, yo, 820.0)], 80, 76, r=70)
        s.add(f"Downpipe, {nm}", dp, [Location((x, 0, 0)) for x in pipes], mat="GALV", cover=True, explode=(0, sg * 1300, 0))
        clip = fuse(tube(88, 80, 24), box(-12, 12, *sorted((-sg * 43, off - q(50))), 0, 24))
        s.add(f"Downpipe clip, {nm}", clip, [Location((x, q(50), z)) for x in pipes for z in (1300.0, 2300.0, 3150.0)], mat="GALV", cover=True, explode=(0, sg * 1300, 0))
    run("turbine room", 1850.0, 1860.0, 1, 3722.0, 2221.0, 4980.0, 1, [2275.0])
    run("driven room, exciter side", -1349.8, -1360.0, -1, 3466.0, -6650.0, -4790.0, 1, [-6480.0])
    run("driven room, gearbox side", -1349.8, -1360.0, -1, 3466.0, -3370.0, 1000.0, 1, [840.0])


Z_LAND, RISE, GOING = 820.0, 205.0, 260.0
RAIL = dict(mat="A106B", finish="yellow", spec="Steel pipe 42 x 3.2, galvanised and painted")


@memo
def rail_panel(ln, toe=True):
    """Guard rail in the local XZ plane, x from 0 to ln, z = 0 at the walking surface. Posts run down onto the frame."""
    n = max(1, math.ceil((ln - 60) / 1000))
    px = [30 + (ln - 60) * i / n for i in range(n + 1)]
    top = sweep_tube([(px[0], 0, 1000), (px[0], 0, 1100), (px[-1], 0, 1100), (px[-1], 0, 1000)], 42, 36, r=70)
    parts = [tube(42, 36, 1000 + 110).moved(Location((x, 0, -110))) for x in (px[0], px[-1])] + [tube(42, 36, 1079 + 110).moved(Location((x, 0, -110))) for x in px[1:-1]] + [top]
    mid = [bar(34, (a + 18, 0, 550), (1, 0, 0), b - a - 36) for a, b in zip(px, px[1:])]
    kick = [box(px[0], px[-1], -3, 3, 8, 108)] if toe else []
    r = fuse(*parts, *mid)
    return fuse(r, *[cut(k, *[rod(36, 400).moved(Location((x, 0, -100))) for x in px]) for k in kick]) if kick else r


def landing(s, name, spots, w, d, sy, out, post=None, legs=75.0, notch=None):
    """Landing with steps. spots: (placement, end), the placement with local x along the wall and y outward, z = 0 at grade, and the
    end the steps leave from, 0 at x = 0 or 1 at x = w. sy: where the steps sit in y. post: (x, y) of a square opening for a column.
    legs: distance of the legs from both ends, or the two x of the wall side pair and the two of the outer pair."""
    ex = dict(explode=out)
    o = [q for q, _ in spots]
    z = Z_LAND - 32
    body = (0, w, 0, d)
    fr = fuse(rring(body, grow(body, -6), z - 100, z), rring(body, grow(body, -45), z - 100, z - 92), rring(body, grow(body, -45), z - 8, z), box(6, w - 6, d / 2 - 4, d / 2 + 4, z - 92, z - 8))
    near, far = ((legs, w - legs), (legs, w - legs)) if isinstance(legs, float) else legs
    stand = [(x, 60.0, 180) for x in near] + [(x, d - 60.0, 0) for x in far]              # x, y, turn. The cap plate reaches out under the channel
    lug = [(sx * 50.0, 37.0) for sx in (-1, 1)]
    fr = holes(fr, [Location((x, y, 0), (0, 0, a)) * Location((p, q, z - 90)) for x, y, a in stand for p, q in lug], 14, depth=12)
    s.add(f"Landing frame, {name}", fr, o, mat="A36", spec="Channel 100 x 45, ASTM A36, galvanised", **ex)
    deck = grating(w, d)
    if post:
        q = (post[0] - 80, post[0] + 80, post[1] - 80, post[1] + 80)
        deck = fuse(cut(deck, box(*grow(q, 4), -40, 5)), rring(grow(q, 4), q, -32, 0))
    s.add(f"Landing grating, {name}", deck, [q * Location((0, 0, Z_LAND)) for q in o], mat="GRATING", **ex)
    leg = fuse(hss(60, 60, 4, z - 118).moved(Location((0, 0, 10))), box(-75, 75, -75, 75, 0, 10), box(-68, 68, -34, 58, z - 108, z - 100))
    leg = holes(leg, [Location((p, q, z - 100)) for p, q in lug], 14, depth=8)
    feet = [q * Location((x, y, 0), (0, 0, a)) for q in o for x, y, a in stand]
    s.add(f"Landing leg, {name}", holes(leg, [Location((a, -a, 10)) for a in (-55, 55)], 14, depth=20), feet, mat="A500C", **ex)
    bolts(s, 12, [f * Location((p, q, z - 108), (180, 0, 0)) for f in feet for p, q in lug], grip=16)
    s.std("EN-ANCHOR", "Wedge anchor M12, part above the concrete", lambda: fuse(rod(12, 32), hexagon(18, 10.8).moved(Location((0, 0, 12.5))), rod(24, 2.5).moved(Location((0, 0, 10)))), [f * Location((a, -a, 0)) for f in feet for a in (-55, 55)], mat="A2-70")
    # steps: drawn going down toward -x from the edge of the landing
    wid = sy[1] - sy[0]
    turn = [q * (Location((0, sy[0], 0)) if end == 0 else Location((w, sy[1], 0), (0, 0, 180))) for q, end in spots]
    k = RISE / GOING
    prof = [(0, Z_LAND - 4), (-40, Z_LAND - 4), (-900, Z_LAND + 30 - k * 900), (-900, 0), (-(Z_LAND - 190) / k, 0), (0, Z_LAND - 190)]
    pins = [(-GOING * i + GOING / 2 + q, Z_LAND - RISE * i - 40) for i in (1, 2, 3) for q in (-70, 70)]
    st = holes(xz(prof, 0, 8), [frame((x, 8, zz), (0, 1, 0)) for x, zz in pins], 11, depth=20)
    s.add(f"Step stringer, {name}", st, [q * a for q in turn for a in (Location(), Location((0, wid - 8, 0)))], mat="A36", spec="Plate 8 mm, ASTM A36, galvanised", **ex)
    tr = fuse(grating(250.0, wid - 16.0).moved(Location((-250, 8, 0))), box(-250, 0, 8, 12, -65, -32), box(-250, 0, wid - 12, wid - 8, -65, -32))
    s.add(f"Step tread, {name}", cut(tr, *[bar(11, (-125 + q, -5, -40), (0, 1, 0), wid + 20) for q in (-70, 70)]), [q * Location((-GOING * (i - 1) - 5, 0, Z_LAND - RISE * i)) for q in turn for i in (1, 2, 3)], mat="GRATING", **ex)
    seat = [frame((x, 0, zz), (0, -1, 0)) for x, zz in pins] + [frame((x, wid, zz), (0, 1, 0)) for x, zz in pins]
    bolts(s, 10, [q * a for q in turn for a in seat], grip=12)
    # guard rails stand against the outside of the frame: far side, front, and the piece beside the steps
    rail = lambda x: Location((x, 30, Z_LAND), (0, 0, 90))
    side = rail_panel(d - 60)
    if notch:                                                  # gap in the toe board for a beam that crosses it
        side = cut(side, box(notch[0] - 30, notch[1] - 30, -60, 60, -5, 118))
    s.add(f"Guard rail, side, {name}", side, [q * rail(w + 21 if end == 0 else -21.0) for q, end in spots], **RAIL, **ex)
    s.add(f"Guard rail, front, {name}", rail_panel(w - 140), [q * Location((70, d + 21, Z_LAND)) for q in o], **RAIL, **ex)
    if sy[0] > 300:
        s.add(f"Guard rail, short, {name}", rail_panel(sy[0] - 80), [q * rail(-21.0 if end == 0 else w + 21) for q, end in spots], **RAIL, **ex)
    hx = (-60.0, -760.0)
    tp = sweep_tube([(20, 0, Z_LAND + 900 + k * 20), (-860, 0, Z_LAND + 900 - k * 860)], 42, 36)
    md = sweep_tube([(20, 0, Z_LAND + 450 + k * 20), (-860, 0, Z_LAND + 450 - k * 860)], 34, 28)
    pr = fuse(tp, md, *[tube(42, 36, 1010).moved(Location((x, 0, Z_LAND - k * abs(x) - 120))) for x in hx])
    s.add(f"Step hand rail, {name}", pr, [q * Location((0, y, 0)) for q in turn for y in (-21.0, wid + 21.0)], **RAIL, **ex)


def access(s):
    """Landings with steps at every door. Doors open outward over the landing, so each landing reaches well past the door swing."""
    ax = lambda p, x: Location(Plane(origin=p, x_dir=x, z_dir=(0, 0, 1)))
    wide = 960.0
    std = lambda bay, shift=0.0: ax((sum(bay) / 2 - wide / 2 + shift, 2062.0, 0), (1, 0, 0))
    out = (0, 2600, 0)
    # the coupling side landing sits 35 mm to the right, between a cable tray post and the oil cooler pipes
    landing(s, "right doors", [(std(TB_R[1]), 0), (std(DB_R[1]), 0), (std(DB_R[5], 35.0), 1)], wide, 1590.0, (900.0, 1580.0), out, legs=150.0)
    # the end landing is built round a cable tray post that stands at X -7570, Y -400
    y0 = DB_E[0][0]
    landing(s, "end door", [(ax((-6662.0, y0, 0), (0, 1, 0)), 1)], 1150.0, 1040.0, (100.0, 950.0), (-2600, 0, 0), post=(-400.0 - y0, -6662.0 + 7570.0))
    # the legs of the left landing stand between the drain flange of the baseplate and the pipe supports of the fuel and oil modules
    landing(s, "left door", [(ax((TB_L[0][1], -1362.0, 0), (-1, 0, 0)), 1)], TB_L[0][1] - TB_L[0][0], 1100.0, (240.0, 1090.0), (0, -2600, 0), legs=((165.0, 726.0), (165.0, 631.0)), notch=(98.0, 208.0))
    s.add("Door step over the baseplate edge", grating(960.0, 196.0), Location((sum(TB_R[1]) / 2 - 480, 1862.0, Z_LAND)), mat="GRATING", explode=out)
    s.add("Door step bearer", box(0, 8, 0, 196, 0, 38), [Location((sum(TB_R[1]) / 2 - 480 + x, 1862.0, 750.0)) for x in (20.0, 476.0, 932.0)], mat="A36", explode=out)


# ================================================================ engineering checks
G9, SIGMA, R_AIR, CP = 9.81, 5.67e-8, 287.05, 1007.0
BANDS = (63, 125, 250, 500, 1000, 2000, 4000, 8000)
A_WT = (-26.2, -16.1, -8.6, -3.2, 0.0, 1.2, 1.0, -1.1)
V_FAN = 6.0                                   # extract flow at the fan, m3/s
FUEL_BAR = 45.0                               # gas supply pressure, bar gauge
CO2_KG = (90.0, 90.0)                         # cylinders on the main and extended lines, 2 x 45 kg each (parts/modules.py)
dba = lambda lp: 10 * math.log10(sum(10 ** ((a + b) / 10) for a, b in zip(lp, A_WT)))
dsum = lambda *v: 10 * math.log10(sum(10 ** (q / 10) for q in v))


def heat_load(pt, t_air):
    """Heat given off by the bare engine casing, W: radiation plus natural convection, summed over slices of the casing.
    pt: a rating point of basis.json; t_air: room air, K. Casing metal is taken at the gas temperature inside it."""
    tk = pt["t"]
    t45 = 0.5 * (tk["3"] + tk["5"])                                     # turbine case, cooled by compressor air: between T3 and T5
    parts = [("low pressure compressor", 0, 560, 500, 520, tk["2"], tk["25"], 0.35), ("front frame", 560, 895, 560, 560, tk["25"], tk["25"], 0.35),
             ("high pressure compressor", 895, 1400, 400, 372, tk["25"], tk["3"], 0.6), ("combustor", 1400, 1790, 415, 415, tk["3"], tk["3"], 0.7),
             ("turbines", 1790, 2185, 500, 630, t45, t45, 0.7), ("rear frame", 2185, 2396, 640, 640, tk["5"], tk["5"], 0.7)]
    out = {}
    for nm, x0, x1, r0, r1, a, b, eps in parts:
        q, n = 0.0, 40
        for i in range(n):
            f = (i + 0.5) / n
            r, ts = (r0 + (r1 - r0) * f) / 1000, a + (b - a) * f
            area = 2 * math.pi * r * (x1 - x0) / 1000 / n
            dt = max(ts - t_air, 0.0)
            q += area * (eps * SIGMA * (ts**4 - (t_air + 10) ** 4) + 1.31 * dt ** (4 / 3)) if ts > t_air + 10 else 0.0
        out[nm] = q
    return out


def ventilation(q, t_amb, v_fan=V_FAN):
    """Extract temperature for a heat load q (W) with the fan moving a fixed volume. Returns (leaving temperature K, mass flow)."""
    t = t_amb + 20.0
    for _ in range(40):
        m = v_fan * 101325 / (R_AIR * t)
        t = t_amb + q / (m * CP)
    return t, m


def gas_leak(area_mm2, p_bar=FUEL_BAR, t=288.0, cd=0.75, z=0.9):
    """Methane from a sharp hole at sonic speed (IEC 60079-10-1, B.4) and the length of its jet down to half the lower flammable
    limit (free jet from an expanded source). Returns kg/s, m3/s at 20 C, reach in m, volume of the cloud above half the limit in m3."""
    g, M, R = 1.31, 0.01604, 8.314
    p = (p_bar + 1.013) * 1e5
    w = cd * area_mm2 * 1e-6 * p * math.sqrt(g * M / (z * R * t)) * (2 / (g + 1)) ** ((g + 1) / (2 * (g - 1)))
    tn = t * 2 / (g + 1)
    rho, u = 101325 * M / (R * tn), math.sqrt(g * R * tn / M)
    d = math.sqrt(4 * w / (math.pi * rho * u))
    x50 = 4.9 * d * math.sqrt(28.97 / 16.04) / (0.5 * LFL)
    return w, w / 0.667, x50, math.pi * 0.127**2 * x50**3 / 9


LFL = 0.044                                   # methane in air, volume fraction, IEC 60079-20-1


def tube_sec(a, b, t):
    """Area, second moment and section modulus of a hollow section bent over its depth b. mm."""
    i = (a * b**3 - (a - 2 * t) * (b - 2 * t) ** 3) / 12
    return a * b - (a - 2 * t) * (b - 2 * t), i, 2 * i / b


def flange_bending(p, a, b, tw, tf):
    """Local stress under a trolley wheel p (N) standing a mm in from the flange edge: CMAA 74, parallel flanges. MPa, along and across."""
    lam = 2 * a / (b - tw)
    cx = (-2.110 + 1.977 * lam + 0.0076 * math.exp(6.53 * lam), 10.108 - 7.408 * lam - 10.108 * math.exp(-1.364 * lam))
    cz = (0.050 - 0.580 * lam + 0.148 * math.exp(3.015 * lam), 2.230 - 1.490 * lam + 1.390 * math.exp(-18.33 * lam))
    return [(c1 * p / tf**2, c2 * p / tf**2) for c1, c2 in zip(cz, cx)]


def sheet_tl(t_mm):
    """Sound loss of a steel sheet, field incidence mass law, less 8 dB in the band of its coincidence dip. The mineral wool is
    credited with 5 dB from 500 Hz up; tests on such panels show more."""
    fc = 343.0**2 / (1.8 * 5200 * t_mm / 1000)
    return [20 * math.log10(7.85 * t_mm * f) - 47.3 - (8 if f / 1.42 < fc < f * 1.42 else 0) + (5 if f >= 500 else 0) for f in BANDS]


def baffle_loss(gap, length, sides=2):
    """Lined duct, Piening: 1.5 a P/S L, rolled off above the frequency where sound beams straight through."""
    a = (0.08, 0.22, 0.55, 0.85, 0.95, 0.90, 0.85, 0.80)
    return [min(1.5 * k * sides / gap * length * min(1.0, (343 / gap / f)), 40.0) for k, f in zip(a, BANDS)]


REAR_FACE = TC.xi1 - TC.g - 3.5               # room side of the panels in the rear wall


def engine_exit(columns, side=-1, cg=3850.0, forward=0.0):
    """Widest gap that can be kept all the way while the engine, hung on one hook, is moved out sideways and turned. Plan view."""
    ol = [(2290, 165), (2442, 165), (2442, 524), (2540, 524), (2560, 540), (3010, 540), (3010, 600), (3345, 600), (3345, 430), (3850, 430), (3850, 460), (4240, 460), (4280, 520), (4635, 655), (4846, 665)]
    pts = np.array([(x, r) for x, r in ol] + [(x, -r) for x, r in ol[::-1]], float) - [cg, 0]
    E = np.vstack([a + (b - a) * np.linspace(0, 1, 24, endpoint=False)[:, None] for a, b in zip(pts, np.roll(pts, -1, 0))])
    yo, yi = (TC.y0, TC.yi0) if side < 0 else (TC.yi1, TC.y1)
    rect = [(2100, 2180, -1250, -790), (2100, 2180, 790, 1250), BACK, (REAR_FACE, 5000, TC.yi0 + 50.8, 1850), (TC.xi1, 4980, yo, yi)] + [(x - 127, x + 127, y - 127, y + 127) for x, y in columns if y * side > 0]
    R_ = np.array(rect, float)
    ys, th = np.arange(0, 3001, 50.0), np.arange(-95, 95.1, 5.0)
    C = np.zeros((len(ys), len(th)))
    for j, a in enumerate(np.radians(th)):
        q = E @ np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
        for i, y in enumerate(ys):
            w = q + [cg - forward, side * y]
            dx = np.maximum(np.maximum(R_[:, 0] - w[:, None, 0], w[:, None, 0] - R_[:, 1]), 0)
            dy = np.maximum(np.maximum(R_[:, 2] - w[:, None, 1], w[:, None, 1] - R_[:, 3]), 0)
            C[i, j] = np.hypot(dx, dy).min()
    best = np.full_like(C, -1.0)
    best[0, len(th) // 2] = 1e9                                         # leaving the mounts: the installed gap at the rear flange does not count
    for _ in range(4 * len(ys)):
        n = best.copy()
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1)):
            sh = np.full_like(best, -1.0)
            sh[max(di, 0):len(ys) + min(di, 0), max(dj, 0):len(th) + min(dj, 0)] = best[max(-di, 0):len(ys) + min(-di, 0), max(-dj, 0):len(th) + min(-dj, 0)]
            n = np.maximum(n, np.minimum(sh, C))
        if np.allclose(n, best):
            break
        best = n
    return float(best[-1].max())


def plume_warming(u, x, ve, dt, drop=0.0):
    """Air warming at a hood x metres downwind of the hot air stack in a wind u, K. ASHRAE Applications, building air intake and exhaust
    design: jet rise, less the downwash behind the stack, and a Gaussian spread. Intakes on a wall below the roof see half the roof value."""
    de, h, b, ln, z0 = NOZ / 1000 * 1.128, 7.35, 5.4, 5.2, 0.3
    bj = 1 / 3 + u / ve
    rise = min((3 * ve**2 * de**2 * x / (4 * bj**2 * u**2)) ** (1 / 3), 0.9 * math.sqrt(ve**2 * de**2 / 4 * math.log(h / z0) / 0.4) / (bj * u))
    sink = de * (3 - ve / u) if ve / u < 3 else 0.0
    zeta = max((drop or STACK_Z / 1000 - 7.351) + rise - sink, 0.0)
    ix = (0.24 + 0.096 * math.log10(z0) + 0.016 * math.log10(z0) ** 2) * math.log(30 / z0) / math.log(h / z0)
    sy, sz = math.hypot(0.75 * ix * x, 0.35 * de), math.hypot(0.5 * ix * x, 0.35 * de)
    return dt / max(2 * 4 * u * sy * sz / (ve * de**2) * math.exp(zeta**2 / (2 * sz**2)), 1.0)


def checks(s):
    c = Checks("enclosure")
    pts = BASIS["points"]
    mass = lambda *names: sum(i.mass * len(i.mats) for i in s.items.values() if any(k in i.name for k in names))
    # ---------------------------------------------------------------- heat and air, turbine room
    amb = 313.15
    hl = heat_load(pts["hot"], amb + 18)
    skin = sum(hl.values())
    leak = 0.001 * pts["hot"]["w2"] * 1080 * (pts["hot"]["t"]["3"] - amb)
    q = 1.10 * skin + leak + 3000.0
    q_design = 1.25 * q
    t_out, m = ventilation(q_design, amb)
    t_exp, _ = ventilation(q, amb)
    room = (TC.xi1 - 2180) * (TC.y1 - TC.y0 - 182) * (TR.zb - 750) * 1e-9
    net = room - 1.9
    print(f"  turbine room: casing {skin/1000:.0f} kW, expected {q/1000:.0f} kW, design {q_design/1000:.0f} kW, air {m:.2f} kg/s, {t_exp-273.15:.0f} C expected, {t_out-273.15:.0f} C design, room {room:.1f} m3")
    c.add("Turbine room air leaving at 40 C outside", t_out - 273.15, 65.0, "C", basis=f"Casing heat {skin/1000:.0f} kW by radiation and convection, +10 % for pipes, 0.1 % hot air leakage, 3 kW oil lines, then 25 % margin = {q_design/1000:.0f} kW into {m:.1f} kg/s", source="assumed")
    c.add("Turbine room air changes per hour", V_FAN * 3600 / net, 90.0, "1/h", "min", f"{V_FAN:g} m3/s through {net:.0f} m3 of free space; 90 is common practice for gas turbine rooms")
    # pressures along the air path at 40 C
    ri, ro = 101325 / (R_AIR * amb), 101325 / (R_AIR * t_out)
    vi = m / ri
    vp = lambda v, r: 0.5 * r * v * v
    x0, x1, y0, y1 = [v / 1000 for v in T_IN]
    under = (x0 - 2.489) * 3.49 + 2 * (x1 - x0) * 0.297
    over = 0.31 * ((y1 - y0) + 2 * (x1 - x0))
    face = 8 * 0.592 * 0.918
    filt = lambda clean: (50.0 * (vi / face / 2.5) ** 1.4) if clean else 50.0
    gaps = (x1 - x0) * ((y1 - y0) - 0.1 * N_BAFFLE)
    steps = [1.5 * vp(vi / under, ri), 1.0 * vp(vi / over, ri), 1.0 * vp(vi / gaps, ri), 0.5 * vp(vi / ((x1 - x0) * (y1 - y0) * 0.93), ri), 1.2 * vp(vi / (0.77 * (y1 - y0) * 0.9), ri)]
    clean, dirty = sum(steps) + filt(True), sum(steps) + filt(False)
    print(f"  intake: under lid {vi/under:.1f} m/s, filter face {vi/face:.2f} m/s, between baffles {vi/gaps:.1f} m/s, loss {clean:.0f} Pa clean, {dirty:.0f} Pa at filter change")
    c.add("Turbine room suction with clean filters", clean, 20.0, "Pa", "min", "Sum of intake losses at the design flow. The room stays below outside pressure, so gas cannot leak out through gaps")
    w_, hgt, d_ = 0.90, 2.02, 0.07
    force = lambda dp, fc=30.0: fc + w_ * (w_ * hgt) * dp / (2 * (w_ - d_))
    c.add("Force to open a turbine room door, filters due for change", force(dirty), 133.0, "N", basis=f"NFPA 101 limit 133 N to set the door moving: {dirty:.0f} Pa on a 0.90 x 2.02 m leaf plus 30 N closer")
    v1, r_ = V_FAN / (math.pi / 4 * 0.806**2), ro
    fan_path = [1.5 * vp(V_FAN / 0.61, r_), 0.5 * vp(V_FAN / 0.608, r_), 1.0 * vp(v1, r_), 0.7 * vp(v1, r_), 0.35 * vp(v1, r_), 1.15 * vp(v1, r_)]
    total = dirty + sum(fan_path)
    kw = V_FAN * total / 0.62 / 1000
    print(f"  extract fan: {total:.0f} Pa total, {kw:.2f} kW at the shaft, tip speed {math.pi*0.8*1750/60:.0f} m/s")
    c.add("Extract fan motor power", 1.15 * kw, FAN_KW, "kW", basis=f"{V_FAN:g} m3/s against {total:.0f} Pa total, 62 % fan efficiency, 15 % margin. Either fan carries the full flow")
    # ---------------------------------------------------------------- gas
    w1, vol1, x1_, cl1 = gas_leak(0.25)
    w2, vol2, x2_, cl2 = gas_leak(2.5)
    c.add("Gas cloud from a flange leak, share of room volume", cl1 / net * 100, 0.1, "%", basis=f"0.25 mm2 hole, the largest IEC 60079-10-1 gives for a spiral wound gasket that has started to erode, {FUEL_BAR:g} bar: {w1*1000:.1f} g/s, jet {x1_:.2f} m long to half the lower limit. ISO 21789 / HSE PM84 limit 0.1 %")
    c.add("Mean gas in the extract air, leak ten times larger", vol2 / V_FAN / LFL * 100, 10.0, "% of LFL", basis=f"2.5 mm2 hole: {w2*1000:.0f} g/s mixed into {V_FAN:g} m3/s. Lower flammable limit 4.4 % by volume")
    lim = 0.25
    while gas_leak(lim)[3] < 0.001 * net:
        lim += 0.01
    seen = gas_leak(lim)[1] / V_FAN / LFL * 100
    c.add("Gas alarm level in the extract air", 3.0, seen, "% of LFL", basis=f"A {lim:.2f} mm2 leak just reaches the 0.1 % cloud limit and shows {seen:.1f} % at the detectors, so the alarm is set below that; trip at 8 %")
    sector = math.pi * 168.3 / 8 * 0.5
    c.note(f"If a whole piece of gasket between two bolts of the 3 inch fuel flange blew out ({sector:.0f} mm2) the extract air would reach {gas_leak(sector)[1]/V_FAN/LFL*100:.0f} % of the lower flammable limit. Dilution alone cannot cover that: the three extract detectors must trip the engine and shut the fuel valves within about a second.")
    # ---------------------------------------------------------------- carbon dioxide
    need = 1.60 * room
    a_leak, rho_c = 0.045, 1.84                                        # total gap area, the same as in parts/modules.py
    def loss_rate(conc, h=3.0):
        mix = conc * rho_c + (1 - conc) * 1.20
        return 60 * conc * rho_c * a_leak / 2 * math.sqrt(2 * G9 * (mix - 1.20) * h / mix)          # half the gaps let gas out, half let air in
    c.add("Carbon dioxide, main discharge", CO2_KG[0], need + loss_rate(0.5), "kg", "min", f"NFPA 12 total flooding for a deep-seated fire: 50 %, 1.60 kg/m3 x {room:.1f} m3, plus one minute of leakage. Two 45 kg cylinders")
    got = 1 - math.exp(-(CO2_KG[0] - loss_rate(0.5)) * 0.56 / room)
    c.add("Carbon dioxide, extended discharge over 20 minutes", CO2_KG[1], 20 * loss_rate(0.37), "kg", "min", f"Holds 37 %, the NFPA 12 design value for natural gas, against {loss_rate(0.37):.1f} kg/min lost through 0.045 m2 of gaps, half of them letting gas out and half letting air in", "assumed")
    c.add("Pressure in the room while carbon dioxide is released", (239 * CO2_KG[0] / (a_leak * 1e6)) ** 2, 1.85, "kPa", basis="NFPA 12 venting formula, 90 kg in one minute through the leakage area; limit is the wind suction the panels are checked for")
    # ---------------------------------------------------------------- noise
    casing = (104, 106, 106, 107, 109, 112, 114, 111)                   # sound power of casing and pipes, dB per octave: assumed
    absorb = (0.12, 0.35, 0.80, 0.95, 0.95, 0.90, 0.85, 0.75)
    s_line = 2 * (2.7 + 3.0) * 3.0 + 2.7 * 3.0
    inside = [lw + 10 * math.log10(4 / (a * s_line)) for lw, a in zip(casing, absorb)]
    tl, tl_d = sheet_tl(TC.s), sheet_tl(2.0)
    gap_ = 3e-4                                                         # share of the wall that is open gaps round panels and doors
    comp = [-10 * math.log10(0.88 * 10 ** (-a / 10) + 0.12 * 10 ** (-b / 10) + gap_) for a, b in zip(tl, tl_d)]
    wall_ = dba([a - b - 6 for a, b in zip(inside, comp)])
    p_fan = 67 + 10 * math.log10(FAN_KW) + 10 * math.log10(total)
    lw_fan = [p_fan + k for k in (-7, -9, -7, -7, -8, -11, -16, -18)]
    lined = [min(1.5 * a * 7.33 * 0.396, 5.0) for a in absorb]
    out_ = [dsum(f, a - 6 + 10 * math.log10(0.608) - 4) - l_ for f, a, l_ in zip(lw_fan, inside, lined)]
    turn = (2, 3, 4, 6, 8, 10, 12, 14)                                  # listening from below, 90 degrees off the outlet axis
    fan_ = dba([a - 10 * math.log10(2 * math.pi * 3.5**2) - k for a, k in zip(out_, turn)])
    il = baffle_loss(0.141, 0.515)
    int_ = dba([a - 6 + 10 * math.log10(2.68) - b - 4 - 10 * math.log10(2 * math.pi * 4.0**2) - 3 for a, b in zip(inside, il)])
    tot_t = dsum(wall_, fan_, int_)
    c.add("Noise 1 m from the turbine room", tot_t, 85.0, "dB(A)", basis=f"Inside {dba(inside):.0f} dB(A) from an assumed casing sound power of {dba(casing):.0f} dB(A). Outside: walls {wall_:.0f}, fan outlet {fan_:.0f}, air intake {int_:.0f}", source="assumed")
    c.add("Turbine room wall, sound loss at 500 Hz", tl[3], 35.0, "dB", "min", f"Mass law for the {TC.s:g} mm sheet plus 5 dB for the wool. By octave 63 Hz to 8 kHz: " + ", ".join(f"{v:.0f}" for v in tl))
    q_in = 1.01 * (BASIS["generator"]["vent_m3s"] + 1.0)                  # generator, gearbox end fan, 1 % through gaps
    q_1 = q_in / 3
    a_f = math.pi * ((BOOST_ID / 2000) ** 2 - (BOOST_HUB / 1000) ** 2)
    own = lambda q: (1.2 + 0.15 + 0.1) * vp(q / a_f, 1.105)               # outlet against the generator top, shutter, inlet
    rise = [v + 30.0 + own(q_1) for v in CLEAN_ROOM]
    kw_f = [q_1 * v / 0.68 / 1000 for v in rise]
    lw_b = 67 + 10 * math.log10(kw_f[1]) + 10 * math.log10(rise[1]) + 10 * math.log10(3)
    gear = [dsum(a, lw_b + k) for a, k in zip((98, 100, 102, 104, 106, 105, 100, 94), (-7, -9, -7, -7, -8, -11, -16, -18))]      # gearbox, couplings and generator, assumed, plus booster fans
    s_d = 2 * (7.5 + 3.3) * 2.7 + 7.5 * 3.3
    in_d = [lw + 10 * math.log10(4 / (0.8 * a * s_d)) for lw, a in zip(gear, absorb)]
    wall_d = dba([a - (-10 * math.log10(10 ** (-b / 10) + gap_)) - 6 for a, b in zip(in_d, tl_d)])
    src = (96, 98, 97, 95, 93, 90, 85, 80)                              # sound power of the generator cooling air, assumed
    il = [min(1.5 * k * 3.7 * 8.0 * min(1.0, 343 / 1.15 / f), 25.0) + 2 * e for k, f, e in zip(absorb, BANDS, (0, 1, 4, 7, 7, 7, 7, 7))]       # 8 m of lined duct and two lined bends with vanes
    top_ = dba([a - b - 10 * math.log10(2 * math.pi * 8.3**2) - k for a, b, k in zip(src, il, turn)])
    shell_ = dba([a - b + 10 * math.log10(19 / 1.22) - 10 * math.log10(2 * math.pi * 1.6**2) for a, b in zip(src, sheet_tl(2.5))])
    hot_ = dsum(top_, shell_)
    c.add("Noise 1 m from the driven room", dsum(wall_d, hot_), 85.0, "dB(A)", basis=f"Inside {dba(in_d):.0f} dB(A). Outside, standing under the hot air duct: walls {wall_d:.0f}, through the duct sheet {shell_:.0f}, stack mouth 8.3 m above the ear {top_:.0f}", source="assumed")
    # ---------------------------------------------------------------- generator air, driven room
    gen = BASIS["generator"]
    mg = gen["vent_m3s"] * 1.10
    t_hot = amb + 3 + (gen["loss_total"] - gen["loss"]["bearings"]) * 1000 / (mg * CP)
    rh = 101325 / (R_AIR * t_hot)
    vg = mg / rh
    va = [vg / a for a in (1.5, 1.628 * 0.743, 1.163 * 1.02, 1.2 * 1.02, 1.2 * 1.2, (NOZ / 1000) ** 2)]        # generator flange, box, first bend, duct, stack, nozzle
    P_ = [vp(v, rh) for v in va]
    dp = 0.5 * P_[0] + 0.2 * P_[1] + 0.33 * P_[2] + 0.33 * P_[3] + 0.04 * (2.3 / 1.1 * P_[3] + 5.8 / 1.2 * P_[4]) + (0.05 + 1.0 + 0.15) * P_[5]
    print(f"  generator air: {mg:.1f} kg/s, leaves at {t_hot-273.15:.0f} C, {vg:.1f} m3/s; box {va[1]:.1f}, duct {va[3]:.1f}, stack {va[4]:.1f}, nozzle {va[5]:.1f} m/s, loss {dp:.0f} Pa")
    c.add("Pressure loss of the generator hot air outlet", dp, 250.0, "Pa", basis=f"{vg:.1f} m3/s at {t_hot-273.15:.0f} C through box, three vaned bends (factor 0.5, 0.33, 0.33), lined duct and stack, leaving at {va[5]:.0f} m/s. 250 Pa is the usual allowance for ducts on the generator's own fans", source="assumed")
    near = [plume_warming(10.0, x, va[5], t_hot - amb) for x in (1.8, 3.0, 4.2, 5.4)]
    c.add("Warming of the intake air by the generator plume, 10 m/s wind", sum(near) / 8, 0.5, "K", basis=f"Wind from the stack along the filter house, the worst direction. ASHRAE jet rise, stack downwash and spread; stack top 2.65 m above the roof. Nearest hood {near[0]:.1f} K; the left hoods draw half the air", source="assumed")
    turb = plume_warming(10.0, 3.6, va[5], t_hot - amb, 10.0 - 5.6)
    c.add("Warming at the turbine room air intake, 10 m/s wind", turb, 0.5, "K", basis="Same method, wind toward the stack side of the turbine room; the intake lid is 4.4 m below the stack top", source="assumed")
    # ---------------------------------------------------------------- driven room pressure
    print(f"  booster fans: {q_1:.2f} m3/s each, rise {rise[0]:.0f} to {rise[1]:.0f} Pa, {kw_f[0]:.1f} to {kw_f[1]:.1f} kW each")
    c.add("Booster fan motor power, each of three", 1.15 * kw_f[1], BOOST_KW, "kW", basis=f"{q_in:.1f} m3/s shared by three fans against {rise[1]:.0f} Pa: {CLEAN_ROOM[1]:.0f} Pa of filter house suction at the filter change alarm, 30 Pa in the room, the rest their own losses; 68 % efficiency, 15 % margin")
    c.add("Driven room pressure, lowest", 30.0 - 15.0, 10.0, "Pa", "min", "Fan speed follows the room pressure, set at 30 Pa with a control band of 15 Pa, from clean filters to the change alarm. Above zero, so no gas is drawn in", "assumed")
    c.add("Driven room pressure, highest", 30.0 + 15.0, 50.0, "Pa", basis="Same control band", source="assumed")
    c.add("Force on a driven room door at 50 Pa", w_ * (w_ * hgt) * 50 / (2 * (w_ - d_)) + 30.0, 133.0, "N", basis="NFPA 101 limit. Room pressure pushes the door open; counted here together with the 30 N closer, whichever way the door is moved")
    def one_out(suction):
        """Room pressure with two fans at full motor power."""
        lo, hi = -900.0, 400.0
        for _ in range(50):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if q_in / 2 * (suction + mid + own(q_in / 2)) / 0.68 / 1000 < BOOST_KW else (lo, mid)
        return lo
    from . import generator as gen_part
    from ._gen_checks import flow_network
    outside = dp - 1.4 * vp(va[0], rh)                                  # what the outlet costs beyond the 1.4 speed heads in the generator's own calculation
    gflow = lambda room_: flow_network(gen_part, gen["vent_m3s"] * math.sqrt(60.0 / max(outside - room_, 1.0)))["total"]
    p1 = [min(one_out(v), 30.0) for v in CLEAN_ROOM]
    c.add("Generator cooling air flow, room at 15 Pa", gflow(15.0), gen["vent_m3s"], "m3/s", "min", f"The generator's own fan calculation with {outside:.0f} Pa for the hot air outlet and the room pressure in place of its 60 Pa allowance")
    c.add("Generator cooling air flow with one booster fan stopped", gflow(p1[1]), 0.97 * gen["vent_m3s"], "m3/s", "min", f"Two fans at full power, filters due for change: room at {p1[1]:.0f} Pa. The generator may lose 3 % of its air, about 1 K, and keeps running")
    c.note(f"With one booster fan stopped the room falls to {p1[0]:.0f} Pa with clean filters and {p1[1]:.0f} Pa with filters due for change. A door then needs {force(max(-p1[0], 0)):.0f} to {force(max(-p1[1], 0)):.0f} N to open against the 133 N limit, so the alarm must bring someone to change the fan or the filters.")
    c.add("Hot air expansion joint, sideways movement", 11.0, 13.0 * JOINT_FREE / 150.0, "mm", basis=f"11 mm at the duct in a 50 m/s gust, from the support steel calculation; published rating of layered fabric joints, 13 mm for 150 mm of free belt, here {JOINT_FREE:.0f} mm")
    q_gb = 10e3
    c.add("Temperature rise of the air drawn past the gearbox", q_gb / (1.0 * 1.10 * CP), 15.0, "K", basis="Gearbox casing 12 m2 at 70 C, couplings and generator end: about 10 kW into 1 m3/s", source="assumed")
    # ---------------------------------------------------------------- wind, snow, frame
    qz = 0.613 * 0.85 * 0.9 * 50.0**2 / 1000                             # kPa, 50 m/s gust, exposure C, below 4.6 m, as in calc/steelwork.py
    pw, pr = qz * (1.4 + 0.18), 2.4
    sheet = lambda t, b, p: p / 1000 * b * b / (2 * t * t)
    bt, bd = (TC.ze - TC.zr) / 5, (DC.ze - DC.zr) / 5
    c.add("Turbine room outer sheet, wind suction at a corner", sheet(TC.s, bt, pw), 0.66 * 230, "MPa", basis=f"{pw:.2f} kPa (ASCE 7: 50 m/s, exposure C, pressure coefficient -1.4 and -0.18); 3 mm sheet over {bt:.0f} mm between stiffeners")
    c.add("Driven room outer sheet, wind suction at a corner", sheet(DC.s, bd, pw), 0.66 * 230, "MPa", basis=f"{pw:.2f} kPa on a 2 mm sheet over {bd:.0f} mm")
    for nm, e, tr, h in (("Turbine room", TC, A + TC.H, TC.ze - TC.zr), ("Driven room", DC, (DB_R[3][1] - DB_R[3][0] + A) / 2 + DC.H, DC.ze - DC.zr)):
        _, i_, z_ = tube_sec(e.H, e.H, e.t)
        w = pw * tr / 1000                                               # N/mm
        c.add(f"{nm} wall post, wind", w * h * h / 8 / z_, 0.6 * 345, "MPa", basis=f"HSS {e.H:.0f} square, {h:.0f} mm high, carrying {tr:.0f} mm of wall at {pw:.2f} kPa")
        c.add(f"{nm} wall post, deflection", 5 * w * h**4 / (384 * 2e5 * i_), h / 240, "mm", basis="Simply supported, limit height / 240")
    tower = mass("ntake") + mass("Air guide", "Guide vane")
    fans = mass("xtract", "Fan ", "Backdraft", "Suction box")
    span = TC.yi1 - TC.yi0
    _, i_, z_ = tube_sec(TC.H, TC.H, TC.t)
    w = (pr + 0.6) * 1.1116 + (tower / 2 + fans * 0.6) * G9 / span
    c.add("Turbine room roof beam", w * span**2 / 8 / z_, 0.6 * 345, "MPa", basis=f"2.4 kPa for snow or people, 0.6 kPa roof weight, air intake {tower:.0f} kg and fans {fans:.0f} kg; span {span:.0f} mm")
    c.add("Turbine room roof beam, deflection", 5 * w * span**4 / (384 * 2e5 * i_), span / 180, "mm", basis="Limit span / 180")
    _, i_, z_ = tube_sec(DC.eave[0], DC.eave[1], DC.t)
    span = DC.yi1 - DC.yi0
    w = (pr + 0.5) * 1.35
    c.add("Driven room roof beam", w * span**2 / 8 / z_, 0.6 * 345, "MPa", basis=f"2.4 kPa for snow or people, 0.5 kPa roof weight, 1350 mm apart, span {span:.0f} mm")
    c.add("Driven room roof beam, deflection", 5 * w * span**4 / (384 * 2e5 * i_), span / 180, "mm", basis="Limit span / 180")
    # ---------------------------------------------------------------- hoist
    d, b, tf, tw, _ = WSHAPE["W8x48"]
    i_ = (b * d**3 - (b - tw) * (d - 2 * tf) ** 3) / 12
    span = TC.yi1 - TC.yi0 - 240
    gear_ = mass("oist trolley", "Hoist load", "Chain hoist")
    p_ = (5000 + gear_) * G9 * 1.25
    self_ = mass("Hoist beam W8") / (TC.yi1 - TC.yi0) * G9 * 1.0
    main = (p_ * span / 4 + self_ * span**2 / 8) / (2 * i_ / d)
    c.add("Hoist beam bending at 5 t", main, 0.6 * 345, "MPa", basis=f"{gear_:.0f} kg of hoist added, 25 % impact, span {span:.0f} mm, load in the middle")
    c.add("Hoist beam deflection at 5 t", (5000 + gear_) * G9 * span**3 / (48 * 2e5 * i_), span / 600, "mm", basis="Without impact, limit span / 600")
    loc_ = flange_bending(p_ / 4, 22.0, b, tw, tf)
    vm = max(math.sqrt((main + abs(z)) ** 2 + x**2 + abs(main + abs(z)) * abs(x)) if z * x < 0 else math.sqrt((main + abs(z)) ** 2 + x**2 - (main + abs(z)) * abs(x)) for z, x in loc_)
    c.add("Hoist beam flange under the trolley wheels", vm, 0.75 * 345, "MPa", basis="CMAA 74 local flange bending combined with the beam stress, four wheels")
    a_, l_ = RUN_X - (TC.x0 + 50.8), TC.x1 - TC.x0 - 101.6
    _, ie, ze = tube_sec(*TC.eave[:2], TC.eave[2])
    roof = (pr + 0.6) * 1.5                                               # N/mm along the eave
    arm_ = TC.eave[0] / 2 + 135.0                                         # bracket bolts to the middle of the eave beam
    twist = p_ * arm_ * a_ / l_ / (2 * (TC.eave[0] - TC.eave[2]) * (TC.eave[1] - TC.eave[2]) * TC.eave[2])
    sig = (p_ * a_ * (l_ - a_) / l_ + 0.5 * roof * l_**2 / 8) / ze
    c.add("Left eave beam with the wall open and 5 t at that end", math.sqrt(sig**2 + 3 * twist**2), 0.6 * 345, "MPa", basis=f"HSS 203 x 102 x 9.5 spanning {l_:.0f} mm between corner posts, hoist beam {a_:.0f} mm from the front, half the roof load; bending {sig:.0f} MPa with {twist:.0f} MPa of twist from the {arm_:.0f} mm bracket offset")
    root = p_ * 135.0 / (2 * 12 * 190.0**2 / 6 + 240 * 20 * 85.0)
    c.add("Hoist beam bracket at its weld", root, 0.6 * 345, "MPa", basis="5 t with impact, 135 mm out from the eave beam, on two 12 mm gussets 190 high and the 20 mm seat")
    c.add("Left eave beam, deflection under 5 t", (5000 + gear_) * G9 * a_**2 * (l_ - a_) ** 2 / (3 * 2e5 * ie * l_), l_ / 450, "mm", basis="Limit span / 450")
    c.add("Hoist beam hanger bolts, tension", 1.3 * p_ / 4 / 245, 0.45 * 800 * 0.75, "MPa", basis="Four M20 class 8.8 take the full load at one end, 30 % added for prying")
    # ---------------------------------------------------------------- stack support
    hw = (STACK_Z - 4350) / 1000
    q10 = 0.613 * 1.0 * 0.9 * 50.0**2 / 1000 * 0.85 * 1.4                # kPa on a square stack, 10 m up, gust factor and shape factor
    wind_ = q10 * 1.3 * hw
    kg = mass("Hot air stack") + mass("Hot air duct, second", "Turning vane, second") + 0.5 * mass("Hot air duct, straight")
    mom = (wind_ * hw / 2 + kg * G9 / 1000 * 0.83) / 2                    # kNm on each beam
    d, bf, tf_, tw, _ = WSHAPE["W8x31"]
    zx = (bf * d**3 - (bf - tw) * (d - 2 * tf_) ** 3) / 12 / (d / 2)
    c.add("Beam under the hot air stack, 50 m/s wind", mom * 1e6 / zx, 0.6 * 345, "MPa", basis=f"W8x31, {kg:.0f} kg standing 0.83 m outside the filter house beam and {wind_:.1f} kN of wind, shared by two beams")
    up_ = mom / 0.6
    c.add("Clamp bolts holding down the stack beams", up_ * 1e3 / 4 / 245, 0.45 * 800 * 0.75, "MPa", basis=f"{up_:.0f} kN of uplift at the silencer beam from each stack beam on four M20 class 8.8")
    c.note(f"The hot air stack loads the support steel. Each of its two beams (X {RIG_X[0]:.0f} and {RIG_X[1]:.0f}) lifts the left silencer beam with {up_:.0f} kN and presses {up_ + kg * G9 / 2000:.0f} kN on the left filter house beam. The steel calculation does not include this yet.")
    # ---------------------------------------------------------------- engine removal
    cols = [(2650.0, 2350.0), (5080.0, -1750.0), (5080.0, 2350.0)]        # the column at (2650, -1750) has been left out by calc/steelwork.py
    c.add("Clear opening for the engine, left wall and front left post out", REAR_FACE - BACK[1], 2556 + 80, "mm", "min", "From the corner bar to the face of the rear wall panels, against 2556 mm from drive flange to exhaust flange with the front stub shaft in place, plus 40 mm at each end")
    c.add("Least gap while the engine is carried out to the left", engine_exit(cols, forward=30.0), 40.0, "mm", "min", "Plan view search over position and turn on the hook, engine first slid 30 mm forward; plenum wall, corner bar, rear wall and the stack column at X 5080 are the obstacles")
    # corner with the middle of the front left post out: the bar stands beside the line of the load
    n_ = p_ * (l_ - a_) / l_ + roof * l_ / 2
    wide_, thick = BACK[3] - BACK[2], BACK[1] - BACK[0]
    off = TC.x0 + TC.H / 2 - (BACK[0] + BACK[1]) / 2
    pe = math.pi**2 * 2e5 * wide_ * thick**3 / 12 / (CORNER_Z[1] - CORNER_Z[0]) ** 2
    c.add("Front left corner with its post out, 5 t on the hoist", n_ / (wide_ * thick) + n_ * off / (wide_ * thick**2 / 6) / (1 - n_ / pe), 0.6 * 345, "MPa", basis=f"{n_/1000:.0f} kN from hoist with impact, snow and roof on the {thick:.0f} x {wide_:.0f} mm bar, {off:.0f} mm beside the post line, with buckling growth (Euler load {pe/1000:.0f} kN)")
    # ---------------------------------------------------------------- notes
    c.note(f"Main carbon dioxide discharge brings the room to about {got*100:.0f} %. Nobody may be inside: 30 seconds of horn and light come first, and the lockout valves are shut and padlocked before anyone goes in.")
    c.note("The casing temperatures, casing sound power and hot air leakage of the engine are estimates. The engine maker's heat rejection and noise data must replace them.")
    c.note("The spread of a gas leak is a free jet estimate. A flow calculation of the finished room and a smoke test on site are still needed, as ISO 21789 asks.")
    c.note("The booster fans must stop and the filter house damper close when the fire system trips. If all three fans stop, the room falls to the suction of the filter house and the doors are too heavy for one person, so that must unload and trip the generator.")
    c.note(f"In a 15 m/s wind straight from the stack the plume is pressed down and the nearest hood sees {plume_warming(15.0, 1.8, va[5], t_hot - amb):.0f} K, about {sum(plume_warming(15.0, x, va[5], t_hot - amb) for x in (1.8, 3.0, 4.2, 5.4)) / 8:.1f} K over the whole intake.")
    c.note("Panel sound loss is a mass law estimate. The panel maker should confirm it with a test to ASTM E90.")
    return c.save()


# ================================================================ build
def build():
    s, w = Enclosure("enclosure", "EN"), Walls()
    turbine_frame(w)
    driven_frame(w)
    turbine_panels(w)
    driven_panels(w)
    turbine_splices(w)
    door_screws(w)
    roof_screws(w)
    co2(None, w)
    bus_duct_surround(None, w)
    hot_air_outlet(None, w)
    s.say("Setting up the steel frames of the two rooms: one round the engine, one over the generator and gearbox.")
    w.draw_frame(s)
    turbine_splices(w, s)
    hoist(s)
    floor(s)
    seals(s)
    s.say("Fitting the carbon dioxide pipes, gas and flame detectors, alarms and lights inside the engine room.")
    co2(s)
    fire_and_gas(s)
    lights(s)
    cable_tray(s)
    extract_hood(s)
    bleed_seals(s)
    booster_fans(s)
    s.say("Closing the walls with sound-absorbing panels and five doors that open outward with a push bar.")
    w.draw_panels(s)
    panel_handles(s)
    pipe_covers(s)
    bus_duct_surround(s)
    cable_entries(s)
    gearbox_fan(s)
    doors(s)
    s.say("Laying the roofs, then the air intake and two full-size extract fans on top. One fan runs and the other waits.")
    roofs(s)
    roof_lugs(s)
    vent_cover(s)
    air_intake(s)
    extract_fans(s)
    hot_air_outlet(s)
    collar_clamps(s)
    gutters(s)
    access(s)
    w.draw_screws(s)
    s.close()
    checks(s)
    return s


if __name__ == "__main__":
    build()

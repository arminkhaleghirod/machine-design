"""Electrical and control house: base frame on piers, interlocking insulated wall panels, roof, doors, steps, air conditioners.

Inside 6850 x 3150 mm, 3280 mm to the ceiling, floor at Z 600. The +Y long wall and the roof are marked as covers.
"""
from __future__ import annotations

from .. import layout as L
from . import _el_gear as GE
from ..kit import _single
from ._el_common import *
from ._el_cubicle import SIDE, anchors

(HX0, HX1), (HY0, HY1) = L.M_EHOUSE[0], L.M_EHOUSE[1]
T, ZFL, ZCE = 75.0, 600.0, 3880.0                    # wall thickness, floor, ceiling
IX0, IX1, IY0, IY1 = HX0 + T, HX1 - T, HY0 + T, HY1 - T
PW = 350.0                                           # wall panel width: 20 along the sides, 9 across the ends
PIERS = [(x, y) for x in (-6120.0, -4150.0, -1850.0, 120.0) for y in (HY0 + 101.5, HY1 - 101.5)]
CROSS = (-5620.0, -4640.0, -3660.0, -2640.0, -1620.0, -600.0)
X_CTRL = (-5720.0, -4700.0)                          # motor and control trays through the wall facing the generator: west and east routes
Z_CTRL, Z_LV, Z_AUX = 3110.0, 3200.0, 3325.0         # rung tops: control and motors, 480 V feeder, 13.8 kV auxiliary feeder
Z_MV = 3540.0                                        # centre of the lower generator cables where they cross
Y_LV, Y_AUX = 4972.0, GE.AUX_Y
AC_X = (-3050.0, -1750.0)
DOOR = {"-X": (6120.0, 7080.0), "+X": (6270.0, 7230.0)}
DOOR_H = 2140.0
OPENINGS = {
    "-Y": [(GE.XC["S0"] - 200, GE.XC["S0"] + 200, 3450.0, 3645.0), *[(x - 262, x + 262, 3070.0, 3215.0) for x in X_CTRL]],
    "-X": [(*DOOR["-X"], ZFL, ZFL + DOOR_H), (Y_LV - 185, Y_LV + 185, 3160.0, 3300.0), (Y_AUX - 110, Y_AUX + 110, 3275.0, 3425.0)],
    "+X": [(*DOOR["+X"], ZFL, ZFL + DOOR_H), (5350.0, 5650.0, 3350.0, 3650.0)],
    "+Y": [(x - 350, x + 350, z0, z1) for x in AC_X for z0, z1 in ((2820.0, 3020.0), (1450.0, 1850.0))],
}
# brackets on the wall facing the generator: middle, top of the arm; bolts go right through the wall
BR_X, BR_H = (-6350.0, -3900.0, -2650.0, -300.0), Z_CTRL + RAIL_B
PB_X, PB_H = (GE.XC["S0"] - 260.0, GE.XC["S0"] + 260.0), Z_MV - 24.0 + RAIL_B - 41.3
LB_X, LB_H = -2060.0, Z_MV - 24.0 + RAIL_B                                  # long bracket for the start of the generator cable tray
WALL_BOLTS = [(LB_X + dx, LB_H + dz) for dx in (-50, 50) for dz in (-200, 160)] + [(x + dx, BR_H + dz) for x in BR_X for dx in (-42, 42) for dz in (-165, 85)] + [(x + dx, PB_H + dz) for x in PB_X for dx in (-32, 32) for dz in (-330, -30)]
E_TOP, E_WALL = (0, 0, 1800), {"-Y": (0, -500, 0), "+Y": (0, 1500, 0), "-X": (-900, 0, 0), "+X": (900, 0, 0)}


def wall(side, u, z, depth=0.0):
    """Placement on an outside wall face: x along the wall, y up, z outward; depth moves inward."""
    n, x = SIDE[side]
    c = {"+Y": HY1, "-Y": HY0, "-X": HX0, "+X": HX1}[side] - depth * (n[0] + n[1])
    return frame((u, c, z) if side[1] == "Y" else (c, u, z), n, x)


def span(side):
    return (HX0, HX1) if side[1] == "Y" else (HY0 + T, HY1 - T)


def opening_tool(side, u0, u1, z0, z1, grow=0.0):
    a, b, c, d = u0 - grow, u1 + grow, z0 - grow, z1 + grow
    if side[1] == "Y":
        y = HY0 if side == "-Y" else HY1
        return box(a, b, y - 90, y + 90, c, d)
    x = HX0 if side == "-X" else HX1
    return box(x - 90, x + 90, a, b, c, d)


# ================================================================ base
@memo
def base_steel(x0, x1, y0, y1, cross, drill):
    zc = 594.0 - 101.5
    m = []
    for a, b in (((x0, y0 + 101.5, zc), (x1, y0 + 101.5, zc)), ((x0, y1 - 101.5, zc), (x1, y1 - 101.5, zc)), ((x0 + 101.5, y0 + 105, zc), (x0 + 101.5, y1 - 105, zc)), ((x1 - 101.5, y0 + 105, zc), (x1 - 101.5, y1 - 105, zc))):
        loc, ln = along(a, b)
        m.append(ibeam("W8x31", ln).moved(loc))
    for x in cross:
        loc, ln = along((x, y0 + 105, 594 - 76), (x, y1 - 105, 594 - 76))
        m.append(ibeam("W6x15", ln).moved(loc))
    return holes(fuse(*m), [at(x, y, 594) for x, y in drill], 12, 30)


@cached
def bar_grating(lx, ly):
    """Welded bar grating, bearing bars along X, top at z = 0."""
    n = int(ly / 30)
    b = [box(0, lx, i * ly / n - 2.5, i * ly / n + 2.5, -30, 0) for i in range(1, n)]
    b += [box(0, lx, a, a + 5, -30, 0) for a in (0, ly - 5)]
    b += [cyl(6, ly, "y", x, 0, -4) for x in np.arange(50, lx, 100)]
    return Compound(children=b)


def base(s: Sub):
    s.say("Setting eight concrete piers and the steel base of the control house.")
    s.add("House pier, concrete", box(-225, 225, -225, 225, 0, 346), [at(x, y, 0) for x, y in PIERS], mat="CONCRETE", note="450 mm square. Doweled into the yard slab.")
    s.add("Pier grout", box(-180, 180, -180, 180, 346, 372), [at(x, y, 0) for x, y in PIERS], mat="GROUT")
    s.add("House bearing plate", holes(box(-165, 165, -165, 165, 372, 391), [at(a, b, 391) for a in (-135, 135) for b in (-135, 135)], 22, 20), [at(x, y, 0) for x, y in PIERS], mat="HDG", note="Welded to the base beam once the house is levelled.")
    many(s, "EL-ANCHOR-PIER", "Anchor stud M20 in pier", lambda: stud(20, 50), [at(x + a, y + b, 372) for x, y in PIERS for a in (-135, 135) for b in (-135, 135)], mat="A193", kind="std", note="Set 170 mm into the pier.")
    many(s, "W-M20", "Washer M20, ISO 7089", lambda: washer(20), [at(x + a, y + b, 391) for x, y in PIERS for a in (-135, 135) for b in (-135, 135)], mat="8.8", kind="std")
    many(s, "N-M20", "Hex nut M20, ISO 4032", lambda: hex_nut(20), [at(x + a, y + b, 394) for x, y in PIERS for a in (-135, 135) for b in (-135, 135)], mat="8.8", kind="std")
    s.add("House base frame, W8x31 and W6x15", base_steel(HX0, HX1, HY0, HY1, CROSS, tuple(GE.floor_bolts())), mat="A992", note="Stiff enough to lift with everything inside: the house is wired and tested in the factory and arrives as one piece.")
    fl = box(HX0, HX1, HY0, HY1, 594, ZFL)
    fc = [(GE.XC["S2"] - 330, GE.XC["S2"] + 330, GE.YP - 200, GE.YP - 74)]
    fl = holes(cut(fl, *[box(a, b, c, d, 580, 610) for a, b, c, d in fc]), [at(x, y, ZFL) for x, y in GE.floor_bolts()], 12, 10)
    s.add("Floor plate 6 mm", fl, mat="A36", note="Seam welded to the base frame.", finish="grey")
    a, b, c, d = fc[0]
    gp = holes(box(a, b, c, d, 594, ZFL), [at(GE.XC["S2"] + (p - 1) * GE.PP + sg * 48, GE.YP - 137, ZFL) for p in range(3) for sg in (-1, 1)], gland_hole(46.0), 9)
    s.add("Cable entry plate, floor, aluminium", gp, mat="AL5052")
    bays = [HX0 + 206, *[v for x in CROSS for v in (x - 80, x + 80)], HX1 - 206]
    for i in range(0, len(bays), 2):
        w = bays[i + 1] - bays[i]
        bd = box(bays[i], bays[i + 1], HY0 + 206, HY1 - 206, 540, 593.5)
        if bays[i] < fc[0][1] and bays[i + 1] > fc[0][0]:
            bd = cut(bd, box(fc[0][0] - 12, fc[0][1] + 12, fc[0][2] - 12, fc[0][3] + 12, 500, 610))
        s.add(f"Floor insulation, bay {i // 2 + 1}", bd, mat="WOOL")
    lugp = holes(extrude_poly([(-70, 0), (70, 0), (70, 95), (35, 130), (-35, 130), (-70, 95)], 25), at(0, 85, 25), 45, 26)
    s.add("Lifting lug", lugp, [Location(Plane(origin=(x + 12.5, y, 492), x_dir=(0, 0, 1), z_dir=(-1, 0, 0))) if y > 6000 else Location(Plane(origin=(x - 12.5, y, 492), x_dir=(0, 0, 1), z_dir=(1, 0, 0))) for x in (-5200.0, -800.0) for y in (HY0, HY1)], mat="A572-50", note="Four point lift with a spreader frame.")


# ================================================================ walls and roof
def walls(s: Sub):
    s.say("Standing up the insulated wall panels. One long wall and the roof can be hidden to look inside.")
    h = ZCE - ZFL
    w2 = PW / 2 - 0.4
    prof = [(-w2, 0), (w2, 0), (w2, 74), (w2 - 22, 74), (w2 - 22, 72.5), (w2 - 1.5, 72.5), (w2 - 1.5, 1.5), (-w2 + 1.5, 1.5), (-w2 + 1.5, 72.5), (-w2 + 22, 72.5), (-w2 + 22, 74), (-w2, 74)]
    up = Location(Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))
    panel = extrude_poly(prof, h).moved(up)
    core = box(-PW / 2 + 2, PW / 2 - 2, 0, h, -72.3, -1.7)
    liner_t = 1.0
    for side in ("-Y", "+Y", "-X", "+X"):
        a, b = span(side)
        n = round((b - a) / PW)
        cov = side == "+Y"
        plain, k, m = [], 0, 0
        wb = WALL_BOLTS if side == "-Y" else []
        for i in range(n):
            u = a + PW * (i + 0.5)
            q = wall(side, u, ZFL)
            hit = [o for o in OPENINGS[side] if o[0] < u + PW / 2 - 0.5 and o[1] > u - PW / 2 + 0.5]
            bh = [o for o in wb if abs(o[0] - u) < PW / 2]
            if not hit and not bh:
                plain.append(q)
                continue
            if hit:
                k += 1
                nm = f"cut for opening {k}"
            else:
                m += 1
                nm = f"drilled for tray bracket {m}"
            tools = [opening_tool(side, *o) for o in hit] + [cyl(20.4, 100, "y", x, HY0 - 10, z) for x, z in bh]
            s.add(f"Wall panel {side}, {nm}", cut(panel.moved(q), *tools), mat="PANEL", cover=cov, explode=E_WALL[side])
            s.add(f"Wall insulation {side}, {nm}", cut(core.moved(q), *tools), mat="WOOL", cover=cov, explode=E_WALL[side])
        s.add(f"Interlocking wall panel, wall {side}", panel, plain, mat="PANEL", cover=cov, explode=E_WALL[side], note="1.5 mm galvanised and painted steel, folded edges bolted to the next panel, so the wall carries itself without posts.")
        s.add(f"Wall insulation, wall {side}", core, plain, mat="WOOL", cover=cov, explode=E_WALL[side], note="70 mm mineral wool, will not burn.")
        lin = {"-Y": box(IX0, IX1, IY0 - liner_t, IY0, ZFL, ZCE), "+Y": box(IX0, IX1, IY1, IY1 + liner_t, ZFL, ZCE), "-X": box(IX0 - liner_t, IX0, IY0, IY1, ZFL, ZCE), "+X": box(IX1, IX1 + liner_t, IY0, IY1, ZFL, ZCE)}[side]
        s.add(f"Inside lining, wall {side}", cut(lin, *[opening_tool(side, *o) for o in OPENINGS[side]], *[cyl(20.4, 100, "y", x, HY0 - 10, z) for x, z in wb]), mat="PANEL", cover=cov, explode=E_WALL[side])
        # steel sleeves round the openings, doors excepted
        for j, o in enumerate(o for o in OPENINGS[side] if o[2] > ZFL + 1):
            ring = cut(opening_tool(side, *o), opening_tool(side, *o, grow=-2.0), box(HX0 + T, HX1 - T, HY0 + T, HY1 - T, 0, 5000))
            env = box(HX0 - 6, HX1 + 6, HY0 - 6, HY1 + 6, 0, 5000)
            s.add(f"Opening sleeve {side} {j + 1}", _single(ring.intersect(env)), mat="GALV", cover=cov, explode=E_WALL[side], note="Packed with fire stop once the cables are in." if side != "+Y" else "")
    s.add("Wall bolt sleeve", tube(20, 13.5, T), [frame((x, HY0 + T, z), (0, -1, 0)) for x, z in WALL_BOLTS], mat="GALV", note="Takes the bolt load, so tightening does not crush the insulated wall.")
    for nm, xs, x0, hz, dx, lo, hi in (("tray bracket", BR_X, 60.0, BR_H, 42, -165, 85), ("power tray bracket", PB_X, 50.0, PB_H, 32, -330, -30), ("long bracket", [LB_X], 75.0, LB_H, 50, -200, 160)):
        bp = holes(box(-x0, x0, 0, 6, lo - 30, hi + 30), [frame((i, 6, z), (0, 1, 0)) for i in (-dx, dx) for z in (lo, hi)], 13.5, 7)
        s.add(f"Wall backing plate, {nm}", bp, [at(x, IY0, hz) for x in xs], mat="GALV", note="Inside the house, spreads the load of the bracket over the wall panel.")
    bolts(s, 12, [frame((x, HY0 - 8, z), (0, -1, 0)) for x, z in WALL_BOLTS], grip=8 + T + 6)
    s.add("Corner trim", cut(box(-2, 55, -2, 55, 0, h), box(0, 60, 0, 60, -1, h + 1)), [at(HX0, HY0, ZFL), at(HX1, HY0, ZFL, rz=90), at(HX1, HY1, ZFL, rz=180), at(HX0, HY1, ZFL, rz=270)], mat="PANEL")
    # roof
    rb = lambda p0, p1: (lambda lo, ln: channel(80, 40, 6, 5, ln).moved(lo))(*along(p0, p1))
    z = ZCE + 40
    s.add("Roof edge channel, C80", fuse(rb((HX0, HY0, z), (HX1, HY0, z)), rb((HX1, HY1, z), (HX0, HY1, z)), rb((HX0, HY1, z), (HX0, HY0, z)), rb((HX1, HY0, z), (HX1, HY1, z))), mat="GALV", cover=True, explode=E_TOP)
    s.add("Ceiling lining", box(HX0 + 41, HX1 - 41, HY0 + 41, HY1 - 41, ZCE + 6, ZCE + 7), mat="PANEL", cover=True, explode=E_TOP)
    s.add("Roof insulation", box(HX0 + 42, HX1 - 42, HY0 + 42, HY1 - 42, ZCE + 7, ZCE + 78), mat="WOOL", cover=True, explode=E_TOP)
    zu = lambda y: 3966.0 + (HY1 - y) / 40.0                     # underside of the roof sheets, falls 1 in 40 away from the generator
    for i, y in enumerate((HY0 + 25, (HY0 + HY1) / 2, HY1 - 25)):
        tp = Solid.extrude(Face(Wire.make_polygon([(HX0 + 5, y - 20, ZCE + 80), (HX0 + 5, y + 20, ZCE + 80), (HX0 + 5, y + 20, zu(y + 20)), (HX0 + 5, y - 20, zu(y - 20))], close=True)), Vector(HX1 - HX0 - 10, 0, 0))
        s.add(f"Roof purlin {i + 1}", tp.moved(at(z=-1.5)).cut(box(HX0, HX1, HY0, HY1, 0, ZCE + 80)), mat="GALV", cover=True, explode=E_TOP, mass=9.0 + 4.0 * (2 - i))
    ang = math.degrees(math.atan(1 / 40))
    ln = HY1 - HY0 + 130
    sheet = extrude_poly([(-PW / 2 + 0.3, 0), (PW / 2 - 0.3, 0), (PW / 2 - 0.3, 34), (PW / 2 - 1.8, 34), (PW / 2 - 1.8, 1.5), (-PW / 2 + 1.8, 1.5), (-PW / 2 + 1.8, 34), (-PW / 2 + 0.3, 34)], ln)
    # sheet runs from the low (+Y) edge up toward -Y
    ys = HY1 + 65
    qs = [Location(Plane(origin=(HX0 + PW * (i + 0.5), ys, zu(ys)), x_dir=(1, 0, 0), z_dir=(0, -math.cos(math.radians(ang)), math.sin(math.radians(ang))))) for i in range(20)]
    s.add("Standing seam roof sheet", sheet, qs, mat="PANEL", cover=True, explode=E_TOP, note="Edges stand up 34 mm, so the joints sit above any water.")
    cap = extrude_poly([(-3.5, 14), (-2.2, 14), (-2.2, 34.2), (2.2, 34.2), (2.2, 14), (3.5, 14), (3.5, 35.6), (-3.5, 35.6)], ln)
    s.add("Seam cap", cap, [q * at(-PW / 2, 0, 0) for q in qs[:-1]], mat="GALV", cover=True, explode=E_TOP)
    gut = extrude_poly([(0, 0), (110, 0), (110, 85), (108.5, 85), (108.5, 1.5), (1.5, 1.5), (1.5, 85), (0, 85)], HX1 - HX0 + 40).moved(Location(Plane(origin=(HX0 - 20, HY1 + 2, 3868), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    for x, nm in ((HX0, "west"), (HX1 - 1.5, "east")):
        gb = Solid.extrude(Face(Wire.make_polygon([(x, HY0, ZCE + 80), (x, HY1, ZCE + 80), (x, HY1, zu(HY1) - 1), (x, HY0, zu(HY0) - 1)], close=True)), Vector(1.5, 0, 0))
        s.add(f"Gable trim, {nm}", gb, mat="PANEL", cover=True, explode=E_TOP)
    s.add("Eave trim, high side", box(HX0 + 1.6, HX1 - 1.6, HY0, HY0 + 1.5, ZCE + 80, zu(HY0) - 1.2), mat="PANEL", cover=True, explode=E_TOP)
    s.add("Rain gutter", gut, mat="GALV", cover=True, explode=E_TOP)
    s.add("Downpipe", cable([(HX1 - 60, HY1 + 57, 3866), (HX1 - 60, HY1 + 57, 560), (HX1 - 60, HY1 + 230, 470)], 76.0, 45.0, 73.0), mat="GALV", cover=True, explode=E_WALL["+Y"])


# ================================================================ doors and steps
def door(s: Sub, side):
    u0, u1 = DOOR[side]
    um, w, h = (u0 + u1) / 2, u1 - u0, DOOR_H
    q = wall(side, um, ZFL)
    E = E_WALL[side]
    fr = cut(box(-w / 2, w / 2, 0, h, -T, 12), box(-w / 2 + 45, w / 2 - 45, -1, h - 45, -T - 1, 14), box(-w / 2 + 30, w / 2 - 30, -1, h - 30, -50, 14))
    many(s, "EL-DOOR-FRAME", "Door frame, steel", lambda: fr, q, mat="PANEL", finish="grey", explode=E)
    lw, lh = w - 66, h - 48
    leaf = cut(box(-lw / 2, lw / 2, 15, 15 + lh, -48, -3), box(-lw / 2 + 1.5, lw / 2 - 1.5, 16.5, 13.5 + lh, -46.5, -4.5), box(-110, 110, 1250, 1750, -60, 5))
    many(s, "EL-DOOR-LEAF", "Door leaf, steel, opens outward", lambda: leaf, q, mat="PANEL", finish="grey", explode=E, note="Opens outward and has a panic bar, so anyone inside can leave by leaning on it. One door at each end of the aisle.")
    many(s, "EL-DOOR-CORE", "Door insulation", lambda: cut(box(-lw / 2 + 2, lw / 2 - 2, 17, 13 + lh, -46, -5), box(-122, 122, 1238, 1762, -60, 5)), q, mat="WOOL", explode=E)
    many(s, "EL-DOOR-GLASS", "Door window, wired glass", lambda: box(-109, 109, 1251, 1749, -30, -22), q, mat="GLASS", explode=E)
    many(s, "EL-DOOR-BEAD", "Glazing bead", lambda: cut(box(-122, 122, 1238, 1762, -46, -4.5), box(-109, 109, 1251, 1749, -60, 5), box(-111, 111, 1249, 1751, -30.5, -21.5)) , q, mat="6061", explode=E)
    many(s, "EL-DOOR-HINGE", "Door hinge, heavy", lambda: fuse(cyl(18, 114, "y", 0, -57, 21), box(0, 34, -57, 57, 12.05, 15), box(-3, 0, -57, 57, -2.95, 21), box(-40, 0, -57, 57, -2.95, 0)), [q * at(w / 2 - 30.5, z, 0.0) for z in (260, h / 2, h - 260)], mat="A2-70", kind="buy", explode=E)
    pb = fuse(box(-lw / 2 + 60, lw / 2 - 60, 960, 1030, -62, -48.2), box(-lw / 2 + 170, lw / 2 - 90, 975, 1015, -95, -62), *[box(a, a + 60, 950, 1040, -92, -48.2) for a in (-lw / 2 + 60, lw / 2 - 120)])
    many(s, "EL-PANIC", "Panic bar", lambda: pb, q, mat="A2-70", kind="buy", mass=4.5, explode=E)
    lev = fuse(box(-lw / 2 + 60, -lw / 2 + 105, 900, 1110, -2.8, 6), cyl(22, 45, "z", -lw / 2 + 82, 1000, 0), box(-lw / 2 + 74, -lw / 2 + 200, 990, 1010, 36, 48))
    many(s, "EL-LEVER", "Outside lever and lock", lambda: lev, q, mat="A2-70", kind="buy", explode=E)
    clo = fuse(box(lw / 2 - 290, lw / 2 - 60, lh - 80, lh - 20, -98, -48.2), box(lw / 2 - 320, lw / 2 - 90, lh - 62, lh - 40, -112, -98))
    many(s, "EL-CLOSER", "Door closer", lambda: clo, q, mat="A356", kind="buy", explode=E)
    many(s, "EL-SILL", "Door sill", lambda: box(-w / 2 + 45, w / 2 - 45, 0, 12, -T, 30), q, mat="6061", kind="buy", explode=E)
    can = extrude_poly([(0, 0), (520, -40), (520, -44), (4, -4), (4, -70), (0, -70)], w + 200).moved(Location(Plane(origin=((w + 200) / 2, h + 330, 0), x_dir=(0, 0, 1), z_dir=(-1, 0, 0))))
    many(s, "EL-CANOPY", "Rain hood over door", lambda: can, q, mat="PANEL", finish="grey", explode=E)
    many(s, "EL-WALLPACK", "Outside door light, LED", lambda: fuse(box(-110, 110, 0, 120, 0, 60), extrude_poly([(0, 0), (90, 0), (60, 60), (0, 80)], 200).moved(Location(Plane(origin=(100, 10, 60), x_dir=(0, 0, 1), z_dir=(-1, 0, 0))))), q * at(0, h + 60, 0), mat="LED", kind="buy", mass=3.0, explode=E)
    # inside: exit sign with twin emergency lamps, light switch, fire extinguisher
    qi = q * at(0, 0, -T, ry=180)
    many(s, "EL-EXIT", "Exit sign", lambda: box(-170, 170, h + 110, h + 290, 0, 45), qi, mat="LED", kind="buy", finish="red", mass=1.6)
    many(s, "EL-EMLAMP", "Emergency lamp head", lambda: fuse(box(-20, 20, -20, 20, 0, 25), cyl(95, 60, "z", 0, 0, 25)), [qi * at(sg * 250, h + 200, 0) for sg in (-1, 1)], mat="LED", kind="buy", mass=0.8, note="Runs on its own battery for 90 minutes.")
    ex = fuse(rod(150, 430), rod(110, 40).moved(at(z=430)), rod(34, 60).moved(at(z=470)), box(-14, 60, -10, 10, 520, 532), cable([(30, 0, 500), (90, 0, 500), (90, 0, 180)], 22.0, 40.0))
    many(s, "EL-EXTING", "Carbon dioxide extinguisher, 5 kg", lambda: ex, qi * frame((-590, 460, 85), (0, 1, 0), (1, 0, 0)), mat="PANEL", kind="buy", finish="red", mass=14.0, note="Carbon dioxide leaves no residue and does not conduct.") if side == "-X" else None


def steps(s: Sub, side):
    """Landing outside a door with three risers down toward +Y."""
    u0, u1 = DOOR[side]
    lx = 950.0 if side == "-X" else 925.0
    xa, xb = (HX0 - 4 - lx, HX0 - 4) if side == "-X" else (HX1 + 4, HX1 + 4 + lx)
    y0, y1 = u0 - 60, u1 + 160
    top, zc = ZFL - 15, ZFL - 15 - 30 - 75
    nm = "west" if side == "-X" else "east"
    sg = -1 if side == "-X" else 1
    c = lambda a, b: (lambda lo, ln: channel(150, 55, 9, 6, ln).moved(lo))(*along(a, b))
    fr = fuse(c((xa, y0, zc), (xb, y0, zc)), c((xb, y1, zc), (xa, y1, zc)), c((xa, y1, zc), (xa, y0, zc)), c((xb, y0, zc), (xb, y1, zc)),
              *[hss(60, 60, 4, zc - 75 - 12).moved(at(x, y, 12)) for x in (xa + 32, xb - 32) for y in (y0 + 32, y1 - 32)],
              *[box(x - 70, x + 70, y - 70, y + 70, 0, 12) for x in (xa + 72, xb - 72) for y in (y0 + 72, y1 - 72)])
    fr = holes(fr, [at(x + dx, y + dy, 12) for x, dx in ((xa + 72, 45), (xb - 72, -45)) for y, dy in ((y0 + 72, 45), (y1 - 72, -45))], 14, 14)
    s.add(f"Landing frame, {nm} door", fr, mat="HDG", explode=E_WALL[side])
    anchors(s, 12, [(x + dx, y + dy) for x, dx in ((xa + 72, 45), (xb - 72, -45)) for y, dy in ((y0 + 72, 45), (y1 - 72, -45))], 12.0)
    s.add(f"Landing grating, {nm} door", bar_grating(lx, y1 - y0), at(xa, y0, top), mat="GRATING", explode=E_WALL[side])
    # stair: two treads and the landing make three risers of 195
    run, rise = 280.0, top / 3
    tw = lx - 20
    for k in (1, 2):
        s_ = [at(xa + 10, y1 + 6 + run * (k - 1), top - rise * k)]
        many(s, f"EL-TREAD-{lx:.0f}", "Stair tread, bar grating", lambda: fuse_tread(tw, run - 6), s_, mat="GRATING", kind="buy", explode=E_WALL[side])
    st = extrude_poly([(0, top - 34), (0, top - 230), (2 * run + 40 - 150, 0), (2 * run + 40, 0), (2 * run + 40, 60), (2 * run + 10, top - 2 * rise + 6), (run + 10, top - rise + 6)], 8.0)
    pl = lambda x: Location(Plane(origin=(x, y1 + 1, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))
    s.add(f"Stair stringer, {nm} door", st, [pl(xa + 1), pl(xb - 9)], mat="HDG", explode=E_WALL[side])
    # handrail 1070 high round the open sides, bolted to the outside of the frame
    o = -1 if side == "-X" else 1
    edge = xa if side == "-X" else xb
    out, inn, yr = edge + o * 26, (xb - 40 if side == "-X" else xa + 40), y0 - 26
    zt, ye = top + 1070, y1 + 2 * run - 30
    paths = [[(inn - o * 24, yr, zt - dz), (out, yr, zt - dz), (out, y1 - 40, zt - dz), (out, ye, zt - dz - 2 * rise - 20)] for dz in (0, 500)]
    ps = [(inn, yr, top - 110, zt - 6), (out, (y0 + y1) / 2, top - 110, zt - 6), (out, y1 - 150, top - 110, zt - 6), (out, ye - 30, top - 2 * rise - 90, zt - 2 * rise + 20)]
    solid = [cable(p, 42.4, 60.0) for p in paths]
    posts = []
    for x, y, a, b in ps:
        for q in tube(42.4, 35.9, b - a).moved(at(x, y, a)).cut(*solid).solids():
            if q.volume > 5e4:
                posts.append(q)
    outer = Compound(children=[*[cable(p, 42.4, 60.0, 35.9) for p in paths], *posts])
    s.add(f"Handrail, {nm} door", outer, mat="A106B", finish="yellow", explode=E_WALL[side], note="Pipe rail 1070 mm above the landing.")
    fp = [box(min(edge, edge + o * 4.7), max(edge, edge + o * 4.7), y - 30, y + 30, a, a + 80) for x, y, a, _ in ps[1:3]] + [box(inn - 30, inn + 30, y0 - 4.7, y0, ps[0][2], ps[0][2] + 80)]
    s.add(f"Handrail foot plates, {nm} door", Compound(children=fp), mat="HDG", explode=E_WALL[side])
    kb = [box(xa + 10, xb - 10, y0 + 2, y0 + 8, top + 1, top + 101), box(*((xa + 2, xa + 8) if side == "-X" else (xb - 8, xb - 2)), y0 + 9, y1 - 90, top + 1, top + 101)]
    s.add(f"Toe board, {nm} door", Compound(children=kb), mat="HDG", explode=E_WALL[side])


@cached
def fuse_tread(w, d):
    n = int(d / 30)
    b = [box(0, w, i * d / n - 2.5, i * d / n + 2.5, -30, 0) for i in range(1, n)]
    b += [box(0, w, 0, 32, -2, 0), box(0, w, 0, 5, -30, -2), box(0, w, d - 5, d, -30, 0), box(-1, 5 - 1, 5, d - 5, -60, 0), box(w - 4, w + 1, 5, d - 5, -60, 0)]
    return Compound(children=b)


# ================================================================ air conditioners
def coolers(s: Sub):
    s.say("Hanging two air conditioners. Either one can hold the house at 25 degrees alone.")
    qs = [wall("+Y", x, 0) for x in AC_X]
    w, d, z0, z1 = 965.0, 430.0, 1250.0, 3110.0
    E = E_WALL["+Y"]
    kw = dict(cover=True, explode=E)
    body = cut(box(-w / 2, w / 2, z0, z1, 6, d), box(-w / 2 + 1.5, w / 2 - 1.5, z0 + 1.5, z1 - 1.5, 7.5, d - 1.5))
    body = cut(body, box(-350, 350, 2820, 3020, 0, 20), box(-350, 350, 1450, 1850, 0, 20), box(-380, 380, 1330, 2010, d - 10, d + 5), *[box(sg * w / 2 - 6, sg * w / 2 + 6, 1330, 1990, 90, d - 60) for sg in (-1, 1)])
    s.add("Air conditioner cabinet, 3 ton", body, qs, mat="PANEL", kind="buy", mass=142.0, finish="grey", note="Wall mounted, 10.5 kW of cooling. Blows cold air in high up over the aisle and takes warm air back lower down.", **kw)
    fan = cut(cyl(660, 40, "z", 0, 1670, d - 30), cyl(630, 60, "z", 0, 1670, d - 40))
    s.add("Condenser fan ring", fan, qs, mat="GALV", kind="buy", **kw)
    bl = fuse(cyl(150, 70, "z", 0, 1670, d - 95), *[extrude_poly([(60, -40), (300, -95), (310, 70), (60, 40)], 3).moved(at(0, 1670, d - 62, rz=90 * i)) for i in range(4)])
    s.add("Condenser fan", bl, qs, mat="6061", kind="buy", **kw)
    gd = Compound(children=[tube(2 * r + 6, 2 * r, 4).moved(at(0, 1670, d + 15.1)) for r in (90, 150, 210, 270, 320)] + [box(-329, 329, 1667.6, 1672.4, d + 12.6, d + 15), box(-2.4, 2.4, 1341, 1999, d + 10.1, d + 12.5)])
    s.add("Fan guard", gd, qs, mat="A2-70", kind="buy", **kw)
    lo = [q * Location(Plane(origin=(sg * w / 2, 1660, 230), x_dir=(0, 0, -sg), z_dir=(sg, 0, 0))) for q in qs for sg in (-1, 1)]
    s.add("Condenser air louvre", louvre(300.0, 700.0, 22), lo, mat="GALV", kind="buy", **kw)
    s.add("Mounting rail", box(-w / 2 - 20, w / 2 + 20, z0 - 40, z0, 0, 60), qs, mat="GALV", **kw)
    for nm, za, zb, n in (("supply", 2820.0, 3020.0, 6), ("return", 1450.0, 1850.0, 13)):
        many(s, f"EL-GRILLE-{nm}", f"Air {nm} grille", lambda za=za, zb=zb, n=n: louvre(780.0, zb - za + 80, n), [Location(Plane(origin=(x, IY1, (za + zb) / 2), x_dir=(1, 0, 0), z_dir=(0, -1, 0))) for x in AC_X], mat="6061", kind="buy", cover=True, explode=E)
    # battery corner extract fan
    q = wall("+X", 5500, 3500)
    s.add("Battery corner extract fan, casing", cut(box(-148, 148, -148, 148, -T, 60), cyl(250, 160, "z", 0, 0, -80)), q, mat="GALV", kind="buy", explode=E_WALL["+X"], note="Runs all the time and carries off any hydrogen from charging.")
    s.add("Extract fan wheel", fuse(cyl(70, 60, "z", 0, 0, -40), *[extrude_poly([(30, -20), (120, -40), (122, 30), (30, 20)], 2).moved(at(0, 0, -10, rz=72 * i)) for i in range(5)]), q, mat="6061", kind="buy", explode=E_WALL["+X"])
    s.add("Extract fan hood", cut(extrude_poly([(-180, 60), (190, 60), (190, 100), (-60, 260), (-180, 260)], 360), extrude_poly([(-176, 50), (186, 50), (186, 98), (-62, 256), (-190, 256)], 352).moved(at(z=4))).moved(Location(Plane(origin=(-180, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))), q, mat="GALV", kind="buy", explode=E_WALL["+X"])


def build(s: Sub):
    base(s)
    walls(s)
    for side in ("-X", "+X"):
        door(s, side)
        steps(s, side)
    coolers(s)
    s.add("Ceiling light, LED 1200 mm", fuse(box(-600, 600, -45, 45, -62, -20), box(-590, 590, -60, 60, -70, -62), *[box(x - 15, x + 15, -10, 10, -20, 0) for x in (-450, 450)]), [at(x, y, ZCE + 6) for x, y in ((-5450, 6250), (-3000, 6900), (-1500, 6900), (-450, 5700))], mat="LED", kind="buy", mass=3.4, cover=True, explode=E_TOP, note="About 500 lux at the panel fronts.")
    s.add("Smoke detector", fuse(rod(100, 14), rod(74, 34)), [at(x, 6300, ZCE + 6, rx=180) for x in (-4300, -1100)], mat="BLACKBOX", kind="buy", finish="white", mass=0.3, cover=True, explode=E_TOP)

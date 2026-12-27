"""Exhaust system: annular diffuser, collector box, fabric expansion joint, silencer and stack with its closure damper.

Gas path: 137 m3/s at about 510 C leaves the turbine rear frame at 190 m/s. The diffuser slows it down and wins back pressure, a
rounded deflector and a guide ring turn it upward in the collector box, and the silencer and stack carry it to Z 13000.

Every duct wall is built the same way, from outside to inside: painted steel shell, mineral wool, ceramic fibre, joint strips, liner
plates. The plates hang on studs in oversize holes, so they can grow with heat while the shell stays cool enough to touch.
The diffuser and collector follow a published test: Boehm, Virginia Tech 2012, area ratio 2 at Mach 0.41, flared and cut back lip.
"""
from __future__ import annotations

from ..kit import *
from ..kit import _hex, _single
from .. import layout as L
from ..calc import skid
from ..checks import Checks
from . import _exh_box
from .inlet import (A_WEIGHT, AIR_ABS, BANDS, BASIS, G_MM, STACK_90, XY, XZ, YZ, Tagged, around, bar_modulus, flats, grow, hide_with_covers, liner_mode, lug_plate, lug_shear, mass_split,
                    on_side, panel_stress, prism, reactions, ring, rpts, spread, strip, taper, taper_shell, tube_modulus)

# ================================================================ sizes
ZC = L.Z_CL
AX = Location((0, 0, ZC))
XF = L.eng(L.ENGINE["exhaust_flange"][0])             # turbine rear frame flange face, 4846
RO1, RI1 = L.ENGINE["exhaust_flange"][1:]             # 600, 360
RFL = L.ENGINE["exhaust_flange_od"]                   # 660
LD, RO2, RI2 = 1250.0, 800.0, 420.0                   # diffuser length, outer and inner radius at its end
XD = XF + LD                                          # 6096
ro = lambda x: RO1 + (RO2 - RO1) * (x - XF) / LD      # gas side of the outer cone
ri = lambda x: RI1 + (RI2 - RI1) * (x - XF) / LD      # gas side of the hub
LIP_R = 190.0                                         # flare at the diffuser exit: half of the 380 mm annulus height
CUT_R, CUT_Z = 911.0, 76.0                            # the flare is cut back by a circle this big, this far above the shaft axis
HUB_GAP = 20.0                                        # cold gap between rear frame hub and diffuser hub

T_W, T_C, T_S, T_L = 125.0, 50.0, 3.0, 3.0            # mineral wool, ceramic fibre, joint strips, liner plate
WALL_IN = T_W + T_C + T_S + T_L                       # 181 mm from the shell to the gas
TILE_GAP = 12.0
STUD = 12

# collector box, outside of the shell
(CX0, CX1), (_, CY), (CZ0, CZ1) = L.COLLECTOR
SH_F, SH = 10.0, 8.0                                  # front plate, other plates
GX0, GX1 = CX0 + SH_F + WALL_IN, CX1 - SH - WALL_IN   # gas side of the liner: 5191 to 6861
GY = CY - SH - WALL_IN                                # 1061
GZ0 = CZ0 + SH + WALL_IN                              # 989
T_FL = 20.0
CF_OUT = (CX0, CX1 + 75.0, -CY - 75.0, CY + 75.0)     # collector top flange, outer and inner edge
CF_IN = (CX0 + 58.0, CX1 - SH, -CY + SH, CY - SH)
CBOLT = around(CX0 + 30.0, CX1 + 42.0, -CY - 42.0, CY + 42.0, 240)
Z_TOP_IN = CZ1 - T_FL - 2.0                           # wall filling stops here, the joint cushion starts
C_FEET = getattr(skid, "COLLECTOR_FEET", [(x, y) for x in (5200.0, 6700.0) for y in (-1150.0, 1150.0)])
R_OPEN = 765.0                                        # opening in the front plate for the diffuser
R_BOLT = 800.0                                        # flex cone flange bolts
DEF_X0, DEF_R0, DEF_R1 = XD + 16.0, 421.0, 901.0      # deflector: start, small radius, large radius at the back wall
# two nozzles in the front plate for the compressor's bleed air. Y (both sides) and Z of the axis, bore, flange face X, flap seat X, lagged diameter
BLEED = dict(y=305.0, z=3150.0, bore=400.0, xf=4800.0, xs=5215.0, od=406.0, jacket=486.0)
DBL = 12.0                                            # doubler plate outside the front plate
POST = (42.4, 38.4, 35.0)                             # deflector support posts: outer and inner diameter of the tube, length of the plug at its end
DEF_T, DEF_RIM, DEF_BC = 6.0, 945.0, 923.0            # flat rim against the back wall lining: thickness, outer radius, radius of its studs
MAN = (6440.0, 1560.0, 610.0)                         # manway in the left wall: X, Z, bore
DRAIN = (5800.0, -760.0, 900.0)                       # floor drain X, Y and height of the pipe that leaves it
PINS = ((5420.0, -1130.0, 0.0), (6480.0, -1130.0, 24.0))      # fixed pin and guide pin on the baseplate: X, Y, slot length

E_DIF = (-900, 0, 0)
E_COL = (0, 0, 0)
HOT = dict(mat="321H")


def body(pts, **kw):
    """Turned part about the engine axis from an outline in (global X, radius)."""
    return rev(pts, **kw).moved(AX)


def turned(a):
    """Placement of a part drawn about the X axis, turned a degrees about the engine axis."""
    return AX * Location((0, 0, 0), (a, 0, 0))


# ================================================================ lined wall
def wall_at(side, pos, lo, z0=0.0):
    """Frame of a duct wall on the inside face of its shell: x across, y up, z toward the gas. lo: where x starts."""
    o, x, z = dict(front=((pos, lo, z0), (0, 1, 0), (1, 0, 0)), back=((pos, -lo, z0), (0, -1, 0), (-1, 0, 0)),
                   right=((lo, pos, z0), (1, 0, 0), (0, -1, 0)), left=((lo, -pos, z0), (-1, 0, 0), (0, 1, 0)), floor=((lo, pos, z0), (1, 0, 0), (0, 0, 1)))[side]
    return Location(Plane(origin=o, x_dir=x, z_dir=z))


def _inside(p, op, pad):
    if op[0] == "c" and len(op) > 4:                      # fifth entry: extra room to keep clear round this opening
        pad = max(pad, op[4]) if pad > 10 else pad
    if op[0] == "c":
        return math.hypot(p[0] - op[1], p[1] - op[2]) < op[3] / 2 + pad
    return op[1] - pad < p[0] < op[2] + pad and op[3] - pad < p[1] < op[4] + pad


def _tool(op, z0, z1, off=0.0):
    if op[0] == "c":
        return rod(op[3] + 2 * off, z1 - z0).moved(Location((op[1], op[2], z0)))
    return box(op[1] - off, op[2] + off, op[3] - off, op[4] + off, z0, z1)


def lined_wall(s, nm, locs, ins, lin, nc, nr, *, mat="409", ex=(0, 0, 0), open_=(), tag="LW", pitch=460.0, note="", minus=(), skip=None):
    """Filling, liner plates, joint strips, studs, washers and nuts of one flat duct wall.

    locs: one frame or several for walls that are alike. ins, lin: extents (x0, x1, y0, y1) of the filling and of the liner.
    nc, nr: liner plates across and up. open_: openings in wall coordinates. minus: stiffeners buried in the filling, same coordinates."""
    locs = [locs] if isinstance(locs, Location) else list(locs)
    a0, a1, b0, b1 = ins
    c0, c1, d0, d1 = lin
    tw, th = (c1 - c0 - (nc - 1) * TILE_GAP) / nc, (d1 - d0 - (nr - 1) * TILE_GAP) / nr
    fit = lambda w: [w / 2] if w < 260 else spread(85.0, w - 85.0, pitch)
    five = max(tw, th) <= 1025 and min(tw, th) > 500                         # four corners and the middle, like the five on a dice
    tiles, pts = [], []
    for i in range(nc):
        for j in range(nr):
            x, y = c0 + i * (tw + TILE_GAP), d0 + j * (th + TILE_GAP)
            p = [(x + u, y + v) for u in (85.0, tw - 85.0) for v in (85.0, th - 85.0)] + [(x + tw / 2, y + th / 2)] if five else [(x + u, y + v) for u in fit(tw) for v in fit(th)]
            p = [q for q in p if not any(_inside(q, o, 45.0) for o in open_) and not (skip and skip(*q))]
            mid = min(p, key=lambda q: math.hypot(q[0] - x - tw / 2, q[1] - y - th / 2))
            tiles.append((x, y, p, mid))
            pts += p
    kw = dict(cover=True, explode=ex)
    pins = [box(x - STUD / 2, x + STUD / 2, y - STUD / 2, y + STUD / 2, -1, T_W + T_C + 1) for x, y in pts if a0 < x < a1 and b0 < y < b1]
    ops = [_tool(o, -1, T_W + T_C + 1) for o in open_]
    layer = lambda z0, z1, *m: cut(box(a0, a1, b0, b1, z0, z1), *pins, *ops, *m)
    s.add(f"{nm}, mineral wool", layer(0, T_W, *minus), locs, mat="WOOL", **kw)
    s.add(f"{nm}, ceramic fibre", layer(T_W, T_W + T_C, *minus), locs, mat="CERAMIC", **kw)
    zt = T_W + T_C + T_S
    plain, special = {}, []
    for x, y, p, mid in tiles:
        hit = [o for o in open_ if _inside((min(max(o[1] if o[0] == "c" else (o[1] + o[2]) / 2, x), x + tw), min(max(o[2] if o[0] == "c" else (o[3] + o[4]) / 2, y), y + th)), o, 5.0)]
        if hit:
            special.append((x, y, p, mid, hit))
        else:
            plain.setdefault(tuple((round(u - x, 1), round(v - y, 1)) for u, v in p), []).append((x, y, mid))
    lnote = note or "Hangs on studs in oversize holes. Only the middle stud holds it tight, so it grows outward from there."

    def plate(x, y, p, mid, hit=()):
        q = cut(box(x, x + tw, y, y + th, zt, zt + T_L), *[_tool(o, zt - 1, zt + T_L + 1, 5.0) for o in hit])
        return holes(q, [Location((u, v, zt + T_L)) for u, v in p if (u, v) != mid], 22, depth=T_L + 1) if len(p) > 1 else q
    for lst in plain.values():
        x, y, mid = lst[0]
        p = next(t[2] for t in tiles if t[0] == x and t[1] == y)
        s.add(f"{nm}, liner plate", holes(plate(x, y, p, mid), Location((*mid, zt + T_L)), 13, depth=T_L + 1), [q * Location((u - x, v - y, 0)) for q in locs for u, v, _ in lst], mat=mat, note=lnote, **kw)
    for x, y, p, mid, hit in special:
        s.add(f"{nm}, liner plate with opening", holes(plate(x, y, p, mid, hit), Location((*mid, zt + T_L)), 13, depth=T_L + 1), locs, mat=mat, note=lnote, **kw)
    # strips behind the gaps between plates
    z0 = T_W + T_C
    oc = [_tool(o, z0 - 1, z0 + T_S + 1, 5.0) for o in open_]
    if nr > 1:
        for j in range(1, nr):
            y = d0 + j * (th + TILE_GAP) - TILE_GAP / 2
            near = [t for o, t in zip(open_, oc) if (o[2] - o[3] / 2 - 50 < y < o[2] + o[3] / 2 + 50 if o[0] == "c" else o[3] - 50 < y < o[4] + 50)]
            q = box(c0, c1, y - 38, y + 38, z0, z0 + T_S)
            if near:
                s.add(f"{nm}, joint strip across", cut(q, *near), locs, mat=mat, **kw)
            else:
                plainkey = f"{nm}, joint strip across"
                s.add(plainkey, q, locs, mat=mat, note="Covers the gap behind two plates so hot gas cannot blow onto the fibre.", **kw)
    if nc > 1:
        v = box(-38, 38, 0, th - 70, z0, z0 + T_S)
        runs = [(c0 + i * (tw + TILE_GAP) - TILE_GAP / 2, d0 + j * (th + TILE_GAP) + 35) for i in range(1, nc) for j in range(nr)]
        bad = [r for r in runs if any(_inside((min(max(o[1] if o[0] == "c" else (o[1] + o[2]) / 2, r[0] - 38), r[0] + 38), min(max(o[2] if o[0] == "c" else (o[3] + o[4]) / 2, r[1]), r[1] + th)), o, 5.0) for o in open_)]
        good = [r for r in runs if r not in bad]
        if good:
            s.add(f"{nm}, joint strip up", v, [q * Location((x, y, 0)) for q in locs for x, y in good], mat=mat, **kw)
        for x, y in bad:
            q = cut(v.moved(Location((x, y, 0))), *oc)
            if q.volume > 5000:
                s.add(f"{nm}, joint strip up", q, locs, mat=mat, **kw)
    pins_on(s, [q * Location((x, y, 0)) for q in locs for x, y in pts], tag + "".join(w[0] for w in nm.replace("wall", "").split()[-1:]).upper(), ex)


def pins_on(s, at, tag, ex, reach=WALL_IN):
    """Liner studs with washer and lock nut. Placements on the inside face of the shell, +Z toward the gas."""
    if not at:
        return
    t = Tagged(s, tag, ex)
    L_ = reach + 17.0
    t.std(f"LS-M{STUD}x{L_:.0f}", f"Liner stud M{STUD} x {L_:.0f}, welded to the shell", lambda: stud(STUD, L_), at, mat="321H", note="Thin enough to leak little heat through the fibre.")
    t.std(f"LW-{STUD}", "Liner washer 50 x 4", lambda: tube(50, 13, 4), [q * XY(reach) for q in at], mat="321H", note="Wide enough to cover the oversize hole wherever the plate has moved.")
    t.std(f"LN-M{STUD}", f"Liner nut M{STUD}, tack welded", lambda: hex_nut(STUD), [q * XY(reach + 4) for q in at], mat="321H")
    for k in (f"LS-M{STUD}x{L_:.0f}-{tag}", f"LW-{STUD}-{tag}", f"LN-M{STUD}-{tag}"):
        s.items[k].cover = s.items[k].dirty = True


# ================================================================ diffuser
def naca(c, t, n=16, wall=0.0):
    """Symmetric strut outline in (x, y), nose at x = 0, inset by wall."""
    s = (1 - np.cos(np.linspace(0, np.pi, n))) / 2
    h = 5 * t * (0.2969 * np.sqrt(s) - 0.1260 * s - 0.3516 * s**2 + 0.2843 * s**3 - 0.1015 * s**4) + 1.5 * s
    x = s * c
    if wall:
        m = np.gradient(h, x + 1e-9)
        x, h = x + wall * m / np.hypot(1, m), h - wall / np.hypot(1, m)
        k = h > 1.2
        x, h = x[k], h[k]
    up = [(float(a), float(b)) for a, b in zip(x, h)]
    return up + [(a, -b) for a, b in up[::-1] if b > 1e-6]


STRUT = dict(n=6, x=5265.0, chord=190.0, t=32.0, lean=18.0, wall=4.0, start=15.0)


def diffuser(s):
    e = E_DIF
    slope = (RO2 - RO1) / LD
    t = 5.0
    # ---------------- ring bolted to the engine, with two sliding seal rings
    xe = 4950.0
    r_out = 626.0
    g = [(4898.0, 618.0), (4918.0, 618.0)]
    pts = [(XF, RO1), (XF, RFL), (XF + 12, RFL), (XF + 12, 612), (4876, 612), (4884, r_out)]
    for x, r in g:
        pts += [(x, r_out), (x, r), (x + 5, r), (x + 5, r_out)]
    pts += [(xe, r_out), (xe, ro(xe))]
    ad = holes(rev(pts), circle(72, 642, origin=(XF + 12, 0, 0)), 11, depth=14).moved(AX)
    s.add("Diffuser adapter ring", ad, explode=(-1500, 0, 0), **HOT,
          note="Bolted to the turbine rear frame. It slides inside the diffuser behind it, so the engine can grow 9 mm rearward and is never pushed by the exhaust box.")
    for a, (x, r) in zip((0, 180), g):
        sr = rev([(x + 0.15, 619.5), (x + 4.85, 619.5), (x + 4.85, 630), (x + 0.15, 630)], 359.4)
        s.add("Sliding seal ring", sr, turned(a), mat="IN718", explode=(-1350, 0, 0), note="Split ring that springs outward, like a piston ring. The two splits sit on opposite sides.")
    # ---------------- outer cone
    xs = 4890.0
    sl = [(xs, 630), (xs, 640), (4992, 640), (5000, ro(5000) + t), (5000, ro(5000)), (4975, ro(4975)), (4975, 630)]
    s.add("Diffuser slip sleeve", body(sl), explode=e, **HOT, note="The gas pressure here is 3 kPa below the air outside, so any leak past the seal rings draws cool air in and lets no gas out.")
    tn = t * math.hypot(1, slope)
    s.add("Diffuser outer cone", body([(5000, ro(5000)), (XD, RO2), (XD - t * math.sin(math.atan(slope)), RO2 + t * math.cos(math.atan(slope))), (5000, ro(5000) + tn)]), explode=e, tol=1.5, **HOT,
          note="Slows the gas from 190 to 92 m/s. The pressure it wins back is worth about half a megawatt at the shaft.")
    a = math.atan(slope)
    cx, cr = XD - LIP_R * math.sin(a), RO2 + LIP_R * math.cos(a)
    arc = lambda r, q: (cx + r * math.sin(q), cr - r * math.cos(q))
    n = 14
    q = np.linspace(a, math.pi / 2, n)
    lip = rev([arc(LIP_R, u) for u in q] + [arc(LIP_R - t, u) for u in q[::-1]])
    s.add("Diffuser exit flare", _single(lip.intersect(rod(2 * CUT_R, 500).moved(frame((XD - 100, 0, CUT_Z), (1, 0, 0))))).moved(AX), explode=e, tol=1.2, **HOT,
          note="Rounded lip that helps the gas turn upward. It is cut back toward the bottom so gas there can escape sideways. A cut back flare did best in Virginia Tech's tests.")
    for x, h, w in ((5262.0, 34, 6), (5463.0, 34, 6), (5780.0, 34, 6), (XD - 18, 34, 6)):
        r = ro(x) + tn
        s.add("Diffuser stiffening ring", body([(x, r), (x, r + h), (x + w, r + h), (x + w, r + slope * w)]), explode=e, **HOT)
    # ---------------- hub
    h0 = XF + HUB_GAP
    th = 4.0
    xh = XD - 6
    s.add("Diffuser hub cone", body([(h0 + 30, ri(h0 + 30)), (xh, ri(xh)), (xh, ri(xh) - th), (h0 + 30, ri(h0 + 30) - th)]), explode=e, tol=1.2, **HOT)
    s.add("Diffuser hub nose ring", body([(h0, ri(h0)), (h0 + 30, ri(h0 + 30)), (h0 + 30, ri(h0 + 30) - 12), (h0, ri(h0) - 12)]), explode=e, **HOT,
          note="Starts 20 mm behind the engine's own hub. Cooling air from the engine's balance piston leaves through this gap and keeps gas away from the rear bearing.")
    s.add("Diffuser hub end plate", holes(body([(xh - 24, 0), (xh - 24, ri(xh) - th - 1.2), (xh - 18, ri(xh) - th - 1.0), (xh - 18, 0)]), [frame((xh - 18, 0, ZC - 385), (1, 0, 0))], 12, depth=10), explode=e, **HOT,
          note="Closes the hub so gas cannot flow through it. The small hole at the bottom drains water.")
    for x in (5262.0, 5463.0, 5780.0):
        r = ri(x) - th
        s.add("Diffuser hub stiffening ring", body([(x, r), (x + 6, r + 0.048 * 6), (x + 6, r - 34), (x, r - 34)]), explode=e, **HOT)
    # ---------------- struts
    st = STRUT
    o, i = naca(st["chord"], st["t"]), naca(st["chord"], st["t"], wall=st["wall"])
    prof = Solid.extrude(Face(Wire.make_polygon([(x, y, 0) for x, y in o], close=True), [Wire.make_polygon([(x, y, 0) for x, y in i], close=True)]), Vector(0, 0, 460))
    x0, x1 = st["x"] - 10, st["x"] + st["chord"] + 10
    leaned = prof.moved(Location((st["x"], 0, 330)) * Location((0, 0, 0), (st["lean"], 0, 0)))
    gas = rev([(x0, ri(x0)), (x1, ri(x1)), (x1, ro(x1)), (x0, ro(x0))])
    sv = _single(leaned.intersect(gas))
    s.add("Diffuser strut", sv, [turned(st["start"] + 60 * k) for k in range(st["n"])], explode=e, **HOT,
          note="Carries the hub. The struts lean 18 degrees, so when they heat up first they turn the hub a little instead of buckling the cones.")
    # ---------------- flexible cone that carries the diffuser from the cool front wall
    x_h, x_c = 5385.0, 5042.0
    rh, rc = ro(x_h) + tn, 752.0
    k = (rc - rh) / (x_h - x_c)
    tk = 3.0 * math.hypot(1, k)
    s.add("Flexible support cone", body([(x_c, rc), (x_h, rh), (x_h, rh + tk), (x_c, rc + tk)]), explode=e, tol=1.2, **HOT,
          note="3 mm sheet, 340 mm long. The hot diffuser grows 5 mm outward all round while the wall stays cool. This cone bends to follow it and holds the gas in.")
    fl = body([(5032, rc - 2), (5032, 832), (5042, 832), (5042, rc + tk), (5042, rc - 2)])
    pc = circle(24, R_BOLT, origin=(5042, 0, ZC), start=7.5)
    s.add("Support cone flange", holes(fl, pc, 13.5, depth=12), explode=e, **HOT)
    s.add("Support cone gasket", holes(body([(5030, rc - 2), (5030, 832), (5032, 832), (5032, rc - 2)]), pc, 14, depth=15), mat="GRAPHITE", kind="buy", explode=e)
    s.add("Front wall opening ring", holes(body([(CX0 + SH_F, R_OPEN - 13), (CX0 + SH_F, 850), (5030, 850), (5030, R_OPEN - 13)]), pc, 12, depth=40), mat="A36", explode=E_COL)
    bolts(Tagged(s, "DF", e), 12, pc, L=30, nut=False, grade="A193", washers=True)
    s.add("Diffuser packing", body([(5012, ro(5012) + tn + 14), (5012, rc - 3), (x_c, rc - 3), (5332, rh + (rc - rh) * 53 / 343 - 1), (5332, ro(5332) + tn), (5272, ro(5272) + tn + 36), (5256, ro(5256) + tn + 36), (5250, ro(5250) + tn)]),
          mat="CERAMIC", explode=e, note="Fibre packed behind the flexible cone to keep heat out of the engine room.")
    s.add("Diffuser packing cover", body([(CX0 + 8, 646), (CX0 + 8, R_OPEN - 3), (CX0 + 10, R_OPEN - 3), (CX0 + 10, 646)]), explode=e, **HOT, note="Welded to the front face of the opening ring.")
    s.add("Insulation jacket over the slip joint", body([(4894, 641), (4894, 690), (4996, 690), (4996, 641)]), mat="CERAMIC", kind="buy", explode=(-1200, 0, 0), cover=True,
          note="Laced jacket. It comes off so the engine flange bolts can be reached.")


# ================================================================ deflector and guide ring
def defl(n=22):
    """Deflector outline on the gas side: a quarter of an ellipse from the hub line to the back wall."""
    a, b = GX1 - DEF_T - DEF_X0, DEF_R1 - DEF_R0
    return [(DEF_X0 + a * math.sin(u), DEF_R0 + b * (1 - math.cos(u))) for u in np.linspace(0, math.pi / 2, n)]


def deflector(s):
    e = (1500, 0, 0)
    p = defl()
    t = 5.0
    # inside line, 5 mm behind the gas side, square to it
    d = np.gradient(np.array(p), axis=0)
    nr = np.stack([d[:, 1], -d[:, 0]], 1) / np.linalg.norm(d, axis=1)[:, None]
    q = np.array(p) + nr * t
    q[0, 0] = p[0][0]
    rim = DEF_R1 - 25
    prof = [(float(a), float(b)) for a, b in p] + [(GX1 - DEF_T, DEF_RIM), (GX1, DEF_RIM), (GX1, rim)]
    back = [(float(a), float(b)) for a, b in q if a < GX1 - 0.5 and b < rim - 5]
    ln = CX1 - SH - GX1
    posts = circle(12, DEF_BC, origin=(CX1 - SH, 0, ZC), axis=(-1, 0, 0), start=15)
    slot = fuse(rod(18, 30), rod(18, 30).moved(Location((-10, 0, 0))), box(-10, 0, -9, 9, 0, 30))          # local X of a post points outward
    s.add("Exhaust deflector", cut(body(prof + back[::-1]), *[slot.moved(q_ * XY(ln - 10)) for q_ in posts]), explode=e, tol=3.0, **HOT, note="Turns the gas from the hub outward without a corner. In model tests a curved hub and flare together won back 47 % of the speed head, a plain cone 40 %.")
    f = lambda x: DEF_R0 + (DEF_R1 - DEF_R0) * (1 - math.sqrt(max(0.0, 1 - ((x - DEF_X0) / (GX1 - DEF_T - DEF_X0)) ** 2)))
    s.add("Deflector front ring", body([(DEF_X0 + 2, f(DEF_X0) - t - 1), (DEF_X0 + 10, f(DEF_X0 + 10) - t - 1), (DEF_X0 + 10, DEF_R0 - 46), (DEF_X0 + 2, DEF_R0 - 46)]), explode=e, **HOT)
    s.add("Deflector support post", fuse(tube(*POST[:2], ln - POST[2]), tube(POST[0], 17, POST[2]).moved(XY(ln - POST[2]))), posts, explode=(1300, 0, 0), **HOT,
          note="Thin tube with a tapped plug, welded to the shell, so little heat gets through. The deflector hangs on its studs in slotted holes and can grow 8 mm outward.")
    # guide ring half way between lip and deflector
    x0, r0, rr = XD + 34.0, 628.0, 300.0
    u = np.linspace(math.radians(3), math.radians(84), 14)
    arc = lambda r: [(x0 + r * math.sin(v), r0 + rr - r * math.cos(v)) for v in u]
    vane = rev(arc(rr + 2) + arc(rr - 2)[::-1])
    trim = rod(2 * 862, 700).moved(frame((x0 - 50, 0, 60), (1, 0, 0)))
    s.add("Guide ring", _single(vane.intersect(trim)).moved(AX), explode=(900, 0, 0), tol=2.5, **HOT, note="Splits the turning flow into two layers so the gas keeps close to both walls.")
    w0, w1 = x0 + 40, x0 + 190
    line = lambda x: r0 + rr - math.sqrt((rr + 2) ** 2 - (x - x0) ** 2)
    xs = np.linspace(w0, w1, 9)
    web = prism([(float(x), f(float(x)) + 0.8) for x in xs] + [(float(x), line(float(x)) + 0.0) for x in xs[::-1]], 6).moved(XZ(3))
    s.add("Guide ring web", web, [AX * Location((0, 0, 0), (45 * k + 22.5, 0, 0)) for k in range(8)], explode=(1200, 0, 0), **HOT)
    s.add("Deflector slide washer", tube(44, 17, 6), [q_ * XY(ln + DEF_T) for q_ in posts], explode=(1450, 0, 0), **HOT, note="Covers the slot in the rim wherever the deflector has moved.")
    studs(Tagged(s, "DP", (1400, 0, 0)), 16, [q_ * XY(ln + DEF_T + 6) for q_ in posts], stick_out=12, embed=30, grade="A193")


# ================================================================ collector box
def collector(s):
    x0, x1, y1, z0 = CX0 + SH_F, CX1 - SH, CY - SH, CZ0 + SH
    zt = CZ1 - T_FL
    kw = dict(mat="A36", cover=True)
    out = 1500
    front = prism(rpts(-CY, CY, CZ0, zt), SH_F, [("c", 0, ZC, 2 * R_OPEN)] + [("c", sg * BLEED["y"], BLEED["z"], BLEED["od"] + 1) for sg in (-1, 1)]).moved(YZ(CX0))
    s.add("Collector shell, front plate", front, mat="A36", explode=E_COL)
    dbl = prism(rpts(-CY, CY, CZ0, zt), DBL, [("c", 0, ZC, 2 * R_OPEN + 20)] + [("c", sg * BLEED["y"], BLEED["z"], BLEED["od"] + 1) for sg in (-1, 1)]).moved(YZ(CX0 - DBL))
    s.add("Collector front doubler plate", dbl, mat="A36", explode=E_COL, note="Welded all round and through slots to the front plate. The large opening leaves the front too soft without it, and the box would sway.")
    s.add("Collector shell, back plate", prism(rpts(-CY, CY, CZ0, zt), SH).moved(YZ(x1)), explode=(out, 0, 0), **kw)
    mx, mz, mb = MAN
    s.add("Collector shell, left plate", prism(rpts(x0, x1, CZ0, zt), SH, [("c", mx, mz, mb + 20), ("c", DRAIN[0], DRAIN[2], 61)]).moved(XZ(-y1)), explode=(0, -out, 0), **kw)
    s.add("Collector shell, right plate", prism(rpts(x0, x1, CZ0, zt), SH).moved(XZ(CY)), explode=(0, out, 0), **kw)
    s.add("Collector shell, floor plate", box(x0, x1, -y1, y1, CZ0, z0), mat="A36", explode=E_COL, note="Rests on the four graphite slide feet of the baseplate.")
    s.add("Duct flange, expansion joint", ring(CF_OUT, CF_IN, T_FL, CBOLT, 16), [XY(zt), XY(Z_J1)], mat="A36", explode=E_COL, note="Tapped, so every bolt goes in from the side that can be reached.")
    # outside stiffeners: rings round three sides, uprights between them. The front is stiffened inside, the engine room wall is 20 mm away.
    b, tb = 80.0, 10.0
    zs = [1060.0, 1980.0, 2540.0, 3100.0]
    u = prism([(CX0 + 30, -CY), (CX0 + 30, -CY - b), (CX1 + b, -CY - b), (CX1 + b, CY + b), (CX0 + 30, CY + b), (CX0 + 30, CY), (CX1, CY), (CX1, -CY)], tb)
    s.add("Collector belt stiffener", u, [XY(z) for z in zs], mat="A36", explode=E_COL, note="80 x 10 bar welded round three sides. The front face has to stay flat because the engine room wall is close to it.")
    up = [(p, q) for p, q in zip([CZ0] + [z + tb for z in zs], zs + [zt])]
    runs = []
    for lo, hi in up:
        for x in (5230.0, 5620.0, 6000.0, 6692.0, 6880.0):
            runs += [((x, sg * (CY + b / 2), lo), (x, sg * (CY + b / 2), hi)) for sg in (-1, 1) if not (x == 6692.0 and sg < 0 and lo == zs[0] + tb)]     # the manway is in the way there
        for y in (-1000.0, -340.0, 340.0, 1000.0):
            runs.append(((CX1 + b / 2, y, lo), (CX1 + b / 2, y, hi)))
    side = [r for r in runs if r[0][0] < CX1]
    rear = [r for r in runs if r[0][0] > CX1]
    flats(s, "Collector upright stiffener, sides", b, tb, side, up=(0, 1, 0), mat="A36")
    flats(s, "Collector upright stiffener, back", b, tb, rear, up=(1, 0, 0), mat="A36", explode=(out, 0, 0))
    # face bars that turn the side belts and the uprights over the feet into T sections
    fb, ft = 80.0, 25.0
    man = rod(2 * 392, 300).moved(frame((MAN[0], -CY, MAN[1]), (0, -1, 0)))
    yo = CY + b
    long_ = lambda z: box(CX0 + 30, CX1 - SH, yo, yo + ft, z - fb / 2, z + fb / 2)
    mid_ = [z + tb / 2 for z in zs]
    s.add("Collector belt face bar", long_(mid_[0]), [Location((0, 0, z - mid_[0])) for z in mid_ if z != mid_[1]] + [Location((CX0 + CX1 + 22, 0, z - mid_[0]), (0, 0, 180)) for z in mid_ if z != mid_[1]], mat="A36",
          note="Welded along the edge of the belt. Without it the flat side walls bulge back and forth and the whole box sways.")
    s.add("Collector belt face bar, right, at the middle", long_(mid_[1]), mat="A36")
    s.add("Collector belt face bar, left, above the manway", cut(long_(mid_[1]).mirror(Plane.XZ), man, box(5175, 5250, -yo - ft - 1, -yo - ft + 12, 1985, 2035)), mat="A36",
          note="Notched to clear the clamp of the fuel shutoff valve beside it.")
    s.add("Collector belt face bar, back", box(CX1 + b, CX1 + b + ft, -CY - b, CY + b, -50, 50), [XY(z) for z in mid_], mat="A36", explode=(out, 0, 0), note="Keeps the back wall from swaying in step with the generator.")
    lugs_x = [(p + q) / 2 for p, q in (lambda v: [(v[i], v[i + 1]) for i in (1, 7)])(sorted({round(p[0], 3) for p in CBOLT if abs(p[1]) > CY}))]
    rim = cut(box(CX0, CX1 - SH, CY + 75, CY + 75 + ft, CZ1 - fb, CZ1), *[box(x - 13, x + 13, CY, CY + 200, CZ1 - 200, CZ1 + 1) for x in lugs_x], *[box(x - 5.2, x + 5.2, CY, CY + b, CZ1 - 200, CZ1) for x in (5230.0, 5620.0, 6000.0, 6692.0, 6880.0)])
    s.add("Collector rim bar, right", rim, mat="A36", note="Stiffens the open top edge of the box.")
    s.add("Collector rim bar, left", rim.mirror(Plane.XZ), mat="A36")
    cuts_ = [CZ0] + [v for z in mid_ for v in (z - fb / 2, z + fb / 2)] + [CZ1 - fb]
    for k, (lo, hi) in enumerate(zip(cuts_[0::2], cuts_[1::2])):
        s.add("Collector upright face bar", box(-fb / 2, fb / 2, 0, ft, 0, hi - lo), [Location((x, yo, lo)) if sg > 0 else Location((x, -yo - ft, lo)) for x in (5230.0, 6692.0) for sg in (-1, 1) if not (x == 6692.0 and sg < 0 and k == 1)], mat="A36")
    # inside stiffeners in the filling: front plate and floor
    bi = 60.0
    fr = [((x0 + bi / 2, y, z0), (x0 + bi / 2, y, zt)) for y in (-1050.0, 1050.0)]
    for y in (-600.0, 0.0, 600.0):
        h = math.sqrt(850.0**2 - y * y) + 6
        fr += [((x0 + bi / 2, y, z0), (x0 + bi / 2, y, ZC - h)), ((x0 + bi / 2, y, ZC + h), (x0 + bi / 2, y, zt))]
    # T-bars across the front wall. They run through; the upright bars are cut where they meet them
    tees = []
    for nm, z, y_a, y_b in (("top", 3617.0, -y1, y1), ("middle, left", 1985.0, -y1, -850.6), ("middle, right", 1985.0, 850.6, y1)):
        web, face = box(x0, x0 + 120, y_a, y_b, z - 10, z + 10), box(x0 + 120, x0 + 140, y_a, y_b, z - 50, z + 50)
        q = fuse(web, face)
        if z < 3000:
            q = cut(q, *[rod(14, 60).moved(frame((x0 + 100, sg * y_, z_), (1, 0, 0))) for sg in (-1, 1) for y_, z_ in ((971.0, 2018.0),)])
        s.add(f"Collector front T-bar, {nm}", q, mat="A36", explode=E_COL, note="Web 120 x 20, face 100 x 20, welded to front plate and side walls. Holds the front wall and the diffuser still while the generator runs.")
        tees += [(y_a, y_b, z - 10, z + 10, 0, 120), (y_a, y_b, z - 50, z + 50, 120, 140)]
    fr = [((a[0], a[1], lo), (a[0], a[1], hi)) for a, c_ in fr for lo, hi in _split(a[2], c_[2], [z for z, f_ in ((1985.0, abs(a[1]) > 850), (3617.0, True)) if f_])]
    fr = [r for r in fr if r[1][2] - r[0][2] > 40]
    flats(s, "Collector front stiffener", bi, tb, fr, up=(1, 0, 0), mat="A36")
    grid = [box(x - 10, x + 10, -y1, y1, z0, z0 + 90) for x in (5150.0, 5250.0, 6650.0, 6750.0)] + [box(x0, x1, y - 10, y + 10, z0, z0 + 90) for y in (-1230.0, -1070.0, 1070.0, 1230.0)]
    grid += [box(x0 + bi, x1, y - tb / 2, y + tb / 2, z0, z0 + bi) for y in (-610.0, -200.0, 200.0, 610.0)]
    grid = cut(fuse(*grid), rod(64, 700).moved(frame((DRAIN[0], -CY, DRAIN[2]), (0, 1, 0))))
    s.add("Collector floor grid", grid, mat="A36", explode=E_COL, note="Bars 90 mm deep cross exactly over the four feet and spread their load into all four walls.")
    return dict(front=fr, floor=grid, bi=bi, tb=tb, tees=tees)


def _split(lo, hi, at):
    """Pieces of an upright bar left between the T-bars, whose webs are 20 thick."""
    v = [lo] + [q for z in at if lo < z < hi for q in (z - 10, z + 10)] + [hi]
    return list(zip(v[0::2], v[1::2]))


Z_J1 = CZ1 + 300.0                                    # upper end of the expansion joint, 4000. Leaves 150 mm of belt free, the shortest length the published ratings cover
Z_COL_LN = CZ1 + 100.0                                # the collector lining reaches 100 mm into the joint


def corner_angles(s, nm, rect, z0, z1, mat, ex):
    """Angles on the gas side that close the four upright corners of a lined duct."""
    x0, x1, y0, y1 = rect
    a = angle(50, 50, 3, z1 - z0)
    at = [Location((x0, y0, z0)), Location((x1, y0, z0), (0, 0, 90)), Location((x1, y1, z0), (0, 0, 180)), Location((x0, y1, z0), (0, 0, 270))]
    s.add(f"{nm}, corner angle", a, at, mat=mat, cover=True, explode=ex, note="Welded along one edge only, so the two walls can move past each other.")


def collector_lining(s, st):
    x0, x1, y1, z0 = CX0 + SH_F, CX1 - SH, CY - SH, CZ0 + SH
    d = T_W + T_C
    zb, g = z0 + d, 5.0
    zl0, zl1 = GZ0 + g, Z_COL_LN
    out = 1200
    bi, tb = st["bi"], st["tb"]
    kw = dict(mat="321H", tag="CL")
    z_s = Z_TOP_IN - 40.0                                                   # no shell to weld a stud to above this
    top = dict(skip=lambda x, y: y > z_s)
    m_front = [box(r[0][1] - tb / 2, r[0][1] + tb / 2, r[0][2], r[1][2], 0, bi) for r in st["front"]] + [box(*t) for t in st["tees"]]
    lined_wall(s, "Collector front wall", wall_at("front", x0, 0), (-y1, y1, zb, Z_TOP_IN), (-GY + g, GY - g, zl0, zl1), 2, 3, open_=[("c", 0, ZC, 1700, 85)] + [("c", sg * BLEED["y"], BLEED["z"], BLEED["od"] + 6, 20) for sg in (-1, 1)], minus=m_front, ex=E_COL, **top, **kw)
    posts = [(q.position.Y, q.position.Z) for q in circle(12, DEF_BC, origin=(0, 0, ZC), axis=(-1, 0, 0), start=15)]
    lined_wall(s, "Collector back wall", wall_at("back", x1, 0), (-y1, y1, zb, Z_TOP_IN), (-GY + g, GY - g, zl0, zl1), 3, 3, open_=[("c", -y, z, 44) for y, z in posts], ex=(out, 0, 0),
               skip=lambda x, y: y > z_s or 690 < math.hypot(x, y - ZC) < 980, **kw)
    mx, mz, mb = MAN
    lined_wall(s, "Collector left wall", wall_at("left", y1, 0), (-x1 + d, -x0 - d, zb, Z_TOP_IN), (-GX1 + g, -GX0 - g, zl0, zl1), 2, 3,
               open_=[("c", -mx, mz, mb + 20, 60), ("c", -DRAIN[0], DRAIN[2], 62)], ex=(0, -out, 0), **top, **kw)
    lined_wall(s, "Collector right wall", wall_at("right", y1, 0), (x0 + d, x1 - d, zb, Z_TOP_IN), (GX0 + g, GX1 - g, zl0, zl1), 2, 3, ex=(0, out, 0), **top, **kw)
    m_floor = [st["floor"].moved(XY(-z0))]
    m_floor += [box(x0, x0 + bi, r[0][1] - tb / 2, r[0][1] + tb / 2, 0, 300) for r in st["front"] if r[0][2] < z0 + 1]
    dx, dy, dz = DRAIN
    m_floor.append(rod(62, y1 + dy + 10).moved(frame((dx, -y1 - 5, dz - z0), (0, 1, 0))))
    lined_wall(s, "Collector floor", wall_at("floor", 0, 0, z0), (x0, x1, -y1, y1), (GX0 + g, GX1 - g, -GY + g, GY - g), 2, 3, open_=[("c", dx, dy, 104, 60)], minus=m_floor, ex=(0, 0, -300), **kw)
    corner_angles(s, "Collector", (GX0, GX1, -GY, GY), zl0 + 5, zl1, "321H", (0, 0, 300))
    # closing ring round the diffuser at the front wall
    rh, rc = ro(5385.0) + 5 * math.hypot(1, (RO2 - RO1) / LD), 752.0
    cone = lambda x: rc + (rh - rc) * (x - 5042.0) / 343.0 + 3.0 * math.hypot(1, (rc - rh) / 343.0)
    s.add("Front wall inner filling", body([(5054, cone(5054) + 2), (5054, 836), (5032, 836), (5032, 849), (GX0 - T_L - T_S, 849), (GX0 - T_L - T_S, cone(GX0 - 6) + 2)]), mat="CERAMIC", cover=True)
    r_st = 842.5
    x_r = CX0 + SH_F + 20.0
    at = circle(8, r_st, origin=(x_r, 0, ZC), start=22.5)
    s.add("Front wall closing ring", holes(body([(GX0, cone(GX0) + 9), (GX0, 896), (GX0 + 3, 896), (GX0 + 3, cone(GX0) + 9)]), [q * XY(GX0 + 3 - x_r) for q in at], 15, depth=6), mat="321H", cover=True,
          note="Lies over the wall plates and leaves 9 mm round the flexible cone, which moves as it warms up.")


def bleed_nozzles(s):
    """Two nozzles that let the compressor's bleed air into the exhaust box when the engine idles at full speed."""
    b = BLEED
    at = [Location((0, sg * b["y"], b["z"])) for sg in (-1, 1)]
    ax = lambda x: frame((x, 0, 0), (1, 0, 0))
    r, xw = b["bore"] / 2, CX0 + SH_F + 6
    sl = fuse(tube(b["od"], b["bore"], xw - b["xf"] - 3).moved(ax(b["xf"] + 3)), tube(b["bore"] + 4, b["bore"], b["xs"] - xw).moved(ax(xw)))
    s.add("Bleed air sleeve", sl, at, explode=E_COL, **HOT, note="Welded to the front plate only. Behind it the wall is thin and slides through fibre and liner, so little heat comes forward and the liner can grow.")
    fl = holes(tube(500, b["od"], 12).moved(ax(b["xf"])), [frame((b["xf"], r_.position.Y, r_.position.Z), (-1, 0, 0)) for r_ in circle(16, 232.5, origin=(b["xf"], 0, 0), axis=(-1, 0, 0), start=11.25)], 14, depth=13)
    s.add("Bleed air nozzle flange", fl, at, mat="304L", explode=E_COL, note="The bleed air duct bolts on here. 16 holes of 14 mm on 465 mm.")
    s.add("Bleed air sleeve jacket", tube(b["jacket"], b["od"] + 0.6, CX0 - DBL - 1 - b["xf"] - 48).moved(ax(b["xf"] + 48)), at, mat="CERAMIC", kind="buy", explode=E_COL, spec="40 mm ceramic fibre, 128 kg/m3, in stainless foil", note="Starts 48 mm behind the flange face, so the bolts can be reached.")
    s.add("Bleed air sleeve collar", tube(480, b["bore"] + 4, 3).moved(ax(GX0 + 1)), at, explode=E_COL, **HOT, note="Welded to the sleeve. It covers the oversize hole in the liner, which slides behind it.")
    # flap on the hot end: an insulated disc that hangs on two hinges and falls shut by its own weight
    xs, zp, xp = b["xs"], 240.0, b["xs"] + 7
    disc_ = cut(rod(440, 45).moved(ax(xs)), rod(438, 40).moved(ax(xs + 2)))
    arm = holes(prism([(xs + 45, 150), (xs + 53, 150), (xs + 53, 230), (xs + 21, 254), (xs - 3, 254), (xs - 5, 234), (xs + 7, 226), (xs + 45, 222)], 8).moved(XZ(4)), [frame((xp, 4, zp), (0, 1, 0))], 17, depth=9)
    s.add("Bleed air flap", disc_, at, explode=(500, 0, 0), **HOT, note="Drawn shut, as it is while the engine makes power. Its weight and 0.5 kPa of exhaust pressure keep it on its seat. The bleed air pushes it open.")
    s.add("Bleed air flap filling", rod(437, 39.5).moved(ax(xs + 2.2)), at, mat="CERAMIC", explode=(500, 0, 0), note="Keeps exhaust heat out of the sleeve.")
    s.add("Bleed air flap arm", arm, [q * Location((0, y, 0)) for q in at for y in (-90.0, 90.0)], explode=(500, 0, 0), **HOT)
    lugp = prism([(GX0 + 4, 205), (GX0 + 4, 239), (xs + 7, 290), (xs + 31, 290), (xs + 25, 228), (xs - 1, 205)], 8).moved(XZ(4))
    s.add("Bleed air flap hinge lug", holes(lugp, [frame((xp, 4, zp), (0, 1, 0)), frame((xs + 19, 4, 280), (0, 1, 0))], 16, depth=9), [q * Location((0, y, 0)) for q in at for y in (-104.0, 104.0)], explode=(250, 0, 0), **HOT, note="Welded to the collar.")
    s.add("Bleed air flap hinge pin", rod(16, 230).moved(frame((xp, -115, zp), (0, 1, 0))), at, mat="IN718", explode=(500, 0, 200))
    s.add("Bleed air flap stop bar", rod(16, 216).moved(frame((xs + 19, -108, 280), (0, 1, 0))), at, explode=(250, 0, 0), **HOT, note="The arms rest against it when the flap is fully open, about 70 degrees.")


def bleed_heat(Tg, Ts, room=55.0):
    """Temperatures along a bleed air sleeve at full load with the flap shut, C: weld at the front plate, flange, outside of the jacket.
    The sleeve is a thin tube that conducts, sees the flap's cool side, and gives heat to the front plate, the jacket and the duct."""
    x = np.arange(BLEED["xf"], BLEED["xs"] + 1, 5.0)
    n, k, P, dx = len(x), 18.0, math.pi * 0.404, 0.005
    A, b = np.zeros((n + 2, n + 2)), np.zeros(n + 2)                         # last two: air inside, cool side of the flap

    def link(i, j, g):
        for p, q in ((i, j), (j, i)):
            A[p, p] += g
            A[p, q] -= g

    def sink(i, g, T):
        A[i, i] += g
        b[i] += g * T
    rj = BLEED["jacket"] / BLEED["od"]
    uj = 1 / (math.log(rj) / (2 * math.pi * 0.045) + 1 / (math.pi * BLEED["jacket"] / 1000 * 10))
    for i in range(n):
        if i < n - 1:
            link(i, i + 1, k * P * (0.003 if x[i] < CX0 + SH_F + 6 else 0.002) / dx)
        link(i, n, 10 * P * dx)
        if CX0 + SH_F < x[i] < GX0:
            sink(i, 0.94 * dx, Ts + (Tg - Ts) * (x[i] - CX0 - SH_F) / WALL_IN)
        elif x[i] >= GX0:
            sink(i, 40 * P * dx, Tg)
        elif BLEED["xf"] + 48 <= x[i] < CX0:
            sink(i, uj * dx, room)
    iw = int(np.argmin(abs(x - CX0 - 5)))
    sink(iw, P * math.sqrt(11 * 50 * SH_F / 1000), Ts)
    sink(1, 0.5, room)
    rim = 1 / (1 / (k * math.pi * 0.44 * 0.001 / 0.040) + 1 / (math.pi * 0.42 * math.sqrt(15 * k * 0.002)))
    link(n, n + 1, 12 * 0.1257)
    sink(n + 1, 0.09 * 0.138 / 0.040 + rim, Tg)
    sink(n, 1.0, 60.0)
    T = np.linalg.solve(A, b)
    m = T[:n][(x >= BLEED["xf"] + 48) & (x < CX0)].max()
    return T[iw], T[1], room + uj * (m - room) / (math.pi * BLEED["jacket"] / 1000 * 10)


def manway(s):
    mx, mz, mb = MAN
    y0, y1 = CY - SH, CY + 116.0
    out = lambda y: frame((mx, -y, mz), (0, -1, 0))
    e = lambda q: (0, -1500 - q, 0)
    pc = [out(y1) * Location((355 * math.cos(math.radians(a)), 355 * math.sin(math.radians(a)), 0)) for a in np.arange(9, 369, 18)]
    neck = fuse(tube(mb + 20, mb, y1 - y0), tube(770, mb + 20, 18).moved(XY(y1 - y0 - 18))).moved(out(y0))
    s.add("Manway neck", holes(neck, pc, 17.5, depth=30), mat="A36", explode=e(0), note="610 mm clear, enough for a person with tools.")
    s.add("Manway gasket", tube(672, mb + 2, 3).moved(out(y1)), mat="GRAPHITE", kind="buy", explode=e(500))
    s.add("Manway cover", holes(rod(770, 18).moved(out(y1 + 3)), [q * XY(21) for q in pc], 17.5, depth=30), mat="A36", explode=e(900), cover=True,
          note="Bolted, not latched: hot gas stands behind it. Swings on its hinge arm once the bolts are out.")
    bolts(Tagged(s, "MW", e(700)), 16, [q * XY(21) for q in pc], grip=39)
    s.add("Manway handle", sweep_tube([(-110, 0, 0), (-110, 0, 70), (110, 0, 70), (110, 0, 0)], 16, r=25).moved(out(y1 + 21)), mat="A36", explode=e(900))
    pin = rod(16, 152).moved(frame((470, 76, 33), (0, -1, 0)))
    arm = cut(fuse(box(250, 450, -12, 12, 21, 45), rod(36, 100).moved(frame((470, 50, 33), (0, -1, 0)))), pin)
    s.add("Manway hinge arm", arm.moved(out(y1)), mat="A36", explode=e(900))
    s.add("Manway hinge bracket", [cut(box(450, 490, a, b, CY - y1, 55), pin) for a, b in ((-70, -56), (56, 70))], out(y1), mat="A36", explode=(0, -1500, 0))
    s.add("Manway hinge pin", pin.moved(out(y1)), mat="42CrMo4", explode=e(900))
    depth = y1 - GY                                                        # insulated plug, flush with the liner
    s.add("Manway plug casing", cut(rod(mb - 14, depth).moved(out(GY)), rod(mb - 16, depth).moved(out(GY + 3))), explode=e(700), **HOT, note="Fills the hole in the wall so the cover stays cool. Its side is 1 mm sheet, so little heat creeps along it.")
    s.add("Manway plug filling", rod(mb - 16, depth - 3).moved(out(GY + 3)), mat="CERAMIC", explode=e(700))
    s.add("Manway hole lining", tube(mb + 18, mb + 2, y0 - GY - 8).moved(out(GY + 8)), mat="CERAMIC", kind="buy", explode=(0, -1200, 0), spec="Vacuum formed ceramic fibre, 8 mm", note="Hard fibre ring. No metal crosses the wall here, so no heat creeps out to the shell.")


def drain_and_pins(s):
    dx, dy, dz = DRAIN
    od, idd = OD[2], OD[2] - 2 * WALL["40"][2]
    zc = GZ0
    cup = rev([(dz - 30, 0), (dz - 30, 50), (zc - T_L - 1, 50), (zc - T_L - 1, 47), (dz - 27, 47), (dz - 27, 0)], axis="z").moved(Location((dx, dy, 0)))
    yf = -CY - 170.0
    s.add("Collector drain sump", cut(cup, rod(od, 200).moved(frame((dx, dy - 200, dz), (0, 1, 0)))), explode=(0, 0, -300), **HOT)
    ln = abs(yf - dy) - 48 - flange_len(2) + 6
    pipe_ = cut(tube(od, idd, ln).moved(frame((dx, yf + flange_len(2), dz), (0, 1, 0))), rod(94, 100).moved(Location((dx, dy, dz - 40))))
    s.add("Collector drain pipe", pipe_, explode=(0, -300, 0), **HOT)
    f = frame((dx, yf, dz), (0, -1, 0))
    t = Tagged(s, "CD", (0, -600, 0))
    t.std("FLG-2-150-40-321H", "Weld neck flange NPS 2 Class 150, ASME B16.5", lambda: flange(2), f, mat="321H")
    t.std("GKT-2-150", "Gasket NPS 2 Class 150", lambda: tube(92.1, 64.3, GASKET), f, mat="SPIRAL")
    od_, tk, _, bc, n, hd, *_ = FLANGE[150][2]
    blind = holes(rod(od_, tk + 1.6), circle(n, bc / 2, origin=(0, 0, tk + 1.6), axis=(0, 0, 1), ref=(1, 0, 0), start=45), hd)
    s.add("Collector drain blind flange", blind, f * XY(GASKET), mat="A105", kind="buy", explode=(0, -800, 0), note="Opened only when the engine is stopped, to let wash water and rain out.")
    sd = STUD_FOR_HOLE[hd]
    top, bot = GASKET + tk + 1.6, -(tk + 1.6)
    grip = top - bot
    L_ = math.ceil((grip + 2 * sd + 6) / 5) * 5
    rg = [f * q for q in circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=45)]
    t.std(f"SB-{sd:g}x{L_}", f"Stud bolt {sd:.0f} x {L_}, ASTM A193 B7", lambda: stud(sd, L_), [q * XY((top + bot - L_) / 2) for q in rg], mat="A193")
    af = sd * 1.5 + 3.2
    t.std(f"HN-{sd:g}", f"Heavy hex nut {sd:.0f}, ASTM A194 2H", lambda: cut(_hex(af, sd), rod(sd, sd + 2).moved(XY(-1))), [q * XY(top) for q in rg] + [q * Location((0, 0, bot), (180, 0, 0)) for q in rg], mat="A193")
    zs = yf + CY                                                           # the shell, seen from the flange face
    rad = [f * Location(Plane(origin=(90 * math.cos(q), 90 * math.sin(q), zs + 18), x_dir=(0, 0, 1), z_dir=(math.cos(q), math.sin(q), 0))) for q in np.radians([90, 210, 330])]
    cap = fuse(tube(184, 180, 48 - zs - 2).moved(XY(zs + 2)), tube(184, 40, 2).moved(XY(48)))
    s.add("Heat guard over the drain flange", cut(cap.moved(f), *[rod(7, 12).moved(q * XY(-6)) for q in rad]), mat="304L", explode=(0, -1000, 0), spec="304L, 2 mm, perforated 5 mm at 8 mm", mass=1.5,
          note="The flange behind it gets hot and sits at knee height. Three screws, and the guard lifts off. The holes in the sheet are not drawn.")
    s.add("Guard tab", cut(box(-18, 12, -12, 12, -4, 0), rod(6, 10).moved(XY(-7))), rad, mat="304L", explode=(0, -300, 0), note="Welded to the shell and tapped.")
    bolts(Tagged(s, "HG", (0, -1000, 0)), 6, [q * XY(2) for q in rad], L=12, nut=False, grade="A2-70")
    # locating pins on the baseplate
    zb = L.BASE_TOP
    pin = fuse(box(-60, 60, -60, 60, zb, zb + 12), rod(40, CZ0 - 3 - zb).moved(XY(zb)))
    s.add("Collector locating pin", pin, [Location((x, y, 0)) for x, y, _ in PINS], mat="A572-50", note="Welded to the baseplate. The front pin fixes the box in place; the rear one only keeps it straight.")
    for x, y, sl in PINS:
        h = rod(42, 60).moved(XY(CZ0 - 30)) if not sl else fuse(box(-sl, sl, -21, 21, CZ0 - 30, CZ0 + 30), *[rod(42, 60).moved(Location((q, 0, CZ0 - 30))) for q in (-sl, sl)])
        s.add("Collector locating plate, " + ("slotted" if sl else "round hole"), cut(box(-70, 70, -60, 60, CZ0 - 18, CZ0), h), Location((x, y, 0)), mat="A572-50",
              note="Slot 48 mm longer than the pin, so the box can grow rearward." if sl else "Every heat movement of the box starts from this point.")


# ================================================================ expansion joint
SH_S = 6.0                                            # shell of silencer and stack
NK = 8.0                                              # the neck lining stands 8 mm outside the collector lining and laps over it
NX0, NX1, NY = GX0 - NK, GX1 + NK, GY + NK            # gas side of the neck lining: 5183, 6869, 1069
E_JNT, E_S1, E_S2, E_RED, E_S4, E_DMP = (0, 0, 500), (0, 0, 1100), (0, 0, 2100), (0, 0, 2900), (0, 0, 3400), (0, 0, 4400)
E_BAF = (0, -3600, 1600)


def expansion_joint(s):
    e = E_JNT
    x0, x1, _, y1 = CF_IN
    g = lambda q: (x0 - q, x1 + q, -y1 - q, y1 + q)
    z0, z1 = CZ1, Z_J1
    gk = 3.0
    s.add("Joint gasket", ring(CF_OUT, CF_IN, gk, CBOLT, 18), [XY(z0), XY(z1 - gk)], mat="CERAMIC", kind="buy", explode=e, spec="Ceramic fibre tape, 3 mm")
    fr = holes(fuse(ring(CF_OUT, g(0), 10), ring(g(6), g(0), 72)), [Location((x, y, 10)) for x, y in CBOLT], 17.5)
    s.add("Joint frame", fr, [XY(z0 + gk), Location((0, 0, z1 - gk), (180, 0, 0))], mat="A36", explode=e)
    bolts(Tagged(s, "XJ", e), 16, [Location((x, y, z0 + gk + 10)) for x, y in CBOLT] + [Location((x, y, z1 - gk - 10), (180, 0, 0)) for x, y in CBOLT], L=35, nut=False)
    zc = (z0 + 55.0, z1 - 55.0)
    row = lambda z: [frame((x, sg * (y1 + 22), z), (0, sg, 0)) for x in spread(x0 + 25, x1 - 25, 245) for sg in (-1, 1)] + \
                    [frame((x, y, z), (sg, 0, 0)) for x, sg in ((x0 - 22, -1), (x1 + 22, 1)) for y in spread(-y1 + 25, y1 - 25, 245)]
    s.add("Joint fabric belt", holes(ring(g(12), g(6), z1 - z0 - 60).moved(XY(z0 + 30)), row(zc[0]) + row(zc[1]), 11, depth=18), mat="FABRIC", kind="buy", explode=e,
          spec="Four layers: PTFE gas seal, two glass cloths, stainless mesh", note="Takes up movement between the collector on the baseplate and the stack on its own steel.")
    s.add("Joint clamp bar", holes(ring(g(22), g(12), 40).moved(XY(-20)), row(0), 11, depth=18), [XY(z) for z in zc], mat="A36", explode=e)
    studs(Tagged(s, "XJ", e), 10, row(zc[0]) + row(zc[1]), stick_out=16, embed=0, grade="A193")
    # cushion between belt and lining, and the filling of the neck wall above it
    zb = Z_TOP_IN + 2.0
    s.add("Joint cushion", ring((x0 + 1, x1 - 1, -y1 + 1, y1 - 1), (NX0 - 8, NX1 + 8, -NY - 8, NY + 8), z1 - zb).moved(XY(zb)), mat="CERAMIC", kind="buy", explode=e,
          note="Soft fibre bag. Keeps the belt far cooler than it can stand and gives way when the joint moves.")


# ================================================================ silencer and stack, main sizes
try:
    from ..calc import steelwork as _st               # the support steel is designed in its own module: take its seat positions
    SEATS, Z_SEAT = [tuple(p) for p in _st.STACK_SEATS], float(_st.Z_SEAT)
except Exception:
    SEATS, Z_SEAT = [(x, y) for x in (5350.0, 6650.0) for y in (-1450.0, 1450.0)], 4370.0

Z_LEDGE = Z_SEAT + 170.0                              # underside of the wide casing, 4540
WX, WY = (CX0, 7160.0), 1440.0                        # wide casing (silencer), outside of the shell
TX, TY = (CX0, 7070.0), 1320.0                        # narrow casing (stack)
Z1, Z2, Z3, Z4, Z5 = 6950.0, 9450.0, 9750.0, 12500.0, L.STACK_TOP_Z      # top of: lower and upper silencer, reducer, stack, damper
FW, FT = 65.0, 16.0                                   # section flanges: width outside the shell, thickness
JG = 3.0                                              # section gaskets
inner = lambda X, Y: (X[0] + SH_S + WALL_IN, X[1] - SH_S - WALL_IN, Y - SH_S - WALL_IN)      # gas side of a casing: x0, x1, y
W_IN, T_IN = inner(WX, WY), inner(TX, TY)             # (5187, 6973, 1253) and (5187, 6883, 1133)
Z_HOP = 4900.0                                        # top of the widening lining
BAF = dict(n=5, t=260.0, z0=5050.0, z1=9120.0, tail=300.0, clear=22.0, skin=1.5, frame=3.0, sigma=7000.0)
BAF["pitch"] = 2 * W_IN[2] / BAF["n"]
BAF["gap"] = BAF["pitch"] - BAF["t"]
BAR_X = (5480.0, 6680.0)                              # baffle support bars
PORT_Z = 11000.0
PORT_Y = [-T_IN[2] + 2 * T_IN[2] * (i + 0.5) / 4 for i in range(4)]


def flange_bolts(X, Y):
    o = 33.0
    return around(X[0] - o, X[1] + o, -Y - o, Y + o, 240)


def casing(s, nm, X, Y, z0, z1, ex, belts, open_back=()):
    """Four shell plates of a stack section and the belts round them."""
    kw = dict(mat="A36", cover=True)
    x0, x1 = X
    out = 1500
    s.add(f"{nm}, front plate", box(x0, x0 + SH_S, -Y, Y, z0, z1), explode=(ex[0] - out, 0, ex[2]), **kw)
    s.add(f"{nm}, back plate", prism(rpts(-Y, Y, z0, z1), SH_S, open_back).moved(YZ(x1 - SH_S)), explode=(ex[0] + out, 0, ex[2]), **kw)
    side = box(x0 + SH_S, x1 - SH_S, 0, SH_S, z0, z1)
    s.add(f"{nm}, left plate", side.moved(Location((0, -Y, 0))), explode=(0, -out, ex[2]), **kw)
    s.add(f"{nm}, right plate", side.moved(Location((0, Y - SH_S, 0))), explode=(0, out, ex[2]), **kw)
    s.add(f"{nm}, belt HSS 75 x 50 x 4", belt(X, Y), [XY(z) for z in belts], mat="A500C", explode=ex, note="Hollow section belt. Holds the flat walls against gas pressure and wind.")


def belt(X, Y):
    """Rectangular hollow section bent round a casing, mitred corners, 75 deep and 50 high, centred on z = 0."""
    x0, x1 = X
    o, i = (x0 - 75, x1 + 75, -Y - 75, Y + 75), (x0, x1, -Y, Y)
    a = ring(o, i, 50).moved(XY(-25))
    return cut(a, ring((o[0] + 4, o[1] - 4, o[2] + 4, o[3] - 4), (i[0] - 4, i[1] + 4, i[2] - 4, i[3] + 4), 42).moved(XY(-21)))


def lifting_lugs(s):
    """Four plates on the side walls of every section, midway between flange bolts and either side of the centre of gravity."""
    def four(nm, xs, y, z, h, ex, note="", u=120.0):
        s.add(f"Lifting plate, {nm}", lug_plate(h, u=u), [on_side(x, sg, y, z) for x in xs for sg in (-1, 1)], mat="A572-50", explode=ex, note=note)
    def mid(pts, *k):
        xs = sorted({round(p[0], 3) for p in pts})
        return [(xs[i] + xs[i + 1]) / 2 for i in k]
    why = "Runs from the top belt to the flange, so the pull goes into both and not into the thin wall. The eye stands clear of the flange and the sling hangs straight."
    four("collector", mid([p for p in CBOLT if abs(p[1]) > CY], 1, 7), CY, 3110.0, CZ1 - T_FL - 3110.0, E_COL, why + " Two of the four can carry the box with its diffuser.", u=155.0)
    side = lambda X, Y: [p for p in flange_bolts(X, Y) if abs(p[1]) > Y]
    four("lower silencer", mid(side(WX, WY), 2, 7), WY, 6425.0, Z1 - FT - 6425.0, E_S1, why)
    four("upper silencer", mid(side(WX, WY), 2, 7), WY, 8925.0, Z2 - FT - 8925.0, E_S2, why)
    four("stack section", mid(side(TX, TY), 2, 6), TY, 11975.0, Z4 - FT - 11975.0, E_S4, why)
    four("damper section", mid(side(TX, TY), 2, 6), TY, Z4 + JG + FT, Z5 - 6 - Z4 - JG - FT, E_DMP, "Runs from the flange to the rim plate. The eye stands clear of the rim.")


def touch_guards(s):
    """Bolted guards over everything above 65 C that a person can reach."""
    perf = "304L, 2 mm, 5 mm holes at 8 mm, 35 % open"
    x, zb = CX1 + 105.0, (1065.0, 1985.0, 2545.0, 3105.0)                    # outside of the face bars on the back wall
    ys, e = (-672.0, 0.0, 672.0), (900, 0, 0)
    pts = [(q, z) for q in (-300.0, 300.0) for z in zb]
    p = holes(box(0, 2, -334, 334, 805, 3120), [frame((2, y, z), (1, 0, 0)) for y, z in pts], 7, depth=4)
    s.add("Heat guard, back wall", p, [Location((x, y, 0)) for y in ys], mat="304L", spec=perf, mass=p.volume * 7.9e-6 * 0.65, explode=e, note="Stands 105 mm off the wall, over the warm spots where the deflector posts are welded on. The holes are not drawn.")
    studs(Tagged(s, "GD", e), 6, [frame((x + 2, y + q, z), (1, 0, 0)) for y in ys for q, z in pts], stick_out=2, embed=0, grade="A2-70")
    # box over the sampling ports and thermocouples, between two belts of the stack
    xb, xf, z0, z1, w, e = TX[1] + 75.0, TX[1] + 205.0, 10747.0, 11373.0, 1010.0, (1300, 0, E_S4[2])
    fr = fuse(*[box(xb, xf, -w, w, *sorted((z, z + d))) for z, d in ((z0, 2), (z1, -2))], *[box(TX[1] + 1, xf, *sorted((sg * w, sg * (w - 2))), z0, z1) for sg in (-1, 1)],
              *[box(xb, xb + 2, -w, w, a, b) for a, b in ((z0 - 45, z0 + 2), (z1 - 2, z1 + 45))], *[box(xf - 2, xf, -w, w, a, b) for a, b in ((z0, z0 + 25), (z1 - 25, z1))])
    st = [(y, z) for y in (-900.0, -300.0, 300.0, 900.0) for z in (z0 - 27, z1 + 27)]
    fp = [(y, z) for y in (-970.0, -55.0, 45.0, 960.0) for z in (z0 + 13, z1 - 13)]
    fr = holes(fr, [frame((xb + 2, y, z), (1, 0, 0)) for y, z in st] + [frame((xf, y, z), (1, 0, 0)) for y, z in fp], 7, depth=4)
    s.add("Heat guard box over the sampling ports", fr, mat="304L", spec=perf, mass=fr.volume * 7.9e-6 * 0.65, explode=e)
    studs(Tagged(s, "GD", e), 6, [frame((xb + 2, y, z), (1, 0, 0)) for y, z in st], stick_out=2, embed=0, grade="A2-70")
    d = holes(box(xf, xf + 2, 5, w, z0, z1), [frame((xf + 2, y, z), (1, 0, 0)) for y, z in fp if y > 0], 7, depth=4)
    e = (1700, 0, E_S4[2])
    s.add("Heat guard panel over the sampling ports", d, [Location(), Location((0, -w - 5, 0))], mat="304L", spec=perf, mass=d.volume * 7.9e-6 * 0.65, explode=e, note="Taken off for emission tests. The port flanges behind it are hot.")
    bolts(Tagged(s, "GD", e), 6, [frame((xf + 2, y, z), (1, 0, 0)) for y, z in fp], grip=4, grade="A2-70")
    # the one baffle bracket near the exhaust landing
    e, q, y = (0, 2100, E_S1[2]), BAR_X[1], WY + 80.0
    pt = [(a, b) for a in (-140.0, 140.0) for b in (4690.0, 5010.0)]
    g = holes(box(-160, 160, 0, 2, 4650, 5050), [frame((a, 2, b), (0, 1, 0)) for a, b in pt], 9, depth=4)
    s.add("Heat guard, baffle bracket", g, Location((q, y, 0)), mat="304L", spec=perf, mass=1.3, explode=e, note="The wall behind it is warm where the baffles are carried, and the exhaust landing is only 1 m away.")
    s.add("Heat guard spacer", tube(14, 9, 80), [frame((q + a, WY, b), (0, 1, 0)) for a, b in pt], mat="304L", explode=e)
    studs(Tagged(s, "GD", e), 8, [frame((q + a, y + 2, b), (0, 1, 0)) for a, b in pt], stick_out=82, embed=0, grade="A2-70")


def section_flanges(s):
    """Bar flanges and gaskets of the bolted joints between stack sections. The narrow end of the reducer has its own, because its plates slope outward below it."""
    for X, Y, nm, zf, zg, ex in ((WX, WY, "wide", (Z1 - FT, Z1 + JG, Z2 - FT, Z2 + JG), (Z1, Z2), E_S2), (TX, TY, "narrow", (Z3 + JG, Z4 - FT, Z4 + JG), (Z3, Z4), E_S4)):
        o, pts = (X[0] - FW, X[1] + FW, -Y - FW, Y + FW), flange_bolts(X, Y)
        s.add(f"Section flange, {nm}", ring(o, (*X, -Y, Y), FT, pts, 17.5), [XY(z) for z in zf], mat="A36", explode=ex)
        s.add(f"Section gasket, {nm}", ring((X[0] - 22, X[1] + 22, -Y - 22, Y + 22), (*X, -Y, Y), JG), [XY(z) for z in zg], mat="CERAMIC", kind="buy", explode=ex, spec="Ceramic fibre tape, 22 x 3 mm", note="Laid inside the bolts.")
        bolts(Tagged(s, f"F{nm[0].upper()}", ex), 16, [Location((x, y, z + JG + FT)) for z in zg for x, y in pts], grip=2 * FT + JG)


def four_walls(s, nm, X, Y, z0, z1, lz0, lz1, ncf, ncs, nr, ex, tag, mat="409", open_front=(), open_back=(), open_side=(), minus_side=()):
    """Line the four walls of a casing between heights z0 and z1 (filling) and lz0 and lz1 (liner)."""
    gx0, gx1, gy = inner(X, Y)
    d, g = T_W + T_C, 5.0
    yi, xi0, xi1 = Y - SH_S, X[0] + SH_S, X[1] - SH_S
    out = 1200
    front, back = wall_at("front", xi0, 0), wall_at("back", xi1, 0)
    ins, lin = (-yi, yi, z0, z1), (-gy + g, gy - g, lz0, lz1)
    kw = dict(mat=mat, tag=tag)
    lined_wall(s, f"{nm} front wall", front, ins, lin, ncf, nr, ex=(-out, 0, ex[2]), open_=open_front, **kw)
    lined_wall(s, f"{nm} back wall", back, ins, lin, ncf, nr, ex=(out, 0, ex[2]), open_=open_back, **kw)
    for side, sg in (("left", -1), ("right", 1)):
        m = (lambda q: (-q[1], -q[0])) if sg < 0 else (lambda q: q)
        a, b = m((xi0 + d, xi1 - d))
        c0, c1 = m((gx0 + g, gx1 - g))
        op = [("r", *m((o[1], o[2])), o[3], o[4]) if o[0] == "r" else ("c", -o[1] if sg < 0 else o[1], *o[2:]) for o in open_side]
        lined_wall(s, f"{nm} {side} wall", wall_at(side, yi, 0), (a, b, z0, z1), (c0, c1, lz0, lz1), ncs, nr, ex=(0, sg * out, ex[2]), open_=op, minus=minus_side, **kw)
    corner_angles(s, nm, (gx0, gx1, -gy, gy), lz0 + 60, lz1 - 60, mat, ex)


def silencer_lower(s):
    """Neck above the expansion joint, the ledge the stack stands on, and the lower half of the silencer casing."""
    e = E_S1
    x0, x1 = CX0, CX1
    zn = Z_J1 + T_FL
    kw = dict(mat="A36", cover=True)
    y = CY
    # ---------------- shell
    casing(s, "Lower silencer casing", WX, WY, Z_LEDGE + 10, Z1, e, [5200.0, 5800.0, 6400.0])
    s.add("Neck, front plate", box(x0, x0 + SH_S, -y, y, zn, Z_LEDGE), explode=e, **kw)
    s.add("Neck, back plate", box(x1 - SH_S, x1, -y, y, zn, Z_LEDGE), explode=(1200, 0, e[2]), **kw)
    side = box(x0 + SH_S, x1 - SH_S, 0, SH_S, zn, Z_LEDGE)
    s.add("Neck, left plate", side.moved(Location((0, -y, 0))), explode=(0, -1200, e[2]), **kw)
    s.add("Neck, right plate", side.moved(Location((0, y - SH_S, 0))), explode=(0, 1200, e[2]), **kw)
    led = prism([(x0, -WY), (WX[1], -WY), (WX[1], WY), (x0, WY)], 10, [("r", x0 + SH_S, x1 - SH_S, -y + SH_S, y - SH_S)]).moved(XY(Z_LEDGE))
    s.add("Casing ledge plate", led, mat="A36", explode=e, note="The whole stack stands on this plate and its four feet.")
    # ---------------- feet
    feet(s)
    # ---------------- lining of the neck and the widening piece
    zf = Z_J1
    nx = (x0 + SH_S, x1 - SH_S, -y + SH_S, y - SH_S)
    zl = CZ1 + 70.0                                                         # starts 30 mm below the top of the collector lining
    zh = Z_LEDGE + 20.0
    neck_in = (NX0, NX1, -NY, NY)
    wide_in = (W_IN[0], W_IN[1], -W_IN[2], W_IN[2])
    off = T_L
    ns = [(q, zz) for q in spread(x0 + 420, x1 - 420, 600) for zz in (4080.0, 4420.0)]
    neck_pins = [frame((q, sg * (y - SH_S), zz), (0, -sg, 0)) for q, zz in ns for sg in (-1, 1)]
    neck_pins += [frame((xx, q, zz), (sg, 0, 0)) for xx, sg in ((x0 + SH_S, 1), (x1 - SH_S, -1)) for q in (-800.0, 0.0, 800.0) for zz in (4080.0, 4420.0)]
    nl = holes(ring((NX0 - off, NX1 + off, -NY - off, NY + off), neck_in, zh - 8 - zl).moved(XY(zl)), [q * XY(190) for q in neck_pins], 18, depth=40)
    s.add("Neck lining", nl, mat="321H", cover=True, explode=e, note="Laps over the collector lining, so the two can slide past each other as they heat.")
    # studs square to the sloping lining, from the casing walls
    zm = (zh + Z_HOP) / 2
    wp = {}
    for ax_, near, far, wall in (("y", NY, W_IN[2], WY - SH_S), ("b", NX1, W_IN[1], WX[1] - SH_S), ("f", -NX0, -W_IN[0], -(WX[0] + SH_S))):
        k = (far - near) / (Z_HOP - zh)
        f_ = math.hypot(1, k)
        u = (near + far) / 2                                                 # gas side of the lining at half height
        reach = round((wall - u) * f_, 1)
        z_w = zm - (wall - u) * k
        if ax_ == "y":
            wp["WS"] = (reach, [frame((x, sg * wall, z_w), (0, -sg, k)) for x in (5250.0, 5780.0, 6310.0, 6840.0) for sg in (-1, 1)])
        else:
            sg = 1 if ax_ == "b" else -1
            wp["WB" if sg > 0 else "WF"] = (reach, [frame((sg * wall, y_, z_w), (-sg, 0, k)) for y_ in (-800.0, 0.0, 800.0)])
    wrod = [rod(STUD, r + 30).moved(q * XY(-6)) for r, lst in wp.values() for q in lst]
    whol = [rod(18, 40).moved(q * XY(r - 20)) for r, lst in wp.values() for q in lst]
    for tag, (r, lst) in wp.items():                                        # each stud stands 3.5 mm off the wall on its weld, because it leaves at an angle
        pins_on(s, [q * XY(3.5) for q in lst], tag, e, reach=round(r - 3.2, 1))
    s.add("Widening lining", cut(taper_shell(neck_in, wide_in, zh, Z_HOP, 0, T_L, axis="z"), *whol), mat="321H", cover=True, explode=e, note="Spreads the gas over the full width of the silencer.")
    sq = [box(-STUD / 2, STUD / 2, -STUD / 2, STUD / 2, -2, 200).moved(q) for q in neck_pins]
    box_n = box(nx[0], nx[1], nx[2], nx[3], zf, Z_LEDGE + 10)
    core = lambda q, a, b: box(NX0 - q, NX1 + q, -NY - q, NY + q, a, b)
    inn = 5.0
    s.add("Neck filling, mineral wool", cut(box_n, core(T_C + inn, zf - 1, Z_LEDGE + 30), ring((x0 - 9, x1 + 9, -y - 9, y + 9), CF_IN, T_FL).moved(XY(zf)), *sq), mat="WOOL", cover=True, explode=e)
    s.add("Neck filling, ceramic fibre", cut(box(NX0 - T_C - inn, NX1 + T_C + inn, -NY - T_C - inn, NY + T_C + inn, zf, Z_LEDGE + 10), core(inn, zf - 1, Z_LEDGE + 30), *sq), mat="CERAMIC", cover=True, explode=e)
    ns_ = 2 * len(ns)
    pins_on(s, neck_pins[:ns_], "NS", e, reach=y - SH_S - NY)
    pins_on(s, neck_pins[ns_:], "NK", e, reach=NX0 - x0 - SH_S)
    wi = (WX[0] + SH_S, WX[1] - SH_S, -WY + SH_S, WY - SH_S)
    zc0 = Z_LEDGE + 10
    h0, h1 = neck_in, wide_in
    ext = taper(*grow(h0, h1, Z_HOP - zh, inn), zh, Z_HOP, "z")
    brk = [q for q in bracket_solids()]
    low = box(NX0 - inn, NX1 + inn, -NY - inn, NY + inn, zc0 - 1, zh + 0.01)
    s.add("Widening piece filling", cut(box(wi[0], wi[1], wi[2], wi[3], zc0, Z_HOP), ext, low, *brk, *pad_pockets(), *wrod), mat="CERAMIC", cover=True, explode=e, note="Fibre fills the corner between the cool square shell and the sloping hot lining.")
    # ---------------- straight walls above
    op = [("r", q - 48, q + 48, Z_HOP - 20, Z_HOP + 155) for q in BAR_X]
    four_walls(s, "Lower silencer", WX, WY, Z_HOP, Z1 + JG, Z_HOP + 10, Z1 - 10, 3, 2, 2, e, "S1", open_side=op)
    supports(s)


def feet(s):
    """Four feet on the seats of the support steel. One is fixed, the others have slots along their growth."""
    e = E_S1
    h = Z_LEDGE - Z_SEAT
    hw = 115.0
    names = {0: "fixed", 1: "slotted across", 2: "slotted along", 3: "slotted both ways"}
    xs, ys = sorted({p[0] for p in SEATS}), sorted({p[1] for p in SEATS})
    for x, y in SEATS:
        k = (1 if y == ys[1] else 0) + (2 if x == xs[1] else 0)
        sx, sy = (9.0 if k & 2 else 0.0), (9.0 if k & 1 else 0.0)
        p = box(-hw, hw, -hw, hw, 0, 20)
        tools = []
        for u in (-70, 70):
            for v in (-70, 70):
                tools.append(fuse(*[rod(22, 40).moved(Location((u + a, v + b, -10))) for a in {-sx, sx} for b in {-sy, sy}], *( [box(u - sx, u + sx, v - 11, v + 11, -10, 30)] if sx else []),
                                  *([box(u - 11, u + 11, v - sy, v + sy, -10, 30)] if sy else [])))
        s.add(f"Stack foot plate, {names[k]}", cut(p, *tools), Location((x, y, Z_SEAT)), mat="A572-50", explode=e)
    sg = lambda y: 1 if y > 0 else -1
    s.add("Stack foot web", box(-hw, hw, -8, 8, 20, h), [Location((x, sg(y) * (WY - 8), Z_SEAT)) for x, y in SEATS], mat="A572-50", explode=e, note="Stands directly below the casing wall, so the weight goes straight down.")
    rib = box(-6, 6, 0, 100, 20, h)
    s.add("Stack foot rib", rib, [Location((x, sg(y) * (WY - 8) + d, Z_SEAT), (0, 0, 0 if d > 0 else 180)) for x, y in SEATS for d in (8, -8)], mat="A572-50", explode=e)
    grip = 20.0 + 20.0 + 14.6
    at = [Location((x + u, y + v, Z_SEAT + 20)) for x, y in SEATS for u in (-70, 70) for v in (-70, 70)]
    bolts(Tagged(s, "SF", e), 20, at, grip=grip, grade="8.8")
    # uprights on the casing wall above each foot
    flats(s, "Casing upright at a baffle bracket", 60, 10, [((BAR_X[0], sg * (WY + 30), Z_LEDGE + 10), (BAR_X[0], sg * (WY + 30), 5175.0)) for sg in (-1, 1)], up=(0, 1, 0), mat="A572-50", explode=e)
    flats(s, "Casing upright above a foot", 75, 12, [((x, sg(y) * (WY + 37.5), Z_LEDGE + 10), (x, sg(y) * (WY + 37.5), 5175.0)) for x, y in SEATS], up=(0, 1, 0), mat="A572-50", explode=e)


PAD = (60.0, 60.0, 20.0)                              # heat barrier pad under each bar end: along X, along Y, thickness
PAD_Y = 1305.0                                        # its middle
BAR_END = 1330.0                                      # half length of the cold bar


def bracket_solids():
    """Shelf brackets inside the side walls that carry the hot baffle bars: (plate, web) at both ends of each bar."""
    out = []
    y0, z = WY - SH_S, Z_HOP + 4 - PAD[2]
    for q in BAR_X:
        for sg in (-1, 1):
            a, b = sorted((sg * y0, sg * (y0 - 165)))
            out.append(box(q - 40, q + 40, a, b, z - 12, z))
            w = prism([(y0, z - 12), (y0 - 165, z - 12), (y0 - 165, z - 29), (y0, z - 164)], 10).moved(YZ(q - 5))
            out.append(w if sg > 0 else w.mirror(Plane.XZ))
    return out


def pad_pockets():
    """Room for the pads in the filling below the bars."""
    a, b, t = PAD[0] / 2 + 0.5, PAD[1] / 2 + 0.5, PAD[2]
    return [box(q - a, q + a, sg * PAD_Y - b, sg * PAD_Y + b, Z_HOP + 3.5 - t, Z_HOP + 11) for q in BAR_X for sg in (-1, 1)]


def supports(s):
    """Bars and brackets that carry the baffles."""
    e = E_S1
    br = bracket_solids()
    for nm, lst in (("shelf", br[0::2]), ("web", br[1::2])):
        s.add(f"Baffle bar bracket, {nm}", lst[0], [Location((q - BAR_X[0], 0, 0)) for q in BAR_X], explode=e, **HOT, note="Welded to the cool shell and buried in the fibre.")
        s.add(f"Baffle bar bracket, {nm}, right", lst[1], [Location((q - BAR_X[0], 0, 0)) for q in BAR_X], explode=e, **HOT)
    ln = BAR_END
    ends = [Location((q, sg * PAD_Y, Z_HOP + 4)) for q in BAR_X for sg in (-1, 1)]
    a, b, t = PAD
    s.add("Heat barrier pad", box(-a / 2, a / 2, -b / 2, b / 2, -t, 0), ends, mat="CERAMIC", kind="buy", mass=a * b * t * 1.0e-6, explode=e, spec="Calcium silicate board, about 1000 kg/m3, crushes at 20 MPa",
          note="Stops the heat of the bar on its way to the shell. Steel on steel here would scorch the paint outside.")
    s.add("Bar saddle", fuse(box(-a / 2, a / 2, -b / 2, b / 2, 0, 6), *[box(*sorted((sg * 11.5, sg * 16.5)), -b / 2, b / 2, 6, 50) for sg in (-1, 1)]), ends, explode=e, **HOT, note="Keeps the bar upright and lets it slide endways.")
    zb0, zb1, th = Z_HOP + 10, BAF["z0"], 40.0
    pts = [(-ln, zb0), (ln, zb0), (ln, zb1)]
    hw = BAF["t"] / 2 + 1.5
    ys = baffle_y()[::-1]
    for y in ys:
        pts += [(y + hw + 6, zb1), (y + hw + 6, zb1 + th), (y + hw, zb1 + th), (y + hw, zb1), (y - hw, zb1), (y - hw, zb1 + th), (y - hw - 6, zb1 + th), (y - hw - 6, zb1)]
    pts += [(-ln, zb1)]
    s.add("Baffle support bar", prism(pts, 20).moved(YZ(-10)), [Location((q, 0, 0)) for q in BAR_X], explode=(0, 0, e[2] - 300), **HOT,
          note="Stands on edge so it hardly blocks the gas. The teeth hold the baffles apart. Its ends rest loose on brackets and can grow 12 mm each way.")
    # loose fibre stuffed round the bar ends after they are in place
    q, (a, b) = BAR_X[0], (W_IN[2] + T_L + T_S, WY - SH_S)
    pk = cut(box(q - 47.5, q + 47.5, a, b, Z_HOP + 0.5, Z_HOP + 154.5), box(q - 10.5, q + 10.5, a - 1, ln + 14, zb0 - 1, zb1 + 1), pad_pockets()[1], box(q - 17, q + 17, PAD_Y - 30.5, PAD_Y + 30.5, Z_HOP + 9, Z_HOP + 54.5))
    for sg, nm in ((1, "right"), (-1, "left")):
        s.add(f"Loose fibre round the bar ends, {nm}", pk if sg > 0 else pk.mirror(Plane.XZ), [Location((v - q, 0, 0)) for v in BAR_X], mat="CERAMIC", cover=True, explode=(0, sg * 1200, e[2]),
              note="Pushed in by hand once the bar lies in place. Without it the slot would let heat straight through to the shell.")


def baffle_y():
    return [(k - (BAF["n"] - 1) / 2) * BAF["pitch"] for k in range(BAF["n"])]


def baffles(s):
    """Five hanging baffles, each in two halves, with a rounded nose below and a tapered tail above."""
    b = BAF
    e = E_BAF
    ys = baffle_y()
    x0, x1 = W_IN[0] + b["clear"], W_IN[1] - b["clear"]
    t, fr, sk = b["t"] / 2, b["frame"], b["skin"]
    c = t - sk
    zm = (b["z0"] + b["z1"]) / 2
    h = zm - 1.5 - b["z0"]
    cells_x, cells_z = 2, 2
    cw, ch = (x1 - x0 - fr * (cells_x + 1)) / cells_x, (h - fr * (cells_z + 1)) / cells_z
    cc = [(x0 + fr + i * (cw + fr), fr + j * (ch + fr)) for i in range(cells_x) for j in range(cells_z)]
    frame_ = cut(box(x0, x1, -c, c, 0, h), *[box(a, a + cw, -c - 1, c + 1, z, z + ch) for a, z in cc])
    half = [b["z0"], zm + 1.5]
    at = [Location((0, y, z)) for y in ys for z in half]
    perf = "409 stainless, 1.5 mm, 5 mm holes at 8 mm, 35 % open"
    s.add("Exhaust baffle frame", frame_, at, mat="409", explode=e, note="Hangs free of the walls and can grow 25 mm upward.")
    s.add("Exhaust baffle filling", box(0, cw, -c, c, 0, ch), [q * Location((a, 0, z)) for q in at for a, z in cc], mat="WOOL", explode=e, spec="Basalt wool, 80 kg/m3, in stainless mesh and glass cloth", mass=cw * ch * 2 * c * 80e-9,
          note="Coarse fibre: fine wool would be too dense for hot, thin gas to move in.")
    s.add("Exhaust baffle face sheet", box(x0, x1, c, c + sk, 0, h), at + [q * Location((0, -2 * c - sk, 0)) for q in at], mat="409", explode=e, spec=perf, mass=(x1 - x0) * h * sk * 0.65 * 7.7e-6, note="Perforated 5 mm at 8 mm pitch. The holes are not drawn.")
    slots = [box(q - 13, q + 13, -t - 1, t + 1, -t - 1, 1) for q in BAR_X]
    arc = [(t * math.cos(a), -t * math.sin(a)) for a in np.linspace(0, math.pi, 17)]
    arc_i = [((t - 2) * math.cos(a), -(t - 2) * math.sin(a)) for a in np.linspace(0, math.pi, 17)]
    nose = prism(arc + arc_i[::-1], x1 - x0).moved(Location(Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    s.add("Exhaust baffle nose", cut(nose, *slots), [Location((0, y, b["z0"])) for y in ys], mat="409", explode=e, note="Rounded so the gas enters the gaps without breaking away.")
    tl, w = b["tail"], 22.0
    ts = [box(q - 9, q + 9, -t - 1, t + 1, -1, 86) for q in BAR_X]
    tail = strip([(t, 0), (w, tl), (-w, tl), (-t, 0)], 2.0, x1 - x0).moved(YZ(x0))
    lift = [(BAR_X[0] + BAR_X[1]) / 2 + q for q in (-300.0, 300.0)]
    ts += [box(q - 31, q + 31, -9, 9, tl - 6, tl + 6) for q in lift]
    s.add("Exhaust baffle lifting eye", cut(box(-30, 30, -8, 8, 0, tl + 45), rod(32, 20).moved(frame((0, 10, tl + 20), (0, -1, 0)))), [Location((q, y, b["z1"])) for q in lift for y in ys], mat="409", explode=e,
          note="Welded to the frame. The baffles are lowered in from above once both silencer sections stand, and come out the same way.")
    s.add("Exhaust baffle tail", cut(tail, *ts, box(x0 - 1, x1 + 1, -t - 5, t + 5, -20, 0)), [Location((0, y, b["z1"])) for y in ys], mat="409", explode=e, note="Long taper that wins back most of the speed pressure.")
    # comb that keeps the tops apart
    gy = W_IN[2] - 12.0
    zt, hw = b["z1"], t + 1.5
    pts = [(-gy, zt), (-gy, zt + 80), (gy, zt + 80), (gy, zt)]
    for y in ys[::-1]:
        pts += [(y + hw + 6, zt), (y + hw + 6, zt - 40), (y + hw, zt - 40), (y + hw, zt), (y - hw, zt), (y - hw, zt - 40), (y - hw - 6, zt - 40), (y - hw - 6, zt)]
    s.add("Baffle spacer comb", prism(pts, 12).moved(YZ(-6)), [Location((q, 0, 0)) for q in BAR_X], mat="409", explode=(0, 0, E_S2[2] + 900), note="Rests on the baffles and rises with them. Keeps the gaps equal.")


def silencer_upper(s):
    e = E_S2
    z0 = Z1 + JG
    casing(s, "Upper silencer casing", WX, WY, z0, Z2, e, [7600.0, 8250.0, 8900.0])
    four_walls(s, "Upper silencer", WX, WY, z0, Z2 + JG, z0 + 10, Z2 - 10, 3, 2, 3, e, "S2")
    lap_strip(s, W_IN, Z1, e, above=48.0)


def reducer(s):
    """Short tapered section between the silencer and the narrower stack."""
    e = E_RED
    z0, z1 = Z2 + JG, Z3
    r0, r1 = (*WX, -WY, WY), (*TX, -TY, TY)
    s.add("Reducer casing", _taper_in(r0, r1, z0, z1, 0, SH_S, level=False), mat="A36", cover=True, explode=e, note="The stack is narrower than the silencer, which speeds the gas up to 36 m/s so the plume rises clear of the site. Travels bolted to the stack section.")
    cone = taper(r0, r1, z0, z1, "z")
    X, Y = TX, TY                                                             # the inside edge follows the sloping plates
    o, i = (X[0] - FW, X[1] + FW, -Y - FW, Y + FW), (X[0] + 9, X[1] - 9, -Y + 9, Y - 9)
    s.add("Reducer flange, narrow end", cut(holes(ring(o, i, FT), [Location((*p, FT)) for p in flange_bolts(X, Y)], 17.5).moved(XY(z1 - FT)), cone), mat="A36", explode=e)
    wool = _taper_in(r0, r1, z0, z1 + JG, SH_S + 0.6, T_W - 0.6, z_ref=z1)   # the sloping plates measure 6.5 mm level
    cer = _taper_in(r0, r1, z0, z1 + JG, SH_S + T_W, T_C, z_ref=z1)
    ln = _taper_in(r0, r1, z0 + 12, z1 - 12, SH_S + WALL_IN - T_L, T_L, z_ref=z1, z_base=z0)
    # studs stand square to each wall, so on the sloping walls the filling they cross is a little thinner
    zc, ky, kx = (z0 + z1) / 2, (WY - TY) / (z1 - z0), (WX[1] - TX[1]) / (z1 - z0)
    fy, fx = math.hypot(1, ky), math.hypot(1, kx)
    ps = [frame((x, sg * ((WY + TY) / 2 - SH_S * fy - 0.1), zc), (0, -sg, -ky)) for x in spread(5400.0, 6700.0, 450) for sg in (-1, 1)]
    pf = [frame((WX[0] + SH_S, y, zc), (1, 0, 0)) for y in (-850.0, 0.0, 850.0)]
    pb = [frame(((WX[1] + TX[1]) / 2 - SH_S * fx - 0.1, y, zc), (-1, 0, -kx)) for y in (-850.0, 0.0, 850.0)]
    pins = ps + pf + pb
    sq = [box(-STUD / 2, STUD / 2, -STUD / 2, STUD / 2, -8, T_W + T_C + 2).moved(q) for q in pins]
    s.add("Reducer filling, mineral wool", cut(wool, *sq), mat="WOOL", cover=True, explode=e)
    s.add("Reducer filling, ceramic fibre", cut(cer, *sq), mat="CERAMIC", cover=True, explode=e)
    s.add("Reducer lining", holes(ln, [q * XY(WALL_IN + 6) for q in pins], 20, depth=36), mat="409", cover=True, explode=e)
    pins_on(s, pf, "RF", e)
    pins_on(s, pb, "RB", e, reach=round((SH_S + WALL_IN) / fx - SH_S, 0) + 1)
    pins_on(s, ps, "RS", e, reach=round((SH_S + WALL_IN) / fy - SH_S, 0) + 1)
    lap_strip(s, W_IN, Z2, e)
    lap_strip(s, T_IN, Z3, e, below=8.0)


def _taper_in(r0, r1, z0, z1, off, t, z_ref=None, z_base=None, level=True):
    """Tapered wall whose outer face lies off inside the taper from r0 (at the section's bottom) to r1 (at its top).
    level: off and t are measured level, so the lining meets the straight walls below and above without a step."""
    a, b = Z2 + JG if z_base is None else z_base, z_ref or z1
    ln = b - a
    at = lambda q, z: tuple(p + (r - p) * (z - a) / ln for p, r in zip(*q))
    ins = lambda q: tuple(tuple(v + sg * q for v, sg in zip(r, (1, -1, 1, -1))) for r in (r0, r1))
    o, i = (ins(off), ins(off + t)) if level else (grow(r0, r1, ln, -off), grow(r0, r1, ln, -(off + t)))
    pad = 20.0
    return cut(taper(at(o, z0), at(o, z1), z0, z1, "z"), taper(at(i, z0 - pad), at(i, z1 + pad), z0 - pad, z1 + pad, "z"))


def lap_strip(s, g, z, ex, mat="409", below=48.0, above=8.0):
    """Strip on the gas side over the joint between two sections. g: gas side (x0, x1, y)."""
    x0, x1, y = g
    if below < above:                                                       # the wall below slopes: the strip hangs from the section above
        below, above = above, 48.0
    s.add("Section joint cover strip", ring((x0, x1, -y, y), (x0 + 2, x1 - 2, -y + 2, y - 2), below + above).moved(XY(z - below)), mat=mat, cover=True, explode=ex, note="Covers the gap where the linings of two sections meet. Fixed below, free to slide above.")




# ================================================================ stack and closure damper
DMP = dict(n=6, z=12750.0, shaft=50.0, thick=32.0)
DMP["pitch"] = 2 * T_IN[2] / DMP["n"]


def stack(s):
    """Straight stack section with the emission sampling ports, thermowells and lifting lugs."""
    e = E_S4
    z0 = Z3 + JG
    od = OD[4]
    casing(s, "Stack casing", TX, TY, z0, Z4, e, [10080.0, 10720.0, 11400.0, 11950.0], open_back=[("c", y, PORT_Z, od) for y in PORT_Y] + [("c", y, TW_Z, 27) for y in TW_Y])
    op = [("c", -y, PORT_Z, od + 12, 70) for y in PORT_Y] + [("c", -y, TW_Z, 34, 40) for y in TW_Y]
    four_walls(s, "Stack", TX, TY, z0, Z4 + JG, z0 + 10, Z4 - 10, 3, 2, 3, e, "S4", open_back=op)
    # sampling ports: probes go in from the platform at Z 10500
    xs = TX[1]
    x_in, x_f = T_IN[1], xs + 60.0 + flange_len(4)
    fl = flange_len(4)
    wall = WALL["10S"][4]
    ee = (700, 0, e[2])
    at = [frame((x_f, y, PORT_Z), (1, 0, 0)) for y in PORT_Y]
    ln = x_f - fl - x_in + 5
    s.add("Sampling port pipe NPS 4", tube(od, od - 2 * wall, ln).moved(XY(-fl - ln)), at, mat="321H", explode=ee, note="Four ports side by side, so a probe can reach the middle of sixteen equal areas of the stack.")
    t = Tagged(s, "SP", ee)
    t.std("FLG-4-150-10S-F316L", "Weld neck flange NPS 4 Class 150, ASME B16.5", lambda: flange(4, 150, "10S"), at, mat="F316L")
    t.std("GKT-4-150", "Gasket NPS 4 Class 150", lambda: tube(157.2, od + 4, GASKET), at, mat="SPIRAL")
    od_, tk, _, bc, n, hd, *_ = FLANGE[150][4]
    ring_ = circle(n, bc / 2, axis=(0, 0, 1), ref=(1, 0, 0), start=180 / n)
    s.add("Sampling port blind flange", holes(rod(od_, tk + 1.6), [q * XY(tk + 1.6) for q in ring_], hd), [q * XY(GASKET) for q in at], mat="F316L", kind="buy", explode=(1100, 0, e[2]))
    sd = STUD_FOR_HOLE[hd]
    top, bot = GASKET + tk + 1.6, -(tk + 1.6)
    L_ = math.ceil((top - bot + 2 * sd + 6) / 5) * 5
    rg = [a * q for a in at for q in ring_]
    t.std(f"SB-{sd:g}x{L_}", f"Stud bolt {sd:.0f} x {L_}, ASTM A193 B7", lambda: stud(sd, L_), [q * XY((top + bot - L_) / 2) for q in rg], mat="A193")
    t.std(f"HN-{sd:g}", f"Heavy hex nut {sd:.0f}, ASTM A194 2H", lambda: cut(_hex(sd * 1.5 + 3.2, sd), rod(sd, sd + 2).moved(XY(-1))), [q * XY(top) for q in rg] + [q * Location((0, 0, bot), (180, 0, 0)) for q in rg], mat="A193")
    boss = [frame((xs + 25, y, TW_Z), (1, 0, 0)) for y in TW_Y]
    s.add("Thermocouple boss", tube(27, 10, 25 + SH_S).moved(XY(-25 - SH_S)), boss, mat="321H", explode=ee)
    s.add("Stack thermocouple", thermowell(xs + 25 - x_in + 150), boss, mat="316L", kind="buy", explode=(1000, 0, e[2]), note="Two readings of stack temperature for the control system.")
    lap_strip(s, T_IN, Z4, e, above=8.0)


TW_Y, TW_Z = (0.0, 566.5), PORT_Z + 230.0              # stack thermocouples


def damper(s):
    """Closure at the top of the stack: six flat blades on through shafts, linked and driven together. Drawn open."""
    e = E_DMP
    z0 = Z4 + JG
    d = DMP
    ys = [-T_IN[2] + d["pitch"] * (i + 0.5) for i in range(d["n"])]
    ds, zb = d["shaft"], d["z"]
    x0, x1 = TX
    out = 900
    kw = dict(mat="A36", cover=True)
    pivots = [("c", y, zb, ds + 6) for y in ys]
    s.add("Damper casing, front plate", prism(rpts(-TY, TY, z0, Z5 - 6), SH_S, pivots).moved(YZ(x0)), explode=(-out, 0, e[2]), **kw)
    s.add("Damper casing, back plate", prism(rpts(-TY, TY, z0, Z5 - 6), SH_S, pivots).moved(YZ(x1 - SH_S)), explode=(out, 0, e[2]), **kw)
    side = box(x0 + SH_S, x1 - SH_S, 0, SH_S, z0, Z5 - 6)
    s.add("Damper casing, side plate", side, [Location((0, -TY, 0)), Location((0, TY - SH_S, 0))], explode=(0, 0, e[2]), **kw)
    op = [("c", y, zb, ds + 12, 60) for y in ys]
    four_walls(s, "Damper", TX, TY, z0, Z5 - 6, z0 + 10, Z5 - 8, 3, 2, 1, e, "S5", open_front=op, open_back=op)
    gx0, gx1, gy = T_IN
    s.add("Stack rim plate", ring((x0 - 20, x1 + 20, -TY - 20, TY + 20), (gx0 - 2, gx1 + 2, -gy - 2, gy + 2), 6).moved(XY(Z5 - 6)), mat="321H", explode=e, note="Covers the wall filling so rain cannot soak it. The outer edge stands proud and drips clear of the wall.")
    # blades: double skin, thickest at the shaft
    c, t = d["pitch"] - 6, d["thick"]
    w0, w1 = gx0 + 12, gx1 - 12
    skin = 3.0
    o = [(-c / 2, -3), (-60, -t), (60, -t), (c / 2, -3), (c / 2, 3), (60, t), (-60, t), (-c / 2, 3)]
    i = [(-c / 2 + 45, -3.4), (-60, -t + skin), (60, -t + skin), (c / 2 - 45, -3.4), (c / 2 - 45, 3.4), (60, t - skin), (-60, t - skin), (-c / 2 + 45, 3.4)]
    # sketch (Z, Y) along X: open blades stand upright
    pl = Location(Plane(origin=(w0, 0, zb), x_dir=(0, 0, 1), z_dir=(1, 0, 0)))
    bl = cut(prism(o, w1 - w0).moved(pl), prism(i, w1 - w0 - 12).moved(pl * XY(6)), rod(ds, w1 - w0 + 2).moved(frame((w0 - 1, 0, zb), (1, 0, 0))))
    s.add("Damper blade", bl, [Location((0, y, 0)) for y in ys], mat="321H", explode=(0, 0, e[2] + 1300), note="Drawn open. Closed when the engine stands still, to keep rain and birds out and warmth in. A 6 mm gap stays between blades so heat cannot jam them.")
    xa, xb = x0 - 72.0, x1 + 150.0
    s.add("Damper shaft", rod(ds, xb - xa).moved(frame((xa, 0, zb), (1, 0, 0))), [Location((0, y, 0)) for y in ys], mat="321H", explode=(0, 0, e[2] + 1300))
    g = tube(ds + 26, ds + 1, 16)
    s.add("Damper shaft seal gland", g, [frame((x1, y, zb), (1, 0, 0)) for y in ys] + [frame((x0, y, zb), (-1, 0, 0)) for y in ys], mat="GRAPHITE", kind="buy", explode=e, note="Graphite packing. Keeps gas in where the shaft passes the wall.")
    bb = holes(prism([(-60, -75), (60, -75), (60, 20), (34, 48), (-34, 48), (-60, 20)], 26), [Location((0, 0, 26))], ds)
    s.add("Damper bearing", bb, [Location(Plane(origin=(x1 + 44, y, zb), x_dir=(0, 1, 0), z_dir=(1, 0, 0))) for y in ys] + [Location(Plane(origin=(x0 - 44, y, zb), x_dir=(0, -1, 0), z_dir=(-1, 0, 0))) for y in ys],
          mat="GJS-400", kind="buy", explode=e, note="Outside the hot wall, with graphite bushes that need no grease.")
    s.add("Damper bearing shelf", box(0, 75, -TY, TY, zb - 91, zb - 75), [Location((x1, 0, 0)), Location((x0 - 75, 0, 0))], mat="A36", explode=e)
    s.add("Damper shelf bracket", prism([(0, 0), (70, 0), (70, -12), (0, -90)], 10), [Location(Plane(origin=(x1, y + 5, zb - 91), x_dir=(1, 0, 0), z_dir=(0, -1, 0))) for y in _between(ys)] +
          [Location(Plane(origin=(x0, y - 5, zb - 91), x_dir=(-1, 0, 0), z_dir=(0, 1, 0))) for y in _between(ys)], mat="A36", explode=e)
    # linkage on the back: one bar moves all six cranks
    r = 95.0
    q = r * math.sqrt(0.5)
    crank = holes(prism([(-34, -34), (34, -34), (34, 20), (q + 16, q - 12), (q + 12, q + 16), (q - 12, q + 16), (-20, 34), (-34, 34)], 14), [Location((0, 0, 14)), Location((q, q, 14))], 16)
    crank = holes(crank, [Location((0, 0, 14))], ds)
    xc = x1 + 92.0
    ck = [Location(Plane(origin=(xc, y, zb), x_dir=(0, 1, 0), z_dir=(1, 0, 0))) for y in ys]
    s.add("Damper crank", crank, ck, mat="42CrMo4", explode=(250, 0, e[2]), note="Keyed to the shaft. Turns a quarter circle.")
    bar = holes(box(0, 12, ys[0] + q - 40, ys[-1] + q + 40, zb + q - 20, zb + q + 20), [frame((12, y + q, zb + q), (1, 0, 0)) for y in ys], 16)
    s.add("Damper link bar", bar.moved(Location((xc + 14, 0, 0))), mat="A572-50", explode=(350, 0, e[2]))
    s.add("Damper link pin", fuse(rod(16, 40), rod(26, 6).moved(XY(40))), [frame((xc - 6, y + q, zb + q), (1, 0, 0)) for y in ys], mat="42CrMo4", explode=(450, 0, e[2]))
    # actuator drives the shaft next to the middle
    ya = ys[3]
    xm = x1 + 150.0
    act = fuse(box(0, 105, -95, 95, -80, 80), rod(120, 180).moved(frame((52, 95, 0), (0, 1, 0))), rod(70, 14).moved(frame((-14, 0, 0), (1, 0, 0))))
    s.add("Damper actuator", cut(act, rod(ds, 16).moved(frame((-15, 0, 0), (1, 0, 0)))).moved(Location((xm + 14, ya, zb))), mat="ASSY", kind="buy", mass=48.0, explode=(700, 0, e[2]),
          note="Electric, with a spring that drives the blades open if power is lost. The engine cannot start until the damper reports open.")
    s.add("Damper actuator bracket", fuse(box(x1 + 76, x1 + 255, ya - 90, ya + 90, zb - 91, zb - 81), prism([(0, 0), (175, 0), (175, -14), (0, -120)], 10).moved(Location(Plane(origin=(x1 + 76, ya + 5, zb - 91), x_dir=(1, 0, 0), z_dir=(0, -1, 0))))), mat="A36", explode=(600, 0, e[2]))


def _between(ys):
    return [(a + b) / 2 for a, b in zip(ys[:-1], ys[1:])]




# ================================================================ engineering checks
EX_BANDS = (12, 8, 6, 6, 7, 9, 11, 15, 21)            # TM 5-805-4 table C-21, exhaust
# Static recovery from diffuser inlet to collector outlet, B. P. Boehm, Virginia Tech 2012, one twelfth scale, area ratio 2, Mach 0.41:
# plain cone 0.397; flare and curved hub with radius 0.5 of the exit height 0.467; larger flare cut back at the bottom, straight walled box 0.507
CP_SYS, CP_TEST = 0.47, 0.467
CP_DIF = 0.53                                         # diffuser alone: 0.520 to 0.530 in the same tests, 0.54 for a near shape (Walter et al. 2016). Only splits the loss in two
# Sovran and Klomp's annular chart (1967), read from the reprint in Walter et al., Thermal Science 20 (2016) S1, Figure 2, at length 5.2
# annulus heights: best area ratio 2.03; area ratio 2.01 lies just inside the 0.60 line
CP_CHART, AR_BEST = 0.60, 2.03
SB = 5.670e-8
PSI = 6.0                                             # design gas pressure, kPa


def gas(point="peak", p=102000.0):
    """Flow, temperature, density and volume flow of the exhaust gas."""
    q = BASIS["points"][point]
    R, g = q["extra"]["r5"] * 1000, q["extra"]["gamma5"]
    T = q["t"]["5"]
    rho = p / (R * T)
    return dict(w=q["w_exh"], T=T, R=R, g=g, rho=rho, v=q["w_exh"] / rho, p5=q["p"]["5"] * 1000)


def _mach(w, A, P0, T0, R, g):
    f = lambda M: A * P0 * math.sqrt(g / (R * T0)) * M * (1 + (g - 1) / 2 * M * M) ** (-(g + 1) / (2 * (g - 1)))
    lo, hi = 0.0, 0.95
    for _ in range(60):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if f(m) < w else (lo, m)
    return lo


def diffuser_flow(point="peak", block=0.03, n=1500):
    """Compressible core flow with turbulent boundary layers on both cones (Head's entrainment method).
    Returns inlet Mach number, speed heads, ideal recovery, exit speed and the largest boundary layer shape factor."""
    G = gas(point)
    w, T0, R, g, P0 = G["w"], G["T"], G["R"], G["g"], G["p5"]
    mu, ln = 3.6e-5, LD / 1000
    geo = lambda x: (RO1 / 1000 + (RO2 - RO1) / 1000 * x / ln, RI1 / 1000 + (RI2 - RI1) / 1000 * x / ln)
    area = lambda x: math.pi * (geo(x)[0] ** 2 - geo(x)[1] ** 2)

    def state(A):
        M = _mach(w, A, P0, T0, R, g)
        T = T0 / (1 + (g - 1) / 2 * M * M)
        p = P0 * (T / T0) ** (g / (g - 1))
        return M, M * math.sqrt(g * R * T), p, p / (R * T)
    a, c = geo(0)
    th = [block * (a * a - c * c) / (2 * (a + c)) / 1.4] * 2
    H, U, worst, dx = [1.4, 1.4], None, 0.0, ln / n
    for i in range(n + 1):
        a, c = geo(i * dx)
        M, V, p, rho = state(math.pi * ((a - th[0] * H[0]) ** 2 - (c + th[1] * H[1]) ** 2))
        if U is None:
            U = V
            continue
        dU, U = (V - U) / dx, V
        for j, (r, dr) in enumerate(((a, (RO2 - RO1) / LD), (c, (RI2 - RI1) / LD))):
            h, t = H[j], th[j]
            cf = 0.246 * 10 ** (-0.678 * h) * max(rho * V * t / mu, 50) ** -0.268
            h1 = 3.3 + (0.8234 * (h - 1.1) ** -1.287 if h <= 1.6 else 1.5501 * (h - 0.6778) ** -3.064)
            t2 = max(t + dx * (cf / 2 - (h + 2) * t / V * dU - t / r * dr), 1e-6)
            h2 = (t * h1 * V * r + dx * 0.0306 * (h1 - 3.0) ** -0.6169 * V * r) / (t2 * (V + dU * dx) * (r + dr * dx))
            H[j] = 2.8 if h2 <= 3.32 else 1.1 + ((h2 - 3.3) / 0.8234) ** (-1 / 1.287) if h2 >= 5.3 else 0.6778 + ((h2 - 3.3) / 1.5501) ** (-1 / 3.064)
            th[j] = t2
        worst = max(worst, *H)
    M1, V1, p1, _ = state(area(0))
    _, V2, p2, _ = state(area(ln))
    return dict(M1=M1, V1=V1, q1=P0 - p1, ideal=(p2 - p1) / (P0 - p1), V2=V2, q2=P0 - p2, H=worst, AR=area(ln) / area(0), gauge=p1 - 101325.0)


def exhaust_losses(point="peak"):
    """Pressure account from the turbine rear frame to the open air, Pa. Returns (rows, speeds, inlet total pressure needed)."""
    G = gas(point)
    v, rho = G["v"], G["rho"]
    q = lambda u: rho * u * u / 2
    A = lambda r: (r[1] - r[0]) * 2 * r[2] * 1e-6
    neck, wide, narrow = A((NX0, NX1, NY)), A(W_IN), A(T_IN)
    b = BAF
    gap = b["gap"] / 1000
    wx = (W_IN[1] - W_IN[0]) / 1000
    pas = b["n"] * gap * wx
    u = dict(neck=v / neck, silencer=v / wide, gaps=v / pas, stack=v / narrow)
    s = pas / wide
    dh = 2 * gap * wx / (gap + wx)
    ln = (b["z1"] - b["z0"] + b["t"] / 2 + b["tail"]) / 1000
    d = diffuser_flow(point)
    rows = [("Diffuser, friction and mixing", (d["ideal"] - CP_DIF) * d["q1"]),
            ("Collector, turn upward and eddies", (1 - CP_SYS) * d["q1"] - q(u["neck"]) - (d["ideal"] - CP_DIF) * d["q1"]),
            ("Neck and expansion joint", 0.05 * q(u["neck"])), ("Widening to the silencer", (1 - neck / wide) ** 2 * q(u["neck"])),
            ("Silencer, entry to the gaps", 0.1 * (1 - s) * q(u["gaps"])), ("Silencer, wall friction", 0.028 * ln / dh * q(u["gaps"])),
            ("Silencer, exit behind the tails", 0.45 * (1 - s) ** 2 * q(u["gaps"])), ("Baffle bars and combs", 1.2 * 2 * 20 / 1786 * q(u["gaps"])),
            ("Reducer and stack friction", (0.04 + 0.02 * 3.25 / 1.94) * q(u["stack"])), ("Damper blades", 0.10 * q(u["stack"])), ("Speed head lost at the stack top", q(u["stack"]))]
    return rows, u, 101325.0 + sum(r[1] for r in rows), d


def wall_temperature(Tg, Ta=40.0, tw=T_W, tc=T_C, pins=9.5, eps=0.9, all_ceramic=False):
    """Shell, layer and liner temperatures of the lined wall, C, in still air. Conductivities rise with temperature (W/m K):
    mineral wool as ASTM C612 type IVB, ceramic fibre 128 kg/m3. Heat through the liner studs is included."""
    kw = lambda T: float(np.interp(T, [24, 93, 149, 204, 260, 316, 371, 427], [0.036, 0.045, 0.053, 0.063, 0.075, 0.088, 0.104, 0.121]))
    kc = lambda T: float(np.interp(T, [200, 400, 600, 800], [0.06, 0.10, 0.15, 0.21]))
    kw = kc if all_ceramic else kw
    Ts, Ti, Tl = Ta + 20, 300.0, Tg - 5
    for _ in range(400):
        ho = eps * SB * ((Ts + 273.15) ** 2 + (Ta + 273.15) ** 2) * (Ts + Ta + 546.3) + 1.31 * max(Ts - Ta, 0.1) ** (1 / 3)
        rc, rw = tc / 1000 / kc((Tl + Ti) / 2), tw / 1000 / kw((Ti + Ts) / 2)
        us = pins * math.pi / 4 * 0.0101**2 * 19.0 / ((tw + tc) / 1000)
        U = 1 / (1 / 60.0 + 1 / (1 / (rc + rw) + us) + 1 / ho)
        f = U * (Tg - Ta)
        n = (Ta + f / ho, 0, Tg - f / 60.0)
        ti = n[2] - (n[2] - n[0]) * rc / (rc + rw)
        if abs(n[0] - Ts) + abs(ti - Ti) < 1e-6:
            break
        Ts, Ti, Tl = (Ts + n[0]) / 2, (Ti + ti) / 2, (Tl + n[2]) / 2
    return Ts, Ti, Tl, f


def warm_spot(Q, r0, t, h=11.0, k=50.0):
    """Rise of a shell plate, K, where Q watts enter over a patch of radius r0 and leave from its outer face (plate as a circular fin)."""
    u = np.linspace(0, 12, 6001)
    bes = lambda n, x: float(np.sum(np.exp(-x * np.cosh(u)) * np.cosh(n * u)) * (u[1] - u[0]) - 0.5 * math.exp(-x) * (u[1] - u[0]))
    x = r0 * math.sqrt(h / (k * t))
    return Q / (2 * math.pi * k * t) * bes(0, x) / (x * bes(1, x))


def stack_silencing():
    """Insertion loss of the exhaust baffles in the nine octave bands, dB, with hot gas."""
    G, b = gas(), BAF
    sig = b["sigma"] * (G["T"] / 288.15) ** 0.7                         # hot gas is more viscous
    c = math.sqrt(G["g"] * G["R"] * G["T"])
    ln, gap = 0.9 * (b["z1"] - b["z0"]) / 1000, b["gap"] / 1000
    return [min(50.0, ln * liner_mode(f, gap / 2, (b["t"] / 2 - b["skin"]) / 1000, sig, G["T"], G["R"], G["g"]) + 10 * math.log10(1 + int(2 * gap * f / c))) for f in BANDS]


def wind(V=50.0):
    """Wind force on the stack above its feet, N, and the height it acts at, m, for wind along X and along Y (ASCE 7-22, exposure C)."""
    out = []
    for w1, w2 in ((2 * WY + 150, 2 * TY + 150), (WX[1] - WX[0] + 150, TX[1] - TX[0] + 150)):
        F = M = 0.0
        for z in np.arange(Z_SEAT / 1000, Z5 / 1000, 0.05):
            kz = 2.01 * (max(z, 4.6) / 274.3) ** (2 / 9.5)
            dF = 0.613 * kz * 0.9 * V * V * 0.85 * 1.4 * (w1 if z < Z2 / 1000 else w2) / 1000 * 0.05
            F += dF
            M += dF * (z + 0.025 - Z_SEAT / 1000)
        out.append((F, M / F))
    return out


def checks(s):
    c = Checks("exhaust")
    G = gas()
    rows, u, p_need, d = exhaust_losses()
    print(f"  gas {G['w']:.1f} kg/s, {G['T'] - 273.15:.0f} C, {G['v']:.1f} m3/s")
    for n, p in rows:
        print(f"    {n:42s} {p:7.0f} Pa  {p / G_MM:6.1f} mm")
    p5 = G["p5"]
    # ---------------- pressure
    eq = p_need * (1 - 0.035) - 101325.0
    c.add("Exhaust pressure loss charged to the cycle, peak flow", eq / G_MM, 150, "mm water",
          basis=f"All losses from rear frame to open air {p_need - 101325:.0f} Pa, less the 3.5 % the cycle already allows for the diffuser. " + ", ".join(f"{n.lower()} {p:.0f}" for n, p in rows) + " Pa", source="published")
    c.add("Pressure lost from rear frame to open air", (p_need - 101325) / 1000, (p5 - 101325) / 1000, "kPa", basis=f"Same sum against the turbine outlet pressure the cycle is built on. Diffuser and box recover {CP_SYS:.2f} of the {d['q1'] / 1000:.1f} kPa speed head, as Boehm measured (Virginia Tech, 2012) on a model with area ratio 2, Mach 0.41 and the same flare ratio, in a box with a slanted front wall", source="published")
    c.add("Recovery the cycle needs from diffuser and box", CP_SYS - (p5 - p_need) / d["q1"], CP_TEST, "", basis="All other losses as listed. Boehm measured 0.467 with this flare ratio, 0.507 with a larger cut back flare in a straight walled box, 0.397 with a plain cone", source="published")
    c.add("Diffuser area ratio against the best for its length", d["AR"], AR_BEST, "", basis=f"Length {LD / (RO1 - RI1):.1f} annulus heights. Best recovery at that length on Sovran and Klomp's annular chart (1967); a larger ratio brings the flow closer to stall", source="published")
    c.add("Diffuser effectiveness", CP_CHART / d["ideal"], 0.75, "", "min", f"Recovery {CP_CHART:.2f} on Sovran and Klomp's chart over {d['ideal']:.3f} ideal at Mach {d['M1']:.2f}; 0.75 taken as the least acceptable. Models of near shapes measured 0.52 to 0.54, so the pressure account above uses measured values and not this one", source="published")
    c.add("Diffuser wall flow, largest shape factor", d["H"], 2.4, "", basis="Head's entrainment method on both cones with 3 % inlet blockage; a turbulent layer separates near 2.4")
    c.add("Pressure at the slip joint, below the outside air", -d["gauge"] / 1000, 0.5, "kPa", "min", "Static pressure at the diffuser inlet; it must stay below the outside air so leaks run inward")
    c.add("Gas speed in the silencer gaps", u["gaps"], 65, "m/s", basis="Usual upper limit for hot gas baffles, to protect the fibre and keep flow noise down", source="assumed")
    c.add("Stack exit speed, fast enough to carry the plume clear", u["stack"], 22.5, "m/s", "min", "1.5 times a 15 m/s wind")
    c.add("Stack exit speed, slow enough to stay quiet", u["stack"], 40, "m/s", basis="Usual upper limit for silenced stacks", source="assumed")
    # ---------------- sound
    lw = 133 + 10 * math.log10(BASIS["points"]["peak"]["power"] / 1000)
    il = stack_silencing()
    print("  exhaust silencer insertion loss, dB:", [round(float(x), 1) for x in il])
    lp = [lw - m - q + D - 20 * math.log10(120) - 8 - a for m, q, D, a in zip(EX_BANDS, il, STACK_90, AIR_ABS)]
    c.add("Stack sound 120 m away", 10 * math.log10(sum(10 ** ((p + a) / 10) for p, a in zip(lp, A_WEIGHT))), 65, "dB(A)",
          basis=f"Source {lw:.0f} dB from 133 + 10 log MW, octave table C-21 and directivity C-23 of TM 5-805-4; silencer from the least attenuated wave in hot gas and wool (Miki wool model), loss per octave " + ", ".join(f"{x:.0f}" for x in il), source="assumed")
    # ---------------- heat
    th = BASIS["points"]["hot"]["t"]["5"] - 273.15
    ts, ti, tl, f = wall_temperature(th)
    c.add("Shell temperature on a 40 C day", ts, 65, "C", basis=f"Gas {th:.0f} C, {T_W:.0f} mm mineral wool and {T_C:.0f} mm ceramic fibre with 9.5 studs a square metre, still air; {f:.0f} W/m2 lost")
    fibre = GX0 - 6 - (CX0 + SH_F + 140)
    q_t = 2 * 0.11 * 100.0 / fibre * (tl - ts)                               # W for each metre of T-bar: through the fibre in front of its face, doubled for its edges
    c.add("Front plate behind the T-bars", ts + q_t / (2 * math.sqrt(11 * 50 * (SH_F + DBL) / 1000)), 120, "C", basis=f"The bars reach to within {GX0 - CX0 - SH_F - 140 - 3:.0f} mm of the liner and carry {q_t:.0f} W a metre outward. In the gap behind the engine room wall, out of reach. Limit is the dry heat rating of epoxy paint", source="assumed")
    c.add("Mineral wool hot face", ti, 650, "C", basis="Between the two layers; service limit of basalt based wool")
    k321, hot, depth = 19.0, tl - ts, (CX1 - SH - GX1) / 1000
    a1, a2 = math.pi / 4 * (POST[0] ** 2 - POST[1] ** 2) * 1e-6, math.pi / 4 * (POST[0] ** 2 - 17**2) * 1e-6
    qp = hot / ((depth - POST[2] / 1000) / (k321 * a1) + POST[2] / 1000 / (k321 * a2))
    qb = hot / (PAD[2] / 1000 / (0.25 * PAD[0] * PAD[1] * 1e-6) + 0.10 / (k321 * 2.2e-3)) + 8
    c.add("Warmest spot on the exhaust box, behind the back wall guard", ts + warm_spot(qp, POST[0] / 2000, SH / 1000), 120, "C", basis=f"{qp:.0f} W creep down each thin tube; twelve spots 40 mm wide on the back wall. Limit is the dry heat rating of epoxy paint", source="assumed")
    c.add("Warmest spot on the stack, at a baffle bracket", ts + warm_spot(qb, 0.06, SH_S / 1000), 120, "C", basis=f"{qb:.0f} W through the heat barrier pad (0.25 W/m K) and along the bracket; 4 m above the deck. Same limit", source="assumed")
    ym = (CY + 116 - GY) / 1000
    qm = hot * (k321 * math.pi * (MAN[2] - 15) / 1000 * 0.001 / ym + 0.078 * math.pi / 4 * (MAN[2] / 1000) ** 2 / ym)
    c.add("Manway cover temperature on a 40 C day", 40 + qm / (11 * (math.pi / 4 * 0.77**2 + math.pi * 0.77 * 0.04)), 65, "C", basis=f"{qm:.0f} W through {ym * 1000:.0f} mm of fibre and along the 1 mm side of the plug; within reach of people")
    cush = NX0 - 8 - CF_IN[0] - 1
    tb = wall_temperature(th, tw=cush - 50, tc=50, pins=0, all_ceramic=True)[0]
    c.add("Joint belt temperature on a 40 C day", tb, 260, "C", basis=f"Behind {cush:.0f} mm of ceramic fibre, the thinnest side; PTFE seal layer rated 260 C. Out of reach, 2.9 m above the deck")
    c.add("Liner plate temperature", tl, 675, "C", basis="Continuous scaling limit of 409 stainless", source="published")
    # ---------------- growth
    k18, dT = 18e-6, tl - 20
    eng = 13.5e-6 * (640 * 285 + 390 * 465 + 395 * 505 + 211 * 495)
    fwd, cone = (5385 - 4950) * k18 * dT, 343 * 17e-6 * dT / 2
    c.add("Closing of the slip joint as everything heats", eng + fwd - cone, 25, "mm", basis=f"Engine {eng:.1f} mm rearward from its front mount, diffuser {fwd:.1f} mm forward from its support cone, cone {cone:.1f} mm rearward; 25 mm cold gap", source="assumed")
    c.add("Closing of the gap at the hub nose", eng + (5360 - 4866) * k18 * dT - cone, HUB_GAP, "mm", basis="Same movements at the hub; 20 mm cold gap", source="assumed")
    c.add("Closing of the gap between hub and deflector", (XD - 6 - 5360) * k18 * dT + cone + (GX1 - DEF_X0) * k18 * dT, DEF_X0 - XD + 6, "mm", basis="Both parts grow toward each other from where they are held")
    th_ = (RO1 + 90) * k18 * (tl - 90) / 351
    beta = 1.285 / math.sqrt(720 * 3.0)
    c.add("Support cone bending from heat", beta * 170000 * 3.0 * th_ / 0.91, 350, "MPa", basis=f"Edge bending of a 3 mm shell with {tl - 90:.0f} K along 351 mm, {(RO1 + 90) * k18 * (tl - 90):.1f} mm of radial growth; secondary stress limit 3 S from ASME VIII-2, S 138 MPa cold and 95 MPa hot for 321H")
    side, lng = 7.5 + 2.0, 2900 * 12e-6 * 25 + 5
    c.add("Movement at the exhaust expansion joint, sideways", side, 13, "mm", basis="7.5 mm sway of the support steel in a 50 m/s wind and 2 mm growth; published rating of layered fabric joints with 150 mm of free belt", source="published")
    c.add("Movement at the exhaust expansion joint, both ways together", side / 13 + lng / 25, 1.0, "of rating", basis=f"{side:.1f} mm of 13 mm sideways plus {lng:.1f} mm of 25 mm lengthwise, of which 5 mm allowed for settlement", source="published")
    # ---------------- strength at 6 kPa
    a36 = 250 / 1.5
    c.add("Collector shell plate at 6 kPa", panel_stress(PSI, 550, 865, SH), a36, "MPa", basis="8 mm A36, largest panel 550 x 865 clamped by stiffeners (Roark), limit yield / 1.5")
    # bleed air nozzles: plate between the sleeve and the stiffeners either side of it, taken as a ring clamped outside and stiff inside
    ab = math.pi / 4 * (BLEED["bore"] / 1000) ** 2
    a_, side_, arm_ = 290.0, 1500.0, 500.0e3                                 # radius to the nearest stiffener, mm; duct load allowed at the flange, N and N mm
    ring_ = PSI / 1000 * (a_ - 203) ** 2 / 2 / SH_F**2 + 0.2 * (PSI * 1000 * ab + side_) / SH_F**2 + 0.6 * (arm_ + side_ * 200) / (a_ * SH_F**2)
    c.add("Front plate round a bleed air sleeve", ring_, a36, "MPa", basis=f"6 kPa on plate and shut flap, plus {side_ / 1000:.1f} kN and {arm_ / 1e6:.1f} kN m from the duct at the flange; 10 mm plate, nearest stiffener {a_:.0f} mm from the axis (Roark)")
    w_ = 2 * (BLEED["y"] - BLEED["od"] / 2) - 10                               # plate left between the two holes, working with the stiffener on the centre line
    y_ = (w_ * SH_F * SH_F / 2 + 600 * (SH_F + 30)) / (w_ * SH_F + 600)
    i_ = w_ * SH_F**3 / 12 + w_ * SH_F * (y_ - SH_F / 2) ** 2 + 180000 + 600 * (SH_F + 30 - y_) ** 2
    c.add("Front plate stiffener between the two bleed air holes", PSI / 1000 * 600 * 874**2 / 8 * (SH_F + 60 - y_) / i_, a36, "MPa", basis=f"60 x 10 bar with only the {w_:.0f} mm of plate left between the holes, 600 mm of wall, 874 mm span, simply supported")
    tw_, tf_, tj_ = bleed_heat(tl, ts)
    c.add("Weld of the bleed air sleeves to the front plate", tw_, 120, "C", basis="Full load, flap shut, exhaust heat on its hot side. In the 40 mm gap behind the engine room wall, out of reach. Limit is the dry heat rating of epoxy paint", source="assumed")
    c.add("Outside of the bleed air sleeve jacket", tj_, 65, "C", basis="Same case, 55 C in the turbine room, 40 mm of ceramic fibre")
    v_ = lambda w: w / 2 / (101800 / (287.05 * 388.15)) / ab
    head = lambda w: 101800 / (287.05 * 388.15) * v_(w) ** 2 / 2000
    box_ = (sum(r[1] for r in rows[2:]) - G["rho"] * u["neck"] ** 2 / 2) / 1000
    c.note(f"Bleed air nozzles: at peak load the exhaust box stands {box_:.1f} kPa above the outside air and the turbine room below it, so each sleeve has a flap that falls shut. The flange itself reaches about {tf_:.0f} C at full load and must be lagged together with the duct.")
    c.note(f"Bleed air at 115 C: {v_(15):.0f} m/s at 15 kg/s and {v_(20):.0f} m/s at 20 kg/s through both nozzles. The duct needs about {2.5 * head(15):.0f} and {2.5 * head(20):.0f} kPa at the flange (2.5 speed heads for flap and exit). "
           f"Flow forces on a nozzle stay below 0.4 kN; exhaust pressure on the shut flap pulls forward with {box_ * ab:.2f} kN running and {PSI * ab:.2f} kN at 6 kPa. The duct may add {side_ / 1000:.1f} kN and {arm_ / 1e6:.1f} kN m.")
    c.add("Collector belt stiffener at 6 kPa", PSI / 1000 * 740 * 2500**2 / 12 / bar_modulus(80, 10, SH), a36, "MPa", basis="80 x 10 bar with the plate, 740 mm of wall, corners stiff")
    c.add("Stack shell plate at 6 kPa", panel_stress(PSI, 640, 2640, SH_S), a36, "MPa", basis="6 mm A36, belts at most 690 mm apart")
    c.add("Stack belt at 6 kPa", PSI / 1000 * 690 * (2 * WY) ** 2 / 12 / tube_modulus(50, 75, 4), 345 / 1.5, "MPa", basis="HSS 75 x 50 x 4, 2880 mm span, corners stiff, plate not counted")
    mb = sum(i.mass * len(i.mats) for i in s.items.values() if i.name.startswith("Exhaust baffle "))
    bar_l = 2 * PAD_Y / 1000
    c.add("Heat barrier pad under a baffle bar, pressure", mb * 9.81 / 4 / (PAD[0] * PAD[1]), 5, "MPa", basis="A quarter of the 20 MPa at which dense calcium silicate board crushes", source="assumed")
    c.add("Baffle support bar, hot", mb * 9.81 / 2 * bar_l * 1000 / 8 / (20 * 140**2 / 6), 94, "MPa", basis=f"Two 140 x 20 bars in 321H carry {mb:.0f} kg of baffles at {tl:.0f} C; allowable from ASME B31.3")
    # ---------------- weight, wind and supports
    reg = lambda p: "stack" if p[2] > (CZ1 + Z_J1) / 2 else "collector"
    ms = mass_split(s, reg)
    m, g = ms["stack"]
    base = reactions(m, g, SEATS)
    (fx, hx), (fy, hy) = wind()
    ax, ay = max(p[0] for p in SEATS) - min(p[0] for p in SEATS), max(p[1] for p in SEATS) - min(p[1] for p in SEATS)
    vx, vy = fx * hx / (2 * ax / 1000) / 1000, fy * hy / (2 * ay / 1000) / 1000
    print(f"  stack {m:.0f} kg, CG {np.round(g).tolist()}, feet {np.round(base, 1).tolist()} kN; wind X {fx / 1000:.1f} kN at {hx:.2f} m -> {vx:.1f} kN a foot, wind Y {fy / 1000:.1f} kN at {hy:.2f} m -> {vy:.1f} kN a foot")
    lift = PSI * (CF_IN[1] - CF_IN[0]) * (CF_IN[3] - CF_IN[2]) * 1e-6
    up = vx - 0.9 * float(min(base)) + lift / 4
    c.add("Pull on one stack foot in the design gust", up, 4 * 0.75 * 0.75 * 830 * 314 / 1000, "kN", basis=f"50 m/s gust along X ({fx / 1000:.0f} kN, ASCE 7-22 exposure C) plus 6 kPa under the joint, less 0.9 of dead weight; four M20 grade 8.8 bolts, AISC 360")
    c.add("Push on one stack foot in the design gust", 1.2 * float(max(base)) + vx, 0.9 * 345 * 16 * 230 / 1000, "kN", basis="1.2 dead weight plus wind on the 16 x 230 mm foot web, yield")
    c.note("Stack feet on the support steel, underside Z %.0f, %s: dead load %s kN. Wind along X adds or takes %.0f kN at each foot, wind along Y %.0f kN. Side force %.0f kN along X, %.0f kN along Y at %.1f m above the feet. Stack weight %.1f t."
           % (Z_SEAT, "; ".join(f"X {x:.0f} Y {y:.0f}" for x, y in SEATS), ", ".join(f"{q:.0f}" for q in base), vx, vy, fx / 1000, fy / 1000, hx, m / 1000))
    mc, gc = ms["collector"]
    rc = reactions(mc, gc, C_FEET)
    aft = (G["w"] * d["V1"] + d["gauge"] * math.pi * (RO1 / 1000) ** 2) / 1000             # momentum and pressure at the diffuser inlet
    burst = aft + PSI * math.pi * (RFL / 1000) ** 2
    down = (sum(r[1] for r in rows[2:]) - G["rho"] * u["neck"] ** 2 / 2) * (CF_IN[1] - CF_IN[0]) * (CF_IN[3] - CF_IN[2]) * 1e-9
    tip = aft * (ZC - 800) / (2 * (max(p[0] for p in C_FEET) - min(p[0] for p in C_FEET)))
    print(f"  collector and diffuser {mc:.0f} kg, CG {np.round(gc).tolist()}, feet {np.round(rc, 1).tolist()} kN, thrust aft {aft:.1f} kN")
    res, tot = _exh_box.solve(75.0, total=mc, quiet=True)[1::-1]
    c.add("Sideways stiffness at each exhaust box foot", res["sideways"], 400, "kN/mm", "min",
          basis=f"Plate model of the whole box on its four feet, {mc:.0f} kg with nozzles and flaps, pushed sideways with its own weight. Given as the foot spring under a rigid box that would move as far, with 1000 kN/mm upright at each foot as in the skid model. Box alone sways at {tot['sideways'][1]:.0f} Hz")
    c.note(f"Lengthwise the same model gives {res['lengthwise']:.0f} kN/mm a foot, because the diffuser rocks with the front wall. The skid calculation therefore uses this plate model itself and not foot springs (calc/exhbox.py): the box has modes at 20.5 and 36.1 Hz there, 20 % clear of the generator's 30 Hz by a thin margin. "
           "Do not stiffen the front wall further round the diffuser, because that would bring the lower one closer to 30 Hz.")
    c.note(f"The feet slide on graphite and are held sideways by friction only: about {0.1 * float(min(rc)):.1f} kN a foot at a friction of 0.1. The stiffness above holds while the vibration stays below about {0.981 / (2 * math.pi * 36.6) * 1000 / math.sqrt(2):.1f} mm/s rms at 36.6 Hz; beyond that the box creeps against its locating pins.")
    c.add("Collector locating pin in shear", burst * 1000 / (math.pi / 4 * 40**2), 0.4 * 345, "MPa", basis=f"The gas pushes the box rearward with {aft:.1f} kN running, {burst:.0f} kN with 6 kPa inside; 40 mm pin")
    c.add("Smallest load on a collector foot while running", float(min(rc)) - tip, 1, "kN", "min", f"Dead load less {tip:.1f} kN, because the rearward push acts {ZC - 800:.0f} mm above the feet")
    c.note("Collector feet at Z 800, %s: %s kN dead load. The rearward push of the gas moves %.1f kN from each front foot to the rear foot behind it, and gas pressure adds %.1f kN in all. Weight with diffuser %.1f t."
           % ("; ".join(f"X {x:.0f} Y {y:.0f}" for x, y in C_FEET), ", ".join(f"{q:.0f}" for q in rc), tip, down, mc / 1000))
    # ---------------- lifting
    zl = mass_split(s, lambda p: "collector" if p[2] < CZ1 else "lower silencer" if p[2] < Z1 else "upper silencer" if p[2] < Z2 else "stack")
    nm, big = max(((k, v[0]) for k, v in zl.items()), key=lambda q: q[1])
    c.add("Lifting plates of the exhaust sections", lug_shear(big, 45, 40, 25), 345 / (3 * math.sqrt(3)), "MPa", basis=f"Heaviest piece is the {nm}, {big / 1000:.1f} t, on two of four plates with 1.5 for snatching, shear beside the eye; limit yield / (3 x 1.73), ASME BTH-1")
    c.add("Warmest surface a person can touch on a 40 C day", max(ts, 40 + qm / (11 * (math.pi / 4 * 0.77**2 + math.pi * 0.77 * 0.04))), 65, "C", basis="Shell and manway cover. Everything hotter within 2.1 m above grade, baseplate or a platform stands behind a bolted guard")
    c.note("Guards cover the deflector posts on the back wall, the drain flange, the sampling ports and the one baffle bracket that can be reached from the exhaust landing, 1.0 m away. The other three brackets are at least 2.2 m from any floor to stand on.")
    c.note("The recovery of diffuser and collector comes from a one twelfth scale test of a similar shape. It must be confirmed by a flow calculation or model test of this geometry.")
    de = 4 * (T_IN[1] - T_IN[0]) * T_IN[2] / (T_IN[1] - T_IN[0] + 2 * T_IN[2])
    more = Z3 + 2.5 * de - (DMP["z"] - DMP["pitch"] / 2)
    c.note(f"Open item for the site's air permit: the sampling ports sit {(PORT_Z - BAF['z1'] - BAF['tail']) / de:.1f} duct diameters above the baffles and {(PORT_Z - Z3) / de:.1f} above the reducer. EPA Method 1 asks for two, and half a diameter clear above the ports. "
           f"That needs a stack about {more / 1000:.1f} m taller, with its top near Z {round((Z5 + more) / 100) * 100:.0f}.")
    c.note("Engine rearward growth of 9 mm is estimated from case temperatures. The engine maker must confirm it and the load its rear flange may carry.")
    c.save()


# ================================================================ build
def build():
    s = Sub("exhaust", "EX")
    s.say("Rolling the exhaust diffuser, the flared duct that slows the gas behind the turbine and wins back about half a megawatt.")
    diffuser(s)
    s.say("Fitting the rounded deflector and guide ring that turn the gas upward.")
    deflector(s)
    s.say("Building the exhaust box around them: steel outside, 175 mm of insulation, loose stainless plates inside.")
    st = collector(s)
    collector_lining(s, st)
    bleed_nozzles(s)
    manway(s)
    drain_and_pins(s)
    s.say("Adding the fabric joint between the box on the baseplate and the stack on its own steel.")
    expansion_joint(s)
    silencer_lower(s)
    s.say("Hanging five sound absorbing baffles, each four metres tall, in the exhaust silencer.")
    baffles(s)
    silencer_upper(s)
    reducer(s)
    s.say("Raising the stack to 13 metres, with four ports for emission tests.")
    stack(s)
    s.say("Fitting the closure at the top of the stack. Its six blades shut when the engine stands still.")
    damper(s)
    section_flanges(s)
    lifting_lugs(s)
    touch_guards(s)
    hide_with_covers(s, ("Collector belt", "Collector upright", "Collector rim", "Lifting plate", "Lower silencer casing, belt", "Upper silencer casing, belt", "Stack casing, belt", "Casing upright", "Section flange", "Section gasket", "Reducer flange",
                         "Manway", "Heat guard", "Guard tab", "Sampling port", "Thermocouple boss", "Stack thermocouple", "Stack rim plate", "Damper bearing", "Damper shelf", "Damper actuator", "Damper shaft seal", "Damper crank", "Damper link"),
                     ("FW", "FN", "MW", "HG", "GD", "SP"))
    checks(s)
    s.close()


if __name__ == "__main__":
    build()

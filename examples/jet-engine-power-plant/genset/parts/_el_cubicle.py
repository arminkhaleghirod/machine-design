"""Line and neutral cubicle beside the generator, with the short bus duct through the enclosure wall.

The three line bars come in high (Z 2350) and the three neutral bars low (Z 1650), 450 mm apart. A steel shelf at Z 1880 keeps
the two apart. Upstairs, in the order the current meets them: surge capacitors, surge arresters, two rows of current
transformers, cable lugs. Downstairs: neutral current transformers, the star bar, the earthing transformer and its resistor.
The aft end is the voltage transformer cell with its truck.

The coordinates below put that cell at the exciter end. build() then mirrors the whole cubicle about the middle phase, because the
enclosure's landing closes off the exciter end and the truck has to roll out where there is room.

Every live and earthed piece is also kept in a list, so electrical.py can measure the air gaps between them.
"""
from __future__ import annotations

from .. import layout as L
from ..calc import steelwork as W
from ..kit import _single
from ._el_common import *

X0, X1 = L.M_LINE_CUBICLE[0]
Y0, Y1 = L.M_LINE_CUBICLE[1][0], 3800.0             # 100 short of the space allowed: leaves 800 mm to the control house wall
PH = [p[0] for p, _ in L.GEN_LINE]                  # phases A, B, C from the exciter end
ZL, ZN = L.GEN_LINE[0][0][2], L.GEN_NEUTRAL[0][0][2]
ZF, ZP, ZT = 153.0, 1880.0, 2790.0                  # floor, underside of the shelf between line and neutral, top of the frame
SH = ZP + 2.5                                       # top of that shelf
FX, FY = (X0 + 55.0, -4610.0, X1 - 55.0), (Y0 + 30.5, Y1 - 55.0)      # frame posts, 50 x 50
H_INL = 230.0                                       # line side insulators: tall, so the beam above stays clear of the cable lugs
Y_BAR0, Y_BARL, Y_BARN = 2190.0, 3648.0, 3130.0     # bars: generator end, line bar end, neutral bar end
Y_CAP, Y_ARR, Y_CTL, Y_CTN = 2696.0, 2850.0, (3045.0, 3180.0), (2745.0, 2880.0)
Y_BEAML, Y_BEAMN = (2935.0, 3290.0), 2985.0
Y_TAP = 2780.0
GROUPS = (3400.0, 3600.0)                           # the two sets of three cables
SHIFT = (0.0, -24.0, 24.0)                          # phase A rides on top of B and C in each trefoil
XM = -3900.0                                        # the mirror: middle phase, middle of the duct
PHASE = "CBA"                                       # so the bar drawn first here is phase C once mirrored
X_LUG = 60.0                                        # contact face of the cable lugs, from the bar centre line
Z_LUG = ZL - 2.0                                    # top of the lug pads
Z_GLAND = 2925.0                                    # top of the cable entry plate
DUCT = (-4580.0, -3220.0, 1470.0, 2530.0)           # outside of the bus duct: X, Z
Y_DUCT = (1957.0, 2588.0)                          # starts 12 mm off the generator's terminal box
X_VT, Y_VT = -4758.0 - 15.0, (2870.0, 3200.0, 3530.0)
E_UP, E_OUT, E_L, E_R = (0, 0, 900), (0, 900, 0), (-900, 0, 0), (900, 0, 0)
SIDE = {"+Y": ((0, 1, 0), (-1, 0, 0)), "-Y": ((0, -1, 0), (1, 0, 0)), "-X": ((-1, 0, 0), (0, -1, 0)), "+X": ((1, 0, 0), (0, 1, 0))}


def cable_ends():
    """(phase, set, x of the cable, y of the cable) for the six power cables leaving through the roof."""
    return [(p, g, PH[p] - X_LUG - 17.0, GROUPS[g] + SHIFT[p]) for p in range(3) for g in range(2)]


def _ends():
    """The same six cables before mirroring."""
    return [(2 - p, g, 2 * XM - x, y) for p, g, x, y in cable_ends()]


def on(side, u, z):
    """Placement on an outside face of the cubicle: u is the global X or Y along that face."""
    n, x = SIDE[side]
    c = {"+Y": Y1, "-Y": Y0, "-X": X0, "+X": X1}[side]
    return frame((u, c, z) if side[1] == "Y" else (c, u, z), n, x)


# ================================================================ steel
def _chan(p0, p1, d=150.0, b=75.0, tf=9.0, tw=6.0):
    loc, ln = along(p0, p1)
    return channel(d, b, tf, tw, ln).moved(loc)


def _hss(p0, p1, a=50.0, t=4.0):
    loc, ln = along(p0, p1)
    return hss(a, a, t, ln).moved(loc)


ANCH = [(X0 + 250.0, Y0 + 42.0), (-3950.0, Y0 + 42.0), (X1 - 250.0, Y0 + 42.0), (X0 + 250.0, Y1 - 42.0), (-3950.0, Y1 - 42.0), (X1 - 250.0, Y1 - 42.0)]


@memo
def base_frame(x0, x1, y0, y1, xm, anch):
    z = 75.0
    parts = [_chan((x0, y0, z), (x1, y0, z)), _chan((x1, y1, z), (x0, y1, z)), _chan((x0, y1, z), (x0, y0, z)), _chan((x1, y0, z), (x1, y1, z))]
    parts += [_chan((x, y0 + 6, z), (x, y1 - 6, z)) for x in xm]
    return holes(fuse(*parts), [at(x, y, 9) for x, y in anch], 22, 12)


@memo
def body_frame(fx, fy, zt, zp, zl, zn, beam_l, beam_n, ct_n, screws, flange, feet, h_ins, ends):
    h, zf = 25.0, 153.0
    m = [_hss((x, y, zf), (x, y, zt)) for x in fx for y in fy]
    for z in (zp - h, zt - h):
        m += [_hss((a + h, y, z), (b - h, y, z)) for y in fy for a, b in zip(fx[:-1], fx[1:])]
        m += [_hss((x, fy[0] + h, z), (x, fy[1] - h, z)) for x in fx]
    m += [_hss((a + h, fy[0], zf + h), (b - h, fy[0], zf + h)) for a, b in zip(fx[:-1], fx[1:])]              # sills, none across the truck door
    m += [_hss((fx[1] + h, fy[1], zf + h), (fx[2] - h, fy[1], zf + h)), _hss((fx[2], fy[0] + h, zf + h), (fx[2], fy[1] - h, zf + h))]
    zi = zl + 5 + 8 + h_ins + h
    m += [_hss((x, y, zi - h), (x, y, zt - 2 * h)) for x in fx[1:] for y in beam_l] + [_hss((fx[1] + h, y, zi), (fx[2] - h, y, zi)) for y in beam_l]
    m += [_hss((fx[1] + h, beam_n, zn + 5 + 8 + 152 + h), (fx[2] - h, beam_n, zn + 5 + 8 + 152 + h))]
    zc = zn - CT_FEET - 6 - 20
    m += [_hss((x, fy[0] + h, zc), (x, fy[1] - h, zc), 40.0, 3.0) for x in fx[1:]] + [_hss((fx[1] + 20, y, zc), (fx[2] - 20, y, zc), 40.0, 3.0) for y in ct_n]
    f = fuse(*m)
    f = holes(f, [frame((x, fy[0] - h, z), (0, -1, 0)) for x, z in screws], 8, 16)
    f = holes(f, [frame((x, fy[0] - h, z), (0, -1, 0)) for x, z in flange], 10, 16)
    f = holes(f, [frame((fx[2] + h, y, z), (1, 0, 0)) for y, z in ends], 8, 16)
    return holes(f, [at(x, y, z + 50) for x, y, z in feet], 12, 52)


def _panel_screws():
    zs = [175.0, 480, 780, 1080, 1380, 1660, 1855, 2160, 2460, 2765]
    out = [(x, z) for x in (X0 + 55, FX[1] - 14, FX[1] + 14, X1 - 55) for z in zs]
    out += [(x, z) for z in (175.0, 1855.0, 2765.0) for x in (-4880.0, *(() if z == 1855.0 else (-4300.0, -4000.0, -3700.0, -3400.0)), -3090.0)]
    return tuple(q for q in out if not (DUCT[0] - 60 < q[0] < DUCT[1] + 60 and DUCT[2] - 60 < q[1] < DUCT[3] + 60))


def end_screws():
    """Y and Z of the screws that hold the two fixed end panels."""
    return [(y, z) for y in FY for z in (250.0, 700.0, 1150.0, 1600.0, 1960.0, 2320.0, 2680.0)]


def _ins_feet():
    """Bolt points of the bus support insulators in the beams above the bars."""
    return tuple([(x, y, ZL + 13.0 + H_INL) for x in PH for y in Y_BEAML] + [(x, Y_BEAMN, ZN + 165.0) for x in PH])


def build(s: Sub):
    """Everything in mirror image. Returns the live and earthed pieces as drawn before mirroring: the gaps between them are the same."""
    return _build(Mirror(s, XM))


def _build(s):
    live = {k: [] for k in "ABCN"}
    earth = []

    def add(name, shape, loc=None, *, g=None, **kw):
        it = s.add(name, shape, loc, **kw)
        locs = [Location()] if loc is None else [loc] if isinstance(loc, Location) else list(loc)
        if g == "earth":
            earth.extend((name, shape.moved(q)) for q in locs)
        elif g == "phases":
            for k, q in zip(PHASE, locs):
                live[k].append((name, shape.moved(q)))
        elif g:
            live[g].extend((name, shape.moved(q)) for q in locs)
        return it

    s.say("Building the line and neutral cubicle: this is where the generator's six leads come out.")
    # ------------------------------------------------ base, frame, shelf, partition
    add("Cubicle base frame, C150 channel", base_frame(X0, X1, Y0, Y1, (FX[1], -3680.0), tuple(ANCH)), mat="HDG", note="Welded channel frame, anchored to the slab at six points.")
    anchors(s, 20, ANCH, 9.0)
    add("Cubicle floor", box(X0 + 6, X1 - 6, Y0 + 6, Y1 - 6, 150, ZF), mat="GALV")
    screws = _panel_screws()
    add("Cubicle frame, 50 x 50 x 4 tube", body_frame(FX, FY, ZT, ZP, ZL, ZN, Y_BEAML, Y_BEAMN, Y_CTN, screws, tuple(q for q in flange_bolts() if q[0] < FX[1] + 25), _ins_feet(), H_INL, tuple(end_screws())), mat="A500C", g="earth",
        note="Welded frame. The cross beams above the bars carry the support insulators.")
    posts = [box(x - 25.5, x + 25.5, y - 25.5, y + 25.5, ZP - 5, ZP + 10) for x in FX for y in FY]
    drill = [at(x + 60 * math.sin(math.radians(a)), Y_ARR + 60 * math.cos(math.radians(a)), SH) for x in PH for a in (0, 120, 240)]
    drill += [at(x + sg * 157, sum(Y_CTL) / 2 + b, SH) for x in PH for sg in (-1, 1) for b in (-90, 90)]
    shelf = cut(box(FX[0] - 25, FX[2] + 25, FY[0] - 25, FY[1] + 25, ZP, SH), *posts, *[cyl(66, 20, "z", X_VT, y, ZP - 5) for y in Y_VT], cyl(20, 20, "z", -2812, 2952, ZP - 5))
    shelf = holes(holes(shelf, drill, 13.5, 8), [at(x + sg * 185, Y_CAP, SH) for x in PH for sg in (-1, 1)], 11, 8)
    add("Steel shelf between line and neutral side", shelf, mat="GALV", g="earth", note="Earthed barrier: work on the neutral side cannot reach the line side.")
    add("Partition, voltage transformer cell", box(FX[1] - 27.5, FX[1] - 25, FY[0] + 26, FY[1] - 26, ZF, ZP - 51), mat="GALV", g="earth")

    # ------------------------------------------------ bars
    s.say("Fitting the copper bars on insulators. At 13,800 volts bare metal needs about 200 mm of air to the next phase.")
    jt = [(x, y) for x in (-25, 25) for y in (Y_BAR0 + 25, Y_BAR0 + 75)]
    ang = [(x, y) for x in (-18, 18) for y in (3455, 3545)]
    bar = holes(box(-50, 50, Y_BAR0, Y_BARL, -5, 5), [at(x, y, 5) for x, y in (*jt, *ang, (0, Y_CAP), (0, Y_ARR), (-28, Y_TAP))], 13.5, 12)
    add("Line bus bar 100 x 10, one per phase", bar, [at(x, 0, ZL) for x in PH], g="phases", mat="CU-AG", note="Carries up to 1257 A and runs near 77 C. Joints are silver plated.")
    star = [(x, y) for x in (-25, 25) for y in (3055, 3105)]
    nbar = holes(box(-50, 50, Y_BAR0, Y_BARN, -5, 5), [at(x, y, 5) for x, y in (*jt, *star)], 13.5, 12)
    add("Neutral bus bar 100 x 10, one per phase", nbar, [at(x, 0, ZN) for x in PH], g="N", mat="CU-AG")
    sbar = holes(box(PH[0] - 50, PH[2] + 50, 3030, 3130, 5, 15), [at(x + a, b, 15) for x in PH for a, b in star] + [at(-4150 + a, 3080, 15) for a in (-14, 14)], 13.5, 12)
    add("Neutral shorting bar", sbar, at(0, 0, ZN), g="N", mat="CU-AG", note="Joins the three neutral ends into the star point.")
    bolts(s, 12, [at(x + a, b, ZN + 15) for x in PH for a, b in star], grip=20)
    for n, y in enumerate(Y_BEAML):
        many(s, "EL-INS-230", "Bus support insulator, 230 mm, 110 kV BIL", lambda: post_insulator(H_INL), [at(x, y, ZL + 13 + H_INL, rx=180) for x in PH], mat="RESIN", kind="buy", note="Cast resin. The sheds make the surface path long enough that dirt and damp do not track across it.")
    many(s, "EL-INS-152", "Bus support insulator, 152 mm, 95 kV BIL", post_insulator, [at(x, Y_BEAMN, ZN + 165, rx=180) for x in PH], mat="RESIN")
    lo, up = bar_clamp()
    cl = [at(x, y, ZL + 13, rx=180) for x in PH for y in Y_BEAML] + [at(x, Y_BEAMN, ZN + 13, rx=180) for x in PH]
    many(s, "EL-CLAMP-A", "Bus bar clamp, insulator half", lambda: lo, cl, mat="A2-70", kind="buy")
    many(s, "EL-CLAMP-B", "Bus bar clamp, outer half", lambda: up, cl, mat="A2-70", kind="buy")
    bolts(s, 8, [q * at(sg * 61, dy, 24) for q in cl for sg in (-1, 1) for dy in (-10, 10)], grip=24, L=35, nut=False, washers=False)
    # insulator to beam: a stud up through the tube
    bolts(s, 12, [at(x, y, z + 50) for x, y, z in _ins_feet()], grip=50, L=65, nut=False)

    # ------------------------------------------------ line side: capacitor, arrester, transformers
    can, porc, stud_ = surge_capacitor()
    qc = [at(x, Y_CAP, SH) for x in PH]
    add("Surge capacitor can, 0.25 microfarad", can, qc, g="earth", mat="304L", kind="buy", mass=11.0, note="Slopes off the front of a lightning surge so it cannot pile up across the first turns of the stator winding.")
    add("Surge capacitor bushing", porc, qc, mat="PORCELAIN", kind="buy")
    add("Surge capacitor terminal", stud_, qc, g="phases", mat="BRONZE", kind="buy")
    body, foot, cap = surge_arrester()
    qa = [at(x, Y_ARR, SH, rz=90) for x in PH]
    add("Surge arrester 18 kV, station class", body, qa, mat="SILICONE", kind="buy", mass=6.8, note="Zinc oxide discs. Holds the voltage at the winding to about 43 kV. Rated for full line voltage to earth, which it sees during an earth fault.")
    add("Surge arrester base", foot, qa, g="earth", mat="A356", kind="buy")
    add("Surge arrester top terminal", cap, qa, g="phases", mat="A356", kind="buy")
    bolts(s, 12, [q * at(*(60 * math.cos(math.radians(a)), 60 * math.sin(math.radians(a)), 12)) for q in qa for a in (120, 240)], grip=14.5)
    bolts(s, 10, [q * at(-185, 0, 4) for q in qc], grip=6.5)
    bolts(s, 10, [q * at(185, 0, 7) for q in qc], grip=9.5)

    def c_strap(h):
        st = extrude_poly([(-20, 0), (28, 0), (28, h), (-20, h), (-20, h - 4), (24, h - 4), (24, 4), (-20, 4)], 40.0).moved(Location(Plane(origin=(-20, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
        return holes(holes(st, at(0, 0, 4), 17, 6), at(0, 0, h), 13.5, 6)
    for nm, y, z in (("capacitor", Y_CAP, SH + 396), ("arrester", Y_ARR, SH + 286)):
        add(f"Copper strap, bus to {nm}", c_strap(ZL - 5 - z), [at(x, y, z) for x in PH], g="phases", mat="CU-AG", note="Short and wide: a long lead would add voltage during a fast surge.")
        bolts(s, 12, [at(x, y, ZL + 5) for x in PH], grip=14)
        many(s, "N-M16", "Hex nut M16, ISO 4032", lambda: hex_nut(16), [at(x, y, z + 4) for x in PH], mat="8.8", kind="std")
    ct = window_ct()
    ctl = [at(x, y, ZL) for x in PH for y in Y_CTL]
    ctn = [at(x, y, ZN) for x in PH for y in Y_CTN]
    add("Window current transformer 2000:5, 15 kV class", ct, ctl + ctn, mat="RESIN", kind="buy", mass=24.0,
        note="The bar is its primary winding. Two per phase each side: one feeds the differential and protection relays, the other metering and the voltage regulator.")
    zs = ZL - CT_FEET - SH
    stool = extrude_poly([(-175, 0), (-136, 0), (-136, zs - 6), (136, zs - 6), (136, 0), (175, 0), (175, 6), (142, 6), (142, zs), (-142, zs), (-142, 6), (-175, 6)], 270).moved(Location(Plane(origin=(0, 135, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))))
    ym = sum(Y_CTL) / 2
    foot4 = [(a, b) for a in (-CT_BOLT, CT_BOLT) for b in (-38.5, 38.5)]
    stool = holes(stool, [at(a, y - ym + b, zs) for y in Y_CTL for a, b in foot4], 13.5, 8)
    stool = holes(stool, [at(sg * 157, b, 6) for sg in (-1, 1) for b in (-90, 90)], 11, 8)
    add("Current transformer stool, glass polyester", stool, [at(x, ym, SH) for x in PH], mat="GPO3", note="Insulating, so no earthed steel comes near the bars.")
    bolts(s, 12, [q * at(a, b, -113) for q in ctl for a, b in foot4], grip=52)
    bolts(s, 10, [at(x + sg * 157, ym + b, SH + 6) for x in PH for sg in (-1, 1) for b in (-90, 90)], grip=8.5)
    ymn = sum(Y_CTN) / 2
    plate = holes(box(-142, 142, -142, 142, -6, 0), [at(a, y - ymn + b, 0) for y in Y_CTN for a, b in foot4], 13.5, 8)
    add("Neutral current transformer plate", plate, [at(x, ymn, ZN - CT_FEET) for x in PH], g="earth", mat="HDG")
    bolts(s, 12, [q * at(a, b, -113) for q in ctn for a, b in foot4], grip=52)
    # earth strip on the shelf
    strip = [box(-4560, -2790, 2932, 2972, SH, SH + 4)]
    add("Surge earth strip 40 x 4", cut(strip[0], cyl(14, 20, "z", -2812, 2952, SH - 5)), mat="CU", g="earth", note="Takes surge current straight from the arresters and capacitors to the earth bar.")
    add("Earth tab, capacitor", holes(box(-13, 13, -30, 276, 0, 3), [at(0, 0, 3), at(0, 256, 3)], 11, 6), [at(x + 185, Y_CAP, SH + 4) for x in PH], mat="CU", g="earth")
    tab = extrude_poly([(-24, 0), (20, 0), (20, 3), (-21, 3), (-21, 11), (-62, 11), (-62, 8), (-24, 8)], 36).moved(Location(Plane(origin=(-18, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    add("Earth tab, arrester", holes(tab, at(0, -42, 11), 13.5, 6), [at(x, 2952, SH + 4) for x in PH], mat="CU", g="earth")
    bolts(s, 12, [at(x, Y_ARR + 60, SH + 15) for x in PH], grip=17.5)

    # ------------------------------------------------ cable lugs and terminations
    for p, x in enumerate(PH):
        a = extrude_poly([(-40, -10), (50, -10), (50, -100), (60, -100), (60, 0), (-40, 0)], Y_BARL - 3345).moved(Location(Plane(origin=(0, Y_BARL, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))))
        a = holes(a, [at(u, v, 0) for u, v in ang], 13.5, 12)
        ys = [g + SHIFT[2 - p] for g in GROUPS]
        a = cut(a, *[cyl(13.5, 30, "x", 40, y, Z_LUG - ZL + 5 + dz) for y in ys for dz in LUG_HOLES])
        add(f"Cable terminal angle, phase {PHASE[p]}", a, at(x, 0, ZL - 5), g=PHASE[p], mat="CU-AG", note="Two 750 kcmil cables a phase bolt to the hanging leg.")
        lq = [at(x + X_LUG, y, Z_LUG) for y in ys]
        many(s, "EL-LUG-750", "Compression lug, 750 kcmil, two hole", lug, lq, mat="CU-AG", kind="buy")
        live[PHASE[p]] += [("lug", lug().moved(q)) for q in lq]
        many(s, "EL-TERM-750", "Cable termination 15 kV, 750 kcmil", lambda: termination(46.0, 360.0), [q * at(17, 0, 82) for q in lq], mat="COLDSHRINK", kind="buy", mass=1.3,
             note="Smooths the electric field where the cable's earthed screen stops. Without it the insulation would break down at the cut edge.")
        bolts(s, 12, [frame((x + X_LUG + 9, y, Z_LUG + dz), (1, 0, 0)) for y in ys for dz in LUG_HOLES], grip=19)
    bolts(s, 12, [at(x + a, b, ZL + 5) for x in PH for a, b in ang], grip=20)
    ball = fuse(rod(12, 34), Solid.make_sphere(12.5).moved(at(z=40)), rod(26, 5))
    bar_ball = [at(x + 28, Y_TAP - 34, ZL + 5) for x in PH]
    add("Earthing ball stud", ball, bar_ball, g="phases", mat="CU-AG", kind="buy", note="Before anyone works on the bars, a portable earth cable is clamped on here.")
    # taps to the voltage transformers
    tl = lambda: cut(fuse(box(-31, 14, -13, 13, 0, 4), rod(16, 34).moved(at(-22, 0, 2))), cyl(12.5, 20, "z", 0, 0, -5))
    for p, (x, zt_, yv) in enumerate(zip(PH, (2446.0, 2546.0, 2646.0), Y_VT)):
        xa = x - 28 - 22
        add(f"Lead to voltage transformer, phase {PHASE[p]}", cable([(xa, Y_TAP, ZL + 41), (xa, Y_TAP, zt_), (X_VT, Y_TAP, zt_), (X_VT, yv, zt_), (X_VT, yv, SH + 150)], 20.0, [45, 45, 45]), mat="MV-CABLE", kind="buy",
            note="Fully insulated 15 kV lead, spaced clear of the other phases.")
    many(s, "EL-LUG-TAP", "Tap lug", tl, [at(x - 28, Y_TAP, ZL + 5) for x in PH], mat="CU-AG", kind="buy")
    bolts(s, 12, [at(x - 28, Y_TAP, ZL + 9) for x in PH], grip=14)
    add("Wall bushing, voltage transformer lead", wall_bushing(), [at(X_VT, y, SH) for y in Y_VT], mat="RESIN", kind="buy")

    neutral(s, add)
    truck(s, add)
    skin(s, add, screws)
    duct(s, add)
    return live, earth


def in_block(x, y):
    """True over the foundation block and its soft joint; the slab designer's own rule, so both models agree."""
    (x0, x1), (y0, y1), _ = W.BLOCK
    return x0 - W.JOINT < x < x1 + W.JOINT and y0 - W.JOINT < y < y1 + W.JOINT


def anchors(s: Sub, d, pts, seat):
    """Stud set in resin, washer and nut on a base plate. The structure model drills the slab for every stud drawn below its surface."""
    up, deep = seat + ISO[d][5] + ISO[d][3] + 2.5 * ISO[d][0], 8.0 * d
    slab, block = [p for p in pts if not in_block(*p)], [p for p in pts if in_block(*p)]
    SLAB_BOLTS.extend((x, y, d) for x, y in slab)
    many(s, f"EL-ANCHOR-M{d}x{up + deep:.0f}", f"Anchor stud M{d} x {up + deep:.0f}, set in the slab with resin", lambda: stud(d, up + deep), [at(x, y, -deep) for x, y in slab], mat="A193", kind="std", note=f"Set {deep:.0f} mm deep.")
    many(s, f"EL-ANCHOR-M{d}x{up:.0f}-B", f"Anchor stud M{d}, set in the foundation block with resin", lambda: stud(d, up), [at(x, y, 0) for x, y in block], mat="A193", kind="std", note=f"Drawn from the surface up. Set {deep:.0f} mm deep.")
    many(s, f"W-M{d}", f"Washer M{d}, ISO 7089", lambda: washer(d), [at(x, y, seat) for x, y in pts], mat="8.8", kind="std")
    many(s, f"N-M{d}", f"Hex nut M{d}, ISO 4032", lambda: hex_nut(d), [at(x, y, seat + ISO[d][5]) for x, y in pts], mat="8.8", kind="std")


SLAB_BOLTS = []                                             # x, y, size of every anchor in the slab, for the edge distance check


# ================================================================ neutral earthing
def neutral(s: Sub, add):
    s.say("Fitting the neutral earthing transformer. It limits an earth fault to about 10 amps, so the stator core is not burned.")
    xn, yn = -4150.0, 3345.0
    # strap from the star point, bolted link, strap to the transformer
    up = extrude_poly([(3040, -6), (3120, -6), (3120, -350), (3126, -350), (3126, 0), (3040, 0)], 50).moved(Location(Plane(origin=(xn - 25, 0, ZN + 5), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    up = holes(up, [at(xn + a, 3080, ZN + 5) for a in (-14, 14)], 13.5, 10)
    z1, zt = ZN - 5 - 340, 790.0
    lk = [z1 + 25, z1 + 60]
    up = cut(up, *[cyl(11, 20, "y", xn, 3112, z) for z in lk])
    add("Neutral strap, upper", up, g="N", mat="CU-AG")
    bolts(s, 12, [at(xn + a, 3080, ZN + 15) for a in (-14, 14)], grip=16)
    dn = extrude_poly([(3120, zt), (yn - 106, zt), (yn - 106, zt + 6), (3126, zt + 6), (3126, z1 - 90), (3120, z1 - 90)], 50).moved(Location(Plane(origin=(xn - 25, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    lk2 = [z1 - 115, z1 - 150]
    dn = holes(cut(dn, *[cyl(11, 20, "y", xn, 3112, z) for z in lk2]), at(xn, yn - 130, zt + 6), 13.5, 10)
    add("Neutral strap, lower", dn, g="N", mat="CU-AG")
    lnk = cut(box(xn - 25, xn + 25, 3126, 3132, z1 - 170, z1 + 80), *[cyl(11, 20, "y", xn, 3118, z) for z in (*lk, *lk2)])
    add("Neutral isolating link", lnk, g="N", mat="CU-AG", explode=(0, 300, 0), note="Take this out to test the stator insulation without disconnecting the transformer.")
    bolts(s, 10, [frame((xn, 3132, z), (0, 1, 0)) for z in (*lk, *lk2)], grip=12)
    # transformer: two cast coils on a two leg core
    z0 = ZF
    feet = fuse(*[_chan((xn - 260, yn + sg * 95, z0 + 40), (xn + 260, yn + sg * 95, z0 + 40), 80, 45, 7, 5) for sg in (-1, 1)], *[box(xn + sg * 215 - 25, xn + sg * 215 + 25, yn - 95, yn + 95, z0, z0 + 6) for sg in (-1, 1)])
    add("Earthing transformer feet", feet, mat="HDG", kind="buy")
    zc = z0 + 80
    core = cut(box(xn - 190, xn + 190, yn - 50, yn + 50, zc, zc + 640), box(xn - 80, xn + 80, yn - 60, yn + 60, zc + 100, zc + 540))
    add("Earthing transformer core", core, mat="LAM", kind="buy")
    coil = fuse(cut(rod(254, 410), box(-57, 57, -52, 52, -1, 411)), cut(box(-30, 30, -150, -80, 330, 410), box(-57, 57, -52, 52, 300, 420)), box(-24, 24, 80, 146, 250, 300))
    coil = cut(coil, box(-57, 57, -52, 52, -1, 411), cyl(10, 30, "z", 0, -125, 385))
    add("Earthing transformer coil, cast resin", coil, [at(xn + sg * 135, yn, zc + 115) for sg in (-1, 1)], mat="RESIN", kind="buy", mass=62.0,
        note="50 kVA, 13.8 kV to 240 V, dry type. It works for less than a minute at a time.")
    clamp = lambda z: Compound(children=[_chan((xn - 200, yn + sg * 50, z), (xn + 200, yn + sg * 50, z), 80, 40, 6, 5) if sg > 0 else _chan((xn + 200, yn - 50, z), (xn - 200, yn - 50, z), 80, 40, 6, 5) for sg in (-1, 1)])
    add("Core clamp", clamp(zc + 592), mat="HDG", kind="buy")
    # high voltage link from the strap to both coils
    zb = zc + 115 + 410
    bus = box(xn - 160, xn + 160, yn - 145, yn - 107, zb, zb + 6)
    post = cyl(20, zt - zb - 6, "z", xn, yn - 130, zb + 6)
    add("High voltage terminal bar", holes(fuse(bus, post), [at(xn + sg * 135, yn - 125, zb + 6) for sg in (-1, 1)], 11, 10), g="N", mat="CU-AG", kind="buy")
    bolts(s, 10, [at(xn + sg * 135, yn - 125, zb + 6) for sg in (-1, 1)], L=25, nut=False)
    # secondary resistor in its ventilated box
    rx0, rx1, ry0, ry1, rz1 = -3560.0, -2860.0, 3000.0, 3600.0, 900.0
    shell_ = cut(tray_box(rx0, rx1, ry0, ry1, ZF, rz1, 2.0, "y+"), *[box(rx0 - 5, rx0 + 8, y - 90, y + 90, z - 60, z + 60) for y in (3150, 3440) for z in (260, 780)],
                 *[box(rx1 - 8, rx1 + 5, y - 90, y + 90, z - 60, z + 60) for y in (3150, 3440) for z in (260, 780)], *[cyl(24, 20, "z", x, 3090, rz1 - 10) for x in (-3420, -3300)])
    add("Resistor cabinet", shell_, mat="GALV", g="earth", kind="buy")
    lv = [Location(Plane(origin=(rx0, y, z), x_dir=(0, -1, 0), z_dir=(-1, 0, 0))) for y in (3150, 3440) for z in (260, 780)]
    lv += [Location(Plane(origin=(rx1, y, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0))) for y in (3150, 3440) for z in (260, 780)]
    many(s, "EL-LOUVRE-220", "Louvre 220 x 160", lambda: louvre(220.0, 160.0, 6), lv, mat="GALV", kind="buy")
    el = extrude_poly([(-230, -75), (230, -75), (230, 75), (-230, 75)], 1.6)
    slots = [box(-200 + i * 40, -194 + i * 40, (-80 if i % 2 else -45), (45 if i % 2 else 80), -1, 3) for i in range(11)]
    el = cut(el, *slots)
    pl = [Location(Plane(origin=(-3210, ry0 + 90 + 30 * i, z), x_dir=(1, 0, 0), z_dir=(0, -1, 0))) for z in (390.0, 640.0) for i in range(15)]
    add("Resistor grid, stainless steel", el, pl, mat="304L", kind="buy", note="0.24 ohm in total. Turns up to 80 kW into heat for the second or so it takes the breaker to trip.")
    fr = [box(-3210 + sg * 250 - 15, -3210 + sg * 250 + 15, y, y + 5, ZF + 2, 740) for sg in (-1, 1) for y in (ry0 + 60, ry0 + 540)]
    add("Resistor frame", Compound(children=fr), mat="304L", kind="buy")
    # cables from the secondary to the resistor
    zl_ = zc + 115 + 275
    for k, (xa, xb) in enumerate(((xn - 135, -3420.0), (xn + 135, -3300.0))):
        zs, ya = 1045.0 + 45 * k, yn + 180
        add(f"Cable, transformer to resistor {k + 1}", cable([(xa, ya, zl_ + 48), (xa, ya, zs), (xb, ya, zs), (xb, 3090, zs), (xb, 3090, 800)], 19.0, 75.0), mat="LV-CABLE", kind="buy")
        many(s, "EL-LUG-40", "Cable lug, 4/0 AWG, one hole", lambda: lug(21.0, 40.0, 30.0, 6.0, 48.0, 13.0, 0.0), frame((xa, yn + 166, zl_), (0, 0, 1), (0, 1, 0)) * at(0, 0, 0), mat="CU-AG", kind="buy")
        many(s, "EL-GLAND-19", "Cable gland for 19 mm cable", lambda: gland(19.0, 2.0), at(xb, 3090, rz1), mat="BRONZE", kind="buy")
    front = pan(rx1 - rx0, rz1 - ZF, 2.0, 20.0, [(0, 0, 300, 200)])
    add("Resistor cabinet front", front, frame(((rx0 + rx1) / 2, ry1 + 20, (rz1 + ZF) / 2), (0, 1, 0), (-1, 0, 0)), mat="GALV", kind="buy", cover=True, explode=E_OUT)
    many(s, "EL-LOUVRE-340", "Louvre 340 x 240", lambda: louvre(340.0, 240.0, 9), frame(((rx0 + rx1) / 2, ry1 + 20, (rz1 + ZF) / 2), (0, 1, 0), (-1, 0, 0)), mat="GALV", kind="buy", cover=True, explode=E_OUT)
    # earth bar on the sill, and the link from the shelf
    eb = holes(box(-4570, -2800, FY[0] + 25, FY[0] + 31, 156, 196), [frame((x, FY[0] + 31, 176), (0, 1, 0)) for x in (-4500, -3960, -3420, -2880, -2830)], 11, 10)
    add("Cubicle earth bar 40 x 6", eb, mat="CU", g="earth", note="Everything metal in the cubicle is tied to this bar, and the bar to the buried ring at two places.")
    add("Earth cable, shelf to earth bar", cable([(-2812, 2952, SH + 4), (-2812, 2952, 1620), (-2812, 2700, 1620), (-2812, 2700, 176), (-2812, FY[0] + 31, 176)], 13.4, [90, 90, 22]), mat="CU", kind="buy")
    box_ = enclosure(400.0, 420.0, 180.0)
    q = Location(Plane(origin=(X1 - 80.5, 3120, 2040), x_dir=(0, 1, 0), z_dir=(0, 0, 1)))
    for nm, sh, m in zip(("body", "door", "mounting plate", "rails", "terminals"), box_, ("PANEL", "PANEL", "GALV", "GALV", "BLACKBOX")):
        add(f"Instrument terminal box: {nm}", sh, q, mat=m, kind="buy", note="Secondary wires of the current and voltage transformers end here. Has shorting blocks, so a relay can be unplugged under load.")


# ================================================================ voltage transformer truck
def truck(s: Sub, add):
    s.say("Voltage transformers go in on a truck, so their fuses can be changed with the truck pulled out and dead.")
    q = at(X0 + 32, 3200, ZF)                                   # truck origin: front plate, middle, floor
    E = (-900, 0, 0)
    fr = fuse(*[_hss((20, y, 112), (300, y, 112), 30.0, 3.0) for y in (-440, 440)], *[_hss((x, -455, 112), (x, 455, 112), 30.0, 3.0) for x in (20, 300)], box(4, 316, -455, 455, 127, 131))
    add("Voltage transformer truck frame", fr, q, g="earth", mat="GALV", explode=E)
    whl = fuse(rod(90, 28), rod(40, 34)).moved(at(rx=90))
    add("Truck wheel", whl, [q * at(x, y + 17, 47) for x in (62, 258) for y in (-430, 430)], mat="GJS-400", kind="buy", explode=E)
    front = cut(pan(960, 838, 2.0, 18.0), box(-130, 130, 180, 320, -30, 5))
    qf = q * Location(Plane(origin=(-2, 0, 551), x_dir=(0, -1, 0), z_dir=(-1, 0, 0)))
    add("Truck front plate", front, qf, g="earth", mat="PANEL", explode=E)
    add("Truck window", box(-140, 140, 170, 330, -8, -2.2), qf, mat="GLASS", explode=E)
    many(s, "EL-PULL", "Pull handle", pull_handle, [qf * at(sg * 330, -60, 0) for sg in (-1, 1)], mat="A2-70", kind="buy", explode=E)
    vt, vb = voltage_transformer(270.0)
    qv = [q * at(165, y - 3200, 131) for y in Y_VT]
    add("Voltage transformer 14,400:120 V, cast resin", vt, qv, mat="RESIN", kind="buy", mass=33.0, explode=E,
        note="Rated for full line voltage although connected to earth: when one phase has an earth fault the other two rise to 13.8 kV. Feeds the relays, voltage regulator, meters and synchroniser.")
    add("Voltage transformer base", vb, qv, mat="GALV", kind="buy", explode=E)
    zf0 = 131 + 304                                             # top of the transformer terminals above the floor
    pnl = box(318, 330, -450, 450, 131, 960)
    ys = [y - 3200 for y in Y_VT]
    zu = zf0 + 380
    pnl = cut(pnl, *[cyl(13, 30, "x", 310, y, z) for y in ys for z in (zf0 + 40, zu)])
    add("Fuse panel, glass polyester", pnl, q, mat="GPO3", explode=E, note="Insulating board that carries the fuses and the plug-in contacts.")
    add("Fuse 15 kV, 1 A, current limiting", rod(41, 248), [q * at(272, y, zf0 + 26) for y in ys], mat="EPOXY", kind="buy", explode=E, finish="white")
    add("Fuse end cap", rod(43.5, 26), [q * at(272, y, z) for y in ys for z in (zf0, zf0 + 274)], mat="CU-AG", kind="buy", explode=E)
    lnk = fuse(box(212, 318, -15, 15, zf0 - 4, zf0), box(314, 318, -15, 15, zf0 - 4, zf0 + 56))
    add("Link, transformer to fuse", cut(lnk, cyl(12, 20, "x", 306, 0, zf0 + 40)), [q * at(0, y, 0) for y in ys], mat="CU-AG", kind="buy", explode=E)
    top = fuse(box(250, 318, -15, 15, zf0 + 300, zf0 + 304), box(314, 318, -15, 15, zf0 + 300, zu + 24))
    add("Link, fuse to plug-in contact", cut(top, cyl(12.5, 20, "x", 306, 0, zu)), [q * at(0, y, 0) for y in ys], g="phases", mat="CU-AG", kind="buy", explode=E)
    blade = fuse(cyl(12, 26, "x", 304, 0, zu), box(330, 388, -20, 20, zu - 5, zu + 5))
    add("Plug-in contact blade", blade, [q * at(0, y, 0) for y in ys], g="phases", mat="CU-AG", kind="buy", explode=E)
    # fixed side: jaws on an insulating back plate, risers to the shelf bushings
    xb = X0 + 32 + 398                                          # face of the back plate toward the truck
    zj = ZF + zu
    add("Contact back plate, glass polyester", box(xb, xb + 12, 2690, 3710, 480, 1700), mat="GPO3")
    jaw = cut(box(-46, 0, -24, 24, -20, 20), box(-50, -8, -30, 30, -5, 5))
    add("Fixed contact jaw", jaw, [at(xb, y, zj) for y in Y_VT], g="phases", mat="CU-AG", kind="buy")
    ztop = SH - 150
    rz = box(-6, 0, -15, 15, 20, ztop - zj)
    add("Riser, contact to bushing", rz, [at(xb, y, zj) for y in Y_VT], g="phases", mat="CU")
    rail = angle(40, 40, 4, 380)
    add("Truck guide rail", rail, [Location(Plane(origin=(X0 + 70, y, ZF), x_dir=(0, sg, 0), z_dir=(1, 0, 0))) if sg > 0 else Location(Plane(origin=(X0 + 450, y, ZF), x_dir=(0, -1, 0), z_dir=(-1, 0, 0))) for y, sg in ((3200 + 462, 1), (3200 - 462, -1))], mat="GALV")


# ================================================================ panels, doors, roof
def skin(s: Sub, add, screws):
    t = 2.5
    # generator side: two flat sheets screwed to the frame, the wide one with the bus opening
    for nm, a, b, op in (("beside the bus duct", X0, FX[1] - 0.5, None), ("round the bus duct", FX[1] + 0.5, X1, (DUCT[0] + 20, DUCT[1] - 20, DUCT[2] + 20, DUCT[3] - 20))):
        sh = box(a, b, Y0, Y0 + t, 155, 2756)
        if op:
            sh = cut(sh, box(op[0], op[1], Y0 - 5, Y0 + 9, op[2], op[3]), *[cyl(11, 12, "y", x, Y0 - 5, z) for x, z in flange_bolts()])
        sh = holes(sh, [frame((x, Y0, z), (0, -1, 0)) for x, z in screws if a < x < b and z < 2750], 9, 6)
        add(f"Cubicle panel, generator side, {nm}", sh, mat="PANEL", g="earth", finish="green", explode=(0, -500, 0))
    use = [(x, z) for x, z in screws if z < 2750]
    many(s, "EL-SPACER-3", "Sealing washer M8", lambda: tube(24, 8.4, 3.0), [frame((x, Y0 + t, z), (0, 1, 0)) for x, z in use], mat="RUBBER", kind="std")
    bolts(s, 8, [frame((x, Y0, z), (0, -1, 0)) for x, z in use], L=20, grip=0, nut=False)
    # doors and covers
    lo, hi = (155.0, 1868.0), (1872.0, 2756.0)
    handles, hinges = [], []

    def leaf(name, side, u0, u1, zz, hinge_at, op=(), n=3, latch=1, note="", ex=None):
        w, h = u1 - u0, zz[1] - zz[0]
        q = on(side, (u0 + u1) / 2, (zz[0] + zz[1]) / 2)
        add(name, pan(w, h, 2.0, 22.0, op), q, mat="PANEL", g="earth", cover=True, finish="green", note=note, explode=ex or {"+Y": E_OUT, "-X": E_L, "+X": E_R}[side])
        sg = SIDE[side][1][0] + SIDE[side][1][1]                 # local x against the global axis
        e = 1 if (hinge_at == "+") == (sg > 0) else -1
        hinges.extend((side, q * at(e * (w / 2 - 24), (i - (n - 1) / 2) * (h - 260) / max(1, n - 1) if n > 1 else 0, 0)) for i in range(n))
        handles.extend((side, q * at(-e * (w / 2 - 45), 0 if latch == 1 else (j - 0.5) * h * 0.55, 0)) for j in range(latch))
        return q
    ed = [-4622.0, -3981.5, -3341.0, -2700.0]
    glass, lvs = [], []
    for i in range(3):
        a, b = ed[i] + 1.0, ed[i + 1] - 1.0
        op = [(0, -560, 320, 220)] if i != 1 else [(0, 250, 260, 180)]
        q = leaf(f"Neutral side door {i + 1}", "+Y", a, b, lo, "+" if i < 2 else "-", op, note="Key interlocked with the generator breaker: it opens only with the set stopped and earthed.")
        (lvs if i != 1 else glass).append((q * at(0, -560 if i != 1 else 250, 0), "+Y"))
        q = leaf(f"Line side door {i + 1}", "+Y", a, b, hi, "+" if i < 2 else "-", [(0, 270, 320, 220)] if i != 1 else (), n=2)
        if i != 1:
            lvs.append((q * at(0, 270, 0), "+Y"))
    leaf("Cover, voltage transformer cell, lower", "+Y", X0, ed[0] - 1.0, lo, "-", n=2)
    leaf("Cover, voltage transformer cell, upper", "+Y", X0, ed[0] - 1.0, hi, "-", n=2)
    ye = (Y0 + 3.0, 3189.0, 3776.0)
    for j in range(2):
        z = leaf(f"Truck door {j + 1}", "-X", ye[j] + (1 if j else 0), ye[j + 1] - (0 if j else 1), lo, "-" if j == 0 else "+", [(0, 330, 260, 180)] if j == 0 else ())
        if j == 0:
            glass.append((z * at(0, 330, 0), "-X"))
    leaf("Upper cover, truck end", "-X", ye[0], ye[2], hi, "-", n=2, latch=2)
    # the other end stands against the enclosure's landing: two fixed panels, screwed to the frame through spacers
    for nm, zz, op, rows in (("lower", lo, [(-290, -560, 320, 220), (290, -560, 320, 220)], (250.0, 700.0, 1150.0, 1600.0)), ("upper", hi, (), (1960.0, 2320.0, 2680.0))):
        z = on("+X", (ye[0] + ye[2]) / 2, sum(zz) / 2)
        w, h = ye[2] - ye[0], zz[1] - zz[0]
        pts = [(y, v) for y in FY for v in rows]
        mine = [q_ for q_ in end_screws() if zz[0] < q_[1] < zz[1]]
        sh = holes(pan(w, h, 2.0, 22.0, op), [at(y - (ye[0] + ye[2]) / 2, v - sum(zz) / 2, 0) for y, v in mine], 9, 3)
        add(f"End panel, {nm}", sh, z, mat="PANEL", g="earth", cover=True, finish="green", explode=E_R, note="Fixed, no door: the landing of the enclosure is close to this end.")
        for a, b, *_ in op:
            lvs.append((z * at(a, b, 0), "+X"))
    ln = X1 - 2.0 - (FX[2] + 25.0)
    many(s, "EL-SPACER-END", "Spacer tube, end panel", lambda: tube(20, 9, ln), [frame((X1 - 2.0 - ln, y, v), (1, 0, 0)) for y, v in end_screws()], mat="GALV")
    bolts(Covers(s, E_R), 8, [frame((X1, y, v), (1, 0, 0)) for y, v in end_screws()], L=50, nut=False)
    ex = {"+Y": E_OUT, "-X": E_L, "+X": E_R}
    for side in ("+Y", "-X", "+X"):
        many(s, f"EL-HINGE{side}", "Door hinge", hinge, [q for d, q in hinges if d == side], mat="A2-70", kind="buy", cover=True, explode=ex[side])
        many(s, f"EL-HANDLE{side}", "Latch handle with padlock hasp", swing_handle, [q for d, q in handles if d == side], mat="A356", kind="buy", cover=True, finish="black", explode=ex[side])
        many(s, f"EL-LOUVRE-340{side}", "Louvre 340 x 240 with insect screen", lambda: louvre(340.0, 240.0, 9), [q for q, d in lvs if d == side], mat="GALV", kind="buy", cover=True, explode=ex[side])
        many(s, f"EL-WINDOW{side}", "Inspection window", lambda: box(-145, 145, -105, 105, -8, -2.2), [q for q, d in glass if d == side], mat="GLASS", kind="buy", cover=True, explode=ex[side])
    # roof: a cap with turned down edges, sloping toward the generator side
    zu = lambda y: 2806.0 + (y - 2560.0) * 30.0 / 1300.0
    prof = lambda d, zb: [(2560.0 + d, zb), (3860.0 - d, zb), (3860.0 - d, zu(3860.0 - d) + 3 - d), (2560.0 + d, zu(2560.0 + d) + 3 - d)]
    ex_ = lambda pts, a, b: extrude_poly(pts, b - a).moved(Location(Plane(origin=(a, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))))
    cx0, cx1, cy0, cy1 = -4420.0, -3240.0, 3290.0, 3710.0
    roof = cut(ex_(prof(0, 2760.0), X0 - 40, X1 + 40), ex_(prof(3.0, 2750.0), X0 - 37, X1 + 37), box(cx0, cx1, cy0, cy1, 2700, 2900))
    add("Cubicle roof", roof, mat="PANEL", g="earth", cover=True, finish="green", explode=E_UP, note="Falls 30 mm toward the generator side. The gap behind the turned down edge is the warm air outlet.")
    for y, w in ((FY[0], 40.0), (FY[1], 40.0)):
        zt = zu(y - 20 if y < 3000 else y - 20)
        add("Roof bearer", box(X0 + 32, X1 - 32, y - 20, y + 20, ZT, zt), mat="A36", explode=E_UP)
    curb = cut(box(cx0 - 4, cx1 + 4, cy0 - 4, cy1 + 4, 2780, Z_GLAND - 6), box(cx0, cx1, cy0, cy1, 2700, 2990), ex_([(2500, 2600), (3900, 2600), (3900, zu(3900) + 3), (2500, zu(2500) + 3)], X0, X1))
    lip = cut(box(cx0 - 34, cx1 + 34, cy0 - 34, cy1 + 34, Z_GLAND - 10, Z_GLAND - 6), box(cx0, cx1, cy0, cy1, 2700, 2990))
    ring = [(x, y) for x in np.linspace(cx0 - 18, cx1 + 18, 7) for y in (cy0 - 18, cy1 + 18)] + [(x, y) for x in (cx0 - 18, cx1 + 18) for y in np.linspace(cy0 - 18, cy1 + 18, 4)[1:-1]]
    curb = holes(fuse(curb, lip), [at(x, y, Z_GLAND - 6) for x, y in ring], 9, 8)
    add("Cable entry curb", curb, mat="PANEL", finish="green", g="earth", cover=True, explode=E_UP)
    gp = box(cx0 - 34, cx1 + 34, cy0 - 34, cy1 + 34, Z_GLAND - 6, Z_GLAND)
    gp = holes(holes(gp, [at(x, y, Z_GLAND) for x, y in ring], 9, 8), [at(x, y, Z_GLAND) for _, _, x, y in _ends()], gland_hole(46.0), 8)
    add("Cable entry plate, aluminium", gp, mat="AL5052", g="earth", note="Aluminium, not steel: one cable passing alone through a steel plate would heat it by eddy currents.")
    bolts(s, 8, [at(x, y, Z_GLAND) for x, y in ring], grip=10, L=25)
    many(s, "EL-GLAND-46", "Cable gland for 46 mm cable, aluminium", lambda: gland(46.0), [at(x, y, Z_GLAND) for _, _, x, y in _ends()], mat="6061", kind="buy")
    many(s, "EL-EYE", "Lifting eye M16", lifting_eye, [at(x, y, zu(y + 16) + 3) for x in (X0 + 90, X1 - 90) for y in (FY[0], FY[1])], mat="A105", kind="buy", explode=E_UP)
    ht = fuse(box(-200, 200, -30, 30, 0, 4), box(-180, 180, -18, 18, 4, 60))
    add("Anti-condensation heater 250 W", ht, [at(-3400, 2760, ZF), at(-3000, 2760, ZF)], mat="GALV", kind="buy", note="On whenever the set is stopped, so damp cannot settle on the insulators.")


# ================================================================ bus duct
def flange_bolts():
    x0, x1, z0, z1 = DUCT
    xs = np.linspace(x0 - 20, x1 + 20, 10)
    zs = np.linspace(z0 - 20, z1 + 20, 8)
    return [(float(x), float(z)) for x in xs for z in (z0 - 20, z1 + 20)] + [(float(x), float(z)) for x in (x0 - 20, x1 + 20) for z in zs[1:-1]]


def dog_places():
    """Clamp dogs round the generator end of the duct: placements with +X from the duct wall inward, +Z along the duct toward the cubicle, z = 0 on the duct's end face."""
    x0, x1, z0, z1 = DUCT
    y = Y_DUCT[0]
    out = [Location(Plane(origin=(x0, y, z), x_dir=(1, 0, 0), z_dir=(0, 1, 0))) for z in (1600.0, 1800.0, 2200.0, 2400.0)]
    out += [Location(Plane(origin=(x1, y, z), x_dir=(-1, 0, 0), z_dir=(0, 1, 0))) for z in (1600.0, 1800.0, 2200.0, 2400.0)]
    out += [Location(Plane(origin=(x, y, z0), x_dir=(0, 0, 1), z_dir=(0, 1, 0))) for x in (-4500.0, -4125.0, -3675.0, -3300.0)]
    return out + [Location(Plane(origin=(x, y, z1), x_dir=(0, 0, -1), z_dir=(0, 1, 0))) for x in (-4500.0, -4125.0, -3675.0, -3300.0)]


def duct(s: Sub, add):
    s.say("Closing the bus duct between generator and cubicle, with an insulating seal plate that keeps room air out.")
    x0, x1, z0, z1 = DUCT
    a, b = Y_DUCT
    E = (0, -250, 0)
    t = 3.0
    # access hole on top and underneath to reach the flexible links
    h0, h1 = (x0 + 90, x1 - 90), (2110.0, 2470.0)
    ybolt = [(x, y) for x in np.linspace(h0[0] - 22, h0[1] + 22, 8) for y in (h1[0] - 22, h1[1] + 22)] + [(x, y) for x in (h0[0] - 22, h0[1] + 22) for y in (2230.0, 2350.0)]
    fl = lambda y0, y1: cut(box(x0 - 40, x1 + 40, y0, y1, z0 - 40, z1 + 40), box(x0 + t, x1 - t, y0 - 1, y1 + 1, z0 + t, z1 - t))
    body = cut(box(x0, x1, a, b, z0, z1), box(x0 + t, x1 - t, a - 1, b + 1, z0 + t, z1 - t))
    body = fuse(body, fl(b - 6, b), cut(box(x0 - 30, x1 + 30, a, a + 5, z0 - 30, z1 + 30), box(x0 + t, x1 - t, a - 1, a + 9, z0 + t, z1 - t)))
    zi = [frame((x, 2540.0, z1), (0, 0, 1)) for x in PH] + [frame((x, 2540.0, z0), (0, 0, -1)) for x in PH]
    body = cut(body, box(h0[0], h0[1], h1[0], h1[1], z0 - 5, z0 + 8), box(h0[0], h0[1], h1[0], h1[1], z1 - 8, z1 + 5))
    body = holes(body, [frame((x, b - 6, z), (0, -1, 0)) for x, z in flange_bolts()], 11, 8)
    body = holes(body, [at(x, y, z1) for x, y in ybolt], 9, 5)
    body = holes(body, [frame((x, y, z0), (0, 0, -1)) for x, y in ybolt], 9, 5)
    body = holes(body, zi, 13.5, 5)
    # the generator's terminal box has no bolt holes, only an 8 mm lip turned inward: dogs hook behind it, bolted to lugs in the duct
    dq = dog_places()
    body = _single(fuse(body, *[cut(box(2.0, 35.0, -20, 20, 0, 8), rod(9, 20).moved(at(23.0, 0, -5))).moved(w) for w in dq]))
    dog = cut(fuse(box(-12, 35, -20, 20, -30, -20), box(29, 35, -20, 20, -20, 0)), rod(9, 60).moved(at(23.0, 0, -50)))
    add("Clamp dog, glass polyester", dog, dq, mat="GPO3", explode=E, note="Hooks behind the lip of the generator's terminal box, so the generator needs no drilling. Not a conductor, and the rubber joint can still give. Reached through the access covers.")
    bolts(s, 8, [w * at(23.0, 0, 8) for w in dq], grip=38, grade="A2-70", explode=E)
    add("Duct joint, soft rubber", cut(box(x0 - 30, x1 + 30, a - 12, a, z0 - 30, z1 + 30), box(x0 + t, x1 - t, a - 13, a + 1, z0 + t, z1 - t)), mat="RUBBER", explode=E, note="Bonded to the duct and pressed against the generator's terminal box. The generator shakes a little and grows with heat; the cubicle must not feel it.")
    add("Bus duct housing, aluminium", body, mat="AL5052", g="earth", cover=True, explode=E, note="Aluminium because it is not magnetic: the bars' stray field would heat a steel duct.")
    for z, sg, nm in ((z1, 1, "top"), (z0, -1, "bottom")):
        c = holes(box(h0[0] - 40, h0[1] + 40, h1[0] - 40, h1[1] + 40, *((z, z + 3) if sg > 0 else (z - 3, z))), [frame((x, y, z + sg * 3), (0, 0, sg)) for x, y in ybolt], 9, 5)
        add(f"Access cover, {nm} of duct", c, mat="AL5052", g="earth", cover=True, explode=(0, 0, 500 * sg), note="Comes off to reach the flexible links and to put a torque wrench on their bolts.")
        bolts(Covers(s, (0, 0, 500 * sg)), 8, [frame((x, y, z + sg * 3), (0, 0, sg)) for x, y in ybolt], grip=6, L=25)
    # insulating seal plate, sandwiched between duct flange and cubicle wall
    sl = [box(x - 52, x + 52, 2580, 2610, z - 7, z + 7) for x in PH for z in (ZL, ZN)]
    seal = cut(box(x0 - 40, x1 + 40, b, Y0, z0 - 40, z1 + 40), *sl)
    seal = holes(seal, [frame((x, b, z), (0, -1, 0)) for x, z in flange_bolts()], 11, 14)
    add("Seal plate, glass polyester 12 mm", seal, mat="GPO3", explode=(0, -120, 0), note="Holds the bars and keeps air, or leaked gas, in the generator room from reaching the cubicle.")
    add("Bar grommet", cut(box(-62, 62, 0, 6, -17, 17), box(-50, 50, -1, 7, -5, 5)), [at(x, Y0 + 2.5, z) for x in PH for z in (ZL, ZN)], mat="FKM")
    fb = [(frame((x, b - 6, z), (0, -1, 0)), x) for x, z in flange_bolts()]
    bolts(s, 10, [q for q, x in fb if x > FX[1] + 25], grip=20.5)
    bolts(s, 10, [q for q, x in fb if x < FX[1] + 25], L=35, nut=False)
    many(s, "EL-SPACER-3B", "Sealing washer M10", lambda: tube(28, 10.4, 3.0), [frame((x, Y0 + 2.5, z), (0, 1, 0)) for x, z in flange_bolts() if x < FX[1] + 25], mat="RUBBER", kind="std")
    # supports inside the duct
    many(s, "EL-INS-152", "", post_insulator, [at(x, 2540, z1 - 3, rx=180) for x in PH] + [at(x, 2540, z0 + 3) for x in PH], mat="RESIN")
    bolts(s, 12, zi, grip=3, L=25, nut=False)
    zt, zb = z1 - 3 - 152, z0 + 3 + 152
    lo, up = bar_clamp()
    sp = zt - (ZL + 5) - 8
    many(s, "EL-CLAMP-A", "", lambda: lo, [at(x, 2540, ZL + 13, rx=180) for x in PH] + [at(x, 2540, ZN - 13) for x in PH], mat="A2-70")
    many(s, "EL-CLAMP-B", "", lambda: up, [at(x, 2540, ZL + 13, rx=180) for x in PH] + [at(x, 2540, ZN - 13) for x in PH], mat="A2-70")
    add("Insulator packer", tube(60, 13, sp), [at(x, 2540, ZL + 13) for x in PH] + [at(x, 2540, ZN - 13, rx=180) for x in PH], mat="6061")
    bolts(s, 8, [q * at(sg * 61, dy, 24) for q in [at(x, 2540, ZL + 13, rx=180) for x in PH] + [at(x, 2540, ZN - 13) for x in PH] for sg in (-1, 1) for dy in (-10, 10)], grip=24, L=35, nut=False, washers=False)

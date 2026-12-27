"""Outdoor support steel and the foundation: sizes, loads, strength, and the concrete block on its soil.

The first part holds the framing. The drawing (parts/structure.py) and the frame model below both read it from here.
Millimetres in the data, SI units inside the solver, which is the one in skid.py.

How the steel works. Columns carry cross beams bolted rigidly between them, so each pair of columns is a portal that resists
sideways wind across the package. Long beams lie on top of the portals, one over each row of columns, and the filter house sits
on those. Wind along the package goes into diagonal braces and knee braces.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from .. import layout as L
from ..kit import WSHAPE
from . import skid as K
from .skid import E, GRAV, Frame, Sec, plate_girder

# ================================================================ framing, mm
TOS = L.FILTER_HOUSE[2][0]                    # top of the long beams, Z 4350
YL, YR = L.COLUMNS_INLET[0][1], L.COLUMNS_INLET[1][1]      # column rows, -1750 and 2350
W12, W10C, W10B, W8, W6 = (306.0, 254.0, 14.6, 8.8, 15.0), WSHAPE["W10x49"], WSHAPE["W10x33"], WSHAPE["W8x31"], WSHAPE["W6x15"]     # first one is W12x53
SHAPE_NAME = {W12: "W12x53", W10C: "W10x49", W10B: "W10x33", W8: "W8x31", W6: "W6x15"}
CAP = 20.0                                    # cap and bearing plates under the long beams
Z_COL = TOS - W12[0] - CAP                    # top of the lower columns, Z 4024
BASE_T, GROUT_T = 30.0, 40.0
Z_FOOT = GROUT_T + BASE_T                     # columns start here

# One column of the layout is left out: at (2650, -1750) it would stand 300 mm in front of the left turbine room door and reach
# 77 mm into the engine removal opening. The left long beam overhangs from X = 600 instead.
LEFT_OUT = (2650.0, -1750.0)
COL_IN = [c for c in L.COLUMNS_INLET if c != LEFT_OUT]
X_F = 5115.0                                  # front stack columns: 35 mm aft of the layout's line, so they stand clear of the engine's way out (X 2300 to 4980)
COL_ST = [(X_F if x < 6000 else x, y) for x, y in L.COLUMNS_STACK]
PORTALS = (-6500.0, -2400.0, 600.0, 7400.0)   # cross beams between the two column rows. None at the front stack columns: the exhaust box is in the way


def foot_of(x):
    """Base plate of the column at x: its edges from the column centre (x0, x1, y0, y1) and its four bolts. The front stack columns
    have a narrow one that keeps out of the engine's way."""
    if x == X_F:
        return (-130.0, 150.0, -220.0, 220.0), [(a, c) for a in (-85.0, 85.0) for c in (-175.0, 175.0)]
    return (-210.0, 210.0, -210.0, 210.0), [(a, c) for a in (-150.0, 150.0) for c in (-150.0, 150.0)]


#  long beams on top: (name, y, x0, x1)
LONG = [("left inlet beam", YL, -7950.0, 2690.0), ("right inlet beam", YR, -7950.0, 2790.0), ("silencer beam", -1150.0, -2540.0, 740.0), ("silencer beam", 1150.0, -2540.0, 740.0),
        ("elbow beam", -1450.0, 460.0, 2447.0), ("elbow beam", 1450.0, 460.0, 2447.0),
        ("left stack beam", YL, 4583.0, 7540.0), ("right stack beam", YR, 4583.0, 9250.0), ("stack seat beam", -1450.0, 4726.4, 7540.0), ("stack seat beam", 1450.0, 4726.4, 9250.0)]
X_TIE, X_TB = 2560.0, 4710.0                  # cross beams at the same level as the long beams: end tie W10x33, stack beam W12x53
SILENCER_X = (-500.0, 600.0)                  # the silencer's own two support beams stand here
ELBOW_X = (1300.0, 2000.0)                    # brackets under the elbow side stiffeners, Z 4146
STACK_SEATS = [(x, y) for x in (5350.0, 6650.0) for y in (-1450.0, 1450.0)]     # stack support brackets land here, on slide plates at Z 4370
Z_SEAT = TOS + 20.0

# filter house platform, stair and the exhaust end landing, both floors at the same level
Z_JOIST = TOS + W6[0]
GRATE = 30.0
Z_FLOOR = Z_JOIST + GRATE                     # 4532; the filter house floor is at 4556
PLAT_F = (-7850.0, -6800.0, -2400.0, 3100.0)
JOIST_F = (-7850.0, -6860.0)                  # floor joists on the long beams, W6x15
HEAD_X, HEAD_Y = -8950.0, (2100.0, 3100.0)    # stair head: outer joist on two posts of its own
LAND = (7660.0, 9150.0, 1250.0, 2600.0)       # exhaust end landing
JOIST_L = (7660.0, 8405.0, 9150.0)

# upper tower to the stack sampling platform
Z_TOP = 10500.0
TOS_T = Z_TOP - GRATE
Z_COL2 = TOS_T - W8[0] - 16.0
Z_MID = 7450.0
TOWER = (4900.0, 8200.0, -2250.0, 2600.0)     # platform outline
INNER = (7150.0, -1400.0, 1400.0)             # its inner edges, round the stack

HSS = {"HSS102": (101.6, 6.35), "HSS89": (88.9, 6.35), "HSS76": (76.2, 6.35)}
KNEE_Z, KNEE_X = 3000.0, 880.0                # knee brace: height on the column, distance along the beam

# foundation. The block's long edges run where no neighbour's support crosses them: the line cubicle and the gas bottles stand wholly on
# the block, the oil, fuel and water modules and the pipe supports along the left side stand wholly on the slab.
BLOCK = ((-7250.0, 7880.0), (-2075.0, 3950.0), (-1250.0, 0.0))
EARTH_SLEEVE = (3500.0, -600.0, 40.0)         # Y, Z and diameter of the sleeve that lets the buried earth conductor pass through the block
JOINT = 25.0                                  # soft gap round the block
# yard slab, 250 mm, poured in panels (x0, x1, y0, y1). A joint runs from every corner of the block, none runs under a module or across the
# engine's way out, and all stay five bolt diameters clear of the anchors that the other designers have set in the slab.
SLAB = ((-9300.0, 11000.0), (-5400.0, 8600.0), (-250.0, 0.0))
SLAB_T = SLAB[2][1] - SLAB[2][0]
_xa, _xb, _ya, _yb = BLOCK[0][0] - JOINT, BLOCK[0][1] + JOINT, BLOCK[1][0] - JOINT, BLOCK[1][1] + JOINT
PANELS = [(a, b, -5400.0, _ya) for a, b in ((-9300.0, -6900.0), (-6900.0, -1060.0), (-1060.0, 5005.0), (5005.0, _xb))] + [(_xb, 11000.0, -5400.0, -1300.0)]
PANELS += [(-9300.0, _xa, a, b) for a, b in ((_ya, -75.0), (-75.0, 1950.0), (1950.0, _yb))] + [(_xb, 11000.0, a, b) for a, b in ((-1300.0, 400.0), (400.0, _yb))]
PANELS += [(a, b, _yb, 8600.0) for a, b in ((-9300.0, -6950.0), (-6950.0, 1420.0), (1420.0, 7250.0), (7250.0, 11000.0))]
SLAB_BAR = (12.0, 180.0)                      # bars in both faces, both ways: diameter, spacing
TROLLEY = dict(mass=6000.0, bump=1.25, contact=(150.0, 100.0), soil=0.05)      # engine transport trolley with the engine on it: kg, factor, tyre print mm, subgrade N/mm3


def panel_joints():
    """Edges that two slab panels share: [(axis, position, from, to)], axis "x" for a joint at constant X."""
    out = []
    for i, p in enumerate(PANELS):
        for q in PANELS[i + 1:]:
            for ax, (a0, a1, b0, b1), (c0, c1, d0, d1) in (("x", p, q), ("y", (p[2], p[3], p[0], p[1]), (q[2], q[3], q[0], q[1]))):
                for v in {a0, a1} & {c0, c1}:
                    lo, hi = max(b0, d0), min(b1, d1)
                    if hi - lo > 1:
                        out.append((ax, v, lo, hi))
    return sorted(out)


def trolley_on_slab():
    """Bending stress in the slab under the engine trolley, MPa: middle of a panel, free edge and corner (Westergaard, ACI 360R).
    The ground is uneven, so two of the four wheels are taken to carry everything."""
    P = TROLLEY["mass"] * GRAV * TROLLEY["bump"] / 2
    h, e, nu = SLAB_T, 4700 * math.sqrt(35.0), 0.15
    a = math.sqrt(TROLLEY["contact"][0] * TROLLEY["contact"][1] / math.pi)
    ln = (e * h**3 / (12 * (1 - nu**2) * TROLLEY["soil"])) ** 0.25
    b = math.sqrt(1.6 * a**2 + h**2) - 0.675 * h if a < 1.724 * h else a
    return dict(wheel=P, middle=0.316 * P / h**2 * (4 * math.log10(ln / b) + 1.069), edge=0.572 * P / h**2 * (4 * math.log10(ln / b) + 0.359), corner=3 * P / h**2 * (1 - (a * math.sqrt(2) / ln) ** 0.6))


RHO_C = 2400.0
SOIL = dict(mu=0.45, vs=270.0, rho=1900.0, nu=0.33, bearing=200e3, damp=0.05)     # stiff soil: dense sand and gravel or very stiff clay


# ================================================================ section properties
def w_sec(dims):
    d, b, tf, tw, _ = dims
    return plate_girder(SHAPE_NAME[dims], d, b, tf, tw)


def hss_sec(name):
    a, t = (v / 1000 for v in HSS[name])
    i = (a**4 - (a - 2 * t) ** 4) / 12
    ar = a**2 - (a - 2 * t) ** 2
    am = (a - t) ** 2
    z = (a**3 - (a - 2 * t) ** 3) / 4
    return Sec(name, ar, i, i, 4 * am**2 * t / (4 * (a - t)), ar / 2, ar / 2, a / 2, a / 2, t, z, z, (a - 3 * t) / t / 2, (a - 3 * t) / t, am, t)


def lrfd(s, F, kly, klz, lb, fy=345e6):
    """AISC 360-22 chapters E, F, H, load and resistance factor design. kly, klz: buckling lengths about the strong and weak axis,
    lb: distance between points held against twisting, metres."""
    N, Vy, Vz, T, My, Mz = F
    ry, rz = math.sqrt(s.iy / s.a), math.sqrt(s.iz / s.a)
    if N < 0:
        lam = max(kly / ry, klz / rz, 1.0)
        fe = math.pi**2 * E / lam**2
        fcr = 0.658 ** (fy / fe) * fy if lam <= 4.71 * math.sqrt(E / fy) else 0.877 * fe
        pc = 0.9 * fcr * s.a
    else:
        pc = 0.9 * fy * s.a
    if s.closed:
        mcy = mcz = 0.9 * fy * s.zy
    else:
        mp = fy * s.zy
        lp = 1.76 * rz * math.sqrt(E / fy)
        h0 = 2 * s.cz - 0.014
        cw = s.iz * h0**2 / 4
        rts = math.sqrt(math.sqrt(s.iz * cw) / (s.iy / s.cz))
        sx = s.iy / s.cz
        jt = s.j if s.tors == 0 else s.tors
        q = jt / (sx * h0)
        lr = 1.95 * rts * E / (0.7 * fy) * math.sqrt(q + math.sqrt(q**2 + 6.76 * (0.7 * fy / E) ** 2))
        if lb <= lp:
            mn = mp
        elif lb <= lr:
            mn = mp - (mp - 0.7 * fy * sx) * (lb - lp) / (lr - lp)
        else:
            x = lb / rts
            mn = math.pi**2 * E / x**2 * math.sqrt(1 + 0.078 * q * x**2) * sx
        mcy, mcz = 0.9 * min(mn, mp), 0.9 * min(fy * s.zz, 1.6 * fy * s.iz / s.cy)
    p = abs(N) / pc
    m = abs(My) / mcy + abs(Mz) / mcz
    r = p + 8 / 9 * m if p >= 0.2 else p / 2 + m
    return max(r, abs(Vz) / (0.6 * fy * s.avz), abs(Vy) / (0.9 * 0.6 * fy * s.avy))


# ================================================================ weights carried, kg, and wind faces
CARRIED = {
    # name: mass, centre of gravity (m), size (x, y, z) m, wind area facing X and facing Y (m2), height of wind force (m)
    "filter house": (18000.0, (-4.10, 0.35, 5.80), (5.2, 5.4, 2.9), 18.6, 15.1, 5.85),
    "silencer and elbow": (9000.0, (0.65, 0.0, 5.45), (2.9, 2.5, 2.6), 8.0, 9.8, 5.50),
    "stack": (24000.0, (6.0, 0.0, 8.00), (2.2, 2.7, 9.0), 24.3, 19.8, 8.50),
}
AS_DRAWN = {"filter house": 10600.0, "silencer and elbow": 4900.0, "stack": 12700.0, "hot air stack": 1336.0}      # lighter, and so worse for uplift

# The generator's hot air stack stands outside the left inlet beam on two W8x31 of the enclosure (HOT_X). They lie across that beam and are
# clamped down to the left silencer beam behind it, so its weight and the wind on it lift the silencer beam.
HOT_X = (-1215.0, 315.0)
HOT_Y = (-3000.0, -2160.0)                    # where the stack is bolted to them
HOT_END, HOT_TIE = -985.0, -3360.0            # their inner end, and the tie between their outer ends
HANG = ((-4790.0, 330.0), (-2800.0, 190.0))   # hot air duct hung from the left inlet beam: X, kg; it hangs 830 mm outside the beam
CARRIED["hot air stack"] = (1700.0, (-0.45, -2.58, 6.05), (1.3, 1.3, 7.2), 11.4, 12.0, 6.2)
HSS["HSS100x6"] = (100.0, 6.0)
WIND_V = 50.0


def wind_pressure(z):
    """Velocity pressure, ASCE 7-22, 3 second gust 50 m/s, open country (exposure C), direction factor 0.9. Pa."""
    kz = 2.01 * (max(z, 4.6) / 274.3) ** (2 / 9.5)
    return 0.613 * kz * 0.9 * WIND_V**2


def frame_model(light=False):
    """The complete support steel on its foundation. light: carry the equipment weights as drawn instead of the design weights."""
    f = Frame()
    u = 1e-3
    s12, s10c, s10b, s8, s6 = (w_sec(d) for d in (W12, W10C, W10B, W8, W6))
    des = f.des = {}                          # tag: (KL strong, KL weak, unbraced length for twisting)
    z_l, z_p = (TOS - W12[0] / 2) * u, (Z_COL - W10B[0] / 2) * u
    zb, zt = Z_FOOT * u, Z_COL * u
    lines = {}

    def add(tag, pts, sec, kl, hmax=0.35, **kw):
        des[tag] = kl
        e = f.line(pts, sec, tag, hmax=hmax, **kw)
        lines.setdefault(tag, []).extend(e)
        return e
    # lower columns
    f.bases = {}
    for x, y in COL_IN + COL_ST:
        add("Lower columns W10x49", [(x * u, y * u, zb), (x * u, y * u, z_p), (x * u, y * u, zt)], s10c, (1.6 * 4.0, 4.0, 4.0), up=(0, 1, 0))
        n = f.node(x * u, y * u, zb)
        f.bases[(x, y)] = f.support(n, (2e9, 2e9, 2e9, 6e7, 2e7, 1e6), tag=f"base {x:.0f} {y:.0f}")
    for x in PORTALS:
        ys = sorted([YL, -1450, -1150, 1150, 1450, YR] + [(YL + YR) / 2] * (x > 5000))
        add("Portal beams W10x33", [(x * u, y * u, z_p) for y in ys], s10b, (4.1, 4.1, 2.6))
    # long beams on top
    xs_on = {"left inlet beam": [-6500, -2400, 600, X_TIE, *HOT_X, *[q for q, _ in HANG]], "right inlet beam": [-6500, -2400, 600, X_TIE, 2650], "silencer beam": [-2400, *SILENCER_X, *HOT_X], "elbow beam": [600, *ELBOW_X],
             "left stack beam": [X_TB, X_F, 7400], "right stack beam": [X_TB, X_F, 7400, *JOIST_L], "stack seat beam": [X_TB, 5350, 6650, 7400]}
    fh = [-6500.0, -5760.0, -4740.0, -3570.0, -2520.0, -1600.0]
    for nm, y, x0, x1 in LONG:
        xa, xb = (X_TB if nm == "stack seat beam" else x0), (X_TIE if nm == "elbow beam" else x1)
        pts = {xa, xb, *xs_on[nm]}
        if nm in ("left inlet beam", "right inlet beam"):
            pts |= {*fh, *JOIST_F}
            if nm.startswith("left"):
                pts |= {-6500 + KNEE_X, -2400 - KNEE_X, -2400 + KNEE_X, 600 - KNEE_X}
        if nm == "stack seat beam" and y > 0:
            pts |= set(JOIST_L)
        pts = sorted(p for p in pts if xa <= p <= xb)
        add(nm[0].upper() + nm[1:] + "s W12x53" if not nm.endswith("s") else nm, [(p * u, y * u, z_l) for p in pts], s12, (4.1, 4.1, 3.0), nsm=25.0)
    add("End tie W10x33", [(X_TIE * u, y * u, z_l) for y in (YL, -1450, 1450, YR)], s10b, (4.1, 4.1, 2.9), pin=(False, False))
    add("Stack cross beam W12x53", [(X_TB * u, y * u, z_l) for y in (YL, -1450, 1450, YR)], s12, (4.1, 4.1, 2.9))
    # joints between layers: columns to long beams rigid, long beams resting on portals pinned
    for x, y in COL_IN + COL_ST:
        f.rigid(f.node(x * u, y * u, z_l), f.node(x * u, y * u, zt))
    hinge = (5e8, 5e8, 1e9, 0, 0, 0)
    for nm, y, x0, x1 in LONG:
        if abs(y) in (1150.0, 1450.0):
            for x in PORTALS:
                if x0 < x < x1:
                    a = f.node(x * u, y * u, z_l, new=True)
                    f.rigid(a, f.node(x * u, y * u, z_p))
                    f.spring(a, f.node(x * u, y * u, z_l), (5e8, 5e8, 1e9, 1e6, 0, 0), f"seat {nm} {x:.0f} {y:.0f}")
    # beams under the hot air stack, lying on the left inlet beam and clamped to it and to the left silencer beam
    z_h, f.clamp = (TOS + W8[0] / 2) * u, {}
    for x in HOT_X:
        add("Hot air stack beams W8x31", [(x * u, y * u, z_h) for y in (HOT_TIE, *HOT_Y, YL, -1150.0, HOT_END)], s8, (2.2, 2.2, 1.9))
        for y in (YL, -1150.0):
            a, b_ = f.node(x * u, y * u, TOS * u, new=True), f.node(x * u, y * u, TOS * u, new=True)
            f.rigid(a, f.node(x * u, y * u, z_h))
            f.rigid(b_, f.node(x * u, y * u, z_l))
            f.clamp[(x, y)] = f.spring(a, b_, (3e7, 3e7, 2e8), "clamp")
    add("Hot air stack beam tie", [(x * u, HOT_TIE * u, z_h) for x in HOT_X], hss_sec("HSS100x6"), (1.5, 1.5, 1.5))
    # braces
    s102, s89, s76 = (hss_sec(k) for k in ("HSS102", "HSS89", "HSS76"))

    def brace(tag, p, q, sec):
        ln = float(np.linalg.norm(np.array(q) - np.array(p)))
        des.setdefault(tag, (ln, ln, ln))
        e = f.beam(f.node(*p), f.node(*q), sec, tag, pin=(True, True), up=(0, 0, 1) if abs(p[2] - q[2]) < 0.9 * ln else (1, 0, 0))
        lines.setdefault(tag, []).append(e)
    brace("Inlet diagonal HSS 89", (0.6, YR * u, zb), (2.65, YR * u, zt), s89)
    for x, sg in ((-6500.0, 1), (-2400.0, -1), (-2400.0, 1), (600.0, -1)):
        p, q = (x * u, YL * u, KNEE_Z * u), ((x + sg * KNEE_X) * u, YL * u, z_l)
        # split the column at the knee
        f.knees = getattr(f, "knees", []) + [(x, sg)]
        brace("Knee braces HSS 76", p, q, s76)
    for y in (YL, YR):
        brace("Stack diagonals HSS 102", (X_F * u, y * u, zb), (7.40, y * u, zt), s102)
        brace("Tower diagonals HSS 89", (X_F * u, y * u, Z_MID * u), (7.40, y * u, z_l), s89)
        brace("Tower diagonals HSS 89", (X_F * u, y * u, Z_MID * u), (7.40, y * u, Z_COL2 * u), s89)
        brace("Tower struts HSS 102", (X_F * u, y * u, Z_MID * u), (7.40, y * u, Z_MID * u), s102)
    ym = (YL + YR) / 2
    for y in (YL, YR):
        brace("Rear chevron HSS 102", (7.40, y * u, zb), (7.40, ym * u, z_p), s102)
    brace("Rear tower struts HSS 102", (7.40, YL * u, Z_MID * u), (7.40, YR * u, Z_MID * u), s102)
    brace("Rear tower diagonals HSS 102", (7.40, YL * u, z_l), (7.40, YR * u, Z_MID * u), s102)
    brace("Rear tower diagonals HSS 102", (7.40, YR * u, Z_MID * u), (7.40, YL * u, Z_COL2 * u), s102)
    # tower
    z_a = (TOS_T - W8[0] / 2) * u
    for x, y in COL_ST:
        add("Tower columns W8x31", [(x * u, y * u, z_l), (x * u, y * u, Z_MID * u), (x * u, y * u, Z_COL2 * u)], s8, (6.0, 3.1, 3.1), up=(0, 1, 0), hmax=0.6)
        f.rigid(f.node(x * u, y * u, z_a), f.node(x * u, y * u, Z_COL2 * u))
    x0, x1, y0, y1 = (v * u for v in TOWER)
    yi0, yi1 = INNER[1] * u, INNER[2] * u
    kw = dict(kl=(2.5, 2.5, 1.2), hmax=0.6)
    add("Platform arms W8x31", [(X_F * u, y0, z_a), (X_F * u, YL * u, z_a), (X_F * u, yi0, z_a)], s8, nsm=40, **kw)
    add("Platform arms W8x31", [(X_F * u, yi1, z_a), (X_F * u, YR * u, z_a), (X_F * u, y1, z_a)], s8, nsm=40, **kw)
    add("Platform arms W8x31", [(7.40, y0, z_a), (7.40, YL * u, z_a), (7.40, yi0, z_a), (7.40, yi1, z_a), (7.40, YR * u, z_a), (7.40, y1, z_a)], s8, nsm=40, kl=(4.1, 4.1, 2.0), hmax=0.6)
    ch = plate_girder("C8x11.5", 203, 57, 9.9, 5.6)
    for y in (y0, y1):
        add("Platform edge channels C8x11.5", [(x0, y, z_a), (X_F * u, y, z_a), (7.40, y, z_a), (x1, y, z_a)], ch, nsm=45, **kw)
    for y in (yi0, yi1):
        add("Platform edge channels C8x11.5", [(x0, y, z_a), (X_F * u, y, z_a), (7.40, y, z_a)], ch, nsm=25, **kw)
    add("Platform edge channels C8x11.5", [(x1, y0, z_a), (x1, y1, z_a)], ch, nsm=45, **kw)
    # ------------------------------------------------ what the steel carries
    f.carried = {}
    at_beams = {"filter house": [(x * u, y * u) for x in fh for y in (YL, YR)],
                "silencer and elbow": [(x * u, y) for x in SILENCER_X for y in (-1.15, 1.15)] + [(x * u, y) for x in ELBOW_X for y in (-1.45, 1.45)],
                "stack": [(x * u, y * u) for x, y in STACK_SEATS], "hot air stack": [(x * u, y * u) for x in HOT_X for y in HOT_Y]}
    for nm, (m, cg, (a, b, c), *_ ) in CARRIED.items():
        m = AS_DRAWN[nm] if light else m
        n = f.node(*cg, new=True)
        f.mass(n, m, (m * (b * b + c * c) / 12, m * (a * a + c * c) / 12, m * (a * a + b * b) / 12))
        ties = []
        for x, y in at_beams[nm]:
            p, q = f.node(x, y, TOS * u, new=True), f.node(x, y, TOS * u, new=True)
            f.rigid(p, n)
            f.rigid(q, f.node(x, y, z_h if nm == "hot air stack" else z_l))
            ties.append(f.spring(p, q, (3e7, 3e7, 2e8), nm))
        f.carried[nm] = dict(node=n, ties=ties, mass=m)
    for x, m in HANG:
        n = f.node(x * u, YL * u - 0.83, 3.4, new=True)
        f.mass(n, m)
        f.rigid(n, f.node(x * u, YL * u, z_l))
        f.carried[f"hot air duct {x:.0f}"] = dict(node=n, ties=[], mass=m)
    f.lines = lines
    # knees meet the columns between nodes: tie the knee foot to the column with a stiff link
    for x, sg in f.knees:
        c = f.node(x * u, YL * u, KNEE_Z * u)
        near = min((e[k] for e in f.el for k in ("i", "j") if e["tag"].startswith("Lower") and abs(f.xyz[e[k]][0] - x * u) < 1e-6 and abs(f.xyz[e[k]][1] - YL * u) < 1e-6),
                   key=lambda n_: abs(f.xyz[n_][2] - KNEE_Z * u))
        if near != c and c not in f.slave:
            f.rigid(c, near)
    return f.assemble()


LIVE = 4800.0                                 # Pa on platforms (100 psf)


def basic_loads(f):
    """Dead, live, wind and earthquake load vectors. Returns {name: (force vector, acceleration or None)}."""
    out = {"D": (f.body(az=-GRAV), (0, 0, -GRAV))}
    u = 1e-3
    # live load on the three platforms, put on the beams that carry them
    P = []
    share = lambda pts, tot: P.extend((f.node(*p), (0, 0, -tot / len(pts))) for p in pts)
    z_l, z_a = (TOS - W12[0] / 2) * u, (TOS_T - W8[0] / 2) * u
    a_f = (PLAT_F[1] - PLAT_F[0]) * (PLAT_F[3] - PLAT_F[2]) * 1e-6
    share([(x * u, y * u, z_l) for x in JOIST_F for y in (YL, YR)], a_f * LIVE)
    a_l = (LAND[1] - LAND[0]) * (LAND[3] - LAND[2]) * 1e-6
    share([(x * u, y * u, z_l) for x in JOIST_L for y in (1450.0, YR)], a_l * LIVE)
    x0, x1, y0, y1 = (v * u for v in TOWER)
    a_t = ((x1 - x0) * (y1 - y0) - (INNER[0] * u - x0) * (INNER[2] - INNER[1]) * u)
    share([(x, y, z_a) for x in (X_F * u, 7.40, x1) for y in (y0, y1)] + [(X_F * u, INNER[1] * u, z_a), (X_F * u, INNER[2] * u, z_a)], a_t * LIVE)
    out["L"] = (f.point(P), None)
    for k, d in (("WX", np.array([1.0, 0, 0])), ("WY", np.array([0, 1.0, 0]))):
        P = []
        for nm, (m, cg, size, ax, ay, zw) in CARRIED.items():
            F = wind_pressure(zw) * 0.85 * 1.4 * (ax if k == "WX" else ay)
            n = f.carried[nm]["node"]
            mom = np.cross([0, 0, zw - cg[2]], F * d)
            P.append((n, (*(F * d), *mom)))
        for e in f.el:                        # the steel itself, shape factor 2.0 on its deepest face
            v = f.P[e["j"]] - f.P[e["i"]]
            perp = np.linalg.norm(v - (v @ d) * d)
            zz = (f.P[e["j"]][2] + f.P[e["i"]][2]) / 2
            F = wind_pressure(zz) * 0.85 * 2.0 * 2 * max(e["sec"].cz, e["sec"].cy) * perp * (1.6 if "Platform" in e["tag"] else 1.0)
            P += [(e["i"], tuple(F / 2 * d)), (e["j"], tuple(F / 2 * d))]
        out[k] = (f.point(P), None)
    out["EX"] = (f.body(ax=0.3 * GRAV), (0.3 * GRAV, 0, 0))
    out["EY"] = (f.body(ay=0.3 * GRAV), (0, 0.3 * GRAV, 0))
    return out


def combos():
    """ASCE 7-22 strength combinations. The earthquake coefficient of 0.3 is taken at strength level."""
    c = [("1.4 D", dict(D=1.4)), ("1.2 D + 1.6 L", dict(D=1.2, L=1.6))]
    for w in ("WX", "WY", "EX", "EY"):
        nm = "wind" if w[0] == "W" else "earthquake"
        for s in (1, -1):
            c.append((f"1.2 D + 0.5 L + {nm} {'+' if s > 0 else '-'}{w[1]}", {"D": 1.2, "L": 0.5, w: s}))
            c.append((f"0.9 D + {nm} {'+' if s > 0 else '-'}{w[1]}", {"D": 0.9, w: s}))
    return c


def solve_steel(light=False):
    f = frame_model(light)
    B = basic_loads(f)
    R = {k: f.solve(p, acc=a) for k, (p, a) in B.items()}
    forces = {k: np.array([r.forces(e) for e in range(len(f.el))]) for k, r in R.items()}        # case, element, end, 6
    out = dict(f=f, results=R, members={}, bases={}, combos=[])
    for nm, c in combos():
        F = sum(v * forces[k] for k, v in c.items())
        U = sum(v * R[k].u for k, v in c.items())
        for tag, els in f.lines.items():
            for e in els:
                for end in (0, 1):
                    r = lrfd(f.el[e]["sec"], F[e, end], *f.des[tag])
                    if r > out["members"].get(tag, (0,))[0]:
                        out["members"][tag] = (r, nm, F[e, end].tolist())
        for key, q in f.bases.items():
            rr = sum(v * R[k].R[q] for k, v in c.items())            # what the foundation pushes with on the column
            out["bases"].setdefault(key, []).append((nm, rr.tolist()))
        out["combos"].append((nm, U))
    # serviceability: full 50 m/s wind and live load
    n = lambda x, y, z: f.node(x, y, z)
    z_l = (TOS - W12[0] / 2) * 1e-3
    drift = lambda k, i, nodes: max(abs(R[k].u[6 * q + i]) for q in nodes) * 1e3
    tops_in = [n(x / 1000, y / 1000, z_l) for x, y in COL_IN]
    tops_st = [n(x / 1000, y / 1000, z_l) for x, y in COL_ST]
    tops_t = [n(x / 1000, y / 1000, Z_COL2 / 1000) for x, y in COL_ST]
    out["drift"] = dict(inlet=max(drift("WX", 0, tops_in), drift("WY", 1, tops_in)), stack=max(drift("WX", 0, tops_st), drift("WY", 1, tops_st)), tower=max(drift("WX", 0, tops_t), drift("WY", 1, tops_t)))
    out["live_sag"] = max(abs(R["L"].u[2::6])) * 1e3
    out["dead_sag"] = max(abs(R["D"].u[2::6])) * 1e3
    hz, v = f.modes(8)
    out["hz"] = hz.tolist()
    out["mass"] = f.total_mass
    out["steel"] = f.total_mass - sum(c["mass"] for c in f.carried.values())
    pull = {}
    for nm, c in f.carried.items():
        w = 0.0
        for cn, cc in combos():
            for t in c["ties"]:
                k = f.tie[t]
                up = sum(vv * k["k"][2] * (R[q].u[6 * k["a"] + 2] - R[q].u[6 * k["b"] + 2]) for q, vv in cc.items())
                w = max(w, up)
        pull[nm] = w
    out["hold_down"] = pull
    #  largest pull and push through the clamps of the hot air stack beams and through the seats of the beams that lie on the portals
    joint = {**{f"clamp {x:.0f} {y:.0f}": t for (x, y), t in f.clamp.items()}, **{t["tag"]: i for i, t in enumerate(f.tie) if t["tag"].startswith("seat ")}}
    out["joint"] = {}
    for nm, i in joint.items():
        k = f.tie[i]
        F = {q: k["K"] @ (R[q].u[6 * k["a"]:6 * k["a"] + 6] - R[q].u[6 * k["b"]:6 * k["b"] + 6]) for q in B}
        if nm.startswith("seat "):
            F = {q: -v for q, v in F.items()}                         # here "a" is the lower side; count lifting off as positive
        T = [(sum(vv * F[q] for q, vv in cc.items()), cn) for cn, cc in combos()]
        up, dn = max(T, key=lambda t: t[0][2]), min(T, key=lambda t: t[0][2])
        out["joint"][nm] = dict(up=float(up[0][2]), up_case=up[1], down=float(-dn[0][2]), side=max(float(math.hypot(t[0][0], t[0][1])) for t in T))
    #  end moments of the portal beams at the column faces
    out["portal_end"] = {}
    for x in PORTALS:
        els = [e for e in f.lines["Portal beams W10x33"] if abs(f.P[f.el[e]["i"]][0] - x * 1e-3) < 1e-6]
        ends = [(e, k) for e in els for k, q in enumerate(("i", "j")) if min(abs(f.P[f.el[e][q]][1] - v * 1e-3) for v in (YL, YR)) < 1e-6]
        F = [(sum(v * forces[q][e, k] for q, v in cc.items()), cn) for cn, cc in combos() for e, k in ends]
        m = max(F, key=lambda t: abs(t[0][4]))
        out["portal_end"][x] = dict(M=float(abs(m[0][4])), V=max(float(abs(t[0][2])) for t in F), N=max(float(t[0][0]) for t in F), case=m[1])
    n = f.carried["hot air stack"]["node"]
    out["hot_top"] = {q: float(np.linalg.norm(R[q].point(n, (-0.45, -2.58, 10.0))[:2]) * 1e3) for q in ("WX", "WY")}
    out["hot_duct"] = {q: float(np.linalg.norm(R[q].point(n, (-0.45, -2.58, 3.4))) * 1e3) for q in ("WX", "WY")}
    M = f.M.tocsr()
    out["hot_hz"] = []
    hz2, v2 = f.modes(16)
    for k in range(len(hz2)):
        q = v2[6 * n:6 * n + 6, k]
        e = float((q**2 * np.array([M[6 * n + a, 6 * n + a] for a in range(6)])).sum())
        if e > 0.4:
            out["hot_hz"].append((float(hz2[k]), "XYZ"[int(np.argmax(abs(q[:3])))], round(e, 2)))
    return out


# ================================================================ concrete block on soil
def machine_masses():
    """Everything that rides on the block: [(name, kg, (x, y, z) m)]."""
    w = K.WEIGHT
    h = K.cad_mass() or dict(A=dict(mass=16100.0, cg=(-2645, 313, 449)), B=dict(mass=12900.0, cg=(3943, 383, 428)))
    r = [("generator", w["generator"], (-3.625, 0.7, 1.95)), ("gearbox", w["gearbox"], (0.0, 0.5, 1.9)), ("engine", w["engine"], (3.7, 0, 1.95)), ("couplings", w["couplings"], (0.2, 0.3, 1.95)),
         ("plenum", w["plenum"], (1.63, 0, 2.2)), ("exhaust", w["exhaust"], (6.0, 0, 2.3)), ("enclosures", w["enclosure"], (-1.2, 0.3, 2.3)), ("oil", K.oil_volume(K.OIL_NORMAL) * K.OIL_RHO, (-3.5, 0.7, 0.42))]
    r += [(f"skid half {k}", v["mass"], tuple(c / 1000 for c in v["cg"])) for k, v in h.items()]
    r += [(k, v[0], v[1]) for k, v in CARRIED.items()]
    return r


def block_props(steel=(17000.0, (0.5, 0.3, 3.2))):
    (x0, x1), (y0, y1), (z0, z1) = ((v[0] / 1000, v[1] / 1000) for v in BLOCK)
    a, b, h = x1 - x0, y1 - y0, z1 - z0
    m = a * b * h * RHO_C
    cb = np.array([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    parts = [("block", m, tuple(cb), (m * (b * b + h * h) / 12, m * (a * a + h * h) / 12, m * (a * a + b * b) / 12))]
    parts += [(n, q, c, (0, 0, 0)) for n, q, c in machine_masses()] + [("support steel", steel[0], steel[1], (0, 0, 0))]
    tot = sum(p[1] for p in parts)
    cg = sum(p[1] * np.array(p[2]) for p in parts) / tot
    return dict(a=a, b=b, h=h, mass=m, volume=a * b * h, parts=parts, total=tot, cg=cg, centre=cb, base=np.array([cb[0], cb[1], z0]))


def soil_springs(p, g):
    """Springs and dashpots of a rigid rectangular block on a deep uniform soil, Gazetas 1991. Embedment is left out, and rocking
    dashpots are halved, both on the safe side. Returns k and c for (x, y, z, rock about x, rock about y, twist)."""
    nu, rho = SOIL["nu"], SOIL["rho"]
    lh, bh = p["a"] / 2, p["b"] / 2
    ab, chi = 4 * lh * bh, bh / lh
    vs = math.sqrt(g / rho)
    vla = 3.4 * vs / (math.pi * (1 - nu))
    ibx, iby = 2 * lh * (2 * bh) ** 3 / 12, 2 * bh * (2 * lh) ** 3 / 12
    jb = ibx + iby
    kz = 2 * g * lh / (1 - nu) * (0.73 + 1.54 * chi**0.75)
    ky = 2 * g * lh / (2 - nu) * (2 + 2.5 * chi**0.85)
    kx = ky - 0.2 / (0.75 - nu) * g * lh * (1 - chi)
    krx = g / (1 - nu) * ibx**0.75 * (lh / bh) ** 0.25 * (2.4 + 0.5 * chi)
    kry = 3 * g / (1 - nu) * iby**0.75 * (lh / bh) ** 0.15
    kt = g * jb**0.75 * (4 + 11 * (1 - chi) ** 10)
    k = np.array([kx, ky, kz, krx, kry, kt])
    c = np.array([rho * vs * ab, rho * vs * ab, rho * vla * ab, 0.5 * rho * vla * ibx, 0.5 * rho * vla * iby, 0.5 * rho * vs * jb])
    return k, c, vs


def block_dynamics(p, g):
    """Six rigid body frequencies and damping of the whole package on its block, and the shake at 30 Hz."""
    k, c, vs = soil_springs(p, g)
    M = np.zeros((6, 6))
    r0 = p["base"]
    sk = lambda r: np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
    for _, m, cg, inertia in p["parts"]:
        r = np.array(cg) - r0
        S = sk(r)
        M[:3, :3] += m * np.eye(3)
        M[:3, 3:] += -m * S
        M[3:, :3] += m * S
        M[3:, 3:] += np.diag(inertia) - m * S @ S
    w = 2 * math.pi * 30.0
    c = c + 2 * SOIL["damp"] * k / w
    Kk, C = np.diag(k), np.diag(c)
    from scipy.linalg import eig, eigh
    w2, v = eigh(Kk, M)
    hz = np.sqrt(w2) / 2 / math.pi
    zeta = [float(v[:, i] @ C @ v[:, i] / (2 * math.sqrt(w2[i]))) for i in range(6)]
    # generator unbalance G2.5, turning, applied at the shaft
    b = json.loads(K.BASIS.read_text())
    F = b["lateral"]["generator"]["mass"] * 2.5e-3 * w
    pt = np.array([-3.625, 0.7, 1.95]) - r0
    f3 = np.array([0, F, -1j * F])
    f6 = np.r_[f3, np.cross(pt, f3)]
    q = np.linalg.solve(Kk + 1j * w * C - w**2 * M, f6)
    v_top = 0.0
    for x in (BLOCK[0][0] / 1000, BLOCK[0][1] / 1000):
        for y in (BLOCK[1][0] / 1000, BLOCK[1][1] / 1000):
            r = np.array([x, y, 0.0]) - r0
            d = q[:3] + np.cross(q[3:], r)
            v_top = max(v_top, float(np.sqrt((abs(d) ** 2).sum() / 2) * w * 1e3))
    mag = [1 / math.sqrt((1 - (30 / h) ** 2) ** 2 + (2 * z * 30 / h) ** 2) for h, z in zip(hz, zeta)]
    return dict(hz=hz.tolist(), zeta=zeta, vel=v_top, mag=mag, k=k, c=c, vs=vs, force=F)


def soil_pressure(p, st):
    """Highest pressure under a corner of the block, by the same straight line method with and without wind or earthquake, and the
    margins against tipping and sliding. Earthquake acts fully along one axis with 30 % along the other."""
    W, a, b = p["total"] * GRAV, p["a"], p["b"]
    ex, ey = p["cg"][0] - p["centre"][0], p["cg"][1] - p["centre"][1]

    def corner(e1, e2):
        s = 6 * e1 / a + 6 * e2 / b
        return W / (a * b) * (1 + s) if s <= 1 else max(2 * W / (a * b), W / ((a - 2 * e1) * (b - 2 * e2)))      # past s = 1 an edge lifts

    h = p["centre"][2] - p["h"] / 2
    quake = 0.7 * 0.3 * GRAV * sum(m * (c[2] - h) for _, m, c, _ in p["parts"])                        # service level, 0.7 E
    wind = [sum(wind_pressure(v[5]) * 0.85 * 1.4 * (v[3] if k == 0 else v[4]) * (v[5] - h) for v in CARRIED.values()) * 0.6 for k in (0, 1)]      # 0.6 W
    encl = wind_pressure(3) * 0.85 * 1.4 * 0.6
    wind[0] += encl * 3.4 * 3.3 * (2.4 - h)
    wind[1] += encl * 11.5 * 3.2 * (2.4 - h)
    cases = {"earthquake along the skid": (quake, 0.3 * quake), "earthquake across the skid": (0.3 * quake, quake), "wind along the skid": (wind[0], 0.0), "wind across the skid": (0.0, wind[1])}
    out = dict(weight=corner(abs(ex), abs(ey)), offset=(ex, ey), worst=(0.0, "", 0.0), tip=(1e9, ""))
    for nm, (m_x, m_y) in cases.items():
        e1, e2 = abs(ex) + m_x / W, abs(ey) + m_y / W
        q = corner(e1, e2)
        if q > out["worst"][0]:
            out["worst"] = (q, nm, 6 * e1 / a + 6 * e2 / b)
        tip = min(0.6 * W * (a / 2 - abs(ex)) / m_x if m_x else 1e9, 0.6 * W * (b / 2 - abs(ey)) / m_y if m_y else 1e9)
        if tip < out["tip"][0]:
            out["tip"] = (tip, nm)
    out["slide"] = 0.7 * 0.3 / (0.6 * SOIL["mu"])
    return out


# ================================================================ everything together
def skid_on_block(p, g):
    """The skid and its machines on the real block and soil instead of on rigid ground: vibration at 30 Hz and 83.5 Hz.
    The filter house, ducts and stack sit on flexible steel (2 to 4 Hz) and do not take part at these speeds, so their mass is left out."""
    k, c, _ = soil_springs(p, g)
    w = 2 * math.pi * 30
    m, b = p["mass"], p
    soil = dict(cg=tuple(p["centre"]), mass=m, inertia=p["parts"][0][3], k=tuple(k), c=tuple(c + 2 * SOIL["damp"] * k / w), base=tuple(p["base"]))
    f = K.model(rotor=True, soil=soil)
    hz, v = f.modes(60)
    return K.running_vibration(f), K.shares(f, hz, v)


def analyse(steel=(17000.0, (0.5, 0.3, 3.2))):
    """steel: weight in kg and centre of gravity in metres of the finished steelwork, from the drawing."""
    st, lt = solve_steel(), solve_steel(light=True)
    p = block_props(steel)
    g0 = SOIL["rho"] * SOIL["vs"] ** 2
    out = dict(steel=st, light=lt, block=p, soil={k: block_dynamics(p, g0 * k) for k in (0.5, 1.0, 1.7)}, g=g0, pressure=soil_pressure(p, st))
    out["rotating"] = sum(K.WEIGHT[k] for k in ("generator", "gearbox", "engine", "couplings"))
    out["skid"] = {k: skid_on_block(p, g0 * k) for k in (0.5, 1.0, 1.7)}
    out["uplift"] = K.fault_uplift()
    # anchor bolts under the columns, elastic, no help from the concrete on the pressed side
    worst_b, cone = (0.0, ""), (0.0, 1.0, 0.0)
    down = up = side = 0.0
    bear = 0.0
    for key, v in [*st["bases"].items(), *lt["bases"].items()]:
        for nm, r in v:
            m1, m2 = abs(r[3]) / 1e3, abs(r[4]) / 1e3
            (a0, a1, b0, b1), sp_ = foot_of(key[0])
            lx, ly = (max(q[k] for q in sp_) - min(q[k] for q in sp_) for k in (0, 1))       # bolt spacing along X and Y, mm
            t = m1 / (2 * ly / 1000) + m2 / (2 * lx / 1000) - r[2] / 4e3
            sh = math.hypot(r[0], r[1]) / 4e3
            u = max(t / 203.0, 0) ** 2 + (sh / 101.0) ** 2
            if u > worst_b[0]:
                worst_b = (u, f"column at X {key[0]:.0f}, Y {key[1]:.0f}, {nm}: {t:.0f} kN pull and {sh:.0f} kN side load on one bolt")
            #  two bolts side by side pulling a cone out toward the block edge, ACI 318 chapter 17
            hef, ca = 444.0, min(1.5 * 444.0, key[1] - max(abs(q[1]) for q in sp_) - BLOCK[1][0] if key[1] < 0 else BLOCK[1][1] - key[1] - max(abs(q[1]) for q in sp_))
            cap = 0.70 * 10 * math.sqrt(35) * hef**1.5 / 1e3 * (ca + 1.5 * hef) * (3 * hef + lx) / (9 * hef**2) * (0.7 + 0.3 * ca / (1.5 * hef))
            if 2 * t / cap > cone[0] / cone[1]:
                cone = (2 * t, cap, ca)
            down, up, side = max(down, r[2] / 1e3), max(up, -r[2] / 1e3), max(side, math.hypot(r[0], r[1]) / 1e3)
            bx, by = (a1 - a0) / 1000, (b1 - b0) / 1000
            bear = max(bear, max(r[2], 0) / (bx * by) + abs(r[3]) / (bx * by**2 / 6) + abs(r[4]) / (by * bx**2 / 6))
    out["cone"], out["trolley"] = cone, trolley_on_slab()
    out["bolt"], out["base"] = worst_b, dict(down=down, up=up, side=side, bearing=bear / 1e6)
    return out


def hot_stack_joints(st, lt):
    """What the hot air stack does to the joints it leans on. Largest forces of both weights, strength level."""
    j = lambda nm, k: max(st["joint"][nm][k], lt["joint"][nm][k])
    lift = [j(f"clamp {x:.0f} -1150", "up") for x in HOT_X]
    press = max(j(f"clamp {x:.0f} {YL:.0f}", "down") for x in HOT_X)
    xa, xb = PORTALS[1], PORTALS[2]
    own = 0.9 * 79.0 * GRAV * (xb - xa) / 1000 / 2                               # half the beam's own weight on each seat
    rb = sum(f * (x - xa) for f, x in zip(lift, HOT_X)) / (xb - xa) - own
    ra = sum(lift) - 2 * own - rb
    bend = max(ra * (HOT_X[0] - xa), rb * (xb - HOT_X[1])) / 1000
    m20 = 0.75 * 0.75 * 800e6 * 245e-6                                              # one M20 class 8.8 in tension
    side = max(lift) / 2                                                            # one clamp, two bolts
    pe = max(st["portal_end"][x]["M"] for x in (xa, xb)), max(st["portal_end"][x]["N"] for x in (xa, xb))
    f = min(h for q in (st, lt) for h, d, _ in q["hot_hz"])
    return dict(lift=lift, press=press, seat=max(ra, rb), seat_cap=4 * m20, bend=bend, bend_cap=0.9 * 345e6 * 1.276e-3, bolt=side * (40 + 20) / 20 / 2, bolt_cap=m20,
                clamp=side * 0.040 / (0.136 * 0.014**2 / 4), flange=side * 0.085 / (0.18 + 2 * 0.085) / (0.0146**2 / 4),
                portal=pe[0] / 0.236 / 4 + pe[1] / 8, twist=1.2 * HANG[0][1] * GRAV * 0.83 / 0.291 * 1.71 * 2.39 / 4.1 / (0.254**2 * 0.0146 / 6),
                hz=f, vortex=f * 1.3 / 0.12, top=max(max(q["hot_top"].values()) for q in (st, lt)), duct=max(max(q["hot_duct"].values()) for q in (st, lt)))


def record(c, a):
    st, p = a["steel"], a["block"]
    aisc = "Own 3D frame solver, AISC 360-22 LRFD chapter H; ASCE 7 combinations with 50 m/s wind and 0.3 g"
    m = st["members"]
    groups = {"Columns": ("Lower columns", "Tower columns"), "Portal beams between columns": ("Portal",), "Long beams under the filter house, ducts and stack": ("Left", "Right", "Silencer", "Elbow", "Stack seat", "Stack cross", "End tie"),
              "Diagonal and knee braces": ("Inlet diagonal", "Knee", "Stack diagonals", "Tower diagonals", "Tower struts", "Rear"), "Sampling platform beams": ("Platform",)}
    for nm, pre in groups.items():
        r, case, F, tag = max((v[0], v[1], v[2], t) for t, v in m.items() if t.startswith(pre))
        c.add(f"Member use, {nm.lower()}", r, 1.0, "of design strength", basis=f"{aisc}. Worst: {tag}, {case}")
    h = hot_stack_joints(st, a["light"])
    r, case = max((q["members"]["Hot air stack beams W8x31"][0], q["members"]["Hot air stack beams W8x31"][1]) for q in (st, a["light"]))
    c.add("Member use, the two beams under the hot air stack", r, 1.0, "of design strength", basis=f"W8x31 of the enclosure at X {HOT_X[0]:.0f} and {HOT_X[1]:.0f}, solved with the support steel. Worst: {case}")
    c.add("Hot air stack lifting the silencer beam off its seats", h["seat"] / 1e3, h["seat_cap"] / 1e3, "kN",
          basis=f"Each stack beam lifts the silencer beam by up to {max(h['lift'])/1e3:.0f} kN and presses {h['press']/1e3:.0f} kN on the filter house beam. Both lifts together, no help from the silencer's weight; four M20 class 8.8 in each seat")
    c.add("Silencer beam bent upward by the hot air stack", h["bend"] / 1e3, h["bend_cap"] / 1e3, "kNm", basis="Same loads, W12x53 between the portals")
    c.add("Clamp bolts of the hot air stack beams", h["bolt"] / 1e3, h["bolt_cap"] / 1e3, "kN", basis="Two M20 in each clamp, with the leverage of the clamp nose, 3 to 1")
    c.add("Clamp plate bending", h["clamp"] / 1e6, 0.9 * 250, "MPa", basis="14 mm nose, 40 mm reach, net of the bolt holes")
    c.add("Silencer beam flange bending at the clamps", h["flange"] / 1e6, 0.9 * 345, "MPa", basis="14.6 mm flange, clamp nose 85 mm out from the web")
    c.add("Portal beam end plate bolts, pull", h["portal"] / 1e3, h["bolt_cap"] / 1e3, "kN", basis="Portals at X -2400 and 600, largest end moment with the hot air stack; four of eight M20 on the pulled side")
    c.add("Filter house beam twisted by the hanging hot air duct", h["twist"] / 1e6, 0.9 * 345 * (1 - m["Left inlet beams W12x53"][0]), "MPa", basis=f"{HANG[0][1]:.0f} kg hung 830 mm outside the beam, taken by sideways bending of its flanges; limit is what the main bending leaves over")
    c.add("Wind speed that could make the hot air stack swing", h["vortex"], 1.2 * 0.65 * WIND_V, "m/s", "min",
          basis=f"Vortex shedding on a 1.3 m square stack at {h['hz']:.1f} Hz, Strouhal number 0.12; ASME STS-1 asks for 1.2 times the hourly mean storm wind")
    c.note(f"In a 50 m/s gust the top of the hot air stack moves {h['top']:.0f} mm and the duct below it {h['duct']:.0f} mm. The expansion joint at the enclosure wall must take that.")
    d = st["drift"]
    c.add("Sway of the filter house steel at 50 m/s", d["inlet"], (TOS - 70) / 200, "mm", basis="Full wind on bare steel and equipment; height / 200")
    c.add("Sway of the stack steel at Z 4350, 50 m/s", d["stack"], (TOS - 70) / 200, "mm", basis="Same")
    c.add("Sway of the sampling platform at 50 m/s", d["tower"], Z_TOP / 200, "mm", basis="Same")
    c.add("Beam deflection, live load on the platforms", st["live_sag"], 2320 / 360, "mm", basis=f"4.8 kPa, span / 360")
    c.add("Column anchor bolts, pull and side load together", a["bolt"][0], 1.0, "", basis=f"M24 class 8.8, AISC 360 J3 interaction, with the design weights and with the lighter weights as drawn. {a['bolt'][1]}")
    c.add("Column anchor pair pulling a cone out toward the block edge", a["cone"][0], a["cone"][1], "kN", basis=f"ACI 318 chapter 17, 444 mm deep, edge {a['cone'][2]:.0f} mm away")
    f = a["base"]["bearing"]
    c.add("Column base plate thickness needed", 90 * math.sqrt(2 * f / (0.9 * 345)), BASE_T, "mm", basis=f"AISC Design Guide 1, {f:.1f} MPa under the plate edge, 90 mm overhang")
    n = max(abs(v[2][0]) for t, v in m.items() if t.startswith(groups["Diagonal and knee braces"]))
    c.add("Brace bolts, load on each M16", n / 4e3, 0.75 * 372 * 201e-3, "kN", basis=f"{n/1000:.0f} kN on four bolts in single shear, class 8.8 taken as A325")
    v = abs(m["Stack cross beam W12x53"][2][2]) / 1e3
    c.add("Shear tab bolts at the stack cross beam", math.hypot(v / 3, v * 0.065 * 0.075 / (2 * 0.075**2)), 0.75 * 372 * 314e-3, "kN", basis=f"{v:.0f} kN on three M20, 65 mm eccentric")
    hd = {k: max(st["hold_down"][k], a["light"]["hold_down"][k]) for k in st["hold_down"]}
    c.add("Uplift on one stack seat", hd["stack"] / 1e3, 4 * 0.75 * 0.75 * 800 * 245e-3, "kN", basis="0.9 dead load with wind or earthquake, with the design weights and with the lighter weights as drawn; four M20 or larger")
    c.add("Uplift on one filter house clamp group", hd["filter house"] / 1e3, 4 * 20.0, "kN", basis="Four M16 clamps, 20 kN each by friction and heel action")
    # access
    c.add("Handrail post stress, 890 N at the top", 890 * 1.07 / 5.34e-6 / 1e6, 240 * 1.33 / 1.67, "MPa", basis="OSHA 1910.29, NPS 1.5 schedule 40 pipe, AISC 360 F8")
    c.add("Stair tread stress, 4.45 kN on the nosing", 4450 * 0.838 / 4 / (4800e-9 + 2 * 750e-9) / 1e6, 250 / 1.5, "MPa", basis="OSHA 1910.25 thousand pound load at mid width, nosing bar and two bearing bars")
    c.add("Step rise", Z_FLOOR / 25, 240.0, "mm", basis="25 equal steps; OSHA 1910.25 limit")
    c.add("Longest ladder without a landing", (Z_TOP - Z_FLOOR) / 1000, 9.1, "m", basis="Caged and fitted with a safety cable, OSHA 1910.28")
    # foundation
    c.add("Foundation block weight against the rotating machinery", p["mass"] / a["rotating"], 3.0, "times", "min", f"{p['volume']:.0f} m3 of concrete, {p['mass']/1000:.0f} t, against generator, gearbox, engine and couplings {a['rotating']/1000:.0f} t")
    pr = a["pressure"]
    q0, (q1, case, lift), (ex, ey) = pr["weight"], pr["worst"], pr["offset"]
    c.add("Offset of the total weight from the middle of the block", max(abs(ex) / p["a"], abs(ey) / p["b"]) * 100, 5.0, "%", basis=f"{p['total']/1000:.0f} t in all; {ex*1000:.0f} mm along and {ey*1000:.0f} mm across. ACI 351.3R")
    c.add("Soil pressure, weight only", q0 / 1e3, 100.0, "kPa", basis="Half of the allowable for machine foundations, ACI 351.3R")
    c.add("Soil pressure with wind or earthquake", q1 / 1e3, SOIL["bearing"] / 1e3, "kPa", source="assumed",
          basis=f"Highest corner, {case}, {'whole base stays pressed down' if lift <= 1 else 'one edge lifts'}; allowable 200 kPa assumed")
    c.add("Foundation block against tipping over", pr["tip"][0], 1.5, "times", "min", basis=f"0.6 of the dead load holding against {pr['tip'][1]}, ASCE 7 service combinations; soil round the block not counted")
    c.add("Foundation block against sliding in a 0.3 g earthquake", pr["slide"], 1.0, "of friction", basis=f"0.6 of the dead load, friction {SOIL['mu']} on gravel; soil in front of the block not counted", source="assumed")
    mag = max(max(d_["mag"]) for d_ in a["soil"].values())
    f1 = a["soil"][1.0]
    c.add("Largest vibration magnification of the block at 30 Hz", mag, 1.5, "times", source="assumed",
          basis=f"Gazetas soil springs and dashpots, shear wave speed {SOIL['vs']:.0f} m/s, stiffness varied 0.5 to 1.7 times. Rigid body frequencies {f1['hz'][0]:.0f} to {f1['hz'][-1]:.0f} Hz with {min(f1['zeta'])*100:.0f} to {max(f1['zeta'])*100:.0f} % damping, so nothing rings at 30 Hz")
    vg = max(v_[0]["30"]["generator bearing housings"] for v_ in a["skid"].values())
    vs = max(max(v_[0][k]["block"] for k in ("30", "83.5")) for v_ in a["skid"].values())
    c.add("Vibration of the generator bearings, skid on block and soil", vg, 2.3, "mm/s rms", source="assumed", basis="Skid frame model on the block with soil springs, ISO 21940 G2.5 unbalance; ISO 20816-3 zone A")
    c.add("Vibration of the foundation block", vs, 1.0, "mm/s rms", source="assumed", basis="Same model")
    # concrete
    tr = a["trolley"]
    at_, v_ = max(((k, tr[k]) for k in ("middle", "edge", "corner")), key=lambda q: q[1])
    c.add("Yard slab bending stress under the engine trolley", v_, 0.62 * math.sqrt(35) / 1.7, "MPa",
          basis=f"{TROLLEY['mass']/1000:.0f} t trolley with the engine on it, 1.25 for bumps, all on two of its four wheels ({tr['wheel']/1000:.0f} kN each); worst at a free {at_}. Westergaard, ACI 360R; soil 50 MPa per metre assumed", source="assumed")
    c.add("Steel in the yard slab, both faces", 2 * math.pi / 4 * SLAB_BAR[0] ** 2 / SLAB_BAR[1] * 1000, 0.005 * SLAB_T * 1000, "mm2/m", "min",
          "12 mm bars at 180 mm in both faces, each way. Half a percent of steel keeps cracks fine in the longest panel, 8.4 m; ACI 360R")
    c.add("Steel in the block, both faces", 2 * math.pi / 4 * 20**2 * 5 / 1000 * 1000, 0.0018 * 1000 * 1250, "mm2/m", "min", "20 mm bars at 200 mm top and bottom each way; ACI 318 minimum 0.18 %")
    hef, worst_c = 800.0, None
    nb = 10 * math.sqrt(35) * hef**1.5 / 1e3
    for g, edge in ((1, K.ANCHOR_Y[1] - BLOCK[1][0]), (4, BLOCK[1][1] - K.ANCHOR_Y[4])):
        ca = min(edge, 1.5 * hef)
        cap = 0.70 * nb * (ca + 1.5 * hef) * 800.0 / (3 * hef) ** 2 * (0.7 + 0.3 * ca / (1.5 * hef))
        need = 1.6 * a["uplift"][g] / 1e3
        if worst_c is None or need / cap > worst_c[0] / worst_c[1]:
            worst_c = (need, cap, edge, g)
    c.add("Skid anchor bolt pulling a cone out of the concrete", worst_c[0], worst_c[1], "kN",
          basis=f"ACI 318 chapter 17, 800 mm deep, neighbours 800 mm apart, block edge {worst_c[2]:.0f} mm away. Short circuit uplift times 1.6; the bolt's own tension presses back on the concrete through the sole plate")
    c.note(f"Soil assumed stiff: dense sand and gravel or very stiff clay, shear wave speed {SOIL['vs']:.0f} m/s (shear modulus {a['g']/1e6:.0f} MPa), 200 kPa allowable. A site investigation must confirm it.")
    c.note("Weights carried are the given ones: filter house 18 t, silencer and elbow 9 t, stack 24 t, generator hot air stack 1.7 t. As drawn they are 10.6, 4.9, 12.7 and 1.3 t; uplift was checked with those as well.")
    c.note("The 0.3 g is used as a strength level force on every mass, with no reduction for ductility.")
    c.note(f"Largest column loads on the block: {a['base']['down']:.0f} kN down, {a['base']['up']:.0f} kN up, {a['base']['side']:.0f} kN sideways.")
    c.note("One layout column, at X 2650, Y -1750, is left out: it would stand 300 mm in front of the left turbine room door and 77 mm inside the engine removal opening. The beam overhangs from X 600 instead.")


def report(a):
    st, p = a["steel"], a["block"]
    f = st["f"]
    print(f"{len(f.xyz)} nodes, {len(f.el)} elements, frame steel {st['steel']/1000:.1f} t, sway frequencies {np.round(st['hz'], 2).tolist()} Hz")
    for t, (r, nm, F) in sorted(st["members"].items(), key=lambda z: -z[1][0]):
        print(f"  {t:36s} {r:.2f}  {nm:32s} N {F[0]/1e3:7.1f} Vz {F[2]/1e3:6.1f} My {F[4]/1e3:6.1f} Mz {F[5]/1e3:6.1f}")
    print("  uplift with equipment as drawn, kN:", {k: round(float(v) / 1e3, 1) for k, v in a["light"]["hold_down"].items()})
    print("  sway at 50 m/s, mm:", {k: round(float(v), 1) for k, v in st["drift"].items()}, "; live sag", round(float(st["live_sag"]), 1), "; uplift kN:", {k: round(float(v) / 1e3, 1) for k, v in st["hold_down"].items()})
    print(f"  bases: {a['base']['down']:.0f} kN down, {a['base']['up']:.0f} kN up, {a['base']['side']:.0f} kN side; {a['bolt'][1]}")
    tr = a["trolley"]
    print(f"  trolley on the slab: {tr['wheel']/1000:.1f} kN on a wheel, middle {tr['middle']:.2f}, edge {tr['edge']:.2f}, corner {tr['corner']:.2f} MPa; column anchor cone {a['cone'][0]:.0f} of {a['cone'][1]:.0f} kN")
    print(f"block {p['volume']:.1f} m3, {p['mass']/1000:.0f} t = {p['mass']/a['rotating']:.2f} x rotating machinery; everything {p['total']/1000:.0f} t, cg {np.round(p['cg'], 2).tolist()}, middle of block {np.round(p['centre'], 2).tolist()}")
    for k, d in a["soil"].items():
        print(f"  soil shear modulus {a['g']*k/1e6:.0f} MPa: {np.round(d['hz'], 1).tolist()} Hz, damping {np.round(d['zeta'], 2).tolist()}, magnification at 30 Hz {np.round(d['mag'], 2).tolist()}, block alone {d['vel']:.3f} mm/s")
        v, m = a["skid"][k]
        print(f"     with the skid model: generator bearings {v['30']['generator bearing housings']:.2f}, block {v['30']['block']:.2f}, at 83.5 Hz skid {v['83.5']['steel']:.2f} mm/s; modes", "; ".join(f"{h:.1f} {n}{' ' + d_ if d_ else ''}" for h, n, d_, e in m[:14]))
    pr = a["pressure"]
    print("  soil pressure kPa:", round(pr["weight"] / 1e3, 1), "weight only,", round(pr["worst"][0] / 1e3, 1), "with", pr["worst"][1], f"(edge lifts above 1: {pr['worst'][2]:.2f}); offset", np.round(pr["offset"], 3).tolist(),
          f"m; tipping {pr['tip'][0]:.2f} x ({pr['tip'][1]}), sliding {pr['slide']:.2f} of friction")


if __name__ == "__main__":
    from ..checks import Checks
    a = analyse()
    report(a)
    record(Checks("trial"), a)

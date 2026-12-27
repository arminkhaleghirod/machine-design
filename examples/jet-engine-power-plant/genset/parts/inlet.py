"""Combustion air intake: filter house, silencer, elbow, expansion joint and inlet plenum.

Air path: weather hoods on both long sides, bird screens, coalescers, prefilters, a walkway, 64 final filters, the clean room
between the two filter walls, then out of the +X end through the silencer, down the elbow and into the plenum around the
bellmouth. The clean room also feeds the generator compartment through a collar in its floor.

The first part of this file holds sheet metal and duct helpers that exhaust.py uses as well.
Each side of the filter house is drawn once in side coordinates (u along the wall, s inward from the outer face, z up) and
placed twice, the second time turned half a revolution about the middle of the house.
"""
from __future__ import annotations

import cmath

from build123d import Shell

from ..kit import *
from ..kit import _hex, _single
from .. import layout as L
from ..calc import skid, steelwork
from ..checks import Checks

BASIS = json.loads((BUILD / "basis.json").read_text(encoding="utf-8"))


# ================================================================ sheet metal and duct helpers (shared with exhaust.py)
def YZ(x=0.0):
    """Sketch in (Y, Z), thickness along +X from x."""
    return Location(Plane(origin=(x, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))


def XZ(y=0.0):
    """Sketch in (X, Z), thickness toward -Y from y."""
    return Location(Plane(origin=(0, y, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))


def XY(z=0.0):
    return Location((0, 0, z))


def loop(pts, radii=None) -> Wire:
    """Closed outline in local XY. radii maps a corner index to the radius of its round."""
    n, P = len(pts), [np.array(p, float) for p in pts]
    v3 = lambda q: (float(q[0]), float(q[1]), 0.0)
    if not radii:
        return Wire.make_polygon([v3(p) for p in P], close=True)
    cor, edges = [], []
    for i in range(n):
        p, r = P[i], radii.get(i, 0)
        if r:
            u, v = P[i - 1] - p, P[(i + 1) % n] - p
            u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
            half = math.acos(float(np.clip(u @ v, -1, 1))) / 2
            d = r / math.tan(half)
            b = (u + v) / np.linalg.norm(u + v)
            c = p + b * (r / math.sin(half))
            cor.append((p + u * d, c - b * r, p + v * d))
        else:
            cor.append((p, None, p))
    for i in range(n):
        a, m, b = cor[i]
        if m is not None:
            edges.append(Edge.make_three_point_arc(v3(a), v3(m), v3(b)))
        nx = cor[(i + 1) % n][0]
        if np.linalg.norm(nx - b) > 1e-6:
            edges.append(Edge.make_line(v3(b), v3(nx)))
    return Wire(edges)


def _hole(h) -> Wire:
    """("c", x, y, d) round, ("r", x0, x1, y0, y1[, r]) rectangle, or a list of points."""
    if h[0] == "c":
        return Wire.make_circle(h[3] / 2, Plane(origin=(h[1], h[2], 0)))
    if h[0] == "r":
        x0, x1, y0, y1 = h[1:5]
        r = h[5] if len(h) > 5 else 0
        return loop([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], {i: r for i in range(4)} if r else None)
    return loop(h)


def prism(pts, t, cut_outs=(), radii=None) -> Solid:
    """Flat plate from an outline in local XY, thickness t along +Z, with openings."""
    return Solid.extrude(Face(loop(pts, radii), [_hole(h) for h in cut_outs]), Vector(0, 0, t))


def rpts(x0, x1, y0, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def _offset(pts, t):
    """Open polyline moved t to its left, corners mitred."""
    P = [np.array(p, float) for p in pts]
    n = len(P)
    d = [(P[i + 1] - P[i]) / np.linalg.norm(P[i + 1] - P[i]) for i in range(n - 1)]
    nl = [np.array([-q[1], q[0]]) for q in d]
    out = []
    for i in range(n):
        if i in (0, n - 1):
            out.append(P[i] + nl[0 if i == 0 else -1] * t)
        else:
            a, b = nl[i - 1], nl[i]
            out.append(P[i] + (a + b) / (1 + float(a @ b)) * t)
    return out


def band_pts(pts, t0, t1, radii=None):
    """Outline between two offsets of an open polyline, with its corner radii (given for the line itself)."""
    n = len(pts)
    a, b = _offset(pts, t0), _offset(pts, t1)
    rr = {}
    for i, r in (radii or {}).items():
        u, v = np.array(pts[i], float) - np.array(pts[i - 1], float), np.array(pts[i + 1], float) - np.array(pts[i], float)
        turn = 1.0 if u[0] * v[1] - u[1] * v[0] > 0 else -1.0
        for k, t in ((i, t0), (2 * n - 1 - i, t1)):
            if r - turn * t > 0.01:
                rr[k] = r - turn * t
    return a + b[::-1], rr


def strip(pts, t, width, radii=None, t0=0.0) -> Solid:
    """Folded or rolled sheet: an open polyline in local XY, t thick on its left (negative t: on its right), width along +Z.
    radii gives the bend radius on the drawn line. t0 starts the thickness away from the line."""
    q, rr = band_pts(pts, t0, t0 + t, radii)
    return prism(q, width, radii=rr)


def ring(outer, inner, t, pts=(), d=0.0) -> Solid:
    """Flat rectangular frame from local z = 0 to t. outer and inner are (x0, x1, y0, y1); pts are hole centres of diameter d."""
    s = prism(rpts(*outer), t, [("r", *inner)])
    return holes(s, [Location((x, y, t)) for x, y in pts], d) if len(pts) else s


def around(x0, x1, y0, y1, pitch):
    """Evenly spaced points round a rectangle, one on every corner."""
    nx, ny = max(1, math.ceil((x1 - x0) / pitch - 1e-6)), max(1, math.ceil((y1 - y0) / pitch - 1e-6))
    p = [(x0 + (x1 - x0) * i / nx, y) for y in (y0, y1) for i in range(nx + 1)]
    return p + [(x, y0 + (y1 - y0) * j / ny) for x in (x0, x1) for j in range(1, ny)]


def spread(a, b, pitch):
    """Evenly spaced values from a to b, no further apart than pitch."""
    n = max(1, math.ceil(abs(b - a) / pitch - 1e-6))
    return [a + (b - a) * i / n for i in range(n + 1)]


def grow(r0, r1, length, off):
    """Two rectangles (u0, u1, v0, v1) a distance apart, moved outward so each sloping wall is offset by off along its own normal."""
    a, b = [], []
    for k, sg in enumerate((-1, 1, -1, 1)):
        q = off * math.hypot(1.0, (r1[k] - r0[k]) / length)
        a.append(r0[k] + sg * q)
        b.append(r1[k] + sg * q)
    return tuple(a), tuple(b)


def _rect3(r, a, axis):
    u0, u1, v0, v1 = r
    return [(a, u, v) if axis == "x" else (u, v, a) for u, v in ((u0, v0), (u1, v0), (u1, v1), (u0, v1))]


def taper(r0, r1, a0, a1, axis="x") -> Solid:
    """Solid tapered duct between two rectangles. axis "x": rectangles in (Y, Z); axis "z": in (X, Y). All six faces are true planes."""
    p, q = _rect3(r0, a0, axis), _rect3(r1, a1, axis)
    poly = lambda *v: Face(Wire.make_polygon(v, close=True))
    s = Solid(Shell([poly(*p[::-1]), poly(*q)] + [poly(p[i], p[(i + 1) % 4], q[(i + 1) % 4], q[i]) for i in range(4)]))
    return s if s.volume > 0 else Solid(s.wrapped.Reversed())


def taper_shell(r0, r1, a0, a1, off, t, axis="x"):
    """Tapered duct wall t thick, its inside face off away from the given rectangles."""
    ln = a1 - a0
    i0, i1 = grow(r0, r1, ln, off)
    o0, o1 = grow(r0, r1, ln, off + t)
    k = 50.0 / ln
    ext = lambda p, q: (tuple(x - (y - x) * k for x, y in zip(p, q)), tuple(y + (y - x) * k for x, y in zip(p, q)))
    e0, e1 = ext(i0, i1)
    return cut(taper(o0, o1, a0, a1, axis), taper(e0, e1, a0 - 50, a1 + 50, axis))


def mesh_panel(w, h, pitch, wire, x0=0.0, y0=0.0):
    """Woven wire cloth as two crossing layers of straight wires, local z from 0 to 2 wires."""
    out = [box(x0, x0 + w, y0 + q - wire / 2, y0 + q + wire / 2, 0, wire) for q in np.arange(pitch / 2, h, pitch)]
    return out + [box(x0 + q - wire / 2, x0 + q + wire / 2, y0, y0 + h, wire, 2 * wire) for q in np.arange(pitch / 2, w, pitch)]


def members(s, name, a, b, t, runs, up=(0, 0, 1), **kw):
    """Hollow section members between point pairs. Equal lengths become one part number."""
    by = {}
    for p0, p1 in runs:
        loc, ln = along(p0, p1, up)
        by.setdefault(round(ln, 2), []).append(loc)
    for ln, locs in by.items():
        s.add(name, hss(a, b, t, ln), locs, **kw)


def flats(s, name, b, t, runs, up=(0, 0, 1), **kw):
    """Flat bars between point pairs: b is the depth along `up`, t the thickness across it."""
    by = {}
    for p0, p1 in runs:
        loc, ln = along(p0, p1, up)
        by.setdefault(round(ln, 2), []).append(loc)
    for ln, locs in by.items():
        s.add(name, box(-t / 2, t / 2, -b / 2, b / 2, 0, ln), locs, **kw)


def lug(w=120.0, h=110.0, t=20.0, eye=36.0) -> Solid:
    """Lifting lug standing on z = 0 in the local XZ plane, thickness centred on y = 0."""
    r = w * 0.36
    body = prism([(-w / 2, 0), (w / 2, 0), (w / 2, 20), (r, h), (-r, h), (-w / 2, 20)], t, [("c", 0, h - r, eye)], {3: r * 0.9, 4: r * 0.9})
    return body.moved(XZ(t / 2))


def lug_plate(h, u=120.0, t=25.0, r=45.0, eye=40.0, foot=60.0) -> Solid:
    """Lifting plate for a duct wall, h high, welded between a stiffener and the flange or stiffener above it.
    Local X points away from the wall, Y up, thickness centred on Z. The eye stands u off the wall, clear of the flange."""
    c, p = (u, h - 15 - r), (foot, h - 155 - r)
    d, a = math.dist(p, c), math.atan2(c[1] - p[1], c[0] - p[0]) - math.asin(r / math.dist(p, c))
    k = math.sqrt(d * d - r * r)
    pts = [(0, 0), (foot, 0), p, (p[0] + k * math.cos(a), p[1] + k * math.sin(a)), (u, h - 15), (foot, h - 15), (foot, h), (0, h)]
    q = XY(-t / 2) * Location((*c, 0))
    return cut(fuse(prism(pts, t).moved(XY(-t / 2)), rod(2 * r, t).moved(q)), rod(eye, t + 2).moved(q * XY(-1)))


def on_side(x, sg, y, z):
    """Placement on a side wall at Y = sg * y: local X points away from the wall, local Y up."""
    return Location(Plane(origin=(x, sg * y, z), x_dir=(0, sg, 0), z_dir=(sg, 0, 0)))


def lug_shear(m, r, eye, t):
    """Shear beside the eye, MPa, when two of four lugs carry a piece of m kg with 1.5 for snatching."""
    return m * 9.81 * 1.5 / 2 / (2 * (r - eye / 2) * t)


# ================================================================ acoustics and flow (shared with exhaust.py)
BANDS = (31.5, 63, 125, 250, 500, 1000, 2000, 4000, 8000)
A_WEIGHT = (-39.4, -26.2, -16.1, -8.6, -3.2, 0.0, 1.2, 1.0, -1.1)
AIR_ABS = (0, 0, 0, 0.1, 0.2, 0.5, 1.1, 3.0, 9.0)                       # dB over 120 m, 15 C, 70 % humidity
STACK_90 = (-2, -3, -4, -6, -8, -10, -12, -14, -16)                     # TM 5-805-4 table C-23, 90 degrees from the axis of the opening


def wool_wave(f, sigma, T=288.15, R=287.05, g=1.4):
    """Characteristic impedance and wave number of mineral wool (Miki's equations). sigma: flow resistivity, N s/m4, at temperature T, K."""
    rho, c = 101325.0 / (R * T), math.sqrt(g * R * T)
    y = f / sigma * rho / 1.204
    return rho * c * (1 + 0.070 * y**-0.632 - 0.107j * y**-0.632), 2 * math.pi * f / c * (1 + 0.109 * y**-0.618 - 0.160j * y**-0.618)


def liner_mode(f, h, d, sigma, T, R=287.05, g=1.4, open_=0.35, sheet=0.0015, hole=0.005):
    """Least attenuated sound wave between two absorbing baffles, dB per metre.

    h: half the gap, d: half the baffle, m. Solves the wave equation in gap and wool together, with the perforated face as a mass.
    Starts from many points and keeps the weakest loss, so no wave that slips through is missed."""
    rho, w = 101325.0 / (R * T), 2 * math.pi * f
    k0 = w / math.sqrt(g * R * T)
    z, ka = wool_wave(f, sigma, T, R, g)
    rhoa = z * ka / w
    zp = 1j * w * rho * (sheet + 0.85 * hole * (1 - 1.13 * math.sqrt(open_))) / open_

    def F(x):                                                               # x: wave number across the gap times h
        kp = cmath.sqrt(ka * ka - k0 * k0 + (x / h) ** 2)
        adm = 1j * kp * cmath.tan(kp * d) / (w * rhoa)
        return x * cmath.sin(x) - h * 1j * w * rho * adm / (1 + zp * adm) * cmath.cos(x)

    best = math.inf
    for x0 in (complex(p, q) for p in np.arange(0.05, 8.0, 0.45) for q in (0.02, 0.3, 0.9, 1.6)):
        a, b, e = x0, x0 * 1.001, x0 * (1 + 0.001j)
        try:
            fa, fb, fe = F(a), F(b), F(e)
            for _ in range(60):                                             # Muller's method
                q = (e - b) / (b - a)
                A, B, C = q * fe - q * (1 + q) * fb + q * q * fa, (2 * q + 1) * fe - (1 + q) ** 2 * fb + q * q * fa, (1 + q) * fe
                r = cmath.sqrt(B * B - 4 * A * C)
                n = e - (e - b) * 2 * C / (B + r if abs(B + r) > abs(B - r) else B - r)
                a, b, e, fa, fb, fe = b, e, n, fb, fe, F(n)
                if abs(e - b) < 1e-11 * (1 + abs(e)):
                    break
        except (ZeroDivisionError, OverflowError):
            continue
        if abs(e) > 1e-4 and abs(fe) < 1e-6:
            best = min(best, 8.686 * abs(cmath.sqrt(k0 * k0 - (e / h) ** 2).imag))
    return best


THIRDS = (2 ** (-1 / 3), 1.0, 2 ** (1 / 3))


def octave(loss, f):
    """Loss in the octave round f, dB, from a function that gives it at one frequency: mean of the energy let through in three thirds."""
    return -10 * math.log10(sum(10 ** (-min(loss(f * k), 90.0) / 10) for k in THIRDS) / 3)


def lining_alpha(f, d, sigma=15000.0, sheet=0.0015, hole=0.005, open_=0.35):
    """Share of diffuse sound swallowed by a wool lining d m deep behind perforated sheet, on a rigid wall. Octave mean."""
    th = np.linspace(0.01, math.radians(89), 90)
    out = []
    for q in (f * k for k in THIRDS):
        z, k = wool_wave(q, sigma)
        w = 2 * math.pi * q
        kp = np.sqrt(k**2 - (w / 340.3 * np.sin(th)) ** 2 + 0j)
        zs = (-1j * z * k / kp / np.tan(kp * d) + 1j * w * 1.204 * (sheet + 0.85 * hole * (1 - 1.13 * math.sqrt(open_))) / open_) * np.cos(th)
        out.append(float(np.sum((1 - abs((zs - 413) / (zs + 413)) ** 2) * np.sin(2 * th)) * (th[1] - th[0])))
    return sum(out) / 3


def plate_tl(f, t=0.0, m=None, eta=0.03):
    """Sound reduction of a steel plate t m thick, or of a limp skin of m kg/m2, dB (Sharp's method)."""
    m_ = 7850.0 * t if m is None else m
    ml = lambda x: 10 * math.log10(1 + (math.pi * x * m_ / 413) ** 2) - 5.5
    if m is not None:
        return ml(f)
    fc = 340.3**2 / (1.8 * 5050 * t)                                        # where bending waves in the plate run as fast as sound in air
    dip = 20 * math.log10(fc * m_) + 10 * math.log10(eta) - 45
    if f <= fc / 2:
        return ml(f)
    if f <= fc:
        return ml(fc / 2) + (dip - ml(fc / 2)) * math.log2(2 * f / fc)
    return min(ml(f), 10 * math.log10(1 + (math.pi * f * m_ / 413) ** 2) + 10 * math.log10(2 * eta * f / (math.pi * fc)))


def far_level(lw, minus, loss, r=120.0, extra=0.0):
    """Octave levels and dB(A) at distance r beside an opening of sound power lw, spreading over a half sphere."""
    lp = [lw - m - q + D + extra - 20 * math.log10(r) - 8 - a for m, q, D, a in zip(minus, loss, STACK_90, AIR_ABS)]
    return lp, 10 * math.log10(sum(10 ** ((p + a) / 10) for p, a in zip(lp, A_WEIGHT)))


def screen_loss(pitch, wire):
    """Loss coefficient of woven wire on the approach velocity (Idelchik, round wire)."""
    f = (1 - wire / pitch) ** 2
    return 1.3 * (1 - f) + (1 / f - 1) ** 2


def panel_stress(p, a, b, t):
    """Largest bending stress in a flat plate panel clamped by its stiffeners, MPa. p in kPa, sizes in mm (Roark, table 11.4 case 8)."""
    s, l = min(a, b), max(a, b)
    beta = float(np.interp(l / s, [1, 1.2, 1.4, 1.6, 1.8, 2, 5], [0.3078, 0.3834, 0.4356, 0.4680, 0.4872, 0.4974, 0.5]))
    return beta * p / 1000 * (s / t) ** 2


def mass_split(s, region):
    """Weight and centre of gravity of every group of placed parts. region(point) names the group."""
    out = {}
    for i in s.items.values():
        c = i.shape.center()
        q = np.array([c.X, c.Y, c.Z, 1.0])
        for m in i.mats:
            p = (m @ q)[:3]
            g = out.setdefault(region(p), [0.0, np.zeros(3)])
            g[0] += i.mass
            g[1] += p * i.mass
    return {k: (m, c / m) for k, (m, c) in out.items()}


def reactions(m, c, pts):
    """Vertical load on each support point from a weight m (kg) at c, taken as a rigid body on equal springs. Returns kN."""
    A = np.array([[1.0] * len(pts), [p[0] - c[0] for p in pts], [p[1] - c[1] for p in pts]])
    return A.T @ np.linalg.solve(A @ A.T, np.array([m * 9.81 / 1000, 0, 0]))


# ================================================================ filter house, main sizes
HX0, HX1 = L.FILTER_HOUSE[0]
HY0, HY1 = L.FILTER_HOUSE[1]
Z_STEEL = L.FILTER_HOUSE[2][0]                        # top of the supporting steel (by others)
XC, YC = (HX0 + HX1) / 2, (HY0 + HY1) / 2             # middle of the house: X -4100, Y 350
HL, HW = (HX1 - HX0) / 2, (HY1 - HY0) / 2             # half length 2600, half width 2700
W8 = (201.0, 165.0, 10.2, 6.2, 10.0)                  # W8x24
C8 = (201.0, 75.0, 11.0, 8.0)                         # perimeter channel: depth, flange, flange thickness, web
T_FL = 5.0
Z_FL = Z_STEEL + W8[0] + T_FL                         # walking surface, Z 4556
PITCH = 610.0                                         # filter grid
CURB = 24.0
ROWS = [Z_FL + CURB + PITCH * (k + 0.5) for k in range(4)]
BAYS = [(i - 3.5) * PITCH for i in range(8)]
LINES = [(i - 4) * PITCH for i in range(9)]
FALL, RIDGE = 0.015, 7135.0                           # roof falls to both long sides; underside height at the ridge
zr = lambda q: RIDGE - FALL * (HW - q)                # roof underside at side coordinate s
SIDE = (Location((XC, HY0, 0)), Location((XC, HY1, 0), (0, 0, 180)))
GIRDER_Y = (-1750.0, 2350.0)                          # over the two column rows
CROSS_X = (-5760.0, -4740.0, -3570.0, -2400.0)
COLLAR = ((-5600.0, -4900.0), (L.Y_GEN - 1000.0, L.Y_GEN + 1000.0))     # floor opening for the generator air, on the generator's axis
S1, S2 = 240.0, 1090.0                                # sealing planes of the two filter walls, side coordinate s
OUTLET = (-1252.0, 1252.0, Z_FL, 7052.0)              # opening in the +X end wall (Y0, Y1, Z0, Z1). The silencer bolts straight onto it
DOOR = (650.0, 1900.0, Z_FL + 84)                     # width, height, sill
DOORS = {"left walkway": HY0 + 703.0, "right walkway": HY1 - 703.0, "clean room": 825.0}
IMPL = (540.0, 1400.0, 5350.0)                        # implosion door opening: width, height, sill
IMPL_Y = (-670.0, -26.0)
ICE_S, ICE_Z = 150.0, 6715.0                          # anti-icing header: side coordinate, height of its supply nozzle

E_HOUSE = (-2400, 0, 2600)
E_SIL, E_ELB, E_JNT = (-900, 0, 2600), (0, 0, 2600), (0, 0, 1100)


class Tagged:
    """Gives standard hardware its own part number suffix so bolts travel with their parts when the model is pulled apart."""

    def __init__(self, s, tag, explode):
        self.s, self.tag, self.explode = s, tag, explode

    def std(self, pn, name, make, locs, *, mat, explode=None, kind="std", note=""):
        pn = f"{pn}-{self.tag}"
        if pn in self.s.items:
            name = self.s.items[pn].name
        return self.s.std(pn, name, make, locs, mat=mat, explode=explode or self.explode, kind=kind, note=note)


def both(s, name, shape, pts, out=0.0, up=0.0, **kw):
    """A part used on both filter walls. The L or R after the number only tells the exploded view which way to move it."""
    s.n += 1
    for tag, S, sg in (("L", SIDE[0], -1), ("R", SIDE[1], 1)):
        s.add(name, shape, [S * (p if isinstance(p, Location) else Location(p)) for p in pts], pn=f"{s.prefix}-{s.n}{tag}",
              explode=(E_HOUSE[0], sg * out, E_HOUSE[2] + up), **kw)


def both_bolts(s, d, pts, out, **kw):
    for tag, S, sg in (("HL", SIDE[0], -1), ("HR", SIDE[1], 1)):
        bolts(Tagged(s, tag, (E_HOUSE[0], sg * out, E_HOUSE[2])), d, [S * p for p in pts], **kw)


def coped(section, ln, c0, c1, drop=14.0):
    """W section with both flanges cut back at its ends so its web can reach the web of the beam it frames into."""
    d, b, tf = section[0], section[1], section[2]
    s = ibeam(section, ln)
    tools = []
    for z0, z1, c in ((-1, c0, c0), (ln - c1, ln + 1, c1)):
        if c:
            tools += [box(-b, b, sg * d / 2 - (tf + drop if sg > 0 else 1), sg * d / 2 + (1 if sg > 0 else tf + drop), z0, z1) for sg in (-1, 1)]
    return cut(s, *tools)


# ================================================================ filter house, base and floor
def house_base(s):
    zc = Z_STEEL + W8[0] / 2
    kw = dict(mat="A992", explode=E_HOUSE)
    d, b, tf, tw = C8
    s.add("Filter house main beam W8x24", coped(W8, 2 * HL - 2 * tw, b - tw + 8, b - tw + 8), [along((HX0 + tw, y, zc), (HX1 - tw, y, zc))[0] for y in GIRDER_Y], **kw,
          note="Sits directly over a row of support columns. The steel below it is supplied by others.")
    side = channel(d, b, tf, tw, 2 * HL)
    s.add("Filter house edge channel, long side", side,
          [Location(Plane(origin=(HX0, HY0, zc), x_dir=(0, 1, 0), z_dir=(1, 0, 0))), Location(Plane(origin=(HX1, HY1, zc), x_dir=(0, -1, 0), z_dir=(-1, 0, 0)))], **kw)
    ln = 2 * HW - 2 * tw
    end = cut(channel(d, b, tf, tw, ln), *[box(-1, b + 1, sg * d / 2 - (tf + 6 if sg > 0 else 1), sg * d / 2 + (1 if sg > 0 else tf + 6), z0, z1)
                                          for sg in (-1, 1) for z0, z1 in ((-1, b - tw + 5), (ln - b + tw - 5, ln + 1))])
    end_out = holes(end, [frame((0, zc - z, HY1 - tw - y), (-1, 0, 0)) for y, z in SBOLT if z < Z_FL], 13.5, depth=tw + 2)
    s.add("Filter house edge channel, door end", end, Location(Plane(origin=(HX0, HY0 + tw, zc), x_dir=(1, 0, 0), z_dir=(0, -1, 0))) * Location((0, 0, -ln)), **kw)
    s.add("Filter house edge channel, outlet end", end_out, Location(Plane(origin=(HX1, HY1 - tw, zc), x_dir=(-1, 0, 0), z_dir=(0, -1, 0))), **kw)
    # floor beams in two halves, bolted at the ridge line where the house splits for transport
    g0, g1 = GIRDER_Y
    pl, runs = 12.0, []
    cg, ce = W8[1] / 2 - W8[3] / 2 + 8, b - tw + 8
    for y0, y1, c0, c1 in ((HY0 + tw, g0 - W8[3] / 2, ce, cg), (g0 + W8[3] / 2, YC - pl, cg, 0), (YC + pl, g1 - W8[3] / 2, 0, cg), (g1 + W8[3] / 2, HY1 - tw, cg, ce)):
        s.add("Floor beam W8x24", coped(W8, y1 - y0, c0, c1), [along((x, y0, zc), (x, y1, zc))[0] for x in CROSS_X], **kw)
    ep = holes(box(-W8[1] / 2, W8[1] / 2, -pl, 0, -W8[0] / 2, W8[0] / 2), [frame((x, 0, z), (0, 1, 0)) for x in (-50, 50) for z in (-55, 55)], 17.5)
    s.add("Floor beam splice plate", ep, [Location((x, YC, zc)) for x in CROSS_X] + [Location((x, YC, zc), (0, 0, 180)) for x in CROSS_X], mat="A572-50", explode=E_HOUSE,
          note="The house travels as two halves, each narrow enough for a truck, and is bolted together here.")
    bolts(Tagged(s, "HB", E_HOUSE), 16, [frame((x + q, YC + pl, zc + z), (0, 1, 0)) for x in CROSS_X for q in (-50, 50) for z in (-55, 55)], grip=2 * pl)
    rw, rz = (W8[1] - W8[3]) / 2, W8[0] / 2 - W8[2]
    rib = prism([(0, 12 - rz), (12, -rz), (rw, -rz), (rw, rz), (12, rz), (0, rz - 12)], 8).moved(YZ(-4))
    spots = [(x, y) for x in (-6500.0, -2520.0) for y in GIRDER_Y]
    s.add("Bearing stiffener", rib, [Location((x, y + W8[3] / 2, zc)) for x, y in spots] + [Location((x, y - W8[3] / 2, zc), (0, 0, 180)) for x, y in spots], mat="A36", explode=E_HOUSE,
          note="Stops the beam web from buckling where it stands on the support steel.")
    # floor
    drains = [(XC + sg * u, HY0 + q) for sg in (1,) for u in (-2200, 2200) for q in (157.0,)] + [(XC + u, HY1 - 157.0) for u in (-2200, 2200)]
    traps = [(-3000.0, HY0 + 420.0), (-3000.0, HY1 - 420.0), (-3000.0, -600.0)]
    xs = [HX0, CROSS_X[1], CROSS_X[3], HX1]
    for sg, y0, y1 in ((-1, HY0, YC), (1, YC, HY1)):
        for a, b_ in zip(xs[:-1], xs[1:]):
            pts = rpts(a, b_, y0, y1)
            if a == HX0:                                                              # collar opening reaches the split line
                (cx0, cx1), (cy0, cy1) = COLLAR
                pts = [(a, y0), (b_, y0), (b_, y1), (cx1, y1), (cx1, cy0), (cx0, cy0), (cx0, y1), (a, y1)] if sg < 0 else \
                      [(a, y0), (cx0, y0), (cx0, cy1), (cx1, cy1), (cx1, y0), (b_, y0), (b_, y1), (a, y1)]
            hl = [("c", x, y, 61) for x, y in drains + traps if a < x < b_ and y0 < y < y1]
            s.add("Floor plate", prism(pts, T_FL, hl).moved(XY(Z_FL - T_FL)), mat="304L", explode=E_HOUSE,
                  note="Stainless, seam welded. Anything that rusts behind the final filters would end up in the engine.")
    jy = [y for y in (-2050.0, -1400.0, -950.0, -500.0, -50.0, 750.0, 1200.0, 1650.0, 2050.0, 2700.0)]
    xb = [HX0 + b, *CROSS_X, HX1 - b]
    runs = {}
    for i, (a, c) in enumerate(zip(xb[:-1], xb[1:])):
        a, c = a + (W8[1] / 2 if i else 0) + 2, c - (W8[1] / 2 if i < 4 else 0) - 2
        for y in jy:
            if i == 1 and COLLAR[1][0] - 60 < y < COLLAR[1][1] + 60:
                continue
            runs.setdefault(round(c - a, 1), []).append(Location(Plane(origin=(a, y, Z_FL - T_FL), x_dir=(0, 0, -1), z_dir=(1, 0, 0))))
    for ln_, at_ in runs.items():
        s.add("Floor joist, angle 75 x 50 x 6", angle(75, 50, 6, ln_), at_, mat="A36", explode=E_HOUSE, note="Welded under the floor plate so it does not drum or sag between the beams.")
    cap = tube(110, 48, 3).moved(XY(Z_FL)).fuse(*[box(-24.5, 24.5, q - 2, q + 2, Z_FL, Z_FL + 3) for q in (-16, 0, 16)])
    s.add("Floor drain grate", _single(cap), [Location((x, y, 0)) for x, y in drains + traps], mat="316L", explode=E_HOUSE)
    s.add("Floor drain spigot", tube(60.3, 54.8, 170).moved(XY(Z_FL - 170)), [Location((x, y, 0)) for x, y in drains], mat="316L", explode=E_HOUSE,
          note="Drains rain and coalesced water caught ahead of the filters. Piped to the site drain by others.")
    seal = [(0, 0, Z_FL), (0, 0, Z_FL - 150), (0, 0, Z_FL - 330), (120, 0, Z_FL - 330), (120, 0, Z_FL - 180), (260, 0, Z_FL - 180)]
    s.add("Drain with water seal", sweep_tube(seal, 60.3, 54.8, 58.0), [Location((x, y, 0)) for x, y in traps], mat="316L", explode=E_HOUSE,
          note="The water in the bend stops the engine sucking unfiltered air up the drain. Seal depth 150 mm of water.")


# ================================================================ filter house, the two filter walls
HOOD_W, HOOD_OUT, HOOD_TOP = 1216.0, 620.0, 285.0     # width, reach, top edge above the row centre
SCREEN = (12.7, 1.6)                                  # bird screen pitch and wire
SCREEN_LINE = ((-HOOD_OUT + 8, HOOD_TOP - HOOD_OUT - 60), (-4.0, 4 - HOOD_TOP))     # underside of the screen in (s, z)
FINAL_DEPTH = 292.0


def hood():
    """Weather hood for two filter bays, side coordinates with the row centre at z = 0."""
    zt, o, w = HOOD_TOP, HOOD_OUT, HOOD_W
    sheet = strip([(0, zt + 40), (0, zt), (-o, zt - o), (-o, zt - o - 60), (-o + 17, zt - o - 60)], -2.0, w)
    p, q = SCREEN_LINE
    cheek = prism([(0, zt), (-o, zt - o), (-o, zt - o - 60), p, q, (0, q[1])], 2.0)
    tabs = [box(a, a + 28, -2, 0, -240, 240) for a in (2, w - 30)]
    ledge = strip([p, q], -2.0, 16)
    s = fuse(sheet.moved(YZ()), cheek.moved(YZ()), cheek.moved(YZ(w - 2)), ledge.moved(YZ(1)), ledge.moved(YZ(w - 17)), *tabs)
    top = [frame((u - 2, -2, zt + 20), (0, -1, 0)) for u in (120, 305, 490, 730, 915, 1100)]
    sides = [frame((u, -2, z), (0, -1, 0)) for u in (18, w - 18) for z in (-150, 150)]
    return holes(s, top + sides, 9, depth=4), top, sides


def pleats(w, h, depth, n, t=1.2):
    """Folded filter media: n folds across width w, height h along local Z, depth along local Y."""
    x = np.linspace(-w / 2 + 2, w / 2 - 2, 2 * n + 1)
    return strip([(float(a), 3.0 if i % 2 else depth - 3.0) for i, a in enumerate(x)], t, h, t0=-t / 2)


def house_sides(s):
    H = lambda q: zr(q) - Z_FL
    # ---------------- outer wall: posts, rails and hoods
    post = hss(75, 75, 5, H(0))
    hole = lambda us: [frame((u, -37.5, r + z - Z_FL), (0, -1, 0)) for u in us for r in ROWS for z in (-150, 150)]
    out = 1500
    both(s, "Hood wall post, HSS 75 x 75 x 5", post, [(u, 37.5, Z_FL) for i, u in enumerate(LINES) if i % 2], out=out, mat="A500C")
    both(s, "Hood wall post, HSS 75 x 75 x 5, drilled both sides", holes(post, hole((-20, 20)), 8, depth=6), [(u, 37.5, Z_FL) for u in LINES[2:-1:2]], out=out, mat="A500C",
         note="Holes take M8 rivet nuts for the hood flanges.")
    both(s, "Hood wall end post, HSS 75 x 75 x 5, left hand", holes(post, hole((20,)), 8, depth=6), [(LINES[0], 37.5, Z_FL)], out=out, mat="A500C")
    both(s, "Hood wall end post, HSS 75 x 75 x 5, right hand", holes(post, hole((-20,)), 8, depth=6), [(LINES[-1], 37.5, Z_FL)], out=out, mat="A500C")
    lr = PITCH - 75
    rail = hss(75, 50, 4, lr)
    to_u = YZ(-lr / 2)
    both(s, "Hood wall sill rail, HSS 75 x 50 x 4", rail.moved(to_u), [(u, 37.5, Z_FL + 25) for u in BAYS], out=out, mat="A500C")
    drilled = holes(rail.moved(to_u), [frame((q, -37.5, 0), (0, -1, 0)) for q in (-185, 0, 185)], 8, depth=6)
    both(s, "Hood wall rail, HSS 75 x 50 x 4", drilled, [(u, 37.5, r + PITCH / 2) for u in BAYS for r in ROWS], out=out, mat="A500C")
    top = ROWS[-1] + PITCH / 2 + 25
    both(s, "Eave closing plate", box(-lr / 2, lr / 2, 0, 5, top, zr(0)), [(u, 30, 0) for u in BAYS], out=out, mat="A36")
    end_w = HL - 4 - (LINES[-1] + 37.5)
    both(s, "Hood wall end plate", box(LINES[-1] + 37.5, LINES[-1] + 37.5 + end_w, 0, 4, Z_FL, zr(0)), [(0, 0, 0), Location((-(2 * LINES[-1] + 75 + end_w), 0, 0))], out=out, mat="304L")
    hd, t_h, s_h = hood()
    spots = [(LINES[2 * m] + 2, 0, r) for m in range(4) for r in ROWS]
    both(s, "Weather hood", hd, spots, out=2700, mat="304L", cover=True,
         note="Air has to turn upward under the hood at about 2.5 m/s, too slowly to lift raindrops. Fog and snow are left to the coalescers.")
    both_bolts(s, 8, [Location(p) * q for p in spots for q in t_h + s_h], 2700, L=20, nut=False, grade="A2-70")
    # bird screens rest on ledges inside the hood and lift out for cleaning
    (ya, za), (yb, zb) = SCREEN_LINE
    a, ln = math.atan2(zb - za, yb - ya), math.hypot(zb - za, yb - ya)
    w = HOOD_W - 8
    fr = fuse(ring((0, w, 0, ln), (20, w - 20, 20, ln - 20), 2), ring((0, w, 0, ln), (2, w - 2, 2, ln - 2), 20))
    tilt = Location(Plane(origin=(4, ya, za), x_dir=(1, 0, 0), z_dir=(0, -math.sin(a), math.cos(a))))
    both(s, "Bird screen frame", fr.moved(tilt), spots, out=2300, mat="304L")
    both(s, "Bird screen, 12.7 mm woven wire", [q.moved(tilt * XY(2)) for q in mesh_panel(w - 6, ln - 6, *SCREEN, 3, 3)], spots, out=2300, mat="304L", kind="buy",
         note="1.6 mm wire at 12.7 mm. Keeps birds, leaves and litter out.")

    # ---------------- first filter wall: coalescer and prefilter, both changed from the walkway
    cells = [(u, 0, r) for u in BAYS for r in ROWS]
    o1 = 900
    both(s, "First stage mullion, HSS 50 x 50 x 4", hss(50, 50, 4, H(S1 - 50)), [(u, S1 - 25, Z_FL) for u in LINES], out=o1, mat="A500C")
    f1 = cut(box(-303, 303, S1, S1 + 110, -303, 303), box(-301, 301, S1 + 3, S1 + 111, -301, 301), box(-280, 280, S1 - 1, S1 + 4, -280, 280),
             *[box(q - 25, q + 25, S1 + 8, S1 + 16, -304, -300) for q in (-200, 0, 200)])
    both(s, "First stage holding frame", f1, cells, out=o1, mat="304L", note="Seal welded to its neighbours and to the mullions. Slots in the bottom let caught water out.")
    both(s, "Coalescer gasket", box(-296, 296, S1 + 3, S1 + 6, -296, 296).cut(box(-283, 283, S1, S1 + 9, -283, 283)), cells, out=o1 - 100, mat="RUBBER", kind="buy")
    both(s, "Coalescer frame", box(-296, 296, S1 + 6, S1 + 56, -296, 296).cut(box(-294, 294, S1, S1 + 60, -294, 294)), cells, out=o1 - 150, mat="304L", kind="buy", mass=1.4)
    both(s, "Coalescer pad", box(-294, 294, S1 + 8, S1 + 54, -294, 294), cells, out=o1 - 150, mat="FILTER", kind="buy", mass=1.1, spec="Knitted glass and polyester pad, ISO 16890 coarse",
         note="Fog and drizzle join into drops here and run down instead of soaking the filters behind.")
    both(s, "Prefilter frame", box(-296, 296, S1 + 56, S1 + 106, -296, 296).cut(box(-292, 292, S1, S1 + 120, -292, 292)), cells, out=o1 - 350, mat="PANEL", kind="buy", mass=0.6, spec="Moulded ABS frame")
    both(s, "Prefilter media", pleats(584, 584, 44, 28).moved(Location((0, S1 + 60, -292))), cells, out=o1 - 350, mat="FILTER", kind="buy", mass=0.8, tol=0.4,
         spec="Pleated synthetic media, ISO 16890 ePM10 60 %", note="Takes the coarse dust. Can be changed with the engine running because the final filters stay in place.")
    clip = strip([(303, 315), (303, 350), (275, 350), (262, 346)], -1.5, 30).moved(XY(-15))
    quarter = [Location((0, 0, 0), (0, q, 0)) for q in (0, 90, 180, 270)]
    both(s, "Filter clip", clip.moved(Location((0, S1 - 240, 0))), [Location(c) * q for c in cells for q in quarter], out=o1 - 450, mat="304L", kind="buy", tol=0.3,
         spec="301 spring stainless, 1.5 mm", note="Hooks over the frame edge and presses the filter onto its gasket. No loose nuts.")
    tray = strip([(S1, -PITCH / 2 - 2), (S1 - 62, -PITCH / 2 - 14), (S1 - 62, -PITCH / 2 - 2)], -1.5, 2 * 279.5).moved(YZ(-279.5))
    both(s, "Drip tray", tray, [(u, 0, r) for u in BAYS for r in ROWS[1:]], out=o1, mat="304L", note="Leads caught water sideways to the mullions so it does not wet the row below.")
    walls_closed(s, S1, 110.0, o1, "First stage")

    # ---------------- second filter wall: final filters, sealed to the clean room
    o2 = 250
    f2 = cut(box(-303, 303, S2 - 34, S2 + 3, -303, 303), box(-301, 301, S2 - 35, S2, -301, 301), box(-280, 280, S2 - 1, S2 + 4, -280, 280))
    both(s, "Final filter holding frame", f2, cells, out=o2, mat="304L", note="Seal welded all round, so the only way to the engine leads through a filter.")
    both(s, "Final stage mullion, HSS 50 x 50 x 4", hss(50, 50, 4, H(S2 + 3)), [(u, S2 + 28, Z_FL) for u in LINES], out=o2, mat="304L", spec="304L hollow section, ASTM A554")
    both(s, "Final filter gasket", box(-296, 296, S2 - 5, S2, -296, 296).cut(box(-283, 283, S2 - 9, S2 + 4, -283, 283)), cells, out=o2 + 100, mat="RUBBER", kind="buy")
    fr, md = final_filter()
    both(s, "Final filter element, frame", fr, cells, out=o2 + 220, mat="PANEL", kind="buy", mass=3.0, spec="Moulded ABS frame", finish="white")
    both(s, "Final filter element, media packs", md, cells, out=o2 + 220, mat="FILTER", kind="buy", mass=3.9, spec="Pleated glass fibre media, ISO 29461-1 T10, 21 m2",
         note="592 x 592 x 292 mm, rated 3,400 m3/h at 160 Pa clean.")
    both(s, "Filter clip, final stage", clip.moved(Location((0, S2 - 34 - 350, 0), (0, 0, 0)) * Location((0, 700, 0), (180, 0, 0))), [Location(c) * q for c in cells for q in quarter],
         out=o2 + 350, mat="304L", kind="buy", tol=0.3, spec="301 spring stainless, 1.5 mm")
    walls_closed(s, S2, -34.0, o2, "Final stage")
    zw = ROWS[1] + PITCH / 2
    both(s, "Waler, HSS 50 x 50 x 4", hss(50, 50, 4, 2 * LINES[-1] + 50).moved(YZ(LINES[0] - 25)), [(0, S2 + 78, zw)], out=o2, mat="304L", spec="304L hollow section, ASTM A554",
         note="Cuts the height the mullions have to span in half.")
    y0, y1 = HY0 + S2 + 103, HY1 - S2 - 103
    members(s, "Cross strut, HSS 50 x 50 x 4", 50, 50, 4, [((XC + q, y0, zw), (XC + q, y1, zw)) for q in (-1220, 1220)], mat="304L", spec="304L hollow section, ASTM A554",
            explode=E_HOUSE, note="Suction pulls both filter walls inward. They lean on each other through these two struts.")


def walls_closed(s, sp, back, out, label):
    """Blanking plates round a filter wall, so no air gets past the edges. sp: sealing plane, back: depth of the curb from it."""
    a, b = min(sp + back, sp + (3 if back < 0 else 0)), max(sp + back, sp + 3)
    u1, z1 = LINES[-1], ROWS[-1] + PITCH / 2
    both(s, f"{label} sill", strip([(a, 0), (a, CURB), (b, CURB), (b, 0)], -3.0, 2 * u1).moved(YZ(LINES[0])), [(0, 0, Z_FL)], out=out, mat="304L", note="Raised off the floor so standing water cannot reach the filters.")
    both(s, f"{label} head plate", box(LINES[0], u1, sp, sp + 3, z1, zr(sp)), [(0, 0, 0)], out=out, mat="304L")
    both(s, f"{label} end plate", box(u1, HL - 4, sp, sp + 3, Z_FL, zr(sp)), [(0, 0, 0), (-(u1 + HL - 4), 0, 0)], out=out, mat="304L")


def final_filter():
    """V-bank element in side coordinates, row centre at z = 0. Returns (frame, media)."""
    f0 = S2 - 5 - 25                                              # front face of the header
    b0, b1, h = f0 + 25, f0 + FINAL_DEPTH, 276.0
    header = box(-296, 296, f0, b0, -296, 296).cut(box(-268, 268, f0 - 1, b0 + 1, -268, 268))
    ends = [box(-h, h, b0, b1, sg * h - (3 if sg > 0 else 0), sg * h + (0 if sg > 0 else 3)) for sg in (-1, 1)]
    nf, nr = [-254, -127, 0, 127, 254], [-190.5, -63.5, 63.5, 190.5]
    bars = [box(max(u - 20, -h), min(u + 20, h), f0 + 8, b0 + 10, -h + 2, h - 2) for u in nf] + [box(u - 20, u + 20, b1 - 10, b1, -h + 2, h - 2) for u in nr]
    packs = []
    for i, u in enumerate(nr):
        for a, sg in ((nf[i] + 14, 1), (nf[i + 1] - 14, -1)):
            e = u - 14 * sg
            y0, y1 = b0 + 10, b1 - 10
            n = np.array([y1 - y0, -(e - a)]) / math.hypot(e - a, y1 - y0) * 12.0
            packs.append(prism([(a - n[0], y0), (a + n[0], y0), (e + n[0], y1), (e - n[0], y1)], 2 * h - 6).moved(XY(-h + 3)))
    return fuse(header, *ends, *bars), packs


# ================================================================ filter house, end walls and doors
roof_at = lambda y: RIDGE - FALL * abs(y - YC)        # roof underside at global Y
E_DOOR = (E_HOUSE[0] - 1500, 0, E_HOUSE[2])


def out_x(x, y, z):
    """Door coordinates on the door end wall: x to the left seen from inside, y up, z outward."""
    return Location(Plane(origin=(x, y, z), x_dir=(0, -1, 0), z_dir=(-1, 0, 0)))


def house_ends(s):
    w, h, sill = DOOR
    iw, ih, isill = IMPL
    # ---------------- door end, X = -6700
    halves = {}
    for tag, y0, y1 in (("left", HY0, YC), ("right", YC, HY1)):
        cuts = [("r", y - w / 2, y + w / 2, sill, sill + h) for y in DOORS.values() if y0 < y < y1]
        cuts += [("r", y - iw / 2, y + iw / 2, isill, isill + ih) for y in IMPL_Y if y0 < y < y1]
        cuts += [("c", y, z, 14) for y, z in TAPS if y0 < y < y1]
        halves[tag] = prism([(y0, Z_FL), (y1, Z_FL), (y1, roof_at(y1)), (y0, roof_at(y0))], 4, cuts).moved(YZ(HX0))
        s.add(f"End wall plate, door end, {tag} half", halves[tag], mat="304L", explode=E_DOOR, cover=True)
    xs = HX0 - 37.5
    up = lambda ys, z0=Z_FL: [((xs, y, z0), (xs, y, roof_at(y) - 1.5)) for y in ys]
    kw = dict(mat="A500C", explode=E_DOOR, up=(1, 0, 0))
    jamb = [c + sg * (w / 2 + 35) for c in DOORS.values() for sg in (-1, 1)]
    members(s, "End wall post, HSS 75 x 50 x 4", 50, 75, 4, up(jamb + [HY0 + 25, HY1 - 25, IMPL_Y[0] - iw / 2 - 25, sum(IMPL_Y) / 2, IMPL_Y[1] + iw / 2 + 25, *PANEL_Y]), **kw)
    rails = [((xs, c - w / 2 - 10, z), (xs, c + w / 2 + 10, z)) for c in DOORS.values() for z in (sill - 35, sill + h + 35)]
    rails += [((xs, IMPL_Y[0] - iw / 2, z), (xs, sum(IMPL_Y) / 2 - 25, z)) for z in (isill - 25, isill + ih + 25)]
    rails += [((xs, sum(IMPL_Y) / 2 + 25, z), (xs, IMPL_Y[1] + iw / 2, z)) for z in (isill - 25, isill + ih + 25)]
    members(s, "End wall rail, HSS 75 x 50 x 4", 50, 75, 4, rails, **kw)
    fl = holes(box(HX0 - 75, HX0, YC, YC + 8, Z_FL, RIDGE - 2), [frame((HX0 - 45, YC + 8, z), (0, 1, 0)) for z in spread(Z_FL + 60, RIDGE - 60, 200)], 13.5)
    s.add("End wall split flange", fl, [Location(), Location((0, -8, 0))], mat="A36", explode=E_DOOR)
    bolts(Tagged(s, "HD", E_DOOR), 12, [frame((HX0 - 45, YC + 8, z), (0, 1, 0)) for z in spread(Z_FL + 60, RIDGE - 60, 200)], grip=16)
    door_sets(s)
    implosion_doors(s)

    # ---------------- outlet end, X = -1500
    e = (E_HOUSE[0] + 350, 0, E_HOUSE[2])
    o0, o1, oz0, oz1 = OUTLET
    fast = [(y, z) for y, z in SBOLT if z > Z_FL]
    for tag, y0, yo, ice in (("left", HY0, o0, HY0 + ICE_S), ("right", HY1, o1, HY1 - ICE_S)):
        pts = [(y0, Z_FL), (yo, Z_FL), (yo, oz1), (YC, oz1), (YC, RIDGE), (y0, roof_at(y0))]
        lo, hi = min(y0, YC), max(y0, YC)
        cuts = [("c", y, z, 13.5) for y, z in fast if lo < y < hi] + [("c", ice, ICE_Z, 130)]
        s.add(f"End wall plate, outlet end, {tag} half", prism(pts, 4, cuts).moved(YZ(HX1 - 4)), mat="304L", explode=e, cover=True)
    tap = lambda f: [("c", y, z, 12) for y, z in fast if f(y)]
    ub = prism([(o0 - 3, oz1), (o1 + 10, oz1), (o1 + 10, oz0), (o1 + 60, oz0), (o1 + 60, oz1 + 40), (o0 - 3, oz1 + 40)], 16, tap(lambda y: y > o0))
    s.add("Outlet backing bar", ub.moved(YZ(HX1 - 20)), mat="304L", explode=e, note="Tapped, so the bolts go in from outside and no nut can ever come loose inside the clean room.")
    ul = prism(rpts(o0 - 60, o0 - 10, oz0, oz1 + 40), 16, tap(lambda y: y < o0))                    # stands on the walkway side of the final filter wall
    s.add("Outlet backing bar, walkway side", ul.moved(YZ(HX1 - 20)), mat="304L", explode=e)
    ys = [HY0 + 25, -1700.0, 1830.0, 2400.0, HY1 - 25]
    xs = HX1 + 37.5
    members(s, "End wall post, HSS 75 x 50 x 4", 50, 75, 4, up(ys), mat="A500C", explode=e, up=(1, 0, 0))
    rails = [((xs, a, z), (xs, b, z)) for a, b in ((HY0 + 50, -1725), (-1675, o0 - 65), (o1 + 65, 1805), (2425, HY1 - 50)) for z in (5400.0, 6240.0)]
    members(s, "End wall rail, HSS 75 x 50 x 4", 50, 75, 4, rails, mat="A500C", explode=e, up=(1, 0, 0))
    loc, ln = along((xs, 1855.0, 5400.0), (xs, 2375.0, 5400.0), (1, 0, 0))
    r = cut(hss(50, 75, 4, ln).moved(loc), *[rod(8.4, 12).moved(frame((HX1 + 77, y, 5400.0), (-1, 0, 0))) for y in VENT_Y])
    s.add("End wall rail with vent brace holes", r, [Location(), Location((0, 0, 840.0))], mat="A500C", explode=e, note="The oil vent of the lube system is braced here. The holes take M8 thread inserts.")


def door_sets(s):
    w, h, sill = DOOR
    a = w / 2
    at = [out_x(HX0, y, sill) for y in DOORS.values()]
    kw = dict(explode=(E_DOOR[0] - 700, 0, E_DOOR[2]))
    full = lambda q: (-a - q, a + q, -q, h + q)
    s.add("Access door frame", ring(full(8), full(0), 80), at, mat="304L", explode=E_DOOR)
    keep = box(-a, -a + 22, -20, 20, 44, 50)
    s.add("Access door latch keeper", keep, [q * Location((0, y, 0)) for q in at for y in (500, 1400)], mat="304L", explode=E_DOOR)
    s.add("Access door seal", ring(full(10), full(-2), 10).moved(XY(80)), at, mat="RUBBER", kind="buy", **kw)
    shaft = [Location((-a + 35, y, 93)) for y in (500, 1400)]
    pan = holes(fuse(ring(full(25), full(22), 12).moved(XY(78)), box(-a - 25, a + 25, -25, h + 25, 90, 93)), shaft, 16)
    s.add("Access door leaf", pan, at, mat="304L", **kw,
          note="Opens outward. Suction holds it shut while the engine runs, so nobody can pull it open by accident.")
    s.add("Access door rib", box(-a + 25, a - 25, -2, 2, 50, 90), [q * Location((0, y, 0)) for q in at for y in (300, 950, 1600)], mat="304L", **kw)
    hinge = fuse(box(a - 45, a + 32, -20, 20, 93, 98), rod(26, 90).moved(frame((a + 43, -45, 95), (0, 1, 0))), box(a + 33, a + 53, -20, 20, 75, 90))
    s.add("Access door hinge", hinge, [q * Location((0, y, 0)) for q in at for y in (250, 950, 1650)], mat="316L", kind="buy", **kw)
    latch = fuse(rod(16, 98).moved(Location((-a + 35, 0, 34))), box(-a + 3, -a + 45, -11, 11, 34, 44), box(-a + 24, -a + 46, -115, 14, 120, 132))
    s.add("Access door latch", latch, [q * Location((0, y, 0)) for q in at for y in (500, 1400)], mat="316L", kind="buy", **kw, note="Cam latch with a handle on both sides, so nobody can be shut in.")
    s.add("Door position switch", box(-30, 30, h + 27, h + 66, 75, 110), at[2], mat="A356", kind="buy", explode=E_DOOR, note="The engine cannot start while the clean room door is open.")


def implosion_doors(s):
    w, h, sill = IMPL
    a = w / 2
    at = [out_x(HX0, y, sill) for y in IMPL_Y]
    kw = dict(explode=(E_DOOR[0] + 700, 0, E_DOOR[2]))
    full = lambda q: (-a - q, a + q, -q, h + q)
    s.add("Implosion door frame", ring(full(6), full(0), 40).moved(XY(-44)), at, mat="304L", **kw)
    s.add("Implosion door seal", ring(full(10), full(-4), 8).moved(XY(-52)), at, mat="RUBBER", kind="buy", **kw)
    blade = box(-a - 25, a + 25, -50, h + 25, -55, -52)
    s.add("Implosion door blade", blade, at, mat="304L", **kw, cover=True,
          note="Swings inward if the filters ever clog so badly that suction passes 1.5 kPa. That saves the house and ducts from being crushed.")
    s.add("Implosion door rib", box(-a + 10, a - 10, -2, 2, -85, -55), [q * Location((0, y, 0)) for q in at for y in (80, 500, 920)], mat="304L", **kw)
    y = h + 42
    s.add("Implosion door shaft", rod(25, w + 100).moved(frame((-a - 50, y, -72), (1, 0, 0))), at, mat="316L", **kw)
    blk = holes(box(-12, 12, y - 25, y + 25, -97, -4), [frame((12, y, -72), (1, 0, 0))], 25)
    s.add("Implosion door bearing", blk, [q * Location((x, 0, 0)) for q in at for x in (-a - 37, a + 37)], mat="BRONZE", kind="buy", **kw)
    arm = holes(fuse(box(-6, 6, h - 40, y + 20, -87, -55), box(-6, 6, y - 20, y + 20, -330, -87)), [frame((6, y, -72), (1, 0, 0))], 25)
    s.add("Implosion door arm", arm, [q * Location((x, 0, 0)) for q in at for x in (-150, 150)], mat="304L", **kw)
    s.add("Implosion door closing weight", rod(80, 288).moved(frame((-144, y, -371), (1, 0, 0))), at, mat="316L", **kw, note="Closes the door again once the pressure is even.")
    s.add("Implosion door magnet", box(-40, 40, -48, -12, -52, -4), [q * Location((x, 0, 0)) for q in at for x in (-180, 180)], mat="ASSY", kind="buy", mass=0.8, finish="black",
          note="Holds the door shut with about 300 N each. The pull sets the pressure at which it opens.", **kw)
    s.add("Implosion door switch", box(-25, 25, h + 80, h + 130, -60, -4), at, mat="A356", kind="buy", **kw, note="Alarms and trips the engine if the door opens.")


# ================================================================ filter house, roof, services, floor collar
PANEL_Y = (1300.0, 1880.0)
VENT_Y = (1878.0, 1938.0)                             # screws of the lube oil vent's braces in the rails of the outlet end
LUG_H, LUG_D = (150.0, 120.0, 20.0, 40.0), (120.0, 110.0, 20.0, 36.0)      # lugs: width, height, thickness, eye
HOUSE_LUGS = [(HX0 + 12, y) for y in (-2007.0, -965.0, 1300.0, 2707.0)] + [(HX1 - 12, y) for y in (-1700.0, -1290.0, 1290.0, 2400.0)]      # above wall posts, either side of each half's centre of gravity
TAPS = [(1415.0, 5700.0), (1765.0, 5700.0), (2100.0, 6750.0)]          # sensing lines through the door end wall


def house_roof(s):
    e = (E_HOUSE[0], 0, E_HOUSE[2] + 2600)
    c = math.hypot(1, FALL)
    inn = [S * Location(Plane(origin=(0, HW, RIDGE), x_dir=(-1, 0, 0), z_dir=(0, -FALL / c, 1 / c))) for S in SIDE]     # local y runs down the fall
    run = (HW + 40) * c
    for tag, q in zip(("left", "right"), inn):
        s.add(f"Roof plate, {tag} half", box(-HL, 0, 0, run, 0, 5), [q, q * Location((HL, 0, 0))], mat="304L", explode=e, cover=True,
              note="Falls 1 in 67 to both long sides, so rain runs off between the ribs.")
    rib = hss(50, 100, 4, HW * c - 60).moved(Location((0, 60, 55), (-90, 0, 0)))
    s.add("Roof rib, HSS 100 x 50 x 4", rib, [q * Location((x, 0, 0)) for q in inn for x in LINES + [-HL + 27, HL - 27]], mat="A500C", explode=e, note="Outside, so nothing painted sits in the clean air.")
    pts = spread(-HL + 60, HL - 60, 200)
    fl = holes(box(-HL, HL, 0, 8, 5.02, 52), [frame((x, 8, 32), (0, 1, 0)) for x in pts], 11)
    s.add("Roof split flange", fl, inn, mat="304L", explode=e)
    bolts(Tagged(s, "HT", e), 10, [Location((XC + x, YC + 8.8, RIDGE + 32), (-90, 0, 0)) for x in pts], grip=17.6, grade="A2-70")
    cap = strip([(-45, RIDGE + 8), (-45, RIDGE + 62), (45, RIDGE + 62), (45, RIDGE + 8)], 2.0, 2 * HL)
    s.add("Ridge cap", cap.moved(Location((0, YC, 0)) * YZ(HX0)), mat="304L", explode=(e[0], 0, e[2] + 500), note="Covers the joint between the two halves of the house.")
    at = []
    for q in inn:
        left = (q * Location((0, 1000, 0))).position.Y < YC
        for x, y in HOUSE_LUGS:
            if (y < YC) == left:
                p = (q.inverse() * Location((x, y, RIDGE))).position
                at.append(q * Location((p.X, p.Y, 105), (0, 0, 90)))
    s.add("Lifting lug, filter house", lug(*LUG_H), at, mat="A572-50", explode=e,
          note="Four on each half, on the end ribs. The end walls below hang the floor from them, so the roof sheet carries nothing. Lift with a spreader frame.")
    bx = fuse(box(-300, 300, -60, 60, -70, 0), box(-320, 320, -12, 12, -4, 0))
    lens = box(-280, 280, -50, 50, -90, -70)
    spots = [S * Location((u, 700, zr(640))) for S in SIDE for u in (-1500, 1500)] + [Location((XC + u, YC, roof_at(YC + 62))) for u in (-1200, 1200)]
    kw = dict(kind="buy", explode=(e[0], 0, e[2] - 700))
    s.add("Bulkhead light, body", bx, spots, mat="A356", mass=4.0, **kw)
    s.add("Bulkhead light, lens", lens, spots, mat="GLASS", mass=0.8, **kw, note="Sealed LED fitting on a safety lanyard, because a dropped light would be drawn toward the engine.")


ROOM_D = 95.0                                         # depth of the sound lining in the clean room


def tray(w, h, d=ROOM_D, taps=()):
    """Perforated sheet tray filled with wool. Back at z = 0 against the wall, air face at z = d, centred. Returns (tray, wool, corner fixings)."""
    fix = [(x, y) for x in (70 - w / 2, w / 2 - 70) for y in (70 - h / 2, h / 2 - 70)]
    t = cut(box(-w / 2, w / 2, -h / 2, h / 2, 0, d), box(1.5 - w / 2, w / 2 - 1.5, 1.5 - h / 2, h / 2 - 1.5, -1, d - 1.5), *[rod(9, 9).moved(Location((*p, d - 5))) for p in fix], *[rod(16, 9).moved(Location((*p, d - 5))) for p in taps])
    m = cut(box(2 - w / 2, w / 2 - 2, 2 - h / 2, h / 2 - 2, 1, d - 2), *[rod(15, d + 2).moved(Location((*p, -1))) for p in list(fix) + list(taps)])
    return t, m, fix


def room_lining(s):
    """Sound absorbing trays in the clean room: ceiling, both end walls and the door."""
    c = math.hypot(1, FALL)
    e = (E_HOUSE[0], 0, E_HOUSE[2] + 2200)
    kw = dict(cover=True)
    x0, x1, y0, y1 = HX0 + 105, HX1 - 30, 80.0, 1550.0                    # ceiling, one half: y from the ridge down to the filter posts
    w, h = (x1 - x0 - 15) / 4, (y1 - y0 - 5) / 2
    inn = [S * Location(Plane(origin=(0, HW, RIDGE), x_dir=(-1, 0, 0), z_dir=(0, -FALL / c, 1 / c))) for S in SIDE]
    roof = []
    for q in inn:
        for i in range(4):
            for y in (y0 + h / 2, y1 - h / 2):
                p = (q.inverse() * Location((x0 + w / 2 + i * (w + 5), YC, RIDGE))).position
                roof.append(q * Location((p.X, y, 0), (180, 0, 0)))
    wall = lambda y, z, x=HX0 + 4.0, d=1: Location(Plane(origin=(x, y, z), x_dir=(0, d, 0), z_dir=(d, 0, 0)))
    zl, zu = 4600.0 + 595, 5795.0 + 595
    g = [("ceiling", w, h, roof, (), e), ("door end", 735.0, 1190.0, [wall(1582.5, zu)], (), E_DOOR), ("door end, sensing line holes", 735.0, 1190.0, [wall(1582.5, zl)], [(y - 1582.5, 5700 - zl) for y in (1415.0, 1765.0)], E_DOOR),
         ("under the implosion doors", 1230.0, 690.0, [wall(-335.0, 4945.0)], (), E_DOOR), ("door end, narrow", 245.0, 1190.0, [wall(-1127.5, z) for z in (zl, zu)], (), E_DOOR),
         ("outlet end", 615.0, 1190.0, [wall(1640.0, z, HX1 - 4, -1) for z in (zl, zu)], (), (E_HOUSE[0] + 300, 0, E_HOUSE[2]))]
    for nm, a, b, at, taps, ex in g:
        t, m, fix = tray(a, b, taps=taps)
        n = "Its nuts are tack welded, so none can fall into the air stream." if nm == "ceiling" else ""
        s.add(f"Sound lining tray, {nm}", t, at, mat="304L", spec="304L, 1.5 mm, 5 mm holes at 8 mm, 35 % open", mass=t.volume * 7.9e-6 * 0.65, explode=ex, note=n, **kw)
        s.add(f"Sound lining wool, {nm}", m, at, mat="WOOL", spec="Mineral wool, 60 kg/m3, wrapped in glass cloth", mass=m.volume * 60e-9, explode=ex, **kw)
        pts = [q * Location((*p, 0)) for q in at for p in fix]
        s.add("Sound lining spacer", tube(14, 9, ROOM_D - 1.5), pts, mat="304L", explode=ex, **kw)
        studs(Tagged(s, "SL", ex), 8, [q * XY(ROOM_D) for q in pts], stick_out=ROOM_D, embed=0, grade="A2-70")
    # the door carries its own thinner tray
    w, h, sill = DOOR
    t = box(-w / 2 + 62, w / 2 - 35, 40, h - 40, 8, 48)
    q = out_x(HX0, DOORS["clean room"], sill)
    s.add("Sound lining tray, clean room door", cut(t, box(-w / 2 + 63.5, w / 2 - 36.5, 41.5, h - 41.5, 9.5, 60)), q, mat="304L", spec="304L, 1.5 mm, 5 mm holes at 8 mm, 35 % open", mass=8.5, explode=(E_DOOR[0] - 700, 0, E_DOOR[2]), **kw)
    s.add("Sound lining wool, clean room door", box(-w / 2 + 64, w / 2 - 37, 42, h - 42, 10, 48), q, mat="WOOL", spec="Mineral wool, 60 kg/m3, wrapped in glass cloth", mass=2.3, explode=(E_DOOR[0] - 700, 0, E_DOOR[2]), **kw)


SCREEN_X, SCREEN_L, SCREEN_ZZ = HX0 + 120.0, 820.0, (4360.0, 7080.0)      # noise screens beside the platform: middle of the panel, reach from the house wall, height


def noise_screens(s):
    """Lined panels at the platform end of both hood banks. They stand between the hoods and people on the platform."""
    z0, z1 = SCREEN_ZZ
    ln, h = SCREEN_L, z1 - z0
    zb = (4600.0, 5190.0, 5800.0, 6410.0)
    bar = lambda a, b, c, d: box(-25, 25, a, b, c, d)
    pw, ph = (ln - 150) / 2, (h - 200) / 3
    cells = [(50 + i * (pw + 50), 50 + k * (ph + 50)) for i in range(2) for k in range(3)]
    core = cut(bar(0, ln, 0, h), *[box(-26, 26, y, y + pw, z, z + ph) for y, z in cells])                    # grid of 50 x 50 bars
    hollow = [box(-21, 21, y0_, y1_, 4, h - 4) for y0_, y1_ in ((4, 46), (ln - 46, ln - 4), (ln / 2 - 21, ln / 2 + 21))]
    drill = [frame((0, -1, z - z0 + q), (0, -1, 0)) for z in zb for q in (-30, 30)]
    fr = holes(cut(core, *hollow), drill + [q * Location((0, 0, -ln - 2), (180, 0, 0)) for q in drill], 13.5, depth=60)
    at = []
    for sg, yw in ((-1, HY0), (1, HY1)):
        at.append(Location((SCREEN_X, yw + sg * 10, z0), (0, 0, 0)) if sg > 0 else Location((SCREEN_X, yw - 10 - ln, z0)))
    e = (E_HOUSE[0] - 900, 0, E_HOUSE[2])
    s.add("Noise screen frame, HSS 50 x 50 x 4", fr, at, mat="A500C", explode=e, note="Stands between the hoods and anyone on the platform. Bolted to the corner post of the house.")
    s.add("Noise screen sheet", box(-27, -25, 0, ln, 0, h), at, mat="A36", spec="2 mm steel sheet, painted", explode=(e[0] - 150, 0, e[2]))
    s.add("Noise screen wool", box(-24, 24, 14, pw - 14, 0.5, ph - 0.5), [q * Location((0, y, z)) for q in at for y, z in cells], mat="WOOL", spec="Mineral wool, 60 kg/m3, water repellent, in glass cloth", mass=48 * (pw - 28) * ph * 60e-9, explode=e)
    s.add("Noise screen face, perforated", box(25, 26.5, 0, ln, 0, h), at, mat="304L", spec="304L, 1.5 mm, 5 mm holes at 8 mm, 35 % open", mass=1.5 * ln * h * 7.9e-6 * 0.65, explode=(e[0] + 150, 0, e[2]),
          note="Riveted on last, because the bolts to the house are behind it.")
    xb0, xb1 = HX0 + 80, HX0 + 158
    for sg, yw in ((-1, HY0), (1, HY1)):
        y0_, y1_ = sorted((yw, yw + sg * 10))
        pts = [(SCREEN_X, z + q) for z in zb for q in (-30, 30)]
        nm = "left" if sg < 0 else "right"
        b = holes(box(xb0, xb1, y0_, y1_, zb[0] - 55, zb[0] + 55), [frame((SCREEN_X, yw + sg * 10, zb[0] + q), (0, sg, 0)) for q in (-30, 30)], 12, depth=12)
        s.add(f"Noise screen bracket, {nm}", b, [XY(z - zb[0]) for z in zb], mat="A572-50", explode=(e[0] + 200, 0, e[2]), note="Welded to the corner post of the hood wall and tapped.")
        bolts(Tagged(s, "NS", e), 12, [frame((x, yw + sg * 60, z), (0, sg, 0)) for x, z in pts], L=55, nut=False)


def joint_covers(s):
    """Lined covers over the two open sides of the expansion joint. The fabric alone would let too much sound out beside the plenum door."""
    x0, x1 = 1003.0, 2205.0
    z0, z1, ln = 3420.0, 3727.0, x1 - x0
    put = Location(Plane(origin=(x0, PY, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))                              # local x: away from the wall, y: up, z: along X
    flip = Location((x0 + x1, 0, 0), (0, 0, 180))
    leg = [(x - x0, 3746.0) for x in np.linspace(1130, 2078, 5)]
    body = cut(fuse(strip([(1.5, 3765), (1.5, z1 - 1.5), (78.5, z1 - 1.5), (78.5, z0 + 1.5), (12, z0 + 1.5)], 3.0, ln, t0=-1.5), *[prism(rpts(14, 77, z0 + 3, z1 - 3), 3).moved(XY(q)) for q in (0, ln - 3)]),
               box(-1, 4, z1 + 3, 3770, -1, 1080 - x0), box(-1, 4, z1 + 3, 3770, 2180 - x0, ln + 1), *[rod(9, 9).moved(Location(Plane(origin=(-3, z, x), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))) for x, z in leg])
    at = [put, flip * put]
    s.add("Sound cover, expansion joint", body, at, mat="A36", explode=(0, 0, 1100), note="Bolted to the elbow. It only touches the plenum through a rubber lip, so the joint can still move.")
    s.add("Sound cover wool", prism(rpts(16, 76, z0 + 4, z1 - 4), ln - 8).moved(XY(4)), at, mat="WOOL", spec="Mineral wool, 60 kg/m3, water repellent, in glass cloth", mass=60 * 299 * (ln - 8) * 60e-9, explode=(0, 0, 1100))
    s.add("Sound cover face, perforated", prism(rpts(14.5, 16, z0 + 4, z1 - 4), ln - 8).moved(XY(4)), at, mat="304L", spec="304L, 1.5 mm, 5 mm holes at 8 mm, 35 % open", mass=1.5 * 299 * (ln - 8) * 7.9e-6 * 0.65, explode=(0, 0, 1100))
    s.add("Sound cover lip", prism(rpts(0.2, 24, z0 - 4, z0), 2180 - 1080).moved(XY(1080 - x0)), at, mat="RUBBER", kind="buy", explode=(0, 0, 1100))
    studs(Tagged(s, "JC", (0, 0, 1100)), 8, [q * Location(Plane(origin=(3, z, x), x_dir=(0, 1, 0), z_dir=(1, 0, 0))) for q in at for x, z in leg], stick_out=3, embed=0, grade="A2-70")


def house_services(s):
    # ---------------- anti-icing: hot compressor air blown upstream ahead of the coalescers
    ex = lambda sg: (E_HOUSE[0], sg * 1200, E_HOUSE[2])
    od = OD[1.5]
    u1 = HL - 70 - OD[4] / 2
    ln = u1 + LINES[-1]
    tb = tube(od, od - 2 * WALL["10S"][1.5], ln).moved(frame((-LINES[-1], 0, 0), (1, 0, 0)))
    tb = holes(tb, [frame((x, -od / 2, 0), (0, -1, 0)) for x in np.arange(-LINES[-1] + 60, u1 - 40, 200.0)], 4.5, depth=8)
    endcap = rod(od, 4)
    zs = [r + PITCH / 2 for r in ROWS]
    for tag, S, sg, flip_ in (("left", SIDE[0], -1, 1), ("right", SIDE[1], 1, -1)):
        lay = [S * Location((0, ICE_S, z), (0, 0, 0) if flip_ > 0 else (0, 180, 0)) for z in zs]
        s.add(f"Anti-icing spray tube, {tag} wall", tb, lay, mat="316L", explode=ex(sg), tol=0.8,
              note="4.5 mm holes blow hot air outward against the incoming air. Fixed at the header end and free to grow 35 mm at the other.")
        s.add(f"Anti-icing tube end cap, {tag} wall", endcap, [q * frame((-LINES[-1] - 4, 0, 0), (1, 0, 0)) for q in lay], mat="316L", explode=ex(sg))
        brk = fuse(box(-15, 15, 75, ICE_S + 25, -od / 2 - 5, -od / 2), box(-15, 15, ICE_S + 25, ICE_S + 30, -od / 2 - 5, 0))
        s.add(f"Anti-icing tube bracket, {tag} wall", brk, [S * Location((u, 0, z)) for u in LINES[::2] for z in zs], mat="304L", explode=ex(sg))
        x, y = HX1 - 70, HY0 + ICE_S if sg < 0 else HY1 - ICE_S
        wall = WALL["10S"][4]
        fx = HX1 + 130.0                                              # face of the supply flange
        z0, z1 = 5000.0, 7060.0
        outer = fuse(rod(OD[4], z1 - z0).moved(Location((x, y, z0))), rod(OD[4], fx - flange_len(4) - x).moved(frame((x, y, ICE_Z), (1, 0, 0))))
        inner = fuse(rod(OD[4] - 2 * wall, z1 - z0 - 12).moved(Location((x, y, z0 + 6))), rod(OD[4] - 2 * wall, fx - x).moved(frame((x, y, ICE_Z), (1, 0, 0))))
        hdr = cut(outer, inner, *[rod(od, 90).moved(frame((x - 90, y, z), (1, 0, 0))) for z in zs])
        s.add(f"Anti-icing header, {tag} wall", hdr, mat="316L", explode=ex(sg), note="Fed with about 0.4 kg/s of compressor air on icy days. The supply pipe and its control valve belong to the piping.")
        s.std("FLG-4-150-10S-F316L", "Weld neck flange NPS 4 Class 150, ASME B16.5", lambda: flange(4, 150, "10S"), frame((fx, y, ICE_Z), (1, 0, 0)), mat="F316L", explode=ex(0))
        band = cut(box(x + 20, HX1 - 4, y - 20, y + 20, 0, 6), rod(OD[4], 20).moved(Location((x, y, -5))))
        s.add(f"Anti-icing header bracket, {tag} wall", band, [XY(5100), XY(6500)], mat="304L", explode=ex(sg))

    # ---------------- pressure instruments on the door end
    x = HX0 - 75
    pn = holes(box(x - 5, x, PANEL_Y[0] - 25, PANEL_Y[1] + 25, 5560, 6160), [frame((x, y, z), (1, 0, 0)) for y, z in TAPS[:2]], 14, depth=12)
    s.add("Instrument panel plate", pn, mat="304L", explode=E_DOOR)
    ys = [1430.0, 1590.0, 1750.0]
    lab = ["PDT-1 coalescer and prefilter", "PDT-2 final filters", "PDT-3 total, alarm and trip"]
    man = holes(fuse(box(-28, 28, -40, 40, -48, 0), box(28, 62, -20, 20, -30, -18)), [Location((0, 0, 0))], 14, depth=12)
    s.add("Transmitter valve manifold", man, [Location((x - 67, y, 5900)) for y in ys], mat="316L", kind="buy", explode=E_DOOR, note="Lets a transmitter be isolated and swapped while the engine runs.")
    for y, t in zip(ys, lab):
        add_transmitter(Tagged(s, "HP", E_DOOR), [Location((x - 67, y, 5900), (0, 0, 180))], tag="Three of these: prefilters, final filters, and total. Total raises an alarm first and a trip second.")
    xm = x - 67
    line = lambda pts: sweep_tube(pts, 12, 9, 25)
    runs = [[(xm, 1415, 5852), (xm, 1415, 5700), (HX0 + ROOM_D + 20, 1415, 5700)], [(xm, 1765, 5852), (xm, 1765, 5700), (HX0 + ROOM_D + 20, 1765, 5700)],
            [(xm, 1605, 5852), (xm, 1605, 5640), (xm, 1945, 5640), (xm, 1945, 6750), (xm, 2100, 6750), (HX0 + 40, 2100, 6750)]]
    for r, t in zip(runs, ("clean room, prefilter total", "clean room, trip", "walkway")):
        s.add(f"Sensing line, {t}", line(r), mat="316L", explode=E_DOOR, tol=1.5)


def floor_collar(s):
    (x0, x1), (y0, y1) = COLLAR
    e = lambda dz: (E_HOUSE[0], 0, E_HOUSE[2] - dz)
    b0 = Z_STEEL
    g = lambda q: (x0 - q, x1 + q, y0 - q, y1 + q)
    # grating flush with the floor, on a ledge
    bars = [box(x0 + 1, x1 - 1, q, q + 4, Z_FL - 32, Z_FL) for q in np.arange(3, 498, 30.0)]
    rods = [box(q, q + 6, 3, 487, Z_FL - 7, Z_FL - 1) for q in np.arange(x0 + 50, x1 - 20, 100.0)]
    s.add("Floor grating over the generator air opening", fuse(*bars, *rods), [Location((0, y0 + 5 + 498 * i, 0)) for i in range(4)], mat="304L", explode=e(0), spec="304L bar grating, 32 x 4 at 30")
    s.add("Collar coaming", fuse(ring(g(5), g(0), W8[0]), ring(g(0), g(-20), 6).moved(XY(W8[0] + T_FL - 38)), ring(g(50), g(5), 8, around(x0 - 30, x1 + 30, y0 - 30, y1 + 30, 200), 11)).moved(XY(b0)),
          mat="304L", explode=e(0), note="Closes the space between the floor beams so only filtered air goes down to the generator.")
    flb = around(x0 - 30, x1 + 30, y0 - 30, y1 + 30, 200)
    s.add("Collar gasket", ring(g(50), g(5), 3, flb, 12).moved(XY(b0 - 3)), mat="RUBBER", explode=e(500))
    zt, zb = b0 - 3, 4020.0
    pivots = [x0 + (x1 - x0) * (i + 0.5) / 3 for i in range(3)]
    zp = zt - 130.0
    case = fuse(ring(g(4), g(0), zt - zb), ring(g(50), g(4), 8, flb, 11).moved(XY(zt - zb - 8))).moved(XY(zb))
    case = holes(case, [frame((q, sg * 0 + (y1 + 5 if sg > 0 else y0 - 5), zp), (0, sg, 0)) for q in pivots for sg in (-1, 1)], 25, depth=12)
    s.add("Isolation damper casing", case, mat="304L", explode=e(700))
    bolts(Tagged(s, "HC", e(500)), 10, [Location((x, y, b0 + 8)) for x, y in flb], grip=19, grade="A2-70")
    c = (x1 - x0) / 3 - 4
    blade = cut(fuse(box(-2.5, 2.5, y0 + 3, y1 - 3, -c / 2, c / 2), rod(38, y1 - y0 - 6).moved(frame((0, y0 + 3, 0), (0, 1, 0)))), rod(25, y1 - y0).moved(frame((0, y0, 0), (0, 1, 0))))
    s.add("Isolation damper blade", blade, [Location((q, 0, zp)) for q in pivots], mat="304L", explode=e(700),
          note="Drawn open. Closes on a fire signal so the fire below gets no more air.")
    s.add("Isolation damper shaft", rod(25, y1 - y0 + 130).moved(frame((0, y0 - 40, 0), (0, 1, 0))), [Location((q, 0, zp)) for q in pivots], mat="316L", explode=e(700))
    s.add("Isolation damper bearing", holes(box(-28, 28, 0, 22, -28, 28), [frame((0, 22, 0), (0, 1, 0))], 25), [Location((q, y1 + 4, zp)) for q in pivots] + [Location((q, y0 - 4, zp), (0, 0, 180)) for q in pivots],
          mat="BRONZE", kind="buy", explode=e(700))
    crank = holes(prism([(-20, -20), (20, -20), (14, 95), (-14, 95)], 10, radii={2: 13, 3: 13}), [Location((0, 0, 10))], 25, depth=20)
    s.add("Isolation damper crank", crank, [Location(Plane(origin=(q, y1 + 50, zp), x_dir=(1, 0, 0), z_dir=(0, -1, 0))) for q in pivots], mat="304L", explode=e(700))
    s.add("Isolation damper link bar", box(pivots[0] - 20, pivots[2] + 20, y1 + 50, y1 + 58, zp + 66, zp + 94), mat="304L", explode=e(700))
    act = fuse(box(-85, 85, 0, 120, -70, 70), rod(120, 170).moved(Location((0, 60, 70))), box(-20, 20, -12, 0, -20, 20))
    s.add("Isolation damper actuator", act, Location((pivots[1], y1 + 102, zp)), mat="ASSY", kind="buy", mass=18.0, explode=e(700), note="Spring return: it closes by itself if power or signal is lost.")
    s.add("Isolation damper actuator bracket", box(pivots[1] - 100, pivots[1] + 100, y1 + 50, y1 + 222, zp - 80, zp - 70).fuse(box(pivots[1] - 100, pivots[1] + 100, y1 + 4, y1 + 12, zp - 110, zp - 40), box(pivots[1] - 100, pivots[1] + 100, y1 + 12, y1 + 50, zp - 80, zp - 70)),
          mat="304L", explode=e(700))
    # soft connection down to the enclosure roof
    zr0 = L.ENCL_DRIVEN[2][1]
    s.add("Collar roof gasket", ring(g(50), g(0), 3).moved(XY(zr0)), mat="RUBBER", explode=e(1500))
    s.add("Collar roof spigot", fuse(ring(g(4), g(0), 97), ring(g(50), g(4), 6)).moved(XY(zr0 + 3)), mat="304L", explode=e(1500),
          note="Rests on the generator enclosure roof. The enclosure supplies the screws because their spacing follows its roof frame.")
    s.add("Collar fabric sleeve", ring(g(6), g(4), 4075 - 3795).moved(XY(3795)), mat="FABRIC", kind="buy", explode=e(1100), note="Lets the filter house and the enclosure move separately, so vibration does not cross.")
    s.add("Collar sleeve clamp band", ring(g(11), g(6), 30), [XY(3800), XY(4030)], mat="304L", explode=e(1100), note="Drawn tight round the sleeve with a buckle at each corner.")


# ================================================================ silencer
GAP = 3.0                                             # gasket
SX0, SX1 = HX1 + GAP, L.SILENCER_IN[0][1]             # it starts at the filter house wall: every metre of baffle is needed for the low notes
SY = L.SILENCER_IN[1][1]                              # half width of the casing, 1250
SZ0, SZ1 = L.SILENCER_IN[2][0], 7040.0                # the roof is raised so that 190 mm of wool fits under it
SHELL = 5.0
CLEAR_Y, CLEAR_Z = 1190.0, (SZ0 + 55.0, L.SILENCER_IN[2][1] - 55.0)      # air passage inside the linings
# Two rows of baffles. The thick row takes the low notes; the thin row takes the high ones, which would pass straight down a wide gap.
# x0, x1: filled length. t: baffle thickness. gap: air gap, with half a gap at each side wall. n: number of baffles. tail: length of the tapered end
ROW_A = dict(x0=-1340.0, x1=20.0, t=300.0, gap=2 * CLEAR_Y / 4 - 300.0, n=4, tail=288.0, skin=1.5, rails=(-1150.0, -150.0), sigma=9000.0, cells=2)
ROW_B = dict(x0=358.0, x1=858.0, t=48.0, gap=2 * CLEAR_Y / 26 - 48.0, n=26, tail=67.0, skin=1.2, rails=(470.0, 740.0), sigma=40000.0, cells=1)
RINGS = (-1100.0, -700.0, -300.0, 100.0, 500.0)       # stiffening rings round the casing
B_Z = (CLEAR_Z[0] + 3, CLEAR_Z[1] - 7)
CRADLE_X = (-500.0, 600.0)
ELB_SEAT = (4146.0, 12.0, 60.0)                       # bar on each side of the elbow that rests on shelves of the support steel: underside, thickness, width
ELB_FEET = [(x, y) for x in getattr(steelwork, "ELBOW_X", (1300.0, 2000.0)) for y in (-1280.0, 1280.0)]
SFL = (-SY - 60, SY + 60, SZ0 - 60, SZ1 + 60)         # casing flanges
SBOLT = around(-SY - 32, SY + 32, SZ0 - 32, SZ1 + 32, 200)


def silencer(s):
    e = E_SIL
    full = (-SY, SY, SZ0, SZ1)
    kw = dict(mat="A36", explode=e)
    plate = box(SX0, SX1, -SY, SY, 0, SHELL)
    s.add("Silencer casing, top and bottom plate", plate, [XY(SZ0), XY(SZ1 - SHELL)], **kw, cover=True, note="Painted inside as well. The lining keeps the air stream off it.")
    for sg, side in ((-1, "left"), (1, "right")):
        y = -SY if sg < 0 else SY - SHELL
        s.add(f"Silencer casing, {side} plate", box(SX0, SX1, y, y + SHELL, SZ0 + SHELL, SZ1 - SHELL), mat="A36", explode=(e[0], sg * 900, e[2]), cover=True)
    s.add("Silencer flange", ring(SFL, full, 10, SBOLT, 13.5).moved(YZ()), [Location((SX0, 0, 0)), Location((SX1 - 10, 0, 0))], **kw)
    s.add("Silencer stiffening ring", ring(SFL, full, 8).moved(YZ(-4)), [Location((x, 0, 0)) for x in RINGS], **kw)
    s.add("Silencer flange gasket", ring(SFL, full, GAP, SBOLT, 14).moved(YZ()), [Location((SX0 - GAP, 0, 0)), Location((SX1, 0, 0))], mat="RUBBER", explode=e)
    face = lambda p: frame((SX0 + 10, *p), (1, 0, 0))
    ew = (e[0] + 500, 0, e[2])
    bolts(Tagged(s, "SA", ew), 12, [face(p) for p in SBOLT if p[1] > Z_FL], L=30, nut=False, grade="A2-70")
    bolts(Tagged(s, "SA", ew), 12, [face(p) for p in SBOLT if p[1] < Z_FL], grip=10 + GAP + C8[3], grade="A2-70")
    # lining
    rx = 60.0
    rail_x = ROW_A["rails"] + ROW_B["rails"]
    rails = [box(x - rx / 2, x + rx / 2, -SY + SHELL, SY - SHELL, SZ0 + SHELL, CLEAR_Z[0] - 2) for x in rail_x]
    s.add("Silencer floor filling", cut(box(SX0, SX1, -SY + SHELL, SY - SHELL, SZ0 + SHELL, CLEAR_Z[0] - 2), *rails), mat="WOOL", explode=e, cover=True)
    up = XY(CLEAR_Z[1] + 2 - SZ0 - SHELL)
    s.add("Silencer roof filling", cut(box(SX0, SX1, -SY + SHELL, SY - SHELL, CLEAR_Z[1] + 2, SZ1 - SHELL), *[r.moved(up) for r in rails]), mat="WOOL", explode=e, cover=True,
          note="190 mm deep, because low notes need depth. The roof is the one side with room for it.")
    perf = "304L, 1.5 mm to 2 mm, 5 mm holes at 8 mm, 35 % open"
    s.add("Silencer floor and roof lining sheet", box(SX0, SX1, -SY + SHELL, SY - SHELL, 0, 2), [XY(CLEAR_Z[0] - 2), XY(CLEAR_Z[1])], mat="304L", explode=e, cover=True, spec=perf,
          note="Perforated 5 mm at 8 mm pitch. The holes are not drawn.")
    s.add("Baffle support rail, HSS 60 x 48 x 4", hss(60, 48, 4, 2 * (SY - SHELL)).moved(XZ(SY - SHELL)),
          [Location((x, 0, z)) for x in rail_x for z in (SZ0 + SHELL + 24, CLEAR_Z[1] + 26)], mat="304L", spec="304L hollow section, ASTM A554", explode=e)
    for sg, side in ((-1, "left"), (1, "right")):
        ee = (e[0], sg * 500, e[2])
        a, b = sorted((sg * (CLEAR_Y + 2), sg * (SY - SHELL)))
        s.add(f"Silencer side filling, {side}", box(SX0, SX1, a, b, *CLEAR_Z), mat="WOOL", explode=ee, cover=True)
        a, b = sorted((sg * CLEAR_Y, sg * (CLEAR_Y + 2)))
        s.add(f"Silencer side lining sheet, {side}", box(SX0, SX1, a, b, *CLEAR_Z), mat="304L", explode=ee, cover=True, spec=perf)
    for row, nm, up in ((ROW_A, "Thick baffle", 3000), (ROW_B, "Thin baffle", 4200)):
        baffle_row(s, row, nm, (e[0], 0, e[2] + up), perf)
    # half round noses on the front edges of the linings, where the air comes in from the clean room
    nose = lambda ln: _single(tube(60, 56, ln).cut(box(0, 40, -40, 40, -1, ln + 1)))
    zt = CLEAR_Z[1] + 30
    s.add("Entry nose, side lining", nose(zt - Z_FL - 1), [Location((SX0, sg * (CLEAR_Y + 30), Z_FL + 1)) for sg in (-1, 1)], mat="304L", explode=e, note="Rounds the edge of the lining so the air turns into the silencer without breaking away.")
    s.add("Entry nose, roof lining", fuse(nose(2 * CLEAR_Y).moved(XZ(CLEAR_Y) * Location((SX0, zt, 0))), box(SX0 - 2, SX0, -SY + SHELL, SY - SHELL, zt + 28, SZ1 - SHELL)), mat="304L", explode=e)
    # supports and lifting
    cr = (150.0, 152.0, 9.0, 6.0, 8.0)
    s.add("Silencer support beam, W6", ibeam(cr, 2 * SY), [along((x, -SY, SZ0 - 75), (x, SY, SZ0 - 75))[0] for x in CRADLE_X], mat="A992", explode=e, note="Stands on the support steel at Z 4350, which is supplied by others.")
    s.add("Support beam web stiffener", prism([(3, -56), (13, -66), (76, -66), (76, 66), (13, 66), (3, 56)], 8).moved(YZ(-4)), [Location((x, y, SZ0 - 75), (0, 0, 90)) for x in CRADLE_X for y in (-1150.0, 1150.0)] + [Location((x, y, SZ0 - 75), (0, 0, -90)) for x in CRADLE_X for y in (-1150.0, 1150.0)], mat="A36", explode=e)
    cradle_clamps(s, e)
    s.add("Lifting lug, silencer", lug(*LUG_D), [Location((x + sg * 14, y, SZ1), (0, 0, 90)) for x, sg in ((RINGS[0], 1), (RINGS[-1], -1)) for y in (60 - SY, SY - 60)], mat="A36", explode=e,
          note="Beside a stiffening ring and directly above the side wall, which takes the pull.")


def cradle_clamps(s, e):
    """Beam clamps where the silencer's two support beams cross the support steel. No holes are needed in either beam."""
    tf = getattr(steelwork, "W12", (306.0, 254.0, 14.6))
    b12, t12, b6, t6 = tf[1], tf[2], 152.0, 9.0
    a, h = 90.0, t12 + t6                                                   # plate size, height of the heel between the two plates
    z = Z_STEEL + t6
    at = [Location((x + sx * (b6 / 2 + 13), y - math.copysign(b12 / 2 + 13, y), z), (0, 0, {(1, 1): 270, (-1, 1): 180, (1, -1): 0, (-1, -1): 90}[(sx, 1 if y > 0 else -1)])) for x in CRADLE_X for y in (-1150.0, 1150.0) for sx in (-1, 1)]
    top = holes(box(-a / 2, a / 2, -a / 2, a / 2, 0, 16), [XY(16)], 17.5)
    low = fuse(holes(box(-a / 2, a / 2, -a / 2, a / 2, -h - 16, -h), [XY(-h)], 17.5), box(a / 2 - 28, a / 2, a / 2 - 28, a / 2, -h, 0))
    s.add("Beam clamp, upper plate", top, at, mat="A572-50", explode=e, note="Grips the flange of the silencer's support beam.")
    s.add("Beam clamp, lower plate", low, at, mat="A572-50", explode=(e[0], 0, e[2] - 500), note="Grips the flange of the support steel from below. The heel in the corner takes the other half of the bolt pull. No holes in either beam.")
    bolts(Tagged(s, "BC", e), 16, [q * XY(16) for q in at], grip=h + 32)


def baffle_row(s, row, nm, eb, perf):
    """One row of parallel silencer baffles between the side linings."""
    x0, x1, t, sk = row["x0"], row["x1"], row["t"] / 2, row["skin"]
    ys = [(k - (row["n"] - 1) / 2) * (row["t"] + row["gap"]) for k in range(row["n"])]
    at = [Location((0, y, 0)) for y in ys]
    kb = dict(explode=eb)
    z0, z1 = B_Z
    h, c = z1 - z0, t - sk
    cell, nx = (h - 8) / 3, row["cells"]
    lx = (x1 - x0 - 2 * (nx + 1)) / nx
    cc = [(x0 + 2 + (lx + 2) * i, z0 + 2 + (cell + 2) * k) for i in range(nx) for k in range(3)]
    s.add(f"{nm}, frame", cut(box(x0, x1, -c, c, z0, z1), *[box(x, x + lx, -c - 1, c + 1, z, z + cell) for x, z in cc]), at, mat="304L", **kb)
    s.add(f"{nm}, filling", box(0, lx, -c, c, 0, cell), [q * Location((x, 0, z)) for q in at for x, z in cc], mat="WOOL", spec="Mineral wool, 60 kg/m3, wrapped in glass cloth", mass=lx * 2 * c * cell * 60e-9, **kb,
          note="Glass cloth under the perforated face keeps fibres out of the engine.")
    s.add(f"{nm}, face sheet", box(x0, x1, c, c + sk, z0, z1), at + [Location((0, y - c * 2 - sk, 0)) for y in ys], mat="304L", spec=perf, mass=(x1 - x0) * sk * h * 0.65 * 7.9e-6, **kb,
          note="Perforated 5 mm at 8 mm pitch, 35 % open. The holes are not drawn.")
    nose = tube(2 * t, 2 * t - 4, h).cut(box(0, 2 * t, -2 * t, 2 * t, -1, h + 1))
    s.add(f"{nm}, nose", _single(nose), [q * Location((x0, 0, z0)) for q in at], mat="304L", **kb, note="Rounded so the air enters the gaps cleanly.")
    q, w = row["tail"], t * 0.35
    tail = cut(strip([(x1, t), (x1 + q, w), (x1 + q, -w), (x1, -t)], -2.0, h), box(x1 - 9, x1, -t - 1, t + 1, -1, h + 1)).moved(XY(z0))
    s.add(f"{nm}, tail", tail, at, mat="304L", spec=perf, **kb, note="Long taper that wins back part of the pressure lost in the gaps.")
    if t > 40:                                                                        # deep enough to be worth filling
        k = (t - w) / q
        s.add(f"{nm}, tail filling", prism([(x1 + 0.5, t - 3.5), (x1 + q - 3, w + 3 * k - 3.5), (x1 + q - 3, 3.5 - w - 3 * k), (x1 + 0.5, 3.5 - t)], h).moved(XY(z0)), at, mat="WOOL", spec="Mineral wool, 60 kg/m3, wrapped in glass cloth",
              mass=q * (t + w) * h * 60e-9, **kb)
    clip = strip([(-t - 0.5, 40), (-t - 0.5, 0), (t + 0.5, 0), (t + 0.5, 40)], -3 if t > 40 else -2, 90).moved(YZ(-45))
    k = 3 if t > 40 else 2
    s.add(f"{nm}, locating clip", clip, [Location((x, y, CLEAR_Z[0] + k)) for x in row["rails"] for y in ys] + [Location((x, y, CLEAR_Z[1] - k), (180, 0, 0)) for x in row["rails"] for y in ys],
          mat="304L", explode=E_SIL)


# ================================================================ elbow
EX0 = SX1 + GAP
LINE = 55.0                                           # wall thickness of the lined duct
TOP, TOP_W = L.PLENUM_TOP["center"], L.PLENUM_TOP["size"]
JX = (TOP[0] - TOP_W[0] / 2, TOP[0] + TOP_W[0] / 2)   # clear opening 1130 to 2130
JY = TOP_W[1] / 2                                     # 1150
Z_JT = 3700.0                                         # top of the expansion joint
R_IN, R_OUT = 200.0, 350.0
N_VANE = 9
VANE = dict(r=200.0, lead=40.0, tail=100.0, t=4.0)
JBOLT = around(1082.0, 2176.0, -1205.0, 1205.0, 190)
JFL = (1060.0, 2194.0, -1250.0, 1250.0)               # flanges round the joint. 2194 stays clear of the turbine enclosure at 2200


def elbow(s):
    e = E_ELB
    zb = Z_JT + 20.0
    o_pts, o_r = [(EX0, CLEAR_Z[1]), (JX[1], CLEAR_Z[1]), (JX[1], zb)], {1: R_OUT}
    i_pts, i_r = [(EX0, CLEAR_Z[0]), (JX[0], CLEAR_Z[0]), (JX[0], zb)], {1: R_IN}
    w = 2 * (SY - SHELL)
    put = XZ(SY - SHELL)
    kw = dict(explode=e)
    xb = JX[1] + LINE
    o_out, r_out = [(EX0, SZ1), (xb, SZ1), (xb, zb)], R_OUT + LINE                        # outside faces: the roof stands as high as the silencer's
    s.add("Elbow shell, top and back", strip(o_out, SHELL, w, {1: r_out}, t0=-SHELL).moved(put), mat="A36", cover=True, explode=(e[0] + 700, 0, e[2] + 500))
    s.add("Elbow shell, floor and front", strip(i_pts, -SHELL, w, i_r, t0=-(LINE - SHELL)).moved(put), mat="A36", cover=True, **kw)
    deep = [(EX0, CLEAR_Z[1] + 2), (JX[1] + 2, CLEAR_Z[1] + 2), (JX[1] + 2, zb), (xb - SHELL, zb), (xb - SHELL, SZ1 - SHELL), (EX0, SZ1 - SHELL)]
    s.add("Elbow filling, top and back", prism(deep, w, radii={1: R_OUT + 2, 4: r_out - SHELL}).moved(put), mat="WOOL", cover=True, explode=(e[0] + 600, 0, e[2] + 400),
          note="190 mm deep over the top, where sound coming up from the engine strikes first.")
    s.add("Elbow filling, floor and front", strip(i_pts, -(LINE - SHELL - 2), w, i_r, t0=-2).moved(put), mat="WOOL", cover=True, **kw)
    perf = "316L, 2 mm, 5 mm holes at 8 mm, 35 % open"
    s.add("Elbow lining sheet, top and back", strip(o_pts, 2, w, o_r).moved(put), mat="316L", cover=True, spec=perf, explode=(e[0] + 500, 0, e[2] + 300), note="Perforated, holes not drawn.")
    s.add("Elbow lining sheet, floor and front", strip(i_pts, -2, w, i_r).moved(put), mat="316L", cover=True, spec=perf, **kw)
    # side walls
    gas = o_pts + i_pts[::-1]
    gr = {1: R_OUT, 4: R_IN}
    outer = o_out + [tuple(p) for p in _offset(i_pts, -LINE)[::-1]]
    og = {1: r_out, 4: R_IN - LINE}

    def side(q):                                                      # lining body from the air face + q out to the shell
        b = prism(gas, SY - SHELL - JY - q, radii=gr).moved(XZ(SY - SHELL))
        wedge = prism([(EX0 - 1, JY - 1), (990, JY - 1), (990, JY + q), (EX0, CLEAR_Y + q), (EX0 - 1, CLEAR_Y + q)], 3000).moved(XY(4400))
        return cut(b, wedge)
    b0, b2 = side(0), side(2)
    mirror = lambda q: q.mirror(Plane.XZ)
    for sg, nm in ((-1, "left"), (1, "right")):
        f = (lambda q: q) if sg > 0 else mirror
        ee = (e[0], sg * 1100, e[2])
        s.add(f"Elbow side plate, {nm}", f(prism(outer, SHELL, radii=og).moved(XZ(SY))), mat="A36", explode=(ee[0], sg * 1600, ee[2]), cover=True)
        s.add(f"Elbow side filling, {nm}", f(b2), mat="WOOL", explode=ee, cover=True)
        s.add(f"Elbow side lining sheet, {nm}", f(cut(b0, b2)), mat="316L", explode=(ee[0], sg * 900, ee[2]), cover=True, spec=perf)
    s.add("Elbow flange, silencer end", ring(SFL, (-SY, SY, SZ0, SZ1), 10, SBOLT, 13.5).moved(YZ(EX0)), mat="A36", **kw)
    bolts(Tagged(s, "SB", (-300, 0, 2600)), 12, [frame((EX0 + 10, *p), (1, 0, 0)) for p in SBOLT], grip=20 + GAP)
    s.add("Elbow flange, joint end", ring(JFL, (*JX, -JY, JY), 20, JBOLT, 12).moved(XY(Z_JT)), mat="316L", **kw, note="Stainless, because its inside edge meets the clean air. Tapped from below, so every bolt can be reached from outside the duct.")
    # stiffeners
    zs, ts, ws = ELB_SEAT
    s.add("Elbow seat bar", box(JX[0] - LINE, xb, -ws / 2, ws / 2, zs, zs + ts), [Location((0, sg * (SY + ws / 2), 0)) for sg in (-1, 1)], mat="A572-50", explode=e,
          note="Rests on shelves of the support steel. Without them the elbow would hang from the silencer and lift its front end.")
    rib = prism([(0, 0), (ws - 5, 0), (ws - 5, 25), (12, 260), (0, 260)], 10).moved(YZ(-5))
    s.add("Elbow seat bar rib", rib, [Location((x + q, y, zs + ts), (0, 0, 0 if y > 0 else 180)) for x in sorted({p[0] for p in ELB_FEET}) for q in (-55, 55) for y in (-SY, SY)], mat="A572-50", explode=e)
    bars = [((EX0 + 40, sg * (SY + 30), z), (xb, sg * (SY + 30), z)) for sg in (-1, 1) for z in (4700.0, 5250.0, 5800.0, 6350.0)]
    flats(s, "Elbow side stiffener", 60, 8, bars, up=(0, 1, 0), mat="A36", **kw)
    flats(s, "Elbow back stiffener", 100, 10, [((xb + 50, -SY - 60, z), (xb + 50, SY + 60, z)) for z in (4150.0, 4700.0, 5250.0, 5800.0, 6350.0)], up=(1, 0, 0), mat="A36", explode=(e[0] + 700, 0, e[2] + 500))
    flats(s, "Elbow top stiffener", 100, 10, [((x, -SY, SZ1 + 50), (x, SY, SZ1 + 50)) for x in (1300.0, 1700.0)], mat="A36", explode=(e[0] + 700, 0, e[2] + 500))
    s.add("Lifting plate, elbow", lug_plate(542.0, t=20.0), [on_side(x, sg, SY, 5804.0) for x in (1310.0, 2060.0) for sg in (-1, 1)], mat="A36", explode=e,
          note="Welded between two side stiffeners. The eye stands clear of the upper one, so the sling hangs straight.")
    # turning vanes, all alike, along the diagonal from the inner to the outer corner
    dx, dz = (JX[1] - JX[0]) / (N_VANE + 1), (CLEAR_Z[1] - CLEAR_Z[0]) / (N_VANE + 1)
    r, t = VANE["r"], VANE["t"]
    xc, zc = JX[0], CLEAR_Z[0]
    v = strip([(xc - r - VANE["lead"], zc), (xc, zc), (xc, zc - r - VANE["tail"])], t, 2 * JY, {1: r}, t0=-t / 2).moved(XZ(JY))
    mid = r * (1 - math.sqrt(0.5))
    diag = np.array([dx, 0, dz]) / math.hypot(dx, dz)
    p0 = np.array([xc - mid, 0, zc - mid])
    ytie = (-JY / 3, JY / 3)
    v = cut(v, *[rod(16, 200).moved(frame(tuple(p0 - diag * 100 + np.array([0, y, 0])), tuple(diag))) for y in ytie])
    s.add("Turning vane", v, [Location((i * dx, 0, i * dz)) for i in range(1, N_VANE + 1)], mat="316L", explode=(e[0] + 1300, 0, e[2]),
          note="Nine identical vanes lead the air round the corner. Without them it would crowd to the outside and reach the engine unevenly.")
    a = p0 + np.array([dx, 0, dz]) - diag * 20
    s.add("Vane tie bar", rod(16, (N_VANE - 1) * math.hypot(dx, dz) + 40), [frame(tuple(a + np.array([0, y, 0])), tuple(diag)) for y in ytie], mat="316L", explode=(e[0] + 1300, 0, e[2]),
          note="Welded to every vane so the long plates cannot flutter.")


# ================================================================ expansion joint
def expansion_joint(s):
    e = E_JNT
    x0, x1 = JX
    z0, z1 = L.PLENUM_TOP["center"][2], Z_JT
    g = lambda q: (x0 - q, x1 + q, -JY - q, JY + q)
    fo = (1060.0, 2194.0, -1230.0, 1230.0)
    s.add("Expansion joint gasket", ring(fo, g(0), GAP, JBOLT, 13), [XY(z0), XY(z1 - GAP)], mat="RUBBER", explode=e)
    fr = holes(fuse(ring(fo, g(0), 8), ring(g(5), g(0), 49)), [Location((x, y, 8)) for x, y in JBOLT], 13.5)
    low = Location((0, 0, z0 + GAP))
    high = Location((0, 0, z1 - GAP), (180, 0, 0))
    s.add("Expansion joint frame", fr, [low, high], mat="316L", explode=e)
    bolts(Tagged(s, "EJ", e), 12, [Location((x, y, z0 + GAP + 8)) for x, y in JBOLT] + [Location((x, y, z1 - GAP - 8), (180, 0, 0)) for x, y in JBOLT], L=25, nut=False, grade="A2-70")
    zc = (z0 + 35.0, z1 - 35.0)                                             # clamp bars 30 high leave 150 mm of belt free
    row = lambda z: [frame((x, sg * (JY + 19), z), (0, sg, 0)) for x in spread(x0 + 20, x1 - 20, 165) for sg in (-1, 1)] + \
                    [frame((x, y, z), (sg, 0, 0)) for x, sg in ((x0 - 19, -1), (x1 + 19, 1)) for y in spread(-JY + 20, JY - 20, 165)]
    s.add("Expansion joint belt", holes(ring(g(11), g(5), z1 - z0 - 38).moved(XY(z0 + 19)), row(zc[0]) + row(zc[1]), 11, depth=16), mat="FABRIC", kind="buy", explode=e,
          spec="Silicone coated glass fabric with a 10 kg/m2 sound barrier layer", note="Keeps the duct from pushing on the plenum and stops vibration passing between them.")
    s.add("Expansion joint clamp bar", holes(ring(g(19), g(11), 30).moved(XY(-15)), row(0), 11, depth=16), [XY(z) for z in zc], mat="316L", explode=e)
    studs(Tagged(s, "EJ", e), 10, row(zc[0]) + row(zc[1]), stick_out=14, embed=0, grade="A2-70")


# ================================================================ plenum
PX0, PX1 = L.PLENUM[0]
PY = L.PLENUM[1][1]                                   # 1250
PZ0, PZ1 = L.PLENUM[2]
P_SH, P_LN = 6.0, 3.0                                 # shell and lining thickness
P_FLOOR = 985.0                                       # lining floor
P_CORNER = 450.0                                      # rolled corner radius of the lining
P_OPEN = 1450.0                                       # above this height the front and side linings are perforated, below it they are solid because wash water runs there
T_TOP = 16.0                                          # top flange
R_TUN = L.TUNNEL_OD / 2
X_TUN = 2000.0                                        # the engine's cone seal presses here
R_RING = 325.0                                        # ring that holds the tunnel in the front wall
CAGE = dict(r=880.0, x0=1560.0, x1=2070.0, pitch=12.0, wire=2.0)      # screen round the bellmouth
P_DOOR = (1180.0, 1780.0, 1500.0, 2500.0)             # X0, X1, Z0, Z1 in the left wall
P_FEET = getattr(skid, "PLENUM_FEET", [(x, y) for x in (1180.0, 2040.0) for y in (-1150.0, 1150.0)])
WASH = dict(x=2098.0, r=838.0, n=16, z=1350.0)
AX = Location((0, 0, L.Z_CL))
SIGHT = (1480.0, 2300.0)                              # sight glass and lamp in the right wall, X and Z
DRAIN = (1230.0, -590.0, 938.0)                       # floor sump, and height of the pipe that leaves it
CAGE_BOLT = (905.0, 24)                               # screws that hold the screen to the rear wall: radius, number
RTD = ((1400.0, 2900.0), (1860.0, 2900.0))
E_L, E_R = (0, -1300, 0), (0, 1300, 0)


def disc(x, z=None):
    """Circle opening on the shaft axis for a plate drawn in (Y, Z)."""
    return ("c", 0, L.Z_CL if z is None else z, 2 * x)


def foot_pads():
    """Solid blocks let into the plenum floor above the baseplate stools, (x0, x1, y0, y1)."""
    out = []
    for x, y in P_FEET:
        a, b = sorted((math.copysign(1065.0, y), math.copysign(PY - P_SH, y)))
        out.append((x - 94, x + 94, a, b))
    return out


def plenum(s):
    fr, af = PX0 + P_SH, PX1 - P_SH                                   # inner faces of the front and rear shell plates
    lf, la = JX[0], JX[1]                                             # air faces of the lining
    zt = PZ1 - T_TOP
    ro = L.PLENUM_AFT_HOLE_R
    kw = dict(mat="A36")
    pads = foot_pads()
    tap = [(x + q, y + (5 if y > 0 else 0)) for x, y in P_FEET for q in (-75, 75)]
    # ---------------- shell
    s.add("Plenum shell, front plate", prism(rpts(-PY, PY, PZ0, zt), P_SH, [disc(R_RING)]).moved(YZ(PX0)), **kw, cover=True, explode=(-900, 0, 0))
    s.add("Plenum shell, rear plate", prism(rpts(-PY, PY, PZ0, zt), P_SH, [disc(ro + 14)]).moved(YZ(af)), **kw, note="Carries no engine load. The engine's flexible seal is fastened to its rear face.")
    x0, x1, z0, z1 = P_DOOR
    s.add("Plenum shell, left plate", prism(rpts(fr, af, PZ0, zt), P_SH, [("r", x0 - 5, x1 + 5, z0 - 5, z1 + 5), ("c", WASH["x"], WASH["z"], 34), ("c", DRAIN[0], DRAIN[2], 61)]).moved(XZ(-PY + P_SH)), **kw, cover=True, explode=E_L)
    s.add("Plenum shell, right plate", prism(rpts(fr, af, PZ0, zt), P_SH, [("c", *SIGHT, 212), *[("c", x, 2900.0, 40) for x in (1400.0, 1860.0)]]).moved(XZ(PY)), **kw, cover=True, explode=E_R)
    s.add("Plenum shell, floor plate", cut(box(fr, af, -PY + P_SH, PY - P_SH, PZ0, PZ0 + P_SH), *[box(*p, PZ0 - 1, PZ0 + 9) for p in pads]), **kw)
    for y in (-1, 1):
        g = [p for p in pads if p[2] * y > 0]
        s.add("Plenum foot pad", holes(box(*g[0], PZ0, PZ0 + 25), [Location((a, b, PZ0)) * Location((0, 0, 0), (180, 0, 0)) for a, b in tap if g[0][0] < a < g[0][1] and b * y > 0], 16),
              [Location((p[0] - g[0][0], 0, 0)) for p in g], mat="A36", note="Tapped from below. Stands on a stool of the baseplate.")
    s.add("Plenum top flange", ring(JFL, (*JX, -JY, JY), T_TOP, JBOLT, 12).moved(XY(zt)), mat="316L", note="Stainless, because its inside edge meets the clean air.")
    s.add("Lifting lug, plenum", lug(150, 125, 20, 36), [Location(Plane(origin=(x, sg * PY, 3200.0), x_dir=(0, 0, 1), z_dir=(0, sg, 0))) for x in (PX0 + 10, PX1 - 10) for sg in (-1, 1)], mat="A36",
          note="In line with the front and rear walls, which take the pull. The plenum has to go in before the steel above it.")
    s.add("Bellmouth opening ring", tube(2 * (ro + 14), 2 * ro, PX1 - la).moved(frame((la, 0, L.Z_CL), (1, 0, 0))), mat="316L", note="Edge of the opening the engine breathes through, 1580 mm across.")
    bolts(Tagged(s, "PF", (0, 0, -500)), 16, [frame((x, y, PZ0 - 20), (0, 0, -1)) for x, y in tap], L=40, nut=False)
    # ---------------- lining
    fl, ro2 = P_FLOOR, ro + 14
    perf = dict(mat="316L", cover=True, spec="316L, 3 mm, 5 mm holes at 8 mm, 35 % open")
    open_ = lambda q: dict(mass=q.volume * 8.0e-6 * 0.65)
    s.add("Plenum front lining, lower", prism(rpts(-JY - P_LN, JY + P_LN, fl - P_LN, P_OPEN), P_LN).moved(YZ(lf - P_LN)), mat="316L", cover=True, explode=(-700, 0, 0), note="Solid, because wash water runs down here.")
    q = prism(rpts(-JY - P_LN, JY + P_LN, P_OPEN, zt), P_LN, [disc(R_RING)]).moved(YZ(lf - P_LN))
    s.add("Plenum front lining, upper", q, explode=(-700, 0, 0), **perf, **open_(q), note="Perforated, holes not drawn. The wool behind it swallows sound right where the engine makes it.")
    cb = [(q.position.Y, q.position.Z) for q in circle(CAGE_BOLT[1], CAGE_BOLT[0], origin=(0, 0, L.Z_CL), start=7.5)]
    s.add("Plenum rear lining", prism(rpts(-JY - P_LN, JY + P_LN, fl - P_LN, zt), P_LN, [disc(ro2)] + [("c", y, z, 9) for y, z in cb]).moved(YZ(la)), mat="316L")
    s.add("Screen fixing boss", holes(tube(30, 0, 12), [XY(12)], 8), [frame((la + P_LN, y, z), (1, 0, 0)) for y, z in cb], mat="316L", note="Welded behind the lining and tapped, because the lining alone is too thin for a thread.")
    u = strip([(-JY, zt), (-JY, fl), (JY, fl), (JY, zt)], -P_LN, la - lf, {1: P_CORNER, 2: P_CORNER}).moved(YZ(lf))
    u = cut(u, box(x0 - 5, x1 + 5, -PY, -JY + 60, z0 - 5, z1 + 5).cut(box(x0 - 6, x1 + 6, -JY + 1, 0, z0 - 6, z1 + 6)), rod(34, 150).moved(frame((WASH["x"], -PY + 20, WASH["z"]), (0, 1, 0))),
            rod(212, 60).moved(frame((SIGHT[0], JY - 20, SIGHT[1]), (0, 1, 0))), *[rod(40, 60).moved(frame((x, JY - 20, 2900.0), (0, 1, 0))) for x in (1400.0, 1860.0)], rod(140, 60).moved(Location((DRAIN[0], DRAIN[1], fl - 40))))
    far = 2000.0
    s.add("Plenum side and floor lining", _single(cut(u, box(0, 3000, -far, far, P_OPEN, 5000))), mat="316L", cover=True, note="Solid, with the corners rolled to 450 mm radius. Square corners would shed eddies into the engine.")
    for sg, nm, ee in ((-1, "left", E_L), (1, "right", E_R)):
        q = _single(cut(u, box(0, 3000, -far, far, 0, P_OPEN), box(0, 3000, *sorted((0, -sg * far)), 0, 5000)))
        s.add(f"Plenum side lining, {nm}", q, explode=(0, ee[1] * 0.6, 0), **perf, **open_(q), note="Perforated, holes not drawn. The wool behind is wrapped in glass cloth and repels water.")
    # ---------------- stiffeners between shell and lining
    zc = L.Z_CL
    ribs_f, ribs_r = [], []
    for y in (-1000.0, -600.0, -200.0, 200.0, 600.0, 1000.0):
        h = math.sqrt(max(0.0, (R_RING + 4) ** 2 - y * y)) + 4 if abs(y) < R_RING else 0
        ribs_f += [(y, PZ0 + P_SH, zc - h), (y, zc + h, zt)] if h else [(y, PZ0 + P_SH, zt)]
        h = math.sqrt(max(0.0, (ro2 + 4) ** 2 - y * y)) + 4 if abs(y) < ro2 else 0
        ribs_r += [(y, PZ0 + P_SH, zc - h), (y, zc + h, zt)] if h else [(y, PZ0 + P_SH, zt)]
    fb = {}
    for (lst, a, b, nm, ex) in ((ribs_f, fr, lf - P_LN, "front", (-800, 0, 0)), (ribs_r, la + P_LN, af, "rear", (0, 0, 0))):
        by = {}
        for y, p, q in lst:
            by.setdefault(round(q - p, 1), []).append((y, p))
        for ln, at_ in by.items():
            s.add(f"Plenum {nm} wall stiffener", box(a, b, -4, 4, 0, ln), [Location((0, y, p)) for y, p in at_], mat="A36", explode=ex)
        fb[nm] = [box(a - 1, b + 1, y - 4, y + 4, p, q) for y, p, q in lst]
    side_x = {-1: [(x1 + 45.0, None)], 1: [(1300.0, None), (1700.0, None), (2000.0, None)]}
    d = PY - P_SH - JY - P_LN
    zlo = PZ0 + 100.0
    s.add("Plenum side wall stiffener", box(-4, 4, 0, d, zlo, zt), [Location((x, JY + P_LN, 0)) for x, _ in side_x[1]], mat="A36", explode=(0, 1200, 0))
    s.add("Plenum side wall stiffener", box(-4, 4, -d, 0, zlo, zt), [Location((x, -JY - P_LN, 0)) for x, _ in side_x[-1]], mat="A36", explode=(0, -1200, 0))
    yf = (-960.0, -480.0, 0.0, 480.0, 960.0)
    fr_rib = box(fr + 41, af - 41, -5, 5, PZ0 + P_SH, fl - P_LN)
    s.add("Plenum floor stiffener", fr_rib, [Location((0, y, 0)) for y in yf if abs(y) < 700], mat="A36")
    h_c = lambda y: fl + P_CORNER - math.sqrt((P_CORNER + P_LN) ** 2 - (abs(y) - (JY - P_CORNER)) ** 2)     # underside of the rolled corner
    hi = min(h_c(955.0), h_c(965.0)) - 0.5
    corner_rib = box(lf, la, -5, 5, PZ0 + P_SH, hi)
    s.add("Plenum floor stiffener, under the right corner", corner_rib, Location((0, 960.0, 0)), mat="A36", note="Passes the foot loads into the lining and the walls.")
    s.add("Plenum floor stiffener, under the left corner", holes(corner_rib, [frame((DRAIN[0], 5, DRAIN[2]), (0, 1, 0))], 62, depth=12), Location((0, -960.0, 0)), mat="A36", note="The hole passes the drain pipe.")
    # ---------------- filling
    wool = lambda nm, q, **k: s.add(nm, q, mat="WOOL", **k)
    pd = [box(*p, PZ0, PZ0 + 25) for p in pads]
    wool("Plenum front wall filling", cut(box(fr, lf - P_LN, -PY + P_SH, PY - P_SH, PZ0 + P_SH, zt), rod(2 * R_RING, 60).moved(frame((fr - 5, 0, zc), (1, 0, 0))), *fb["front"], *pd), cover=True, explode=(-800, 0, 0))
    boss = [rod(30, 12).moved(frame((la + P_LN, y, z), (1, 0, 0))) for y, z in cb]
    wool("Plenum rear wall filling", cut(box(la + P_LN, af, -PY + P_SH, PY - P_SH, PZ0 + P_SH, zt), rod(2 * ro2, 60).moved(frame((la, 0, zc), (1, 0, 0))), *fb["rear"], *boss, *pd))
    a, b = PY - P_SH, JY + P_LN
    body = prism([(-a, PZ0 + P_SH), (a, PZ0 + P_SH), (a, zt), (b, zt), (b, fl - P_LN), (-b, fl - P_LN), (-b, zt), (-a, zt)], la - lf + 2 * P_LN, radii={4: P_CORNER + P_LN, 5: P_CORNER + P_LN}).moved(YZ(lf - P_LN))
    cy = lambda x, y, z, dd: rod(dd, 160).moved(frame((x, y, z), (0, 1, 0)))
    tools = [box(x - 4, x + 4, *sorted((sg * b, sg * a)), zlo, zt) for sg in (-1, 1) for x, _ in side_x[sg]]
    tools += [box(lf - P_LN, la + P_LN, y - 5, y + 5, PZ0, fl - P_LN) for y in yf if abs(y) < 700] + [box(lf, la, y - 5, y + 5, PZ0, hi) for y in yf if abs(y) > 700]
    tools += pd + [box(x0 - 5, x1 + 5, -a - 1, -b + 1, z0 - 5, z1 + 5), cy(WASH["x"], -a - 20, WASH["z"], 34), cy(SIGHT[0], b - 20, SIGHT[1], 212), *[cy(x, b - 20, z, 40) for x, z in RTD]]
    tools += [rod(62, 720).moved(frame((DRAIN[0], -a - 5, DRAIN[2]), (0, 1, 0))), rod(184, 90).moved(Location((DRAIN[0], DRAIN[1], 900)))]
    tools += [box(q, q + P_LN, -b, b, fl - P_LN, zt) for q in (lf - P_LN, la)]
    wool("Plenum side and floor filling", cut(body, *tools), cover=True, note="91 mm of wool in the side walls takes the edge off the compressor noise before it reaches the silencer.")


def plenum_inside(s):
    lf, zc = JX[0], L.Z_CL
    kw = dict(mat="316L")
    # ---------------- coupling tunnel through the front wall
    w = L.TUNNEL_OD / 2 - 6.0
    s.add("Tunnel mounting ring", holes(rev([(1096, R_TUN + 1), (lf, R_TUN + 1), (lf, R_RING), (PX0, R_RING), (PX0, 301), (1096, 301)]), circle(12, 278, origin=(1096, 0, 0), axis=(-1, 0, 0), start=15), 10, depth=22).moved(AX), **kw)
    seat = circle(12, 278, origin=(PX0 + 10.5, 0, zc), axis=(-1, 0, 0), start=15)
    tun = rev([(PX0, w), (PX0, 300), (1096, 300), (1096, R_TUN), (X_TUN, R_TUN), (X_TUN, w - 15), (X_TUN - 6, w - 15), (X_TUN - 6, w)])
    pocket = fuse(rod(11, 20), rod(18, 12).moved(XY(-11)))                 # clearance hole and recess for a cap screw head
    s.add("Coupling tunnel", cut(tun, *[pocket.moved(flip(q)) for q in circle(12, 278, origin=(PX0 + 10.5, 0, 0), axis=(-1, 0, 0), start=15)]).moved(AX), **kw,
          note="Still tube round the spinning coupling. It keeps gearbox oil mist out of the engine's air. The ring at its end is the seat for the engine's nose cone seal.")
    bolts(Tagged(s, "TU", (-500, 0, 0)), 10, seat, L=25, nut=False, washers=False, cap=True, grade="A2-70")
    # ---------------- flow splitter below the tunnel
    z_t = zc - math.sqrt(R_TUN**2 - 36)
    s.add("Flow splitter, front", box(lf, CAGE["x0"] - 12, -6, 6, P_FLOOR, z_t), **kw,
          note="Keeps the two air streams that pass either side of the tunnel from winding into a vortex between the floor and the engine.")
    s.add("Flow splitter, inside the screen", prism([(1590, -6), (1590, 6), (1900, 6), (1965, 1.5), (1965, -1.5), (1900, -6)], z_t - (zc - 850)).moved(XY(zc - 850)), **kw, note="Tapered at the rear so it leaves almost no wake.")
    cage(s)
    wash(s)
    plenum_door(s)
    fittings(s)


def cage(s):
    """Screen that stops loose objects from reaching the engine: twelve ribs, twelve side panels and twelve front panels."""
    R, x0, x1, la, zc = CAGE["r"], CAGE["x0"], CAGE["x1"], JX[1], L.Z_CL
    p, wd = CAGE["pitch"], CAGE["wire"]
    e = dict(mat="316L", explode=(-500, 0, 0))
    turn = lambda a: AX * Location((0, 0, 0), (a, 0, 0))
    ribs = [turn(30.0 * k) for k in range(12)]
    mids = [turn(30.0 * k + 15) for k in range(12)]
    xs = (1600.0, 1810.0, 2020.0)
    rs = (300.0, 570.0, 840.0)
    rib = strip([(x0, R_TUN + 6), (x0, R - 0.3), (x1, R - 0.3)], -6, 40).moved(XZ(20))
    q15 = math.radians(15)
    th = q15 - 16.0 / R                                                    # screw line, 16 mm from the middle of the rib
    sc_side = [Location((x, 0, 0)) * Location(Plane(origin=(0, R * math.sin(a), R * math.cos(a)), x_dir=(1, 0, 0), z_dir=(0, math.sin(a), math.cos(a)))) for a in (-th, th) for x in xs]
    f_pt = lambda r, off, sg: (sg * (math.sin(q15) * math.sqrt(r * r - off * off) - math.cos(q15) * off), math.cos(q15) * math.sqrt(r * r - off * off) + math.sin(q15) * off)
    sc_front = [frame((x0, *f_pt(r, 16.0, sg)), (-1, 0, 0)) for r in rs for sg in (-1, 1)]
    back = [Location((0, 0, 0), (a, 0, 0)) for a in (-15, 15)]
    taps = [b * q for b in back for q in sc_side + sc_front]
    near = lambda q: abs(q.position.Y) < 20
    rib = holes(rib, [q for q in taps if near(q)], 6, depth=8)
    s.add("Screen rib", rib, ribs, **e, note="Carries the wire panels. Bent from one flat bar so there is nothing to work loose.")
    s.add("Screen hub ring", tube(2 * R_TUN + 12, 2 * R_TUN, 26).moved(frame((x0 - 2, 0, 0), (1, 0, 0))).moved(AX), **e)
    band = fuse(tube(2 * R + 8, 2 * R, la - 2060).moved(frame((2060, 0, 0), (1, 0, 0))), tube(1850, 2 * R + 8, 4).moved(frame((la - 4, 0, 0), (1, 0, 0))))
    y = -math.sqrt(R * R - (zc - WASH["z"]) ** 2)
    band = cut(holes(band, circle(CAGE_BOLT[1], CAGE_BOLT[0], origin=(la - 4, 0, 0), axis=(-1, 0, 0), angles=[-(7.5 + 15 * i) for i in range(24)]), 9, depth=10), rod(34, 120).moved(frame((WASH["x"], y - 60, WASH["z"] - zc), (0, 1, 0))))
    s.add("Screen rear band", band.moved(AX), **e)
    bolts(Tagged(s, "SC", (-500, 0, 0)), 8, [frame((la - 4, y_, z_), (-1, 0, 0)) for y_, z_ in [(q.position.Y, q.position.Z) for q in circle(CAGE_BOLT[1], CAGE_BOLT[0], origin=(0, 0, zc), start=7.5)]], L=16, nut=False, grade="A2-70")
    # side panels
    a = math.degrees(q15 - 6.0 / R)
    seg = lambda xa, xb, ra, rb, h: rev([(xa, ra), (xb, ra), (xb, rb), (xa, rb)], 2 * h).moved(Location((0, 0, 0), (-h, 0, 0)))
    fr = cut(seg(x0 + 6, 2058, R, R + 3, a), seg(x0 + 26, 2038, R - 1, R + 4, a - math.degrees(20 / R)))
    fr = holes(fr, sc_side, 6.6, depth=2)
    fr = holes(fr, [q * XY(3) for q in sc_side], 6.6, depth=8)
    s.add("Screen side panel frame", fr, mids, **e)
    step = math.degrees(p / R)
    rw, am = R + 3.1, math.degrees(q15 - 22.5 / R)                         # the cloth stops short of the screw heads
    ax_ = [box(x0 + 10, 2054, -wd / 2, wd / 2, rw, rw + wd).moved(Location((0, 0, 0), (t, 0, 0))) for t in np.arange(-am + step / 2, am, step)]
    ci = [seg(x - wd / 2, x + wd / 2, rw + wd, rw + 2 * wd, am) for x in np.arange(x0 + 10 + p / 2, 2054, p)]
    s.add("Screen side panel wire cloth", ax_ + ci, mids, mat="316L", kind="buy", explode=(-500, 0, 0), tol=1.0, spec="316L woven wire, 2 mm at 12 mm, 69 % open",
          note="Stops anything bigger than 10 mm. Costs about 65 Pa.")
    # front panels
    ro, ri = R - 4, R_TUN + 12
    arc = lambda r, off, n=10: [(r * math.sin(t), r * math.cos(t)) for t in np.linspace(-1, 1, n) * math.atan2(*f_pt(r, off, 1))]
    outl = lambda r0, r1, off: arc(r0, off) + arc(r1, off)[::-1]
    plate = prism(outl(ri, ro, 6.0), 3, [outl(ri + 20, ro - 20, 26.0)]).moved(YZ(x0 - 3))
    plate = holes(plate, [q * XY(3) for q in sc_front], 6.6, depth=8)
    s.add("Screen front panel frame", plate, mids, **e)
    wires = []
    c, sn = math.cos(q15), math.sin(q15)
    for yy in np.arange(-216, 217, p):
        lo = max((22.5 + c * abs(yy)) / sn, math.sqrt(max(ri * ri - yy * yy, 0)))
        hi = math.sqrt(ro * ro - yy * yy)
        if hi - lo > p:
            wires.append(box(x0 - 3 - wd, x0 - 3, yy - wd / 2, yy + wd / 2, lo, hi))
    for z in np.arange(ri * c + 6, ro - 2, p):
        y1 = min((sn * z - 22.5) / c, math.sqrt(ro * ro - z * z))
        y0 = math.sqrt(ri * ri - z * z) if z < ri else 0
        if y0:
            wires += [box(x0 - 3 - 2 * wd, x0 - 3 - wd, *sorted((sg * y0, sg * y1)), z - wd / 2, z + wd / 2) for sg in (-1, 1) if y1 - y0 > 3]
        else:
            wires.append(box(x0 - 3 - 2 * wd, x0 - 3 - wd, -y1, y1, z - wd / 2, z + wd / 2))
    s.add("Screen front panel wire cloth", wires, mids, mat="316L", kind="buy", explode=(-700, 0, 0), tol=1.0, spec="316L woven wire, 2 mm at 12 mm, 69 % open")
    bolts(Tagged(s, "SP", (-500, 0, 0)), 6, [m * q * XY(3) for m in mids for q in sc_side + sc_front], L=16, nut=False, washers=False, grade="A2-70")


def wash(s):
    x, r, zc = WASH["x"], WASH["r"], L.Z_CL
    od = OD[0.75]
    idd = od - 2 * WALL["10S"][0.75]
    sec = Face(Wire.make_circle(od / 2, Plane((x, 0, r), x_dir=(1, 0, 0), z_dir=(0, 1, 0))), [Wire.make_circle(idd / 2, Plane((x, 0, r), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))])
    ring_ = Solid.revolve(sec, 360, Axis.X)
    y = -math.sqrt(r * r - (zc - WASH["z"]) ** 2)
    y_out = -PY - 60.0
    feed = cut(rod(od, abs(y_out - y)).moved(frame((x, y_out, WASH["z"] - zc), (0, 1, 0))), rod(idd, 900).moved(frame((x, y_out - 1, WASH["z"] - zc), (0, 1, 0))), Solid.revolve(Face(Wire.make_circle(od / 2, Plane((x, 0, r), x_dir=(1, 0, 0), z_dir=(0, 1, 0)))), 360, Axis.X))
    e = (-250, 0, 0)
    s.add("Water wash ring", ring_.moved(AX), mat="316L", explode=e, tol=4.0, note="Sprays cleaning water into the compressor while the starter turns the engine slowly.")
    pieces = feed.solids()
    s.add("Water wash feed pipe", max(pieces, key=lambda q: q.volume).moved(AX), mat="316L", explode=(-250, -400, 0))
    v = np.array([0.62, 0, -math.sqrt(1 - 0.62**2)])
    nz = holes(fuse(_hex(14, 12), rod(9, 24)), [XY(24)], 1.6)
    nz = nz.moved(frame(tuple(np.array([x, 0, r]) + v * (od / 2)), tuple(v)))
    n = WASH["n"]
    s.add("Water wash nozzle", nz, [AX * Location((0, 0, 0), (360 / n * (i + 0.5), 0, 0)) for i in range(n)], mat="316L", kind="buy", explode=e, note="Aimed at the first blade row through the bellmouth.")
    clip = cut(box(x + 4, JX[1], -8, 8, r - 20, r + 20), rod(od, 40).moved(frame((x, -20, r), (0, 1, 0))))
    s.add("Water wash ring clip", clip, [AX * Location((0, 0, 0), (45 * i + 22.5, 0, 0)) for i in range(8)], mat="316L", explode=e)
    # valve and hose connection outside
    nps = 0.75
    fl = flange_len(nps)
    ff = valve(nps, 150, "ball")[1]
    y1 = y_out - fl
    yv = y1 - GASKET - ff / 2
    loc = Location(Plane(origin=(x, yv, WASH["z"]), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))
    t = Tagged(s, "WW", (-250, -700, 0))
    parts = {nm: (q, m) for nm, q, m in valve(nps, 150, "ball")[0]}
    parts["lever"] = (cut(parts["lever"][0], parts["stem"][0]), parts["lever"][1])
    for nm, (q, m) in parts.items():
        s.add(f"Wash water ball valve NPS 3/4: {nm}", q, loc, mat=m, kind="buy", explode=(-250, -700, 0), note="Opened only for washing.")
    for q in (loc * XY(ff / 2), loc * Location((0, 0, -ff / 2), (180, 0, 0))):
        flanged_joint_onto(t, q, nps, 150)
    s.add("Wash hose coupling", fuse(rod(od, 30), _hex(36, 14).moved(XY(30)), rod(28, 30).moved(XY(44))), loc * XY(ff / 2 + GASKET + fl), mat="316L", kind="buy", explode=(-250, -900, 0), note="The mobile wash cart plugs in here.")


def plenum_door(s):
    x0, x1, z0, z1 = P_DOOR
    e = lambda q: (0, -q, 0)
    b = JY
    g = lambda q: (x0 - q, x1 + q, z0 - q, z1 + q)
    s.add("Plenum door frame", ring(g(5), g(0), PY - b).moved(XZ(-b)), mat="316L", explode=E_L)
    wx, wz, ws = (x0 + x1) / 2, z1 - 260.0, 125.0
    win = lambda q: ("r", wx - ws - q, wx + ws + q, wz - ws - q, wz + ws + q, 20)
    s.add("Plenum door seal", ring(g(32), g(4), 6).moved(XZ(-PY)), mat="RUBBER", kind="buy", explode=e(1700))
    s.add("Plenum door leaf", prism(rpts(*[g(35)[i] for i in range(4)]), 5, [win(0)]).moved(XZ(-PY - 6)), mat="316L", explode=e(1800),
          note="Locked with a key that is also the engine's start key, so nobody can be inside when it starts.")
    yo, yi = -PY - 6, -b
    skin = cut(box(x0 + 4, x1 - 4, yo, yi, z0 + 4, z1 - 4), box(x0 + 6, x1 - 6, yo - 1, yi - 2, z0 + 6, z1 - 6), prism(loop_rect(wx, wz, ws), 200).moved(XZ(yi + 50)))
    s.add("Plenum door plug skin", skin, mat="316L", explode=e(1700), note="Fills the wall opening so the inside stays smooth for the air.")
    sleeve = cut(prism(loop_rect(wx, wz, ws + 3), yi - 2 - yo).moved(XZ(yi - 2)), prism(loop_rect(wx, wz, ws), 200).moved(XZ(yi + 50)))
    s.add("Plenum door window sleeve", sleeve, mat="316L", explode=e(1700))
    s.add("Plenum door filling", cut(box(x0 + 6, x1 - 6, yo, yi - 2, z0 + 6, z1 - 6), prism(loop_rect(wx, wz, ws + 3), 200).moved(XZ(yi + 50))), mat="WOOL", explode=e(1700))
    s.add("Plenum door window pane", prism(loop_rect(wx, wz, ws - 0.5), 10), [XZ(yi), XZ(yo + 10)], mat="GLASS", kind="buy", explode=e(1750), note="Lets the blades and the screen be checked without opening the door.")
    xs = x1 + 35
    h = fuse(box(xs - 70, xs + 6, yo - 10, yo - 5, -20, 20), rod(26, 90).moved(Location((xs + 16, yo - 8, -45))), box(xs + 6, xs + 26, yo - 8, -PY, -20, 20))
    s.add("Plenum door hinge", h, [XY(z) for z in (z0 + 150, z1 - 150)], mat="316L", kind="buy", explode=e(1800))
    xl = x0 - 35
    cam = fuse(rod(18, 34).moved(frame((xl - 24, -PY - 34, 0), (0, 1, 0))), box(xl - 34, xl + 26, -PY - 23, -PY - 11, -13, 13), box(xl - 32, xl - 16, -PY - 46, -PY - 34, -14, 90))
    s.add("Plenum door clamp", cam, [XY(z) for z in (z0 + 90, (z0 + z1) / 2, z1 - 90)], mat="316L", kind="buy", explode=e(1500))
    s.add("Plenum door key lock", box(xl - 60, xl - 4, -PY - 50, -PY, (z0 + z1) / 2 + 130, (z0 + z1) / 2 + 250), mat="ASSY", kind="buy", mass=2.0, finish="yellow", explode=e(1500), note="Trapped key interlock with the start sequence.")


def loop_rect(x, z, h, r=20.0):
    """Square with rounded corners as a point list with short chords (the window opening)."""
    out = []
    for cx, cz, a0 in ((1, -1, -90), (1, 1, 0), (-1, 1, 90), (-1, -1, 180)):
        out += [(x + cx * (h - r) + r * math.cos(math.radians(a0 + q)), z + cz * (h - r) + r * math.sin(math.radians(a0 + q))) for q in (0, 30, 60, 90)]
    return out


def fittings(s):
    """Lamp behind glass, air temperature probes and the floor drain."""
    fl = P_FLOOR
    x, z = SIGHT
    e = lambda q: (0, q, 0)
    out = lambda y: frame((x, y, z), (0, 1, 0))
    s.add("Sight glass sleeve", fuse(tube(212, 200, PY - JY).moved(out(JY)), tube(290, 200, 10).moved(out(PY))), mat="316L", explode=E_R)
    s.add("Sight glass", rod(200, 15).moved(out(JY)), mat="GLASS", kind="buy", explode=e(1400), note="The lamp stays outside the air stream, so no bulb can end up in the engine.")
    lamp = cut(fuse(rod(230, 90), rod(150, 60).moved(XY(90)), *[box(-2, 2, -110, 110, 90, 130).moved(Location((0, 0, 0), (0, 0, q))) for q in (0, 45, 90, 135)]), rod(190, 60).moved(XY(-1)))
    s.add("Plenum lamp", lamp, out(PY + 10), mat="A356", kind="buy", mass=6.5, explode=e(1700))
    bossy = [frame((q, PY + 12, v), (0, 1, 0)) for q, v in RTD]
    s.add("Temperature probe boss", tube(40, 10, PY + 12 - JY).moved(XY(-(PY + 12 - JY))), bossy, mat="316L", explode=E_R)
    s.add("Air temperature probe", thermowell(270), bossy, mat="316L", kind="buy", explode=e(1700), note="Two probes read the air temperature the engine controls work from.")
    dx, dy, dz = DRAIN
    od, idd = OD[2], OD[2] - 2 * WALL["10S"][2]
    cup = fuse(rev([(908, 0), (908, 72), (979, 72), (979, 90), (982, 90), (982, 70), (911, 70), (911, 0)], axis="z").moved(Location((dx, dy, 0))))
    y0 = -PY - 60.0
    run = abs(y0 - (dy - 68))
    s.add("Plenum drain sump", cut(cup, rod(od, 120).moved(frame((dx, dy - 130, dz), (0, 1, 0)))), mat="316L")
    pipe_ = cut(tube(od, idd, run + 30).moved(frame((dx, y0, dz), (0, 1, 0))), rod(140, 200).moved(Location((dx, dy, 850))))
    s.add("Plenum drain pipe", pipe_, mat="316L", explode=(0, -300, 0))
    g = [box(-68, 68, q - 2, q + 2, fl - 25, fl) for q in (-48, -24, 0, 24, 48)]
    s.add("Plenum drain grate", fuse(tube(139, 131, 22).moved(XY(fl - 22)), *[_single(q.intersect(rod(134, 60).moved(XY(fl - 50)))) for q in g]).moved(Location((dx, dy, 0))), mat="316L", explode=(0, 0, 200))
    r = OD[4] / 2
    yb = y0 - r
    body = rev([(880, 0), (880, r - 12), (892, r), (1000, r), (1012, r - 12), (1012, 0)], axis="z")
    inn = rev([(884, 0), (884, r - 16), (895, r - 4), (997, r - 4), (1008, r - 16), (1008, 0)], axis="z")
    body = cut(body, inn, rod(33.4, 30).moved(XY(870)))
    body = cut(body.moved(Location((dx, yb, 0))), rod(od, 60).moved(frame((dx, y0 - 22, dz), (0, 1, 0))))
    s.add("Drain trap body", body, mat="316L", explode=(0, -500, 0), kind="buy",
          note="A floating ball inside is sucked shut against the inlet seat while the engine runs, and drops open to let wash water out when it is only being cranked.")
    s.add("Drain trap ball", Solid.make_sphere(24, angle1=-90, angle2=90).moved(Location((dx, yb, 884 + 24.5))), mat="FKM", kind="buy", explode=(0, -500, 0), mass=0.03, tol=1.5, spec="Hollow polypropylene ball")
    s.add("Drain trap outlet", tube(33.4, 27.9, 13).moved(Location((dx, yb, 871))), mat="316L", explode=(0, -500, 0))


# ================================================================ engineering checks
ALARM = 400.0                                         # Pa across prefilter and final filter, change them here
RATED = 3400.0 / 3600                                 # m3/s through one 592 x 592 element at its rated drop
DROP = dict(coalescer=40.0, prefilter=65.0, final=160.0)      # Pa clean at rated flow
IN_BANDS = (19, 18, 17, 17, 14, 8, 3, 3, 6)           # TM 5-805-4 table C-21, intake
G_MM = 9.80665                                        # Pa per mm of water


def air(point="peak"):
    p = BASIS["points"][point]
    rho = 101325.0 * 0.998 / (287.05 * p["t"]["2"])
    return rho, p["w2"] / rho


def intake_losses(point="peak"):
    """Pressure loss of every element, Pa, in flow order. Returns (rows, speeds)."""
    rho, v_eng = air(point)
    v_all = v_eng + BASIS["generator"]["vent_m3s"]
    q = lambda v: rho * v * v / 2
    cell = v_all / 64
    k = cell / RATED
    v = {}
    v["hood gap"] = v_all / (32 * HOOD_W * PITCH * math.sqrt(0.5) * 1e-6)
    v["under hood"] = v_all / (32 * (HOOD_W - 4) * (HOOD_OUT - 15) * 1e-6)
    v["wall opening"] = v_all / (64 * (PITCH - 75) * (PITCH - 50) * 1e-6)
    v["filter face"] = cell / 0.592**2
    v["silencer face"] = v_eng / (2 * CLEAR_Y * (CLEAR_Z[1] - CLEAR_Z[0]) * 1e-6)
    hz = CLEAR_Z[1] - CLEAR_Z[0]
    vg = [v_eng / (r["n"] * r["gap"] * hz * 1e-6) for r in (ROW_A, ROW_B)]
    v["silencer gap"] = max(vg)
    v["plenum opening"] = v_eng / (TOP_W[0] * TOP_W[1] * 1e-6)
    r, x0, x1 = CAGE["r"] / 1000, CAGE["x0"] / 1000, CAGE["x1"] / 1000
    a_scr = 2 * math.pi * r * (x1 - x0 - 0.03) * 0.90 + math.pi * (r**2 - 0.25**2) * 0.88
    v["screen"] = v_eng / a_scr
    v["bellmouth throat"] = BASIS["aero"]["stages"][0]["vx"]
    d_sil = []
    for r, vv in zip((ROW_A, ROW_B), vg):                               # entry with round noses, wall friction, exit with tapered tails
        sig = r["n"] * r["gap"] / (2 * CLEAR_Y)
        half = math.degrees(math.atan((r["t"] / 2 * 0.65) / r["tail"]))
        k_out = float(np.interp(half, [7, 10, 14, 20, 31, 90], [0.30, 0.38, 0.48, 0.58, 0.68, 1.0]))       # share of the sudden widening loss left behind a tail of this half angle
        dh = 2 * r["gap"] * hz / (r["gap"] + hz)
        d_sil.append((0.1 * (1 - sig) + 0.035 * (r["x1"] - r["x0"] + r["t"] / 2 + r["tail"]) / dh + k_out * (1 - sig) ** 2) * q(vv))
    rows = [("Weather hoods, entry and two turns", 2.0 * q(v["hood gap"])), ("Bird screens", screen_loss(*SCREEN) * q(v["under hood"])),
            ("Openings in the hood wall", 1.5 * q(v["wall opening"])), ("Coalescers", DROP["coalescer"] * k), ("Prefilters", DROP["prefilter"] * k),
            ("Final filters", DROP["final"] * k), ("Turn from the clean room into the silencer", 0.3 * q(v["silencer face"])),
            ("Silencer, thick baffles", d_sil[0]), ("Silencer, thin baffles", d_sil[1]), ("Elbow with vanes", 0.20 * q(v["plenum opening"])),
            ("Straight duct and expansion joint", (0.02 * 1150 / 1394 + 0.02) * q(v["plenum opening"])), ("Plenum, round the tunnel and into the bellmouth", 0.5 * q(v["plenum opening"])),
            ("Object screen", 1.5 * screen_loss(CAGE["pitch"], CAGE["wire"]) * q(v["screen"])), ("Bellmouth wall friction", 0.005 * q(v["bellmouth throat"]) * 0.87)]
    return rows, v


def silencer_loss(f, T=288.15, rows=(ROW_A, ROW_B)):
    """Insertion loss of the intake silencer at one frequency, dB. In each row the sound is shared between the 1 + 2 gap f / c waves that fit
    across a gap, and only the share in the least attenuated wave is counted as getting through. 90 % of the length counts and 40 % of a
    filled tail. The deep roof lining adds a little at low notes."""
    c, out = math.sqrt(1.4 * 287.05 * T), 0.0
    for r in rows:
        ln, gap = (0.9 * (r["x1"] - r["x0"]) + (0.4 * r["tail"] if r["t"] > 80 else 0)) / 1000, r["gap"] / 1000
        out += ln * min(200.0, liner_mode(f, gap / 2, (r["t"] / 2 - r["skin"]) / 1000, r["sigma"], T)) + 10 * math.log10(1 + int(2 * gap * f / c))

    def adm(d):                                                             # how readily the lining takes up sound, 1 = like open air
        z, k = wool_wave(f, 15000.0)
        return (413 / (-1j * z / cmath.tan(k * d))).real
    if f < 400:
        out += min(1.5, 4.343 * (adm((SZ1 - SHELL - CLEAR_Z[1]) / 1000) - adm(0.048)) / ((CLEAR_Z[1] - CLEAR_Z[0]) / 1000) * 0.9 * sum(r["x1"] - r["x0"] for r in rows) / 1000)
    return out


def room_share(alpha, n=20000):
    """Share of the sound coming out of the silencer mouth that leaves the clean room through the filters. Rays, diffuse source and walls.
    alpha: absorption of the linings, which cover the ceiling, half of the door end wall and most of the outlet wall beside the mouth."""
    g = np.random.default_rng(1)
    lo, hi = np.array([HX0, HY0 + 1382.0, Z_FL]), np.array([HX1, HY1 - 1382.0, RIDGE - ROOM_D])
    ya, yb = max(lo[1], -CLEAR_Y), min(hi[1], CLEAR_Y)

    def lamb(k, ax, sg):
        s, v, d = g.random(k), g.random(k) * 2 * math.pi, np.empty((k, 3))
        d[:, ax], d[:, (ax + 1) % 3], d[:, (ax + 2) % 3] = sg * np.sqrt(1 - s), np.sqrt(s) * np.cos(v), np.sqrt(s) * np.sin(v)
        return d
    P, W, D, out = np.column_stack([np.full(n, hi[0] - 1e-3), g.uniform(ya, yb, n), g.uniform(CLEAR_Z[0], CLEAR_Z[1], n)]), np.ones(n), lamb(n, 0, -1.0), 0.0
    for _ in range(50):
        t = np.where(D > 0, hi - P, lo - P) / D
        ax = t.argmin(1)
        i = np.arange(len(P))
        P, up = P + D * t[i, ax][:, None], D[i, ax] > 0
        out += W[ax == 1].sum()
        keep = ax != 1
        P, W, ax, up = P[keep], W[keep], ax[keep], up[keep]
        a = np.where(ax == 2, np.where(up, alpha, 0.03), np.where(up, alpha, np.where(g.random(len(P)) < 0.46, 0.05, alpha)))
        a = np.where((ax == 0) & up & (P[:, 1] > -CLEAR_Y) & (P[:, 1] < CLEAR_Y) & (P[:, 2] < CLEAR_Z[1]), 0.9, a)      # back into the silencer
        W = W * (1 - a)
        keep = W > 1e-3
        P, W, ax, up = np.clip(P[keep], lo + 1e-4, hi - 1e-4), W[keep], ax[keep], up[keep]
        if not len(P):
            break
        D = np.empty((len(P), 3))
        for q in (0, 2):
            for u in (True, False):
                m = (ax == q) & (up == u)
                if m.any():
                    D[m] = lamb(int(m.sum()), q, -1.0 if u else 1.0)
    return out / n


def intake_sound():
    """Sound that leaves the intake and reaches the places where people can stand. Returns (losses by element, octave power of the hoods, levels in dB(A), notes)."""
    db = lambda x: 10 * math.log10(x)
    A = np.array(A_WEIGHT)
    dba = lambda lv: db(float(np.sum(10 ** ((np.asarray(lv) + A) / 10))))
    lw = 127 + 15 * math.log10(BASIS["points"]["peak"]["power"] / 1000) - np.array(IN_BANDS, float)
    al = {d: np.array([lining_alpha(f, d) for f in BANDS]) for d in (0.041, 0.05, 0.091, ROOM_D / 1000, 0.155)}
    low = np.array([0.5, 0.5, 0.5, 1, 1, 1, 1, 1, 1])                       # chambers smaller than a wave: count half
    mouth, face = TOP_W[0] * TOP_W[1] * 1e-6, 2 * CLEAR_Y * (CLEAR_Z[1] - CLEAR_Z[0]) * 1e-6
    side = (2 * (JX[1] - JX[0]) * (PZ1 - T_TOP - P_OPEN) - (P_DOOR[1] - P_DOOR[0]) * (P_DOOR[3] - P_DOOR[2])) * 1e-6
    front = (2 * JY * (PZ1 - T_TOP - P_OPEN) - math.pi * R_RING**2) * 1e-6
    lined = side * al[0.091] + front * al[0.041]
    el = np.array([1.27 * 2.38 * al[0.155], 10.8 * al[0.05], 13.8 * al[0.05]])
    room = [(a, room_share(a)) for a in (0.05, 0.3, 0.6, 0.95)]
    res = (DROP["coalescer"] + DROP["prefilter"] + DROP["final"]) / (RATED / 0.592**2) / 413              # flow resistance of the three filter stages
    loss = {"plenum lining": 10 * np.log10(1 + lined / (mouth + 0.45)) * low, "elbow": np.array(ELBOW_LOSS, float) + 10 * np.log10((face + el[0] + el[1]) / (face + el[2])) * low,
            "silencer": np.array([min(50.0, octave(silencer_loss, f)) for f in BANDS]), "clean room lining": np.array([db(room[0][1] / np.interp(a, *zip(*room))) for a in al[ROOM_D / 1000]]),
            "filters": np.full(9, 20 * math.log10(1 + res / 3))}
    hood = lw - np.minimum(sum(loss.values()), 60.0)
    # hood openings as 32 equal sources in front of a wall, with the ground as a mirror
    src = np.array([tuple((S * Location((LINES[2 * m] + HOOD_W / 2, -HOOD_OUT / 2, r + HOOD_TOP - HOOD_OUT - 60))).position) for S in SIDE for m in range(4) for r in ROWS]) / 1000

    def at(ear, screen=None):
        ear, tot = np.array(ear) / 1000, np.zeros(9)
        for mirror, k in (((1, 1, 1), 1.0), ((1, 1, -1), 0.8)):
            for p in src * mirror:
                g = np.full(9, k / (2 * math.pi * float(((p - ear) ** 2).sum())) / len(src))
                if screen and mirror[2] > 0 and (p[1] - YC / 1000) * (ear[1] - YC / 1000) > 0:               # bent round the outer, upper and lower edge of the noise screen
                    x, y, z0, z1 = (q / 1000 for q in screen)
                    f_ = (x - ear[0]) / (p[0] - ear[0])
                    mid = ear + (p - ear) * f_
                    s_ = np.zeros(9)
                    for q in ((x, y, mid[2]), (x, mid[1], z1), (x, mid[1], z0)):
                        n_ = 2 * max(0.0, math.dist(p, q) + math.dist(q, ear) - math.dist(p, ear)) * np.array(BANDS) / 340.3
                        v = np.sqrt(2 * math.pi * n_) + 1e-9
                        s_ += 10 ** (-np.minimum(20.0, 5 + 20 * np.log10(v / np.tanh(v))) / 10)
                    g = g * np.minimum(1.0, s_)
                tot += g
        return hood + 10 * np.log10(tot)
    deck = 4532.0 + 1600.0
    plat = max(dba(at((HX0 - 200, y, deck), (SCREEN_X, HY0 - 10 - SCREEN_L if sg < 0 else HY1 + 10 + SCREEN_L, *SCREEN_ZZ))) for sg, y in ((-1, -2200.0), (1, 2900.0)))
    # what comes through the walls and the fabric joint beside the plenum door
    ear = np.array([2400.0, -1700.0, 820.0 + 1600.0])
    inside = lw - 10 * np.log10((mouth + 0.45 + lined) / 4)
    up = lw - loss["plenum lining"]
    wool = lambda d: np.array([8.686 * abs(wool_wave(f, 15000.0)[1].imag) * d for f in BANDS])
    ptl, belt = np.array([plate_tl(f, P_SH / 1000) for f in BANDS]) + wool(0.091), np.array([plate_tl(f, m=10.0) for f in BANDS])
    both_ = np.array([max(plate_tl(f, m=33.6), min(45.0, plate_tl(f, m=10.0) + plate_tl(f, 0.003) + 20 * math.log10(min(f, 733) * 0.075) - 29)) for f in BANDS])      # belt and lined cover together
    near = lambda lv, s, p: lv - 6 + db(s) - db(2 * math.pi * math.dist(p, ear) ** 2 * 1e-6 + s)
    parts = [near(inside - ptl, 2.6, (1630, -PY, 2200)), near(up - db(mouth) + 3 - both_, 0.15, (1630, -JY, 3575)), near(up - db(mouth) + 3 - belt - 10, 0.69, (1630, -JY, 3575)), at(tuple(ear))]
    door = dba(10 * np.log10(sum(10 ** (p / 10) for p in parts)))
    bare = dba(10 * np.log10(sum(10 ** (p / 10) for p in (parts[0], near(up - db(mouth) + 3 - belt, 0.15, (1630, -JY, 3575)), parts[2], parts[3]))))
    levels = dict(grade=dba(at((XC, HY0 - HOOD_OUT / 2, 1700.0))), platform=plat, door=door, door_bare=bare, walkway=dba(hood) + loss["filters"][0] - db(24.0) + 3, power=dba(hood))
    return loss, hood, levels


def bar_modulus(b, t, tp):
    """Section modulus, mm3, of a flat bar b deep and t thick welded to a plate tp thick, with 40 tp of plate working with it."""
    w = 40 * tp
    a1, a2 = w * tp, b * t
    y = (a1 * tp / 2 + a2 * (tp + b / 2)) / (a1 + a2)
    i = w * tp**3 / 12 + a1 * (y - tp / 2) ** 2 + t * b**3 / 12 + a2 * (tp + b / 2 - y) ** 2
    return i / max(y, tp + b - y)


def tube_modulus(b, d, t):
    """Section modulus, mm3, of a hollow section d deep and b wide."""
    return (b * d**3 - (b - 2 * t) * (d - 2 * t) ** 3) / 6 / d


HOUSE_FEET = [(x, y) for x in (-6500.0, -2400.0) for y in GIRDER_Y]
SIL_FEET = [(x, y) for x in CRADLE_X for y in (-1150.0, 1150.0)] + ELB_FEET
ELBOW_LOSS = (0, 1, 4, 7, 7, 7, 7, 7, 7)              # lined square elbow with vanes, ASHRAE Applications handbook, dB


def checks(s):
    c = Checks("inlet")
    rho, v_eng = air()
    rows, v = intake_losses()
    vent = BASIS["generator"]["vent_m3s"]
    total = sum(r[1] for r in rows)
    filt = sum(r[1] for r in rows if r[0] in ("Prefilters", "Final filters"))
    print("  intake loss at peak flow, clean filters:")
    for n, d in rows:
        print(f"    {n:50s} {d:6.1f} Pa  {d / G_MM:5.1f} mm")
    c.add("Air per final filter element", (v_eng + vent) / 64 * 3600, 3400, "m3/h", basis=f"{v_eng:.1f} m3/s for the engine at peak plus {vent:.1f} m3/s for the generator, through 64 elements rated 3,400 m3/h", source="published")
    c.add("Speed at the final filter face", v["filter face"], 3.0, "m/s", basis="Flow over 592 x 592 mm; usual upper limit for static filter houses")
    c.add("Upward air speed under the weather hoods", v["under hood"], 4.0, "m/s", basis="Must stay below the 4.0 m/s fall speed of a 1 mm raindrop so rain is not carried in")
    c.add("Intake pressure loss, clean filters, peak flow", total / G_MM, 100, "mm water",
          basis=f"Sum of {len(rows)} elements: " + ", ".join(f"{n.lower()} {d:.0f} Pa" for n, d in rows) + ". The cycle allows 996 Pa")
    c.add("Intake pressure loss at the filter change alarm", (total - filt + ALARM) / G_MM, 100, "mm water", basis=f"Same sum with prefilter and final filter together at the {ALARM:.0f} Pa alarm")
    c.add("Speed in the silencer gaps", v["silencer gap"], 25, "m/s", basis=f"{ROW_B['n']} gaps of {ROW_B['gap']:.1f} mm in the thin row; above about 25 m/s the silencer makes noise of its own")
    c.add("Speed through the plenum opening", v["plenum opening"], 22, "m/s", basis="Clear opening 1000 x 2300 mm, peak flow")
    qp = rho * v["plenum opening"] ** 2 / 2
    c.add("Largest total pressure difference across the bellmouth mouth", qp / (BASIS["points"]["peak"]["p"]["2"] * 1000) * 100, 1.0, "% of mean",
          basis="No streamline can lose more than the speed head of the plenum opening, because everything downstream accelerates", source="assumed")
    c.add("Speed-up from plenum opening to bellmouth throat", v["bellmouth throat"] / v["plenum opening"], 5, "times", "min",
          "A strong contraction irons out uneven approach flow: differences in speed shrink with the square of this ratio")
    dt = BASIS["aero"]["rows"][0]["tip_in"] * 2
    c.add("Free depth in front of the bellmouth over throat diameter", (L.eng(L.ENGINE["bellmouth_edge"][0]) - JX[0]) / dt, 0.8, "", "min", "Lip to front lining; less than about 0.8 disturbs the inflow", source="assumed")
    # noise
    lw = 127 + 15 * math.log10(BASIS["points"]["peak"]["power"] / 1000)
    loss, hood, snd = intake_sound()
    print("  intake sound losses, dB, octaves", BANDS)
    for n, x in loss.items():
        print(f"    {n:20s} " + " ".join(f"{q:5.1f}" for q in x))
    print("    hoods, dB(A)        ", " ".join(f"{q:5.1f}" for q in hood + np.array(A_WEIGHT)), f" total {snd['power']:.1f};  grade {snd['grade']:.1f}, platform {snd['platform']:.1f}, plenum door {snd['door']:.1f} (without the joint covers {snd['door_bare']:.1f})")
    f1 = next(r for r in BASIS["aero"]["rows"] if r["name"] == "lpc-r1")["count"] * BASIS["speeds"]["lp"] / 60
    c.add("Silencer loss at the first rotor's blade tone", min(50.0, silencer_loss(f1)), 40, "dB", "min",
          f"Two rows of wool filled baffles at {f1:.0f} Hz: least attenuated wave in gap and wool (Miki wool model), 90 % of the length, capped at 50 dB")
    tot = [round(float(x), 1) for x in np.minimum(sum(loss.values()), 60.0)]
    far = far_level(lw, IN_BANDS, tot, extra=-3.0)                      # table C-23: 3 dB less beside an intake than beside an exhaust
    how = f"Source {lw:.0f} dB from 127 + 15 log MW and octave table C-21 of TM 5-805-4, less plenum lining, lined elbow, silencer, clean room lining and filters: " + ", ".join(f"{x:.0f}" for x in tot) + " dB per octave from 31.5 Hz up"
    c.add("Intake sound 120 m away", far[1], 60, "dB(A)", basis=how + "; table C-23 directivity", source="assumed")
    c.add("Intake sound at head height under the hoods", snd["grade"], 85, "dB(A)", basis=how + ". All 32 hood openings and their echo from the ground, ear 1.7 m above grade directly below the hoods", source="assumed")
    c.add("Intake sound on the filter platform, 1 m from the hoods", snd["platform"], 85, "dB(A)", basis="Same source; the lined screens at the platform end of the hoods make the sound bend round their edges (Kurze and Anderson)", source="assumed")
    c.add("Intake sound on the landing by the plenum door", snd["door"], 85, "dB(A)", basis=f"Through the plenum wall and the fabric joint, plus the hoods. Without the lined covers on the joint it would be {snd['door_bare']:.0f}", source="assumed")
    c.note(f"Inside the filter walkways it is about {snd['walkway']:.0f} dB(A) while the engine runs. Whoever changes prefilters in operation needs hearing protection, and the walkway doors need a sign.")
    # strength at the 5 kPa design suction
    a304, a36 = 170 / 1.5, 250 / 1.5
    c.add("House wall plate at 5 kPa suction", panel_stress(5, 575, 840, 4), a304, "MPa", basis="4 mm 304L, largest panel 575 x 840 clamped by its stiffeners (Roark), limit yield / 1.5")
    c.add("House floor plate, 5 kPa suction plus 2.5 kPa load", panel_stress(7.5, 700, 1005, 5), a304, "MPa", basis="5 mm 304L between joists and beams")
    c.add("End wall post at 5 kPa", 5e-3 * 600 * 2580**2 / 8 / tube_modulus(50, 75, 4), 345 / 1.5, "MPa", basis="HSS 75 x 50 x 4, 2.58 m span, 600 mm of wall each, simply supported")
    c.add("Roof rib at 5 kPa", 5e-3 * PITCH * 3114**2 / 10 / tube_modulus(50, 100, 4), 345 / 1.5, "MPa", basis="HSS 100 x 50 x 4, 3.1 m between the filter walls, continuous")
    c.add("Final stage mullion when the implosion doors open", 1.5e-3 * PITCH * 1270**2 / 8 / tube_modulus(50, 50, 4), 205 / 1.5, "MPa", basis="HSS 50 x 50 x 4 in 304L, half height span to the waler, 1.5 kPa across the filters")
    c.add("Silencer casing plate at 5 kPa", panel_stress(5, 400, 2500, SHELL), a36, "MPa", basis="5 mm A36, rings every 400 mm")
    c.add("Silencer casing ring at 5 kPa", 5e-3 * 400 * 2500**2 / 12 / bar_modulus(60, 8, SHELL), a36, "MPa", basis="60 x 8 bar with the plate, corners stiff")
    c.add("Elbow back stiffener at 5 kPa", 5e-3 * 550 * 2500**2 / 10 / bar_modulus(100, 10, SHELL), a36, "MPa", basis="100 x 10 bar with the plate, every 550 mm")
    c.add("Plenum shell plate at 5 kPa", panel_stress(5, 400, 2500, P_SH), a36, "MPa", basis="6 mm A36, stiffeners every 400 mm")
    # openings and drains
    vi = (v_eng + vent) / (2 * IMPL[0] * IMPL[1] * 1e-6)
    c.add("Suction with every filter blocked and both implosion doors open", 1.8 * rho * vi**2 / 2 / 1000, 5.0, "kPa", basis=f"Full air flow through two {IMPL[0]:.0f} x {IMPL[1]:.0f} mm doors at {vi:.0f} m/s, loss 1.8 speed heads")
    up = sum(r[1] for r in rows[:4]) + ALARM
    c.add("Water seal of the clean room drain", 150, 1.5 * up / G_MM, "mm water", "min", f"1.5 times the {up / G_MM:.0f} mm of suction there at the filter alarm")
    w_all = 62.0 + vent * 1.32
    t3 = BASIS["points"]["cold"]["t"]["3"] - 273.15
    c.add("Compressor air used for anti-icing", w_all * 1.006 * 5 / (1.05 * t3) / 62.0 * 100, 2.0, "% of engine air", basis=f"Warms {w_all:.0f} kg/s by 5 K near freezing with air at {t3:.0f} C", source="assumed")
    side, lng = 5.5 + 1.7, 3.0
    c.add("Movement at the intake expansion joint, sideways", side, 13, "mm", basis="5.5 mm sway of the support steel in a 50 m/s wind and 1.7 mm steel growth over 40 K; published rating of layered fabric joints with 150 mm of free belt", source="published")
    c.add("Movement at the intake expansion joint, both ways together", side / 13 + lng / 25, 1.0, "of rating", basis=f"{side:.1f} mm of 13 mm sideways plus {lng:.0f} mm settlement of 25 mm lengthwise", source="published")
    # lifting and hold down
    mh = mass_split(s, lambda p: ("left" if p[1] < YC else "right") if p[0] < HX1 else "silencer" if p[0] < EX0 else "elbow" if p[2] > Z_JT else "plenum")
    area = (JX[1] + LINE - HX1) * (SZ1 - SZ0) * 1e-6
    push = 0.613 * 2.01 * (6.0 / 274.3) ** (2 / 9.5) * 0.9 * 50.0**2 * 0.85 * 1.4 * area / 1000
    c.add("Silencer and elbow against sliding sideways in wind", 0.2 * (0.9 * (mh["silencer"][0] + mh["elbow"][0]) * 9.81e-3 + 8 * 25.0) / push, 1.5, "", "min",
          f"{push:.0f} kN from a 50 m/s gust (ASCE 7, exposure C) against friction 0.2 under the dead weight and eight M16 beam clamps, 25 kN each on the flanges")
    half, duct = max(mh["left"][0], mh["right"][0]), max(mh[k][0] for k in ("silencer", "elbow", "plenum"))
    d, b, tf, tw = W8[:4]
    zb = (b * d**3 - (b - tw) * (d - 2 * tf) ** 3) / 6 / d
    c.add("Lifting lug of a house half", lug_shear(half, 0.36 * LUG_H[0], LUG_H[3], LUG_H[2]), 345 / (3 * math.sqrt(3)), "MPa", basis=f"{half / 1000:.1f} t on two of four lugs with 1.5 for snatching, shear beside the eye; limit yield / (3 x 1.73), ASME BTH-1")
    c.add("Main beam of a house half while it hangs", half * 9.81 * 1.5 * (HX1 - HX0) / 8 / zb, 345 / 1.5, "MPa", basis=f"Floor hung from the two end walls {(HX1 - HX0) / 1000:.1f} m apart, all of the {half / 1000:.1f} t taken by the one W8x24, 1.5 for snatching")
    c.add("Lifting lugs of silencer, elbow and plenum", lug_shear(duct, 0.36 * LUG_D[0], LUG_D[3], LUG_D[2]), 250 / (3 * math.sqrt(3)), "MPa", basis=f"Heaviest piece {duct / 1000:.1f} t, same method")
    # weights and reactions
    reg = lambda p: "house" if p[0] < -1100 else "silencer" if p[2] > 3575 else "plenum"
    ms = mass_split(s, reg)
    for k, pts in (("house", HOUSE_FEET), ("silencer", SIL_FEET), ("plenum", P_FEET)):
        m, g = ms[k]
        r = reactions(m, g, pts)
        print(f"  {k}: {m:.0f} kg, CG {np.round(g).tolist()}, reactions kN " + ", ".join(f"({x:.0f},{y:.0f}) {q:.1f}" for (x, y), q in zip(pts, r)))
        c.note(f"Support loads, {dict(house='filter house', silencer='silencer and elbow', plenum='plenum')[k]}: {m / 1000:.1f} t; "
               + ", ".join(f"X {x:.0f} Y {y:.0f}: {q:.0f} kN" for (x, y), q in zip(pts, r)) + {"house": ". Steel top at Z 4350.", "silencer": ". Silencer beams on steel at Z 4350, elbow seat bars on shelves at Z 4146.", "plenum": ". On the baseplate stools at Z 880."}[k])
    m, g = ms["house"]
    wind = 1.30 * 5.2 * 2.9
    c.add("Filter house against tipping in wind", m * 9.81e-3 * min(abs(g[1] - y) for y in GIRDER_Y) / 1000 / (wind * 1.45), 1.5, "", "min", f"{wind:.0f} kN from a 51 m/s gust (ASCE 7, exposure C) at mid height, dead weight only")
    m, g = ms["plenum"]
    c.add("Plenum weight over the lift from suction at the trip point", m * 9.81e-3 / (2.5 * TOP_W[0] * TOP_W[1] * 1e-6), 1.5, "", "min", "The soft joint lets 2.5 kPa of suction lift the plenum toward its opening")
    m, g = ms["silencer"]
    c.add("Smallest load on a silencer support", float(min(reactions(m, g, SIL_FEET))), 1.0, "kN", "min", "Silencer and elbow on six points taken as equal springs; every support must stay pressed down")
    c.note("Coalescer and prefilter pressure drops (40 and 65 Pa) are typical catalogue values. The filter supplier must confirm them with the 160 Pa of the final filter.")
    c.note("The plenum loss (half a speed head) and the inflow to the bellmouth should be confirmed by a flow model or scale test before the plenum is built.")
    c.note("Intake and stack sound limits are usual package figures. The site's own limit has to be put in their place.")
    c.save()


# ================================================================ build
def hide_with_covers(s, names, tags):
    """Parts and hardware that are fixed only to hidden covers disappear with them, so nothing is left hanging in the air."""
    for i in s.items.values():
        if not i.cover and (i.name.startswith(names) or i.pn.rsplit("-", 1)[-1] in tags):
            i.cover = i.dirty = True


def build():
    s = Sub("inlet", "IN")
    s.say("Setting out the filter house: a steel floor frame that stands 4.3 m up on columns.")
    house_base(s)
    s.say("Fitting 64 final filters in two walls, each with a prefilter and a water catcher ahead of it.")
    house_sides(s)
    house_ends(s)
    s.say("Closing the filter house with its roof, doors, lights and hot air pipes against ice.")
    house_roof(s)
    house_services(s)
    s.say("Lining the clean room with wool filled trays, so less of the compressor noise reaches the hoods.")
    room_lining(s)
    noise_screens(s)
    s.say("Adding the floor opening that sends 12 m3 of filtered air a second down to the generator.")
    floor_collar(s)
    s.say("Hanging two rows of sound absorbing baffles in the intake silencer: four deep ones for low notes, 26 thin ones for the whine of the blades.")
    silencer(s)
    s.say("Turning the air down with nine curved vanes in the elbow.")
    elbow(s)
    expansion_joint(s)
    joint_covers(s)
    s.say("Building the inlet plenum around the engine's mouth, lined in stainless steel.")
    plenum(s)
    s.say("Fitting the tunnel for the drive shaft, the screen that stops loose objects, and the washing nozzles.")
    plenum_inside(s)
    hide_with_covers(s, ("Silencer flange", "Silencer stiffening ring", "Elbow flange, silencer end", "Elbow seat bar", "Elbow back", "Elbow side stiffener", "Elbow top stiffener", "Lifting", "Entry nose",
                         "Baffle support rail", "Roof ", "Ridge cap", "Bulkhead light", "Bird screen", "Implosion door", "Sound cover", "Plenum door", "Plenum front wall stiffener", "Plenum side wall stiffener",
                         "Sight glass", "Plenum lamp", "Temperature probe boss", "Air temperature probe"), ("SA", "SB", "SL", "HT", "JC"))
    checks(s)
    s.close()


if __name__ == "__main__":
    build()

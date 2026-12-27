"""Cold half of the engine: gas path lines and every turned outline, as (x, radius) points in engine-local millimetres.

One dictionary, `outlines()`, holds the half section of each turned part. The 3D module revolves them, and the drawing tool
paints them, so the picture used to check the section and the solids can never disagree.

An outline is a list of corners. A corner is (x, r). ("s", [(x, r), ...]) runs a smooth curve through the points, starting at the
previous corner. ("a", (xm, rm), (x, r)) is a circular arc through a middle point.
"""
from __future__ import annotations

import math

import numpy as np

from .. import layout as L

R = L.row
E = L.ENGINE


def f3(v):
    return round(float(v), 3)


# ================================================================ smooth walls: tangent arcs and straight cones
class Path:
    """Curve in the (x, r) half plane made of lines and tangent arcs, able to give parallel curves at any offset.
    Arcs, unlike splines, turn into exact torus surfaces: easy to machine and light to draw."""

    def __init__(self, pieces):
        self.p = pieces

    @classmethod
    def draw(cls, start, heading, *moves):
        """moves: ("l", length) or ("t", radius, angle); a positive angle turns left. Heading in degrees from +x."""
        q, t, out = np.array(start, float), math.radians(heading), []
        for m in moves:
            if m[0] == "l":
                e = q + m[1] * np.array([math.cos(t), math.sin(t)])
                out.append(("l", q, e, t))
            else:
                k = math.copysign(m[1], m[2])
                t1 = t + math.radians(m[2])
                c = q + k * np.array([-math.sin(t), math.cos(t)])
                e = c + k * np.array([math.sin(t1), -math.cos(t1)])
                out.append(("a", c, k, t, t1))
                t = t1
            q = e
        return cls(out)

    @classmethod
    def sweep(cls, p0, a0, p1, a1, slope, ratio):
        """Two arcs joined by a straight cone at the given slope (degrees), from p0 heading a0 to p1 heading a1. ratio: second radius over first."""
        t0, t1, f = map(math.radians, (a0, a1, slope))
        s0, s1 = math.copysign(1, f - t0), math.copysign(1, t1 - f)
        A = [[s0 * (math.sin(f) - math.sin(t0)) + ratio * s1 * (math.sin(t1) - math.sin(f)), math.cos(f)],
             [s0 * (math.cos(t0) - math.cos(f)) + ratio * s1 * (math.cos(f) - math.cos(t1)), math.sin(f)]]
        r, l = np.linalg.solve(A, np.subtract(p1, p0))
        return cls.draw(p0, a0, ("t", r, slope - a0), ("l", l), ("t", r * ratio, a1 - slope))

    def at(self, k, u, d=0.0):
        """Point at fraction u of piece k, moved d to the left (outward for a wall drawn aft)."""
        q = self.p[k]
        if q[0] == "l":
            return q[1] + (q[2] - q[1]) * u + d * np.array([-math.sin(q[3]), math.cos(q[3])])
        t = q[3] + (q[4] - q[3]) * u
        return q[1] + (q[2] - d) * np.array([math.sin(t), -math.cos(t)])

    def _u(self, k, x, d):
        lo, hi = 0.0, 1.0
        for _ in range(48):
            m = (lo + hi) / 2
            lo, hi = (m, hi) if self.at(k, m, d)[0] < x else (lo, m)
        return (lo + hi) / 2

    def r(self, x, d=0.0):
        """Radius at x (for curves that always run aft)."""
        n = len(self.p) - 1
        for k in range(n + 1):
            if x <= self.at(k, 1, d)[0] or k == n:
                return float(self.at(k, self._u(k, x, d), d)[1])

    def run(self, d=0.0, x0=None, x1=None, back=False):
        """Outline segments along the curve moved by d, optionally only between x0 and x1, forward or back."""
        out = []
        for k, q in enumerate(self.p):
            xa, xb = self.at(k, 0, d)[0], self.at(k, 1, d)[0]
            if (x0 is not None and xb <= x0 + 1e-6) or (x1 is not None and xa >= x1 - 1e-6):
                continue
            ua = self._u(k, x0, d) if x0 is not None and xa < x0 else 0.0
            ub = self._u(k, x1, d) if x1 is not None and xb > x1 else 1.0
            if ub - ua > 1e-6:
                out.append((k, q[0], ua, ub))
        pt = lambda k, u: tuple(f3(v) for v in self.at(k, u, d))
        if back:
            out = [(k, t, ub, ua) for k, t, ua, ub in reversed(out)]
        seg = [pt(out[0][0], out[0][2])]
        for k, t, ua, ub in out:
            seg.append(("a", pt(k, (ua + ub) / 2), pt(k, ub)) if t == "a" else pt(k, ub))
        return seg

    def strip(self, t, step=30.0):
        """Sheet of thickness t centred on the curve, arcs broken into flats of about step degrees."""
        us = [(k, u) for k, q in enumerate(self.p) for u in (np.linspace(0, 1, max(1, round(abs(math.degrees(q[4] - q[3])) / step)) + 1) if q[0] == "a" else (0.0, 1.0))]
        side = lambda d, seq: [tuple(f3(v) for v in self.at(k, u, d)) for k, u in seq]
        out = side(t / 2, us) + side(-t / 2, us[::-1])
        return [q for i, q in enumerate(out) if math.dist(q, out[i - 1]) > 1e-3]


# ================================================================ gas path
# Gooseneck. The outer wall is shaped so that the passage area, measured square to the flow and after taking off the struts, runs
# evenly from the booster exit to the core inlet (see checks).
GN0, GN1 = f3(R["lpc-s5"].x_te), f3(R["hpc-igv"].x_le)
GH = Path.sweep((GN0, R["lpc-s5"].hub_out), -2.0, (GN1, R["hpc-igv"].hub_in), 1.15, -41.0, 1.0)
GT = Path.sweep((GN0, R["lpc-s5"].tip_out), -4.5, (GN1, R["hpc-igv"].tip_in), -4.0, -33.0, 0.15)


def _line(mods, inner):
    pts = []
    for r in L.ROWS:
        if r.module in mods:
            pts += [(f3(r.x_le), f3(r.hub_in if inner else r.tip_in)), (f3(r.x_te), f3(r.hub_out if inner else r.tip_out))]
    return pts


HUB = _line(("lpc",), True) + _line(("hpc",), True)
TIP = _line(("lpc",), False) + _line(("hpc",), False)
_hx, _hr = np.array(HUB).T
_tx, _tr = np.array(TIP).T


def H(x):
    """Radius of the inner wall of the gas path."""
    return f3(GH.r(x) if GN0 < x < GN1 else np.interp(x, _hx, _hr))


def T(x):
    """Radius of the outer wall of the gas path."""
    return f3(GT.r(x) if GN0 < x < GN1 else np.interp(x, _tx, _tr))


def follow(fn, x0, x1, dr=0.0):
    """Corners along a wall from x0 to x1 (either direction), moved out by dr."""
    xs = _hx if fn is H else _tx
    lo, hi = min(x0, x1), max(x0, x1)
    mid = [x for x in xs if lo + 0.6 < x < hi - 0.6]
    out = [x0] + sorted(mid, reverse=x1 < x0) + [x1]
    return [(f3(x), f3(fn(x) + dr)) for x in out]


def teeth(xs, base, tip, w=2.4, t=0.5):
    """Labyrinth teeth on an outside diameter, for increasing x."""
    out = []
    for x in xs:
        out += [(f3(x - w / 2), base), (f3(x - t / 2), tip), (f3(x + t / 2), tip), (f3(x + w / 2), base)]
    return out


def mid(name):
    r = R[name]
    return f3(r.x_le + r.axial / 2)


# ================================================================ row construction data
# LPC stators: gas path extent of the outer platform (a, b) and inner platform (c, d)
LPS = {1: dict(o=(145.6, 192.4), i=(144.5, 193.6)), 2: dict(o=(247.8, 290.8), i=(247.0, 291.8)), 3: dict(o=(343.2, 385.2), i=(342.4, 386.0)),
       4: dict(o=(434.6, 474.8), i=(434.0, 475.4)), 5: dict(o=(522.2, 563.4), i=(521.6, 563.4))}
RAIL = 4.0
for _k, _d in LPS.items():
    a, b = _d["o"]
    _d["r1"] = f3(T(a) + 3.5)
    _d["r2"] = f3(_d["r1"] + 4.5)
    c, d = _d["i"]
    _d["rp"] = f3(min(H(c), H(d)) - 3.5)
    _d["ring"] = f3(_d["rp"] - 11)          # bore of the inner shroud ring
    _d["comb"] = f3(_d["rp"] - 14.5)        # honeycomb running diameter
    _d["tip"] = f3(_d["comb"] - 0.4)        # labyrinth tooth tip
    _d["arm"] = f3(_d["tip"] - 4.6)         # rotor drum outside
    _d["xm"] = f3((c + d) / 2)
# LPC rotors with circumferential dovetails
LPR = {3: dict(p=(297.0, 337.6)), 4: dict(p=(391.0, 429.2)), 5: dict(p=(480.2, 517.4))}
for _k, _d in LPR.items():
    a, b = _d["p"]
    _d["rb"] = f3(min(H(a), H(b), H((a + b) / 2)) - 3.5)
    _d["xm"] = f3((a + b) / 2)

# HPC rotors: platform extents. Stages 1 to 3 have axial dovetails, 4 to 9 sit in turned grooves
HPR = {1: (969.6, 1009.6), 2: (1055.4, 1088.6), 3: (1124.6, 1153.0), 4: (1182.4, 1206.0), 5: (1231.2, 1249.6), 6: (1271.8, 1288.0), 7: (1307.4, 1321.8),
       8: (1339.4, 1351.8), 9: (1368.0, 1379.2)}
# axial dovetails: blade root length, disc rim radius, neck width, lobe width, neck, lobe top, lobe bottom, root bottom, slot bottom
DOVE = {1: dict(x=(970.6, 1008.6), rim=171.0, wn=11.0, wb=17.6, r=(169.0, 164.4, 160.6, 158.6), slot=158.0),
        2: dict(x=(1056.4, 1087.6), rim=191.0, wn=9.6, wb=15.0, r=(189.2, 185.4, 182.0, 180.4), slot=179.9),
        3: dict(x=(1125.6, 1152.0), rim=207.6, wn=8.0, wb=12.8, r=(206.0, 202.7, 199.6, 198.3), slot=197.8)}
# turned grooves: neck width, lobe width, total depth
GROOVE = {4: (8.0, 13.0, 11.0), 5: (7.0, 11.4, 9.6), 6: (6.2, 10.2, 8.8), 7: (5.6, 9.2, 8.0), 8: (5.0, 8.2, 7.2), 9: (4.6, 7.4, 6.6)}
# fixed HPC stators: outer platform (a, b), outer rails (c, d), inner platform (e, f)
HPS = {4: dict(o=(1207.4, 1229.6), t=(1205.8, 1231.2), i=(1207.8, 1229.4)), 5: dict(o=(1251.2, 1269.2), t=(1249.8, 1270.8), i=(1251.4, 1270.2)),
       6: dict(o=(1289.4, 1306.2), t=(1288.0, 1307.6), i=(1289.6, 1306.0)), 7: dict(o=(1323.0, 1338.4), t=(1321.8, 1339.6), i=(1323.2, 1338.2)),
       8: dict(o=(1353.4, 1366.6), t=(1352.2, 1367.8), i=(1353.4, 1366.6)), 9: dict(o=(1381.0, 1395.0), t=(1379.8, 1396.4), i=(1380.8, 1395.6))}
for _k, _d in HPS.items():
    a, b = _d["o"]
    _d["r1"] = f3(T(a) + (2.4 if _k < 9 else 2.0))
    _d["r2"] = f3(_d["r1"] + 2.4)
    c, d = _d["i"]
    _d["rp"] = f3(min(H(c), H(d)) - 2.0)
    _d["ring"] = f3(_d["rp"] - 5.6)
    _d["comb"] = f3(_d["rp"] - 8.1)
    _d["tip"] = f3(_d["comb"] - 0.35)
    _d["arm"] = f3(_d["tip"] - 3.4)
    _d["xm"] = f3((c + d) / 2)
HPG = {k: dict(rb=f3(min(H(HPR[k][0]), H(HPR[k][1])) - 2.2), xm=mid(f"hpc-r{k}")) for k in range(4, 10)}
# variable vanes: spindle x, outer button dia and depth, spindle dia, boss top radius, lever length, thread, inner button dia, inner pin dia
VSV = {0: dict(x=mid("hpc-igv"), btn=44.0, dep=6.0, sp=14.0, top=326.0, lev=40.0, th=10, ib=30.0, pin=11.0),
       1: dict(x=mid("hpc-s1"), btn=27.0, dep=5.0, sp=11.0, top=318.0, lev=38.0, th=8, ib=20.0, pin=9.0),
       2: dict(x=mid("hpc-s2"), btn=21.6, dep=4.5, sp=10.0, top=311.0, lev=35.0, th=8, ib=16.0, pin=8.0),
       3: dict(x=mid("hpc-s3"), btn=17.6, dep=4.0, sp=8.0, top=305.0, lev=32.0, th=6, ib=13.0, pin=7.0)}
# inner shrouds of the variable rows: extent, honeycomb running radius
VSH = {0: dict(x=(896.0, 960.0), bot=166.0, comb=163.0), 1: dict(x=(1018.4, 1049.0), bot=177.4, comb=174.6), 2: dict(x=(1095.4, 1118.6), bot=194.6, comb=192.0),
       3: dict(x=(1158.4, 1179.0), bot=209.0, comb=206.4)}


# ================================================================ outlines
def groove(xm, rb, neck, lobe, depth, play=0.0):
    """Turned dovetail groove in a rim whose outside radius is rb, left to right. play shrinks it into the matching blade foot:
    the 45 degree pressure flanks stay where they are and touch, every other face gets the clearance."""
    n, w = neck / 2 - play, lobe / 2 - play
    top = rb - 0.18 * depth
    bot = rb - depth + (0.35 if play else 0.0)
    q = 1.0 if lobe > 12 else 0.6
    return [(f3(x), f3(r)) for x, r in [(xm - n, rb), (xm - n, top + play), (xm - w, top - (lobe - neck) / 2 + play), (xm - w, bot + q), (xm - w + q, bot),
                                        (xm + w - q, bot), (xm + w, bot + q), (xm + w, top - (lobe - neck) / 2 + play), (xm + n, top + play), (xm + n, rb)]]


def band(fn, x0, x1, t):
    """Ring that follows a gas path wall, thickness t (outward when positive)."""
    return follow(fn, x0, x1) + follow(fn, x1, x0, t)


BELL_X, LIP = -8.0, E["bellmouth_edge"]
CONE_X0, CONE_R0 = E["inner_cone_front"]
CONE_X1 = -8.0


CONE = Path.sweep((CONE_X0, CONE_R0), 0.0, (CONE_X1, R["lpc-igv"].hub_in), 0.6, 22.0, 1.0)
cone_r = CONE.r                                  # outside of the inlet inner cone, from the coupling tunnel to the first row
BELL = Path.draw((BELL_X, R["lpc-igv"].tip_in), 180, ("t", BELL_X - LIP[0], -90.0), ("l", 757 - R["lpc-igv"].tip_in - (BELL_X - LIP[0])))


def inlet(P):
    P["bellmouth"] = BELL.run() + [(-250, 757), (-250, 743)] + BELL_BACK.run(back=True) + [(-20, 522), (-8, 522)]
    seal = Path.draw((-248, 742), 90, ("l", 9), ("t", 6, -90), ("l", 0.5), ("t", 18, 180), ("l", 20.5), ("t", 6, -90), ("l", 23))
    P["inlet_seal"] = seal.strip(4.0)
    P["seal_ring_bell"] = [(-246, 743), (-241, 743), (-241, 751), (-246, 751)]
    P["seal_ring_wall"] = [(-266, 803), (-261, 803), (-261, 826), (-266, 826)]
    # inlet guide vane ring
    P["igv_case"] = [(-8, 489.5), (83.2, 489.5), (83.2, T(83)), (90, T(90)), (90, 522), (78, 522), (78, 499.5), (4, 499.5), (4, 522), (-8, 522)]
    P["igv_vane_o"] = follow(T, -7.8, 83) + [(83, 489.5), (-7.8, 489.5)]
    P["igv_vane_i"] = follow(H, -7.8, 84) + [(84, 346.5), (-7.8, 346.5)]
    P["igv_inner"] = [(-34, 344)] + CONE.run(-5.0, -34, -8) + [(-8, 346.45), (86, 346.45), (86, 339.5), (59, 339.5), (57, 337), (-14, 337), (-20, 343)]
    P["igv_comb"] = [(60, 336), (85, 336), (85, 339.5), (60, 339.5)]
    # inner cone
    P["cone"] = CONE.run() + CONE.run(-5.0, back=True)
    P["cone_nose"] = [(-447, 211), (-447, 215.5), (-441.5, 215.5), (-441.5, 222.0), (-447, 222.0)] + CONE.run(-5.0, -447, -422) + [(-422, 219), (-434, 211)]
    P["cone_face_seal"] = [(-450, 217), (-448, 215.5), (-441.5, 215.5), (-441.5, 222), (-448, 222), (-450, 220.5)]
    P["cone_strip"] = CONE.run(-5.0, -418, -36) + CONE.run(-13.0, -418, -36, back=True)


BELL_BACK = Path.draw((-20, 490.0), 180, ("t", 228.0, -84.0))


RUB = {1: (91.6, 137.4), 2: (199.0, 241.2), 3: (297.2, 336.6), 4: (391.4, 428.2), 5: (481.0, 515.8)}          # LPC abradable lands
RUBH = {1: (971.6, 1007.4), 2: (1057.6, 1087.0), 3: (1126.8, 1151.4), 4: (1184.2, 1204.2), 5: (1232.8, 1248.2), 6: (1273.3, 1286.6), 7: (1308.9, 1320.5),
        8: (1340.7, 1351.0), 9: (1369.0, 1378.6)}


def slot(a, b, c, d, r1, r2, fn):
    """Tee slot for vane platforms: open between a and b on the gas path, undercut from c to d between radii r1 and r2."""
    return [(a, fn(a)), (a, r1), (c, r1), (c, r2), (d, r2), (d, r1), (b, r1), (b, fn(b))]


def foot(e, f, xm, rp, n, w, h1, h2, fn, play=0.0):
    """Inner platform of a vane with its tee foot. (e, f) platform, n and w neck and foot half widths, h1 and h2 their depths."""
    n, w = n - play, w - play
    return follow(fn, e, f) + [(f, rp), (xm + n, rp), (xm + n, rp - h1), (xm + w, rp - h1), (xm + w, rp - h2 + play), (xm - w, rp - h2 + play),
                               (xm - w, rp - h1), (xm - n, rp - h1), (xm - n, rp), (e, rp)]


def shroud(e, f, xm, rp, ring, n, w, h1, h2):
    """Inner shroud ring that the feet slide into."""
    return [(e, rp), (xm - n, rp), (xm - n, rp - h1), (xm - w, rp - h1), (xm - w, rp - h2), (xm + w, rp - h2), (xm + w, rp - h1), (xm + n, rp - h1),
            (xm + n, rp), (f, rp), (f, ring), (e, ring)]


def lpc_static(P):
    inner = [(90, T(90))]
    for k in range(1, 6):
        a, b = RUB[k]
        d = LPS[k]
        inner += [(a, T(a))] + follow(T, a, b, 4.0) + [(b, T(b))]
        sl = slot(*d["o"], d["o"][0] - RAIL, d["o"][1] + RAIL, d["r1"], d["r2"], T)
        inner += sl if k < 5 else sl[:4] + [(568, d["r2"])]                         # the last slot is open at the joint and closed by the frame
        P[f"lpc_rub{k}"] = band(T, a + 0.05, b - 0.05, 3.95)
        c = d["o"]
        P[f"lpc_so{k}"] = [(c[0] + 0.1, T(c[0])), *follow(T, c[0] + 0.1, c[1] - 0.1)[1:-1], (c[1] - 0.1, T(c[1])), (c[1] - 0.1, d["r1"]), (c[1] + RAIL - 0.2, d["r1"]),
                           (c[1] + RAIL - 0.2, d["r2"] - 0.1), (c[0] - RAIL + 0.2, d["r2"] - 0.1), (c[0] - RAIL + 0.2, d["r1"]), (c[0] + 0.1, d["r1"])]
        e, f = d["i"]
        P[f"lpc_si{k}"] = foot(e, f, d["xm"], d["rp"], 7.0, 11.0, 3.5, 7.0, H, 0.1)
        P[f"lpc_sh{k}"] = shroud(e + 1.5, f - 1.5, d["xm"], d["rp"], d["ring"], 7.0, 11.0, 3.5, 7.0)
        P[f"lpc_hc{k}"] = [(e + 3, d["comb"]), (f - 3, d["comb"]), (f - 3, d["ring"]), (e + 3, d["ring"])]
    P["lpc_case"] = inner + [(568, 492), (556, 492), (556, f3(T(556) + 19)), (102, f3(T(102) + 19)), (102, 522), (90, 522)]


def lpc_rotor(P):
    a1, t1 = LPS[1]["arm"], LPS[1]["tip"]
    a2, t2 = LPS[2]["arm"], LPS[2]["tip"]
    P["blisk1"] = follow(H, 88.6, 139.4) + [(139.4, 353), (145, a1)] + teeth([152, 160], a1, t1) + [
        (173, a1), (173, 306), (165.5, 306), (165.5, 331), (161, 335.5), (147, 335.5), (136, 348.5), (122, 353), (115, 346), (115, 303), (121, 297), (121, 285), (103, 285),
        (103, 297), (109, 303), (109, 326.5), (62, 326.5), (62, 331)] + teeth([66.5, 73.5, 80.5], 331, 335.6) + [(102, 331), (109, 338), (109, 346), (102, 351), (88.6, 352)]
    P["blisk2"] = follow(H, 196.6, 242.4) + [(242.4, 362), (249, a2)] + teeth([254.5, 260.5], a2, t2) + [
        (270, a2), (270, 308), (262.5, 308), (262.5, 339.5), (258, 344), (249, 344), (239.5, 358), (227, 362), (221, 355), (221, 308), (227, 302), (227, 290), (209, 290),
        (209, 302), (215, 308), (215, 355), (209, 360), (201.5, 357), (193.5, 335.5), (186, 335.5), (180.5, 330), (180.5, 306), (173, 306), (173, a1)] + teeth([179, 186.5], a1, t1) + [
        (191, a1), (196.6, 353)]
    # hub cone between the drum joint and the stub shaft flange
    d = np.array([404 - 275, 152 - 303.0])
    d /= np.hypot(*d)
    n = np.array([-d[1], d[0]])
    c0, c1 = np.array([275, 303.0]), np.array([404, 152.0])
    at = lambda q, x: f3(q[1] + (x - q[0]) * d[1] / d[0])
    af, fr = c0 + 4 * n, c0 - 4 * n
    P["lpc_hub"] = [(270, a2), (280, a2), (280, at(af, 280)), (408, at(af, 408)), (416, 148), (416, 103), (402, 103), (402, at(fr, 402)), (270, at(fr, 270))]
    s3, s4, s5 = LPS[3], LPS[4], LPS[5]
    r3, r4, r5 = LPR[3], LPR[4], LPR[5]
    g = lambda k: groove(LPR[k]["xm"], LPR[k]["rb"], 12, 21, 14)
    P["booster_drum"] = [(280, a2)] + teeth([285], a2, t2) + [(294, a2), (297.8, 354), (297.8, r3["rb"])] + g(3) + [(336.8, r3["rb"]), (336.8, 361), (341, s3["arm"])] \
        + teeth([350, 359, 368, 377], s3["arm"], s3["tip"]) + [(387.4, s3["arm"]), (391.8, 361), (391.8, r4["rb"])] + g(4) + [(428.4, r4["rb"]), (428.4, 362), (432.6, s4["arm"])] \
        + teeth([441, 450, 459, 468], s4["arm"], s4["tip"]) + [(476.6, s4["arm"]), (481, 361), (481, r5["rb"])] + g(5) + [(516.6, r5["rb"]), (516.6, 360), (520.6, s5["arm"])] \
        + teeth([529, 537, 545], s5["arm"], s5["tip"]) + [(550, s5["arm"]), (550, 347.6), (520.5, 347.6), (513, 351), (485, 351), (478, 350.4), (431.5, 350.4), (425, 352.4), (395.4, 352.4),
                                                         (389, 349.4), (341, 349.4), (334, 350), (301, 350), (294, 344.8), (287.5, 339), (287.5, 310), (280, 310)]
    for k in (3, 4, 5):
        d_ = LPR[k]
        a, b = d_["p"]
        P[f"lpc_foot{k}"] = follow(H, a, b) + [(b, d_["rb"])] + groove(d_["xm"], d_["rb"], 12, 21, 14, 0.12)[::-1] + [(a, d_["rb"])]


STUB_END = 735.0


def lp_shaft(P):
    P["stub"] = [(-160, 165), (-132, 165), (-132, 110), (-129, 103), (-122, 98), (380, 98), (386, 104), (386, 146), (402, 146), (402, 103), (546, 103), (546, 100), (626.5, 100),
                 (626.5, 98.5), (642.5, 98.5), (645, 95), (658, 76), (672.8, 76), (672.8, 70), (697.4, 70), (697.4, 69), (STUB_END, 69), (STUB_END, 60), (STUB_END - 2, 58),
                 (652, 58), (650, 54.6), (642, 54.6), (642, 62), (-146, 62), (-146, 76), (-154, 76), (-154, 90), (-160, 90)]
    P["stub_plug"] = [(-154, 0), (-154, 75.8), (-146, 75.8), (-146, 61.9), (-141, 61.9), (-141, 59), (-137.4, 59), (-137.4, 61.9), (-134, 61.9), (-134, 54), (-147, 48), (-147, 0)]
    P["stub_oring"] = [(-140.8, 59), (-137.6, 59), (-137.6, 62), (-140.8, 62)]
    P["vent_seal"] = [(416, 113), (421.5, 113), (421.5, 138), (451, 219.5), (464, 221.6), (464, 225.4)] + teeth([460, 453, 446, 440], 225.4, 229.6)[::-1] + [
        (437, 225.4), (437, 221.6), (445, 219.5), (416, 141.5)]
    P["lp_nut1"] = [(628, 98.5), (642.5, 98.5), (642.5, 108), (638, 114), (628, 114)]
    P["oil_separator"] = [(642.5, 100.5), (642.5, 113.5), (662, 113.5), (662, 77.5), (659.5, 77.5), (659.5, 110), (646, 110), (646, 100.5)]
    P["lp_nut1_lock"] = [(626.5, 100), (628, 100), (628, 114), (626.5, 114)]
    P["lp_nut2"] = [(698.6, 69), (706.4, 69), (706.4, 77.5), (698.6, 77.5)]
    P["lp_nut2_lock"] = [(697.4, 70), (698.6, 70), (698.6, 77.5), (697.4, 77.5)]
    P["lp_coupling_nut"] = [(616, 52.5), (642, 52.5), (642, 61.0), (620, 61.0), (616, 59.5)]


# ---------------------------------------------------------------- bearings: outline builder
def ball_rings(xc, w, rc, d, r_in, r_out, sh_i, sh_o):
    """Split inner ring halves and outer ring of a thrust ball bearing. Groove radius 0.52 of the ball."""
    g = 0.52 * d
    ci, co = rc + g - d / 2 + 0.02, rc - g + d / 2 - 0.02         # groove centres, so the ball touches the bottom with a hair of clearance
    xi = f3(math.sqrt(g**2 - (ci - sh_i) ** 2))
    xo = f3(math.sqrt(g**2 - (co - sh_o) ** 2))
    a = math.radians(40)
    h = w / 2
    q = 1.2
    left = [(xc - h, r_in), (xc, r_in), (xc, f3(ci - g)), ("a", (f3(xc - g * math.sin(a)), f3(ci - g * math.cos(a))), (xc - xi, sh_i)), (xc - h + q, sh_i), (xc - h, sh_i - q)]
    right = [(xc + h, r_in), (xc, r_in), (xc, f3(ci - g)), ("a", (f3(xc + g * math.sin(a)), f3(ci - g * math.cos(a))), (xc + xi, sh_i)), (xc + h - q, sh_i), (xc + h, sh_i - q)]
    outer = [(xc - h, sh_o + q), (xc - h + q, sh_o), (xc - xo, sh_o), ("a", (xc, f3(co + g)), (xc + xo, sh_o)), (xc + h - q, sh_o), (xc + h, sh_o + q), (xc + h, r_out - q),
             (xc + h - q, r_out), (xc - h + q, r_out), (xc - h, r_out - q)]
    return left, right, outer


BRG = dict(
    no1=dict(x=E["brg1"], w=50.0, pcd=262.0, d=31.75, n=24, bore=200.0, od=325.0, shi=123.6, sho=138.4, cage=(125.0, 137.2), cw=46.0),
    no2=dict(x=685.1, w=24.6, pcd=172.0, d=14.0, l=15.0, n=28, bore=140.0, od=206.0, lip=82.2, cage=(83.4, 90.4), cw=22.0),
    no3b=dict(x=E["brg3"], w=30.0, pcd=201.0, d=22.225, n=22, bore=155.0, od=248.0, shi=95.0, sho=106.0, cage=(96.2, 104.8), cw=28.0),
    no3r=dict(x=862.0, w=20.0, pcd=191.0, d=14.0, l=14.0, n=28, bore=155.0, od=228.0, lip=91.6, cage=(92.6, 98.6), cw=18.4))


def bearings(P):
    for k in ("no1", "no3b"):
        b = BRG[k]
        P[k + "_ir1"], P[k + "_ir2"], P[k + "_or"] = ball_rings(b["x"], b["w"], b["pcd"] / 2, b["d"], b["bore"] / 2, b["od"] / 2, b["shi"], b["sho"])
        x, h = b["x"], b["cw"] / 2
        P[k + "_cage"] = [(x - h, b["cage"][0]), (x + h, b["cage"][0]), (x + h, b["cage"][1]), (x - h, b["cage"][1])]
    for k in ("no2", "no3r"):
        b = BRG[k]
        x, h, rr, l = b["x"], b["w"] / 2, (b["pcd"] - b["d"]) / 2 - 0.01, b["l"] / 2 + 0.1
        ro = (b["pcd"] + b["d"]) / 2 + 0.03
        P[k + "_ir"] = [(x - h, b["bore"] / 2), (x + h, b["bore"] / 2), (x + h, b["lip"]), (x + l, b["lip"]), (x + l, rr), (x - l, rr), (x - l, b["lip"]), (x - h, b["lip"])]
        q = b["od"] / 2
        P[k + "_or"] = [(x - h, ro), (x + h, ro), (x + h, q), (x - h, q)]
        if k == "no2":                                             # grooves for the two damper piston rings
            g = q - 2.8
            P[k + "_or"] = [(x - h, ro), (x + h, ro), (x + h, q), (x + h - 2, q), (x + h - 2, g), (x + h - 4.05, g), (x + h - 4.05, q), (x - h + 4.05, q), (x - h + 4.05, g), (x - h + 2, g), (x - h + 2, q),
                            (x - h, q)]
            P["no2_piston_ring"] = [(f3(x - h + 2.02), f3(g + 0.3)), (f3(x - h + 4.02), f3(g + 0.3)), (f3(x - h + 4.02), f3(q + 0.1)), (f3(x - h + 2.02), f3(q + 0.1))]
        h = b["cw"] / 2
        P[k + "_cage"] = [(x - h, b["cage"][0]), (x + h, b["cage"][0]), (x + h, b["cage"][1]), (x - h, b["cage"][1])]


def sump(P):
    """Front bearing chamber: covers, supports, carbon seals."""
    P["runner_f"] = [(546, 100), (546, 109), (549, 113), (567, 113), (567, 107.5), (570, 107.5), (571.5, 116), (573, 116), (573, 109), (575, 107), (575, 100)]
    P["carbon_f1"] = [(552.2, 113.03), (557.6, 113.03), (557.6, 121), (552.2, 121)]
    P["carbon_f2"] = [(559.6, 113.03), (565.0, 113.03), (565.0, 121), (559.6, 121)]
    P["carbon_f_housing"] = [(549, 114), (552, 114), (552, 123), (565.2, 123), (565.2, 121.8), (567.2, 121.8), (567.2, 130), (565, 132), (565, 152), (559, 152), (559, 128),
                             (549, 128)]
    P["carbon_f_spacer"] = [(557.7, 114), (559.5, 114), (559.5, 122.9), (557.7, 122.9)]
    P["carbon_f_ring"] = [(565.2, 114), (567.2, 114), (567.2, 121.7), (565.2, 121.7)]
    P["front_cover"] = [(562, 294), (568, 294), (568, 268), (561.5, 256), (559, 236), (559, 137), (554, 137), (554, 233.4), (438, 233.4), (438, 238), (553, 238), (556.5, 257),
                        (562, 270)]
    P["vent_comb"] = [(438.5, 230), (463.5, 230), (463.5, 233.4), (438.5, 233.4)]
    b = BRG["no1"]
    ro = b["od"] / 2
    P["no1_spring_cage"] = [(563, 155.5), (575, 155.5), (575, ro), (625, ro), (625, 163.4), (632, 163.4), (632, 168.5), (572, 168.5), (572, 172.5), (666, 172.5), (666, 230),
                            (668, 238), (668, 264), (660, 264), (660, 180), (563, 180)]
    P["no1_damper"] = [(574, 168.65), (574, 171.6), (654, 171.6), (654, 172.5), (666, 172.5), (666, 168.65)]
    P["no1_ring_nut"] = [(625, 153), (631.5, 153), (631.5, 163.4), (625, 163.4)]
    P["no2_support"] = [(668, 264), (676, 264), (676, 236), (697.4, 118), (703.5, 111), (703.5, 103.1), (699.8, 103.1), (699.8, 105), (697.6, 105), (697.6, 103.1), (672.8, 103.1),
                        (672.8, 97.5), (668.4, 97.5), (668.4, 110), (690.2, 114.5), (668, 233)]
    P["no2_snap"] = [(697.6, 99), (699.8, 99), (699.8, 105), (697.6, 105)]
    # inlet gearbox ring and aft seal support
    P["igb_ring"] = [(810.5, 118), (810.5, 134), (836, 134), (850, 148), (854, 151.5), (854, 172.5), (862, 172.5), (862, 148), (867, 148), (867, 126), (875.4, 126), (875.4, 114), (873.6, 114), (873.6, 116), (872, 116), (872, 114), (852, 114),
                     (852, 109), (845, 109), (845, 124), (815, 124), (815, 118)]
    P["no3r_snap"] = [(872, 109.5), (873.6, 109.5), (873.6, 116), (872, 116)]
    P["aft_seal_support"] = [(874, 172), (880, 172), (880, 136), (892, 113), (912, 104), (931, 96), (931, 88), (909.4, 88), (906, 97), (880, 97), (880, 88.8), (877.4, 88.8), (877.4, 104),
                             (882, 112), (874.6, 132), (874, 140)]
    P["carbon_a1"] = [(880.1, 88.03), (885.3, 88.03), (885.3, 95), (880.1, 95)]
    P["carbon_a2"] = [(888.0, 88.03), (893.2, 88.03), (893.2, 95), (888.0, 95)]
    P["carbon_a_spacer"] = [(885.5, 89), (887.8, 89), (887.8, 96.9), (885.5, 96.9)]
    P["carbon_a_ring"] = [(893.4, 89), (895.4, 89), (895.4, 96.9), (893.4, 96.9)]
    P["hp_lab_land"] = [(909.6, 84.6), (930.4, 84.6), (930.4, 88), (909.6, 88)]


DOOR = (614.4, 661.6)                            # bleed door, between the struts


def frame(P):
    P["frame_hub"] = GH.run(0, 568, 890) + [(890, 173), (874, 172), (874, 148), (862, 148), (862, 176.4)] + GH.run(-6.5, 752, 857, back=True) + [
        (705, 266), (688, 266), (688, 240), (676, 240), (676, 266), (568, 266)]
    c = GH.run(-6.5, 576, 720)
    P["frame_hub_core"] = [(584, 272), (584, 293), (576, 301)] + c + [(720, 272)]
    t = lambda x, d=0.0: f3(GT.r(x, d))
    P["frame_outer"] = [(568, t(568)), (568, 492), (580, 492), (580, t(580, 6))] + GT.run(6.0, 582, 877) + [(883, 306), (883, 352), (895, 352), (895, t(895))] \
        + GT.run(0, 568, 895, back=True)[1:]
    P["strut_keep"] = GH.run(-7.5, 652, 868) + [(868, t(868, 6))] + GT.run(6.0, 850.5, 868, back=True)[1:] + [(856, 552), (652, 552)]
    P["strut_keep6"] = [(652, 265), (705, 265)] + GH.run(-7.5, 752, 868) + [(868, t(868, 6))] + GT.run(6.0, 850.5, 868, back=True)[1:] + [(856, 552), (652, 552)]
    P["vbv_door"] = GT.run(0.0, *DOOR) + GT.run(5.0, *DOOR, back=True)
    P["frame_ring"] = [(594, t(594, 6)), (609, 560), (862, 560), (856.5, t(856.5, 6)), (850.5, t(850.5, 6)), (856, 552), (614.5, 552), (600, t(600, 6))]
    P["frame_rib1"] = [(725, 553), (727, 520), (733, 520), (735, 553)]
    P["frame_rib2"] = [(785, 553), (787, 520), (793, 520), (795, 553)]


# ---------------------------------------------------------------- high pressure rotor
WEB = {4: dict(w=7.6, bore=77.0, cob=23.0, ch=33.0), 5: dict(w=7.0, bore=77.0, cob=22.0, ch=33.0), 6: dict(w=6.4, bore=77.0, cob=20.4, ch=32.0),
       7: dict(w=6.2, bore=77.0, cob=19.0, ch=32.0), 8: dict(w=6.0, bore=77.0, cob=17.6, ch=32.0), 9: dict(w=7.6, bore=77.0, cob=22.4, ch=34.0)}
BOLT3 = 164.0                     # radius of the main joint at the stage 3 disc


def web_under(xm, w, bore, cob, ch, right, left, f=3.2):
    """Underside of a disc, right to left: web, bore cob, web. right and left are the radii where the web meets the drum on each side."""
    a, c = w / 2, cob / 2
    s = (c - a) * 0.9
    return [(xm + a + f, right), (xm + a, right - f), (xm + a, bore + ch + s), (xm + c, bore + ch), (xm + c, bore + 1), (xm + c - 1, bore), (xm - c + 1, bore), (xm - c, bore + 1),
            (xm - c, bore + ch), (xm - a, bore + ch + s), (xm - a, left - f), (xm - a - f, left)]


def hp_rotor(P):
    P["gearshaft"] = [(797.5, 70.6), (797.9, 73.3), (808.1, 90.6), (812.2, 88.4), (815, 86), (815, 77.5), (898, 77.5), (898, 76.6), (908, 76.6), (908, 70), (817, 70), (817, 66.5),
                      (812, 66.5), (812, 70.6)]
    P["hp_nut_brg"] = [(899.2, 76.6), (907.4, 76.6), (907.4, 87), (899.2, 87)]
    P["hp_nut_lock"] = [(898, 77.5), (899.2, 77.5), (899.2, 87), (898, 87)]
    P["hp_spacer"] = [(845, 77.5), (852, 77.5), (852, 86), (845, 86)]
    P["runner_a"] = [(872, 77.5), (898, 77.5), (898, 86), (896, 88), (879, 88), (876, 86), (872, 84)]
    P["hp_coupling_nut"] = [(803.5, 62.6), (836, 62.6), (836, 66), (812, 66), (812, 70.2), (803.5, 70.2)]
    P["front_shaft"] = [(818, 66), (818, 69.4), (819, 70), (908, 70), (908, 76.5), (910, 79)] + teeth([914, 920, 926], 79, 84.25) + [(931, 79), (958, 80.5), (985, 83.6), (1012, 88.8), (1040, 97), (1066, 109), (1087, 123.5), (1102, 140),
                        (1109.5, 151.5), (1115, 153.6), (1115, 178), (1123, 178), (1123, 147), (1118, 147), (1115, 145), (1107, 134), (1091, 116.5), (1069, 101.5), (1042, 89.4), (1013, 81.6), (985, 76.6), (957, 73.4),
                        (930, 70), (916, 62.6), (838, 62.6), (838, 66)]
    # stage 1 and 2 spool. Slots are cut in 3D
    s1, s2 = VSH[1], VSH[2]
    t0, t1, t2 = f3(VSH[0]["comb"] - 0.35), f3(s1["comb"] - 0.35), f3(s2["comb"] - 0.35)
    a0, a1, a2 = f3(t0 - 4), f3(t1 - 4), f3(t2 - 4)
    P["spool12"] = [(934, a0)] + teeth([938, 945, 952, 958], a0, t0) + [
        (965.8, a0), (965.8, 158), (967.8, 158), (967.8, 153.6), (970.6, 153.6), (970.6, 171), (1008.6, 171), (1008.6, 153.6), (1011.4, 153.6), (1011.4, 158), (1013.4, 158),
        (1013.4, 154.5), (1023, a1)] + teeth([1027, 1033.5, 1040], a1, t1) + [
        (1047.5, a1), (1050.5, 175.4), (1051.6, 175.4), (1051.6, 179.9), (1053.6, 179.9), (1053.6, 175.5), (1056.4, 175.5), (1056.4, 191), (1087.6, 191), (1087.6, 175.5), (1090.4, 175.5),
        (1090.4, 179.9), (1092.4, 179.9), (1092.4, 176.5), (1100, a2)] + teeth([1103, 1109, 1115], a2, t2) + [
        (1131, a2), (1131, 150), (1123, 150), (1123, 178), (1121, f3(a2 - 5)), (1101, f3(a2 - 5)), (1090, 171.5), (1084, 170),
        (1079.4, 164), (1079.4, 158), (1088, 150), (1088, 130), (1052.6, 130), (1052.6, 148), (1065.2, 158), (1065.2, 164), (1060, 170), (1049.6, 170), (1045, f3(a1 - 4.6)),
        (1024, f3(a1 - 4.6)), (1013, 149), (1004, 147), (995.4, 139), (995.4, 125), (1007, 117), (1007, 98), (972, 98), (972, 117), (983.8, 125), (983.8, 139), (977, 147),
        (965, f3(a0 - 4.6)), (934, f3(a0 - 4.6))]
    a3 = f3(VSH[3]["comb"] - 0.35 - 4)
    P["disc3"] = [(1125.6, 207.6), (1152, 207.6), (1152, 193.6), (1154.8, 193.6), (1154.8, 197.8), (1156.8, 197.8), (1156.8, 189.4), (1150, 187.6), (1147, 184), (1147, 148), (1143.6, 144),
                  (1143.6, 104), (1154, 95), (1154, 76), (1153, 75), (1125, 75), (1124, 76), (1124, 95), (1134.4, 104), (1134.4, 144), (1131, 148), (1131, a2), (1120.8, f3(a2 + 1.4)),
                  (1120.8, 197.8), (1122.8, 197.8), (1122.8, 193.6), (1125.6, 193.6)]
    t3 = f3(VSH[3]["comb"] - 0.35)
    top = [(1147, 183.6), (1152.4, 185), (1158.4, 188), (1163.4, a3)] + teeth([1166.5, 1172], a3, t3) + [(1178, a3), (1183.6, 209)]
    under = []
    for k in range(4, 10):
        a, b = HPR[k]
        g = HPG[k]
        n, w, d = GROOVE[k]
        rb, xm = g["rb"], g["xm"]
        if k > 4:
            top.append((f3(a + 0.8), f3(rb - 4.5)))
        top += [(f3(a + 0.8), rb)] + groove(xm, rb, n, w, d) + [(f3(b - 0.8), rb), (f3(b - 0.8), f3(rb - 4.5))]
        if k < 9:
            s = HPS[k]
            x0, x1 = s["i"]
            m = 3 if k < 6 else 2
            xs = [f3(q) for q in np.linspace(x0 + 4.2, x1 - 4.2, m)]
            top += [(f3(b + 1.4), s["arm"])] + teeth(xs, s["arm"], s["tip"], 1.9, 0.4) + [(f3(HPR[k + 1][0] - 0.6), s["arm"])]
        v = WEB[k]
        rim = f3(rb - d - 4.6)
        prev = 1e3 if k == 4 else f3(HPS[k - 1]["arm"] - 4.0)
        seg = [(f3(q), f3(r)) for q, r in web_under(xm, v["w"], v["bore"], v["cob"], v["ch"], rim, min(rim, prev))]
        if rim < prev < 1e3:
            seg.append((f3(a + 0.6), prev))
        if k < 9:
            sh = f3(HPS[k]["arm"] - 4.0)
            seg = [(f3(b - 0.6), sh)] + (seg if rim < sh else [(f3(xm + v["w"] / 2 + 3.2), sh), (f3(xm + v["w"] / 2), f3(sh - 3.2))] + seg[2:])
        else:
            seg = [(f3(xm + v["w"] / 2), 223.0)] + seg[2:]
        under = seg + under
    # tail cone and aft flange; the bolt heads sit in front of the flange
    tail = [(1381, 239), (1392.4, 214), (1394, 208), (1400, 208), (1400, 183), (1388, 183), (1388, 207), (1386, 212), (1379.6, 226)]
    head = [(1180.4, f3(a3 - 4.4)), (1164.4, f3(a3 - 4.6)), (1160, 184), (1155, 178), (1155, 150), (1147, 150)]
    P["drum"] = top + tail + under + head
    for k in range(4, 10):
        a, b = HPR[k]
        g = HPG[k]
        P[f"hpc_foot{k}"] = follow(H, a, b) + [(b, g["rb"])] + groove(g["xm"], g["rb"], *GROOVE[k], 0.08)[::-1] + [(a, g["rb"])]
    for k in (1, 2, 3):
        d = DOVE[k]
        x0, x1 = d["x"]
        s = d["slot"]
        P[f"ret{k}f"] = [(f3(x0 - 2.7), f3(s - 4.2)), (f3(x0 - 0.1), f3(s - 4.2)), (f3(x0 - 0.1), f3(d["rim"] - 1)), (f3(x0 - 2.7), f3(d["rim"] - 1))]
        P[f"ret{k}a"] = [(f3(x1 + 0.1), f3(s - 4.2)), (f3(x1 + 2.7), f3(s - 4.2)), (f3(x1 + 2.7), f3(d["rim"] - 1)), (f3(x1 + 0.1), f3(d["rim"] - 1))]


# ---------------------------------------------------------------- high pressure compressor case
def hpc_static(P):
    inner = [(895, T(895))]
    for k in range(1, 6):
        a, b = RUBH[k]
        inner += [(a, T(a))] + follow(T, a, b, 3.0) + [(b, T(b))]
        if k >= 4:
            d = HPS[k]
            inner += slot(*d["o"], *d["t"], d["r1"], d["r2"], T)
    band_ = {k: VSV[k]["top"] for k in range(4)}
    P["hpc_case_f"] = inner + [(1273.1, T(1273.1)), (1273.1, 286.4), (1284, 286.4), (1284, 290.6), (1250.5, 290.6), (1266, 338), (1390, 338), (1390, 372), (1380, 372), (1380, 344),
                               (1261, 344), (1243.5, 290), (1182, 286), (1180, band_[3]), (1156.6, band_[3]), (1154.6, 287.6), (1122, 289), (1120, band_[2]), (1095.2, band_[2]),
                               (1093.2, 291), (1049, 294), (1047, band_[1]), (1020, band_[1]), (1018, 297), (944, 300), (942, band_[0]), (912.4, band_[0]), (910.4, 306), (907, 308),
                               (907, 352), (895, 352)]
    inner = [(1273.3, f3(T(1273.3) + 3))]
    for k in range(6, 10):
        a, b = RUBH[k]
        inner += ([(a, T(a))] if k > 6 else []) + follow(T, a, b, 3.0)[(0 if k > 6 else 1):] + [(b, T(b))]
        d = HPS[k]
        inner += slot(*d["o"], *d["t"], d["r1"], d["r2"], T)
    P["hpc_case_r"] = inner + [(1400, T(1400)), (1400, 372), (1390, 372), (1390, 298), (1384, 288), (1292, 287.4), (1284.3, 286.3), (1273.3, 286.3)]
    for k in range(1, 10):
        P[f"hpc_rub{k}"] = band(T, RUBH[k][0] + 0.05, RUBH[k][1] - 0.05, 2.95)
    for k in range(4, 10):
        d = HPS[k]
        (a, b), (c, e), (i, j) = d["o"], d["t"], d["i"]
        P[f"hpc_so{k}"] = [(a + 0.06, T(a)), *follow(T, a + 0.06, b - 0.06)[1:-1], (b - 0.06, T(b)), (b - 0.06, d["r1"]), (e - 0.1, d["r1"]), (e - 0.1, f3(d["r2"] - 0.06)), (c + 0.1, f3(d["r2"] - 0.06)),
                           (c + 0.1, d["r1"]), (a + 0.06, d["r1"])]
        P[f"hpc_si{k}"] = foot(i, j, d["xm"], d["rp"], 2.4, 4.2, 1.6, 3.4, H, 0.05)
        P[f"hpc_sh{k}"] = shroud(i + 0.5, j - 0.5, d["xm"], d["rp"], d["ring"], 2.4, 4.2, 1.6, 3.4)
        if k < 9:
            P[f"hpc_hc{k}"] = [(i + 1, d["comb"]), (j - 1, d["comb"]), (j - 1, d["ring"]), (i + 1, d["ring"])]
    for k in range(4):
        d = VSH[k]
        (a, b), x = d["x"], VSV[k]["x"]
        P[f"vsh{k}f"] = follow(H, a, x) + [(x, d["bot"]), (a, d["bot"])]
        P[f"vsh{k}a"] = follow(H, x, b) + [(b, d["bot"]), (x, d["bot"])]
        P[f"vhc{k}"] = [(a + 1.0, d["comb"]), (b - 1.0, d["comb"]), (b - 1.0, d["bot"] - 0.03), (a + 1.0, d["bot"] - 0.03)]


def outlines():
    P = {}
    for fn in (inlet, lpc_static, lpc_rotor, lp_shaft, bearings, sump, frame, hp_rotor, hpc_static):
        fn(P)
    return P


def flat(o, n=16):
    """Outline as plain corners, arcs and curves sampled (for the drawing and for area sums)."""
    out = []
    for q in o:
        if q[0] == "s":
            out += [tuple(p) for p in q[1]]
        elif q[0] == "a":
            a, m, b = np.array(out[-1]), np.array(q[1]), np.array(q[2])
            M = 2 * np.array([m - a, b - a])
            c = np.linalg.solve(M, np.array([m @ m - a @ a, b @ b - a @ a]))
            r = np.linalg.norm(a - c)
            t0, tm, t1 = (math.atan2(*(p - c)[::-1]) for p in (a, m, b))
            u = lambda t, ref: ref + (t - ref + math.pi) % (2 * math.pi) - math.pi
            tm, t1_ = u(tm, t0), None
            t1_ = u(t1, tm)
            for t in np.linspace(t0, t1_, n)[1:]:
                out.append((c[0] + r * math.cos(t), c[1] + r * math.sin(t)))
        else:
            out.append((float(q[0]), float(q[1])))
    return out

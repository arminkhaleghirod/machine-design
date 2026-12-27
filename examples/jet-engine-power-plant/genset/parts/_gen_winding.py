"""Stator winding of the generator: bar shapes, transposed strands, the 96 slot connection and the numbers taken from them.

Local frame: generator axis along X through the origin, angles from +Y toward +Z (the way the rotor turns).
`e` is the axial distance out from a core end face, `m` the length along the end winding surface, `s` the length along the bar.
Both layers lean toward each other: outside the core the top layer runs toward +angle, the bottom layer toward -angle.
"""
from __future__ import annotations

import hashlib
import inspect
import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from build123d import Compound, Edge, Face, Shell, Solid, Vector, Wire
from scipy.optimize import brentq

from .. import live
from ..kit import memo

SLOTS, POLES, THROW = 96, 4, 20
PITCH = 360.0 / SLOTS                                       # degrees
X_N, X_D = -4525.0, -2725.0                                 # core ends: exciter end (connections), drive end
CORE = X_D - X_N

# ---------------------------------------------------------------- slot, radii from the axis
BAR_W, BAR_H, BAR_C = 18.4, 50.0, 2.5                       # over the insulation; corner break
R_BOT, R_TOP = 732.0, 668.0                                 # bar centres: 2 bottom filler, 50, 14 separator, 50, 5 ripple and filler, 10 wedge, 3 lip
# ---------------------------------------------------------------- strands: 2 columns of 17, 4.75 x 1.90 bare, 2.20 pitch insulated
N_ST, ST_W, ST_H, ST_P, ST_C = 34, 4.75, 1.90, 2.20, 2.70
CAV_W, CAV_H, CAV_H_ARM = 10.6, 42.0, 39.6                  # inside of the insulation wall, slot part and arms
# ---------------------------------------------------------------- end arms
ALPHA = math.radians(20.0)                                  # cone half angle
M_BEND, R_BEND, R_FLARE = 52.0, 55.0, 150.0
M_FLARE = {"top": 65.0, "bot": 45.0}
M_END_TOP, L_STRAIGHT, L_BARE = 500.0, 60.0, 45.0
SWEEP = {+1: 10.0, -1: 9.5}                                 # slots swept by each layer: drive end, exciter end


def meridian(m, r0, mf):
    """Distance out, radius and slope of the end winding surface at surface length m."""
    if m <= mf:
        return m, r0, 0.0
    p = (m - mf) / R_FLARE
    if p <= ALPHA:
        return mf + R_FLARE * math.sin(p), r0 + R_FLARE * (1 - math.cos(p)), p
    d = m - mf - R_FLARE * ALPHA
    return (mf + R_FLARE * math.sin(ALPHA) + d * math.cos(ALPHA), r0 + R_FLARE * (1 - math.cos(ALPHA)) + d * math.sin(ALPHA), ALPHA)


@dataclass(frozen=True)
class Arm:
    """One end arm: straight out of the slot, bend, involute at constant spacing, bend, straight end."""
    layer: str
    side: int                                               # +1 drive end, -1 exciter end

    @property
    def r0(self):
        return R_TOP if self.layer == "top" else R_BOT

    @property
    def hand(self):
        return 1 if self.layer == "top" else -1

    @property
    def mf(self):
        return M_FLARE[self.layer]

    @property
    def m_end(self):
        if self.layer == "top":
            return M_END_TOP
        et, rt, _ = meridian(M_END_TOP, R_TOP, M_FLARE["top"])      # end squarely behind the top bar, along the surface normal
        ca, sa = math.cos(ALPHA), math.sin(ALPHA)
        return brentq(lambda m: (meridian(m, R_BOT, self.mf)[0] - et) * ca + (meridian(m, R_BOT, self.mf)[1] - rt) * sa, 200, 700)

    def _walk(self, k, ds=0.5):
        m, th, chi, s, phase = M_BEND, 0.0, 0.0, M_BEND, 0
        out = [(0.0, 0.0, 0.0, 0.0), (s, m, th, chi)]
        while s < 3000:
            inv = math.acos(min(1.0, k / meridian(m, self.r0, self.mf)[1]))
            if phase == 0:
                nxt = chi + ds / R_BEND
                if nxt >= inv:
                    phase, nxt = 1, inv
            elif phase == 1:
                nxt = inv
                if m + R_BEND * math.sin(chi) >= self.m_end - L_STRAIGHT:
                    phase, nxt = 2, chi - ds / R_BEND
            else:
                nxt = chi - ds / R_BEND
            if phase == 2 and nxt <= 0:
                f = chi * R_BEND
                r = meridian(m, self.r0, self.mf)[1]
                m, th, s = m + f * math.cos(chi / 2), th + f * math.sin(chi / 2) / r, s + f
                out.append((s, m, th, 0.0))
                break
            c = (chi + nxt) / 2
            dm = ds * math.cos(c)
            th += ds * math.sin(c) / meridian(m + dm / 2, self.r0, self.mf)[1]
            m, chi, s = m + dm, nxt, s + ds
            out.append((s, m, th, chi))
        out.append((s + L_STRAIGHT, m + L_STRAIGHT, th, 0.0))
        return np.array(out)

    @lru_cache(maxsize=None)
    def table(self):
        sweep = math.radians(SWEEP[self.side] * PITCH)
        k = brentq(lambda q: self._walk(q)[-1][2] - sweep, 250, 640, xtol=1e-4)
        return self._walk(k), k

    @property
    def spacing(self):
        """Distance between neighbouring bar centre lines on the involute, mm."""
        return self.table()[1] * 2 * math.pi / SLOTS

    @property
    def length(self):
        return float(self.table()[0][-1][0])

    def at(self, s):
        """Position and directions at length s for a bar in the slot at angle 0: point, along, across, out."""
        t = self.table()[0]
        m, th, chi = (float(np.interp(s, t[:, 0], t[:, i])) for i in (1, 2, 3))
        e, r, ph = meridian(m, self.r0, self.mf)
        th, chi = th * self.hand, chi * self.hand
        ex = np.array([float(self.side), 0, 0])
        er, et = np.array([0, math.cos(th), math.sin(th)]), np.array([0, -math.sin(th), math.cos(th)])
        tm, n = math.cos(ph) * ex + math.sin(ph) * er, -math.sin(ph) * ex + math.cos(ph) * er
        p = np.array([X_D if self.side > 0 else X_N, 0, 0]) + e * ex + r * er
        return p, math.cos(chi) * tm + math.sin(chi) * et, -math.sin(chi) * tm + math.cos(chi) * et, n


def _quad(p, w, n, half_w, lo, hi, c=0.0):
    """Section outline across a bar: a rectangle with broken corners."""
    v = lambda a, b: Vector(*(p + w * a + n * b))
    a = half_w
    if c:
        pts = [v(-a + c, lo), v(a - c, lo), v(a, lo + c), v(a, hi - c), v(a - c, hi), v(-a + c, hi), v(-a, hi - c), v(-a, lo + c)]
    else:
        pts = [v(-a, lo), v(a, lo), v(a, hi), v(-a, hi)]
    return Wire([Edge.make_line(pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))])


def _sleeve(sections, ruled=False):
    """Side faces running through a list of outlines."""
    return list(Shell.make_loft(sections, ruled).faces())


def _arm_sleeve(arm, end, outline):
    """Side faces along an arm. outline(s, point, across, out) gives the section at length s. Returns the faces and the last outline.

    The straight lengths at both ends are flat faces and only the bent part between them is fitted, so the bar ends stay true. The
    fit occasionally ripples for an unlucky spacing of sections, so a few spacings are tried and the calmest is kept."""
    def at(q):
        p, _, w, n = arm.at(q)
        return outline(q, p, w, n)
    s0, s1 = min(arm.mf, M_BEND), arm.length - L_STRAIGHT
    best = None
    for step in (16, 14, 18, 12, 20, 10, 22):
        faces = _sleeve([at(float(q)) for q in np.linspace(s0, s1, round((s1 - s0) / step) + 1)])
        size = sum(len(live.mesh(f, 1.5, 0.32)[2]) for f in faces)
        if best is None or size < best[0]:
            best = (size, faces)
        if size < 90 * len(faces):
            break
    last = at(end)
    return _sleeve([at(0.0), at(32.0), at(s0)], True) + best[1] + _sleeve([at(s1), last], True), last


def _slot_outline(x, r0, make):
    return make(np.array([X_N + x, r0, 0.0]), np.array([0, 0, 1.0]), np.array([0, 1.0, 0]))


def _close(faces):
    return Solid(Shell(faces))


@memo
def bar_insulation(layer, *key):
    """Ground wall of one bar, hollow, with both end arms. It stops short of the brazed ends."""
    arms = [Arm(layer, -1), Arm(layer, 1)]
    faces, ends = [], []
    for hollow in (False, True):
        def outline(q, p, w, n):
            if not hollow:
                return _quad(p, w, n, BAR_W / 2, -BAR_H / 2, BAR_H / 2, BAR_C)
            f = min(1.0, q / 32.0)
            h = (CAV_H + (CAV_H_ARM - CAV_H) * f) / 2
            return _quad(p, w, n, CAV_W / 2 + 0.2 * f, -h, h)
        got = [_arm_sleeve(a, a.length - L_BARE, outline) for a in arms]
        mid = [_slot_outline(x, arms[0].r0, lambda p, w, n: outline(0.0, p, w, n)) for x in (0.0, CORE)]
        faces += got[0][0] + got[1][0] + _sleeve(mid, True)
        ends.append([g[1] for g in got])
    return _close(faces + [Face(o, [i]) for o, i in zip(*ends)])


def strand_track(k):
    """Roebel path of strand k through the slot: list of (x from the exciter end, column -1..1, level 0..17).

    The strands climb one column and come down the other, one full turn in the core length. At the top and bottom edge each
    strand crosses over in turn. Levels are strand heights; 17 strands per column plus one empty place."""
    f0, dx = 0.85, CORE / N_ST

    def place(u):
        v = u % N_ST
        for lo, sgn in ((17.0, 1), (0.0, -1)):              # top crossing A to B, bottom crossing B to A
            q = v - lo
            if 0 <= q < 0.75:
                base = 17.0 if sgn > 0 else 0.0
                if q <= 0.45:
                    return (-1 + 2 * q / 0.45) * sgn, base + sgn * q
                return float(sgn), base + sgn * (0.45 + (q - 0.45) / 0.30 * (-0.75 - 0.45))
        return (-1.0, v) if v < 17 else (1.0, N_ST - v)
    u0 = k + f0
    marks = {0.0, float(N_ST)}
    for base in range(0, 2 * N_ST + 1, 17):
        for q in (0.0, 0.45, 0.75):
            if 0 < base + q - u0 < N_ST:
                marks.add(base + q - u0)
    return [(m * dx, *place(u0 + m - (1e-9 if m == N_ST else 0))) for m in sorted(marks)]


def _strand(p, w, n, c, lv):
    """Section of one strand at column c (-1..1) and level lv."""
    return _quad(p + w * (c * ST_C) + n * ((lv - 8.5) * ST_P), w, n, ST_W / 2, -ST_H / 2, ST_H / 2)


@memo
def strands(*key):
    """The 34 strands of a bar inside the core, each its own solid on its transposed path. Local X along the slot, Y outward."""
    out = []
    for k in range(N_ST):
        ws = [_strand(np.array([x, 0.0, 0.0]), np.array([0, 0, 1.0]), np.array([0, 1.0, 0]), c, lv) for x, c, lv in strand_track(k)]
        out.append(Solid.make_loft(ws, True))
    return Compound(children=out)


@memo
def arm_copper(layer, *key):
    """Copper of a bar's two end arms. The strands lie side by side here without crossing, so each column of 17 is drawn as one solid."""
    out, tracks = [], [strand_track(k)[0] for k in range(N_ST)]
    for a in (Arm(layer, -1), Arm(layer, 1)):
        for c in (-1.0, 1.0):
            lv = [t[2] for t in tracks if t[1] == c]
            lo, hi = (min(lv) - 8.5) * ST_P - ST_H / 2, (max(lv) - 8.5) * ST_P + ST_H / 2
            f, last = _arm_sleeve(a, a.length, lambda q, p, w, n: _quad(p + w * (c * ST_C), w, n, ST_W / 2, lo, hi))
            p, t, w, n = a.at(0.0)
            out.append(_close(f + [Face(last), Face(_quad(p + w * (c * ST_C), w, n, ST_W / 2, lo, hi))]))
    return Compound(children=out)


def copper_length(layer):
    """Length of the copper in one bar, mm."""
    return CORE + Arm(layer, -1).length + Arm(layer, 1).length


def key():
    """Everything the bar shapes depend on, passed to the cached builders. The source of the helpers is part of it."""
    src = "".join(inspect.getsource(o) for o in (Arm, meridian, _quad, _sleeve, _arm_sleeve, _slot_outline, _close, strand_track, _strand))
    return (hashlib.sha1(src.encode()).hexdigest()[:10], BAR_W, BAR_H, BAR_C, R_BOT, R_TOP, X_N, X_D, ALPHA, M_BEND, R_BEND, R_FLARE, tuple(M_FLARE.items()), M_END_TOP, L_STRAIGHT, L_BARE,
            tuple(SWEEP.items()), N_ST, ST_W, ST_H, ST_P, ST_C, CAV_W, CAV_H, CAV_H_ARM, SLOTS)


def gap_between_bars(arm, n=260, nh=5):
    """Smallest clear distance between neighbouring bars of a layer outside the core, mm (sampled on the bar sides)."""
    st = np.linspace(0, arm.length - L_BARE, n)
    c, s = math.cos(math.radians(PITCH)), math.sin(math.radians(PITCH))
    turn = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    hs = np.linspace(-BAR_H / 2 + BAR_C, BAR_H / 2 - BAR_C, nh)
    A, B = [], []
    for q in st:
        p, t, w, nn = arm.at(q)
        for h in hs:
            A.append(p + w * BAR_W / 2 + nn * h)
            B.append(turn @ (p - w * BAR_W / 2 + nn * h))
    from scipy.spatial import cKDTree
    A, B = np.array(A), np.array(B)
    d, _ = cKDTree(B).query(A)
    return float(d.min())


# ================================================================ connection
PHASES = "UVW"
P0 = 3                                                      # slot number that sits at angle 0 in the machine


def angle_of(slot_position):
    """Machine angle in degrees of a slot number (halves allowed)."""
    return (slot_position - P0) * PITCH


@dataclass(frozen=True)
class Group:
    """One pole-phase group: 8 coils in series. S is its start (a top bar), F its finish (a bottom bar), both at the exciter end."""
    n: int

    @property
    def phase(self):
        return PHASES[{0: 0, 1: 2, 2: 1}[self.n % 3]]       # belts run U, -W, V, -U, W, -V ...

    @property
    def sign(self):
        return 1 if self.n % 2 == 0 else -1

    @property
    def coils(self):
        """(top slot, bottom slot) of each coil in the order the current meets them from S to F."""
        p = 8 * self.n
        return [((p + j) % SLOTS, (p + j + THROW) % SLOTS) for j in range(8)]

    @property
    def start(self):                                        # position of the free ends around the machine, in slot numbers
        return 8 * self.n + SWEEP[-1]

    @property
    def finish(self):
        return 8 * self.n + 7 + THROW - SWEEP[-1]


# Every phase is its four groups in series. The chain is cut open at the pole that brings its two leads out nearest the terminal box.
# Each entry: line lead, the three jumpers, neutral lead.
CIRCUIT = {
    "U": dict(line="S0", jumpers=[("F0", "F3"), ("S3", "S6"), ("F6", "F9")], neutral="S9"),
    "V": dict(line="F11", jumpers=[("S11", "S2"), ("F2", "F5"), ("S5", "S8")], neutral="F8"),
    "W": dict(line="F1", jumpers=[("S1", "S4"), ("F4", "F7"), ("S7", "S10")], neutral="F10"),
}


def end_position(tag):
    g = Group(int(tag[1:]))
    return (g.start if tag[0] == "S" else g.finish) % SLOTS


def walk_phase(ph):
    """Follow the current from line to neutral. Returns (slot, layer, direction) for every bar, direction +1 toward the drive end."""
    c = CIRCUIT[ph]
    bars, tag = [], c["line"]
    hop = {}
    for a, b in c["jumpers"]:
        hop[a], hop[b] = b, a
    while True:
        g = Group(int(tag[1:]))
        assert g.phase == ph, (tag, g.phase, ph)
        if tag[0] == "S":
            for t, b in g.coils:
                bars += [(t, "top", 1), (b, "bot", -1)]
            out = f"F{g.n}"
        else:
            for t, b in reversed(g.coils):
                bars += [(b, "bot", 1), (t, "top", -1)]
            out = f"S{g.n}"
        if out == c["neutral"]:
            return bars
        tag = hop[out]


def emf():
    """Fundamental and 5th/7th winding factors and phase angles from the bars each phase really passes through."""
    out = {}
    for ph in PHASES:
        b = walk_phase(ph)
        for h in (1, 5, 7):
            z = sum(d * np.exp(1j * h * math.radians(POLES / 2 * PITCH * s)) for s, _, d in b)
            out[(ph, h)] = z / len(b)
    return out


def phase_of_bar():
    """Phase letter for each (slot, layer)."""
    return {(s, lay): ph for ph in PHASES for s, lay, _ in walk_phase(ph)}


def clip_positions(side):
    """Slot positions of the joints between a top and a bottom bar, with the phase, at one end."""
    out = []
    owner = phase_of_bar()
    for g in range(12):
        co = Group(g).coils
        if side > 0:
            out += [((t + SWEEP[1]) % SLOTS, owner[(t, "top")]) for t, _ in co]
        else:
            out += [((t + SWEEP[-1]) % SLOTS, owner[(t, "top")]) for t, _ in co[1:]]
    return out


if __name__ == "__main__":
    for lay in ("top", "bot"):
        for sd in (1, -1):
            a = Arm(lay, sd)
            p, t, w, n = a.at(a.length)
            print(lay, sd, "spacing %.2f gap %.2f length %.1f end e %.1f r %.1f angle %.3f" % (
                a.spacing, gap_between_bars(a), a.length, abs(p[0] - (X_D if sd > 0 else X_N)), math.hypot(p[1], p[2]), math.degrees(math.atan2(p[2], p[1]))))
    z = emf()
    for k, v in z.items():
        print(k, round(abs(v), 4), round(math.degrees(np.angle(v)), 2))
    allb = [(s, l) for ph in PHASES for s, l, _ in walk_phase(ph)]
    print("bars used", len(allb), len(set(allb)))
    print("clips", len(clip_positions(1)), len(clip_positions(-1)))
    print("ends", {t: end_position(t) for t in ("S0", "F11", "F1", "S9", "F8", "F10")})

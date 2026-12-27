"""Baseplate strength: a 3D frame finite element solver, the skid model, and its load cases.

The first part holds the sizes of the skid steel. The drawing (parts/baseplate.py) and the strength model both read them
from here, so what is checked is what is drawn. Lengths in mm in the data, SI units inside the solver.
"""
from __future__ import annotations

from .. import layout as L

# ================================================================ skid steel, mm
Z0, Z1 = L.BASE_BOT, L.BASE_TOP          # underside and top of the skid
TF = 30.0                                # every girder and cross member flange
ZB, ZT = Z0 + TF, Z1 - TF                # web runs between the flanges
TW, TC, TB = 16.0, 12.0, 40.0            # webs: main girders, cross members, box cross girders under the engine towers
XS = L.BASE_SPLIT_X
X_A = (L.BASE_X[0], XS)                  # driven skid: generator, gearbox, oil tank
X_B = (XS, L.BASE_X[1])                  # turbine skid
T_SPLICE, T_END = 40.0, 20.0             # end plates at the bolted splice and at the outer ends

# Main girders along X: web plane, flange reach toward -Y and toward +Y
GIRDER = {1: (-1060.0, 290.0, 150.0), 2: (-360.0, 150.0, 150.0), 3: (1240.0, 150.0, 150.0), 4: (1760.0, 150.0, 290.0)}
G2B_END = 2200.0                         # girder 2 stops at this cross member in the turbine skid
W_CROSS, W_BOX = 200.0, 400.0            # flange widths of cross members and of the box cross girders
BOX_WEB = 170.0                          # box webs sit this far each side of centre, under the tower bolts: the towers lever on the box and twist it
CROSS_A = (-6294.0, -5550.0, -4750.0, -3625.0, -2500.0, -1600.0, -706.0, 0.0, 560.0)
CROSS_B = (1620.0, 2200.0, 3210.0, 3975.0, 4740.0, 5700.0, 6500.0)
BOXES = (3210.0, 4740.0)
OUT_TOP = 530.0                          # top of the shallow outrigger beams between girders 1 and 2 (drain pan runs above)

# Supports: a sole plate at each. Outer ones carry an anchor bolt; inner ones only bear.
ANCHOR_A = (-6465.0, -5550.0, -4750.0, -3625.0, -2500.0, -1600.0, -420.0, 720.0)
ANCHOR_B = (1350.0, 2740.0, 3210.0, 3975.0, 4740.0, 6100.0, 6950.0)
ANCHOR_Y = {1: -1220.0, 4: 1920.0}       # anchor bolt lines, 160 outside the web
ANCHOR_D = 42
JACK_LEFT = (-1600.0, 720.0, 6950.0)     # chairs whose jacking screw sits on the -X side of the bolt, to clear a nozzle or an end plate
INNER = [(2, x) for x in (-4750.0, -3625.0, -2500.0, -706.0, 0.0, 560.0)] + [(3, x) for x in (0.0, 560.0, 3210.0, 4740.0)]
X_FIX = 100.0                            # fixed point: the skid grows both ways from here
LIFT_A, LIFT_B = (-5120.0, -830.0), (2140.0, 5560.0)      # 2140 keeps the sling keeper out of the engine's way out, which starts at X 2300

# End legs of the generator: its two end plates carry on down to the long pads of the end feet, over girders 2 and 4
LEG_X = (-5210.0, -2040.0)               # middle of each end plate
LEG_GROUT = (190.0, 280.0)               # grouted sole plate under the girder there, along and across
LEGS = [(g, x) for x in LEG_X for g in (2, 4)]

# Guides under both ends, on the shaft centre lines: the skid can grow lengthwise but not wander sideways
GUIDES = ((-6512.0, 700.0), (6990.0, 0.0))

# Feet of the machines that stand on the turbine skid
PLENUM_FEET = [(x, y) for x in (1180.0, 2040.0) for y in (-1150.0, 1150.0)]
COLLECTOR_FEET = [(x, y) for x in (5200.0, 6700.0) for y in (-1150.0, 1150.0)]
TOWERS = [(x, y) for x in BOXES for y in (-900.0, 900.0)]

# Tapped holes in the machined pads, measured from the foot or tower centre: (dx, dy, thread)
GEN_FOOT_BOLTS = [(-150.0, 0.0, 42), (150.0, 0.0, 42)]                    # generator sole plates, 75 mm of thread; foot underside Z 800
GEN_LEG_BOLTS = [(-80.0, 0.0, 42), (80.0, 0.0, 42)]                       # the same under each end leg, measured from the end plate
GB_FOOT_BOLTS = [(0.0, 0.0, 42)]                                          # gearbox pads, 80 mm of thread; foot underside Z 1150
TOWER_BOLTS = [(a, b, 30) for a in (-150.0, 150.0) for b in (-150.0, 150.0)]    # engine tower pads, 60 mm of thread; tower underside Z 750

# Gearbox pedestal
PLINTH_W = 106.0                         # plinth webs sit this far each side of the foot line
PED_X = (-700.0, 690.0)
PED_TOP = 30.0                           # plinth top plate
PED_PAD = (260.0, 240.0, 50.0)           # machined pads, X x Y x thickness

# Generator sole plates: welded to the girder flange, machined in place; shims make up the last 5 mm
SOLE = (520.0, 280.0, 45.0)
END_PAD = (-5360.0, -4500.0), (-2750.0, -1890.0)       # long pads of the generator's end feet, X; the sole plates reach 10 mm further each way
LEG_SOLE = (320.0, 280.0, 45.0)          # the part of the long sole plate that works with one leg

# Oil tank
TANK_T, ROOF_T = 6.0, 8.0                # wall plate; and the gap kept between the highest oil level and the girder flanges
ROOF_PLATE = 10.0                        # roof panels, let in flush between the flanges at Z 750
TANK_X, TANK_Y, TANK_Z = L.RESERVOIR
MANHOLE = (600.0, 400.0, 100.0)          # clear access and oil opening in the cross members through the tank: width, height, corner radius
MANHOLE_RING = (80.0, 16.0)              # flat bar welded round each opening
TC_FEET = 16.0                           # web of the cross members under the generator feet
FLOOR_FALL = 1 / 24                      # floor falls toward the -Y wall
FLOOR_STEP = 4.0                         # each compartment sits this much lower than the last, toward the drain end
FLOOR_BARS = (180.0, 700.0, 1220.0)      # stiffeners under the floor, Y; they span the short way between cross members
FLOOR_BAR = (60.0, 10.0)                 # their depth and thickness
OIL_MAX, OIL_NORMAL, OIL_MIN = 680.0, 650.0, 470.0

# Tank connections: centre of the flange face (global), outward direction, NPS, class. Weld neck flanges, ASME B16.5.
# Oil enters at the generator end (T-N2), folds back and forth through five cross members and leaves at the gearbox end (T-N1).
_S = -1450.0
TANK_NOZZLES = {
    "T-N1 pump suction": ((-1280.0, _S, 300.0), (0, -1, 0), 8, 150),
    "T-N2 oil return": ((-5925.0, _S, 520.0), (0, -1, 0), 8, 150),
    "T-N3 drain": ((-6180.0, _S, 162.0), (0, -1, 0), 2, 150),
    "T-N4 breather": ((-1150.0, 1400.0, 900.0), (0, 0, 1), 4, 150),
    "T-N5 level gauge": ((-900.0, 1400.0, 900.0), (0, 0, 1), 3, 150),
    "T-N6A heater": ((-1950.0, _S, 300.0), (0, -1, 0), 3, 150),
    "T-N6B heater": ((-2950.0, _S, 300.0), (0, -1, 0), 3, 150),
    "T-N7 fill and oil purifier": ((-1350.0, 1400.0, 900.0), (0, 0, 1), 2, 150),
}


def jack_dx(x):
    """Offset of the jacking screw from the anchor bolt."""
    return -175.0 if x in JACK_LEFT else 175.0


def web_t(x):
    """Web thickness of the cross member at x."""
    return TB if x in BOXES else TC_FEET if x in CROSS_A[2:5] else TC


def girder_runs():
    """(girder, x start, x end) between end plates, both skids."""
    a0, a1 = X_A[0] + T_END, XS - T_SPLICE
    b0, b1 = XS + T_SPLICE, X_B[1] - T_END
    return [(1, a0, a1), (2, a0, a1), (3, CROSS_A[6] + TC / 2, a1), (4, a0, a1), (1, b0, b1), (2, b0, G2B_END - TC / 2), (3, b0, b1), (4, b0, b1)]


# ================================================================ frame solver (SI units: N, m, kg)
import json                                                     # noqa: E402
import math                                                     # noqa: E402
from dataclasses import dataclass, replace                      # noqa: E402
from pathlib import Path                                        # noqa: E402

import numpy as np                                              # noqa: E402
import scipy.sparse as sp                                       # noqa: E402
import scipy.sparse.linalg as spl                               # noqa: E402

E, G, RHO, ALPHA, GRAV = 200e9, 77.2e9, 7850.0, 12e-6, 9.81
FY = 345e6
BASIS = Path(__file__).resolve().parents[2] / "build" / "basis.json"


@dataclass(frozen=True)
class Sec:
    """Beam section. y is sideways, z is up the web. iy is bending in the vertical plane, iz sideways."""
    name: str
    a: float
    iy: float
    iz: float
    j: float
    avy: float
    avz: float
    cy: float                                                   # distance to the outer fibre, y and z
    cz: float
    t: float                                                    # thickest plate, for the torsion stress
    zy: float = 0.0                                             # plastic moduli
    zz: float = 0.0
    lam_f: float = 0.0                                          # flange and web slenderness
    lam_w: float = 0.0
    closed: float = 0.0                                         # enclosed area of a hollow section (0: open)
    tmin: float = 0.0
    tors: float = 0.0                                           # plain St Venant constant when j includes warping stiffness


def plate_girder(name, h, bf, tf, tw, k_shear=1.0):
    """Doubly symmetric I made from plates, dimensions in mm."""
    h, bf, tf, tw = (v / 1000 for v in (h, bf, tf, tw))
    hw = h - 2 * tf
    a = 2 * bf * tf + hw * tw
    iy = 2 * (bf * tf**3 / 12 + bf * tf * ((h - tf) / 2) ** 2) + tw * hw**3 / 12
    iz = 2 * tf * bf**3 / 12 + hw * tw**3 / 12
    return Sec(name, a, iy, iz, (2 * bf * tf**3 + hw * tw**3) / 3, 2 * bf * tf * 5 / 6, h * tw * k_shear, bf / 2, h / 2, max(tf, tw),
               bf * tf * (h - tf) + tw * hw**2 / 4, 2 * tf * bf**2 / 4, bf / 2 / tf, hw / tw, 0.0, tw)


def with_warping(s, lb):
    """Equivalent torsion constant of an open girder held against warping at cross members lb metres apart (NCHRP Report 725)."""
    if s.closed or not s.lam_f:
        return s
    cw = s.iz * (2 * s.cz - 0.03) ** 2 / 4
    x = math.sqrt(G * s.j / (E * cw)) * lb
    k = 1 / (1 - math.sinh(x) / x + (math.cosh(x) - 1) ** 2 / (x * math.sinh(x)))
    return replace(s, j=s.j * k, tors=s.j)


def box_girder(name, h, bf, tf, tw, s):
    """Two webs s apart (centres) with common flanges, dimensions in mm."""
    h, bf, tf, tw, s = (v / 1000 for v in (h, bf, tf, tw, s))
    hw = h - 2 * tf
    iy = 2 * (bf * tf**3 / 12 + bf * tf * ((h - tf) / 2) ** 2) + 2 * tw * hw**3 / 12
    iz = 2 * tf * bf**3 / 12 + 2 * hw * tw * (s / 2) ** 2
    am = s * (h - tf)
    return Sec(name, 2 * bf * tf + 2 * hw * tw, iy, iz, 4 * am**2 / (2 * s / tf + 2 * (h - tf) / tw), 2 * bf * tf * 5 / 6, 2 * h * tw, bf / 2, h / 2, max(tf, tw),
               bf * tf * (h - tf) + 2 * tw * hw**2 / 4, 2 * tf * bf**2 / 4 + 2 * hw * tw * s / 2, s / 2 / tf, hw / tw, am, min(tf, tw))


def flat_bar(name, h, t):
    """Upright rectangular plate, mm."""
    h, t = h / 1000, t / 1000
    return Sec(name, h * t, t * h**3 / 12, h * t**3 / 12, h * t**3 / 3, h * t * 5 / 6, h * t * 5 / 6, t / 2, h / 2, t, t * h**2 / 4, h * t**2 / 4, 0, 0, 0, t)


class Frame:
    """Linear 3D frame: two-node Timoshenko beams, rigid links, springs that can lift off or slip, lumped machines."""

    def __init__(self):
        self.xyz, self.key, self.el, self.slave, self.lump = [], {}, [], {}, []
        self.sup, self.tie, self.block, self.links = [], [], [], []

    # ------------------------------------------------ building
    def node(self, x, y, z, new=False):
        """Node at a point in metres. Points closer than 0.1 mm share a node unless new=True."""
        k = (round(x, 4), round(y, 4), round(z, 4))
        if not new and k in self.key:
            return self.key[k]
        self.xyz.append((x, y, z))
        n = len(self.xyz) - 1
        if not new:
            self.key[k] = n
        return n

    def beam(self, i, j, sec, tag="", up=(0, 0, 1), nsm=0.0, dt=0.0, grad=0.0, pin=(False, False), fy=FY, e=E):
        """nsm: extra mass per metre. dt: mean heating, K. grad: top fibre minus bottom fibre temperature, K."""
        self.el.append(dict(i=i, j=j, sec=sec, tag=tag, up=up, nsm=nsm, dt=dt, grad=grad, pin=pin, fy=fy, e=e))
        return len(self.el) - 1

    def line(self, pts, sec, tag="", hmax=0.30, **kw):
        """Members through a list of points, split so no element is longer than hmax. Returns the element numbers."""
        out = []
        for a, b in zip(pts[:-1], pts[1:]):
            a, b = np.array(a, float), np.array(b, float)
            n = max(1, int(np.ceil(np.linalg.norm(b - a) / hmax - 1e-9)))
            q = [self.node(*(a + (b - a) * k / n)) for k in range(n + 1)]
            out += [self.beam(p, r, sec, tag, **kw) for p, r in zip(q[:-1], q[1:])]
        return out

    def rigid(self, s, m):
        """Node s moves as part of a rigid body with node m."""
        self.slave[s] = m

    def mass(self, n, m, inertia=(0, 0, 0)):
        self.lump.append((n, float(m), tuple(float(v) for v in inertia)))

    def support(self, n, k, tag="", lift=False, mu=None, preload=0.0, c=()):
        """Spring to ground, k = (kx, ky, kz, krx, kry, krz). lift: only pushes. mu: slips when the side force passes mu * (contact force).
        c: dampers in the same order, used by harmonic()."""
        self.sup.append(dict(n=n, k=np.array(list(k) + [0] * (6 - len(k)), float), tag=tag, lift=lift, mu=mu, preload=preload, c=np.array(list(c) + [0] * (6 - len(c)), float)))
        return len(self.sup) - 1

    def spring(self, a, b, k, tag="", c=()):
        """Spring between two nodes at the same place, with optional dampers c (N s/m). k: up to six numbers, or a full 6 x 6 matrix."""
        k = np.array(k, float)
        full = k if k.ndim == 2 else np.diag(np.r_[k, np.zeros(6 - len(k))])
        self.tie.append(dict(a=a, b=b, K=full, k=np.diag(full).copy(), c=np.array(list(c) + [0] * (6 - len(c)), float), tag=tag))
        return len(self.tie) - 1

    def link(self, a, b, K, tag=""):
        """Ties nodes a[i] to nodes b[i] (each pair at the same place) with one stiffness matrix over all the pairs, six rows a pair."""
        dofs = np.concatenate([6 * n + np.arange(6) for n in [*a, *b]])
        T = np.hstack([np.eye(6 * len(a)), -np.eye(6 * len(a))])
        self.links.append(dict(a=list(a), b=list(b), K=K, tag=tag))
        self.matrix(dofs, T.T @ K @ T, np.zeros((len(dofs),) * 2))
        return len(self.links) - 1

    def link_force(self, i, u):
        """Force and moment through each pair of a link, for a displacement vector u. Upward force on a[i] counts positive when it is pulled off."""
        q = self.links[i]
        d = np.concatenate([u[6 * n:6 * n + 6] - u[6 * m:6 * m + 6] for n, m in zip(q["a"], q["b"])])
        return (q["K"] @ d).reshape(-1, 6)

    def matrix(self, dofs, K, M, sign=None):
        """Add a ready-made stiffness and mass block. dofs: global numbers, sign: +1 or -1 for each."""
        q = np.ones(len(dofs)) if sign is None else np.array(sign, float)
        self.block.append((np.array(dofs), K * np.outer(q, q), M * np.outer(q, q)))

    # ------------------------------------------------ element matrices
    @staticmethod
    def _axes(a, b, up):
        x = b - a
        ln = np.linalg.norm(x)
        x = x / ln
        u = np.array(up, float)
        if abs(x @ u) / np.linalg.norm(u) > 0.999:
            u = np.array([1.0, 0, 0])
        y = np.cross(u, x)
        y /= np.linalg.norm(y)
        return ln, np.array([x, y, np.cross(x, y)])

    @staticmethod
    def _k(s, L_, e=E):
        g = e / 2.6 if e != E else G
        k = np.zeros((12, 12))
        k[np.ix_([0, 6], [0, 6])] = e * s.a / L_ * np.array([[1, -1], [-1, 1]])
        k[np.ix_([3, 9], [3, 9])] = g * s.j / L_ * np.array([[1, -1], [-1, 1]])
        for ix, inertia, av, sg in (([1, 5, 7, 11], s.iz, s.avy, 1), ([2, 4, 8, 10], s.iy, s.avz, -1)):
            p = 12 * e * inertia / (g * av * L_**2) if av else 0.0
            c, q = e * inertia / ((1 + p) * L_**3), sg * 6 * L_
            k[np.ix_(ix, ix)] += c * np.array([[12, q, -12, q], [q, (4 + p) * L_**2, -q, (2 - p) * L_**2], [-12, -q, 12, -q], [q, (2 - p) * L_**2, -q, (4 + p) * L_**2]])
        return k

    @staticmethod
    def _m(s, L_, mu):
        """Consistent mass matrix. Roll inertia comes from the steel only: cladding and oil do not roll with a girder."""
        m = np.zeros((12, 12))
        m[np.ix_([0, 6], [0, 6])] = mu * L_ / 6 * np.array([[2, 1], [1, 2]])
        rot = RHO * (s.iy + s.iz)
        m[np.ix_([3, 9], [3, 9])] = rot * L_ / 6 * np.array([[2, 1], [1, 2]])
        for ix, sg in (([1, 5, 7, 11], 1), ([2, 4, 8, 10], -1)):
            a, b = sg * 22 * L_, sg * 13 * L_
            m[np.ix_(ix, ix)] += mu * L_ / 420 * np.array([[156, a, 54, -b], [a, 4 * L_**2, b, -3 * L_**2], [54, b, 156, -a], [-b, -3 * L_**2, -a, 4 * L_**2]])
        return m

    def assemble(self):
        P = self.P = np.array(self.xyz, float)
        n = 6 * len(P)
        rk, ck, vk, vm = [], [], [], []
        for e in self.el:
            L_, R = self._axes(P[e["i"]], P[e["j"]], e["up"])
            s = e["sec"]
            k = self._k(s, L_, e["e"])
            mu = RHO * s.a + e["nsm"]
            m = self._m(s, L_, mu)
            th = np.zeros(12)
            if e["dt"]:
                th[0], th[6] = -1, 1
                th *= e["e"] * s.a * ALPHA * e["dt"]
            if e["grad"]:
                q = e["e"] * s.iy * ALPHA * e["grad"] / (2 * s.cz)       # hot top fibre: beam wants to arch upward
                th[4] += q
                th[10] -= q
            rel = [4, 5] * e["pin"][0] + [10, 11] * e["pin"][1]
            C = np.eye(12)
            if rel:
                keep = [q for q in range(12) if q not in rel]
                C[np.ix_(rel, rel)] = 0
                C[np.ix_(rel, keep)] = -np.linalg.solve(k[np.ix_(rel, rel)], k[np.ix_(rel, keep)])
                k = C.T @ k @ C
                m = self._m(s, L_, mu)
                th = C.T @ th
            T = np.zeros((12, 12))
            for q in range(4):
                T[3 * q:3 * q + 3, 3 * q:3 * q + 3] = R
            dof = np.r_[6 * e["i"]:6 * e["i"] + 6, 6 * e["j"]:6 * e["j"] + 6]
            e.update(L=L_, R=R, T=T, k=k, m=m, th=th, dof=dof, mu=mu, C=C)
            kg, mg = T.T @ k @ T, T.T @ m @ T
            rk.append(np.repeat(dof, 12)); ck.append(np.tile(dof, 12)); vk.append(kg.ravel()); vm.append(mg.ravel())
        for t in self.tie:
            a, b = 6 * t["a"] + np.arange(6), 6 * t["b"] + np.arange(6)
            for r, c, sg in ((a, a, 1), (b, b, 1), (a, b, -1), (b, a, -1)):
                rk.append(np.repeat(r, 6)); ck.append(np.tile(c, 6)); vk.append(sg * t["K"].ravel()); vm.append(np.zeros(36))
        for nd, mm, inertia in self.lump:
            d = 6 * nd + np.arange(6)
            rk.append(d); ck.append(d); vk.append(np.zeros(6)); vm.append(np.r_[mm, mm, mm, inertia])
        for d, kb, mb in self.block:
            rk.append(np.repeat(d, len(d))); ck.append(np.tile(d, len(d))); vk.append(kb.ravel()); vm.append(mb.ravel())
        r, c = np.concatenate(rk), np.concatenate(ck)
        self.K = sp.csr_matrix((np.concatenate(vk), (r, c)), shape=(n, n))
        self.M = sp.csr_matrix((np.concatenate(vm), (r, c)), shape=(n, n))
        # rigid links: every slave follows its master's six movements
        rows, cols, vals, red = [], [], [], {}
        for q in range(len(P)):
            if q not in self.slave:
                red[q] = len(red)
        for q in range(len(P)):
            m = q
            while m in self.slave:
                m = self.slave[m]
            d = P[q] - P[m]
            B = np.eye(6)
            B[:3, 3:] = [[0, d[2], -d[1]], [-d[2], 0, d[0]], [d[1], -d[0], 0]]
            i, j = np.nonzero(B)
            rows += (6 * q + i).tolist(); cols += (6 * red[m] + j).tolist(); vals += B[i, j].tolist()
        self.Tc = sp.csr_matrix((vals, (rows, cols)), shape=(n, 6 * len(red)))
        self.Kr, self.Mr = (self.Tc.T @ self.K @ self.Tc).tocsc(), (self.Tc.T @ self.M @ self.Tc).tocsc()
        self.total_mass = sum(e["mu"] * e["L"] for e in self.el) + sum(m for _, m, _ in self.lump)
        return self

    # ------------------------------------------------ loads and solution
    def body(self, ax=0.0, ay=0.0, az=0.0):
        """Force vector of the whole structure under a uniform acceleration field (gravity is az = -9.81)."""
        a = np.zeros(self.K.shape[0])
        a[0::6], a[1::6], a[2::6] = ax, ay, az
        return self.M @ a

    def point(self, loads):
        """loads: [(node, (fx, fy, fz, mx, my, mz)), ...]"""
        f = np.zeros(self.K.shape[0])
        for n, q in loads:
            f[6 * n:6 * n + 6] += np.array(list(q) + [0] * (6 - len(q)), float)
        return f

    def heat(self):
        f = np.zeros(self.K.shape[0])
        for e in self.el:
            f[e["dof"]] += e["T"].T @ e["th"]
        return f

    def solve(self, f, thermal=False, acc=None, iters=200, tol=5e-3):
        """Static solution. Supports lift off or slip as needed: a slipping support is given the reduced side stiffness that makes its
        force equal friction times contact force, and the solution is repeated until the forces settle.
        acc is the acceleration field already inside f, so that member forces can be recovered exactly."""
        if thermal:
            f = f + self.heat()
        n, ns = self.K.shape[0], len(self.sup)
        on, side = [True] * ns, [s["k"][:2].copy() for s in self.sup]
        fr = self.Tc.T @ f
        for it in range(iters):
            d = np.zeros(n)
            for q, s in enumerate(self.sup):
                if on[q]:
                    d[6 * s["n"]:6 * s["n"] + 6] += np.r_[side[q], s["k"][2:]]
            u = self.Tc @ spl.spsolve((self.Kr + self.Tc.T @ sp.diags(d) @ self.Tc).tocsc(), fr)
            change, R = 0.0, []
            for q, s in enumerate(self.sup):
                us = u[6 * s["n"]:6 * s["n"] + 6]
                r = -np.r_[side[q], s["k"][2:]] * us if on[q] else np.zeros(6)
                if s["lift"] and (us[2] < 1e-12) != on[q]:
                    on[q], change = not on[q], 1.0
                if on[q] and s["mu"] is not None:
                    cap = max(s["mu"] * max(-s["k"][2] * us[2] + s["preload"], 0.0), 1.0)
                    h = max(np.hypot(us[0], us[1]), 1e-15)
                    new = np.minimum(s["k"][:2], cap / h)
                    change = max(change, float(np.max(abs(new - side[q]) * h) / cap))
                    side[q] = np.sqrt(new * side[q]) if it > 20 else new
                R.append(r)
            if change < tol:
                break
        stuck = [s["mu"] is None or np.allclose(side[q], s["k"][:2]) for q, s in enumerate(self.sup)]
        return Result(self, u, np.array(R).reshape(-1, 6), acc, thermal, on, stuck, it + 1)

    def modes(self, n=20, grounded=True):
        d = np.zeros(self.K.shape[0])
        for s in self.sup:
            d[6 * s["n"]:6 * s["n"] + 6] += s["k"]
        self.Kd = (self.Kr + self.Tc.T @ sp.diags(d) @ self.Tc).tocsc()
        w2, v = spl.eigsh(self.Kd, k=n, M=self.Mr, sigma=0.0 if grounded else -1.0)
        o = np.argsort(w2)
        return np.sqrt(np.maximum(w2[o], 0)) / 2 / np.pi, self.Tc @ v[:, o]

    def dampers(self):
        """Damping matrix of every tie and support that has a damper."""
        n = self.K.shape[0]
        r, c, v = [], [], []
        for t in self.tie:
            if t["c"].any():
                a, b = 6 * t["a"] + np.arange(6), 6 * t["b"] + np.arange(6)
                for p, q, sg in ((a, a, 1), (b, b, 1), (a, b, -1), (b, a, -1)):
                    r.append(p); c.append(q); v.append(sg * t["c"])
        for t in self.sup:
            if t["c"].any():
                a = 6 * t["n"] + np.arange(6)
                r.append(a); c.append(a); v.append(t["c"])
        return sp.csr_matrix((np.concatenate(v), (np.concatenate(r), np.concatenate(c))), shape=(n, n)) if r else sp.csr_matrix((n, n))

    def harmonic(self, f, hz, eta=0.04):
        """Steady response to a harmonic force at hz with structural damping eta and the dampers. Returns complex displacements.
        f may hold several force vectors side by side."""
        w = 2 * np.pi * hz
        A = self.Kd * (1 + 1j * eta) - w**2 * self.Mr + 1j * w * (self.Tc.T @ self.dampers() @ self.Tc)
        return self.Tc @ spl.splu(A.tocsc()).solve(np.asarray(self.Tc.T @ f, complex))

    def damped_modes(self, n=140, eta=0.03):
        """Natural frequencies with the oil films' and the soil's damping included, on the first n undamped modes.
        Returns [(Hz, amplification factor, mode over all freedoms, complex)] in order. Amplification = 1 / (2 x damping ratio), API 684."""
        hz, v = self.modes(n)
        w = 2 * np.pi * hz
        c = v.T @ (self.dampers() @ v) + np.diag(eta * w)
        a = np.block([[np.zeros((n, n)), np.eye(n)], [-np.diag(w**2), -c]])
        lam, q = np.linalg.eig(a)
        out = []
        for l, x in zip(lam, q.T):
            if l.imag > 1.0:
                zeta = -l.real / abs(l)
                out.append((float(abs(l) / 2 / np.pi), float(1 / (2 * zeta)) if zeta > 1e-6 else 1e6, v @ x[:n]))
        return sorted(out, key=lambda t: t[0])


class Result:
    def __init__(self, fr, u, R, acc, thermal, on, stuck, iters):
        self.f, self.u, self.R, self.acc, self.thermal, self.on, self.stuck, self.iters = fr, u, R, acc, thermal, on, stuck, iters

    def at(self, n):
        return self.u[6 * n:6 * n + 6]

    def point(self, n, p):
        """Movement of point p (metres) on the rigid body that node n belongs to."""
        d = np.array(p) - self.f.P[n]
        q = self.at(n)
        return q[:3] + np.cross(q[3:], d)

    def forces(self, e):
        """Internal forces at both ends of element e: N (tension +), Vy, Vz, T, My, Mz in the element's axes."""
        el = self.f.el[e]
        q = el["k"] @ (el["T"] @ self.u[el["dof"]])
        if self.acc is not None:
            a = np.zeros(12)
            la = el["R"] @ np.array(self.acc, float)
            a[0:3], a[6:9] = la, la
            q = q - (el["C"].T @ (el["m"] @ a))
        if self.thermal:
            q = q - el["th"]
        return -q[:6], q[6:]

    def table(self):
        """Worst stress and AISC interaction for every element."""
        out = []
        for e, el in enumerate(self.f.el):
            s = el["sec"]
            for end, F in enumerate(self.forces(e)):
                N, Vy, Vz, T, My, Mz = F
                sig = abs(N) / s.a + abs(My) * s.cz / s.iy + abs(Mz) * s.cy / s.iz
                tt = abs(T) / (2 * s.closed * s.tmin) if s.closed else 0.0
                if not s.closed and s.lam_f:                       # open girder: twist is carried as opposite side bending of the flanges
                    sig += abs(T) / (2 * s.cz) * 0.5 / (s.iz / 2 / s.cy)
                tau = abs(Vz) / s.avz + (tt if s.closed else 0)
                vm = max(math.sqrt(sig**2 + 3 * (abs(Vy) / s.avy) ** 2), math.sqrt((0.92 * sig) ** 2 + 3 * tau**2))
                out.append((vm, e, end, N, Vy, Vz, T, My, Mz))
        return out


def asd_ratio(sec, F, fy=FY, omega=1.67):
    """AISC 360 chapter H1 interaction, allowable strength, yield moment (no plastic reserve), short unbraced lengths."""
    N, Vy, Vz, T, My, Mz = F
    p = abs(N) / (fy * sec.a / omega)
    b = abs(My) / (fy * sec.iy / sec.cz / omega) + abs(Mz) / (fy * sec.iz / sec.cy / omega)
    r = p + 8 / 9 * b if p >= 0.2 else p / 2 + b
    v = abs(Vz) / (0.6 * fy * sec.avz / omega)
    return max(r, v)


# ================================================================ closed-form checks of the solver
def validate(show=True):
    """Compare the solver with textbook answers. Returns rows of (case, solver, exact, unit)."""
    s = plate_girder("test", 700, 440, 30, 16)
    rows = []
    # 1 cantilever, end load, with shear flexibility
    L_, P = 3.0, 1e5
    f = Frame()
    f.line([(0, 0, 0), (L_, 0, 0)], s)
    f.support(f.node(0, 0, 0), [1e16] * 6)
    f.assemble()
    r = f.solve(f.point([(f.node(L_, 0, 0), (0, 0, -P))]))
    rows.append(("Cantilever, end load: tip deflection", -r.at(f.node(L_, 0, 0))[2] * 1e3, (P * L_**3 / 3 / E / s.iy + P * L_ / G / s.avz) * 1e3, "mm"))
    # 2 simply supported beam, own weight: midspan deflection, midspan moment, first frequency
    L_ = 12.0
    f = Frame()
    f.line([(0, 0, 0), (L_ / 2, 0, 0), (L_, 0, 0)], s)
    f.support(f.node(0, 0, 0), [1e16, 1e16, 1e16, 1e16, 0, 0])
    f.support(f.node(L_, 0, 0), [0, 1e16, 1e16, 0, 0, 0])
    f.assemble()
    w = RHO * s.a * GRAV
    r = f.solve(f.body(az=-GRAV), acc=(0, 0, -GRAV))
    mid = f.node(L_ / 2, 0, 0)
    rows.append(("Simply supported, own weight: middle deflection", -r.at(mid)[2] * 1e3, (5 * w * L_**4 / 384 / E / s.iy + w * L_**2 / 8 / G / s.avz) * 1e3, "mm"))
    k = next(q for q, el in enumerate(f.el) if el["j"] == mid)
    rows.append(("Simply supported, own weight: middle moment", abs(r.forces(k)[1][4]) / 1e3, w * L_**2 / 8 / 1e3, "kNm"))
    hz = [h for h, v in zip(*[f.modes(6)[0], f.modes(6)[1].T]) if abs(v[2::6]).max() > 5 * max(abs(v[1::6]).max(), 1e-12)]
    f_eb = math.pi / 2 * math.sqrt(E * s.iy / (RHO * s.a * L_**4))
    f_t = f_eb / math.sqrt(1 + math.pi**2 * E * s.iy / (G * s.avz * L_**2))
    rows.append(("Simply supported: first bending frequency", hz[0], f_t, "Hz"))
    # 3 right-angle bend loaded out of its plane: bending and twist together
    box_ = box_girder("box", 700, 400, 30, 16, 250)
    a, b = 4.0, 2.5
    f = Frame()
    f.line([(0, 0, 0), (a, 0, 0), (a, b, 0)], box_)
    f.support(f.node(0, 0, 0), [1e16] * 6)
    f.assemble()
    r = f.solve(f.point([(f.node(a, b, 0), (0, 0, -P))]))
    ei, gj, ga = E * box_.iy, G * box_.j, G * box_.avz
    rows.append(("Right-angle bracket, end load: tip deflection", -r.at(f.node(a, b, 0))[2] * 1e3,
                 (P * a**3 / 3 / ei + P * b**3 / 3 / ei + P * b * a / gj * b + P * (a + b) / ga) * 1e3, "mm"))
    # 4 heated beam between fixed ends
    f = Frame()
    f.line([(0, 0, 0), (5, 0, 0)], s, dt=40.0)
    for x in (0, 5):
        f.support(f.node(x, 0, 0), [1e16] * 6)
    f.assemble()
    r = f.solve(np.zeros(f.K.shape[0]), thermal=True)
    rows.append(("Fixed ends, heated 40 K: axial force", -r.forces(3)[0][0] / 1e3, E * s.a * ALPHA * 40 / 1e3, "kN"))
    if show:
        print("Solver against closed-form answers")
        for t, v, x, un in rows:
            print(f"  {t:50s} {v:12.4f}  exact {x:12.4f} {un:4s}  error {100*(v/x-1):+.3f} %")
    return rows


# ================================================================ the skid as a frame
WEIGHT = dict(generator=62000.0, gearbox=11000.0, engine=3300.0, couplings=1000.0, plenum=3000.0, exhaust=6510.0, enclosure=12000.0)
OIL_RHO = 860.0
K_GROUT = 4.0e9                          # N/m, vertical, one support: shims, sole plate, 25 mm epoxy and the concrete under it
K_SIDE = 1.2e9                           # N/m, sideways while the joint does not slip
MU_SLIDE = 0.12                          # graphite faced shims
PRELOAD = 300e3                          # N, anchor bolt working tension (M42 class 8.8 at 45 % of proof load)

def opening_factor(length, hw, t, bf, tf, a, h, ring):
    """Share of web shear stiffness left by one ring-stiffened opening: solid part, thinned part and the frame bending of the tees."""
    st, (rb, rt) = (hw - h) / 2, ring
    ar = [(bf * tf, tf / 2, bf * tf**3 / 12), (t * st, tf + st / 2, t * st**3 / 12), (rb * rt, tf + st - rt / 2, rb * rt**3 / 12)]
    yc = sum(q * y for q, y, _ in ar) / sum(q for q, _, _ in ar)
    it = sum(i + q * (y - yc) ** 2 for q, y, i in ar)
    g, e = G * 1e-6, E * 1e-6
    flex = (length - a) / (g * t * hw) + a / (g * t * (hw - h)) + a**3 / (12 * e * 2 * it)
    return length / (g * t * hw) / flex


_KO = {t: opening_factor(2104.0, 640.0, t, W_CROSS, TF, MANHOLE[0] + 2 * MANHOLE_RING[1], MANHOLE[1] + 2 * MANHOLE_RING[1], MANHOLE_RING) for t in (TC, TC_FEET)}

SECTIONS = {
    "edge": plate_girder("Main girders 1 and 4", 700, 440, TF, TW),
    "main": plate_girder("Main girders 2 and 3", 700, 300, TF, TW),
    "cross": plate_girder("Cross members", 700, W_CROSS, TF, TC),
    "tank": plate_girder("Cross members through the tank", 700, W_CROSS, TF, TC, _KO[TC]),
    "feet": plate_girder("Cross members under the generator feet", 700, W_CROSS, TF, TC_FEET, _KO[TC_FEET]),
    "box": box_girder("Box cross girders", 700, W_BOX, TF, TB, 2 * BOX_WEB),
    "out": plate_girder("Outriggers", OUT_TOP - Z0, W_CROSS, TF, TC),
    "end": flat_bar("End plates", 700, T_END),
    "splice": flat_bar("Splice plates", 700, 2 * T_SPLICE),
    "plinth": Sec("Gearbox plinth", 0.01744, 2.17e-4, 2.6e-4, 3.6e-4, 0.0072 * 5 / 6, 0.01024, 0.12, 0.23, 0.030, 1.2e-3, 1.7e-3, 7, 20, 0.071, 0.016),
    "tie": Sec("Pedestal ties", 130 * 12e-6 + 90 * 12e-6, 8e-6, 7.5e-7, 1.4e-7, 9e-4, 1.3e-3, 0.045, 0.07, 0.012, 1.4e-4, 2.6e-5, 7, 20, 0.0, 0.012),
    "diaphragm": flat_bar("End bay diaphragms", 640, 12),
}
# Steady temperature above the day the skid was aligned, K: (mean, top minus bottom)
HEAT = {"1": (12, 8), "2A": (32, 10), "2B": (20, 12), "3A": (30, 10), "3B": (22, 12), "4": (15, 8), "tank": (45, 0), "cross": (22, 12), "plinth": (35, 0)}


def cad_mass():
    """Weight of each finished skid half from the drawing, if it has been built. Returns {"A": (kg, cg), "B": ...} or None."""
    f = Path(__file__).resolve().parents[2] / "build" / "baseplate_halves.json"
    return json.loads(f.read_text()) if f.exists() else None


def oil_volume(level):
    """Oil in the tank up to a level, m3, from the compartment shapes."""
    v = 0.0
    y = np.linspace(TANK_Y[0] + TANK_T, TANK_Y[1] - TANK_T, 400)
    for i in range(6):
        ln = CROSS_A[i + 1] - CROSS_A[i] - (web_t(CROSS_A[i]) + web_t(CROSS_A[i + 1])) / 2
        fl = TANK_Z[0] + i * FLOOR_STEP + TANK_T + (y - y[0]) * FLOOR_FALL
        v += ln * np.trapezoid(np.clip(level - fl, 0, None), y)
    return v * 1e-9


# Stiffness of what stands on the skid, N/m for each foot (x, y, z). These are the least values the other designs must provide.
# The generator is not in this list: its feet are worked out from its drawing in calc/feet.py.
GEN_CHANGE = {}                           # dimensions of the generator's feet to try in place of the drawn ones, see calc/feet.py
# Engine mounts as drawn (parts/_ee_mounts.py), acting where they hold the engine: the trunnions of the front towers and the pins of the
# two splayed rear links. Only the right trunnion holds sideways; the left one slides.
# The front figures are the drawn tower in series with what a solid model of the pad, box cross girder and main girder gives beyond the
# beam model: 351 and 307 kN/mm lengthwise under the left and right tower, 518 sideways under the right one.
MOUNT = dict(front=(3210.0, 630.0, 1950.0), fx=1.64e8, fy_right=7.0e7, fy_left=0.0, fz=1.07e9, rear=(4740.0, 640.0, 1950.0))


def rear_link():
    """Splay of the rear links, degrees, as drawn now, and the stiffness along one link with its tower, N/m."""
    try:
        from ..parts import _ee_mounts
        a = float(_ee_mounts.LINK_A)
    except Exception:
        a = 10.0
    t = math.radians(a)
    return a, 1e6 / (1 / 364.0 + math.sin(t) ** 2 / 41.0 + math.cos(t) ** 2 / 1712.0)


ENGINE_BODY = dict(cg=(3.766, 0.004, 1.985), mass=3072.0, inertia=(631.0, 2047.0, 1920.0))         # dressed engine from the drawing: m, kg, kg m2
K_BOX = (4.0e8, 4.0e8, 1.0e9)            # inlet plenum, each foot
K_EXH = (5.8e7, 4.27e8, 1.0e9)           # exhaust box, each foot, from its designer's plate model; its vibration is worked out in calc/exhbox.py


def generator_feet():
    """How the generator stands on the skid: [(pads, stiffness)], pads = [(x, y, girder)], stiffness between the core and the middle of
    the girder, six rows for each pad, N/m. Feet and end legs from the solid model in calc/feet.py, with the give of the shims, sole
    plate and upper girder web added. The model covers the right hand side of one end, once with the left side moving alike and once
    with it moving the opposite way; the two together give both sides. The far end is a mirror image."""
    from . import feet
    r = feet.stiffness(**GEN_CHANGE)
    xs, (yl, yr) = sorted({x for x, _ in L.GEN_FEET}), sorted({y for _, y in L.GEN_FEET})
    out = []
    for x, end in zip(xs, (-1, 0, 1)):
        nm = "end" if end else "middle"
        ks, ka = np.array(r[nm]), np.array(r[nm + " opposed"])
        k = np.block([[(ks + ka) / 2, (ks - ka) / 2], [(ks - ka) / 2, (ks + ka) / 2]])                 # right side, then left side mirrored
        spots = [(x, nm)] + ([(LEG_X[0 if end < 0 else 1], "leg")] if len(ks) > 6 else [])
        pads = [(q, y, g, what) for y, g in ((yr, 4), (yl, 2)) for q, what in spots]
        c = np.linalg.inv(k)
        m = []
        for i, (_, _, g, what) in enumerate(pads):
            c[6 * i + 2, 6 * i + 2] += 1 / r[f"{g} {what}"][0]
            q = np.ones(6)
            q = q * [-1, 1, 1, 1, -1, -1] if end < 0 else q
            m.append(q * [1, -1, 1, -1, 1, -1] if g == 2 else q)
        m = np.concatenate(m)
        out.append(([p[:3] for p in pads], np.linalg.inv(c) * np.outer(m, m)))
    return out


def seat_stiffness(x, girder):
    """Lower half of the girder web, slide shims, sole plate, grout and concrete under a foot or leg of the generator, N/m. None elsewhere."""
    from . import feet
    if girder not in (2, 4) or x not in {q for q, _ in L.GEN_FEET} | set(LEG_X):
        return None
    return feet.stiffness(**GEN_CHANGE)[f"{girder} {'leg' if x in LEG_X else 'middle' if x == L.GEN_FEET[2][0] else 'end'}"][1]


def model(halves="AB", carry=("generator", "gearbox", "engine", "plenum", "exhaust", "enclosure"), support="anchor", oil=True, sections=None, rotor=False, soil=None, _extra=None):
    """Build the frame. support: "anchor", "lift", or a list of (x, girder) simple supports. rotor: put the generator rotor in as
    a flexible shaft on its oil films (for vibration) instead of lumping it with the frame (for static loads).
    soil: stand the skid on a rigid concrete block on soil springs, dict(cg, mass, inertia, k, c, base) from calc/steelwork.py."""
    S = {k: with_warping(v, 1.0) for k, v in (sections or SECTIONS).items()}     # cross members are about 1 m apart
    f = Frame()
    u = 1e-3
    zg = 0.400
    gy = {k: v[0] * u for k, v in GIRDER.items()}
    A, B = "A" in halves, "B" in halves
    xa0, xs, xb1 = X_A[0] + T_END / 2, XS, X_B[1] - T_END / 2
    fx = [q for q, _ in L.GEN_FEET], [q for q, _ in L.GB_FEET]
    feat_a = [xa0, xs, *LEG_X, *CROSS_A, *ANCHOR_A, *LIFT_A, *fx[0], *fx[1], *PED_X, X_FIX]
    feat_b = [xs, xb1, *CROSS_B, *ANCHOR_B, *LIFT_B, *[q for q, _ in PLENUM_FEET + COLLECTOR_FEET]]
    if isinstance(support, list):
        feat_a += [q for q, _ in support if q < xs]
        feat_b += [q for q, _ in support if q > xs]
    rng = lambda pts, a, b: sorted({round(q, 3) for q in pts if a <= q <= b})
    f.group = {}
    lat = 0.575e3 if "enclosure" in carry else 0.0                     # enclosure weight per metre on each side
    extra = f.extra = {"A": 0.0, "B": 0.0}

    def run(g, a, b, key, half, nsm=0.0, heat="cross"):
        t = HEAT[heat]
        el = f.line([(q * u, gy[g], zg) for q in rng(feat_a if half == "A" else feat_b, a, b)], S[key], f"{g}{half}", nsm=nsm, dt=t[0], grad=t[1])
        f.group.setdefault(f"girder {g}{half}", []).extend(el)

    def across(x, pts, key, half, tag, nsm=0.0, heat="cross", z=zg):
        t = HEAT[heat]
        el = f.line([(x * u, y, z) for y in pts], S[key], tag, nsm=nsm, dt=t[0], grad=t[1])
        f.group.setdefault(tag, []).extend(el)

    # ribs, tank plate, deck and pipe are spread along the girders so that each half weighs what the drawing says
    small = {"A": 200.0, "B": 80.0} if _extra is None else _extra
    if A:
        run(1, xa0, xs, "edge", "A", lat + small["A"], "1")
        run(2, xa0, xs, "main", "A", small["A"], "2A")
        run(3, CROSS_A[6], xs, "main", "A", small["A"], "3A")
        run(4, xa0, xs, "edge", "A", lat + small["A"], "4")
        across(xa0, [gy[1], gy[2], 0.35, 1.05, gy[4]], "end", "A", "end plate")
        for y in (0.35, 1.05):
            f.line([(xa0 * u, y, zg), (CROSS_A[0] * u, y, zg)], S["diaphragm"], "diaphragm")
        m_oil = oil_volume(OIL_MAX) * OIL_RHO if oil else 0.0
        wid = gy[4] - gy[2]
        share = np.array([(CROSS_A[min(i + 1, 6)] - CROSS_A[max(i - 1, 0)]) / 2 for i in range(7)])
        share = share / share.sum()
        for i, x in enumerate(CROSS_A):
            yy = [gy[2], 0.35, 1.05, gy[4]] if i == 0 else [gy[2], gy[4]] if i < 6 else [gy[2], gy[3], gy[4]]
            across(x, yy, "feet" if i in (2, 3, 4) else "tank" if i in (1, 5) else "cross", "A", "cross member, tank" if i < 7 else "cross member, driven", nsm=m_oil * share[i] / wid if i < 7 else 0.0,
                   heat="tank" if i < 7 else "cross")
            z = (Z0 + OUT_TOP) / 2 * u                                 # outriggers sit lower than the girder axis
            el = f.line([(x * u, y, z) for y in (gy[1], gy[2])], S["out"], "outrigger")
            f.group.setdefault("outrigger", []).extend(el)
            for g in (1, 2):
                f.rigid(f.node(x * u, gy[g], z), f.node(x * u, gy[g], zg))
        # gearbox plinths on girders 2 and 3
        xs_p = sorted({CROSS_A[6], PED_X[1], *[q for q, _ in L.GB_FEET]})
        for g, yf in ((2, -0.330), (3, 1.240)):
            el = f.line([(q * u, yf, 0.98) for q in xs_p], S["plinth"], "plinth", hmax=9, dt=HEAT["plinth"][0])
            f.group.setdefault("plinth", []).extend(el)
            for q in xs_p:
                f.rigid(f.node(q * u, yf, 0.98), f.node(q * u, gy[g], zg))
        for q in sorted({q for q, _ in L.GB_FEET}):
            f.line([(q * u, -0.330, 0.98), (q * u, 1.240, 0.98)], S["tie"], "tie")
    if B:
        run(1, xs, xb1, "edge", "B", lat * 0.75 + small["B"], "1")
        run(2, xs, G2B_END, "main", "B", small["B"], "2B")
        run(3, xs, xb1, "main", "B", small["B"], "3B")
        run(4, xs, xb1, "edge", "B", lat * 0.75 + small["B"], "4")
        across(xb1, [gy[1], -0.425, 0.425, gy[3], gy[4]], "end", "B", "end plate")
        for y in (-0.425, 0.425):
            f.line([(CROSS_B[-1] * u, y, zg), (xb1 * u, y, zg)], S["diaphragm"], "diaphragm")
        for x in CROSS_B:
            if x in BOXES:
                across(x, [gy[1], -0.9, 0.9, gy[3], gy[4]], "box", "B", "box cross girder", nsm=60)
            else:
                across(x, [gy[1], gy[2], gy[3], gy[4]] if x <= G2B_END else [gy[1], -0.425, 0.425, gy[3], gy[4]] if x == CROSS_B[-1] else [gy[1], gy[3], gy[4]], "cross", "B", "cross member, turbine", nsm=80)
    across(xs, [gy[1], gy[2], gy[3], gy[4]], "splice" if A and B else "end", "S", "splice plates")

    # ------------------------------------------------ machines
    f.machine = {}
    girder_node = lambda x, g: f.node(x * u, gy[g], zg)

    def put(name, m, cg, inertia, feet, k):
        """Rigid machine on springs. feet: [(x, y, z, girder node it stands on)] in mm."""
        c = f.node(*cg, new=True)
        f.mass(c, m, inertia)
        ties = []
        for x, y, z, base in feet:
            a, b = f.node(x * u, y * u, z * u, new=True), f.node(x * u, y * u, z * u, new=True)
            f.rigid(a, c)
            f.rigid(b, base)
            ties.append(f.spring(a, b, k(x) if callable(k) else k, name))
        f.machine[name] = dict(node=c, ties=ties, feet=[(x, y) for x, y, *_ in feet], mass=m)

    slab = lambda m, a, b, c: (m * (b * b + c * c) / 12, m * (a * a + c * c) / 12, m * (a * a + b * b) / 12)
    if A and "generator" in carry:
        shaft = None
        m = WEIGHT["generator"] + 350
        if rotor:
            from . import train
            shaft, x1, x2, _, _ = train.generator_rotor()
            m = WEIGHT["generator"] + 350 - shaft.mass
        from . import feet
        body = feet.generator_body()["stator" if rotor else "all"]            # mass, centre and inertia as drawn, scaled to the design weight
        c = f.node(*body["cg"], new=True)
        f.mass(c, m, [q * m / body["mass"] for q in body["inertia"]])
        pads, links = [], []
        for spots, k in generator_feet():
            top, low = [], []
            for x, y, g in spots:
                a, b = f.node(x * u, y * u, L.GEN_FEET_Z * u, new=True), f.node(x * u, y * u, L.GEN_FEET_Z * u, new=True)
                f.rigid(a, c)
                f.rigid(b, girder_node(x, g))
                top.append(a); low.append(b)
                pads.append((x, y))
            links.append(f.link(top, low, k, "generator"))
        f.machine["generator"] = dict(node=c, ties=[], links=links, feet=pads, mass=m)
        if rotor:
            film = json.loads(BASIS.read_text())["lateral"]["generator"]["bearing"]
            xr = L.GEN_SHAFT_X[0] * u + shaft.x
            ns = [f.node(x, 0.7, 1.95, new=True) for x in xr]
            d, sg = [], []
            for n in ns:                                               # shaft model order: side, up, slope of side, slope of up
                d += [6 * n + 1, 6 * n + 2, 6 * n + 5, 6 * n + 4]
                sg += [1, 1, 1, -1]
                f.support(n, (1e9, 0, 0, 1e9, 0, 0), "shaft end float")
            f.matrix(d, shaft.K, shaft.M, sg)
            f.shaft = dict(nodes=ns, x=xr, bearings=[], film=film)
            kf = np.array(film["K"]) * 1e6
            for xb in (x1, x2):
                a, b = ns[shaft.node(xb)], f.node(xr[shaft.node(xb)], 0.7, 1.95, new=True)
                f.rigid(b, f.machine["generator"]["node"])
                cf = np.array(film["C"]) * 1e3
                f.spring(a, b, (0, kf[0, 0], kf[1, 1]), "oil film", c=(0, cf[0, 0], cf[1, 1]))
                f.shaft["bearings"].append((a, b))
    if A and "gearbox" in carry:
        m = WEIGHT["gearbox"] + 500
        put("gearbox", m, (0.0, 0.5, 1.9), slab(m, 1.39, 1.75, 1.53), [(x, y, L.GB_FEET_Z, girder_node(x, 2 if y < 0 else 3)) for x, y in L.GB_FEET], (1.0e9, 1.0e9, 2.5e9))
    if B and "engine" in carry:
        m, b_ = WEIGHT["engine"] + 150, ENGINE_BODY
        c = f.node(*b_["cg"], new=True)
        f.mass(c, m, [q * m / b_["mass"] for q in b_["inertia"]])
        ties = []
        for sg in (-1, 1):
            for nm in ("front", "rear"):
                x, y, z = MOUNT[nm]
                a, b = f.node(x * u, sg * y * u, z * u, new=True), f.node(x * u, sg * y * u, z * u, new=True)
                f.rigid(a, c)
                f.rigid(b, f.node(x * u, sg * 0.9, zg))
                if nm == "front":
                    k = (MOUNT["fx"], MOUNT["fy_right" if sg > 0 else "fy_left"], MOUNT["fz"])
                else:                                                          # a link only pushes and pulls along its length
                    splay, k_l = rear_link()
                    t = math.radians(splay)
                    v = np.array([0.0, sg * math.sin(t), -math.cos(t)])
                    k = np.zeros((6, 6))
                    k[:3, :3] = k_l * np.outer(v, v) + np.diag([1e6, 0.0, 0.0])
                ties.append(f.spring(a, b, k, "engine"))
        f.machine["engine"] = dict(node=c, ties=ties, feet=[MOUNT["front"][:2], MOUNT["rear"][:2]], mass=m)
    if B and "plenum" in carry:
        put("plenum", WEIGHT["plenum"], (1.63, 0, 2.2), slab(WEIGHT["plenum"], 1.1, 2.5, 2.5), [(x, y, Z1, girder_node(x, 1 if y < 0 else 3)) for x, y in PLENUM_FEET], K_BOX)
    if B and "exhaust" in carry:
        put("exhaust", WEIGHT["exhaust"], (6.0, 0, 2.3), slab(WEIGHT["exhaust"], 2.0, 2.5, 2.9), [(x, y, Z1, girder_node(x, 1 if y < 0 else 3)) for x, y in COLLECTOR_FEET], K_EXH)

    # ------------------------------------------------ supports
    if soil:
        blk = f.node(*soil["cg"], new=True)
        f.mass(blk, soil["mass"], soil["inertia"])
        under = f.node(*soil["base"], new=True)
        f.rigid(under, blk)
        f.support(under, soil["k"], tag="soil", c=soil["c"])
        f.machine["block"] = dict(node=blk, ties=[], feet=[], mass=soil["mass"])

    def ground(x, g, dy, k, **kw):
        n = f.node(x * u, gy[g] + dy, Z0 * u, new=True)
        f.rigid(n, girder_node(x, g))
        if soil:
            m = f.node(x * u, gy[g] + dy, Z0 * u, new=True)
            f.rigid(m, blk)
            return f.spring(m, n, k, kw.get("tag", ""))
        return f.support(n, k, **kw)
    grout = lambda x, g: seat_stiffness(x, g) or K_GROUT
    if support == "anchor":
        for half, xs_ in (("A", ANCHOR_A), ("B", ANCHOR_B)):
            if half in halves:
                for x in xs_:
                    for g, dy in ((1, -0.06), (4, 0.06)):
                        ground(x, g, dy, (K_SIDE, K_SIDE, grout(x, g)), tag=f"anchor {g} {x:.0f}", mu=MU_SLIDE, preload=PRELOAD)
        for g, x in INNER + LEGS:
            if ("A" if x < XS else "B") in halves:
                ground(x, g, 0.0, (K_SIDE, K_SIDE, grout(x, g)), tag=f"inner {g} {x:.0f}", lift=True, mu=MU_SLIDE)
        if A:
            for g in (1, 4):
                ground(X_FIX, g, 0.0, (3e9, 1e6, 1e3), tag=f"fixed point {g}")
            n = f.node(xa0 * u, GUIDES[0][1] * u, Z0 * u, new=True)
            f.rigid(n, f.node(xa0 * u, gy[2], zg))
            if not soil:
                f.support(n, (0, 1.5e9, 0), "guide, generator end")
        if B:
            n = f.node(xb1 * u, GUIDES[1][1] * u, Z0 * u, new=True)
            f.rigid(n, f.node(xb1 * u, gy[1], zg))
            if not soil:
                f.support(n, (0, 1.5e9, 0), "guide, exhaust end")
    elif support == "lift":
        for x in (LIFT_A if halves == "A" else LIFT_B):
            for g, dy in ((1, -0.37), (4, 0.37)):
                ground(x, g, dy, (2e5, 2e5, 5e7), tag=f"trunnion {g} {x:.0f}")
    else:
        for x, g in support:
            ground(x, g, 0.0, (2e7, 2e7, 5e7), tag=f"bolster {g} {x:.0f}", lift=True)
    f.assemble()
    cad = cad_mass()
    if _extra is None and cad:
        base = {}
        for h in halves:
            bare = model(h, carry=(), support=support if support in ("anchor", "lift") else "lift", oil=False, sections=sections, _extra={"A": 0.0, "B": 0.0})
            run_len = sum(b_ - a_ for g_, a_, b_ in girder_runs() if (b_ < XS + 1) == (h == "A")) / 1000
            base[h] = (cad[h]["mass"] - bare.total_mass) / run_len
        return model(halves, carry, support, oil, sections, rotor, soil, _extra=dict({"A": 0.0, "B": 0.0}, **base))
    return f


# ================================================================ load cases
def loads():
    """Torques and thrusts from the package calculations, N m and N. Signs: vector along +X."""
    b = json.loads(BASIS.read_text())
    t1 = b["gear"]["loads"]["t1"]
    t2 = b["gear"]["loads"]["t2"] * b["gear"]["efficiency"]
    pk = b["points"]["peak"]
    r5 = pk["extra"]["r5"] * 1000
    area = math.pi * (0.600**2 - 0.360**2)
    v = pk["w_exh"] * r5 * pk["t"]["5"] / (pk["p"]["5"] * 1000 * area)
    thrust = pk["w_exh"] * v + (pk["p"]["5"] - 101.325) * 1000 * area
    f = b["faults"]
    return dict(engine=t1, gearbox=-(t1 + t2), generator=t2, thrust=thrust, rated=b["rated_torque"], fault=max(f[k]["airgap"] for k in f) * b["rated_torque"],
                fault_mesh=max(f[k]["mesh"] for k in f), xdpp=b["generator"]["xdpp"], pf=b["generator"]["pf"])


def steady(f, q, k_gear=1.0):
    """Torque reactions of the running machines on the skid. The three add up to almost nothing: the skid carries them between machines."""
    m = f.machine
    p = []
    if "generator" in m:
        p.append((m["generator"]["node"], (0, 0, 0, q["generator"] * k_gear, 0, 0)))
    if "gearbox" in m:
        p.append((m["gearbox"]["node"], (0, 0, 0, q["gearbox"] * k_gear, 0, 0)))
    if "engine" in m:
        p.append((m["engine"]["node"], (-q["thrust"], 0, 0, q["engine"] * k_gear, 0, 0)))
    if "exhaust" in m:
        p.append((m["exhaust"]["node"], (q["thrust"], 0, 0, 0, 0, 0)))
    return f.point(p)


def fault_response(f, q, n=70, zeta=0.03, t_end=0.5):
    """Line to line short circuit at the generator terminals, solved in time on the skid's own modes.
    Returns the largest force on one generator foot against the same torque applied slowly, and the foot forces."""
    hz, v = f.modes(n)
    w = 2 * np.pi * hz
    we, amp = 2 * np.pi * 60, q["rated"] / (q["xdpp"] * q["pf"])
    dt = 1 / 60 / 400
    t = np.arange(0, t_end, dt)
    tq = amp * np.sqrt(3) / 2 * (np.exp(-t / 0.12) * np.sin(we * t) - 0.5 * np.exp(-t / 0.06) * np.sin(2 * we * t))
    node = f.machine["generator"]["node"]
    g = v[6 * node + 3]                                               # twist about X at the frame
    wd = w * math.sqrt(1 - zeta**2)
    ex, c, s_ = np.exp(-zeta * w * dt), np.cos(wd * dt), np.sin(wd * dt)
    y, yd = np.zeros(n), np.zeros(n)
    hist = np.zeros((len(t), n))
    for k in range(1, len(t)):                                        # exact step for piecewise constant force
        p = g * (tq[k] + tq[k - 1]) / 2
        ys = p / w**2
        a, b = y - ys, (yd + zeta * w * (y - ys)) / wd
        y, yd = ys + ex * (a * c + b * s_), ex * (-(a * wd * s_) + b * wd * c - zeta * w * (a * c + b * s_))
        hist[k] = y
    lk = f.machine["generator"]["links"]
    per = np.array([np.concatenate([f.link_force(i, v[:, m])[:, 2] for i in lk]) for m in range(n)])          # upward force in each foot, per mode
    feet = (hist @ per).T
    peak = abs(feet).max(axis=1)
    slow = abs((g / w**2) @ per) * abs(tq).max()
    return dict(peak_torque=float(abs(tq).max()), factor=float(peak.max() / slow.max()), foot=peak.tolist(), slow=slow.tolist())


def fault_uplift():
    """Largest pull on an anchor bolt in a generator short circuit, N, for the left and the right row."""
    q, f = loads(), model()
    fd = fault_response(model(rotor=True), q)
    out = {1: 0.0, 4: 0.0}
    for sg in (1, -1):
        p = f.point([(f.machine["generator"]["node"], (0, 0, 0, sg * fd["peak_torque"] * max(1.0, fd["factor"]), 0, 0)), (f.machine["gearbox"]["node"], (0, 0, 0, q["gearbox"] * q["fault_mesh"], 0, 0))])
        r = f.solve(f.body(az=-GRAV) + p, acc=(0, 0, -GRAV))
        for s, x in zip(f.sup, r.R):
            if s["tag"].startswith("anchor"):
                g = int(s["tag"].split()[1])
                out[g] = max(out[g], -float(x[2]))
    return out


ZG = 1.95
FLANGES = dict(ls=((-1.325, 0.7, ZG), "generator", (-0.825, 0.7, ZG), "gearbox"), hs=((2.290, 0.0, ZG), "engine", (0.790, 0.0, ZG), "gearbox"))


def coupling_shift(f, r1, r0, growth=None):
    """Movement of the two shaft ends at each coupling between two solutions: offset across the gap (mm) and angle (mrad)."""
    out = {}
    for c, (p, m1, q, m2) in FLANGES.items():
        a, b = f.machine[m1]["node"], f.machine[m2]["node"]
        d = (r1.point(a, p) - r0.point(a, p)) - (r1.point(b, q) - r0.point(b, q))
        ra, rb = r1.at(a)[3:] - r0.at(a)[3:], r1.at(b)[3:] - r0.at(b)[3:]
        g = (growth or {}).get(m1, 0.0) - (growth or {}).get(m2, 0.0)
        out[c] = dict(axial=d[0] * 1e3, side=d[1] * 1e3, up=d[2] * 1e3 + g, tilt=(ra - rb)[1] * 1e3, yaw=(ra - rb)[2] * 1e3)
    return out


def depth_growth():
    """Vertical growth of the steel under each machine, mm: the frame model has no depth of its own, so this is added by hand."""
    a = ALPHA
    gen = (Z1 - Z0) * a * (HEAT["2A"][0] + HEAT["4"][0]) / 2
    gbx = (Z1 - Z0) * a * HEAT["3A"][0] + (L.GB_FEET_Z - Z1) * a * HEAT["plinth"][0]
    return dict(generator=gen, gearbox=gbx, engine=(Z1 - Z0) * a * HEAT["cross"][0])


def worst(f, r, omega=1.67):
    """Highest stress and AISC 360 ratio in each group of members."""
    grp = {}
    for vm, e, end, *F in r.table():
        el = f.el[e]
        u = asd_ratio(el["sec"], F, el["fy"], omega)
        g = grp.setdefault(el["sec"].name, dict(stress=0.0, ratio=0.0))
        g["stress"], g["ratio"] = max(g["stress"], vm / 1e6), max(g["ratio"], u)
    return grp


def sag(f, r, nodes=None):
    """Largest vertical movement of the steel relative to a straight line through the supports is not needed on a grouted skid;
    this is the plain largest downward movement, mm."""
    keep = [e[k] for e in f.el for k in ("i", "j")]
    return -min(r.u[6 * n + 2] for n in keep) * 1e3


def lift_case(half, carry, factor=1.35):
    f = model(half, carry=carry, support="lift", oil=False)
    g = (0, 0, -GRAV * factor)
    r = f.solve(f.body(az=g[2]), acc=g)
    hook = [q[2] for s, q in zip(f.sup, r.R)]
    return f, r, hook


def road_case(half, carry, side=0.5):
    cg = -3013.0 if half == "A" else 4190.0
    step = 1400.0 if half == "A" else 1000.0
    axles = [cg + step * (i - 2.5) for i in range(6)]
    f = model(half, carry=carry, support=[(x, g) for x in axles for g in (1, 4)], oil=False)
    out = []
    for sg in (1, -1):
        a = (0, sg * side * GRAV, -GRAV)
        out.append(f.solve(f.body(*a), acc=a))
    return f, out, axles


# ================================================================ vibration
def shares(f, hz, v, least=0.12):
    """Which machine moves in each mode: [(Hz, name, direction, share of the mode's kinetic energy)]."""
    out = []
    for k in range(len(hz)):
        best = ("steelwork", "", 0.0)
        for nm, q in f.machine.items():
            a = v[6 * q["node"]:6 * q["node"] + 3, k]
            e = q["mass"] * float(a @ a)
            if e > best[2]:
                best = (nm, "XYZ"[int(np.argmax(abs(a)))], e)
        if hasattr(f, "shaft"):
            n = np.array(f.shaft["nodes"])
            u = np.r_[v[6 * n + 1, k], v[6 * n + 2, k]]
            e = float(u @ u) * WEIGHT["generator"] * 0.383 / len(n)
            if e > max(best[2], 0.3):
                best = ("generator rotor", "", e)
        out.append((float(hz[k]), *best) if best[2] >= least else (float(hz[k]), "steelwork", "", best[2]))
    return out


AXES = ("lengthwise", "sideways", "up and down", "rolling", "pitching", "yawing")


def damped_table(f):
    """Damped modes as [dict(hz, af, share, motion)]: af is the amplification factor (API 684), share the part of the mode's movement
    energy in each machine and in the generator's rotor, motion what the generator frame or gearbox mostly does."""
    out = []
    diag = f.M.diagonal()
    for hz, af, q in f.damped_modes():
        Mq = f.M @ q
        tot = float((q.conj() @ Mq).real)
        part = lambda ns: float(sum((q[6 * n:6 * n + 6].conj() @ Mq[6 * n:6 * n + 6]).real for n in ns)) / tot
        share = {k: part([m["node"]]) for k, m in f.machine.items()}
        share["rotor"] = part(f.shaft["nodes"])
        n = f.machine[max(("generator", "gearbox"), key=lambda k: share.get(k, 0.0))]["node"]
        out.append(dict(hz=hz, af=af, share=share, motion=AXES[int(np.argmax(diag[6 * n:6 * n + 6] * abs(q[6 * n:6 * n + 6]) ** 2))]))
    return out


def feet_modes(table):
    """From the damped modes: the rotor's own critical speed, and every sharp mode (amplification above 2.5) in which the generator
    frame or the gearbox has a tenth or more of the movement, turning included."""
    crit = next(m for m in table if m["share"]["rotor"] > 0.5)
    sharp = [m for m in table if m is not crit and m["af"] > 2.5 and max(m["share"].get("generator", 0.0), m["share"].get("gearbox", 0.0)) >= 0.10]
    return crit, sharp


def running_vibration(f, eta=0.03):
    """Forced vibration of the skid with every rotor at balance grade G2.5 (ISO 21940), mm/s rms.
    f must be built with rotor=True and have had its modes found. Returns the largest velocity at the machines and on the steel."""
    b = json.loads(BASIS.read_text())
    out = {}
    m, w = b["lateral"]["generator"]["mass"], b["speeds"]["gen"] * math.pi / 30
    ue = 2.5e-3 / w * m / 2                                            # kg m in each of two planes
    x, nodes = f.shaft["x"], f.shaft["nodes"]
    mid = (x[0] + 0.68 + x[0] + 4.22) / 2
    pl = [nodes[int(np.argmin(abs(x - (mid + d))))] for d in (-0.5, 0.5)]
    steel = np.array(sorted({e[k] for e in f.el for k in ("i", "j")}))

    def rms(u, w_, n):
        q = u[6 * n:6 * n + 3]
        return float(np.sqrt((abs(q) ** 2).sum() / 2) * w_ * 1e3)

    def spin(n, amp, w_):
        p = np.zeros(f.K.shape[0], complex)
        p[6 * n + 1], p[6 * n + 2] = amp * w_**2, -1j * amp * w_**2
        return p
    worst_g = {}
    for s2 in (1, -1):                                                 # both planes together, then opposed
        u = f.harmonic(spin(pl[0], ue, w) + s2 * spin(pl[1], ue, w), w / 2 / math.pi, eta)
        for nm, val in [("generator bearing housings", max(rms(u, w, b_) for _, b_ in f.shaft["bearings"])), ("steel", max(rms(u, w, n) for n in steel)),
                        *[(k, rms(u, w, q["node"])) for k, q in f.machine.items()]]:
            worst_g[nm] = max(worst_g.get(nm, 0.0), val)
    out["30"] = worst_g
    #  the same with the natural frequencies up to 20 % off, or the speed 20 % off, whichever is worse: one sweep from 24 to 37.5 Hz
    F = np.column_stack([spin(pl[0], ue, w) + s2 * spin(pl[1], ue, w) for s2 in (1, -1)])
    spread = []
    for hz in np.arange(24.0, 37.6, 0.5):
        u = f.harmonic(F, hz, eta)
        k = max(hz / 30, (hz / 30) ** 2 if hz > 30 else 0.0)
        spread.append((max(float(np.sqrt((abs(u[6 * b_:6 * b_ + 3, c]) ** 2).sum() / 2)) for _, b_ in f.shaft["bearings"] for c in (0, 1)) * w * 1e3 * k, float(hz)))
    out["spread"] = max(spread)
    w = b["speeds"]["lp"] * math.pi / 30
    un = {"gearbox": b["lateral"]["pinion"]["mass"] * 2.5e-3 / w, "engine": 400.0 * 2.5e-3 / w}     # 400 kg: LP rotor, estimate
    tot = {}
    for nm, me in un.items():
        for sp_ in (w * 0.97, w, w * 1.03):                            # the peak may sit a little to either side
            u = f.harmonic(spin(f.machine[nm]["node"], me, sp_), sp_ / 2 / math.pi, eta)
            for k, val in [("steel", max(rms(u, sp_, n) for n in steel)), *[(k, rms(u, sp_, q["node"])) for k, q in f.machine.items()]]:
                tot.setdefault(k, {})[nm] = max(tot.get(k, {}).get(nm, 0.0), val)
    out["83.5"] = {k: math.hypot(*v.values()) for k, v in tot.items()}
    return out


# ================================================================ connections, hand calculations
def tower_pad(q):
    """Worst front engine tower on its pad: thrust, gas torque, weight and 0.3 g or a short circuit, all bent down through the height of the
    trunnion. The helpful part of the weight is taken as 0.6. Returns the pull and shear on one of its four M30, and the pad bending stress."""
    m, h, wide = (WEIGHT["engine"] + 150) * GRAV, 1.95 - Z1 / 1000, 1.8
    front = (TOWERS[-1][0] - 3700.0) / (TOWERS[-1][0] - TOWERS[0][0])                  # share of the weight on the front pair
    out = []
    for nm, ax, ay, k in (("earthquake lengthwise", 0.3, 0.0, 1.0), ("earthquake sideways", 0.0, 0.3, 1.0), ("generator short circuit", 0.0, 0.0, q["fault_mesh"])):
        fx, fy = (abs(q["thrust"]) + ax * m) / 2, ay * m * front              # the left trunnion slides, so the right tower takes all the side load
        up = abs(q["engine"]) * k * front / wide - 0.6 * m * front / 2
        pull = max(up, 0) / 4 + (fx + fy) * h / (2 * 0.3)
        out.append((pull, math.hypot(fx, fy) / 4, nm, fx, up))
    T, V, nm, fx, up = max(out)
    return dict(pull=T, shear=V, case=nm, fx=fx, plate=T * 0.033 / (0.12 * T_PAD_CALC**2 / 6))


def rear_tower_bolts():
    """Each rear engine tower on its two front M30 only (the enclosure's floor rail covers the aft holes): largest pull on one bolt, N, and the
    uplift. The link stands 154 mm aft of the bolts, so an uplift levers on the front edge of the base."""
    m, t = (WEIGHT["engine"] + 150) * GRAV, math.radians(rear_link()[0])
    share = (ENGINE_BODY["cg"][0] - 3.210) / 1.530
    rest = 0.6 * m * share / 2
    up = max(0.5 * m * share / (2 * math.tan(t)), 0.2 * 114e3 / 1.28) - rest               # 0.5 g sideways, or a jammed shaft with a fifth of its torque at the back
    return up * (4744.5 - 4540.0) / (4590.0 - 4540.0) / 2, up


T_PAD_CALC = 0.060                        # m, thickness of the machined insert under a tower


def splice_forces(f, r):
    """Largest bolt pull and side load at the splice, from the forces in each girder where it meets the splice plates."""
    ys = {g: [d for d in ((-200, -95, 95) if g == 1 else (-95, 95, 200) if g == 4 else (-95, 95))] for g in (1, 2, 3, 4)}
    zs = (140.0, 250.0, 550.0, 660.0)
    worst_t = worst_v = 0.0
    for e, el in enumerate(f.el):
        for g in (1, 2, 3, 4):
            if el["tag"] == f"{g}A" and abs(f.P[el["j"]][0] - 1.0) < 1e-6:
                N, Vy, Vz, T, My, Mz = r.forces(e)[1]
                pts = [(y / 1000, (z - 400) / 1000) for y in ys[g] for z in zs]
                yb = sum(y for y, _ in pts) / len(pts)
                iz, iy = sum(z * z for _, z in pts), sum((y - yb) ** 2 for y, _ in pts)
                worst_t = max(worst_t, max(N / len(pts) + abs(My) * abs(z) / iz + abs(Mz) * abs(y - yb) / iy for y, z in pts))
                worst_v = max(worst_v, math.hypot(Vy, Vz) / len(pts) + abs(T) * 0.28 / (iz + iy))
    return worst_t, worst_v


def trunnion_stress(p, od=0.2191, idd=0.1391, arm=0.100, span=0.270, plate=0.020):
    """Sling load p in N, carried arm outside the outer plate. Returns bending plus shear in the tube and bearing on the outer plate, MPa."""
    i = math.pi / 64 * (od**4 - idd**4)
    a = math.pi / 4 * (od**2 - idd**2)
    vm = math.hypot(p * arm * od / 2 / i, math.sqrt(3) * 2 * p / a)
    return vm / 1e6, p * (1 + arm / span) / (od * plate) / 1e6


def chair_plate(p, g=0.204, f_=0.090, d=0.042, allow=172e6):
    """AISI E-1 chair top plate: thickness needed in metres for bolt load p. g: gap between ribs, f_: plate edge to hole edge."""
    return math.sqrt(p / (allow * f_) * (0.375 * g - 0.22 * d))


def panel(q, b, t, a=None, e=200e9):
    """Clamped rectangular plate, short side b, thickness t, pressure q. Returns stress in MPa and deflection in mm (Roark table 11.4)."""
    r = min((a or 1e9) / b, 2.5)
    b1 = np.interp(r, [1, 1.2, 1.4, 1.6, 1.8, 2, 2.5], [0.3078, 0.3834, 0.4356, 0.4680, 0.4872, 0.4974, 0.5])
    al = np.interp(r, [1, 1.2, 1.4, 1.6, 1.8, 2, 2.5], [0.0138, 0.0188, 0.0226, 0.0251, 0.0267, 0.0277, 0.0284])
    return b1 * q * b**2 / t**2 / 1e6, al * q * b**4 / (e * t**3) * 1e3


def net_sag(f, r):
    """Bending of a lifted skid between its trunnions: largest drop below the plane of the four lifting points, mm."""
    P = np.array([f.P[s["n"]] for s in f.sup])
    dz = np.array([r.u[6 * s["n"] + 2] for s in f.sup])
    A = np.c_[np.ones(len(P)), P[:, 0], P[:, 1]]
    c = np.linalg.lstsq(A, dz, rcond=None)[0]
    n = np.array(sorted({e[k] for e in f.el for k in ("i", "j")}))
    d = r.u[6 * n + 2] - (c[0] + c[1] * f.P[n, 0] + c[2] * f.P[n, 1])
    return float(abs(d).max() * 1e3)


# ================================================================ everything together
def analyse():
    """Run every load case once. Returns plain numbers for the checks and the report."""
    out = dict(validation=validate(show=False))
    q = out["loads"] = loads()
    f = model()
    wt, acc = f.body(az=-GRAV), (0, 0, -GRAV)
    r0 = f.solve(wt, acc=acc)
    r1 = f.solve(wt + steady(f, q), thermal=True, acc=acc)
    r1t = f.solve(wt + steady(f, q), acc=acc)
    top = lambda w_: max(w_.items(), key=lambda z: z[1]["ratio"])
    out["mass"] = f.total_mass
    out["weight"] = dict(top=top(worst(f, r0)), foot={m: [float(r0.at(b)[2] * 1e3) for b in [f.tie[t]["b"] for t in k["ties"]] + [n for i in k.get("links", ()) for n in f.links[i]["b"]]] for m, k in f.machine.items()}, reactions=[(s["tag"], float(x[2])) for s, x in zip(f.sup, r0.R)])
    out["running"] = dict(top=top(worst(f, r1)), torque_only=top(worst(f, r1t)), couplings=coupling_shift(f, r1, r0, depth_growth()), couplings_torque=coupling_shift(f, r1t, r0),
                          growth=(float(min(r1.u[0::6]) * 1e3), float(max(r1.u[0::6]) * 1e3)), side={s["tag"]: (float(x[0]), float(x[1])) for s, x in zip(f.sup, r1.R)},
                          up=min((float(x[2]), s["tag"]) for s, x in zip(f.sup, r1.R) if s["tag"].startswith("anchor")), splice=splice_forces(f, r1))
    beside = lambda r: max(0.0, -min(float(x[2]) for s, x in zip(f.sup, r.R) if s["tag"].startswith("anchor") and float(s["tag"].split()[2]) in BOXES))      # pull on the anchors beside the engine
    out["tower_anchor"] = beside(r1)
    fr = model(rotor=True)
    hz, v = fr.modes(60)
    out["modes"] = shares(fr, hz, v)
    out["critical"], out["sharp"] = feet_modes(damped_table(fr))
    out["vibration"] = running_vibration(fr)
    n = fr.machine["engine"]["node"]
    me = np.array([fr.M[6 * n + a_, 6 * n + a_] for a_ in range(6)])
    out["engine_modes"] = [(float(hz[k]), AXES[int(np.argmax(me * v[6 * n:6 * n + 6, k] ** 2))]) for k in range(len(hz)) if (me * v[6 * n:6 * n + 6, k] ** 2).sum() >= 0.10]
    from . import exhbox
    out["box"] = exhbox.modes_on_skid()
    fd = out["fault"] = fault_response(fr, q)
    sc = []
    for sg in (1, -1):
        p = f.point([(f.machine["generator"]["node"], (0, 0, 0, sg * fd["peak_torque"] * max(1.0, fd["factor"]), 0, 0)), (f.machine["gearbox"]["node"], (0, 0, 0, q["gearbox"] * q["fault_mesh"], 0, 0)),
                     (f.machine["engine"]["node"], (0, 0, 0, q["engine"] * q["fault_mesh"], 0, 0))])
        r = f.solve(wt + p, acc=acc)
        out["tower_anchor"] = max(out["tower_anchor"], beside(r))
        feet = [float(q) for i in f.machine["generator"]["links"] for q in f.link_force(i, r.u)[:, 2]]
        sc.append(dict(top=top(worst(f, r)), uplift=max(0.0, -min(x[2] for s, x in zip(f.sup, r.R) if s["tag"].startswith("anchor"))), push=max(x[2] for x in r.R),
                       foot_pull=max(feet), foot_push=-min(feet), splice=splice_forces(f, r)))
    out["short"] = sc
    # earthquake 0.3 g on the bolted-down skid, worst of four directions, with the weight
    eq = []
    for ax, ay in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        a = (0.3 * GRAV * ax, 0.3 * GRAV * ay, -GRAV)
        r = f.solve(f.body(*a), acc=a)
        out["tower_anchor"] = max(out["tower_anchor"], beside(r))
        an = [(s, x) for s, x in zip(f.sup, r.R)]
        eq.append(dict(dir=(ax, ay), top=top(worst(f, r)), uplift=max(0.0, -min(x[2] for s, x in an if s["tag"].startswith("anchor"))), fixed=max(abs(x[0]) for s, x in an if s["tag"].startswith("fixed")),
                       guide=max(abs(x[1]) for s, x in an if s["tag"].startswith("guide")), slip=0.3 * GRAV * f.total_mass / sum(s["mu"] * max(x[2] + s["preload"], 0.0) for s, x in an if s["mu"])))
    out["quake"] = eq
    ALL_A, ALL_B = ("generator", "gearbox"), ("engine", "plenum", "exhaust")
    out["lift"] = []
    for half, carry in (("A", ALL_A), ("A", ("gearbox",)), ("A", ()), ("B", ALL_B), ("B", ())):
        f2, r2, hook = lift_case(half, carry)
        out["lift"].append(dict(half=half, carry=carry, mass=f2.total_mass, hook=[float(h) for h in hook], top=top(worst(f2, r2)), sag=net_sag(f2, r2)))
    out["road"] = []
    for half, carry in (("A", ALL_A), ("B", ALL_B)):
        f2, rr, ax = road_case(half, carry)
        for r2 in rr:
            out["road"].append(dict(half=half, axles=[float(r2.R[2 * k, 2] + r2.R[2 * k + 1, 2]) for k in range(6)], top=top(worst(f2, r2)), least=float(r2.R[:, 2].min()), x=ax))
    # bare skid jacked up at its two ends, the hardest thing the splice can be asked to do
    f3 = model(carry=(), oil=False, support=[(X_A[0] + 10, 1), (X_A[0] + 10, 4), (X_B[1] - 10, 1), (X_B[1] - 10, 4)])
    r3 = f3.solve(f3.body(az=-GRAV), acc=acc)
    out["jacked"] = dict(top=top(worst(f3, r3)), splice=splice_forces(f3, r3), sag=float(-r3.u[2::6].min() * 1e3), mass=f3.total_mass)
    return out


def record(c, a):
    """Write the checks. c is a Checks object, a the result of analyse()."""
    q = a["loads"]
    aisc = "Own 3D frame solver, AISC 360 chapter H, allowable strength (1.67)"
    c.add("Frame solver against textbook beam cases, worst error", max(abs(v / x - 1) for _, v, x, _ in a["validation"]) * 100, 0.5, "%", basis="Six closed-form cases: bending, shear, twist, heat, vibration")
    c.add("Member use, weight on the anchor points", a["weight"]["top"][1]["ratio"], 1.0, "of allowable", basis=aisc)
    c.add("Member use, full torque reactions with heat", a["running"]["top"][1]["ratio"], 1.0, "of allowable",
          basis=f"{aisc}. Gearbox {abs(q['gearbox'])/1000:.0f} kNm, generator {q['generator']/1000:.0f} kNm, engine {q['engine']/1000:.0f} kNm; worst in {a['running']['top'][0].lower()}, caused by uneven heating")
    c.add("Member use, generator short circuit", max(s["top"][1]["ratio"] for s in a["short"]), 1.0, "of allowable", basis=f"{aisc}. Air gap torque {a['fault']['peak_torque']/1000:.0f} kNm times dynamic factor {a['fault']['factor']:.2f}")
    c.add("Member use, four point lift, machines fitted", max(s["top"][1]["ratio"] for s in a["lift"]), 1.0, "of allowable", basis=f"{aisc}, 1.35 dynamic factor, driven half {a['lift'][0]['mass']/1000:.0f} t with generator and gearbox")
    c.add("Member use, road transport", max(s["top"][1]["ratio"] for s in a["road"]), 1.0, "of allowable", basis=f"{aisc}. 1.0 g down with 0.5 g sideways, six axle lines")
    c.add("Member use, 0.3 g earthquake", max(s["top"][1]["ratio"] for s in a["quake"]), 1.0, "of allowable", basis=aisc)
    ft = a["weight"]["foot"]["generator"]
    c.add("Difference in level between generator feet under weight", max(ft) - min(ft), 0.05, "mm", basis="Frame solver, before shimming")
    c.add("Bending of the driven half when lifted", a["lift"][0]["sag"], 2.0, "mm", basis="Below the plane of its four trunnions, machines fitted")
    sh = a["running"]["couplings"]
    for k, nm, gap, deg, who in (("ls", "low speed", 500.0, 0.05, "generator"), ("hs", "high speed", 1500.0, 0.10, "engine")):
        q_ = sh[k]
        full = (math.hypot(q_["side"], q_["up"]) / gap + math.hypot(q_["tilt"], q_["yaw"]) / 1000) * 1000
        cold = f"{abs(q_['up']):.2f} mm {'high' if q_['up'] < 0 else 'low'} and {abs(q_['side']):.2f} mm to the {'left' if q_['side'] > 0 else 'right'} (looking forward)"
        c.add(f"Angle at the {nm} coupling while warming up", full, math.radians(0.5) * 1000, "mrad",
              basis="Whole movement from cold to hot with torque; the coupling design allows 0.5 degrees at each disc pack")
        c.add(f"Angle at the {nm} coupling when hot, cold offsets set", 0.3 * full, math.radians(deg) * 1000, "mrad",
              basis=f"The {who} shaft is set {cold} of the gearbox shaft when cold, and heat brings it into line. Allows for the calculated movement being 30 % off; limit is the {deg} degrees the disc packs were fatigue checked at")
        c.note(f"Cold alignment, {nm} coupling: set the {who} shaft {cold} of the gearbox shaft, and turned {abs(q_['yaw']):.2f} mm per metre the other way from the calculated yaw. It moves {abs(q_['axial']):.2f} mm {'away from' if (q_['axial'] < 0) == (k == 'ls') else 'toward'} the gearbox when hot.")
    first = lambda *names: next(m for m in a["modes"] if m[1] in names)
    cr, sharp = a["critical"], a["sharp"]
    c.add("Generator rotor's critical speed on the real feet, distance below running speed", (1 - cr["hz"] / 30) * 100, 15.0, "%", "min",
          basis=f"{cr['hz']:.1f} Hz, amplification {cr['af']:.0f}: the rotor swinging sideways on its oil films. It runs above this speed by design and passes it while starting and stopping")
    near = min(sharp, key=lambda q: abs(q["hz"] / 30 - 1))
    c.add("Generator and gearbox on their feet, distance of the nearest sharp natural frequency from 30 Hz", abs(near["hz"] / 30 - 1) * 100, 20.0, "%", "min",
          basis="Every mode with an amplification factor above 2.5 (API 684), swaying and turning included: " + ", ".join(f"{q['hz']:.1f} Hz {q['motion']}" for q in sharp[:4])
                + ". Feet, frame, girders and grout from a solid finite element model of the drawing")
    m = first("plenum")
    c.add("First natural frequency, inlet plenum on the skid", m[0], 36.0, "Hz", "min", source="assumed", basis=f"20 % above 30 Hz. Needs {K_BOX[0]/1e6:.0f} kN/mm sideways at each plenum foot")
    near = min(a["engine_modes"], key=lambda q: abs(q[0] / 30 - 1))
    c.add("Engine on its mounts, distance of its nearest natural frequency from 30 Hz", abs(near[0] / 30 - 1) * 100, 20.0, "%", "min",
          basis=f"Drawn mounts, rear links splayed {rear_link()[0]:.0f} degrees, on the skid: " + ", ".join(f"{h_:.1f} Hz {d_}" for h_, d_ in a["engine_modes"] if h_ < 60) + ". The sideways mode is kept low on purpose")
    near = min(a["box"], key=lambda q: abs(q[0] / 30 - 1))
    c.add("Exhaust box on the skid, distance of its nearest natural frequency from 30 Hz", abs(near[0] / 30 - 1) * 100, 20.0, "%", "min",
          basis="Plate model of the whole box with the diffuser, on the skid model: " + ", ".join(f"{h_:.1f} Hz {d_}" for h_, d_, _ in a["box"] if h_ < 42) + ". The first one is the diffuser rocking in the front wall")
    vb = a["vibration"]
    c.add("Vibration of the skid steel at generator speed", vb["30"]["steel"], 1.4, "mm/s rms", basis="Forced response to ISO 21940 G2.5 unbalance, 3 % damping")
    c.add("Vibration of the generator bearing housings at 30 Hz", vb["30"]["generator bearing housings"], 2.3, "mm/s rms", basis="Same; ISO 20816-3 zone A for large machines on rigid supports")
    c.add("The same if the natural frequencies are up to 20 % off", vb["spread"][0], 4.5, "mm/s rms", basis=f"Worst of a sweep from 24 to 37.5 Hz, reached at {vb['spread'][1]:.1f} Hz; zone B, fit for long-term running")
    c.add("Vibration of the skid steel at engine speed", vb["83.5"]["steel"], 1.4, "mm/s rms", basis="G2.5 on pinion and LP rotor, speed swept 3 % each way because local plate modes lie close to 83.5 Hz")
    c.add("Vibration of the gearbox and engine at their feet", max(vb["83.5"][k] for k in ("gearbox", "engine")), 2.3, "mm/s rms", basis="Same")
    tp = tower_pad(q)
    c.add("Front engine tower bolts, pull on one M30", tp["pull"] / 1e3, 300 * 0.707, "kN", basis=f"{WEIGHT['engine']/1000:.1f} t engine, {tp['fx']/1e3:.0f} kN lengthwise on each front tower at trunnion height with thrust; worst with {tp['case']}. Class 8.8 in 60 mm of thread, AISC 360 allowable strength. Loss of a blade not included, for the engine maker to give")
    c.add("Front engine tower pad, plate bending", tp["plate"] / 1e6, 0.6 * 345, "MPa", basis="60 mm insert, bolts up to 33 mm outside the box webs")
    rt, ru = rear_tower_bolts()
    c.add("Rear engine tower on two bolts, pull on one M30", rt / 1e3, 300 * 0.707, "kN", basis=f"{max(ru, 0)/1e3:.0f} kN uplift from the link in 0.5 g sideways or with a jammed shaft, levered 4 to 1 over the front edge of the base; class 8.8, allowable strength")
    c.add("Rear engine tower base plate on two bolts, bending", max(ru, 0) * 0.1545 / (0.4 * 0.035**2 / 6) / 1e6, 0.6 * 345, "MPa", basis="35 mm base, 154 mm from the bolts to the link")
    c.add("Anchor bolts beside the engine towers, largest pull", a["tower_anchor"] / 1e3, PRELOAD / 1.5 / 1e3, "kN", basis="X 3210 and 4740 in running, short circuit and 0.3 g earthquake; preload 300 kN must stay 1.5 times larger")
    # anchors
    up = max(s["uplift"] for s in a["short"])
    as_ = 1121e-6
    c.add("Anchor bolt preload against uplift in a short circuit", PRELOAD / up, 1.5, "", "min", basis=f"M42 class 8.8 at {PRELOAD/1000:.0f} kN; uplift {up/1000:.0f} kN on the worst bolt")
    c.add("Anchor bolt stress at working tension", PRELOAD / as_ / 1e6, 0.6 * 640, "MPa", basis="Stress area 1,121 mm2, 60 % of yield")
    c.add("Anchor chair top plate thickness needed", chair_plate(PRELOAD) * 1000, 40.0, "mm", basis="AISI E-1 anchor chair formula, 172 MPa")
    c.add("Sideways load in a 0.3 g earthquake against friction", max(s["slip"] for s in a["quake"]), 1.0, "of grip", basis=f"Friction {MU_SLIDE} on bolt tension plus weight; guides and dowels not counted")
    push = max(s["push"] for s in a["short"])
    c.add("Pressure on the grout under a sole plate", (push + PRELOAD) / (0.38 * 0.36) / 1e6, 0.65 * 0.85 * 35, "MPa", basis=f"{push/1000:.0f} kN short circuit load plus bolt tension; limit is the concrete below, ACI 318")
    fx = max(max(s["fixed"] for s in a["quake"]), max(abs(v[0]) for k, v in a["running"]["side"].items() if k.startswith("fixed")))
    c.add("Fixed point dowels, shear", fx / 2 / (math.pi / 4 * 0.040**2) / 1e6, 0.4 * 650, "MPa", basis=f"{fx/1000:.0f} kN on two 40 mm dowels, 42CrMo4")
    gd = max(max(s["guide"] for s in a["quake"]), max(abs(v[1]) for k, v in a["running"]["side"].items() if k.startswith("guide")))
    c.add("End guides, bearing pressure", gd / (0.120 * 0.030) / 1e6, 50.0, "MPa", basis=f"{gd/1000:.0f} kN on a 120 x 30 face, greased steel")
    g0, g1 = a["running"]["growth"]
    c.add("Lengthwise growth at the skid ends against slot room", max(-g0, g1), 15.0, "mm", basis="48 x 72 slots round M42 bolts")
    # splice
    t_, v_ = max(a["running"]["splice"][0], a["jacked"]["splice"][0], *[s["splice"][0] for s in a["short"]]), max(a["running"]["splice"][1], a["jacked"]["splice"][1])
    c.add("Splice bolt pull, M36 class 10.9", t_ / 1000, 0.75 * 1000 * 1018e-6 * 1000 / 2, "kN", basis="AISC 360 J3, worst of heat, short circuit and the empty skid jacked at its two ends")
    c.add("Splice slip load, per bolt", v_ / 1000, 0.3 * 0.7 * 817 / 1.5, "kN", basis="Preloaded to 70 %, friction 0.3, factor 1.5; ten fitted bolts and dowels not counted")
    # lifting
    h = max(max(s["hook"]) for s in a["lift"])
    vm, br = trunnion_stress(h)
    c.add("Lifting trunnion stress", vm, 250 / 3, "MPa", basis=f"{h/1000:.0f} kN sling load with 1.35 dynamic factor; ASME BTH-1 design factor 3 on yield, A105")
    c.add("Trunnion bearing on the outer plate", br, 345 / 3 * 1.25, "MPa", basis="Same load, 20 mm plate")
    c.add("Heaviest axle line on the road", max(max(s["axles"]) for s in a["road"]) / 9810, 18.0, "t", basis="Driven half with generator and gearbox on six lines, modular trailer")
    # feet
    pull = max(s["foot_pull"] for s in a["short"])
    c.add("Generator sole plate weld, short circuit pull", pull / (2 * (SOLE[0] + SOLE[1]) * 1e-3 * 0.012 * 0.707) / 1e6, 0.3 * 490, "MPa", basis=f"{pull/1000:.0f} kN on one foot, 12 mm fillet all round, AWS D1.1")
    # tank, deck
    head = (L.BASE_TOP + 600 - TANK_Z[0]) / 1000
    q_t = OIL_RHO * GRAV * head
    s1, d1 = panel(q_t, 0.520, 0.006, 1.11)
    c.add("Oil tank floor stress in the filling test", s1, 250 / 1.67, "MPa", basis=f"{q_t/1000:.1f} kPa, oil 600 mm up the breather; 6 mm plate between stiffeners 520 mm apart, Roark")
    hb, tb = FLOOR_BAR[0] / 1000, FLOOR_BAR[1] / 1000
    ap, ab = 30 * 0.006 * 0.006, hb * tb                                # plate acting with the bar: 30 thicknesses wide
    yb = (ab * hb / 2 + ap * (hb + 0.003)) / (ab + ap)
    ib = tb * hb**3 / 12 + ab * (yb - hb / 2) ** 2 + ap * (hb + 0.003 - yb) ** 2
    c.add("Tank floor stiffener stress in the filling test", q_t * 0.520 * 1.11**2 / 8 * yb / ib / 1e6, 250 / 1.67, "MPa", basis="60 x 10 flat bar with the plate, 1.11 m span, taken as simply supported")
    s2, d2 = panel(q_t, 0.60, 0.006, 1.10)
    c.add("Oil tank wall stress in the filling test", s2, 250 / 1.67, "MPa", basis="Same head on the full 600 mm height")
    c.add("Oil in the tank at the normal level", oil_volume(OIL_NORMAL), 5.0, "m3", "min", basis="From the compartment shapes, sloped floor allowed for")
    i_b, s_b = 0.005 * 0.030**3 / 12, 0.005 * 0.030**2 / 6
    sp_ = 0.71
    m_u, m_p = 5000 * 0.030 * sp_**2 / 8, 1350 * sp_ / 4 / 3
    c.add("Grating bar stress", max(m_u, m_p) / s_b / 1e6, 230 / 1.67, "MPa", basis="5 kPa, or 1.35 kN on three bars, 710 mm span")
    s3, d3 = panel(5000 * 1.0, 0.925, 0.010, 1.82)
    c.add("Tank roof plate deflection, 5 kPa", d3, 0.925e3 / 200, "mm", basis="10 mm plate, 925 mm span, Roark")
    c.note(f"Generator {WEIGHT['generator']/1000:.0f} t, gearbox {WEIGHT['gearbox']/1000:.0f} t, engine {WEIGHT['engine']/1000:.1f} t, couplings 1 t, plenum 3 t, exhaust 6 t and enclosures 12 t are the weights given for the design.")
    c.note("Steel temperatures above the alignment day are assumed: 32 K beside the oil tank, 45 K for cross members in the oil, 20 K under the engine, 12 to 15 K at the outer girders.")
    c.note("Support stiffness 4,000 kN/mm per grouted sole plate and generator foot stiffness 4,000 kN/mm are estimates; the generator maker must confirm the feet.")
    c.note("Deck, tank and pan plates are left out of the frame model, which makes it slightly too flexible.")


def report(a):
    print("Solver against closed-form answers")
    for t, v, x, un in a["validation"]:
        print(f"  {t:50s} {v:12.4f}  exact {x:12.4f} {un:4s}  error {100*(v/x-1):+.3f} %")
    print(f"\nSkid with machines and oil: {a['mass']/1000:.1f} t")
    w = lambda t: f"{t[1]['stress']:.0f} MPa, {t[1]['ratio']:.2f} of allowable in {t[0].lower()}"
    print("  weight only:              ", w(a["weight"]["top"]), "; feet of the generator go down", np.round(a["weight"]["foot"]["generator"], 3).tolist(), "mm")
    print("  torque reactions:         ", w(a["running"]["torque_only"]))
    print("  torque reactions and heat:", w(a["running"]["top"]), f"; ends grow {a['running']['growth'][0]:.2f} and {a['running']['growth'][1]:+.2f} mm; least anchor load {a['running']['up'][0]/1000:.0f} kN at {a['running']['up'][1]}")
    for k, v in a["running"]["couplings"].items():
        print(f"    {k} coupling, cold to hot: ", {q: round(float(z), 3) for q, z in v.items()}, " torque alone:", {q: round(float(z), 3) for q, z in a["running"]["couplings_torque"][k].items()})
    fd = a["fault"]
    print(f"  short circuit: air gap torque {fd['peak_torque']/1000:.0f} kNm, dynamic factor {fd['factor']:.2f}")
    for s in a["short"]:
        print("    ", w(s["top"]), f"; bolt uplift {s['uplift']/1000:.0f} kN, support load {s['push']/1000:.0f} kN, foot {s['foot_pull']/1000:.0f} kN up / {s['foot_push']/1000:.0f} kN down")
    for s in a["quake"]:
        print(f"  0.3 g {s['dir']}:", w(s["top"]), f"; uplift {s['uplift']/1000:.0f} kN, fixed point {s['fixed']/1000:.0f} kN, guide {s['guide']/1000:.0f} kN, friction used {s['slip']:.2f}")
    for s in a["lift"]:
        print(f"  lift {s['half']} with {', '.join(s['carry']) or 'nothing fitted'} ({s['mass']/1000:.1f} t):", w(s["top"]), f"; slings {np.round(np.array(s['hook'])/1000).tolist()} kN, bends {s['sag']:.2f} mm")
    for s in a["road"]:
        print(f"  road {s['half']}:", w(s["top"]), f"; axle lines {np.round(np.array(s['axles'])/9810, 1).tolist()} t")
    j = a["jacked"]
    print(f"  empty skid ({j['mass']/1000:.1f} t) jacked at its ends:", w(j["top"]), f"; sags {j['sag']:.2f} mm, splice bolt pull {j['splice'][0]/1000:.0f} kN")
    print("  natural frequencies, Hz:", "; ".join(f"{h:.1f} {n}{' ' + d if d else ''}" for h, n, d, e in a["modes"][:36]))
    cr = a["critical"]
    print(f"  rotor critical {cr['hz']:.1f} Hz (amplification {cr['af']:.1f}); sharp modes of the generator and gearbox on their feet:",
          "; ".join(f"{q['hz']:.1f} Hz {q['motion']} (amplification {q['af']:.0f}, generator {q['share']['generator']:.2f}, rotor {q['share']['rotor']:.2f}, gearbox {q['share']['gearbox']:.2f})" for q in a["sharp"] if q["hz"] < 62))
    print(f"  bearing housings with natural frequencies up to 20 % off: {a['vibration']['spread'][0]:.2f} mm/s, worst at {a['vibration']['spread'][1]:.1f} Hz")
    print("  vibration, mm/s rms:", {k: {q: round(z, 3) for q, z in v.items()} for k, v in [(q, a["vibration"][q]) for q in ("30", "83.5")]})


if __name__ == "__main__":
    from ..checks import Checks
    a = analyse()
    report(a)
    print()
    record(Checks("trial"), a)

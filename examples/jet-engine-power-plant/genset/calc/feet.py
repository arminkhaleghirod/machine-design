"""How stiff the joint between the generator and the ground really is.

calc/skid.py treats the girders as beams, so it cannot see two things that matter for vibration: the generator's own foot and frame
giving way, and the girder web being squeezed between that foot and the grout. Here both are modelled as solid steel with eight node
bricks, plate by plate as drawn: frame ribs and panels, gussets, foot, shims, sole plate, girder, cross member, slide shims, sole
plate, epoxy grout, and the concrete as a bed of springs. The numbers go back into calc/skid.py.

    .venv/Scripts/python.exe -m genset.calc.feet
"""
from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import splu

E_ST, E_GROUT, NU = 205e3, 14e3, 0.3          # MPa; epoxy grout about 14 GPa
K_BED = 122.0                                 # N/mm3: gives a 300 x 280 plate the stiffness it has on a deep block of 30 GPa concrete
LEG_PAD = 300.0                               # length of the pad that works with one leg under the generator's end plate
CACHE = Path(__file__).resolve().parents[2] / "cache" / "feet.json"
_C = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]], float)


# ================================================================ bricks
def brick_stiffness(P, E, nu=NU):
    """Eight node bricks with incompatible modes (Taylor, Beresford and Wilson), so one element through a plate bends correctly.
    P: (n, 8, 3) corners in mm. E: (n,) MPa. Returns (n, 24, 24) in N/mm."""
    n = len(P)
    c = 1 / ((1 + nu) * (1 - 2 * nu))
    D = np.zeros((6, 6))
    D[:3, :3] = c * nu
    D[[0, 1, 2], [0, 1, 2]] = c * (1 - nu)
    D[[3, 4, 5], [3, 4, 5]] = 1 / (2 * (1 + nu))

    def strain(d):                                                     # d: (n, 3, m) derivatives of m shape functions
        m = d.shape[2]
        B = np.zeros((n, 6, 3 * m))
        x, y, z = d[:, 0], d[:, 1], d[:, 2]
        B[:, 0, 0::3], B[:, 1, 1::3], B[:, 2, 2::3] = x, y, z
        B[:, 3, 0::3], B[:, 3, 1::3] = y, x
        B[:, 4, 1::3], B[:, 4, 2::3] = z, y
        B[:, 5, 0::3], B[:, 5, 2::3] = z, x
        return B

    J0 = np.einsum("ia,nib->nab", _C / 8, P)
    j0, i0 = np.linalg.det(J0), np.linalg.inv(J0)
    Kuu, Kua, Kaa = np.zeros((n, 24, 24)), np.zeros((n, 24, 9)), np.zeros((n, 9, 9))
    for gp in _C / math.sqrt(3):
        q = 1 + _C * gp
        dN = np.stack([_C[:, 0] * q[:, 1] * q[:, 2], _C[:, 1] * q[:, 0] * q[:, 2], _C[:, 2] * q[:, 0] * q[:, 1]], 1) / 8
        J = np.einsum("ia,nib->nab", dN, P)
        dj, iJ = np.linalg.det(J), np.linalg.inv(J)
        B = strain(np.einsum("nab,ib->nai", iJ, dN))
        G = strain(i0 * (-2 * gp)[None, None, :] * (j0 / dj)[:, None, None])
        w = (dj * E)[:, None, None]
        DB, DG = np.einsum("ab,nbc->nac", D, B) * w, np.einsum("ab,nbc->nac", D, G) * w
        Kuu += np.einsum("nba,nbc->nac", B, DB)
        Kua += np.einsum("nba,nbc->nac", B, DG)
        Kaa += np.einsum("nba,nbc->nac", G, DG)
    return Kuu - np.einsum("nab,nbc->nac", Kua, np.linalg.solve(Kaa, Kua.transpose(0, 2, 1)))


class Solid:
    """Bricks on a grid whose heights may change from column to column. x, y: grid lines. z: (len(y), nz + 1) heights."""

    def __init__(self, x, y, z):
        self.x, self.y, self.z = np.asarray(x, float), np.asarray(y, float), np.asarray(z, float)
        self.shape = (len(self.x) - 1, len(self.y) - 1, self.z.shape[1] - 1)
        self.E = np.zeros(self.shape)
        assert (np.diff(self.x) > 0).all() and (np.diff(self.y) > 0).all() and (np.diff(self.z, axis=1) > 0).all()
        mid = lambda v: (v[1:] + v[:-1]) / 2
        zc = (self.z[1:, 1:] + self.z[1:, :-1] + self.z[:-1, 1:] + self.z[:-1, :-1]) / 4
        self.cx, self.cy, self.cz = np.broadcast_arrays(mid(self.x)[:, None, None], mid(self.y)[None, :, None], zc[None])

    def fill(self, where, E=E_ST):
        self.E = np.where(where, E, self.E)

    def solve(self, fixed, bed=None, more=()):
        """fixed: function(P) giving a list of (mask, (dx, dy, dz)) with None for free. bed: spring bed under the lowest face, N/mm3.
        more: further functions like fixed that hold the same nodes but move them differently; their results go in self.cases."""
        i, j, k = np.nonzero(self.E)
        nx, ny, nz = (s + 1 for s in self.shape)
        num = lambda a, b, c: (a * ny + b) * nz + c
        conn = np.stack([num(i + a, j + b, k + c) for a, b, c in ((_C + 1) / 2).astype(int)], 1)
        used, conn = np.unique(conn, return_inverse=True)
        conn = conn.reshape(-1, 8)
        a, b, c = used // (ny * nz), used // nz % ny, used % nz
        P = np.stack([self.x[a], self.y[b], self.z[b, c]], 1)
        Ke = brick_stiffness(P[conn], self.E[i, j, k])
        dof = (3 * conn[:, :, None] + np.arange(3)).reshape(-1, 24)
        K = sparse.coo_matrix((Ke.ravel(), (np.repeat(dof, 24, 1).ravel(), np.tile(dof, (1, 24)).ravel())), shape=(3 * len(P),) * 2).tocsc()
        ground = np.zeros(3 * len(P))
        if bed:
            for e in np.nonzero(k == 0)[0]:
                q = conn[e, :4]
                area = np.ptp(P[q, 0]) * np.ptp(P[q, 1])
                ground[3 * q + 2] += bed * area / 4
                ground[3 * q] += 0.6 * bed * area / 4
                ground[3 * q + 1] += 0.6 * bed * area / 4
        K = K + sparse.diags(ground).tocsc()
        held = np.zeros(3 * len(P), bool)
        for mask, val in fixed(P):
            for ax, v in enumerate(val):
                if v is not None:
                    held[3 * np.nonzero(mask)[0] + ax] = True
        free = np.nonzero(~held)[0]
        Kf = K[free][:, free]
        lu = splu(Kf, permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0.0, options=dict(SymmetricMode=True))
        self.cases = []
        for f in (fixed, *more):
            u = np.zeros(3 * len(P))
            for mask, val in f(P):
                for ax, v in enumerate(val):
                    if v is not None:
                        u[3 * np.nonzero(mask)[0] + ax] = v[mask] if isinstance(v, np.ndarray) else v
            u[free] = lu.solve(-(K[free] @ u))
            self.cases.append((u.reshape(-1, 3), (ground * u).reshape(-1, 3).sum(0), (K @ u).reshape(-1, 3)))
        self.P, self.u, self.R = P, self.cases[0][0], self.cases[0][2]
        self.used = len(i)
        return self


def validate():
    """Three closed-form cases: thin plate bending with one element through it, squeezing, and a skewed patch under even strain."""
    out = []
    ln, b, t, f = 400.0, 40.0, 16.0, 1000.0
    s = Solid(np.linspace(0, ln, 11), [0, b], np.array([[0, t]] * 2))
    s.fill(np.ones(s.shape, bool))
    r = s.solve(lambda P: [(P[:, 0] < 1e-6, (0, 0, 0)), (P[:, 0] > ln - 1e-6, (None, None, 1.0))])
    k = abs(r.R[r.P[:, 0] > ln - 1e-6, 2].sum())
    i = b * t**3 / 12
    out.append(("16 mm plate strip as a cantilever, end stiffness", k, 1 / (ln**3 / (3 * E_ST * i) + 1.2 * ln / (E_ST / 2.6 * b * t)), "N/mm"))
    s = Solid([0, 200, 400, 600], [0, 16], np.array([[0, 160, 320, 480, 640]] * 2))
    s.fill(np.ones(s.shape, bool))
    r = s.solve(lambda P: [(P[:, 2] < 1e-6, (None, None, 0)), (P[:, 2] > 640 - 1e-6, (None, None, -1.0)), ((P[:, 0] < 1e-6) & (P[:, 1] < 1e-6), (0, 0, None)), ((P[:, 0] > 599) & (P[:, 1] < 1e-6), (None, 0, None))])
    out.append(("16 x 600 web 640 high, squeezed", abs(r.R[r.P[:, 2] > 639, 2].sum()), E_ST * 16 * 600 / 640, "N/mm"))
    s = Solid([0, 30, 100], [0, 50, 90], np.array([[0, 40, 100], [0, 55, 100], [0, 70, 100]]))
    s.fill(np.ones(s.shape, bool))
    lin = lambda P: np.stack([1e-3 * P[:, 0] + 2e-4 * P[:, 1], -3e-4 * P[:, 1] + 1e-4 * P[:, 2], 5e-4 * P[:, 2]], 1)
    edge = lambda P: (P[:, 0] < 1e-6) | (P[:, 0] > 100 - 1e-6) | (P[:, 1] < 1e-6) | (P[:, 1] > 90 - 1e-6) | (P[:, 2] < 1e-6) | (P[:, 2] > 100 - 1e-6)
    r = s.solve(lambda P: [(np.arange(len(P)) == n, tuple(lin(P)[n])) for n in np.nonzero(edge(P))[0]])
    n = np.nonzero(~edge(r.P))[0][0]
    out.append(("Skewed bricks under even strain, middle node", float(r.u[n, 0]) * 1e3, float(lin(r.P)[n, 0]) * 1e3, "um"))
    return out


# ================================================================ geometry
def frame_dims():
    """The generator frame as drawn. Read from the drawing; the copy below is used only if that file cannot be loaded."""
    d = dict(fy=1180.0, wall=16.0, zs=-560.0, yb=650.0, zb=-1136.0, bore=1040.0, ribs=[-4500.0, -4140.0, -3625.0, -3110.0, -2750.0], rib_t=25.0, bulk=[-4627.0, -2623.0], bulk_t=20.0, bulk_r=1067.5,
             foot_rib=[-4750.0, -2500.0], foot_rib_r=1086.0, ends=[-5230.0, -2020.0], end_t=40.0, end_r=1050.0, foot_t=65.0, gusset_t=40.0, keys=[11.25 + 22.5 * i for i in range(16)], axis=1950.0,
             back_t=0.0, back_y=-105.0, front_t=0.0, skin_t=0.0, end_gusset_t=0.0, end_gusset_x=235.0, pad=250.0, leg=0.0, leg_rib_t=0.0, long=0.0,
             shield_t=45.0, shield_r=(355.0, 1112.0))
    try:
        from genset.parts import generator as g
        d.update(fy=g.FY, wall=g.WALL, zs=g.FCOR[0], yb=g.FCOR[1], zb=g.FBOT, bore=g.KEY_R, ribs=list(g.RIBS), rib_t=g.RIB_T, bulk=list(g.BULK), bulk_t=g.BULK_T, bulk_r=g.CLAMP_R + 1.5, foot_rib=list(g.FOOT_RIB),
                 ends=list(g.FX), end_t=g.END_T, end_r=g.SH_OPEN, foot_t=g.FOOT_T, gusset_t=g.GUSSET_T, keys=[float(a) for a in g.KEY_ANG], axis=g.ZG)
        #  plates the generator drawing does not have yet; they are picked up here as soon as it defines them under these names
        d.update(back_t=getattr(g, "FOOT_BACK_T", 0.0), back_y=getattr(g, "FOOT_BACK_Y", -105.0), front_t=getattr(g, "FOOT_FRONT_T", 0.0), skin_t=getattr(g, "CORNER_T", 0.0), end_gusset_t=getattr(g, "END_GUSSET_T", 0.0), end_gusset_x=getattr(g, "END_GUSSET_X", 235.0), pad=getattr(g, "FOOT_PAD_X", 250.0),
                 leg=float(bool(getattr(g, "END_LEGS", False))), leg_rib_t=getattr(g, "END_LEG_RIB_T", 0.0), long=float(bool(getattr(g, "END_PAD_LONG", False))))
        d["source"] = "drawing"
    except Exception:
        d["source"] = "stored copy"
    return d


def lines(marks, step):
    """Grid lines through every mark (closer than 1 mm counts as one), with the gaps split so none is wider than step(position)."""
    m = sorted(marks)
    m = [m[0]] + [b for a, b in zip(m[:-1], m[1:]) if b - a > 1.0]
    out = [m[0]]
    for a, b in zip(m[:-1], m[1:]):
        n = max(1, math.ceil((b - a) / step((a + b) / 2) - 1e-9))
        out += [a + (b - a) * i / n for i in range(1, n + 1)]
    return out


def joint(girder, x_foot, spec, d, fine=1.0, alone=False, twin=0):
    """One generator foot on the skid. u runs along the skid from the foot, v outward from the girder web, z is height above the
    concrete. spec: plates of the skid. Returns stiffness figures in N/mm. alone: cut at the shims and return the 6 x 6 stiffness of the
    generator's side (three movements in mm, three turns in radians, about the middle of the foot at Z 800) with the core held.
    twin: what the foot on the other side of the machine does: 1 mirrors this one, -1 does the opposite, 0 leaves the middle free."""
    foot_top = 800.0 + d["foot_t"]
    ax = d["axis"]
    cy = 1060.0                                                      # girder web to machine centre line
    slope = (d["zb"] - d["zs"]) / (d["yb"] - d["fy"])
    under = lambda v: ax + np.where(v + cy >= d["yb"], d["zs"] + (np.minimum(v + cy, d["fy"]) - d["fy"]) * slope, d["zb"])
    t_slope = (d["skin_t"] or d["wall"]) * math.hypot(1, slope)
    ribs = [r - x_foot for r in d["ribs"]]
    bulk = [r - x_foot for r in d["bulk"]]
    f_rib = [r - x_foot for r in d["foot_rib"]]
    ends = [(d["ends"][0] - x_foot, d["ends"][0] + d["end_t"] - x_foot), (d["ends"][1] - d["end_t"] - x_foot, d["ends"][1] - x_foot)]
    leg = [(a + b) / 2 for a, b in ends if abs((a + b) / 2) < 600 and d["leg"]]        # end plate that carries on down to the skid
    over = LEG_PAD / 2 if leg else 0.0
    cover = [(b, b + d["shield_t"]) if b > 0 else (a - d["shield_t"], a) for a, b in ends if leg and abs((a + b) / 2) < 600]      # end shield, bolted to the outside
    lo, hi = max(-640.0, ends[0][0] - over), min(640.0, ends[1][1] + over)
    plates = [(q, d["rib_t"]) for q in ribs + f_rib] + [(q, d["bulk_t"]) for q in bulk]
    u = [lo, hi] + [q + s * t / 2 for q, t in plates for s in (-1, 1)] + [q for e in ends for q in e]
    gus = [(-75.0, d["gusset_t"]), (0.0, d["gusset_t"]), (75.0, d["gusset_t"])]
    inward = 1.0 if x_foot < sum(d["ribs"]) / len(d["ribs"]) else -1.0      # toward the middle of the machine
    if d["end_gusset_t"] and x_foot in d["foot_rib"]:
        gus.append((inward * d["end_gusset_x"], d["end_gusset_t"]))
    pad_x, sole_x = d["pad"], spec["sole"] / 2
    u += [q + s * t / 2 for q, t in gus for s in (-1, 1)] + [-pad_x, pad_x, -sole_x, sole_x, -210.0, 210.0]
    u += [s * q for q in spec["u"] for s in (-1, 1)]
    u += [q + s * w for q in leg for s in (-1, 1) for w in (over, over - 9)] + [q for c in cover for q in c]
    u = [q for q in u if lo <= q <= hi]
    v = [-cy, d["yb"] - cy, -240.0, -120.0, 120.0, d["fy"] - d["wall"] - cy, d["fy"] - cy, -140.0, 140.0, -110.0, 110.0, *spec["v"]] + [d["back_y"] + s * d["back_t"] / 2 for s in (-1, 1)] + [120.0 - d["front_t"]] + [d["back_y"] + s * d["leg_rib_t"] / 2 for s in (-1, 1)]
    v = [q for q in v if -cy <= q <= spec["v_max"]]
    U = np.array(lines(u, lambda q: (30.0 if abs(q) < 270 else 55.0) / fine))
    V = np.array(lines(v, lambda q: (30.0 if -250 < q < 300 else 70.0) / fine))
    skid = lines([0.0, 25.0, 45.0, 50.0, 80.0, 720.0, 750.0, *spec["z"]], lambda q: 60.0 / fine)
    n_g, n_f = round(8 * fine), round(16 * fine)
    Z = []
    for q in V:
        near = q > -245.0
        a = [795.0, 800.0, foot_top] if near else [765.0, 772.0, 780.0]
        f = float(under(q))
        tp = t_slope if q + cy > d["yb"] else d["wall"]
        up = [f + tp + (ax + 300 - f - tp) * (i / n_f) ** 1.35 for i in range(1, n_f + 1)]
        Z.append(skid + a + [a[2] + (f - a[2]) * i / n_g for i in range(1, n_g + 1)] + [f + tp] + up)
    k_pad, k_slope = len(skid) + 2, len(skid) + 2 + n_g                # line numbers: foot top, underside of the frame
    s = Solid(U, V, np.array(Z))
    x, y, z = s.cx, s.cy, s.cz
    lay = np.broadcast_to(np.arange(s.shape[2])[None, None, :], s.shape)
    at_u = lambda q, t: abs(x - q) < t / 2
    # ---- skid, sole plate, shims under the generator
    if not alone:
        spec["fill"](s, x, y, z, lay < k_pad)
        s.fill((abs(x) < sole_x) & (abs(y) < 140) & (z > 750) & (z < 795) & (lay < k_pad))
        s.fill((abs(x) < pad_x - 40) & (abs(y) < 110) & (z > 795) & (z < 800) & (lay < k_pad))
    # ---- generator foot, gussets
    s.fill((abs(x) < pad_x) & (abs(y) < 120) & (lay == k_pad - 1))
    edge = np.where(y > -120, foot_top, foot_top + (-120 - y) / 120 * (float(under(-240.0)) - 60 - foot_top))
    g_ = (lay >= k_pad) & (lay < k_slope) & (y > -240) & (y < 120) & (z > edge)
    for q, t in gus:
        s.fill(g_ & at_u(q, t))
    s.fill((lay >= k_pad) & (lay < k_slope) & (abs(y - d["back_y"]) < d["back_t"] / 2) & (abs(x) < pad_x) & (x * inward < (d["end_gusset_x"] if len(gus) > 3 else pad_x)))
    s.fill((lay >= k_pad) & (lay < k_slope) & (y < 120) & (y > 120 - d["front_t"]) & (abs(x) < 75 + d["gusset_t"] / 2))
    for q in leg:
        s.fill(g_ & at_u(q, d["end_t"]))
        s.fill((abs(x - q) < over) & (abs(y) < 120) & (lay == k_pad - 1))
        inner = (x - q) * inward > d["end_t"] / 2 - 0.1                       # rib on the side toward the machine
        s.fill((lay >= k_pad) & (lay < k_slope) & inner & (abs(x - q) < over) & (abs(y - d["back_y"]) < d["leg_rib_t"] / 2))
        if d["long"]:                                                           # one pad and one closing plate for foot and leg together
            between = (x > 0) & (x < q) if q > 0 else (x < 0) & (x > q)
            s.fill(between & (abs(y) < 120) & (lay == k_pad - 1))
            s.fill(between & (lay >= k_pad) & (lay < k_slope) & (abs(y - d["back_y"]) < d["back_t"] / 2))
    # ---- generator frame: skin, side wall, ribs
    body = (x > ends[0][0]) & (x < ends[1][1])
    skin = (lay == k_slope) & (y < d["fy"] - cy) & body
    above = (lay > k_slope) & (y < d["fy"] - cy) & body
    s.fill(skin)
    s.fill(above & (y > d["fy"] - d["wall"] - cy))
    r = np.hypot(y + cy, z - ax)
    for q, t in plates:
        s.fill(above & at_u(q, t) & (r > (d["bore"] if q in ribs else d["bulk_r"] if q in bulk else d["foot_rib_r"])) & ((z - ax < -150) | (q not in f_rib)))
    for a, b in ends:
        s.fill(above & (x > a) & (x < b) & (r > d["end_r"]))
    for a, b in cover:                                                          # half the stiffness of a plain plate, for its air windows
        s.fill((lay > k_slope) & (x > a) & (x < b) & (r < d["shield_r"][1]), 0.5 * E_ST)

    def fixed(P):
        yy, zz = P[:, 1] + cy, P[:, 2] - ax
        ang, rr = np.degrees(np.arctan2(zz, yy)), np.hypot(yy, zz)
        near = np.zeros(len(P), bool)
        for q in ribs:
            on = abs(P[:, 0] - q) < d["rib_t"] / 2 + 0.1
            if not on.any():
                continue
            for a in d["keys"]:
                a = (a + 180) % 360 - 180
                py, pz = d["bore"] * math.cos(math.radians(a)), d["bore"] * math.sin(math.radians(a))
                if py < 0 or pz > 260:
                    continue
                dist = np.where(on & (P[:, 2] > 820) & (rr > d["bore"] - 1), np.hypot(yy - py, zz - pz), 1e9)
                near |= dist < max(40.0, dist.min() + 1.0)              # weld of one key bar, 56 mm wide
        return near

    held = {}
    def move(vec):
        def f(P):
            if "near" not in held:
                held["near"] = fixed(P)
            mid = (abs(P[:, 1] + cy) < 1e-6) & (P[:, 2] > 801) & ~held["near"]
            half = {0: [], 1: [(mid, (None, 0.0, None))], -1: [(mid, (0.0, None, 0.0))]}[twin]
            return half + [(held["near"], vec)]
        return f
    if alone:
        spots = [(0.0, pad_x - 39.0)] + [(q, over - 8.0) for q in leg]          # middle and half length of each contact patch
        def patches(P):
            return [(abs(P[:, 2] - 800) < 0.1) & (abs(P[:, 0] - q) < w) & (abs(P[:, 1]) < 111) for q, w in spots]

        def turn(k, c):
            def f(P):
                out = move((0.0, 0.0, 0.0))(P)
                for i, mask in enumerate(patches(P)):
                    r = P - np.array([spots[i][0], 0.0, 800.0])
                    m = np.zeros(r.shape) if i != k else np.broadcast_to(np.eye(3)[c], r.shape) if c < 3 else np.cross(np.broadcast_to(np.eye(3)[c - 3], r.shape), r)
                    out.append((mask, tuple(m[:, a].copy() for a in range(3))))
                return out
            return f
        todo = [turn(k, c) for k in range(len(spots)) for c in range(6)]
        s.solve(todo[0], more=todo[1:])
        cols = []
        for _, _, R in s.cases:
            cols.append(np.concatenate([np.r_[R[q].sum(0), np.cross(s.P[q] - np.array([x0, 0.0, 800.0]), R[q]).sum(0)] for (x0, _), q in zip(spots, patches(s.P))]))
        K = np.array(cols).T
        return (K + K.T) / 2
    s.solve(move((0.0, 0.0, -1.0)), K_BED, more=(move((0.0, -1.0, 0.0)), move((-1.0, 0.0, 0.0))))
    P = s.P
    at_pad = (abs(P[:, 2] - 800) < 0.1) & (abs(P[:, 0]) < 100) & (abs(P[:, 1]) < 111)
    w = lambda mask, case=0, ax=2: -float(s.cases[case][0][mask, ax].mean())
    F = -float(s.cases[0][1][2])
    pad = w(at_pad)
    mid = w((abs(P[:, 2] - 400) < 1) & (abs(P[:, 1]) < 8.1) & (abs(P[:, 0]) < 200))
    side, along = (-float(s.cases[c][1][ax]) / (1 - w(at_pad, c, ax)) for c, ax in ((1, 1), (2, 0)))
    return dict(total=F, generator=F / (1 - pad), top=F / (pad - mid), bottom=F / mid, skid=F / pad, side=side, along=along, bricks=s.used)


# ================================================================ the skid under the foot
def skid_plates(girder, x_foot):
    """Plates of the skid round one generator foot, from calc/skid.py."""
    from . import skid as D
    i = D.CROSS_A.index(x_foot)
    yw, near, far = D.GIRDER[girder]
    out = -1 if girder == 2 else 1                                      # outward direction, +1 toward the outside of the skid on the right
    open_y = 1250.0 if i % 2 else 150.0
    o_c = (open_y - yw) * out                                           # access opening centre in v (always inboard, so negative)
    mw, mh = D.MANHOLE[0] / 2 + D.MANHOLE_RING[1], D.MANHOLE[1] / 2 + D.MANHOLE_RING[1]
    zc = 448.0 if i % 2 else 400.0
    f_in, f_out = (far, near) if girder == 2 else (near, far)
    tw, tc = D.TW, D.TC_FEET
    z = [130.0, 184.0, 360.0, 400.0, 500.0, 530.0, 616.0]
    u = [tc / 2, 100.0, 118.0, 150.0, 190.0]
    v = [-tw / 2, tw / 2, -f_in, f_out, -180.0, 180.0, 40.0, -40.0]
    if girder == 4:
        v += [-25.0, 265.0, -80.0, 280.0, -120.0, 300.0]
    v += [q for q in (o_c - mw, o_c + mw) if q < -20]

    def fill(s, x, y, zz, below):
        web_h = (zz > 80) & (zz < 720)
        inn = y < 0
        s.fill((abs(y) < tw / 2) & web_h)
        for z0, z1 in ((50, 80), (720, 750)):
            lev = (zz > z0) & (zz < z1)
            s.fill((y > -f_in) & (y < f_out) & lev)
            s.fill((y <= -f_in) & (abs(x) < 100) & lev)
        hole = (abs(y - o_c) < mw) & (abs(zz - zc) < mh)
        s.fill(inn & (abs(x) < tc / 2) & web_h & ~hole)
        if girder == 2:
            thin = E_ST * 12 / tc
            s.fill((y > tw / 2) & (abs(x) < tc / 2) & (zz > 80) & (zz < 500) & (s.E == 0), thin)          # outrigger, 12 mm
            s.fill((y > tw / 2) & (abs(x) < 100) & (zz > 500) & (zz < 530))
            s.fill((y > f_out) & (abs(x) < 100) & (zz > 50) & (zz < 80))
            s.fill((y > tw / 2) & (y < 115) & (abs(x) < tc / 2) & (zz > 530) & (zz < 720) & (s.E == 0), thin)
            s.fill((abs(x) < 110) & (abs(y) < 110) & (zz > 45) & (zz < 50))
            s.fill((abs(x) < 150) & (abs(y) < 140) & (zz > 25) & (zz < 45))
            s.fill((abs(x) < 190) & (abs(y) < 180) & (zz < 25), E_GROUT)
        else:
            s.fill((abs(abs(x) - 110) < 8) & (y > tw / 2) & (y < 280) & web_h)                          # anchor chair
            s.fill((abs(x) < 102) & (y > tw / 2) & (y < 280) & (zz > 360) & (zz < 400))
            s.fill((abs(x) < 100) & (y > -25) & (y < 265) & (zz > 45) & (zz < 50))
            s.fill((abs(x) < 190) & (y > -80) & (y < 280) & (zz > 25) & (zz < 45))
            s.fill((abs(x) < 230) & (y > -120) & (y < 300) & (zz < 25), E_GROUT)
    return dict(u=u, v=v, z=z, v_max=340.0 if girder == 2 else 300.0, fill=fill, sole=D.SOLE[0], reach=600.0)


def leg_plates(girder):
    """Plates of the skid under one of the generator's end legs: the girder and a grouted sole plate below it."""
    from . import skid as D
    _, near, far = D.GIRDER[girder]
    f_in, f_out = (far, near) if girder == 2 else (near, far)
    tw = D.TW
    a, b = D.LEG_SOLE[0] / 2, D.LEG_GROUT[0] / 2
    u = [b, b - 20.0, b + 5.0, a]
    v = [-tw / 2, tw / 2, -f_in, f_out, 145.0, -145.0]

    def fill(s, x, y, zz, below):
        web_h = (zz > 80) & (zz < 720)
        s.fill((abs(y) < tw / 2) & web_h)
        for z0, z1 in ((50, 80), (720, 750)):
            s.fill((y > -f_in) & (y < f_out) & (zz > z0) & (zz < z1))
        s.fill((abs(x) < b - 20) & (abs(y) < 110) & (zz > 45) & (zz < 50))
        s.fill((abs(x) < b) & (abs(y) < 140) & (zz > 25) & (zz < 45))
        s.fill((abs(x) < b + 5) & (abs(y) < 145) & (zz < 25), E_GROUT)
    return dict(u=u, v=v, z=[130.0, 400.0], v_max=max(f_out, 180.0), fill=fill, sole=D.LEG_SOLE[0], reach=450.0)


def seat(spec, half, fine=1.0):
    """The skid under one foot or leg by itself: a rigid pad 2 x half long presses on the shims. Returns (upper, lower) stiffness, N/mm:
    shims, sole plate and upper half of the web; then lower half, slide shims, sole plate, grout and concrete."""
    sole = spec["sole"] / 2
    U = np.array(lines([-spec["reach"], spec["reach"], -sole, sole, -half, half, *[t * q for q in spec["u"] for t in (-1, 1)]], lambda q: 30.0 / fine))
    V = np.array(lines([q for q in (-600.0, -140.0, 140.0, -110.0, 110.0, spec["v_max"], *spec["v"]) if -600 <= q <= spec["v_max"]], lambda q: (30.0 if q > -250 else 70.0) / fine))
    z = lines([0.0, 25.0, 45.0, 50.0, 80.0, 720.0, 750.0, *spec["z"]], lambda q: 60.0 / fine) + [795.0, 800.0]
    s = Solid(U, V, np.array([z] * len(V)))
    x, y, zc = s.cx, s.cy, s.cz
    spec["fill"](s, x, y, zc, zc < 750)
    s.fill((abs(x) < sole) & (abs(y) < 140) & (zc > 750) & (zc < 795))
    s.fill((abs(x) < half) & (abs(y) < 110) & (zc > 795))
    s.solve(lambda P: [(P[:, 2] > 799.9, (0.0, 0.0, -1.0))], K_BED)
    P, F = s.P, -float(s.cases[0][1][2])
    mid = -float(s.u[(abs(P[:, 2] - 400) < 1) & (abs(P[:, 1]) < 8.1) & (abs(P[:, 0]) < 200), 2].mean())
    return F / (1 - mid), F / mid


def stiffness(fine=1.0, **change):
    """Every kind of generator foot: {"girder middle" or "girder end": figures in N/m}. Kept in cache/feet.json until a dimension
    changes. change: other dimensions for the generator's foot, to try a plate before anybody draws it."""
    from . import skid as D
    d = dict(frame_dims(), **change)
    key = hashlib.sha1((json.dumps([d, fine, D.GIRDER, D.CROSS_A, D.TW, D.TC_FEET, D.MANHOLE, D.SOLE, D.LEG_SOLE, D.LEG_GROUT], sort_keys=True, default=float) + Path(__file__).read_text(encoding="utf-8")).encode()).hexdigest()[:16]
    old = json.loads(CACHE.read_text()) if CACHE.exists() else {}
    if key not in old:
        r = {}
        si = np.sqrt([1e3] * 3 + [1e-3] * 3)                                 # N/mm, N, N mm to N/m, N, N m
        for nm, x in (("middle", -3625.0), ("end", -2500.0)):
            for tag, tw in (("", 1), (" opposed", -1)):
                k6 = joint(4, x, skid_plates(4, x), d, fine, alone=True, twin=tw)
                sc = np.tile(si, len(k6) // 6)
                r[nm + tag] = (k6 * np.outer(sc, sc)).tolist()
            for g in (2, 4):
                r[f"{g} {nm}"] = [q * 1e3 for q in seat(skid_plates(g, x), d["pad"] - 40, fine)]
        for g in (2, 4):
            r[f"{g} leg"] = [q * 1e3 for q in seat(leg_plates(g), LEG_PAD / 2 - 9, fine)]
        whole = joint(2, -3625.0, skid_plates(2, -3625.0), d, fine)            # one foot with everything in a single model, to compare
        r["check"] = [whole["total"] * 1e3, 1 / (1 / r["middle"][2][2] + 1 / r["2 middle"][0] + 1 / r["2 middle"][1])]
        old = json.loads(CACHE.read_text()) if CACHE.exists() else {}
        old = dict(list(old.items())[-40:], **{key: r})
        tmp = CACHE.with_suffix(f".{os.getpid()}")
        tmp.write_text(json.dumps(old, indent=1))
        os.replace(tmp, CACHE)
    return old[key]


TURNS = ("armature", "hub", "rectifier", "diode", "fuse")                     # parts of the exciter that turn with the rotor


def generator_body():
    """Mass (kg), centre of gravity (m) and inertia about it (kg m2) of the generator as last built: "stator" is everything that stands
    still, "all" includes the rotor. Read once from the finished parts and kept until the generator is rebuilt."""
    f = CACHE.parents[1] / "build" / "generator" / "items.json"
    old = dict(stator=dict(mass=37636.0, cg=(-3.6636, 0.7051, 1.9379), inertia=(33106.0, 46024.0, 46923.0)), all=dict(mass=60488.0, cg=(-3.646, 0.703, 1.942), inertia=(36800.0, 65400.0, 66300.0)))
    try:
        raw = f.read_bytes()
        items = json.loads(raw)["items"]
    except (OSError, ValueError):
        return old
    key, store = hashlib.sha1(raw).hexdigest()[:16], CACHE.with_name("generator_body.json")
    kept = json.loads(store.read_text()) if store.exists() else {}
    if kept.get("key") != key:
        from build123d import import_brep
        from OCP.BRepGProp import BRepGProp
        from OCP.GProp import GProp_GProps
        rows = []
        try:
            for i in items:
                g = GProp_GProps()
                BRepGProp.VolumeProperties_s(import_brep(f.parent / f"{i['pn']}.brep").wrapped, g)
                if g.Mass() <= 0:
                    continue
                c, m = g.CentreOfMass(), g.MatrixOfInertia()
                c, I = np.array([c.X(), c.Y(), c.Z()]), np.array([[m.Value(a + 1, b + 1) for b in range(3)] for a in range(3)]) * i["mass"] / g.Mass()
                turns = i["pn"].startswith("GN-3") or (i["pn"].startswith("GN-7") and any(k in i["name"].lower() for k in TURNS))
                for q in np.array(i["matrices"]):
                    R = q[:3, :3]
                    rows.append((turns, i["mass"], R @ c + q[:3, 3], R @ I @ R.T))
        except (OSError, ValueError):
            return kept.get("body", old)                                     # being rebuilt just now
        body = {}
        for nm, sel in (("stator", [r for r in rows if not r[0]]), ("all", rows)):
            m = sum(r[1] for r in sel)
            c = sum(r[1] * r[2] for r in sel) / m
            I = sum(r[3] + r[1] * (((r[2] - c) @ (r[2] - c)) * np.eye(3) - np.outer(r[2] - c, r[2] - c)) for r in sel) * 1e-6
            body[nm] = dict(mass=float(m), cg=[float(q) / 1000 for q in c], inertia=[float(I[k, k]) for k in range(3)])
        kept = dict(key=key, body=body)
        store.write_text(json.dumps(kept, indent=1))
    return kept["body"]


def show(**kw):
    r = stiffness(**kw)
    for k in ("middle", "end"):
        for tag, nm in (("", "both sides alike"), (" opposed", "sides opposed")):
            q = np.array(r[k + tag]) / 1e6
            print(f"  {k} foot of the generator, core held, {nm:16s}: along {q[0, 0]:.0f}, side {q[1, 1]:.0f}, up {q[2, 2]:.0f} kN/mm" + (f"; leg under the end plate: along {q[6, 6]:.0f}, side {q[7, 7]:.0f}, up {q[8, 8]:.0f}" if len(q) > 6 else ""))
    for k in ("2 middle", "4 middle", "2 end", "4 end", "2 leg", "4 leg"):
        a, b = r[k]
        print(f"  skid, girder {k:9s}: shims, sole plate and upper web {a/1e6:6.0f}, lower web and grout {b/1e6:6.0f}, together {1/(1/a + 1/b)/1e6:6.0f} kN/mm")
    a, b = r["check"]
    print(f"  one foot in a single model {a/1e6:.0f}, the same put together from its parts {b/1e6:.0f} kN/mm ({100*(b/a-1):+.0f} %)")


if __name__ == "__main__":
    print("Bricks against closed-form answers")
    for t, a, b, un in validate():
        print(f"  {t:52s} {a:12.4f}  exact {b:12.4f} {un:4s}  error {100 * (a / b - 1):+.2f} %")
    print("frame dimensions from the", frame_dims()["source"])
    show()

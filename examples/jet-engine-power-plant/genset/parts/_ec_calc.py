"""Strength and vibration sums for the cold half of the engine. Lengths in mm, forces in N, stresses in MPa unless noted."""
from __future__ import annotations

import math

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import eigsh

from ..airfoil import section
from ..calc import rotor


# ================================================================ sections of revolution
def clip(poly, lo, hi, axis=0):
    """Part of an (x, r) polygon between lo and hi along x (axis 0) or r (axis 1)."""
    def side(pts, keep, c):
        out = []
        for a, b in zip(pts, pts[1:] + pts[:1]):
            if keep(a[axis]):
                out.append(a)
            if keep(a[axis]) != keep(b[axis]):
                t = (c - a[axis]) / (b[axis] - a[axis])
                q = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
                q[axis] = c
                out.append(tuple(q))
        return out
    return side(side(list(poly), lambda v: v >= lo, lo), lambda v: v <= hi, hi)


def sums(poly):
    """Area, and the integrals of r and r squared over it."""
    p = np.array(poly, float)
    q = np.roll(p, -1, 0)
    c = p[:, 0] * q[:, 1] - q[:, 0] * p[:, 1]
    a, b, d = c.sum() / 2, ((p[:, 1] + q[:, 1]) * c).sum() / 6, ((p[:, 1] ** 2 + p[:, 1] * q[:, 1] + q[:, 1] ** 2) * c).sum() / 12
    return abs(a), abs(b), abs(d)


def widths(poly, rs):
    p = np.array(poly, float)
    q = np.roll(p, -1, 0)
    out = []
    for r in rs:
        hit = ((p[:, 1] <= r) & (q[:, 1] > r)) | ((q[:, 1] <= r) & (p[:, 1] > r))
        x = np.sort(p[hit, 0] + (r - p[hit, 1]) / (q[hit, 1] - p[hit, 1]) * (q[hit, 0] - p[hit, 0]))
        out.append(float(np.sum(x[1::2] - x[::2])))
    return np.array(out)


def disc(poly, rpm, rho, E, rim_load, rim_r, slot=None, nu=0.31, fill=0.62, n=260):
    """One disc of a rotor, cut out of the drum at mid spacer. rim_load: total radial pull of the blades at radius rim_r.
    slot: radius of the slot bottoms; metal outside it is dead weight (fill: share of the slotted ring that is metal).
    Returns average hoop stress, bore hoop stress, peak web radial stress and rim growth, from ring finite elements."""
    w2 = (rpm * math.pi / 30) ** 2
    if slot:
        rim_load += 2 * math.pi * sums(clip(poly, slot, 1e9, 1))[2] * rho * 1e-12 * w2 * fill
        poly = clip(poly, -1e9, slot, 1)
        rim_r = slot - 0.5
    a, _, irr = sums(poly)
    avg = (rho * 1e-12 * w2 * irr + rim_load / (2 * math.pi)) / a
    rs = np.linspace(min(p[1] for p in poly), max(p[1] for p in poly), n + 1)
    rm = (rs[1:] + rs[:-1]) / 2
    t = np.maximum(widths(poly, rm), 0.4)
    h = rs[1] - rs[0]
    K, F = np.zeros((n + 1, n + 1)), np.zeros(n + 1)
    D = E / (1 - nu * nu) * np.array([[1, nu], [nu, 1]])
    for i in range(n):
        B = np.array([[-1 / h, 1 / h], [0.5 / rm[i], 0.5 / rm[i]]])
        K[i:i + 2, i:i + 2] += 2 * math.pi * rm[i] * t[i] * h * B.T @ D @ B
        F[i:i + 2] += math.pi * rm[i] ** 2 * t[i] * h * rho * 1e-12 * w2
    F[int(np.argmin(abs(rs - rim_r)))] += rim_load
    u = np.linalg.solve(K, F)
    er, et = np.diff(u) / h, (u[1:] + u[:-1]) / 2 / rm
    sr, st = E / (1 - nu * nu) * (er + nu * et), E / (1 - nu * nu) * (et + nu * er)
    return dict(avg=avg, bore=float(st[0]), radial=float(sr.max()), growth=float(u[int(np.argmin(abs(rs - rim_r)))]), load=rim_load)


# ================================================================ airfoils
def foil_section(row, thin, f):
    """Area and smallest second moment of the airfoil section at height f (0 hub, 1 tip)."""
    g = 2 * f
    q, _ = section(row.axial * (1.04 - 0.04 * g), float(np.interp(g, [0, 1, 2], row.beta_in)), float(np.interp(g, [0, 1, 2], row.beta_out)), row.tc * (thin[0] + (thin[1] - thin[0]) * f), n=60)
    p, r = q, np.roll(q, -1, 0)
    c = p[:, 0] * r[:, 1] - r[:, 0] * p[:, 1]
    a = c.sum() / 2
    cx, cy = ((p[:, 0] + r[:, 0]) * c).sum() / 6 / a, ((p[:, 1] + r[:, 1]) * c).sum() / 6 / a
    ixx = ((p[:, 1] ** 2 + p[:, 1] * r[:, 1] + r[:, 1] ** 2) * c).sum() / 12 - a * cy**2
    iyy = ((p[:, 0] ** 2 + p[:, 0] * r[:, 0] + r[:, 0] ** 2) * c).sum() / 12 - a * cx**2
    ixy = ((p[:, 0] * r[:, 1] + 2 * p[:, 0] * p[:, 1] + 2 * r[:, 0] * r[:, 1] + r[:, 0] * p[:, 1]) * c).sum() / 24 - a * cx * cy
    s = np.sign(a)
    ixx, iyy, ixy = s * ixx, s * iyy, s * ixy
    return abs(a), (ixx + iyy) / 2 - math.hypot((ixx - iyy) / 2, ixy)


def blade_pull(row, thin, rho, rpm, gap=0.0):
    """Centrifugal pull of the airfoil above the platform, the root stress and the elastic stretch factor (integral of stress)."""
    hub, tip = (row.hub_in + row.hub_out) / 2, (row.tip_in + row.tip_out) / 2 - gap
    rs = np.linspace(hub, tip, 61)
    A = np.array([foil_section(row, thin, (r - hub) / (tip - hub))[0] for r in rs])
    dF = rho * 1e-12 * (rpm * math.pi / 30) ** 2 * A * rs
    F = np.r_[np.cumsum(((dF[1:] + dF[:-1]) / 2 * np.diff(rs))[::-1])[::-1], 0.0]
    return float(F[0]), float(F[0] / A[0]), float(np.trapezoid(F / A, rs))


_NODE = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1], [0, -1, -1], [1, 0, -1], [0, 1, -1], [-1, 0, -1], [0, -1, 1], [1, 0, 1], [0, 1, 1],
                  [-1, 0, 1], [-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]], float)


def _brick(p):
    """Shape functions of the 20-node brick and their derivatives at the point p."""
    N, D = np.zeros(20), np.zeros((20, 3))
    for i, q in enumerate(_NODE):
        o = [1 + q[k] * p[k] for k in range(3)]
        mid = [k for k in range(3) if q[k] == 0]
        if not mid:
            t = q @ p - 2
            N[i] = o[0] * o[1] * o[2] * t / 8
            for k in range(3):
                D[i, k] = q[k] * np.prod([o[m] for m in range(3) if m != k]) * (t + o[k]) / 8
        else:
            k = mid[0]
            a, b = [m for m in range(3) if m != k]
            N[i] = (1 - p[k] ** 2) * o[a] * o[b] / 4
            D[i, k] = -p[k] * o[a] * o[b] / 2
            D[i, a], D[i, b] = (1 - p[k] ** 2) * q[a] * o[b] / 4, (1 - p[k] ** 2) * q[b] * o[a] / 4
    return N, D


def solid_modes(row, thin, rho, E, rpm, gap=0.8, count=6, nc=10, nr=12, nu=0.33):
    """Natural frequencies (Hz) of an airfoil clamped at the platform: 20-node solid finite elements, one through the thickness, with
    centrifugal stiffening and spin softening. Same model as the independent review's."""
    hub, tip = (row.hub_in + row.hub_out) / 2, (row.tip_in + row.tip_out) / 2 - gap
    ns, nt, nz = 2 * nc + 1, 3, 2 * nr + 1
    X = np.zeros((ns, nt, nz, 3))
    run = lambda s: np.r_[0, np.cumsum(np.hypot(*np.diff(s, axis=0).T))]
    u = 0.5 - 0.5 * np.cos(np.linspace(0.06, 0.94, ns) * np.pi)
    u = (u - u[0]) / (u[-1] - u[0]) * 0.985 + 0.0075
    for k in range(nz):
        f = k / (nz - 1)
        ang = lambda b: float(np.interp(2 * f, [0, 1, 2], b))
        q, _ = section(row.axial * (1.04 - 0.08 * f), ang(row.beta_in), ang(row.beta_out), row.tc * (thin[0] + (thin[1] - thin[0]) * f), n=81)
        sides = [np.c_[np.interp(u, run(s) / run(s)[-1], s[:, 0]), np.interp(u, run(s) / run(s)[-1], s[:, 1])] for s in (q[:81][::-1], q[80:161])]
        for j, w in enumerate((0, 0.5, 1)):
            X[:, j, k, :2] = sides[0] * (1 - w) + sides[1] * w
        X[:, :, k, 2] = hub + (tip - hub) * f
    odd = np.add.outer(np.add.outer(np.arange(ns) % 2, np.arange(nt) % 2), np.arange(nz) % 2)
    idx = -np.ones((ns, nt, nz), int)
    idx[odd <= 1] = np.arange((odd <= 1).sum())
    P = X[odd <= 1] * 1e-3
    els = np.array([[idx[i + a + 1, b + 1, k + c + 1] for a, b, c in _NODE.astype(int)] for i in range(0, ns - 1, 2) for k in range(0, nz - 1, 2)])
    g = math.sqrt(0.6)
    pts = [(np.array([a, b, c]), wa * wb * wc) for a, wa in ((-g, 5 / 9), (0, 8 / 9), (g, 5 / 9)) for b, wb in ((-g, 5 / 9), (0, 8 / 9), (g, 5 / 9)) for c, wc in ((-g, 5 / 9), (0, 8 / 9), (g, 5 / 9))]
    NN, DD = (np.array(q) for q in zip(*[_brick(q) for q, _ in pts]))
    lam = E * 1e6 / (1 + nu) / (1 - 2 * nu)
    D = np.zeros((6, 6))
    D[:3, :3] = lam * nu
    D[[0, 1, 2], [0, 1, 2]] = lam * (1 - nu)
    D[[3, 4, 5], [3, 4, 5]] = E * 1e6 / 2 / (1 + nu)
    w = rpm * math.pi / 30
    J = np.einsum("gia,eib->egab", DD, P[els])
    dj = np.abs(np.linalg.det(J)) * np.array([q[1] for q in pts])
    d = np.einsum("gia,egba->egib", DD, np.linalg.inv(J))
    z = np.einsum("gi,ei->eg", NN, P[els][:, :, 2])
    zz, vv, zs, ed = z.ravel(), dj.ravel(), np.linspace(hub, tip, 60) * 1e-3, np.linspace(hub, tip, 31) * 1e-3
    pull = np.array([(rho * w * w * zz[zz > q] * vv[zz > q]).sum() for q in zs])
    sig = np.interp(z, zs, pull) / np.interp(z, (ed[1:] + ed[:-1]) / 2, np.histogram(zz, ed, weights=vv)[0] / np.diff(ed))
    B = np.zeros((*d.shape[:2], 6, 60))
    for r, cols in enumerate((((0, 0),), ((1, 1),), ((2, 2),), ((0, 1), (1, 0)), ((1, 2), (2, 1)), ((0, 2), (2, 0)))):
        for axis, by in cols:
            B[..., r, axis::3] = d[..., by]
    Ke = np.einsum("egai,ab,egbj,eg->eij", B, D, B, dj, optimize=True)
    me = rho * np.einsum("gi,gj,eg->eij", NN, NN, dj)
    kg = np.einsum("eg,egi,egj,eg->eij", sig, d[..., 2], d[..., 2], dj)
    spread = lambda m, q: np.einsum("eij,ab->eiajb", m, q).reshape(-1, 60, 60)
    Ke = Ke + spread(kg, np.eye(3)) - spread(me, np.diag([0, 1.0, 1])) * w * w
    dof = (els[:, :, None] * 3 + np.arange(3)).reshape(len(els), 60)
    at, n = (np.repeat(dof, 60, 1).ravel(), np.tile(dof, 60).ravel()), 3 * len(P)
    K, M = (coo_matrix((m.ravel(), at), (n, n)).tocsc() for m in (Ke, spread(me, np.eye(3))))
    free = np.flatnonzero(np.repeat(P[:, 2] > P[:, 2].min() + 1e-9, 3))
    v = eigsh(K[free][:, free], count, M[free][:, free], sigma=1e5, which="LM", return_eigenvectors=False)
    return np.sort(np.sqrt(np.maximum(v, 0))) / 2 / math.pi


# ================================================================ bleed air
def orifice(cda, p0, p1, T):
    """Air flow (kg/s) through an opening of effective area cda (m2) from p0 to p1 (Pa), choked when p1 is low enough."""
    r = np.maximum(p1 / p0, 0.5283)
    return cda * p0 / math.sqrt(287.0 * T) * np.sqrt(np.maximum(7.0 * (r ** (2 / 1.4) - r ** (2.4 / 1.4)), 0))


def bleed_flow(p_in, T, door, passage, outlets, p_out):
    """Flow through the ring of the front frame: one door into each of twelve sectors, passages from sector k to k + 1, outlets out.
    All openings as effective areas in m2. Returns the total and the sector pressures."""
    n = len(passage)
    p, passage = np.full(n, 0.8 * p_in), np.array(passage)
    out = np.array([outlets.get(k, 0.0) for k in range(n)])
    step = 0.02 * p_in / (door * p_in / math.sqrt(287.0 * T))
    for i in range(20000):
        q = np.roll(p, -1)
        side = np.sign(p - q) * orifice(passage, np.maximum(p, q), np.minimum(p, q), T)
        net = orifice(door, p_in, p, T) - orifice(out, p, p_out, T) - side + np.roll(side, 1)
        p = np.clip(p + step * net / (1 + i / 400), p_out, p_in * 0.9999)
    return float(orifice(out, p, p_out, T).sum()), p


# ================================================================ shaft vibration
class TwoSpool:
    """LP rotor on bearings 1, 2 and 5 and HP rotor on bearing 3, joined by the intershaft bearing 4. Beam elements with gyroscopic
    terms, HP spinning in step at its own speed. Positions are engine-local metres; discs are (x, mass, polar, diametral inertia)."""
    LP0, HP0 = -0.160, 0.815

    def __init__(self, brg, lpc, lpt, coupling, hpc, hpt, ratio, k3=2e8, k4=4e8, b3=0.845, b4=1.880):
        s = [(-0.160, -0.132, 0.330, 0.180), (-0.132, 0.386, 0.196, 0.124), (0.386, 0.402, 0.292, 0.124), (0.402, 0.546, 0.206, 0.124), (0.546, 0.626, 0.200, 0.124), (0.626, 0.645, 0.194, 0.118),
             (0.645, 0.672, 0.160, 0.074), (0.672, 0.698, 0.140, 0.074), (0.698, 0.735, 0.138, 0.074), (0.735, 1.960, 0.116, 0.074), (1.960, 2.278, 0.124, 0.074), (2.278, 2.330, 0.110, 0.070)]
        self.lp = rotor.Beam([(b - a, od, bore, 1.0, 0.0) for a, b, od, bore in s], 0.12)
        self.shaft = self.lp.mass
        self.x = dict(c=max(coupling[0], self.LP0) - self.LP0, lpc=lpc[0] - self.LP0, lpt=lpt[0] - self.LP0, mid=1.3 - self.LP0)
        self.lp.disk(self.x["c"], *coupling[1:])
        self.lp.disk(self.x["lpc"], *lpc[1:])
        self.lp.disk(self.x["lpt"], *lpt[1:])
        h = [(0.815, 0.93, 0.155, 0.124), (0.93, 1.02, 0.19, 0.172), (1.02, 1.115, 0.26, 0.242), (1.115, 1.40, 0.45, 0.43), (1.40, 1.76, 0.36, 0.348), (1.76, 1.86, 0.30, 0.27), (1.86, 1.90, 0.20, 0.186)]
        self.hp = rotor.Beam([(b - a, od, bore, 1.0, 0.0) for a, b, od, bore in h], 0.12)
        own = self.hp.mass
        self.hp.disk(hpc[0] - self.HP0, hpc[1] - 0.45 * own, *hpc[2:])
        self.hp.disk(hpt[0] - self.HP0, hpt[1] - 0.55 * own, *hpt[2:])
        self.brg, self.ratio, self.k3, self.k4 = [x - self.LP0 for x in brg], ratio, k3, k4
        self.n3, self.n4 = self.hp.node(b3 - self.HP0), (self.lp.node(b4 - self.LP0), self.hp.node(b4 - self.HP0))

    def _matrices(self, k, c, c3=2e4, c4=2e3):
        n1, n2 = len(self.lp.K), len(self.hp.K)
        K1, C1 = self.lp.supported([(x, np.eye(2) * a, np.eye(2) * b) for x, a, b in zip(self.brg, k, c)])
        K, M, G, C = (np.zeros((n1 + n2, n1 + n2)) for _ in range(4))
        for A, a, b in ((K, K1, self.hp.K), (M, self.lp.M, self.hp.M), (G, self.lp.Gy, self.hp.Gy * self.ratio), (C, C1, np.zeros((n2, n2)))):
            A[:n1, :n1], A[n1:, n1:] = a, b
        for d in (0, 1):
            i, j, q = 4 * self.n4[0] + d, n1 + 4 * self.n4[1] + d, n1 + 4 * self.n3 + d
            for A, v, w in ((K, self.k4, self.k3), (C, c4, c3)):
                A[i, i] += v; A[j, j] += v; A[i, j] -= v; A[j, i] -= v; A[q, q] += w
        return K, M, G, C, n1

    def loads(self, k):
        """Weight carried by bearings 1, 2 and 5, N, for support stiffnesses k in N/m."""
        K, M, *_ = self._matrices(k, (0, 0, 0))
        g = np.zeros(len(K))
        g[1::4] = -9.81
        q = np.linalg.solve(K, M @ g)
        return [float(-v * q[4 * self.lp.node(x) + 1]) for x, v in zip(self.brg, k)]

    def criticals(self, k, c, top, step=20.0):
        """Speeds (rpm) where unbalance response peaks with an amplification above 2.5, with that amplification."""
        K, M, G, C, _ = self._matrices(k, c)
        rpms = np.arange(300.0, top, step)
        probe = [4 * self.lp.node(x) for x in self.x.values()]
        i, j = 4 * self.lp.node(self.x["lpc"]), 4 * self.lp.node(self.x["lpt"])
        amp = []
        for rpm in rpms:
            w = rpm * math.pi / 30
            f = np.zeros((len(K), 2), complex)                 # turbine unbalance in line with, then opposite, the compressor's
            for col, sign in enumerate((1, -1)):
                f[i, col], f[i + 1, col], f[j, col], f[j + 1, col] = w * w, -1j * w * w, sign * w * w, -1j * sign * w * w
            u = np.abs(np.linalg.solve(K - w * w * M + 1j * w * (C + w * G), f))
            amp.append([max(u[p, q], u[p + 1, q]) for p in probe for q in (0, 1)])
        found = {}
        for col in np.array(amp).T:
            for n, q in rotor.peaks(rpms, col):
                m = round(n / 100) * 100
                found[m] = max(q, found.get(m, 0.0))
        return sorted(found.items())


def cage_stiffness(n, w, h, l, E=205000.0):
    """Radial stiffness (N/m) of a bearing hung on n bars, w wide by h thick by l long, clamped at both ends."""
    return 12 * E * n * (w * h**3 / 12 + h * w**3 / 12) / 2 / l**3 * 1000

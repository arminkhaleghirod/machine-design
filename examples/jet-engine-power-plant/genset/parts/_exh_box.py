"""Plate model of the exhaust box on its four feet: how far it gives when it is pushed sideways. N, mm. Used by exhaust.py."""
import math, numpy as np, scipy.sparse as sp, scipy.sparse.linalg as sl
E, NU, G = 200000.0, 0.3, 200000.0 / 2.6
def shell_k(a, b, t):
    """rectangle a x b, nodes (0,0),(a,0),(a,b),(0,b); dof u v w rx ry rz. Membrane with incompatible modes, thin plate bending (ACM)"""
    D = E / (1 - NU**2) * np.array([[1, NU, 0], [NU, 1, 0], [0, 0, (1 - NU) / 2]]); K = np.zeros((24, 24)); gp = [(-1 / 3**.5, 1), (1 / 3**.5, 1)]
    sx, sy = np.array([-1, 1, 1, -1]), np.array([-1, -1, 1, 1]); Kc, Ki, Kci = np.zeros((8, 8)), np.zeros((4, 4)), np.zeros((8, 4))
    for r, _ in gp:
        for s, _ in gp:
            dx, dy = sx * (1 + s * sy) / 4 * 2 / a, sy * (1 + r * sx) / 4 * 2 / b; B = np.zeros((3, 8)); B[0, 0::2] = dx; B[1, 1::2] = dy; B[2, 0::2] = dy; B[2, 1::2] = dx
            Bi = np.zeros((3, 4)); p, q = -2 * r * 2 / a, -2 * s * 2 / b; Bi[0, 0], Bi[2, 1], Bi[1, 3], Bi[2, 2] = p, p, q, q; J = a * b / 4 * t; Kc += B.T @ D @ B * J; Ki += Bi.T @ D @ Bi * J; Kci += B.T @ D @ Bi * J
    Km = Kc - Kci @ np.linalg.solve(Ki, Kci.T); m = [6 * i + j for i in range(4) for j in (0, 1)]; K[np.ix_(m, m)] += Km
    P = lambda x, y: np.array([1, x, y, x*x, x*y, y*y, x**3, x*x*y, x*y*y, y**3, x**3*y, x*y**3]); Px = lambda x, y: np.array([0, 1, 0, 2*x, y, 0, 3*x*x, 2*x*y, y*y, 0, 3*x*x*y, y**3]); Py = lambda x, y: np.array([0, 0, 1, 0, x, 2*y, 0, x*x, 2*x*y, 3*y*y, x**3, 3*x*y*y])
    C = np.array([f(x, y) for x, y in ((0, 0), (a, 0), (a, b), (0, b)) for f in (P, Py, lambda x, y: -Px(x, y))]); Ci = np.linalg.inv(C); Kb = np.zeros((12, 12)); g3 = [(-.6**.5, 5/9), (0, 8/9), (.6**.5, 5/9)]
    for r, w1 in g3:
        for s, w2 in g3:
            x, y = a * (1 + r) / 2, b * (1 + s) / 2; Q = np.array([[0, 0, 0, 2, 0, 0, 6*x, 2*y, 0, 0, 6*x*y, 0], [0, 0, 0, 0, 0, 2, 0, 0, 2*x, 6*y, 0, 6*x*y], [0, 0, 0, 0, 2, 0, 0, 4*x, 4*y, 0, 6*x*x, 6*y*y]]); Kb += Q.T @ (D * t**3 / 12) @ Q * w1 * w2 * a * b / 4
    m = [6 * i + j for i in range(4) for j in (2, 3, 4)]; K[np.ix_(m, m)] += Ci.T @ Kb @ Ci
    for i in range(4): K[6*i+5, 6*i+5] += 1e-4 * E * t * a * b
    return K
def beam_k(L, A, Iy, Iz, J):
    K = np.zeros((12, 12)); 
    for i, j, k in ((0, 6, E*A/L), (3, 9, G*J/L)): K[i, i] += k; K[j, j] += k; K[i, j] -= k; K[j, i] -= k
    for (v, r), I, s in (((1, 5), Iz, 1), ((2, 4), Iy, -1)):
        e = E * I / L**3; d = [v, r, v + 6, r + 6]; k = e * np.array([[12, 6*L*s, -12, 6*L*s], [6*L*s, 4*L*L, -6*L*s, 2*L*L], [-12, -6*L*s, 12, -6*L*s], [6*L*s, 2*L*L, -6*L*s, 4*L*L]]); K[np.ix_(d, d)] += k
    return K
def fill(pts, h):
    pts = sorted(set(pts)); o = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]): n = max(1, math.ceil((b - a) / h)); o += [a + (b - a) * (i + 1) / n for i in range(n)]
    return o
def solve(h=75.0, t_front=22.0, face=(80, 25), extra=(), ring=True, hold="patch", total=None, holes=True, quiet=False):
    X0, X1, Y, Z0, Z1 = 5005.0, 7046.0, 1246.0, 804.0, 3690.0
    gx = fill([X0, 5150, 5200, 5250, 5620, 6000, 6650, 6700, 6750, 6880, X1], h); gy = fill([-Y, Y] + [s * v for s in (-1, 1) for v in (0, 200, 340, 600, 1000, 1070, 1150, 1230)], h); gz = fill([Z0, 1065, 1985, 2545, 3105, 3617, Z1], h)
    ids, xyz = {}, []
    def nd(x, y, z):
        k = (round(x, 1), round(y, 1), round(z, 1))
        if k not in ids: ids[k] = len(xyz); xyz.append(k)
        return ids[k]
    I_, J_, V_, mass = [], [], [], {}
    def put(K, ns, R):
        T = np.kron(np.eye(len(K) // 3), R); K = T.T @ K @ T; d = np.array([6 * n + i for n in ns for i in range(6)]); I_.append(np.repeat(d, len(d))); J_.append(np.tile(d, len(d))); V_.append(K.ravel())
    cache = {}
    def panel(u, v, pt, R, tf, m2=55.0):
        for a0, a1 in zip(u[:-1], u[1:]):
            for b0, b1 in zip(v[:-1], v[1:]):
                t = tf((a0 + a1) / 2, (b0 + b1) / 2)
                if not t: continue
                k = (round(a1 - a0, 3), round(b1 - b0, 3), t)
                if k not in cache: cache[k] = shell_k(*k)
                ns = [nd(*pt(a, b)) for a, b in ((a0, b0), (a1, b0), (a1, b1), (a0, b1))]; put(cache[k], ns, R)
                for n in ns: mass[n] = mass.get(n, 0) + (t * 7.85 + m2) * (a1 - a0) * (b1 - b0) * 1e-6 / 4
    def front(y, z):
        r = math.hypot(y, z - 1950)
        if r < 765: return 0
        if holes and math.hypot(abs(y) - 305, z - 3150) < 203: return 0
        return t_front + 20.0 if ring and r < 850 else t_front
    panel(gy, gz, lambda a, b: (X0, a, b), np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]]), front); panel(gy, gz, lambda a, b: (X1, a, b), np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]]), lambda y, z: 8.0)
    for s in (-1, 1): panel(gx, gz, lambda a, b, s=s: (a, s * Y, b), np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]]), lambda x, z, s=s: 0 if holes and s < 0 and math.hypot(x - 6440, z - 1560) < 305 else 8.0)
    panel(gx, gy, lambda a, b: (a, b, Z0), np.eye(3), lambda x, y: 8.0)
    def bar(p, q, out, b, t, fb=0, ft=0):
        """flat bar b deep, t thick along grid line p-q, standing off the plate in direction out"""
        p, q, out = map(np.array, (p, q, out)); ax = int(np.argmax(abs(q - p))); g = (gx, gy, gz)[ax]; w = sorted((p[ax], q[ax])); st = [c for c in g if w[0] - .5 <= c <= w[1] + .5]
        for a, b1 in zip(st[:-1], st[1:]):
            A_, B_ = p.astype(float).copy(), p.astype(float).copy(); A_[ax], B_[ax] = a, b1
            k1, k2 = tuple(np.round(A_, 1)), tuple(np.round(B_, 1))
            if k1 not in ids or k2 not in ids: continue
            e1 = np.eye(3)[ax]; e2 = out / np.linalg.norm(out); e3 = np.cross(e1, e2); R = np.array([e1, e2, e3]); A1, A2 = b * t, fb * ft; e = (A1 * b / 2 + A2 * (b + ft / 2)) / (A1 + A2); I3 = t * b**3 / 12 + A1 * (e - b / 2)**2 + fb * ft**3 / 12 + A2 * (b + ft / 2 - e)**2; I2 = b * t**3 / 12 + ft * fb**3 / 12; K = beam_k(b1 - a, A1 + A2, I2, I3, (b * t**3 + fb * ft**3) / 3); e += 4
            H = np.eye(12); 
            for o in (0, 6): H[o:o+3, o+3:o+6] = np.array([[0, 0, -e], [0, 0, 0], [e, 0, 0]])          # u = w x r with r = e along local 2
            put(H.T @ K @ H, [ids[k1], ids[k2]], R)
            for n in (ids[k1], ids[k2]): mass[n] = mass.get(n, 0) + (b * t + fb * ft) * (b1 - a) * 7.85e-6 / 2
    fb, ft = face
    for z in (1065, 1985, 2545, 3105):
        for s in (-1, 1): bar((X0, s * Y, z), (X1, s * Y, z), (0, s, 0), 80, 10, fb, ft)
        bar((X1, -Y, z), (X1, Y, z), (1, 0, 0), 80, 10, 100, 25)
    bar((X0, -Y, 3617), (X0, Y, 3617), (1, 0, 0), 120, 20, 100, 20)                      # T-bars inside the front wall
    for s in (-1, 1): bar((X0, s * 850, 1985), (X0, s * Y, 1985), (1, 0, 0), 120, 20, 100, 20)
    for s in (-1, 1):
        for x in (5620, 6000, 6880): bar((x, s * Y, Z0), (x, s * Y, Z1), (0, s, 0), 80, 10)
        bar((5250, s * Y, Z0), (5250, s * Y, Z1), (0, s, 0), 80, 10, fb, ft)
        for z0, z1 in ((Z0, 1065), (1065, 1985), (1985, 2545), (2545, 3105), (3105, Z1)):
            if s > 0 or z0 != 1065: bar((6700, s * Y, z0), (6700, s * Y, z1), (0, s, 0), 80, 10, fb, ft)
        bar((X0, s * Y, Z1), (X1, s * Y, Z1), (0, s, 0), 75, 20, fb, ft)
        for y in (1070, 1230): bar((X0, s * y, Z0), (X1, s * y, Z0), (0, 0, 1), 90, 20)
        for y in (200, 600): bar((X0, s * y, Z0), (X1, s * y, Z0), (0, 0, 1), 60, 10)
        for y in (600, 1070): bar((X0, s * y, Z0), (X0, s * y, Z1), (1, 0, 0), 60, 10)
    for y in (-1000, -340, 340, 1000): bar((X1, y, Z0), (X1, y, Z1), (1, 0, 0), 80, 10)
    for x in (5150, 5250, 6650, 6750): bar((x, -Y, Z0), (x, Y, Z0), (0, 0, 1), 90, 20)
    bar((X0, 0, Z0), (X0, 0, Z1), (1, 0, 0), 60, 10)
    bar((X1, -Y, Z1), (X1, Y, Z1), (1, 0, 0), 75, 20); bar((X0, -Y, Z1), (X0, Y, Z1), (1, 0, 0), 58, 20)
    for e in extra: bar(*e)
    N = len(xyz); P = np.array(xyz)
    def lump(m, sel):
        for n in np.flatnonzero(sel): mass[n] = mass.get(n, 0) + m / sel.sum()
    rr = np.hypot(P[:, 1], P[:, 2] - 1950); fr = abs(P[:, 0] - X0) < 1; bk = abs(P[:, 0] - X1) < 1
    lump(620, fr & (rr > 740) & (rr < 870)); lump(220, bk & (abs(rr - 923) < 60)); lump(150, P[:, 2] > Z1 - 1); lump(110, fr & (np.hypot(abs(P[:, 1]) - 305, P[:, 2] - 3150) < 270)); lump(130, (P[:, 1] < -Y + 1) & (abs(P[:, 0] - 6440) < 380) & (abs(P[:, 2] - 1560) < 380))
    M = np.zeros(N); 
    for n, m in mass.items(): M[n] = m
    own = M.sum(); M *= (total or own) / own
    K = sp.csr_matrix((np.concatenate(V_), (np.concatenate(I_), np.concatenate(J_))), shape=(6 * N, 6 * N)); fix = []
    for fx in (5200, 6700):
        for fy in (-1150, 1150):
            on = np.flatnonzero((abs(P[:, 2] - Z0) < 1) & (abs(P[:, 0] - fx) < 51) & (abs(P[:, 1] - fy) < 81)); fix += [6 * n + i for n in on for i in (0, 1, 2)]
    free = np.setdiff1d(np.arange(6 * N), fix); used = np.asarray(abs(K).sum(1)).ravel() > 0; free = free[used[free]]; lu = sl.splu(K[free][:, free].tocsc()); cg = (M[:, None] * P).sum(0) / M.sum(); out = {}
    for nm, d in (("lengthwise", 0), ("sideways", 1), ("upward", 2)):
        F = np.zeros(6 * N); F[d::6] = M * 9.81; U = np.zeros(6 * N); U[free] = lu.solve(F[free]); u = U[d::6]; mean = (M * u).sum() / M.sum(); out[nm] = (M.sum() * 9.81 / mean / 1000, math.sqrt(9810 * (M * u).sum() / (M * u * u).sum()) / 2 / math.pi, U)
    # equivalent spring of a rigid box: take off the rocking that 1000 kN/mm upright springs would give
    hgt = cg[2] - 800; res = {}
    for nm, lev in (("lengthwise", 750.0), ("sideways", 1150.0)):
        c = 1 / out[nm][0] - hgt**2 / (4 * lev**2 * 1000.0); res[nm] = 1 / c / 4 if c > 0 else float("inf")
    if not quiet: print(f"{N} nodes, {M.sum():.0f} kg (own {own:.0f}), CG {np.round(cg)}; " + "; ".join(f"{k} {v[0]:.0f} kN/mm in all, {v[1]:.1f} Hz" for k, v in out.items()) + f"; equal to a rigid box on feet of {res['lengthwise']:.0f} lengthwise and {res['sideways']:.0f} kN/mm sideways", flush=True)
    return out, res, P, M

"""The exhaust box on the skid. The box is not stiff like a machine: its walls and the diffuser in its front wall move by themselves.
So the exhaust designer's plate model (parts/_exh_box.py, always as it stands now) is condensed onto its four feet with its own first
30 modes (Craig and Bampton) and stood on the skid model.

    .venv/Scripts/python.exe -m genset.calc.exhbox
"""
from __future__ import annotations

import math
import types

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sl


def condense(total, n=30, h=75.0, **kw):
    """Stiffness and mass on 4 feet x 6 movements + n modes, SI units, and the momentum of each for a push along X, Y, Z."""
    from . import skid as S
    from ..parts import _exh_box as X
    got = {}

    def grab(*a, **k):
        got["K"] = sp.csr_matrix(*a, **k)
        return got["K"]
    real, X.sp = X.sp, types.SimpleNamespace(csr_matrix=grab)
    try:
        _, _, P, M = X.solve(h, total=total, quiet=True, **kw)
    finally:
        X.sp = real
    N = len(P)
    s = np.tile([1e3**0.5] * 3 + [1e-3**0.5] * 3, N)
    K, m, G, held = sp.diags(s) @ got["K"] @ sp.diags(s), np.zeros(6 * N), np.zeros((6 * N, 24)), []
    for a in range(3):
        m[a::6] = M
    for j, (fx, fy) in enumerate(S.COLLECTOR_FEET):
        for q in np.flatnonzero((abs(P[:, 2] - 804) < 1) & (abs(P[:, 0] - fx) < 51) & (abs(P[:, 1] - fy) < 81)):
            r = (P[q] - [fx, fy, 800.0]) * 1e-3
            G[6 * q:6 * q + 3, 6 * j:6 * j + 6] = np.hstack([np.eye(3), [[0, r[2], -r[1]], [-r[2], 0, r[0]], [r[1], -r[0], 0]]])
            held += [6 * q, 6 * q + 1, 6 * q + 2]
    free = np.setdiff1d(np.arange(6 * N), held)
    free = free[np.asarray(abs(K).sum(1)).ravel()[free] > 0]
    kf = K[free][:, free].tocsc()
    G[free] = -sl.splu(kf).solve(np.asarray(K[free] @ G))
    F = np.zeros((6 * N, n))
    F[free] = sl.eigsh(kf, n, M=sp.diags(m[free] + 1e-9).tocsc(), sigma=0.0)[1]
    T, R = np.hstack([G, F]), np.zeros((6 * N, 3))
    for a in range(3):
        R[a::6, a] = 1.0
    kr, mr = T.T @ (K @ T), T.T @ (m[:, None] * T)
    return dict(K=(kr + kr.T) / 2, M=(mr + mr.T) / 2, L=T.T @ (m[:, None] * R))


def modes_on_skid(total=None, **kw):
    """[(Hz, direction, kg that move with it)] of every mode in which the box has a tenth or more of the movement."""
    from . import skid as S
    c = condense(total or S.WEIGHT["exhaust"], **kw)
    f = S.model(rotor=True, carry=("generator", "gearbox", "engine", "plenum", "enclosure"))
    girder = [n for e in f.el for n in (e["i"], e["j"]) if abs(f.xyz[n][2] - 0.4) < 1e-6]
    nodes = []
    for fx, fy in S.COLLECTOR_FEET:
        g = min(girder, key=lambda n: abs(f.xyz[n][0] - fx / 1e3) + 10 * abs(f.xyz[n][1] - S.GIRDER[1 if fy < 0 else 3][0] / 1e3))
        while g in f.slave:
            g = f.slave[g]
        nodes.append(f.node(fx / 1e3, fy / 1e3, 0.8, new=True))
        f.rigid(nodes[-1], g)
    nodes += [f.node(50.0 + i, 0, 0, new=True) for i in range((len(c["K"]) - 24) // 6)]          # places to keep the box's own modes
    d = np.concatenate([6 * n + np.arange(6) for n in nodes])
    f.matrix(d, c["K"], c["M"])
    f.assemble()
    hz, v = f.modes(60)
    out = []
    for k in range(60):
        q = v[d, k]
        if q @ c["M"] @ q > 0.1:
            p = (c["L"].T @ q) ** 2
            out.append((float(hz[k]), ("lengthwise", "sideways", "up and down")[int(np.argmax(p))], float(p.max())))
    return out


if __name__ == "__main__":
    r = modes_on_skid()
    print("exhaust box on the skid:", "; ".join(f"{h:.1f} Hz {d} ({m:.0f} kg)" for h, d, m in r if h < 60))
    near = min(r, key=lambda q: abs(q[0] / 30 - 1))
    print(f"nearest to 30 Hz: {near[0]:.1f} Hz, {abs(near[0] / 30 - 1) * 100:.0f} % away, 20 % needed: {'passes' if abs(near[0] / 30 - 1) >= 0.2 else 'FAILS'}")

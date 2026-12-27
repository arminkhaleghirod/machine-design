"""Oil film bearings: finite-difference Reynolds solver for tilting pad and fixed-profile journal bearings.

Each pad is solved on its own film. Tilting pads rock until their pivot moment is zero. Viscosity follows
the oil temperature as it heats up along the pad. Lengths in mm, load in N, angles in degrees.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import brentq, fsolve
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

RHO, CP = 865.0, 1950.0           # turbine oil


def viscosity(t_c, nu40=32.0, nu100=5.4):
    """Walther equation for ISO VG 32, Pa s."""
    f = lambda nu: np.log10(np.log10(nu + 0.7))
    a, b = np.log10(313.15), np.log10(373.15)
    m = (f(nu40) - f(nu100)) / (b - a)
    k = f(nu40) + m * a
    nu = 10 ** (10 ** (k - m * np.log10(np.asarray(t_c) + 273.15))) - 0.7
    return nu * 1e-6 * RHO


@dataclass
class Journal:
    name: str
    d: float
    length: float
    rpm: float
    clearance: float          # diametral, mm, at the closest bearing diameter
    pads: tuple               # (leading edge angle, arc, pivot fraction) per pad, along rotation
    preload: float = 0.25
    tilting: bool = True
    t_in: float = 50.0
    carry: float = 0.75       # share of hot oil carried from one pad to the next
    n_t: int = 33
    n_z: int = 9


def pad_pressure(b: Journal, h, dhdt, mu, arc):
    """Pressure on half a pad (symmetric about mid-length), Pa. Film cannot pull, so p >= 0."""
    nt, nz = b.n_t, b.n_z
    R, L = b.d / 2000, b.length / 1000
    ds, dz = R * np.radians(arc) / (nt - 1), L / 2 / (nz - 1)
    U = np.pi * b.d / 1000 * b.rpm / 60
    k = h**3 / (12 * mu)
    kf = (k[1:] + k[:-1]) / 2
    idx = -np.ones((nt, nz), int)
    idx[1:-1, :-1] = np.arange((nt - 2) * (nz - 1)).reshape(nt - 2, nz - 1)   # z index 0 is mid-length
    rhs1 = U / 2 * np.gradient(h, ds) + dhdt
    active = np.ones((nt - 2) * (nz - 1), bool)
    I, J = np.meshgrid(np.arange(1, nt - 1), np.arange(nz - 1), indexing="ij")
    I, J = I.ravel(), J.ravel()
    e, w = kf[I] / ds**2, kf[I - 1] / ds**2
    zc = k[I] / dz**2
    rows, cols, vals = [], [], []
    me = idx[I, J]
    diag = e + w + 2 * zc
    for ii, jj, c in ((I + 1, J, e), (I - 1, J, w), (I, np.where(J + 1 < nz - 1, J + 1, -1), zc),
                      (I, np.where(J == 0, 1, J - 1), zc)):
        nb = np.where(jj >= 0, idx[np.clip(ii, 0, nt - 1), jj], -1)
        ok = nb >= 0
        rows.append(me[ok]); cols.append(nb[ok]); vals.append(-c[ok])
    n = len(me)
    A = coo_matrix((np.concatenate(vals + [diag]), (np.concatenate(rows + [me]), np.concatenate(cols + [me]))), (n, n)).tocsr()
    f = -rhs1[I]
    p = np.zeros(n)
    for _ in range(12):
        p[:] = 0
        sel = np.flatnonzero(active)
        if len(sel) == 0:
            break
        p[sel] = spsolve(A[sel][:, sel], f[sel])
        bad = p < 0
        if not bad.any():
            break
        active &= ~bad
    P = np.zeros((nt, nz))
    P[1:-1, :-1] = p.reshape(nt - 2, nz - 1)
    return P, ds, dz, U


def pad_state(b: Journal, pad, x, y, vx=0.0, vy=0.0, t_lead=None, mu=None, tilt=None, tilt_rate=0.0):
    """Force, moment about the pivot, losses and film for one pad at journal position (x, y), metres."""
    lead, arc, piv = pad
    th = np.radians(lead + np.linspace(0, arc, b.n_t))
    tp = np.radians(lead + arc * piv)
    R = b.d / 2000
    cb = b.clearance / 2000
    cp = cb / (1 - b.preload)

    def film(t):
        return cp - (cp - cb) * np.cos(th - tp) - x * np.cos(th) - y * np.sin(th) - t * R * np.sin(th - tp)
    dhdt = -vx * np.cos(th) - vy * np.sin(th) - tilt_rate * R * np.sin(th - tp)
    U = np.pi * b.d / 1000 * b.rpm / 60
    t_lead = b.t_in if t_lead is None else t_lead

    def solve(t, mu_in=None):
        h = np.maximum(film(t), 2e-6)
        m, temp = mu_in, None
        if m is None:                                   # march the oil temperature along the pad
            temp = np.empty(b.n_t); temp[0] = t_lead
            ds = R * np.radians(arc) / (b.n_t - 1)
            for i in range(1, b.n_t):
                mm = float(viscosity(temp[i - 1]))
                temp[i] = temp[i - 1] + 0.85 * 2 * mm * U / (RHO * CP * h[i - 1] ** 2) * ds
            temp = np.minimum(temp, 160.0)
            m = viscosity(temp)
        P, ds, dz, _ = pad_pressure(b, h, dhdt, m, arc)
        wz = np.full(b.n_z, dz); wz[0] = wz[-1] = dz / 2
        line = 2 * P @ wz                               # N/m along the arc
        moment = np.sum(line * np.sin(th - tp)) * ds * R
        return h, m, temp, P, ds, line, moment

    if b.tilting and tilt is None:
        f = lambda t: solve(t)[6]
        span = 0.9 * cb / R
        grid = np.linspace(-3 * span, 3 * span, 13)
        lo = hi = None
        prev = None
        for g in grid:
            if film(g).min() < 4e-6:
                prev = None
                continue
            v = f(g)
            if prev is not None and prev[1] * v < 0:
                lo, hi = prev[0], g
                break
            prev = (g, v)
        tilt = brentq(f, lo, hi, xtol=1e-9) if lo is not None else 0.0
    tilt = tilt or 0.0
    h, m, temp, P, ds, line, moment = solve(tilt, mu)
    fx, fy = -np.sum(line * np.cos(th)) * ds, -np.sum(line * np.sin(th)) * ds
    shear = np.sum(m * U / h) * ds * b.length / 1000
    return dict(fx=fx, fy=fy, moment=moment, hmin=h.min(), pmax=P.max(), tmax=None if temp is None else temp.max(),
                loss=shear * U, tilt=tilt, mu=m, t_exit=None if temp is None else temp[-1], load=np.hypot(fx, fy))


def solve(b: Journal, load, direction_deg):
    """Find the running position for a load pushing the shaft toward direction_deg."""
    d = np.radians(direction_deg)
    fx, fy = load * np.cos(d), load * np.sin(d)
    cb = b.clearance / 2000
    state = {}

    def total(pos, vel=(0.0, 0.0)):
        t, out = b.t_in + 6, []
        for _ in range(2):                              # second lap settles the hot oil carry-over
            out = []
            for pad in b.pads:
                s = pad_state(b, pad, pos[0], pos[1], *vel, t_lead=b.t_in + b.carry * (t - b.t_in) * 0.6)
                t = s["t_exit"]; out.append(s)
        return out

    def res(q):
        s = total(q * cb)
        state["pads"] = s
        return [(sum(p["fx"] for p in s) + fx) / load, (sum(p["fy"] for p in s) + fy) / load]
    found = []
    for e in (0.55, 0.75, 0.35, 0.9):
        for turn in (0.0, 0.5):
            q0 = e * np.array([np.cos(d + turn), np.sin(d + turn)])
            q, info, ok, _ = fsolve(res, q0, full_output=True, epsfcn=1e-6, xtol=1e-6)
            err = float(np.hypot(*res(q)))
            film = min(p["hmin"] for p in state["pads"]) * 1e6
            found.append((err > 5e-3, film < 8.0, err if err > 5e-3 else -film, tuple(q), err))
            if err < 1e-3 and film > 15.0:              # a real, stable running position; no need to search on
                break
        if found[-1][4] < 1e-3 and not found[-1][1]:
            break
    best = min(found)
    q = np.array(best[3])
    best = (q, best[4])
    pads = total(q * cb)
    pos = q * cb
    # stiffness and damping by small displacement and velocity steps, pads free to follow
    K, C = np.zeros((2, 2)), np.zeros((2, 2))
    dp = 0.01 * cb
    f0 = lambda s: np.array([sum(p["fx"] for p in s), sum(p["fy"] for p in s)])
    for j in range(2):
        e = np.zeros(2); e[j] = dp
        K[:, j] = -(f0(total(pos + e)) - f0(total(pos - e))) / (2 * dp)
        w = b.rpm * np.pi / 30
        v = np.zeros(2); v[j] = dp * w
        C[:, j] = -(f0(total(pos, tuple(v))) - f0(total(pos, tuple(-v)))) / (2 * dp * w)
    return dict(name=b.name, error=best[1], unit_load=load / (b.d * b.length), hmin=min(p["hmin"] for p in pads) * 1e6,
                pmax=max(p["pmax"] for p in pads) / 1e6, tmax=max(p["tmax"] for p in pads),
                loss=sum(p["loss"] for p in pads) / 1000, speed=np.pi * b.d * b.rpm / 60000, K=K / 1e6, C=C / 1e3,
                eccentricity=float(np.hypot(*q)), oil_lpm=sum(p["loss"] for p in pads) / (RHO * CP * 15.0) * 60000)


def tilting(name, d, length, rpm, clearance, load_dir, pads=5, arc=60.0, pivot=0.58, preload=0.25, between=True, **kw):
    """Tilting pad bearing with the load between two pads (or on one). Rotation is toward increasing angle."""
    step = 360 / pads
    first = load_dir - arc * pivot + (step / 2 if between else 0)
    return Journal(name, d, length, rpm, clearance, tuple((first + i * step, arc, pivot) for i in range(pads)), preload, True, **kw)


def lemon(name, d, length, rpm, clearance, load_dir, preload=0.5, arc=150.0, **kw):
    """Two-lobe bore, split across the load direction."""
    return Journal(name, d, length, rpm, clearance, ((load_dir - arc / 2, arc, 0.5), (load_dir + 180 - arc / 2, arc, 0.5)), preload, False, **kw)


def short_bearing_check():
    """Solver check: a very short plain bearing against the closed-form Ocvirk solution."""
    b = Journal("check", 100.0, 12.0, 3000, 0.2, ((0.0, 180.0, 0.5),), 0.0, False, n_t=121, n_z=21)
    mu = np.full(b.n_t, 0.02)
    e = 0.5
    s = pad_state(b, b.pads[0], -e * 1e-4, 0.0, mu=mu)     # film converges from 0 to 180 degrees... see test below
    s2 = pad_state(b, b.pads[0], e * 1e-4 * np.cos(np.pi), 0.0, mu=mu)
    U, R, L, c = np.pi * 0.1 * 50, 0.05, 0.012, 1e-4
    w = mu[0] * U * L**3 / (4 * c**2) * e / (1 - e**2) ** 2 * np.sqrt(16 * e**2 + np.pi**2 * (1 - e**2))
    return max(s["load"], s2["load"]), w


if __name__ == "__main__":
    import sys
    from concurrent.futures import ProcessPoolExecutor
    from . import gears, ratings
    got, ref = short_bearing_check()
    print(f"short bearing check: solver {got:.1f} N, closed form {ref:.1f} N ({100*(got/ref-1):+.1f} %)")
    g = gears.GearSet()
    ld = gears.loads(g, ratings.SHAFT_CAP)
    f = np.hypot(ld["ft"], ld["fr"]) / 2
    a_p = 180 - np.degrees(np.arctan2(ld["ft"], ld["fr"]))     # pinion pushed up and away from the wheel
    n2 = ratings.N_GEN
    w_wheel, w_gen = 21000.0, 98000.0                          # N per bearing, first estimates
    wf = np.array([ld["fr"] / 2, -ld["ft"] / 2 - w_wheel])
    cases = [
        (tilting("pinion, 5 pads", 220, 220, ratings.N_LP, 0.42, a_p), f, a_p),
        (lemon("wheel, two-lobe", 280, 210, n2, 0.40, np.degrees(np.arctan2(*wf[::-1]))), float(np.hypot(*wf)), float(np.degrees(np.arctan2(*wf[::-1])))),
        (lemon("generator, two-lobe", 250, 210, n2, 0.36, -90.0), w_gen, -90.0),
    ]
    with ProcessPoolExecutor() as ex:
        out = list(ex.map(solve, *zip(*cases)))
    for r in out:
        print(f"{r['name']:22s} {r['unit_load']:.2f} MPa at {r['speed']:.0f} m/s  film {r['hmin']:.0f} um  peak {r['pmax']:.1f} MPa  oil max {r['tmax']:.0f} C"
              f"  loss {r['loss']:.0f} kW  oil {r['oil_lpm']:.0f} L/min  residual {r['error']:.1e}")
        print("     K MN/m", np.round(r["K"], 0).tolist(), " C kNs/m", np.round(r["C"], 0).tolist())

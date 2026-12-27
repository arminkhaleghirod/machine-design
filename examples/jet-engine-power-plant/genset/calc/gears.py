"""Main reduction gear: geometry and strength rating.

Double helical, case carburised and ground. Rated to the ISO 6336 method B equations, with a flash
temperature scuffing check and a computed load distribution across the face. Lengths in mm, force in N.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import ratings


@dataclass
class GearSet:
    z1: int = ratings.Z1
    z2: int = ratings.Z2
    mn: float = 9.0
    centre: float = 700.0
    face: float = 250.0          # each helix
    gap: float = 90.0            # between helices, for grinding wheel run-out
    alpha_n: float = 20.0
    ha: float = 1.0              # addendum factor
    hf: float = 1.35             # dedendum factor of the protuberance hob
    rho: float = 0.38            # root radius factor
    ca: float = 45.0             # tip relief, micrometres, linear from the outer 40 % of the profile
    grade: int = 4               # ISO 1328
    ra: float = 0.4              # flank roughness, micrometres

    def __post_init__(self):
        self.u = self.z2 / self.z1
        self.cosb = (self.z1 + self.z2) * self.mn / (2 * self.centre)
        self.beta = np.arccos(self.cosb)
        an = np.radians(self.alpha_n)
        self.alpha_t = np.arctan(np.tan(an) / self.cosb)
        self.beta_b = np.arctan(np.tan(self.beta) * np.cos(self.alpha_t))
        self.mt = self.mn / self.cosb
        self.d1, self.d2 = self.z1 * self.mt, self.z2 * self.mt
        self.da1, self.da2 = self.d1 + 2 * self.ha * self.mn, self.d2 + 2 * self.ha * self.mn
        self.df1, self.df2 = self.d1 - 2 * self.hf * self.mn, self.d2 - 2 * self.hf * self.mn
        self.db1, self.db2 = self.d1 * np.cos(self.alpha_t), self.d2 * np.cos(self.alpha_t)
        self.pbt = np.pi * self.mt * np.cos(self.alpha_t)
        self.path = (np.sqrt(self.da1**2 - self.db1**2) + np.sqrt(self.da2**2 - self.db2**2)) / 2 \
            - self.centre * np.sin(self.alpha_t)
        self.eps_a = self.path / self.pbt
        self.eps_b = self.face * np.sin(self.beta) / (np.pi * self.mn)
        self.b = 2 * self.face
        self.overall_face = 2 * self.face + self.gap


# Material: 18CrNiMo7-6, ISO 6336-5 quality MQ, 58 to 62 HRC flank
SIG_H_LIM, SIG_FE = 1500.0, 922.0
RHO_STEEL, E_STEEL, G_STEEL = 7.85e-6, 206000.0, 79300.0  # kg/mm3, MPa
OIL_NU40, OIL_RHO = 32.0, 865.0                           # ISO VG 32


def loads(g: GearSet, kw: float, n1: float = ratings.N_LP):
    t1 = kw * 1000 / (n1 * np.pi / 30)       # N m
    ft = 2000 * t1 / g.d1
    return dict(t1=t1, t2=t1 * g.u, ft=ft, fr=ft * np.tan(g.alpha_t), fa_each=ft / 2 * np.tan(g.beta),
                fbt=ft / np.cos(g.alpha_t), v=np.pi * g.d1 * n1 / 60000,
                k=ft / (g.d1 * g.b) * (g.u + 1) / g.u)


def form_factors(g: GearSet, z: int):
    """ISO 6336-3 method B tooth form and stress correction factors, load at the outer point of single contact."""
    an, m = np.radians(g.alpha_n), g.mn
    zn = z / (np.cos(g.beta_b) ** 2 * g.cosb)
    E = np.pi / 4 * m - g.hf * m * np.tan(an) - (1 - np.sin(an)) * g.rho * m / np.cos(an)
    G = g.rho - g.hf
    H = 2 / zn * (np.pi / 2 - E / m) - np.pi / 3
    th = np.pi / 6
    for _ in range(60):
        th = 2 * G / zn * np.tan(th) - H
    s = zn * np.sin(np.pi / 3 - th) + np.sqrt(3) * (G / np.cos(th) - g.rho)
    rf = g.rho + 2 * G**2 / (np.cos(th) * (zn * np.cos(th) ** 2 - 2 * G))
    ean = g.eps_a / np.cos(g.beta_b) ** 2
    dn = m * zn
    dbn, dan = dn * np.cos(an), dn + 2 * g.ha * m
    den = 2 * np.sqrt((np.sqrt((dan / 2) ** 2 - (dbn / 2) ** 2) - np.pi * m * np.cos(an) * (ean - 1)) ** 2 + (dbn / 2) ** 2)
    aen = np.arccos(dbn / den)
    inv = lambda a: np.tan(a) - a
    ge = np.pi / 2 / zn + inv(an) - inv(aen)
    afe = aen - ge
    h = 0.5 * ((np.cos(ge) - np.sin(ge) * np.tan(afe)) * den / m - zn * np.cos(np.pi / 3 - th) - G / np.cos(th) + g.rho)
    yf = 6 * h * np.cos(afe) / (s**2 * np.cos(an))
    L, q = s / h, s / (2 * rf)
    ys = (1.2 + 0.13 * L) * q ** (1 / (1.21 + 2.3 / L))
    return yf, ys, s * m, rf * m


def dynamic_factor(g: GearSet, ld, n1, ka):
    """ISO 6336-1 method B, supercritical range (all turbo gears run above the mesh resonance)."""
    c_gamma, c_prime = 20.0, 14.0
    m1 = np.pi / 4 * (g.d1**2) * RHO_STEEL        # per mm of face, solid pinion
    m2 = np.pi / 4 * (g.d2**2 - (0.62 * g.d2) ** 2) * RHO_STEEL
    j1, j2 = m1 * g.d1**2 / 8, m2 * (g.d2**2 + (0.62 * g.d2) ** 2) / 8
    red = 1 / ((g.db1 / 2) ** 2 / j1 + (g.db2 / 2) ** 2 / j2)
    n_res = 30000 / (np.pi * g.z1) * np.sqrt(c_gamma / red)
    ratio = n1 / n_res
    w = ld["ft"] * ka / g.b
    fpb, ff = 7.0, 8.0                            # micrometres, grade 4 at this size
    bp, bf = c_prime * fpb * 0.925 / w, c_prime * ff * 0.925 / w
    eg = g.eps_a + g.eps_b
    cv6 = 0.12 / (eg - 1.74)
    return 1 + 0.47 * bp + cv6 * bf, ratio


def face_load(g: GearSet, ld, span: float, bore: float = 60.0, correction=None, n=60):
    """Load distribution across both helices from pinion bending, twist and the measured lead correction.

    The pinion is a stepped beam on two bearings, driven from one end. Each helix carries equal total load
    because a double helical pinion floats axially until it does.
    """
    x = np.concatenate([np.linspace(0, g.face, n, endpoint=False) + g.face / n / 2,
                        g.face + g.gap + np.linspace(0, g.face, n, endpoint=False) + g.face / n / 2])
    dx = g.face / n
    a = (span - g.overall_face) / 2
    pos = x + a
    I = np.pi / 64 * (g.df1**4 - bore**4) * 1.10
    J = np.pi / 32 * (g.df1**4 - bore**4) * 1.10
    infl = np.empty((2 * n, 2 * n))
    for j, s in enumerate(pos):                   # simply supported beam influence, unit load at s
        b = span - s
        left = pos <= s
        infl[left, j] = b * pos[left] * (span**2 - b**2 - pos[left] ** 2) / (6 * E_STEEL * I * span)
        r = ~left
        infl[r, j] = s * (span - pos[r]) * (2 * span * pos[r] - pos[r] ** 2 - s**2) / (6 * E_STEEL * I * span)
    twist = np.minimum.outer(x, x) * (g.db1 / 2) ** 2 / (G_STEEL * J)   # driven from x = 0 side
    mesh = 1 / (20.0 * 1000 * dx)                                       # 20 N/(mm um)
    A = (infl + twist) + np.eye(2 * n) * mesh
    gap = np.zeros(2 * n) if correction is None else correction(x) / 1000
    B = np.zeros((2 * n + 2, 2 * n + 2))
    B[:2 * n, :2 * n] = A
    B[:n, 2 * n] = B[n:2 * n, 2 * n + 1] = -1
    B[2 * n, :n] = B[2 * n + 1, n:2 * n] = 1
    rhs = np.concatenate([-gap, [ld["fbt"] / 2, ld["fbt"] / 2]])
    f = np.linalg.solve(B, rhs)[:2 * n] / dx
    mean = ld["fbt"] / g.b
    return x, f / mean, (infl + twist) @ (np.full(2 * n, mean * dx)) * 1000


def friction(g: GearSet, ld, k_total, eta=14.0):
    """Mean tooth friction, ISO/TR 13989-1. The speed term is capped at 50 m/s as the method requires."""
    r1, r2 = (d / 2 * np.sin(g.alpha_t) for d in (g.d1, g.d2))
    rel = r1 * r2 / (r1 + r2) / np.cos(g.beta_b)
    v_sum = 2 * min(ld["v"], 50.0) * np.tan(g.alpha_t) * np.cos(g.alpha_t)
    return 0.060 * (ld["fbt"] * k_total / g.b / (v_sum * rel)) ** 0.2 * eta**-0.05 * g.ra**0.25


def scuffing(g: GearSet, ld, n1, k_total, oil_in=50.0):
    """Blok flash temperature along the path of contact, with dressed involute load sharing."""
    s = np.linspace(-0.5, 0.5, 401) * g.path
    ra1 = np.sqrt(g.da1**2 - g.db1**2) / 2
    ga = ra1 - g.d1 / 2 * np.sin(g.alpha_t)                 # recess length, pinion driving
    y = s - (g.path / 2 - ga)
    r1 = g.d1 / 2 * np.sin(g.alpha_t) + y
    r2 = g.d2 / 2 * np.sin(g.alpha_t) - y
    w1 = n1 * np.pi / 30
    v1, v2 = r1 * w1 / 1000, r2 * w1 / g.u / 1000
    rel = r1 * r2 / (r1 + r2) / np.cos(g.beta_b)
    edge = np.minimum(y - y.min(), y.max() - y) / g.pbt
    share = np.clip(0.20 + edge / 0.30 * 0.80, 0, 1.0) / g.eps_a * 1.15   # tip relief unloads both ends
    wn = ld["ft"] * k_total / (g.b * np.cos(g.alpha_t) * np.cos(g.beta_b)) * share
    er = 206000 / (2 * (1 - 0.3**2))
    bh = np.sqrt(8 * wn * rel / (np.pi * 2 * er))
    mu = friction(g, ld, k_total)
    flash = 31.62 * 0.80 * mu * wn / np.sqrt(bh) / 13.6 * abs(np.sqrt(v1) - np.sqrt(v2))
    bulk = oil_in + 25.0 + 0.47 * flash.max()
    limit = 63 + 33 * np.log(OIL_NU40)                       # mean scuffing temperature, plain mineral turbine oil
    return dict(flash=float(flash.max()), bulk=float(bulk), contact=float(bulk + flash.max()), limit=float(limit),
                hertz=float((np.sqrt(wn * er / (np.pi * rel))).max()), y=y, curve=flash)


def rate(g: GearSet, kw: float, n1: float = ratings.N_LP, ka: float = 1.10, hours: float = 175000, k_hb: float = 1.15):
    ld = loads(g, kw, n1)
    kv, res = dynamic_factor(g, ld, n1, ka)
    k_ha = 1.0
    ca, cb = np.cos(g.alpha_t), np.cos(g.beta_b)
    zh = np.sqrt(2 * cb / (ca * np.sin(g.alpha_t)))
    ze, zeps, zb = 189.8, np.sqrt(1 / g.eps_a), 1 / np.sqrt(g.cosb)
    sh0 = zh * ze * zeps * zb * np.sqrt(ld["ft"] / (g.d1 * g.b) * (g.u + 1) / g.u)
    k = ka * kv * k_hb * k_ha
    sh = sh0 * np.sqrt(k)
    cycles = n1 * 60 * hours
    znt = 0.85 + (1.0 - 0.85) * max(0, (10 - np.log10(cycles))) / (10 - np.log10(5e7)) if cycles < 1e10 else 0.85
    zl = 0.91 + 4 * (1 - 0.91) / (1.2 + 134 / OIL_NU40) ** 2
    zv = 0.93 + 2 * (1 - 0.93) / np.sqrt(0.8 + 32 / min(ld["v"], 200))
    rred = 0.5 * np.sin(g.alpha_t) * g.d1 * g.d2 / (g.d1 + g.d2) / ca
    rz10 = 6 * g.ra * (10 / rred) ** (1 / 3)
    zr = min(1.05, (3 / rz10) ** 0.08)
    s_h = SIG_H_LIM * znt * zl * zv * zr / sh
    bend = []
    eb = min(g.eps_b, 1.0)
    yb = (1 - eb * min(np.degrees(g.beta), 30) / 120) / g.cosb**3
    for z in (g.z1, g.z2):
        yf, ys, sfn, rf = form_factors(g, z)
        sf = ld["ft"] / (g.b * g.mn) * yf * ys * yb * k
        yx = 1.05 - 0.01 * g.mn
        bend.append(dict(yf=yf, ys=ys, sf=sf, s_f=SIG_FE * 0.85 * yx / sf))
    return dict(loads=ld, ka=ka, kv=kv, resonance=res, k_hb=k_hb, sig_h=sh, s_h=s_h, bend=bend, znt=znt,
                scuff=scuffing(g, ld, n1, k), cycles=cycles)


def losses(g: GearSet, ld, n1, k_total=1.3, oil_lpm=360.0):
    """Tooth friction, windage and oil acceleration, kW. Bearing losses come from the oil film solver."""
    e1 = (np.sqrt(g.da2**2 - g.db2**2) / 2 - g.d2 / 2 * np.sin(g.alpha_t)) / g.pbt
    e2 = g.eps_a - e1
    hv = np.pi * (g.u + 1) / (g.z1 * g.u * np.cos(g.beta_b)) * (1 - g.eps_a + e1**2 + e2**2)
    mesh = ld["t1"] * n1 * np.pi / 30 / 1000 * friction(g, ld, k_total) * hv
    rho_mist, c_f, tooth = 2.5, 0.0030, 3.0        # oil-laden air, turbulent skin friction, toothed-surface factor
    wind = 0.0
    for d, n in ((g.da1, n1), (g.da2, n1 / g.u)):
        r, w, L = d / 2000, n * np.pi / 30, g.overall_face / 1000
        wind += 0.5 * rho_mist * w**3 * (r**4 * 2 * np.pi * L * c_f * tooth + 2 * r**5 * 0.0040) / 1000
    fling = oil_lpm / 60000 * OIL_RHO * ld["v"] ** 2 * 0.5 / 1000   # half the jet oil reaches tooth speed
    return dict(mesh=float(mesh), windage=float(wind), oil=float(fling))


def lead_correction(g: GearSet, kw: float, span: float):
    """Ground lead relief on the pinion, micrometres, that cancels elastic mismatch at the given load."""
    ld = loads(g, kw)
    x, _, defl = face_load(g, ld, span)
    n = len(x) // 2
    relief = np.empty_like(defl)
    for part in (slice(0, n), slice(n, None)):
        relief[part] = defl[part].max() - defl[part]   # stiffest spots are relieved the most
    return x, relief


if __name__ == "__main__":
    g = GearSet()
    span = 960.0
    print(f"teeth {g.z1}/{g.z2}  ratio {g.u:.4f}  helix {np.degrees(g.beta):.3f} deg  centre {g.centre} mm  module {g.mn}")
    print(f"pinion pitch {g.d1:.3f} tip {g.da1:.2f} root {g.df1:.2f}   wheel pitch {g.d2:.3f} tip {g.da2:.2f} root {g.df2:.2f}")
    print(f"contact ratio {g.eps_a:.3f} profile, {g.eps_b:.2f} overlap per helix; face 2 x {g.face:.0f}, F/d {g.b/g.d1:.2f}")
    xs, relief = lead_correction(g, 0.9 * ratings.SHAFT_CAP, span)
    corr = lambda x: np.interp(x, xs, relief)
    slope = lambda x: 6.0 * ((x % (g.face + g.gap)) / g.face)      # plus a 6 um lead error left after grinding
    print("\nload across the face, peak/mean")
    k_hb = {}
    for frac in (0.25, 0.5, 0.9, 1.0):
        ld = loads(g, frac * ratings.SHAFT_CAP)
        raw = face_load(g, ld, span)[1].max()
        fixed = face_load(g, ld, span, correction=corr)[1].max()
        worst = max(face_load(g, ld, span, correction=lambda x, s=s: corr(x) + (slope(x) if s else 6.0 - slope(x)))[1].max() for s in (0, 1))
        k_hb[frac] = worst
        print(f"  {frac*100:3.0f} % load: plain lead {raw:.2f}, corrected {fixed:.2f}, corrected with 6 um error {worst:.2f}")
    for part, nm in ((slice(0, 60), "coupling-side helix"), (slice(60, None), "far helix")):
        v = relief[part]
        print(f"  relief ground into {nm}: {v[0]:.0f} um at outer/first end, {v[30]:.0f} mid, {v[-1]:.0f} at last end")
    for kw in (ratings.points()["base"].power, ratings.SHAFT_CAP):
        r = rate(g, kw, k_hb=k_hb[1.0])
        ld = r["loads"]
        k = r["ka"] * r["kv"] * r["k_hb"]
        print(f"\n{kw/1000:.2f} MW: T1 {ld['t1']/1000:.2f} kNm  T2 {ld['t2']/1000:.1f} kNm  Ft {ld['ft']/1000:.1f} kN  v {ld['v']:.1f} m/s  K {ld['k']:.2f} MPa ({ld['k']*145.04:.0f} psi)")
        print(f"  KA {r['ka']:.2f} Kv {r['kv']:.3f} KHb {r['k_hb']:.2f}  (runs at {r['resonance']:.1f} x mesh resonance)  contact {r['sig_h']:.0f} MPa, safety {r['s_h']:.2f}")
        for nm, b in zip(("pinion", "wheel"), r["bend"]):
            print(f"  {nm} root stress {b['sf']:.0f} MPa, safety {b['s_f']:.2f}  (YF {b['yf']:.2f} YS {b['ys']:.2f})")
        s = r["scuff"]
        print(f"  scuffing: friction {friction(g, ld, k):.3f}, flash {s['flash']:.0f} + bulk {s['bulk']:.0f} = {s['contact']:.0f} C against {s['limit']:.0f} C;  peak Hertz {s['hertz']:.0f} MPa")
        print("  losses kW:", {a: round(b, 1) for a, b in losses(g, ld, ratings.N_LP, k).items()})

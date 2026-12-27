"""Mean-line sizing of every blade row, producing the flow path and airfoil shapes the CAD uses.

This is my own aerodynamic sizing from the cycle results. It gives an engine of the right size, stage
count and speed, but it is not CFM International's geometry.

Axial position x runs aft from the front face of the engine, in mm. Radii in mm. Angles in degrees from
axial, positive in the direction of rotation.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np

from . import gas, ratings

DEG = 180 / np.pi


@dataclass
class Row:
    name: str
    module: str          # lpc, hpc, hpt, lpt
    kind: str            # rotor, stator
    stage: int
    count: int
    x_le: float          # leading edge at mid-height, mm
    axial: float         # axial chord at mid-height, mm
    hub_in: float
    tip_in: float
    hub_out: float
    tip_out: float
    chord: float         # true chord at mid-height, mm
    tc: float            # maximum thickness / chord
    beta_in: tuple = ()  # metal angles at hub, mid, tip
    beta_out: tuple = ()
    solidity: float = 0.0
    rpm: float = 0.0
    note: str = ""

    @property
    def x_te(self):
        return self.x_le + self.axial


@dataclass
class Stage:
    module: str
    n: int
    u: float
    vx: float
    dh: float           # kJ/kg
    psi: float
    phi: float
    p0_in: float
    t0_in: float
    p0_out: float
    t0_out: float
    de_haller: float = 0.0
    diffusion: float = 0.0
    m_rel_tip: float = 0.0
    zweifel: float = 0.0
    reaction: float = 0.0


def annulus(w, p0, t0, vx, n_mix, r_mean, swirl=0.0, block=0.97):
    """Hub and tip radius (mm) that pass flow w at axial speed vx."""
    r = gas.r_mass(n_mix) * 1000
    cp = gas.cp_mass(n_mix, t0) * 1000
    g = cp / (cp - r)
    ts = t0 - (vx**2 + swirl**2) / 2 / cp
    ps = p0 * (ts / t0) ** (g / (g - 1))
    rho = ps * 1000 / (r * ts)
    area = w / (rho * vx * block)
    half = area / (2 * np.pi * r_mean) / 2
    return (r_mean - half) * 1000, (r_mean + half) * 1000, ts, rho


def free_vortex(vth_mean, r_mean, radii, soften=0.6):
    """Swirl at hub, mid and tip. Softened from a pure free vortex, as real blading is."""
    return np.array([vth_mean * (r_mean / r) ** soften for r in radii])


def compressor(module, w, p0, t0, p_out, t_out, rpm, stages, r_mean, vx, reaction, aspect, solidity, gaps, x0, tc,
               exit_swirl_kill=True, igv=True, igv_ar=1.6, split=None):
    """Repeating-stage axial compressor. r_mean, vx, aspect and solidity are per-stage sequences."""
    om = rpm * np.pi / 30
    air = gas.humid_air(1.0)
    dt = np.asarray(split if split is not None else [1.0] * stages, float)
    dt = dt / dt.sum() * (t_out - t0)
    eta = float(gas.RU * air.sum() * np.log(p_out / p0) / (air @ (gas.s0(t_out) - gas.s0(t0))))
    rows, info, x = [], [], x0
    t, p = t0, p0

    def radii(i, frac, swirl=0.0, pp=None, tt=None):
        rm = np.interp(i + frac, np.arange(stages + 1), r_mean)
        v = np.interp(i + frac, np.arange(stages + 1), vx)
        h, tp, ts, rho = annulus(w, pp, tt, v, air, rm, swirl)
        return h, tp, rm, v, ts

    for i in range(stages):
        t2 = t + dt[i]
        p2 = p * np.exp(eta * float(air @ (gas.s0(t2) - gas.s0(t))) / (gas.RU * air.sum()))
        dh = (gas.H(air, t2) - gas.H(air, t)) * 1000
        h1, tp1, rm, v, ts1 = radii(i, 0.0, pp=p, tt=t)
        u = om * rm
        psi, phi = dh / u**2, v / u
        vt1 = u * (1 - reaction[i] - psi / 2)
        vt2 = vt1 + dh / u
        h2, tp2, rm2, v2, _ = radii(i, 0.5, swirl=vt2, pp=p2 * 0.995, tt=t2)
        h3, tp3, rm3, v3, _ = radii(i, 1.0, pp=p2, tt=t2)
        rr = np.array([h1, rm * 1000, tp1]) / 1000
        a_in = free_vortex(vt1, rm, rr)
        rr2 = np.array([h2, rm2 * 1000, tp2]) / 1000
        a_mid = free_vortex(vt2, rm2, rr2)
        height = ((tp1 - h1) + (tp2 - h2)) / 2
        chord = height / aspect[i]
        if i == 0 and igv:
            c = height / igv_ar
            n = int(round(solidity[i] * 0.75 * 2 * np.pi * rm * 1000 / c))
            if module == "lpc":
                n = 29                      # not 33: their wakes would hit the fourth mode of the first rotor blade
            out = np.degrees(np.arctan2(a_in, v))
            ax = c * np.cos(np.radians(out[1] / 2))
            rows.append(Row(f"{module}-igv", module, "stator", 0, n, x, ax, h1 - 1.5, tp1 + 1.5, h1, tp1, c, 0.07,
                            (0.0, 0.0, 0.0), tuple(out), solidity[i] * 0.75, 0.0, "inlet guide vane"))
            x += ax + gaps * c
        b1 = np.degrees(np.arctan2(om * rr - a_in, v))
        b2 = np.degrees(np.arctan2(om * rr2 - a_mid, v2))
        n = int(round(solidity[i] * 2 * np.pi * rm * 1000 / chord))
        camber = b1 - b2
        dev = 0.23 * camber / np.sqrt(solidity[i])
        ax = chord * np.cos(np.radians((b1[1] + b2[1]) / 2))
        rows.append(Row(f"{module}-r{i+1}", module, "rotor", i + 1, n, x, ax, h1, tp1, h2, tp2, chord, tc,
                        tuple(-b1), tuple(-(b2 - dev)), solidity[i], rpm))
        x += ax + gaps * chord
        # stator returns the swirl to what the next rotor wants (axial after the last stage)
        if i + 1 < stages:
            u3 = om * rm3
            dh_n = gas.cp_mass(air, t2) * 1000 * dt[i + 1]
            vt3 = u3 * (1 - reaction[i + 1] - dh_n / u3**2 / 2)
        else:
            vt3 = 0.0 if exit_swirl_kill else vt1
        rr3 = np.array([h3, rm3 * 1000, tp3]) / 1000
        a2 = np.degrees(np.arctan2(a_mid, v2))
        a3 = np.degrees(np.arctan2(free_vortex(vt3, rm3, rr3), v3))
        sol_s = solidity[i] * 1.08
        c_s = ((tp2 - h2) + (tp3 - h3)) / 2 / (aspect[i] * 1.05)
        n_s = int(round(sol_s * 2 * np.pi * rm2 * 1000 / c_s))
        while np.gcd(n_s, n) > 2:
            n_s += 1
        dev_s = 0.23 * (a2 - a3) / np.sqrt(sol_s)
        ax_s = c_s * np.cos(np.radians((a2[1] + a3[1]) / 2))
        rows.append(Row(f"{module}-s{i+1}", module, "stator", i + 1, n_s, x, ax_s, h2, tp2, h3, tp3, c_s, tc,
                        tuple(a2), tuple(a3 - dev_s), sol_s, 0.0))
        x += ax_s + gaps * c_s
        w1, w2v = np.hypot(v, om * rm - vt1), np.hypot(v2, om * rm2 - vt2)
        a_s = np.sqrt(1.4 * 287 * ts1)
        info.append(Stage(module, i + 1, u, v, dh / 1000, psi, phi, p, t, p2, t2, w2v / w1,
                          1 - w2v / w1 + (dh / u) / (2 * solidity[i] * w1),
                          float(np.hypot(v, om * rr[2] - a_in[2]) / a_s), reaction=reaction[i]))
        p, t = p2, t2
    return rows, info, x - gaps * c_s


def turbine(module, w, mix, p0, t0, t_out, p_out, rpm, stages, r_mean, vx, reaction, aspect, zweifel, gaps, x0, tc, split=None):
    """Repeating-stage axial turbine, stators first."""
    om = rpm * np.pi / 30
    dt = np.asarray(split if split is not None else [1.0] * stages, float)
    dt = dt / dt.sum() * (t0 - t_out)
    eta = float((mix @ (gas.s0(t0) - gas.s0(t_out))) / (gas.RU * mix.sum() * np.log(p0 / p_out)))
    rows, info, x, t, p = [], [], x0, t0, p0
    grid = np.arange(stages + 1)
    vt_in = 0.0
    for i in range(stages):
        t2 = t - dt[i]
        p2 = p * np.exp(-float(mix @ (gas.s0(t) - gas.s0(t2))) / (eta * gas.RU * mix.sum()))
        dh = (gas.H(mix, t) - gas.H(mix, t2)) / gas.mass(mix) * 1000
        rm, rmid, rout = (np.interp(i + f, grid, r_mean) for f in (0.0, 0.5, 1.0))
        v, vm, vo = (np.interp(i + f, grid, vx) for f in (0.0, 0.5, 1.0))
        u = om * rmid
        psi = dh / u**2
        vt2 = u * (psi / 2 + 1 - reaction[i])       # rotor inlet swirl
        vt3 = vt2 - dh / u                          # rotor exit swirl
        h1, tp1, *_ = annulus(w, p, t, v, mix, rm, vt_in, 0.96)
        h2, tp2, ts2, _ = annulus(w, p * 0.985, t, vm, mix, rmid, vt2, 0.95)
        h3, tp3, *_ = annulus(w, p2, t2, vo, mix, rout, vt3, 0.96)
        r2 = np.array([h2, rmid * 1000, tp2]) / 1000
        r3 = np.array([h3, rout * 1000, tp3]) / 1000
        r1 = np.array([h1, rm * 1000, tp1]) / 1000
        a_in = np.degrees(np.arctan2(free_vortex(vt_in, rm, r1), v))
        a_out = np.degrees(np.arctan2(free_vortex(vt2, rmid, r2), vm))

        def blade(ain, aout, height, rr, ar, zw):
            c_ax = height / ar
            m = np.radians([ain[1], aout[1]])
            s = zw * c_ax / (2 * np.cos(m[1]) ** 2 * abs(np.tan(m[1]) - np.tan(m[0])))
            return c_ax, max(8, int(round(2 * np.pi * rr * 1000 / s)))

        c_ax, n_v = blade(a_in, a_out, ((tp1 - h1) + (tp2 - h2)) / 2, rmid, aspect[i][0], zweifel)
        stag = np.radians((a_in[1] * 0.35 + a_out[1] * 0.65))
        rows.append(Row(f"{module}-n{i+1}", module, "stator", i + 1, n_v, x, c_ax, h1, tp1, h2, tp2, c_ax / np.cos(stag),
                        tc, tuple(a_in), tuple(a_out), 0.0, 0.0, "nozzle"))
        x += c_ax * (1 + gaps)
        b2 = np.degrees(np.arctan2(free_vortex(vt2, rmid, r2) - om * r2, vm))
        b3 = np.degrees(np.arctan2(free_vortex(vt3, rout, r3) - om * r3, vo))
        c_ax, n_b = blade(b2, b3, ((tp2 - h2) + (tp3 - h3)) / 2, rmid, aspect[i][1], zweifel)
        while np.gcd(n_b, n_v) > 2:
            n_b += 1
        stag = np.radians((b2[1] * 0.35 + b3[1] * 0.65))
        rows.append(Row(f"{module}-r{i+1}", module, "rotor", i + 1, n_b, x, c_ax, h2, tp2, h3, tp3, c_ax / np.cos(stag),
                        tc, tuple(b2), tuple(b3), 0.0, rpm))
        x += c_ax * (1 + gaps)
        a_snd = np.sqrt(1.32 * gas.r_mass(mix) * 1000 * ts2)
        info.append(Stage(module, i + 1, u, vm, dh / 1000, psi, vm / u, p, t, p2, t2, reaction=reaction[i],
                          zweifel=zweifel, m_rel_tip=float(np.hypot(vm, vt2) / a_snd)))
        t, p, vt_in = t2, p2, vt3
    return rows, info, x - c_ax * gaps


def build(point=None):
    """Size all 19 stages. Aerodynamic design point is the peak rating, where flow is highest at 15 C."""
    pt = point or ratings.points()["peak"]
    T, P = pt.t, pt.p
    rows, stages, marks = [], [], {}
    lpc_r = [0.4200, 0.4215, 0.4215, 0.4190, 0.4150, 0.4100]
    r, s, x = compressor("lpc", pt.w2, P["2"], T["2"], P["25"] / 0.985, T["25"], ratings.N_LP, 5, lpc_r,
                         [172, 172, 170, 168, 165, 160], [0.62] * 5, [2.3, 2.2, 2.0, 1.9, 1.8], [1.25, 1.25, 1.3, 1.3, 1.3],
                         0.26, 0.0, 0.065, split=[1.05, 1.05, 1.0, 0.95, 0.90])
    rows += r; stages += s; marks["lpc_exit"] = x
    x += 335.0                                            # gooseneck: front bearings, radial drive, struts
    marks["hpc_in"] = x
    hpc_r = [0.2360, 0.2420, 0.2475, 0.2520, 0.2555, 0.2580, 0.2600, 0.2612, 0.2618, 0.2620]
    r, s, x = compressor("hpc", pt.w25, P["25"], T["25"], P["3"] * 1.02, T["3"], ratings.N_HP, 9, hpc_r,
                         [184, 186, 186, 184, 181, 177, 172, 167, 161, 152], [0.60] * 9,
                         [2.1, 1.95, 1.8, 1.7, 1.6, 1.5, 1.42, 1.36, 1.3], [1.35, 1.3, 1.3, 1.28, 1.27, 1.26, 1.25, 1.25, 1.25],
                         0.22, x, 0.055, split=[0.92, 1.0, 1.04, 1.05, 1.04, 1.02, 0.99, 0.97, 0.94])
    rows += r; stages += s; marks["hpc_exit"] = x
    x += 372.0                                            # diffuser and combustor
    marks["hpt_in"] = x
    n5 = np.array(pt.extra["n5"])
    f_lpt = 0.025
    w45 = pt.w_exh - f_lpt * pt.w25
    mix = n5 / gas.mass(n5)
    w41 = w45 - 0.055 * pt.w25
    t45r = gas.T_from_H(mix, gas.H(mix, T["41"]) - pt.hpt_power / w41, T["45"])
    r, s, x = turbine("hpt", w41, mix, P["4"], T["41"], t45r, P["45"], ratings.N_HP, 1, [0.3520, 0.3520], [170, 300],
                      [0.40], [(0.80, 1.18)], 0.90, 0.26, x, 0.17)
    rows += r; stages += s; marks["hpt_exit"] = x
    x += 42.0
    marks["lpt_in"] = x
    t5r = gas.T_from_H(mix, gas.H(mix, T["45"]) - pt.lpt_power / w45, T["5"])
    r, s, x = turbine("lpt", w45, mix, P["45"], T["45"], t5r, P["5"], ratings.N_LP, 4, [0.4150, 0.4400, 0.4600, 0.4740, 0.4800],
                      [225, 232, 238, 240, 236], [0.42, 0.45, 0.46, 0.50], [(1.8, 3.1), (2.6, 3.9), (3.1, 4.5), (3.4, 4.9)],
                      1.0, 0.24, x, 0.12, split=[0.90, 1.0, 1.05, 1.05])
    rows += r; stages += s; marks["lpt_exit"] = x
    marks["trf_exit"] = x + 215.0
    return rows, stages, marks


def as_dict():
    rows, stages, marks = build()
    return {"rows": [asdict(r) for r in rows], "stages": [asdict(s) for s in stages], "stations_x": marks}


if __name__ == "__main__":
    rows, stages, marks = build()
    print("stage   U    Vx    dh   psi   phi  deHaller   DF  Mrel  T0out  P0out")
    for s in stages:
        print(f"{s.module}{s.n}  {s.u:5.0f} {s.vx:4.0f} {s.dh:6.1f} {s.psi:5.2f} {s.phi:5.2f}   {s.de_haller:5.2f}  {s.diffusion:5.2f} {s.m_rel_tip:5.2f} {s.t0_out:6.0f} {s.p0_out:6.0f}")
    print("\nrow       count   x_le   axial  hub>    tip>    >hub    >tip   chord  in-angle(mid) out-angle(mid)")
    for r in rows:
        print(f"{r.name:9s} {r.count:4d} {r.x_le:7.1f} {r.axial:6.1f}  {r.hub_in:6.1f} {r.tip_in:6.1f}  {r.hub_out:6.1f} {r.tip_out:6.1f}  {r.chord:6.1f}  {r.beta_in[1]:7.1f} {r.beta_out[1]:7.1f}")
    print("\n", {k: round(v, 1) for k, v in marks.items()}, " airfoils:", sum(r.count for r in rows))

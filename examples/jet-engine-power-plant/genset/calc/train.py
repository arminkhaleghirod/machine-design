"""The complete shaft line: critical speeds, twist, fault torque, overspeed and engine thrust balance."""
from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor

import numpy as np

from . import aero, bearings, gas, gears, generator, ratings, rotor

T_LS = ratings.SHAFT_CAP * 1000 / (ratings.N_GEN * np.pi / 30)          # N m at the generator shaft


# ---------------------------------------------------------------- shaft definitions (metres)
def generator_rotor(journal=0.340, seat=0.74, fan=0.60, step=0.48, ov=0.42):
    """Sections from the exciter end to the coupling end. Diameters are set to keep the first critical speed above running."""
    m = generator.Machine()
    od, core = m.rotor_od / 1000, m.core / 1000
    ring = 3030.0                                     # kg/m: retaining ring 1835, end-turn copper 890, blocking 305
    side = [(0.18, step, 0, 1, 60), (0.14, fan, 0, 1, 250), (ov, seat, 0, 1, ring)]
    sec = [(0.55, 0.24, 0, 1, 190), (0.26, journal, 0, 1, 0), *side, (core, od, 0, 0.72, -270), *side[::-1],
           (0.26, journal, 0, 1, 0), (0.40, 0.36, 0, 1, 0)]
    b = rotor.Beam(sec, 0.10)
    x1 = 0.55 + 0.13
    x2 = x1 + 0.26 + 2 * (0.18 + 0.14 + ov) + core
    end = b.x[-1]
    b.disk(end - 0.05, 380.0, 20.0)                   # coupling hub and half the spacer
    j = core * np.pi / 32 * od**4 * 7850 * 0.97 + 2 * ring * ov * (0.565**2)
    return b, x1, x2, end, j


def pinion_rotor(g=gears.GearSet(), span=0.96):
    d = g.d1 / 1000
    f, j = g.overall_face / 1000, 0.220
    s = (span - f - 0.22) / 2
    sec = [(0.16, 0.18, 0.06, 1, 0), (0.22, j, 0.06, 1, 0), (s, 0.26, 0.06, 1, 0), (f, d, 0.06, 1, 0), (s, 0.26, 0.06, 1, 0),
           (0.22, j, 0.06, 1, 0), (0.20, 0.205, 0.06, 1, 0)]
    b = rotor.Beam(sec, 0.05)
    b.disk(b.x[-1] - 0.02, 171.0, 2.5)                # flange plus half the high speed coupling, weights from the CAD
    return b, 0.27, 0.27 + span


def wheel_rotor(g=gears.GearSet(), span=0.96):
    d = g.d2 / 1000
    f, j = g.overall_face / 1000, 0.280
    s = (span - f - 0.21) / 2
    sec = [(0.30, 0.20, 0, 1, 0), (0.21, j, 0, 1, 0), (s, 0.40, 0, 1, 0), (f, d * 0.97, 0, 1, 0), (s, 0.40, 0, 1, 0),
           (0.21, j, 0, 1, 0), (0.24, 0.33, 0, 1, 0)]
    b = rotor.Beam(sec, 0.06)
    b.disk(b.x[-1] - 0.03, 420.0, 22.0)
    return b, 0.405, 0.405 + span


def lateral(kind):
    g = gears.GearSet()
    ld = gears.loads(g, ratings.SHAFT_CAP)
    if kind == "generator":
        b, x1, x2, end, _ = generator_rotor()
        w = b.mass * 9.81 / 2
        brg = bearings.solve(bearings.lemon("generator", 340, 240, ratings.N_GEN, 0.48, -90.0), w, -90.0)
        rpm, probes = ratings.N_GEN, [x1, (x1 + x2) / 2, x2]
        ub = [((x1 + x2) / 2 - 0.5, 1), ((x1 + x2) / 2 + 0.5, 1)]
    elif kind == "pinion":
        b, x1, x2 = pinion_rotor()
        a = 180 - np.degrees(np.arctan2(ld["ft"], ld["fr"]))
        brg = bearings.solve(bearings.tilting("pinion", 220, 220, ratings.N_LP, 0.42, a), np.hypot(ld["ft"], ld["fr"]) / 2, a)
        rpm, probes = ratings.N_LP, [x1, (x1 + x2) / 2, x2]
        ub = [((x1 + x2) / 2, 1)]
    else:
        b, x1, x2 = wheel_rotor()
        f = np.array([ld["fr"] / 2, -ld["ft"] / 2 - b.mass * 9.81 / 2])
        a = float(np.degrees(np.arctan2(f[1], f[0])))
        brg = bearings.solve(bearings.lemon("wheel", 280, 210, ratings.N_GEN, 0.40, a), float(np.hypot(*f)), a)
        rpm, probes = ratings.N_GEN, [x1, (x1 + x2) / 2, x2]
        ub = [((x1 + x2) / 2, 1)]
    sup = [(x, brg["K"] * 1e6, brg["C"] * 1e3) for x in (x1, x2)]
    grade = 2.5e-3 / (rpm * np.pi / 30) * b.mass / len(ub)      # ISO 21940 G2.5, kg m, per plane
    rpms = np.arange(rpm * 0.15, rpm * 1.45, rpm / 150)
    amp = b.response(sup, [(x, grade) for x, _ in ub], probes, rpms)
    crit = sorted({round(c[0] / 10) * 10: c for k in range(3) for c in rotor.peaks(rpms, amp[:, k])}.values())
    run = amp[int(np.argmin(abs(rpms - rpm)))]
    return dict(kind=kind, mass=b.mass, bearing=brg, modes=b.damped_modes(sup, rpm, 4), critical=crit, rpm=rpm,
                running_amplitude=run.tolist(), length=float(b.x[-1]), curve=(rpms.tolist(), amp.tolist()))


# ---------------------------------------------------------------- twist
LS_SPACER = (0.320, 0.290)          # generator coupling spacer tube, sized to keep the first twist mode clear of 30 Hz


# Measured on the finished CAD (tools/inertia.py weighs the meshes; it agrees with the CAD volumes to a few percent).
# kg m2 about each shaft's own axis, and Nm/rad for the complete couplings between their flange faces.
CAD = dict(exciter=3.9, generator=3708.6, ls_coupling=38.9, wheel=513.0, pinion=10.03, hs_coupling=4.27, lp_front=14.99, lp_turbine=38.6,
           k_ls_coupling=41.47e6, k_hs_coupling=8.51e6)


def torsional(j_lpc=CAD["lp_front"], j_lpt=CAD["lp_turbine"], shaft_od=0.116, shaft_id=0.074):
    """Six inertias from the exciter to the low pressure turbine, referred to 1800 rpm. Couplings are shared between their neighbours."""
    g = gears.GearSet()
    u2, c = g.u**2, CAD
    tube = lambda od, idd, L: 79.3e9 * np.pi / 32 * (od**4 - idd**4) / L
    ser = lambda *k: 1 / sum(1 / x for x in k)
    k_ls = ser(tube(0.70, 0, 0.55), tube(0.36, 0, 0.85), c["k_ls_coupling"], tube(0.33, 0, 0.50))
    k_hs = ser(tube(0.205, 0.06, 0.45), c["k_hs_coupling"], tube(0.19, 0.10, 0.65))
    k_mid = tube(shaft_od, shaft_id, 1.45)
    mesh = 20e9 * g.b / 1000 * (g.db2 / 2000) ** 2                # tooth stiffness at the wheel base radius
    names = ["exciter", "generator", "wheel", "pinion", "LP compressor", "LP turbine"]
    ls, hs = c["ls_coupling"] / 2, c["hs_coupling"] / 2
    J = [c["exciter"], c["generator"] + ls, c["wheel"] + ls, (c["pinion"] + hs) * u2, (j_lpc + hs) * u2, j_lpt * u2]
    k = [tube(0.22, 0, 0.7), k_ls, mesh, k_hs * u2, k_mid * u2]
    return rotor.Train(names, J, k), dict(j_gen=c["generator"], j_wheel=c["wheel"], j_pin=c["pinion"], j_lpc=j_lpc, j_lpt=j_lpt, k_ls=k_ls, k_hs=k_hs, k_mid=k_mid)


def faults(tr):
    pt = ratings.points()["cold"]
    lpt, lpc = (v * 1000 / (ratings.N_GEN * np.pi / 30) for v in (pt.lpt_power * 0.995, pt.lpc_power))
    T = np.zeros(6)
    T[5], T[4] = lpt, -lpc
    T[1] = -(lpt - lpc)
    rated = lpt - lpc
    out = {}
    for kind in ("three-phase", "line-line"):
        t, s = rotor.short_circuit(tr, 1, T, rated, 0.17, 0.85, kind)
        out[kind] = dict(airgap=1 / (0.17 * 0.85) * (1.125 if kind == "line-line" else 1.0),
                         ls=float(abs(s[1]).max() / rated), mesh=float(abs(s[2]).max() / rated),
                         hs=float(abs(s[3]).max() / rated), mid=float(abs(s[4]).max() / lpt), t=t, shaft=s / rated)
    return out, rated, lpt, lpc


def overspeed(tr, stored=0.28, delay=0.12, connected=True):
    """Peak LP speed after the breaker opens at full load. Fuel is cut after `delay`; the hot gas path empties with
    time constant `stored`."""
    J = tr.J.sum() if connected else tr.J[2:].sum()
    w0 = ratings.N_GEN * np.pi / 30
    P = ratings.SHAFT_CAP * 1000
    dt, w, t, hist = 1e-3, w0, 0.0, []
    while t < 3:
        p = P if t < delay else P * np.exp(-(t - delay) / stored)
        drag = 0.012 * P * (w / w0) ** 3
        w += (p - drag) / (J * w) * dt
        t += dt
        hist.append(w / w0)
    hist = np.array(hist)
    lim = ratings.N_LP_MAX / ratings.N_LP
    over = np.flatnonzero(hist > lim)
    return dict(peak=float(hist.max()), limit=lim, t_limit=float(over[0] * dt) if len(over) else None, energy=0.5 * J * w0**2 / 1e6)


# ---------------------------------------------------------------- thrust
def thrust(point="peak"):
    """Axial load on each spool from gas forces on the blades plus cavity pressure on the disc faces. Aft is positive."""
    pt = ratings.points()[point]
    rows, stages, _ = aero.build(pt)
    st = {(s.module, s.n): s for s in stages}
    air = gas.humid_air(1.0)
    n5 = np.array(pt.extra["n5"]); hot = n5 / gas.mass(n5)

    def state(mod, p0, t0, v, vt):
        n = hot if mod in ("hpt", "lpt") else air
        cp, r = gas.cp_mass(n, t0) * 1000, gas.r_mass(n) * 1000
        ts = t0 - (v**2 + vt**2) / 2 / cp
        return p0 * (ts / t0) ** (cp / r), ts                # kPa
    area = lambda a, b: np.pi * (a**2 - b**2) / 1e6
    out = {}
    for mod in ("lpc", "hpc", "hpt", "lpt"):
        f, first, last = 0.0, None, None
        w = pt.w2 if mod in ("lpc", "hpc") else pt.w_exh
        for r in (r for r in rows if r.module == mod and r.kind == "rotor"):
            s = st[(mod, r.stage)]
            if mod in ("lpc", "hpc"):
                vt1 = s.u * (1 - s.reaction - s.psi / 2); vt2 = vt1 + s.psi * s.u
                p1, _ = state(mod, s.p0_in, s.t0_in, s.vx, vt1)
                p2, _ = state(mod, s.p0_out, s.t0_out, s.vx, vt2)
            else:
                vt2n = s.u * (s.psi / 2 + 1 - s.reaction); vt3 = vt2n - s.psi * s.u
                p1, _ = state(mod, s.p0_in * 0.985, s.t0_in, s.vx, vt2n)
                p2, _ = state(mod, s.p0_out, s.t0_out, s.vx, vt3)
            f += (p1 * area(r.tip_in, r.hub_in) - p2 * area(r.tip_out, r.hub_out)) * 1000   # N, aft positive
            first = first or (p1, r.hub_in)
            last = (p2, r.hub_out)
            # drum or disc spacer between this rotor and the next sees roughly the local static pressure
        out[mod] = dict(blades=f, first=first, last=last)
    P = pt.p
    lp_shaft, hp_seal = 60.0, 150.0
    l, h, ht, lt = out["lpc"], out["hpc"], out["hpt"], out["lpt"]
    hub_step = lambda d: np.pi * (d["first"][1] ** 2 - d["last"][1] ** 2) / 1e6 * (d["first"][0] + d["last"][0]) / 2 * 1000
    lpc_net = l["blades"] + l["first"][0] * area(l["first"][1], 95) * 1000 \
        - l["last"][0] * area(l["last"][1], 230) * 1000 - 110.0 * area(230, 95) * 1000 - hub_step(l)
    seal = 270.0
    lpt_net = lt["blades"] + (lt["first"][0] * 1.02) * area(lt["first"][1], seal) * 1000 + P["25"] * 0.92 * area(seal, lp_shaft) * 1000 \
        - 109.0 * area(lt["last"][1], lp_shaft) * 1000 - hub_step(lt)
    hpc_net = h["blades"] + P["25"] * 0.86 * area(h["first"][1], hp_seal) * 1000 \
        - P["3"] * 0.97 * area(h["last"][1], 205) * 1000 - 700.0 * area(205, hp_seal) * 1000 - hub_step(h)
    hpt_net = ht["blades"] + P["3"] * 0.60 * area(ht["first"][1], 205) * 1000 + 700.0 * area(205, hp_seal) * 1000 \
        - (ht["last"][0] * 1.03) * area(ht["last"][1], hp_seal) * 1000
    lp, hp = lpc_net + lpt_net, hpc_net + hpt_net
    return dict(lpc=lpc_net, lpt=lpt_net, lp=lp, hpc=hpc_net, hpt=hpt_net, hp=hp)


def fan_pull():
    """Forward pull the fan rotor used to put on the LP shaft at takeoff, N: bypass annulus, static pressure rise plus
    momentum change across the rotor."""
    b = ratings.base_engine()
    r_t, r_split = FAN_TIP, 0.47
    a = np.pi * (r_t**2 - r_split**2)
    ps = lambda p0, m: p0 / (1 + 0.2 * m**2) ** 3.5
    p1, p2 = 101.325, 101.325 * b["fpr"]
    return (ps(p2, 0.62) - ps(p1, 0.58)) * 1000 * a


FAN_TIP = 0.7745


def ball_bearing(fa, z=24, ball=31.75, pitch=262.0, angle=35.0, rpm=ratings.N_LP):
    """ISO 281 for a thrust-loaded ball bearing. Returns basic L10 hours and dynamic capacity in N."""
    a = np.radians(angle)
    g = ball * np.cos(a) / pitch
    fc = 39.9 * (1 + (1.04 * ((1 - g) / (1 + g)) ** 1.72) ** (10 / 3)) ** -0.3 * g**0.3 * (1 - g) ** 1.39 / (1 + g) ** (1 / 3) * 26**0.41
    c = 1.3 * fc * np.cos(a) ** 0.7 * z ** (2 / 3) * 3.647 * ball**1.4
    return (c / (0.66 * fa)) ** 3 * 1e6 / (60 * rpm), c


def balance_piston(residual=15000.0, r_out=300.0, r_in=125.0):
    """Pressure needed behind the LP turbine to leave a small, steady aft load on the thrust bearing."""
    out = {}
    for name in ("base", "peak", "hot", "cold"):
        t = thrust(name)["lp"]
        area = np.pi * (r_out**2 - r_in**2) / 1e6
        out[name] = dict(aft=t, dp=(t - residual) / area / 1000)
    return out


def mid_shaft(od=116.0, idd=74.0, yield_mpa=1100.0):
    """Shear in the LP shaft where it passes through the core, against its duty in the turbofan."""
    now = max(p.lpt_power for p in ratings.points().values()) * 995 / (ratings.N_LP * np.pi / 30)
    was = ratings.base_engine()["lpt_power"] * 1000 / (ratings.N_LP_100 * 0.985 * np.pi / 30)
    tau = 16 * now * 1000 * od / (np.pi * (od**4 - idd**4))
    steady = ratings.points()["base"].lpt_power * 995 / (ratings.N_LP * np.pi / 30)
    return dict(torque=now, steady=steady, turbofan=was, tau=tau, mises=tau * np.sqrt(3), safety=yield_mpa / (tau * np.sqrt(3)))


if __name__ == "__main__":
    with ProcessPoolExecutor() as ex:
        lat = list(ex.map(lateral, ["generator", "pinion", "wheel"]))
    for r in lat:
        print(f"{r['kind']:10s} {r['mass']:7.0f} kg, runs {r['rpm']:.0f} rpm; critical speeds (amplification):",
              ", ".join(f"{c:.0f} ({a:.1f})" for c, a in r["critical"]) or "none in range",
              f"| margin {min([abs(c/r['rpm']-1)*100 for c, _ in r['critical']] or [99]):.0f} %",
              f"| G2.5 shaft motion {max(r['running_amplitude']):.1f} um | film {r['bearing']['hmin']:.0f} um, {r['bearing']['tmax']:.0f} C, {r['bearing']['loss']:.0f} kW")
        print("            damped modes rpm (log dec):", ", ".join(f"{f:.0f} ({d:.2f})" for f, d in r["modes"]))
    tr, info = torsional()
    print("\ntrain:", {k: float(f"{v:.4g}") for k, v in info.items()})
    print("twist modes Hz:", np.round(tr.hz, 2).tolist(), " excitations: 30, 60, 84.17, 120, 168.3")
    f, rated, lpt, lpc = faults(tr)
    print(f"rated {rated/1000:.1f} kNm at generator; LP turbine {lpt/1000/gears.GearSet().u:.1f} kNm at its own shaft")
    for k, v in f.items():
        print(f"  {k:12s} air gap {v['airgap']:.1f} x rated ->  LS coupling {v['ls']:.2f}, gear mesh {v['mesh']:.2f}, HS coupling {v['hs']:.2f}, LP mid-shaft {v['mid']:.2f} x own steady torque")
    a, b = overspeed(tr), overspeed(tr, connected=False)
    print(f"load rejection: peak {100*a['peak']:.1f} % against certified limit {100*a['limit']:.1f} %, stored energy {a['energy']:.1f} MJ")
    print(f"if a coupling sheared: limit passed after {b['t_limit']} s, peak {100*b['peak']:.0f} %")
    th = thrust()
    print("\nthrust kN (aft +):", {k: round(float(v) / 1000, 1) for k, v in th.items() if k in ("lpc", "lpt", "lp")}, " fan used to pull forward", round(fan_pull() / 1000, 1))
    for k, v in balance_piston().items():
        print(f"  {k:5s} aft load {v['aft']/1000:.0f} kN -> piston pressure rise {v['dp']:.0f} kPa")
    lp = th["lp"]
    print(f"  thrust bearing basic L10: {ball_bearing(lp)[0]:.0f} h without piston, {ball_bearing(15000)[0]:.0f} h with it (capacity {ball_bearing(1)[1]/1000:.0f} kN)")
    print("  LP mid-shaft:", {k: round(float(v), 2) for k, v in mid_shaft().items()})

"""Engine cycle: what a CFM56-7B27 core can deliver as a generator drive.

1. Fit the turbofan to its certified takeoff point (thrust, fuel flow, pressure ratio, bypass ratio).
2. Keep that core, remove the fan, add two front compressor stages, expand to atmosphere.
3. Check the same component model against published industrial turbines.

Units: kg/s, K, kPa, kW. Station numbers follow ARP755.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import brentq, fsolve

from . import gas

P_ISA, T_ISA = 101.325, 288.15
IN_H2O = 0.24908  # kPa
CH4 = dict(lhv=50025.0, carbon=1.0, hydrogen=4.0)
JET_A = dict(lhv=43200.0, carbon=12.0, hydrogen=23.0)

# Certified and published inputs
TAKEOFF = dict(thrust=121.4, fuel=1.293, opr=29.0, bpr=5.1)  # ICAO databank v32B, CFM56-7B27/3
FAN_DIAMETER = 1.549  # m, 61 in


@dataclass
class Tech:
    """Component quality. These are my estimates for this engine generation, not CFM data."""
    eta_fan: float = 0.905       # polytropic, bypass stream
    eta_lpc: float = 0.885       # polytropic, fan hub plus booster
    eta_hpc: float = 0.905
    eta_hpt: float = 0.880
    eta_lpt: float = 0.910
    dp_comb: float = 0.050
    dp_duct: float = 0.015       # low to high pressure compressor transition
    cool_ngv: float = 0.070      # of core flow; mixes in ahead of the HP rotor and still does work there
    cool_hpt: float = 0.055      # mixes in behind the HP rotor
    cool_lpt: float = 0.025      # cavity purge and case cooling, mixes in behind the LP turbine
    eta_mech: float = 0.995
    accessories: float = 110.0   # kW, pumps on the accessory gearbox
    lpc_pr: float = 2.50         # fan hub plus booster at takeoff; LM6000's five-stage LPC is about 2.4


@dataclass
class Point:
    """One operating point. Everything downstream (gear, rotor, ducts) reads from here."""
    name: str
    power: float = 0.0           # kW at the LP shaft
    fuel: float = 0.0
    water: float = 0.0
    w2: float = 0.0
    w25: float = 0.0
    w_exh: float = 0.0
    t: dict = field(default_factory=dict)
    p: dict = field(default_factory=dict)
    pr_hpc: float = 0.0
    opr: float = 0.0
    lpt_power: float = 0.0
    lpc_power: float = 0.0
    hpt_power: float = 0.0
    lhv: float = CH4["lhv"]
    extra: dict = field(default_factory=dict)

    @property
    def eff(self):
        return self.power / (self.fuel * self.lhv)


def hot_section(n3, t3, p3, fuel, m_fuel, tech, core, water=0.0):
    """Combustor and cooled turbine inlet. n3 is the full core stream; core is its mass flow."""
    ngv, rot, lpt = (n3 * f for f in (tech.cool_ngv, tech.cool_hpt, tech.cool_lpt))
    n_b = n3 - ngv - rot - lpt
    n4, t4 = gas.burn(n_b, t3, m_fuel, water=water, **fuel)
    n41 = n4 + ngv
    t41 = gas.T_from_H(n41, gas.H(n4, t4) + gas.H(ngv, t3), t4)
    return dict(n4=n4, t4=t4, n41=n41, t41=t41, p4=p3 * (1 - tech.dp_comb), rot=rot, lpt=lpt)


def takeoff(tech: Tech = Tech()):
    """Solve total airflow and fan pressure ratio so thrust and LP shaft power both balance."""
    thrust, m_fuel, opr, bpr = (TAKEOFF[k] for k in ("thrust", "fuel", "opr", "bpr"))
    pr_hpc = opr / (tech.lpc_pr * (1 - tech.dp_duct))

    def run(w, fpr):
        core, byp = w / (1 + bpr), w * bpr / (1 + bpr)
        nc, nb = gas.humid_air(core), gas.humid_air(byp)
        t13, p_fan = gas.compress(nb, T_ISA, fpr, tech.eta_fan)
        t25, p_lpc = gas.compress(nc, T_ISA, tech.lpc_pr, tech.eta_lpc)
        t3, p_hpc = gas.compress(nc, t25, pr_hpc, tech.eta_hpc)
        p3 = P_ISA * opr
        hs = hot_section(nc, t3, p3, JET_A, m_fuel, tech, core)
        need = p_hpc / tech.eta_mech + tech.accessories
        t45r, pr_hpt = gas.expand_for_power(hs["n41"], hs["t41"], need, tech.eta_hpt)
        n45 = hs["n41"] + hs["rot"]
        t45 = gas.T_from_H(n45, gas.H(hs["n41"], t45r) + gas.H(hs["rot"], t3), t45r)
        p45 = hs["p4"] / pr_hpt
        lpt_need = (p_fan + p_lpc) / tech.eta_mech
        t5r, pr_lpt = gas.expand_for_power(n45, t45, lpt_need, tech.eta_lpt)
        n5 = n45 + hs["lpt"]
        t5 = gas.T_from_H(n5, gas.H(n45, t5r) + gas.H(hs["lpt"], (t3 + t25) / 2), t5r)
        p5 = p45 / pr_lpt
        return locals()

    def jet(n, t, p, loss, cv):
        pr = p * (1 - loss) / P_ISA
        ts = gas.expand(n, t, max(pr, 1.0001), 1.0)[0]
        v = cv * np.sqrt(max(0.0, 2000 * (gas.H(n, t) - gas.H(n, ts)) / gas.mass(n)))
        return v, gas.mass(n) * v / 1000

    def residual(x):
        r = run(x[0] * 350, x[1])
        v19, f19 = jet(r["nb"], r["t13"], P_ISA * x[1], 0.015, 0.985)
        v9, f9 = jet(r["n5"], r["t5"], r["p5"], 0.010, 0.985)
        # At takeoff the core jet of a mixed-duty separate-flow fan runs near 1.45 times the bypass jet.
        return [(f19 + f9) / thrust - 1, v9 / v19 / 1.45 - 1]

    sol, info, ok, msg = fsolve(residual, [1.0, 1.65], full_output=True)
    if ok != 1:
        raise RuntimeError(msg)
    w, fpr = sol[0] * 350, sol[1]
    r = run(w, fpr)
    ann = np.pi / 4 * FAN_DIAMETER**2 * (1 - 0.30**2)
    flow_fn = gas.mass(r["hs"]["n41"]) * np.sqrt(gas.r_mass(r["hs"]["n41"]) * r["hs"]["t41"]) / r["hs"]["p4"]
    return dict(w=w, fpr=fpr, core=r["core"], pr_hpc=pr_hpc, t25=r["t25"], t3=r["t3"], p3=r["p3"],
                t4=r["hs"]["t4"], t41=r["hs"]["t41"], t45=r["t45"], p45=r["p45"], pr_hpt=r["pr_hpt"],
                pr_lpt=r["pr_lpt"], t5=r["t5"], p5=r["p5"], lpt_power=r["lpt_need"], fan_power=r["p_fan"],
                lpc_power=r["p_lpc"], hpc_power=r["p_hpc"], flow_fn=flow_fn, specific_flow=w / ann,
                w25c=r["core"] * np.sqrt(r["t25"] / T_ISA) / (tech.lpc_pr * (1 - tech.dp_duct)))


def genset(base, t41, *, tech: Tech = Tech(), t_amb=T_ISA, p_amb=P_ISA, rh=0.60, lpc_pr=None, water_ratio=0.0,
           dp_in=4 * IN_H2O, dp_ex=6 * IN_H2O, diffuser_loss=0.035, eta_lpt=0.900, name="") -> Point:
    """The same core driving a generator.

    Both turbine nozzles stay choked, so the HP turbine pressure ratio and the flow capacity ahead of it
    are fixed by the hardware. That closes the match without needing compressor maps.
    """
    lpc_pr = lpc_pr or tech.lpc_pr
    p2 = p_amb - dp_in
    x = gas.saturation_humidity(t_amb - 273.15, rh, p_amb * 1000)
    unit = gas.humid_air(1.0, x)
    t25, w_lpc = gas.compress(unit, t_amb, lpc_pr, tech.eta_lpc)
    p25 = p2 * lpc_pr * (1 - tech.dp_duct)

    def core(pr):
        t3, w_hpc = gas.compress(unit, t25, pr, tech.eta_hpc)

        def miss(f):
            return hot_section(unit, t3, p25 * pr, CH4, f, tech, 1.0, water=water_ratio * f)["t41"] - t41
        f = brentq(miss, 1e-4, 0.05)
        hs = hot_section(unit, t3, p25 * pr, CH4, f, tech, 1.0, water=water_ratio * f)
        t45r, w_hpt = gas.expand(hs["n41"], hs["t41"], base["pr_hpt"], tech.eta_hpt)
        flow = base["flow_fn"] * hs["p4"] / np.sqrt(gas.r_mass(hs["n41"]) * hs["t41"]) / gas.mass(hs["n41"])
        return t3, w_hpc, f, hs, t45r, w_hpt, flow

    def balance(pr):
        t3, w_hpc, f, hs, t45r, w_hpt, flow = core(pr)
        return w_hpt * tech.eta_mech - w_hpc - tech.accessories / flow

    pr = brentq(balance, 5.0, 22.0)
    t3, w_hpc, f, hs, t45r, w_hpt, w = core(pr)
    n45 = hs["n41"] + hs["rot"]
    t45 = gas.T_from_H(n45, gas.H(hs["n41"], t45r) + gas.H(hs["rot"], t3), t45r)
    p45 = hs["p4"] / base["pr_hpt"]
    p5 = (p_amb + dp_ex) / (1 - diffuser_loss)
    t5r, w_lpt = gas.expand(n45, t45, p45 / p5, eta_lpt)
    n5 = n45 + hs["lpt"]
    t5 = gas.T_from_H(n5, gas.H(n45, t5r) + gas.H(hs["lpt"], (t3 + t25) / 2), t5r)
    shaft = w * (w_lpt * tech.eta_mech - w_lpc)
    pt = Point(name=name, power=shaft, fuel=f * w, water=water_ratio * f * w, w2=w, w25=w, w_exh=gas.mass(n5) * w,
               pr_hpc=pr, opr=p25 * pr / p2, lpt_power=w * w_lpt, lpc_power=w * w_lpc, hpt_power=w * w_hpt)
    pt.t = {"2": t_amb, "25": t25, "3": t3, "4": hs["t4"], "41": hs["t41"], "45": t45, "5": t5}
    pt.p = {"2": p2, "25": p25, "3": p25 * pr, "4": hs["p4"], "45": p45, "5": p5}
    pt.extra = {"w25c": w * np.sqrt(t25 / T_ISA) / (p25 / P_ISA), "n5": (n5 * w).tolist(), "pr_lpt": p45 / p5,
                "gamma5": gas.gamma(n5, t5), "r5": gas.r_mass(n5), "cp5": gas.cp_mass(n5, t5)}
    return pt


def simple_cycle(w_exh, pr, t_exh, *, tech: Tech = Tech(), dp_in=0.0, dp_ex=0.0, train=1.0):
    """Validation model: given a published exhaust flow, exhaust temperature and pressure ratio, predict power."""
    unit = gas.humid_air(1.0)
    p2 = P_ISA - dp_in
    t3, wc = gas.compress(unit, T_ISA, pr, 0.895)

    def run(f):
        hs = hot_section(unit, t3, p2 * pr, CH4, f, tech, 1.0)
        p5 = (P_ISA + dp_ex) / (1 - 0.035)
        split = 0.62  # pressure ratio exponent taken by the compressor turbine; only places the cooling air
        tot = hs["p4"] / p5
        ta, wa = gas.expand(hs["n41"], hs["t41"], tot**split, tech.eta_hpt)
        nb = hs["n41"] + hs["rot"]
        tb = gas.T_from_H(nb, gas.H(hs["n41"], ta) + gas.H(hs["rot"], t3), ta)
        tc, wb = gas.expand(nb, tb, tot ** (1 - split), tech.eta_lpt)
        n5 = nb + hs["lpt"]
        t5 = gas.T_from_H(n5, gas.H(nb, tc) + gas.H(hs["lpt"], t3), tc)
        return t5, (wa + wb) * tech.eta_mech - wc, gas.mass(n5), hs["t41"]

    f = brentq(lambda q: run(q)[0] - t_exh, 0.008, 0.035)
    t5, work, m5, t41 = run(f)
    w = w_exh / m5
    return dict(power=work * w * train, eff=work * train / (f * CH4["lhv"]), t41=t41)


REFERENCE = [  # name, exhaust kg/s, pressure ratio, exhaust K, published kW, published efficiency, driveline factor, losses
    ("GE LM2500+ (shaft)", 85.9, 23.1, 518 + 273.15, 30200, 3600 / 9227, 1.0, (0, 0)),
    ("Kawasaki L30A-01D (electric)", 322.6 / 3.6, 24.9, 517 + 273.15, 34380, 3600 / 8870, 0.965, (0, 0)),
    ("Kawasaki L20A-01D (electric)", 215.3 / 3.6, 18.6, 542 + 273.15, 18420, 3600 / 10530, 0.965, (0, 0)),
]


def validate():
    rows = []
    for name, w, pr, t, kw, eff, train, (a, b) in REFERENCE:
        r = simple_cycle(w, pr, t, dp_in=a, dp_ex=b, train=train)
        rows.append((name, kw, r["power"], eff, r["eff"], r["t41"]))
    return rows


if __name__ == "__main__":
    print("Published turbines: power kW and efficiency, published vs model")
    for n, kw, got, e, ge, t41 in validate():
        print(f"  {n:32s} {kw:7.0f} vs {got:7.0f} ({100*(got/kw-1):+5.1f} %)   {100*e:4.1f} vs {100*ge:4.1f} %   T41 {t41:.0f} K")
    b = takeoff()
    print("\nTurbofan fitted to certified takeoff point")
    for k in ("w", "core", "fpr", "specific_flow", "pr_hpc", "t3", "t4", "t41", "t45", "t5", "p5", "pr_hpt", "pr_lpt",
              "lpt_power", "fan_power", "lpc_power", "hpc_power", "w25c"):
        print(f"  {k:14s} {b[k]:10.3f}")
    print("\nGenerator duty, ISO day, 4/6 in H2O losses")
    for label, dt, wr in (("takeoff firing, dry", 0, 0), ("takeoff firing, water 1.0", 0, 1.0), ("-40 K, dry", -40, 0),
                          ("-40 K, water 1.0", -40, 1.0), ("-60 K, water 1.0", -60, 1.0), ("-80 K, water 1.0", -80, 1.0)):
        p = genset(b, b["t41"] + dt, water_ratio=wr, name=label)
        print(f"  {label:27s} {p.power:7.0f} kW  eff {100*p.eff:4.1f} %  W {p.w2:5.1f}  exh {p.w_exh:5.1f} kg/s {p.t['5']-273.15:4.0f} C"
              f"  OPR {p.opr:4.1f}  fuel {p.fuel:5.3f}  T41 {p.t['41']:.0f} K  T45 {p.t['45']-273.15:.0f} C  W25c {p.extra['w25c']:.2f}")

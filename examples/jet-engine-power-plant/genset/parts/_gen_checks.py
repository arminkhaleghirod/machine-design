"""Engineering checks of the generator: strength at overspeed, cooling, short circuit, bearings, clearances, losses and weights.

Loads, speeds and film data come from build/basis.json. Weights and inertias come from the finished CAD parts.
"""
from __future__ import annotations

import json
import math

import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt
from OCP.GProp import GProp_GProps
from scipy.optimize import brentq
from scipy.signal import lfilter

from .. import layout as L
from ..calc import feet, skid
from ..checks import Checks
from ..kit import ISO, MAT, ROOT
from . import _gen_winding as W

G9 = 9.80665
RHO_AIR, CP_AIR = 1.10, 1007.0                              # air at about 45 C


def tensile_area(d):
    return math.pi / 4 * (d - 0.9382 * ISO[d][0]) ** 2


def inertia_about_shaft(it):
    """Total mass and polar inertia of an item about the generator axis, with its placements. kg, kg m2."""
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(it.shape.wrapped, p)
    rho = it.mass / p.Mass()                                # kg/mm3, keeps any weight given by hand
    j = 0.0
    for m in it.mats:
        r, t = m[:3, :3], m[:3, 3]
        o, d = r.T @ (np.array([0, L.Y_GEN, L.Z_CL]) - t), r.T @ np.array([1.0, 0, 0])
        j += p.MomentOfInertia(gp_Ax1(gp_Pnt(*map(float, o)), gp_Dir(*map(float, d))))
    return it.mass * len(it.mats), j * rho * 1e-6


def weights(items, turning):
    """Sum up the machine: rotor mass, centre, inertia; exciter rotor; stator; total."""
    out = dict(rotor=0.0, rotor_x=0.0, j=0.0, j_exc=0.0, m_exc=0.0, total=0.0, core=0.0, copper=0.0, field=0.0)
    for it in items.values():
        n = len(it.mats)
        m = it.mass * n
        out["total"] += m
        if it.pn == "GN-101":
            out["core"] = m
        if it.pn in ("GN-204", "GN-208", "GN-209"):
            out["copper"] += m
        if turning(it):
            mm, j = inertia_about_shaft(it)
            c = it.shape.center()
            x = sum((q @ np.array([c.X, c.Y, c.Z, 1.0]))[0] for q in it.mats) / n
            out["rotor"] += m
            out["rotor_x"] += m * x
            out["j"] += j
            if it.pn[3:5] in ("77", "78", "79"):
                out["j_exc"] += j
                out["m_exc"] += m
    out["rotor_x"] /= out["rotor"]
    return out


# ---------------------------------------------------------------- cooling air
def flow_network(g, q_need):
    """Air flow in one half of the machine. Unknown: pressure behind the fan above the hot side. Loss factors from standard duct data.

    Paths from the end space to the core back: air gap and stator ducts; rotor channels (which pump by themselves), then the same
    ducts; holes in the bulkhead that serve the end winding. Outside them: end shield windows, fan, frame passages, top outlet."""
    m = g.GEN
    bore, ring = m.bore / 2000, g.RING_OD / 2000
    a_gap = math.pi * (bore**2 - ring**2)
    pitch = 2 * math.pi / m.slots
    n = m.ducts / 2
    a_throat = n * m.slots * (0.6345 * pitch - 2 * g.WEDGE_Z[2] / 1000 - 0.005) * m.duct_w / 1000            # past the wedge, spacer taken off
    a_tooth = n * m.slots * (0.690 * pitch - m.slot_w / 1000 - 0.005) * m.duct_w / 1000
    a_yoke = n * (2 * math.pi * 0.86 - 2 * m.slots * 0.005) * m.duct_w / 1000
    a_sub = 40 * g.SUB_W * g.SUB_H * 1e-6
    a_hole = g.VENT_N * math.pi / 4 * (g.VENT_D / 1000) ** 2
    a_win = 12 * 0.72 * math.radians(2 * g.WIN[2]) * (g.WIN[1] ** 2 - g.WIN[0] ** 2) / 2 * 1e-6                # screens let 72 % through
    a_out = g.OUTLET[0] * g.OUTLET[1] * 1e-6 / 2
    a_fan = math.pi * (g.FAN_TIP**2 - (g.FAN_RIM + g.FAN_FOOT) ** 2) * 1e-6
    dyn = lambda q, a: 0.5 * RHO_AIR * q * abs(q) / a**2       # keeps its sign, so a path may run backwards
    dh = 2 * m.duct_w / 1000
    f_duct = 0.032 * 0.125 / dh
    ducts = lambda q: 0.9 * dyn(q, a_throat) + (0.5 + f_duct) * dyn(q, a_tooth) + 0.7 * dyn(q, a_yoke)
    gap = lambda q: (0.5 + 1.0 + 0.030 * 0.47 / 0.030) * dyn(q, a_gap)
    w = 188.5
    pump = 0.5 * RHO_AIR * w**2 * ((g.R_ROT / 1000) ** 2 - 0.452**2) * 0.85
    a_vent = 40 * g.VENTS / 2 * 0.036 * 0.006
    rotor = lambda q: (1.5 + 0.04 * 0.45 / 0.024) * dyn(q, a_sub) + 2.2 * dyn(q, a_vent)

    def split(p):
        """Flows through gap, rotor and bulkhead for a pressure p behind the fan."""
        def rest(qg):
            pin = p - gap(qg)                                # pressure in the air gap
            qr = brentq(lambda q: rotor(q) - (p + pump - pin), -40, 40)
            return ducts(qg + qr) - pin
        qg = brentq(rest, -30, 30)
        qr = brentq(lambda q: rotor(q) - (gap(qg) + pump), -40, 40)
        qb = a_hole * math.sqrt(max(p, 0) / (0.5 * RHO_AIR * 2.6))
        return qg, qr, qb

    def fan(q):
        """Total pressure rise of the fan from its blade angles: velocity triangle at mid height with deviation, less losses."""
        u = w * (g.FAN_TIP + g.FAN_RIM + g.FAN_FOOT) / 2000
        va = q / a_fan
        out = math.tan(math.radians(g.FAN_OUT + 1.3))         # air leaves at the metal angle at mid height plus 1.3 degrees of deviation
        dv = u - va * out
        return RHO_AIR * u * dv * 0.72

    outer = lambda q: 1.9 * dyn(q, a_win) + 1.4 * dyn(q, a_out) + 0.35 * dyn(q, a_fan) + 60 * (q / (q_need / 2)) ** 2
    q = brentq(lambda q: fan(q) - outer(q) - brentq(lambda p: sum(split(p)) - q, 0.1, 60000), 2.0, 12.0)
    p = fan(q) - outer(q)
    qg, qr, qb = split(p)
    return dict(total=2 * q, gap=2 * qg, rotor=2 * qr, holes=2 * qb, p_fan=fan(q), p_end=p, v_gap=qg / a_gap, v_throat=(qg + qr) / a_throat, v_tooth=(qg + qr) / a_tooth, v_yoke=(qg + qr) / a_yoke,
                v_sub=qr / a_sub, v_win=q / a_win, v_out=2 * q / (2 * a_out), dh=dh, fan_kw=2 * q * fan(q) / 0.62 / 1000)


# ---------------------------------------------------------------- stator bar temperature
def bar_temperature(g, b, flow, loss):
    """Rise of the hottest copper and of the embedded detector over the cooling air at the inlet, K. Heat path per metre of slot."""
    m = g.GEN
    amps = b["amps"]
    per_bar = amps**2 * 2.25e-8 / (m.bar_cu * 1e-6) * 1.10                 # W/m, 95 C copper, 10 % extra for eddy currents in the strands
    wall = (W.BAR_W - W.CAV_W) / 2000
    side = 2 * 0.0416
    d_wall = per_bar * wall / (0.25 * side)
    d_fit = per_bar * 0.25e-3 / (0.16 * side)
    iron = 1.6 * 2.6 * (b["b_tooth"] / 1.5) ** 2 * b["m_teeth"] / (m.slots * (m.core - m.ducts * m.duct_w) / 1000)      # W per metre of tooth
    heat = 2 * per_bar * m.core / (m.core - m.ducts * m.duct_w) + iron
    area = (2 * math.pi * 0.692 / m.slots - m.slot_w / 1000) * m.slot_h / 1000                                       # one tooth face
    flux = heat * g.PK / 1000 / (2 * area)
    re = flow["v_tooth"] * flow["dh"] / 1.9e-5
    nu = 0.023 * re**0.8 * 0.71**0.4 * (1 + (flow["dh"] / 0.125) ** 0.7)                                              # short duct
    h = nu * 0.0285 / flow["dh"]
    d_film = flux / h
    d_axial = flux * (g.PK / 2000) / (3 * 4.4)                                                                        # mean over half a packet, 4.4 W/m K across the sheets
    fan_heat = flow["p_fan"] / 0.62 / (RHO_AIR * CP_AIR)
    to_ducts = (0.62 * loss["stator_copper"] + 0.35 * loss["core"] + 0.6 * loss["field"] + 0.8 * loss["windage"] + 0.35 * loss["stray"]) * 1000
    d_air = fan_heat + 0.75 * to_ducts / ((flow["gap"] + flow["rotor"]) * RHO_AIR * CP_AIR)
    surface = d_air + d_film + d_axial + d_fit
    return dict(copper=surface + d_wall, detector=surface + d_wall * 0.92, wall=d_wall, fit=d_fit, film=d_film, axial=d_axial, air=d_air, h=h, per_bar=per_bar)


# ---------------------------------------------------------------- short circuit on the feet
def jacking(g, load, lift=60e-6, mu=0.030):
    """Shaft standing still on jacking oil. Solves the film round the pocket (Reynolds, no turning) for a given lift.
    Returns pocket pressure, Pa, that carries the load, and the flow, m3/s."""
    r, c, ln = g.JR / 1000, (g.BR_LOBE - g.JR) / 1000, 0.240
    a, w = g.JACK[0] / 1000, g.JACK[1] / 1000
    nx, nt = 49, 145
    x, th = np.linspace(-ln / 2, ln / 2, nx), np.radians(np.linspace(-72, 72, nt))
    dx, ds = x[1] - x[0], r * (th[1] - th[0])
    h3 = lambda t: (lift + c * (1 - np.cos(t))) ** 3
    west, east, side = h3(th - (th[1] - th[0]) / 2) / ds**2, h3(th + (th[1] - th[0]) / 2) / ds**2, h3(th) / dx**2
    pocket = (abs(x)[:, None] <= a / 2 + 1e-9) & (abs(r * np.sin(th))[None, :] <= w / 2 + 1e-9)
    p = pocket.astype(float)
    for _ in range(6000):
        q = np.zeros_like(p)
        q[1:-1, 1:-1] = (side[1:-1] * (p[2:, 1:-1] + p[:-2, 1:-1]) + west[1:-1] * p[1:-1, :-2] + east[1:-1] * p[1:-1, 2:]) / (2 * side + west + east)[1:-1]
        q[pocket] = 1.0
        if abs(q - p).max() < 1e-7:
            break
        p = q
    area = float((p * np.cos(th)).sum() * dx * ds)
    out = (h3(th) * p[1] / dx * ds).sum() + (h3(th) * p[-2] / dx * ds).sum() + (h3(th[0]) * p[:, 1] / ds * dx).sum() + (h3(th[-1]) * p[:, -2] / ds * dx).sum()
    ps = load / area
    return ps, ps * float(out) / (12 * mu)


def feet_in_fault(g, zeta=0.03, n=70):
    """Short circuit solved in time on the modes of generator, rotor and skid together (calc/skid.py).

    Returns for each kind of fault the peak air gap torque, the peak turning moment on the feet, and for every foot and leg the largest pull on one
    of its two bolts. Tilting moments count in the pull: lengthwise over the bolt pitch, crosswise from the bolt line to the edge of the shims. The
    weight of the machine would relieve the bolts and is left out."""
    q, f = skid.loads(), skid.model(rotor=True)
    hz, v = f.modes(n)
    w, we, amp = 2 * np.pi * hz, 2 * np.pi * 60, q["rated"] / (q["xdpp"] * q["pf"])
    dt = 1 / 24000
    t = np.arange(0, 0.4, dt)
    swing, twice = np.exp(-t / 0.12) * np.sin(we * t), np.exp(-t / 0.06) * np.sin(2 * we * t)
    m = f.machine["generator"]
    per = np.array([np.concatenate([f.link_force(i, v[:, k]) for i in m["links"]]) for k in range(n)])      # mode, foot, force and moment

    def ring(k, load):
        """Movement of mode k under a load that is steady within each step: its exact step response written as a digital filter."""
        wd = w[k] * math.sqrt(1 - zeta**2)
        e, c, s_ = math.exp(-zeta * w[k] * dt), math.cos(wd * dt), zeta * w[k] / wd * math.sin(wd * dt)
        return lfilter([(1 - e * (c + s_)) / w[k] ** 2, e * (e + s_ - c) / w[k] ** 2], [1, -2 * e * c, e * e], load)

    out = {}
    for kind, torque in (("three-phase", amp * swing), ("line-line", amp * math.sqrt(3) / 2 * (swing - 0.5 * twice))):
        step = np.r_[0, (torque[1:] + torque[:-1]) / 2]
        F = np.einsum("kt,kpc->ptc", np.array([ring(k, v[6 * m["node"] + 3, k] * step) for k in range(n)]), per)
        pads = []
        for (x, y), h in zip(m["feet"], F):
            pitch = 2 * (g.HOLD if x in g.FEET_X else g.LEG_HOLD) / 1000
            pull = np.maximum(h[:, 2], 0) / 2 + abs(h[:, 3]) / (2 * 0.110) + abs(h[:, 4]) / pitch
            pads.append(dict(name="middle foot" if x == g.FEET_X[1] else "end foot" if x in g.FEET_X else "end leg", pull=float(pull.max()), up=float(h[:, 2].max()), tilt=float(abs(h[:, 4]).max())))
        roll = sum((y / 1000 - g.YG / 1000) * h[:, 2] - (L.GEN_FEET_Z - g.ZG) / 1000 * h[:, 1] + h[:, 3] for (x, y), h in zip(m["feet"], F))
        out[kind] = dict(torque=float(abs(torque).max()), roll=float(abs(roll).max()), pads=pads, worst=max(pads, key=lambda p: p["pull"]))
    return out


def run(s, g, turning, hits, clear):
    b = json.loads((ROOT / "build" / "basis.json").read_text(encoding="utf-8"))
    gen, lat, fl = b["generator"], b["lateral"]["generator"], b["faults"]
    it = s.items
    c = Checks("generator")
    m = g.GEN
    w0 = b["speeds"]["gen"] * math.pi / 30
    w12 = 1.2 * w0
    wt = weights(it, turning)

    # ---- the connection itself
    z = W.emf()
    kw = min(abs(z[(p, 1)]) for p in W.PHASES)
    ang = [math.degrees(np.angle(z[(p, 1)])) for p in W.PHASES]
    steps = [(ang[(i + 1) % 3] - ang[i]) % 360 for i in range(3)]
    even = max(abs(q - 120) for q in steps) < 1e-6 and max(abs(z[(p, 1)]) for p in W.PHASES) - kw < 1e-9
    c.add("Winding factor of the connection as drawn", kw if even else 0.0, 0.995 * gen["kw_factor"], "", "min",
          f"Current followed through all 192 bars and nine jumpers. The three phases come out equal and 120 degrees apart. Design value {gen['kw_factor']:.4f}")
    gaps = {(l, sd): W.gap_between_bars(W.Arm(l, sd)) for l in ("top", "bot") for sd in (1, -1)}
    c.add("Smallest air gap between neighbouring winding bars", min(gaps.values()), 5.0, "mm", "min", "Measured on the drawn end arms, all four sets: " + ", ".join(f"{v:.1f}" for v in gaps.values()) + " mm")
    wall = (W.BAR_W - W.CAV_W) / 2 - 0.2                     # the wall is 0.2 mm thinner in the end arms
    ga = min(gaps.values())
    field = m.kv * math.sqrt(2) * (ga / (ga + 2 * wall / 4.2)) / ga
    c.add("Peak electric field in the air between bars of different phases", field, 3.0, "kV/mm", basis="Line voltage shared between two 3.7 mm mica walls (relative permittivity 4.2) and the air gap; air breaks down near 3 kV/mm")

    # ---- retaining ring
    ends = [i for i in it.values() if turning(i) and (i.pn in {f"GN-{k}" for k in (*range(326, 343), 379, 380, 361, 362, 363, 364, 365, 366, 367, 368, 357, 358)})]
    f_end = m_end = 0.0
    for i in ends:
        mm, j = inertia_about_shaft(i)
        xs = [q[0, 3] for q in i.mats]
        half = 0.5 if len({round(x) for x in xs}) > 1 else 1.0   # parts that sit at both ends
        m_end += mm * half
        f_end += mm * half * math.sqrt(j / mm)
    bar = it["GN-313"]
    leg = 2 * g.A_LEG / (m.core + 2 * g.A_LEG) / 2           # straight bars also stick out of the body
    m_end += bar.mass * len(bar.mats) * leg
    f_end += bar.mass * len(bar.mats) * leg * 0.52
    ro, ri, ln = g.RING_OD / 2000, g.R_LAND / 1000, (g.OVER - 60) / 1000
    p_end = f_end * w12**2 / (2 * math.pi * ri * ln)
    s_own = 7750 * w12**2 / 4 * ((3 + 0.29) * ro**2 + (1 - 0.29) * ri**2) / 1e6
    s_load = p_end * (ro**2 + ri**2) / (ro**2 - ri**2) / 1e6
    lim = 2 / 3 * MAT["18Mn18Cr"].fy
    c.add("Retaining ring stress at 1.2 x speed", s_own + s_load, lim, "MPa", basis=f"Rotating thick ring {s_own:.0f} MPa plus {m_end:.0f} kg of end turns and blocking {s_load:.0f} MPa; limit two thirds of 1030 MPa yield")
    fit = 1.10                                                # mm on diameter
    own = 7750 * w12**2 / 4 * ((3 + 0.29) * ro**2 + (1 - 0.29) * ri**2)
    grow = ri * own / 200e9 * 1000 - 1.5 * 0.7 * 7850 * w12**2 * ri**3 / (4 * 206e9) * 1000
    loose = 1.2 * math.sqrt(fit / 2 / grow)
    c.add("Speed at which the retaining ring would lose its grip", loose, 1.3, "x rated", "min", f"{fit:.1f} mm shrink on diameter; ring growth less body growth is {grow:.2f} mm at 1.2 x speed", "assumed")
    c.add("Retaining ring stress at standstill from the shrink fit", 200e3 * fit / (2 * ri * 1000), lim, "MPa", basis="All of the interference taken by the ring")

    # ---- slot wedge and tooth
    per = {"GN-313": 11, "GN-311": 1, "GN-312": 1, "GN-314": 1, "GN-315": 1}
    rad = {"GN-313": 0.5175, "GN-311": 0.52, "GN-312": 0.470, "GN-314": 0.5675, "GN-315": 0.573}
    slot = sum(it[k].mass * n / ((m.core + 60) / 1000) for k, n in per.items())
    f_slot = sum(it[k].mass * n / ((m.core + 60) / 1000) * rad[k] for k, n in per.items()) * w12**2
    m_wedge = it["GN-316"].mass * 6 / 1.7
    f_wedge = f_slot + m_wedge * 0.590 * w12**2              # N per metre of slot
    fy_w = 450.0
    c.add("Rotor slot wedge shear at 1.2 x speed", f_wedge / (2 * 0.0219) / 1e6, fy_w / math.sqrt(3) / 1.5, "MPa", basis=f"{slot + m_wedge:.0f} kg per metre of slot, {f_wedge / 1e3:.0f} kN per metre on two 21.9 mm shoulders; CuNi2Si, 450 MPa yield")
    c.add("Rotor slot wedge contact pressure at 1.2 x speed", f_wedge / (2 * 0.006) / 1e6, 0.9 * fy_w, "MPa", basis="Same load on the 6 mm wide flanks")
    sp = math.radians(g.SLOT_PITCH)
    r1, r2 = g.R_RB / 1000, g.R_ROT / 1000
    a_t = sp / 2 * (r2**2 - r1**2) - (g.RS_W * g.RS_H + 2 * 6 * 14 + 6 * 7) * 1e-6
    f_t = a_t * 7850 * 0.545 * w12**2 + f_wedge
    root = 2 * r1 * math.sin(sp / 2) - g.RS_W / 1000
    st = f_t / root / 1e6
    c.add("Rotor tooth root stress at 1.2 x speed", st, 2 / 3 * MAT["26NiCrMoV"].fy, "MPa", basis=f"Pull of tooth and slot contents, {f_t / 1e6:.2f} MN per metre, on the {root * 1000:.1f} mm neck at the slot bottom")
    c.add("Peak stress in the slot corner at 1.2 x speed", 2.4 * st, MAT["26NiCrMoV"].fy, "MPa", basis="Same with a notch factor of 2.4 for the slot corner", source="assumed")
    bl = next(i for i in it.values() if i.pn == "GN-383")
    fb = bl.mass * 0.548 * w12**2
    c.add("Fan blade screw stress at 1.2 x speed", fb / (2 * tensile_area(12)), 0.45 * 940, "MPa", basis=f"{bl.mass:.2f} kg blade pulls {fb / 1000:.1f} kN on two M12 class 10.9")

    # ---- running clearances
    for name, pn, i, gap in hits:
        print(f"  in the rotor's way: {pn} {name}, placement {i}, {gap} mm")
    c.add("Still parts inside the space the rotor sweeps", len(hits), 0, "", basis="Every placement compared with the largest turning radius at each millimetre along the shaft")
    close = {k: v for k, v in clear.items() if not any(w in k.lower() for w in ("bearing", "oil seal", "earthing brush"))}
    tight = min(close, key=close.get)
    c.add("Smallest running gap, bearings, seals and earthing brush apart", close[tight], 1.4, "mm", "min", f"{tight}. Next: " + ", ".join(f"{k} {v:.1f} mm" for k, v in sorted(close.items(), key=lambda q: q[1])[1:4]))

    # ---- cooling
    lens = {l: W.copper_length(l) for l in ("top", "bot")}
    turn = 2 * (m.core / 1000 + 1.35)
    k_len = (lens["top"] + lens["bot"]) / 1000 / turn
    loss = dict(gen["loss"])
    loss["stator_copper"] *= k_len
    f_mean = 2 * (m.core + 2 * g.A_LEG) / 1000 + sum(2 * (2 * (a - g.A_LEG - g.RHO) / 1000 + math.pi * g.RHO / 1000 + 2 * (math.radians(q) * 0.5175 - g.RHO / 1000)) for a, q in zip(g.A_COIL, g.PSI)) / 5
    vent = 1 + (g.VENTS * 0.036 / f_mean * 2) * (30 / 24 - 1)
    loss["field"] *= f_mean / (2 * (m.core / 1000 + 0.95)) * vent
    loss["exciter"] = 0.12 * loss["field"]
    loss["bearings"] = 2 * lat["bearing"]["loss"]
    net = flow_network(g, gen["vent_m3s"])
    loss["fans"] = net["fan_kw"]
    heat = sum(v for k, v in loss.items() if k != "bearings")
    c.add("Cooling air flow", net["total"], gen["vent_m3s"], "m3/s", "min", f"Fan blade triangle against the resistance of every passage: air gap {net['gap']:.1f}, rotor {net['rotor']:.1f}, end windings {net['holes']:.1f} m3/s; fan {net['p_fan'] / 1000:.1f} kPa")
    c.add("Rise of the cooling air through the machine", heat / (net["total"] * RHO_AIR * CP_AIR / 1000), 35.0, "K", basis=f"{heat:.0f} kW of losses into the air")
    c.add("Air speed in the core ducts, tooth part", net["v_tooth"], 12.0, "m/s", "min", f"20 ducts of 8 mm; {net['v_throat']:.0f} m/s where the duct passes the slot wedge, {net['v_yoke']:.0f} m/s in the core back. Below about 12 m/s the teeth are poorly cooled")
    c.add("Air speed entering the air gap past the retaining ring", net["v_gap"], 70.0, "m/s", basis=f"{(m.bore - g.RING_OD) / 2:.0f} mm radial gap between ring and bore")
    c.add("Air speed through the end shield windows", net["v_win"], 8.0, "m/s", basis="Twelve windows at each end, screens 72 % open")
    c.add("Air speed at the top outlet", net["v_out"], 12.0, "m/s", basis="1000 x 1500 mm opening")
    t = bar_temperature(g, gen, net, loss)
    c.add("Stator winding temperature rise, embedded detector", t["detector"], 108.0, "K",
          basis=f"Air {t['air']:.0f} + film {t['film']:.0f} + core {t['axial']:.0f} + fit {t['fit']:.0f} + insulation {t['wall']:.0f} K; IEC 60034-1 Class F limit 110 K, less 1.8 K for 13.8 kV", source="calculated")
    c.add("Hottest copper at 40 C inlet air", 40 + t["copper"] + 5, 155.0, "C", basis="Same path plus 5 K for the middle of the core; Class F insulation")

    # ---- short circuit
    rated = b["rated_torque"]
    stiff = feet.stiffness()
    k_end, k_mid = np.array(stiff["end"]), np.array(stiff["middle"])
    both = lambda i, j: sum(k_end[i + a, j + c] for a in (0, 6) for c in (0, 6))             # foot and leg moving together
    c.add("Vertical stiffness of one end foot", both(2, 2) / 1e9, 4.0, "MN/mm", "min",
          f"Solid finite elements of pad, gussets, closing plates, leg and frame with the core held (calc/feet.py); a middle foot has {k_mid[2, 2] / 1e9:.1f}")
    fault = feet_in_fault(g)
    worst = max(fault, key=lambda k: fault[k]["worst"]["pull"])
    t_pk, t_foot, pad = max(f["torque"] for f in fault.values()), max(f["roll"] for f in fault.values()), fault[worst]["worst"]
    n_b, d_b, pre = len(s.items["HB-M42x120-10.9"].mats), 42, 500e3
    c.add("Pull on one hold-down bolt in a short circuit, against preload", pad["pull"] / 1e3, pre / 1.5 / 1e3, "kN",
          basis=f"{worst} fault solved in time on the skid model: air gap torque {fl[worst]['airgap']:.1f} x rated, {fault[worst]['torque'] / 1e6:.2f} MNm peak. Worst at an {pad['name']}: {pad['up'] / 1e3:.0f} kN up and {pad['tilt'] / 1e3:.0f} kNm lengthwise tilt on two bolts, weight not counted")
    c.add("Hold-down bolt preload", pre / tensile_area(d_b), 0.7 * 940, "MPa", basis=f"{pre / 1e3:.0f} kN in each of {n_b} M42 class 10.9: two at every foot, two at every end leg")
    c.add("Thread shear in the 45 mm sole plate", pre / (0.78 * math.pi * d_b * 41), 0.577 * 345, "MPa", basis="M42 internal thread over 41 mm in Grade 50 plate, bolt preload")
    slip = n_b * pre * 0.3 + wt["total"] * G9 * 0.3
    c.add("Sideways grip of the feet", slip / 1e3, 1.5 * 0.5 * wt["total"] * G9 / 1e3, "kN", "min", "Friction 0.3 under preload against 1.5 times a 0.5 g transport or earthquake load", "assumed")
    grow = [12e-6 * 20 * abs(x - g.FEET_X[1]) / 1000 for x in (g.FEET_X[0], g.FX[0] + g.END_T / 2)]
    warm = sum(k_end[i, j] * d for i in (0, 6) for j, d in zip((0, 6), grow))
    c.add("Lengthwise push of a warm frame on an end foot, against its grip", warm / 1e3, 4 * pre * 0.3 / 1.5 / 1e3, "kN", basis=f"Frame 20 K warmer than the skid grows {grow[1] * 1e3:.2f} mm from its middle to each leg; friction 0.3 under four bolts, factor 1.5", source="assumed")
    a_wall = (2 * g.FY / 1000) * ((g.FTOP - g.FBOT) / 1000)
    c.add("Shear stress in the frame walls in a short circuit", t_foot / (2 * a_wall * g.WALL / 1000) / 1e6, 0.4 * 345, "MPa", basis=f"Closed box in torsion, {g.WALL:.0f} mm walls, {t_foot / 1e6:.2f} MNm on its way to the feet")
    f_key = t_pk / (g.KEY_R / 1000) / g.KEYS
    c.add("Key bar weld stress in a short circuit", f_key / (len(g.RIBS) * 2 * 25 * 8 * 0.707), 0.3 * 490, "MPa", basis=f"{f_key / 1e3:.0f} kN on each of 16 bars, 8 mm fillets both sides at five ribs")
    # end winding
    ip = 1.8 * math.sqrt(2) * gen["amps"] / gen["xdpp"]
    fbar = 2e-7 * ip**2 / (W.Arm("top", 1).spacing / 1000) * sum(1 / i for i in range(1, 8))
    span = (g.arm_length_at("bot", 1, g.RING_M["bot"][1]) - g.arm_length_at("bot", 1, g.RING_M["bot"][0])) / 1000
    c.add("Bar bending between bracing rows in a short circuit", fbar * span**2 / 10 / (0.050 * 0.0184**2 / 6) / 1e6, 50.0, "MPa", basis=f"{ip / 1e3:.1f} kA peak, {fbar / 1e3:.1f} kN per metre on the last bar of a phase belt, {span * 1000:.0f} mm between supports; epoxy mica bars crack above about 50 MPa")

    # ---- coupling flange
    ls = max(fl[k]["ls"] for k in fl)
    fp = L.LS_FLANGE
    t_fr = fp["bolts"] * 0.6 * 940 * tensile_area(42) * 0.15 * fp["bc"] / 2000
    c.add("Coupling flange torque in a short circuit, against friction grip", ls * rated / 1e3, t_fr / 1e3, "kNm", basis=f"{ls:.2f} x rated from the shaft model; 16 M42 class 10.9 at 60 % of yield, friction 0.15, no help from bolt shear")
    d1 = 2 * g.SHAFT_D[-1][1] / 1000
    c.add("Shaft shear stress at the coupling in a short circuit", 16 * ls * rated / (math.pi * d1**3) / 1e6, 0.577 * MAT["26NiCrMoV"].fy / 1.5, "MPa", basis=f"{d1 * 1000:.0f} mm shaft")

    # ---- bearings
    br = lat["bearing"]
    half_cpl = 300.0                                          # adapter, discs and half the spacer hang on the flange
    x1, x2 = L.GEN_BRG_X
    r2 = (wt["rotor"] * (wt["rotor_x"] - x1) + half_cpl * (L.GEN_FLANGE_X + 60 - x1)) / (x2 - x1)
    r1_ = wt["rotor"] + half_cpl - r2
    load = max(r1_, r2) * G9
    p_mean = load / (340 * 240 - g.JACK[0] * g.JACK[1])      # the jacking oil pocket counts as lost area
    c.add("Bearing load per projected area", p_mean, 1.7, "MPa", basis=f"CAD rotor with half the coupling: {r1_ * G9 / 1e3:.0f} kN exciter end, {r2 * G9 / 1e3:.0f} kN drive end. Area of the jacking oil pocket taken off")
    c.add("Bearing load, difference from the vibration model", abs(load / (lat["mass"] * G9 / 2) - 1) * 100, 10.0, "%", basis=f"Model used {lat['mass'] * G9 / 2e3:.0f} kN per bearing")
    pj, qj = jacking(g, load)
    c.add("Jacking oil pressure to break the shaft loose", load / (g.JACK[0] * g.JACK[1]) * 10, 315.0, "bar",
          basis=f"Whole load on the {g.JACK[0]:.0f} x {g.JACK[1]:.0f} mm pocket alone, the worst case. Then {pj / 1e5:.0f} bar and {qj * 6e4:.1f} l/min at each bearing hold the shaft 0.06 mm up (film solved at standstill, oil 0.030 Pa s). Limit is the rating of tube and check valve")
    c.add("Bearing oil film", br["hmin"], 25.0, "um", "min", "basis.json, Reynolds solution for the two lobe bore at full speed, without the jacking oil pocket")
    c.add("Bearing oil film temperature", br["tmax"], 110.0, "C", basis="basis.json, oil in at 50 C")

    # ---- exciter
    dc = loss["field"] * 1000 / gen["field_amps"]
    kva = 1.05 * loss["field"] / 0.95
    d2l = (2 * g.EXC_R / 1000) ** 2 * g.EXC_LEN / 1000
    c.add("Exciter size, output needed per volume and speed", kva / (d2l * b["speeds"]["gen"] / 60), 170.0, "kVA s/m3", basis=f"{kva:.0f} kVA armature for {gen['field_amps']:.0f} A at {dc:.0f} V, 400 x 120 mm core; 170 is usual for a Class F exciter of this size", source="assumed")
    c.add("Current in one diode after its twin has failed", gen["field_amps"] / 3, 400.0, "A", basis="Three phase bridge, two 400 A diodes in parallel in each of six legs")

    # ---- terminals
    c.add("Bare metal clearance between phases", L.GEN_LINE[1][0][0] - L.GEN_LINE[0][0][0] - 100.0, 191.0, "mm", "min", "NFPA 70 table 495.24(A), 13.8 kV, 95 kV BIL, indoor")
    live = min(g.BUSH_Y - g.CT_Y[1], 577.0 - (400.0 + 30.0))
    c.add("Bare metal clearance to earth", live, 127.0, "mm", "min", "Same table. Smallest of tongue to current transformer and flexible link to the roof of the bus duct")
    creep = 2 * 5 * 30 + (g.BUSH_Y - g.CT_Y[1])
    c.add("Surface path along the terminal bushing", creep, 13.8 / math.sqrt(3) * 1.05 * 50, "mm", "min", "Five sheds; 50 mm per kV to earth, IEC 60815 heavy pollution", "assumed")

    # ---- core and lifting
    a_core = math.pi / 4 * (m.core_od**2 - m.bore**2) - m.slots * m.slot_w * m.slot_h
    each = 65e3
    p_core = 2 * g.KEYS * each / a_core
    c.add("Core clamping pressure", p_core, 1.0, "MPa", "min", f"16 key bars M42 and 16 through bolts M30 at {each / 1e3:.0f} kN each")
    w_t = 2 * math.pi * 692 / m.slots - m.slot_w
    f_fin = p_core * w_t * m.slot_h
    c.add("Bending of the tooth fingers", f_fin * (778 - 692) / (g.FINGER_W * g.FINGER**2 / 6), 0.7 * MAT["304L"].fy, "MPa", basis=f"{f_fin / 1e3:.1f} kN from each tooth, 86 mm inside the edge of the clamping plate")
    f_tr = wt["total"] * G9 / 4 * 1.8
    zt = math.pi / 32 * (168.3**4 - 124.4**4) / 168.3
    arm_t = g.TRUNNION[0] + g.TRUNNION[1] / 2
    c.add("Lifting trunnion bending", f_tr * arm_t / zt, 0.6 * 240, "MPa", basis=f"{wt['total'] / 1000:.0f} t on four trunnions with a dynamic factor of 1.8, middle of the sling {arm_t:.0f} mm from the wall")
    shear = 2 * f_tr / (math.pi / 4 * (168.3**2 - 124.4**2))
    c.add("Lifting trunnion shear", shear, 0.4 * 240, "MPa", basis="Same load on the NPS 6 Schedule 160 pipe, peak of the shear in a thick tube taken as twice the mean")

    # ---- losses and weights
    tot = sum(loss.values())
    eff = gen["kw"] / (gen["kw"] + tot) * 100
    c.add("Efficiency at full load", eff, 97.5, "%", "min", "Sum of losses, kW: " + ", ".join(f"{k.replace('_', ' ')} {v:.0f}" for k, v in loss.items()) + f". The sizing gave {gen['eff'] * 100:.2f} %")
    model = lat["mass"] - 380.0 + 81.0
    c.add("Rotor weight from CAD, difference from the vibration model", abs(wt["rotor"] / model - 1) * 100, 10.0, "%", basis=f"CAD {wt['rotor']:.0f} kg; model {lat['mass']:.0f} kg, of which 380 kg is coupling hub and half the spacer, and 81 kg of that is the flange drawn here: {model:.0f} kg to compare")
    j_mod = b["torsion"]["j_gen"]
    c.add("Rotor inertia from CAD, difference from the twist model", abs((wt["j"] - wt["j_exc"]) / j_mod - 1) * 100, 10.0, "%", basis=f"CAD {wt['j'] - wt['j_exc']:.0f} kg m2 without exciter, model {j_mod:.0f}; exciter {wt['j_exc']:.1f}, model {b['torsion']['J'][0]:.1f} kg m2")
    k_stub = 79.3e9 * math.pi / 32 * 0.22**4 / 0.70                          # the same shaft stub as in calc/train.py
    f_exc = math.sqrt(k_stub / wt["j_exc"]) / 2 / math.pi
    c.add("Twist frequency of the exciter on its shaft stub", f_exc, 1.2 * 168.3, "Hz", "min",
          f"Drawn exciter {wt['j_exc']:.1f} kg m2 on the stub of the twist model, which itself carries {b['torsion']['J'][0]:.1f} kg m2. It must stay 20 % above twice engine speed, 168 Hz")
    core = gen["m_yoke"] + gen["m_teeth"]
    c.add("Stator core weight from CAD, difference from the design", abs(wt["core"] / core - 1) * 100, 5.0, "%", basis=f"CAD {wt['core']:.0f} kg, design {core:.0f} kg")
    c.add("Stator copper weight from CAD, difference from the design", abs(wt["copper"] / gen["m_bars"] - 1) * 100, 6.0, "%", basis=f"CAD {wt['copper']:.0f} kg, design {gen['m_bars']:.0f} kg; the drawn end arms are longer than the sizing rule")
    c.add("Machine weight, against the baseplate design", wt["total"] / 1000, 64.0, "t", basis="Baseplate frame model uses 62 t")

    for n in NOTES:
        c.note(n)
    c.save()
    return dict(weights=wt, flow=net, temp=t, loss=loss, eff=eff, fault=fault, gaps=gaps, ring=(s_own, s_load, m_end), reactions=(r1_ * G9, r2 * G9))


NOTES = (
    "Eddy current factor, insulation conductivity 0.25 W/m K, across-sheet conductivity 4.4 W/m K and duct loss factors are handbook values. A heat run must confirm the temperature rise.",
    "Fan pressure uses the blade outlet angle with 1.3 degrees of deviation and 72 % efficiency on the blade work. A model test or CFD should confirm it.",
    "Retaining ring shrink of 1.1 mm on diameter and the notch factor of 2.4 at the rotor slot corner are chosen values; the rotor maker must confirm them with finite elements.",
    "Bushing, current transformer, diode, fuse, sensor and gland shapes are typical catalogue sizes, not a named product.",
    "Reactances and time constants come from the sizing calculation and need the generator maker's test report.",
    "End winding support stiffness and its natural frequency (it must stay clear of 120 Hz) are not calculated here; a bump test on the finished stator is standard practice.",
)

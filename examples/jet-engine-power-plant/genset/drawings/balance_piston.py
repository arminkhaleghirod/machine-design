"""EH-201: thrust balance piston behind the LP turbine, its housing and its seals."""
from __future__ import annotations

from .common import *


def seal_teeth(s, lo, hi):
    """Tips of labyrinth teeth on a turned part between two stations: (diameter, middle of each tip, width)."""
    out = {}
    for c in turned(s):
        if c["outside"] and 0.2 < c["x1"] - c["x0"] < 0.8 and lo <= c["x0"] <= hi:
            out.setdefault(c["d"], []).append(((c["x0"] + c["x1"]) / 2, c["x1"] - c["x0"]))
    return {d: sorted(v) for d, v in out.items()}


def draw():
    N = {"piston": "Balance piston", "housing": "Balance piston housing", "outer": "Balance piston outer seal honeycomb", "inner": "Balance piston inner seal honeycomb"}
    I = {k: item("engine_hot", v, exact=True) for k, v in N.items()}
    P = {k: solid("engine_hot", v) for k, v in N.items()}
    ctx = [solid("engine_hot", "LP turbine shaft"), solid("engine_hot", "LP turbine cone"), solid("engine_hot", "Turbine rear frame")]
    S = Sheet("EH-201", "Balance piston and its seals", size="A1", material=MAT[I["piston"]["mat"]].spec, mass=sum(i["mass"] for i in I.values()), treatment="Solution treated and aged", tolerance="ISO 2768-mK")
    S.ts = ts = 4.1
    n = ts * 0.9
    b = P["piston"].bounding_box()
    win = (b.min.X - 25, 40, b.max.X + 12, 352)
    ring = lambda s, z0, z1: s.intersect(box(win[0] - 30, win[2] + 30, -14, 14, z0, z1))
    parts = [dict(shape=ring(P["piston"], 0, 400), hatch=45, gap=2.4), dict(shape=ring(P["housing"], 0, 400), hatch=-45, gap=2.4), dict(shape=ring(P["outer"], 0, 400), hatch=0, gap=1.0), dict(shape=ring(P["inner"], 0, 400), hatch=0, gap=1.0)]
    parts += [dict(shape=q, hatch=h, gap=3.4) for q, h in zip([ring(c, 0, 420) for c in ctx], (20, -20, 70)) if q is not None]
    v = Proj(parts, "side", 1, at=(34 - win[0], 406), cut=0.0, smooth=False)
    clip_view(v, win)
    S.view(v)
    S.heading(24, 27, "Upper half, cut along the shaft", v, f"Broken off {win[1]:g} above the engine axis")
    # ------------------------------------------------ running clearances
    T = seal_teeth(P["piston"], b.min.X, b.max.X)
    d_o = max(T)
    d_i = sorted(T)[-2]
    d_s = sorted(T)[-3]
    land = lambda k: min(c["d"] for c in turned(P[k]) if not c["outside"])
    co, ci = (land("outer") - d_o) / 2, (land("inner") - d_i) / 2
    X = lambda x: v.xy(x, 0)[0]
    xr = X(win[2]) + 6
    lab = [((T[d_o][4][0], land("outer") / 2 + 1.5), "Honeycomb land, outer"), ((T[d_o][-1][0], d_o / 2 - 1), f"{len(T[d_o])} teeth, Ø{d_o:g} at the tips"), ((2243, 306), "Housing"), ((2216, 220), "Piston disc"), ((2232.5, 200), "Pressure chamber"), ((T[d_i][2][0], land("inner") / 2 + 1.5), "Honeycomb land, inner"),
           ((T[d_i][2][0], d_i / 2 - 1), f"{len(T[d_i])} teeth, Ø{d_i:g}"), ((T[d_s][3][0], d_s / 2 - 1), f"{len(T[d_s])} teeth of the oil sump seal, Ø{d_s:g}"), ((2117, 90), "Bolted to the LP shaft flange")]
    lab[2] = ((b.max.X - 50, max(c["d"] for c in turned(P["housing"]) if c["outside"] and c["x0"] > 2200) / 2 - 2), "Housing, 24 ribs behind")
    ys = spread([v.xy(*p)[1] for p, _ in lab], n * 1.7)
    for (p, t), y in zip(lab, ys):
        x_, y_ = v.xy(*p)
        S.line(x_, y_, xr - 1.5, y, 0.15)
        S.el.append(f'<circle cx="{x_:.2f}" cy="{y_:.2f}" r="0.7" fill="#111"/>')
        S.text(xr, y + n * 0.35, t, n)
    lv = v.xy(0, win[1])[1]
    break_line(S, *v.xy(win[0], win[1]), *v.xy(win[2], win[1]))
    break_line(S, *v.xy(2198, win[3]), *v.xy(2224, win[3]))
    f0 = min(planes(P["piston"]))
    S.dim(v, (f0, win[1]), (b.max.X, win[1]), 0, f"{b.max.X - f0:g}", size=n, level=lv + 9)
    # ------------------------------------------------ seals enlarged
    y0 = 27
    seal(S, n, P, ctx, (min(t[0] for t in T[d_o]) - 3.4, d_o / 2 - 8, max(t[0] for t in T[d_o]) + 3.6, land("outer") / 2 + 9), (330, y0), "Outer seal", T[d_o], d_o, land("outer"), co)
    seal(S, n, P, ctx, (min(t[0] for t in T[d_i]) - 3.4, d_i / 2 - 8, max(t[0] for t in T[d_i]) + 3.6, land("inner") / 2 + 8), (330, y0 + 170), "Inner seal", T[d_i], d_i, land("inner"), ci)
    data(S, n, I, P, T, (d_o, d_i), (co, ci))
    return S


def seal(S, n, P, ctx, w, at, title, T, d, land, c):
    """Teeth and land at 5:1."""
    y1 = at[1] + 32 + (w[3] - 0) * 5
    cutr = lambda s: s.intersect(box(w[0] - 4, w[2] + 4, -5, 5, w[1] - 4, w[3] + 4))
    parts = [dict(shape=q, hatch=h, gap=g) for q, h, g in ((cutr(P["piston"]), 45, 3.0), (cutr(P["housing"]), -45, 3.0), (cutr(P["outer"]), 0, 1.4), (cutr(P["inner"]), 0, 1.4)) if q is not None]
    v = Proj(parts, "side", 5, at=(at[0] - w[0] * 5, y1), cut=0.0, smooth=False)
    clip_view(v, w)
    S.view(v)
    S.heading(at[0], at[1], title, v)
    pitch = (T[-1][0] - T[0][0]) / (len(T) - 1)
    lo = v.xy(0, w[1])[1]
    S.dim(v, (T[0][0], w[1]), (T[-1][0], w[1]), 0, f"{len(T) - 1} x {pitch:.2f} = {T[-1][0] - T[0][0]:.1f}", size=n, level=lo + 8)
    X = v.xy(w[2], 0)[0] + 7
    ys = [v.xy(0, land / 2 + 1.8)[1], v.xy(0, (land + d) / 4)[1] + 1, v.xy(0, d / 2 - 2.4)[1]]
    ys = spread([ys[0], ys[1], ys[2]], n * 4.4)
    up, dn = fit(land, "H8"), fit(d, "h7")
    txt = [((T[-1][0], land / 2 + 1.8), ["Honeycomb land", f"Ø{land:g} {lim(land, 'H8')}"]), ((T[-1][0] + 0.9, (land + d) / 4), ["Radial gap, cold", f"{c:.2f} to {c + (up[0] - dn[1]) / 2000:.2f}"]), ((T[-1][0], d / 2 - 2.4), [f"Teeth Ø{d:g} {lim(d, 'h7')}", f"tips {T[0][1]:.1f} wide, square"])]
    for (p, t), y in zip(txt, ys):
        x_, y_ = v.xy(*p)
        S.line(x_, y_, X - 1.5, y, 0.15)
        S.el.append(f'<circle cx="{x_:.2f}" cy="{y_:.2f}" r="0.7" fill="#111"/>')
        for i, q in enumerate(t):
            S.text(X, y + n * 0.35 + i * n * 1.35, q, n)


def data(S, n, I, P, T, D, C):
    import re
    x0, _ = S.block_box()
    W = S.w - 10 - x0
    B = basis()
    ck = lambda t: check("engine_hot", t)
    pc, lk, bd, hs = ck("Balance piston cavity"), ck("Balance piston seal leakage"), ck("Balance piston disc bending"), ck("Balance piston housing plate")
    name = {"base": "Continuous, 15 °C", "peak": "Peak, 15 °C", "hot": "Continuous, 40 °C", "cold": "Continuous, \u221220 °C"}
    A = math.pi * (D[0] ** 2 - D[1] ** 2) / 4 / 1e6
    rows = [["Rating", "LP rotor pushes aft", "Pressure needed", "Piston pulls forward"]]
    for k, t in name.items():
        q = B["balance_piston"][k]
        rows.append([t, f"{q['aft']/1000:.0f} kN", f"{q['dp']:.0f} kPa", f"{q['dp'] * A:.0f} kN"])
    y = S.table(x0, 30, rows, [66, 54, 48, W - 168], size=n * 0.94, head=True, title="Pressure behind the piston, above the exhaust side")
    lk2 = re.findall(r"([\d.]+) kg/s", lk["basis"])
    left = B["balance_piston"]["base"]["aft"] - B["balance_piston"]["base"]["dp"] * 1000 * A
    rows = [["Design", ""], ["Piston area between the seals", f"{A:.4f} m\u00b2"], ["Load left on the No. 1 thrust bearing", f"{left/1000:.0f} kN aft, at every rating"], ["Highest chamber pressure", f"{pc['value']:.0f} kPa absolute, {pc['limit']:.0f} available"],
            ["Air through the outer and inner seal", f"{lk2[0]} and {lk2[1]} kg/s"], ["Leakage, share of the core flow", f"{lk['value']:.2f} %, {lk['limit']:.2f} allowed"], ["Bending stress in the disc", f"{bd['value']:.0f} MPa, {bd['limit']:.0f} allowed"], ["Bending stress in the end plate", f"{hs['value']:.0f} MPa, {hs['limit']:.0f} allowed"]]
    y = S.table(x0, y + 7, rows, [106, W - 106], size=n * 0.94, head=True)
    rows = [["Parts", "Material", "kg"]] + [[i["name"], i["spec"].split(",")[0], f"{i['mass']:.2f}"] for i in I.values()]
    y = S.table(x0, y + 7, rows, [100, W - 122, 22], size=n * 0.94, head=True, align="llr")
    h, p = holes(P["housing"]), holes(P["piston"])
    big = lambda q, d: next((k, c) for k, c in q.items() if abs(k[0] - d) < 0.3)
    f12, f8 = big(p, 12), big(h, 9)
    rows = [["Joints", ""], ["Piston to the LP shaft flange", f"{f12[1]} x Ø{f12[0][0]:.0f} H7 fitted, on Ø{f12[0][1]:g}, M12 bolts"], ["Housing to the rear frame hub", f"{f8[1]} x Ø{f8[0][0]:g} on Ø{f8[0][1]:g}, M8 screws"], ["Piston pilot on the shaft flange", "Ø152 H6, run-out 0.010"], ["Tooth tips, run-out to the LP journals", "0.03"], ["Honeycomb lands, run-out to the hub pilot", "0.05"]]
    y = S.table(x0, y + 7, rows, [100, W - 100], size=n * 0.94, head=True)
    U = 2.5 / (B["speeds"]["lp"] * math.pi / 30) * I["piston"]["mass"] * 1000 / 2
    S.notes = ["Removing the fan took away its forward pull. This piston replaces it: compressor air behind the disc pushes the LP rotor forward and leaves a small steady load on the thrust bearing.",
               "The control valve holds the chamber pressure in step with power. Loss of the air must trip the engine: without the piston the whole load would sit on one ball bearing.",
               "Braze the honeycomb to its carriers, then grind it to size. Cell size and foil to the seal maker.",
               f"Inspect with fluorescent penetrant. Balance the piston to ISO 21940-11 G2.5 at {B['speeds']['lp']:,.0f} rpm: {U:,.0f} g mm for each plane.",
               "Gaps are for the cold engine. The seal maker is to check them against growth and shaft movement."]


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("balance_piston", sys.argv[1:])

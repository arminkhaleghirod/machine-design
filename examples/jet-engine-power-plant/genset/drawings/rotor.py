"""GN-201: generator rotor forging. Slots, shaft steps, journals, coupling flange."""
from __future__ import annotations

from .common import *
from .baseplate import ordinate_y
from ..parts import generator as gn


def rotor_weight():
    f = json.loads((BUILD / "generator" / "spin.json").read_text())["gen"]
    return sum(i["mass"] * (len(i["matrices"]) if f[i["pn"]] == "all" or not isinstance(f[i["pn"]], list) else len(f[i["pn"]])) for i in items("generator")["items"] if i["pn"] in f)


def draw():
    it, s = item("generator", "Rotor forging"), solid("generator", "Rotor forging")
    q, faces = turned(s), planes(s)
    near = lambda x: min(faces, key=lambda k: abs(k - x))
    dia = lambda x: max(c["d"] for c in q if c["outside"] and c["x0"] - 1 <= x <= c["x1"] + 1)
    S = Sheet("GN-201", "Generator rotor forging", size="A1", material=MAT[it["mat"]].spec, mass=it["mass"], treatment="Quenched and tempered, stress relieved. No surface treatment")
    S.ts = ts = 4.1
    n = ts * 0.9
    fl = near(L.GEN_FLANGE_X)
    x_e, x_s = near(gn.SHAFT[0][0]), s.bounding_box().max.X
    xn, xd = L.GEN_CORE_X
    G = L.GEN
    # ================================================================ elevation
    X0 = 24 + 10 - x_e / 10
    v = Proj([s], "side", 1 / 10, at=(X0, 126), smooth=False)
    S.view(v, w=0.3)
    S.heading(24, 27, "Elevation", v, "Distances from the coupling flange face")
    S.centerline(v, (x_e, 0), (x_s, 0), 7)
    b1, b2 = L.GEN_BRG_X
    lab = lambda x, t="", at=0.0: S.dia(v, x, dia(x) / 2, f"Ø{dia(x):g} {t}".strip(), size=n, at=at)
    lab(-5800, "m6"); lab(b1 - 40, lim(dia(b1), "h5")); lab(-5200, "h8"); lab(-5020, "h8"); lab(-4800, "h7"); lab(-2600, "h7"); lab(-2230, "h8"); lab(-2070, "h8"); lab(b2 + 40, lim(dia(b2), "h5")); lab(-1560, "h8")
    S.leader(v, (-2950, dia(-3625) / 2), 7, 15, [f"Ø{dia(-3625):g} \u00b1 0.2 over the poles"], n)
    S.dim(v, (fl - 5, -dia(fl - 20) / 2), (fl - 5, dia(fl - 20) / 2), 17, f"Ø{dia(fl - 20):g} h8", size=n, axis="v")
    # bore and radial lead holes, hidden
    bore = [c for c in q if not c["outside"]][0]
    y = lambda r: v.xy(0, r)[1]
    a, b = v.xy(bore["x0"], 0)[0], v.xy(bore["x1"], 0)[0]
    r = bore["d"] / 2
    S.path(f"M{a:.2f} {y(r):.2f}H{b:.2f}V{y(-r):.2f}H{a:.2f}", 0.18, dash="1.8 0.9")
    S.leader(v, (-5380, r), 4, 54, [f"Bore Ø{bore['d']:g} H8, {bore['x1'] - bore['x0']:.0f} deep,", "for the field leads"], n)
    st = [x_e, *[x for x, _ in gn.SHAFT[1:]], xn, xd, *[x for x, _ in gn.SHAFT_D], fl]
    st = [near(x) for x in st]
    start = {x: -max([c["d"] for c in q if c["outside"] and (abs(c["x0"] - x) < 5 or abs(c["x1"] - x) < 5)] or [340.0]) / 2 for x in st}
    S.ordinate(v, st, v.xy(0, -605)[1] + 20, zero=fl, start=start, size=n, fmt="{:.0f}")
    lo = lambda x: -dia(x) / 2
    S.datum(v, (b1 - 50, lo(b1)), "A", 0, -13); S.datum(v, (b2 - 85, lo(b2)), "B", 0, -13)
    S.fcf(v, (b1 + 50, lo(b1)), 0, -26, ("cylindrical", "0.007"), n); S.fcf(v, (b2 + 15, lo(b2)), 0, -26, ("cylindrical", "0.007"), n)
    hi = lambda x: dia(x) / 2
    S.fcf(v, (-5700, hi(-5700)), 0, 34, ("runout", "0.020", "A-B"), n)
    S.fcf(v, (-3470, hi(-3300)), 0, 9, ("runout", "0.050", "A-B"), n)
    S.fcf(v, (-2000, hi(-2070)), 10, 52, ("runout", "0.030", "A-B"), n)
    lands = near(xn + gn.LAND)
    x_, y_ = v.xy(xn + 25, gn.R_LAND)
    S.leader(v, (xn + 12, gn.R_LAND), -12, 17, [f"Ring land Ø{2*gn.R_LAND:g}, {lands - xn:.0f} wide, both ends:", "retaining ring shrunk on, see table"], n)
    S.section_marks(v, (-3780, 700), (-3780, -700), "B", (-1, 0))
    bal = [f for f in s.faces() if f.geom_type == GeomType.CYLINDER and abs(f.axis_of_rotation.direction.X) < 0.01 and abs(2 * f.radius - 24) < 0.1]
    bx = sorted({round(f.axis_of_rotation.position.X) for f in bal})
    # ================================================================ section across the body
    w = Proj([cut(s, box(-9000, -3820, -700, 700, -700, 700), box(-3740, 0, -700, 700, -700, 700))], "aft", 1 / 10, at=(96, 372), center=(-3780, 0, 0), cut=0.0, smooth=False)
    w.vis = [l for l in w.vis if max(math.hypot(*p) for p in l) > 0]
    S.view(w, w=0.3)
    S.heading(24, 262, "Section B-B, looking forward", w)
    R = gn.R_ROT
    for p in gn.POLES:
        c_, s_ = math.cos(math.radians(p)), math.sin(math.radians(p))
        S.centerline(w, (0, 0), ((R + 90) * c_, (R + 90) * s_), 2)
    p0 = gn.POLES[0]
    ang_dim(S, w, p0, p0 + gn.PSI[0], R + 60, f"{gn.PSI[0]:.2f}°", n)
    ang_dim(S, w, p0 + gn.PSI[0], p0 + gn.PSI[1], R + 150, f"{gn.SLOT_PITCH:.3f}°", n)
    S.text(24, 454, f"{G.rotor_slots} slots, {G.rotor_slots // 4} at each pole, five either side of the", n); S.text(24, 454 + n * 1.35, "pole centre. Spacing 360/52°, position within 0.1.", n)
    S.text(24, 454 + n * 2.9, f"{len(bal)} x M{2*bal[0].radius:.0f}-6H on the pole centres for balance", n); S.text(24, 454 + n * 4.25, f"plugs, 45 deep, at {', '.join(f'{abs(x - fl):.0f}' for x in bx)} from the face.", n)
    # ================================================================ one slot
    prof = gn.rotor_slot_profile()
    pts = [(-hw, r_) for r_, hw in prof] + [(hw, r_) for r_, hw in prof[::-1]]
    top = math.sqrt(R**2 - prof[0][1] ** 2)
    pts[0], pts[-1] = (-prof[0][1], top), (prof[0][1], top)
    arc = lambda x0_, x1_: [(x, math.sqrt(R**2 - x * x)) for x in np.linspace(x0_, x1_, 12)]
    d = Flat([arc(-46, -prof[0][1]), pts, arc(prof[0][1], 46)], 1.0, (262, 288 + R))
    S.view(d)
    S.heading(196, 262, "Slot, square to the shaft", d)
    S.centerline(d, (0, prof[-1][0] - 6), (0, R + 2), 2)
    for sg in (1, -1):
        x1, y1 = d.xy(46 * sg, math.sqrt(R**2 - 46**2)); x2, y2 = d.xy(46 * sg, prof[-1][0] - 4)
        break_line(S, x1, y1, x2, y2)
    r_ = [p[0] for p in prof]
    hw = [p[1] for p in prof]
    S.text(d.xy(0, 0)[0], d.xy(0, 522)[1] - 1, f"{2*hw[4]:g} H9", n, "middle", halo=True); a, b = d.xy(-hw[4], 0)[0], d.xy(hw[4], 0)[0]
    S.line(a, d.xy(0, 522)[1], b, d.xy(0, 522)[1]); S.arrow(a, d.xy(0, 522)[1], 0, 3); S.arrow(b, d.xy(0, 522)[1], 180, 3)
    yy = d.xy(0, 582)[1]
    S.text(d.xy(0, 0)[0], yy - 1, f"{2*hw[2]:g} H9", n, "middle", halo=True); a, b = d.xy(-hw[2], 0)[0], d.xy(hw[2], 0)[0]
    S.line(a, yy, b, yy); S.arrow(a, yy, 0, 3); S.arrow(b, yy, 180, 3)
    yy = d.xy(0, 452)[1]
    S.text(d.xy(0, 0)[0], yy - 1, f"{2*hw[-1]:g}", n, "middle", halo=True); a, b = d.xy(-hw[-1], 0)[0], d.xy(hw[-1], 0)[0]
    S.line(a, yy, b, yy); S.arrow(a, yy, 0, 3); S.arrow(b, yy, 180, 3)
    vals = [R, r_[1], r_[2], r_[3], r_[5], r_[7]]
    radial(S, d, vals, d.xy(46, 0)[0] + 16, R, {R: 0, r_[1]: hw[1], r_[2]: hw[2], r_[3]: hw[3], r_[5]: hw[5], r_[7]: hw[7]}, n)
    S.text(d.xy(0, 0)[0], 288 + R - prof[-1][0] + 12, f"Depths from Ø{2*R:g}. Slot corners R2 or more,", n, "middle")
    S.text(d.xy(0, 0)[0], 288 + R - prof[-1][0] + 12 + n * 1.35, "blended, Ra 1.6, no tool marks", n, "middle")
    # ================================================================ coupling flange
    f = Proj([cut(s, box(-9000, fl - 100, -700, 700, -700, 700))], "aft", 1 / 5, at=(436, 350), smooth=False)
    pat = pattern(s, 43.0)
    f.vis = [l for l in f.vis if not hole_ring(l, pat)]
    S.view(f)
    S.heading(372, 262, "Coupling flange", f, "Seen from the gearbox")
    S.pitch_circle(f, (0, 0), pat["bc"] / 2)
    S.centerline(f, (0, -295), (0, 295), 4); S.centerline(f, (-295, 0), (295, 0), 4)
    for i in range(pat["n"]):
        t = math.radians(360 / pat["n"] * i)
        c = (pat["bc"] / 2 * math.cos(t), pat["bc"] / 2 * math.sin(t))
        if i == 1:
            S.circle(*f.xy(*c), pat["d"] / 10, 0.42)
        S.cross(f, c, size=2.0)
    t = math.radians(22.5)
    x_, y_ = S.leader(f, (pat["bc"] / 2 * math.cos(t), pat["bc"] / 2 * math.sin(t)), 22, 32, [f"{pat['n']} x Ø{pat['d']:g} H12", f"on Ø{pat['bc']:g}"], n)
    S.frame(x_, y_ + n * 1.9, ("position", "Ø0.2", "C", "D"), n)
    e = Proj([cut(s, box(-9000, fl - 95, -700, 700, -700, 700))], "side", 1 / 2, at=(560 - fl / 2 + 2, 566), cut=0.0, smooth=False)
    clip_view(e, (fl - 95, 130, fl + 9, 300))
    S.view(e)
    S.heading(500, 392, "Detail E, flange", e)
    break_line(S, *e.xy(fl - 95, 130), *e.xy(x_s, 130)); break_line(S, *e.xy(fl - 95, 130), *e.xy(fl - 95, 180))
    S.dim(e, (near(gn.SHAFT_D[-1][0]), 295), (fl, 295), 7, size=n)
    sp = dia(fl + 4)
    S.detail_mark(v, (fl - 30, 235), 105, "E", 8, 11)
    # ================================================================ data
    x0, _ = S.block_box()
    W = S.w - 10 - x0
    ck = lambda t: check("generator", t)
    ring, grip = ck("Retaining ring stress at 1.2"), ck("Speed at which the retaining ring")
    import re
    sh = float(re.search(r"([\d.]+) mm shrink", grip["basis"]).group(1))
    total = rotor_weight()
    rows = [["Rotor data", ""], ["Forging, finished", f"{it['mass']:,.0f} kg"], ["Complete rotor with winding, rings, fans, exciter", f"{total:,.0f} kg"], ["Speed, and overspeed test for two minutes", f"{basis()['speeds']['gen']:,.0f} and {1.2 * basis()['speeds']['gen']:,.0f} rpm"],
            ["Bearing centres", f"{b2 - b1:g}"], ["Bearing clearance on diameter", f"{gn.CLR:g}"], ["Load on each bearing", f"{basis()['lateral']['generator']['bearing']['unit_load'] * 340 * 240 / 1000:.0f} kN"],
            ["Retaining ring shrink on diameter", f"{sh:g} \u00b1 0.05, ring bored to suit the land"], ["Ring stress at the overspeed test", f"{ring['value']:.0f} MPa, {ring['limit']:.0f} allowed"], ["Ring would leave the land at", f"{grip['value']:.2f} x running speed"],
            ["Stress at the root of the rotor teeth", f"{ck('Rotor tooth root stress')['value']:.0f} MPa, {ck('Rotor tooth root stress')['limit']:.0f} allowed"], ["Peak stress in the slot corner", f"{ck('Peak stress in the slot corner')['value']:.0f} MPa, {ck('Peak stress in the slot corner')['limit']:.0f} allowed"]]
    y = S.table(x0, 24, rows, [118, W - 118], size=n * 0.98, head=True)
    rows = [["Surface", "Ra", "Remarks"], ["Journals A and B", "0.4", "No scores or tool marks"], ["Probe tracks beside the journals", "0.4", "Run-out 0.006, electrical and mechanical"], ["Ring lands", "0.8", "Free of radial scratches"],
            [f"Flange face C, spigot D Ø{sp:g} {lim(sp, 'm5')}", "1.6", "Face run-out 0.015, spigot 0.010"], ["Slots", "1.6", "Edges broken 0.5"], ["Elsewhere", "3.2", "Fillets 0.8, polished"]]
    y = S.table(x0, y + 7, rows, [92, 16, W - 108], size=n * 0.98, head=True)
    hs = [(k, c) for k, c in holes(s).items() if abs(k[0] - 16) < 0.1]
    m12 = [(k, c) for k, c in holes(s).items() if abs(k[0] - 12) < 0.1][0]
    U = 2.5 / (basis()["speeds"]["gen"] * math.pi / 30) * total * 1000 / 2
    S.notes = ["Vacuum degassed forging. Test by ultrasound to ASTM A418 after heat treatment, and with magnetic particles to ASTM A275 after the slots are milled.",
               f"Tapped holes: {hs[0][1]} x M16-6H on Ø{hs[0][0][1]:g}, {hs[0][0][3] - hs[0][0][2]:.0f} deep, in the shoulder at each end of the Ø{dia(-4800):g} seat for the fan hubs; {m12[1]} x M12-6H on Ø{m12[0][1]:g}, {m12[0][3] - m12[0][2]:.0f} deep, in the exciter end face.",
               "Two radial holes meet the bore at each end of it for the field leads: Ø26 near the exciter and Ø38, opened to Ø48 for the gland, beside the body.",
               f"Balance the complete rotor in the factory at full speed to ISO 21940-11 G2.5: {U:,.0f} g mm for each plane.",
               "The slot corner radius is not in the solid. The strength check allows a stress raiser of 2.4 there; the rotor maker is to prove it with finite elements."]
    return S


def ang_dim(S, v, a0, a1, r, t, n):
    x, y = v.xy(0, 0)
    q = r * v.scale
    p = lambda a, k=q: (x + k * math.cos(math.radians(a)), y - k * math.sin(math.radians(a)))
    for a in (a0, a1):
        (xa, ya), (xb, yb) = p(a, gn.R_ROT * v.scale + 1), p(a, q + 2)
        S.line(xa, ya, xb, yb, 0.15)
    (xa, ya), (xb, yb) = p(a0), p(a1)
    S.path(f"M{xa:.2f} {ya:.2f}A{q:.2f} {q:.2f} 0 0 0 {xb:.2f} {yb:.2f}", 0.18)
    xm, ym = p((a0 + a1) / 2, q + 4)
    S.log.append((v, "angle", (a0, 0), (a1, 0), a1 - a0, t))
    S.text(xm, ym + 1, t, n, "end" if 90 < (a0 + a1) / 2 % 360 < 270 else "start", halo=True)


def radial(S, v, vals, level, R, start, n):
    """Depths of a slot from the outside diameter, lettered in a column."""
    ys = [v.xy(0, q)[1] for q in vals]
    for q, y, p in zip(vals, ys, spread(ys, n * 1.35)):
        x0 = v.xy(start[q], 0)[0]
        S.line(x0 + 1, y, level - 5, y, 0.15); S.line(level - 5, y, level - 1, p, 0.15)
        S.log.append((v, "ordinate", (0, R), (0, q), abs(R - q), f"{R - q:g}"))
        S.text(level, p + n * 0.35, f"{R - q:g}", n)


def hole_ring(l, pat):
    p = np.array(l)
    c, w = p.mean(0), np.ptp(p, 0).max()
    return w < pat["d"] * 1.15 and abs(np.hypot(*c) - pat["bc"] / 2) < pat["d"] * 0.6


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("rotor", sys.argv[1:])

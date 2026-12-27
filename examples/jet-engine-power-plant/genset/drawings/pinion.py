"""GB-201: pinion with its integral shaft and coupling flange. Everything is measured from the finished solid or taken from the gear calculation."""
from __future__ import annotations

from .common import *
from ..drawing import SYM                                       # noqa: F401
from ..parts import gearbox as gb


def bearing_step(q, x, outside=True):
    return next(c for c in q if c["outside"] == outside and c["x0"] - 1 <= x <= c["x1"] + 1)


def draw():
    it, s = item("gearbox", "Pinion with integral shaft"), solid("gearbox", "Pinion with integral shaft")
    G, B = Gear("pinion"), basis()
    g, q = G.g, turned(s)
    dia = lambda x, o=True: bearing_step(q, x, o)["d"]
    fl = L.HS_FLANGE_X                                          # coupling flange face, the axial datum
    pat, tap = pattern(s, 25.0, L.HS_FLANGE["bc"]), pattern(s, 12.0)
    x_end = s.bounding_box().min.X
    j1, j2 = gb.PINION_BRG_X if hasattr(gb, "PINION_BRG_X") else L.PINION_BRG_X
    rpm = B["speeds"]["lp"]
    S = Sheet("GB-201", "Pinion with integral shaft", size="A1", material=MAT[it["mat"]].spec, mass=it["mass"], tolerance="ISO 2768-mK",
              treatment="Teeth carburised, hardened and ground. Journals, flange and threads masked against carburising", finish="Ra 3.2 unless noted")
    ts = S.ts = 4.1
    plain = pinion_plain()
    # ================================================================ elevation
    e = Proj([plain], "side", 1 / 4, at=(236, 122), smooth=False)
    S.view(e)
    S.heading(24, 27, "Elevation", e, "Teeth shown as their tip cylinder, ISO 2203")
    S.centerline(e, (x_end, 0), (fl, 0), 8)
    f0, f1 = g.gap / 2, g.gap / 2 + g.face
    for a, b in ((f0, f1), (-f1, -f0)):
        for sg in (1, -1):
            S.centerline(e, (a, sg * G.d / 2), (b, sg * G.d / 2), 3)
    helix_lines(S, e, G.da / 2, f0, f1, 1, g.beta)
    helix_lines(S, e, G.da / 2, -f1, -f0, -1, g.beta)
    n = ts * 0.95
    lab = lambda x, t, **k: S.dia(e, x, dia(x) / 2, f"Ø{dia(x):g} {t}".strip(), size=n, **k)
    lab(-745, "m6"); lab(-655, "h8"); lab(j1 - 40, lim(dia(j1), "h5")); lab(-322, "")
    S.dia(e, -f0 - 55, G.da / 2, f"Ø{G.da:g} h8 tip", size=n); S.dia(e, 0, gb.G.df1 / 2 - 1.5, f"Ø{dia(0):g}", size=n)
    lab(328, ""); lab(j2 + 40, lim(dia(j2), "h5")); lab(706, "h8")
    S.dim(e, (fl, -dia(770) / 2), (fl, dia(770) / 2), 13, f"Ø{dia(770):g} h8", size=n, axis="v")
    # widths over the teeth
    top = G.da / 2
    S.dim(e, (-f1, top), (-f0, top), 11, size=n); S.dim(e, (-f0, top), (f0, top), 11, size=n); S.dim(e, (f0, top), (f1, top), 11, size=n)
    S.dim(e, (-f1, top), (f1, top), 19, size=n)
    S.leader(e, ((f0 + f1) / 2 + 40, G.da / 2 * 0.62), 26, 34, ["Right hand teeth on the", "coupling side, left hand", "on the free side"], n, dot=True)
    # datums, form and run-out
    low = lambda x: -dia(x) / 2
    S.datum(e, (j1 + 45, low(j1)), "A", 0, -12); S.datum(e, (j2 - 45, low(j2)), "B", 0, -12)
    for x, dy, cells in ((j1 - 30, -26, ("cylindrical", "0.005")), (j2 + 20, -26, ("cylindrical", "0.005")), (-745, -42, ("runout", "0.010", "A-B")), (-640, -26, ("runout", "0.020", "A-B")), (640, -42, ("runout", "0.020", "A-B"))):
        S.fcf(e, (x, low(x)), 0, dy, cells, n)
    tr = [c[-1] for c in gb.COVERS.items()]
    p_x = gb.COVERS["engine side"][-1][0][0]
    S.leader(e, (p_x, dia(p_x) / 2), 6, 41, [f"Probe track, X {p_x - 13:.0f} to {p_x + 13:.0f}:", "Ra 0.4, burnished. Mechanical", "and electrical run-out together", "0.006 max., API 670"], n)
    p2 = gb.COVERS["barring gear side"][-1][0][0]
    neg = lambda t: t.replace("-", "\u2212")
    S.leader(e, (-p2, dia(-p2) / 2), 7, 46, [neg(f"Probe track, X {-p2 - 13:.0f} to {-p2 + 13:.0f}, as on the"), "coupling side. Phase notch 14 x 12 x 3.5", neg("deep on the far side, X -690 to -676")], n)
    # roughness on the surfaces that run or seal
    for x, ra in ((j1 + 70, "0.4"), (j2 - 85, "0.4"), (-240, "0.4")):
        x_, y_ = e.xy(x, (dia(x) if abs(x) > f1 or abs(x) < f0 else G.da) / 2)
        S.rough(x_, y_, ra, 3.4)
    # ================================================================ section
    c = Proj([pinion_plain(root=True)], "side", 1 / 4, at=(236, 292), cut=0.0, smooth=False)
    S.view(c)
    tooth_zone(S, c, G)
    S.heading(24, 221, "Section A-A", c, "Distances from the coupling flange face")
    S.centerline(c, (x_end, 0), (fl, 0), 8)
    xs = [fl, fl - (L.HS_FLANGE_X - 750.0), 606.0, 346.0, f1, f0, -f0, -f1, -346.0, -606.0, -700.0, x_end]
    faces = planes(s)
    xs = [min(faces, key=lambda k: abs(k - x)) for x in xs]      # the true stations of the shoulders
    st = {x: -max([k["d"] for k in q if k["outside"] and (abs(k["x0"] - x) < 9 or abs(k["x1"] - x) < 9)] or [260.0]) / 2 for x in xs}
    for x in (f1, f0, -f0, -f1):
        st[min(faces, key=lambda k: abs(k - x))] = -G.da / 2
    S.ordinate(c, xs, c.xy(0, -G.da / 2)[1] + 20, zero=fl, start=st, size=n, fmt="{:.1f}")
    up = lambda x, r: (x, r)
    R = [(up(-351, 112), -16, 26), (up(-303, 133), -12, 33), (up(303, 133), 10, 33), (up(351, 112), 14, 26), (up(747, 106), -12, 36)]
    for p, dx, dy in R:
        fillet_note(S, c, s, *p, dx, dy, n)
    x_, y_ = c.xy(-480, -G.da / 2)
    S.text(x_, y_ - 8, f"Ø{dia(-500, False):g} bored through", n, "middle")
    S.leader(c, (x_end + 14, 49), 5, 36, [f"{tap['n']} x M{tap['d']:.0f}-6H on Ø{tap['bc']:g},", f"drill {tap['x1']-tap['x0']:.0f}, thread 22 deep"], n)
    r72 = [k for k in q if not k["outside"] and abs(k["d"] - 72) < 0.6]
    a_, b_ = min(k["x0"] for k in r72), max(k["x1"] for k in r72)
    S.leader(c, (x_end + 8, -r72[0]["d"] / 2), -3, -44, [f"Ø{r72[0]['d']:g} H7 for the plug, {r72[0]['x1'] - r72[0]['x0']:.0f} deep"], n) if False else None
    S.text(c.xy(0, 0)[0], c.xy(0, G.da / 2)[1] - 5, "Fillets: Ra 0.8, blended by polishing, no tool marks", n, "middle")
    # ================================================================ end view on the coupling flange
    v = Proj([s_flange(s)], "aft", 1 / 4, at=(520, 122), smooth=False)
    v.vis = [l for l in v.vis if not small(l, 8)] + ring_marks(pat, 1)
    S.view(v)
    S.heading(468, 27, "View on the coupling flange", v)
    S.pitch_circle(v, (0, 0), pat["bc"] / 2)
    for i in range(pat["n"]):
        t = 2 * math.pi * i / pat["n"]
        S.cross(v, (pat["bc"] / 2 * math.cos(t), pat["bc"] / 2 * math.sin(t)), size=2.0)
    S.centerline(v, (0, -165), (0, 165), 5); S.centerline(v, (-165, 0), (165, 0), 5)
    S.section_marks(v, (0, 240), (0, -240), "A", (1, 0))
    x_, y_ = S.leader(v, (pat["bc"] / 2 * math.cos(math.radians(22.5)), pat["bc"] / 2 * math.sin(math.radians(22.5))), 12, 30, [f"{pat['n']} x Ø{pat['d']:g} H12", f"on Ø{pat['bc']:g}"], n)
    S.frame(x_, y_ + n * 1.9, ("position", "Ø0.2", "C", "D"), n)
    rot_arrow(S, v, 205, 118, 62, cw=True)
    S.text(*v.xy(-160, 238), "Rotation", n, "middle")
    # ================================================================ coupling face
    d1 = Proj([s_flange(s)], "side", 1, at=(502 - fl, 412), cut=0.0, smooth=False)
    r0 = 62.0
    clip_view(d1, (fl - 52, r0, fl + 1, 172))
    S.view(d1)
    S.heading(468, 221, "Detail E, coupling face", d1)
    S.detail_mark(c, (fl - 24, 118), 62, "E", 10, 9)
    break_line(S, *d1.xy(fl - 52, r0), *d1.xy(fl - 6, r0)); break_line(S, *d1.xy(fl - 52, r0), *d1.xy(fl - 52, 103))
    sp = [k for k in q if not k["outside"] and abs(k["d"] - L.HS_FLANGE["spigot"]) < 0.6][0]
    deep = fl - min(k for k in faces if fl - 12 < k < fl)
    pl = [k for k in r72 if k["x0"] > 0][0]
    S.leader(d1, (fl - 3, sp["d"] / 2), 20, -3, [f"Ø{sp['d']:g} {lim(sp['d'], 'H6')},", f"{deep:g} deep. Takes the m5", "spigot of the adapter"], n)
    S.datum(d1, (fl - 2, sp["d"] / 2), "D", 0, 9)
    S.dim(d1, (fl - (fl - 750.0), dia(770) / 2), (fl, dia(770) / 2), 7, size=n)
    S.datum(d1, (fl, 161), "C", 9, 0)
    S.fcf(d1, (fl, 120), 12, 0, ("runout", "0.015", "A-B"), n)
    x_, y_ = d1.xy(fl, 141)
    S.fcf(d1, (fl, 112), 12, 0, ("flat", "0.010"), n)
    S.fcf(d1, (fl - 4.5, sp["d"] / 2 + 0.0), 24, -22, ("runout", "0.010", "A-B"), n)
    S.leader(d1, (fl - 40 - 3, 106), -4, 22, ["R6"], n)
    S.leader(d1, (fl, 150), 12, 0, ["Ra 1.6"], n)
    S.text(468, 361, f"Bore plug recess Ø{pl['d']:g} H7, 14 deep from the spigot floor;", n)
    S.text(468, 361 + n * 1.35, f"free end Ø{r72[0]['d']:g} H7, {r72[0]['x1'] - r72[0]['x0']:.0f} deep.", n)
    S.text(468, 361 + n * 2.7, f"Edges x 45\u00b0: flange {chamfer_at(s, fl - 1):g}, journal ends {chamfer_at(s, 604):g}, free end {chamfer_at(s, x_end + 1):g}.", n)
    data(S, G, B, it)
    return S


def data(S, G, B, it):
    """Gear table, tooth form, correction charts, notes."""
    g, ts, n = G.g, S.ts, S.ts * 0.9
    x0, _ = S.block_box()
    S.table(x0, 24, gear_rows(G, "Pinion", "GB-202", [["Helix slope deviation", f"6 \u00b5m max. (class gives {G.f_hb:g})"]]), [88, 136.5], size=n * 1.02, head=True)
    # ------------------------------------------------ tooth form
    pts, w = G.outline(2)
    k = 2.0
    at = (100, 486)
    thin = [G.arc(D, w * 1.12) for D in (G.da, G.d, G.form, G.db)]
    t = Flat([pts], k, at)
    S.view(t)
    S.heading(24, 408, "Tooth form in the plane of rotation", t)
    for D, dash in ((G.da, None), (G.d, "7 1.4 1.4 1.4"), (G.db, "1.8 0.9"), (G.sap, "0.6 1.2")):
        S.path("M" + "L".join("%.2f %.2f" % t.xy(*p) for p in G.arc(D, w * 1.10)), 0.15, dash=dash)
    end = lambda D: (D / 2 * math.sin(w * 1.10), D / 2 * math.cos(w * 1.10) - G.d / 2)
    names = [(G.da, f"Tip Ø{G.da:g}"), (G.relief_d, f"Tip relief from Ø{G.relief_d:.1f}"), (G.d, f"Pitch Ø{G.d:g}"), (G.sap, f"Active from Ø{G.sap:.1f}"), (G.df, f"Root Ø{G.df:.1f}"), (G.db, f"Base Ø{G.db:.1f}")]
    Y = spread([t.xy(*end(D))[1] for D, _ in names], n * 1.45)
    X = t.xy(*end(G.da))[0] + 14
    for (D, nm), yy in zip(names, Y):
        x, y = t.xy(*end(D))
        x = X - 14 + 1.0 if D not in (G.relief_d, G.df) else x
        S.line(x + 0.5, y, X - 1.5, yy, 0.13)
        S.text(X, yy + n * 0.35, nm, n)
    # thickness on the pitch circle
    h = G.st / G.d
    a, b = (G.d / 2 * math.sin(math.pi / G.z - h), G.d / 2 * math.cos(math.pi / G.z - h) - G.d / 2), (G.d / 2 * math.sin(math.pi / G.z + h), G.d / 2 * math.cos(math.pi / G.z + h) - G.d / 2)
    x1, y1 = t.xy(*a); x2, y2 = t.xy(*b)
    S.dim(t, (-b[0], b[1]), (-a[0], a[1]), 30, f"{G.st:.3f} arc", size=n)
    R = t.xy(G.fillet[4][0] * math.sin(G.fillet[4][1]), G.fillet[4][0] * math.cos(G.fillet[4][1]) - G.d / 2)
    S.leader(t, (G.fillet[4][0] * math.sin(G.fillet[4][1]), G.fillet[4][0] * math.cos(G.fillet[4][1]) - G.d / 2), -10, -22, [f"Root fillet cut by a hob tip", f"radius of {g.rho * g.mn:.2f}. Do not", "grind the fillet"], n)
    S.text(24, 570, f"Tip edges broken 0.5; tooth ends chamfered {chamfer_at(solid('gearbox', 'Pinion with integral shaft'), g.gap / 2 + g.face - 1):g} x 45\u00b0", n)
    # ------------------------------------------------ corrections
    lc = B["gear"]["lead_correction"]
    X, U = np.array(lc["x"]), np.array(lc["microns"])
    f = g.face
    one = [(x, float(np.interp(x, X, U))) for x in np.linspace(0, f, 26)]
    two = [(x, float(np.interp(x, X, U))) for x in np.linspace(f + g.gap, 2 * f + g.gap, 26)]
    cx, cw = 268, 116
    chart(S, cx, 474, cw, 42, [(one, None), (two, None)], [(0, "0"), (f, f"{f:g}"), (f + g.gap, f"{f + g.gap:g}"), (2 * f + g.gap, f"{2 * f + g.gap:g}")], [(0, "0"), (10, "10"), (20, "20"), (30, "30")],
          "Helix relief ground into both flanks", "Distance from the coupling end of the teeth", "\u00b5m", band=3.0)
    pr = [(G.sap, 0.0), (G.relief_d, 0.0), (G.da, g.ca)]
    chart(S, cx, 550, cw, 34, [(pr, None)], [(G.sap, f"Ø{G.sap:.1f}"), (G.relief_d, f"Ø{G.relief_d:.1f}"), (G.da, f"Ø{G.da:g}")], [(0, "0"), (20, "20"), (40, "40"), (60, "60")],
          "Tip relief on both flanks", "Diameter", "\u00b5m", band=5.0)
    st = [0, f / 4, f / 2, 3 * f / 4, f]
    val = lambda o: [f"{np.interp(o + v, X, U):.0f}" for v in st]
    S.table(410, 446, [["From coupling end", *[f"{v:g}" for v in st]], ["Relief, right hand helix", *val(0)], ["From coupling end", *[f"{f + g.gap + v:g}" for v in st]], ["Relief, left hand helix", *val(f + g.gap)]],
            [56, 14, 16, 14, 16, 14], title="Helix relief, \u00b5m \u00b1 3", size=n * 0.93, align="lccccc")
    S.text(410, 482, "Set for 22.5 MW, 90 % of the shaft limit. It cancels", n); S.text(410, 482 + n * 1.35, "the bending and twist of the pinion under load.", n)
    m = it["mass"]
    U_ = 2.5 / (B["speeds"]["lp"] * math.pi / 30) * m * 1000
    S.notes = ["Forging tested by ultrasound before carburising (EN 10228-3). Gear quality MQ to ISO 6336-5.",
               "Grind the teeth on the finished journals A and B. Tooth data apply after grinding.",
               "Etch every flank for grinding burn (ISO 14104), then test teeth, fillets, journals and flange for cracks with magnetic particles. Demagnetise.",
               f"Balance in two planes to ISO 21940-11 G2.5 at {B['speeds']['lp']:,.0f} rpm: {U_ / 2:,.0f} g mm for each plane. Take metal only from the flange rim and the end faces of the toothed body.",
               "Journal limits keep the bearing clearance at 0.42 to 0.46, the oil film was solved for 0.42 (GB-204).",
               "Datum C is the flange face, D the spigot recess. The bolted joint works by friction: keep the flange face free of oil.",
               "The case depth and the fits are design choices; the gear maker is to confirm them."]


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("pinion", sys.argv[1:])

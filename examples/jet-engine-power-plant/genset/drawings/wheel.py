"""GB-202: gear wheel assembly. Carburised rim shrunk on its shaft, coupling flange and thrust collar forged on."""
from __future__ import annotations

from .common import *
from ..parts import gearbox as gb


def shaft_plain():
    return solid("gearbox", "Wheel shaft")


def shrink():
    """Pressure at rest for the least and greatest interference, by the same Lame formula as the check."""
    G = Gear("wheel")
    a, b = gb.SEAT / 2, G.df / 2
    p = lambda dia: gb.E_MOD * dia / 2 * (b**2 - a**2) / (2 * a * b**2)
    H, u = fit(gb.SEAT, "H7"), fit(gb.SEAT, "u6")
    lo, hi = (u[1] - H[0]) / 1000, (u[0] - H[1]) / 1000
    return lo, hi, p(lo), p(hi)


def draw():
    rim_, sh = item("gearbox", "Wheel rim"), item("gearbox", "Wheel shaft")
    s, r = solid("gearbox", "Wheel shaft"), solid("gearbox", "Wheel rim")
    G, B, g = Gear("wheel"), basis(), gb.G
    q, faces = turned(s), planes(s)
    near = lambda x: min(faces, key=lambda k: abs(k - x))
    dia = lambda x: max(c["d"] for c in q if c["outside"] and c["x0"] - 1 <= x <= c["x1"] + 1)
    mass = rim_["mass"] + sh["mass"]
    S = Sheet("GB-202", "Gear wheel assembly", size="A1", material=f"Rim {MAT[rim_['mat']].spec.split(',')[0]} case carburised; shaft {MAT[sh['mat']].spec}", mass=mass,
              treatment="Rim carburised and hardened before the shrink fit; teeth ground afterwards on the shaft's own journals")
    ts = S.ts = 4.1
    n = ts * 0.9
    x_f, x_e = near(L.LS_FLANGE_X), s.bounding_box().max.X
    x_s = s.bounding_box().min.X
    sc = 1 / 5
    # ================================================================ assembly: rim cut, shaft whole
    at = (200, 156)
    v = Proj([dict(shape=rim_plain(root=True), hatch=45), dict(shape=s, cut=False)], "side", sc, at=at, cut=0.0, smooth=False)
    S.view(v)
    S.heading(24, 27, "Assembly, section A-A", v, "Shaft not cut; teeth drawn to ISO 2203")
    tooth_zone(S, v, G)
    S.centerline(v, (x_s, 0), (x_e, 0), 8)
    f0, f1 = g.gap / 2, g.gap / 2 + g.face
    H, U = lim(gb.SEAT, "H7"), lim(gb.SEAT, "u6")
    S.leader(v, (180, gb.SEAT / 2), 46, 44, [f"Shrink fit Ø{gb.SEAT:g} H7/u6"], n)
    S.dim(v, (-f1, G.da / 2), (-f0, G.da / 2), 8, size=n); S.dim(v, (-f0, G.da / 2), (f0, G.da / 2), 8, size=n); S.dim(v, (f0, G.da / 2), (f1, G.da / 2), 8, size=n)
    lv = v.xy(0, -G.da / 2)[1]
    S.dim(v, (-f1, -G.da / 2), (f1, -G.da / 2), -8, size=n, shift=12)
    S.dim(v, (x_f, -dia(x_f + 10) / 2), (0, -G.da / 2), 0, size=n, level=lv + 18)
    S.dim(v, (0, -G.da / 2), (sum(gb.COLLAR) / 2, -dia(655) / 2), 0, size=n, level=lv + 18)
    S.dim(v, (x_s, -170), (x_e, -100), 0, size=n, axis="h", level=lv + 28, shift=20)
    S.dim(v, (f1 + 30, G.da / 2), (f1 + 30, -G.da / 2), 82, f"Ø{G.da:g} h8", size=n, axis="v")
    S.dim(v, (x_f, -dia(x_f + 10) / 2), (x_f, dia(x_f + 10) / 2), -14, f"Ø{dia(x_f + 10):g}", size=n, axis="v")
    S.leader(v, (-240, G.da / 2 * 0.955), -30, -2, ["Right hand teeth", "on this side"], n, dot=True)
    S.leader(v, (240, G.da / 2 * 0.955), 24, 27, ["Left hand teeth", "on this side"], n, dot=True)
    # ================================================================ view on the generator end
    e = Proj([rim_plain(), s], "front", sc, at=(478, 156), smooth=False)
    p43, p16, p30 = pattern(s, 43.0), pattern(r, 16.0), pattern(r, 30.0)
    e.vis = [l for l in e.vis if not hole_like(l, (p43, p16, p30))]
    S.view(e)
    S.heading(352, 27, "View from the generator", e)
    S.pitch_circle(e, (0, 0), G.d / 2)
    S.centerline(e, (0, -G.da / 2), (0, G.da / 2), 5); S.centerline(e, (-G.da / 2, 0), (G.da / 2, 0), 5)
    for pt, one in ((p43, 202.5), (p16, 60.0), (p30, -45.0)):
        S.pitch_circle(e, (0, 0), pt["bc"] / 2)
        t0 = one
        for i in range(pt["n"]):
            t = math.radians(t0 + 360 / pt["n"] * i)
            c = (pt["bc"] / 2 * math.cos(t), pt["bc"] / 2 * math.sin(t))
            if i == 0:
                x, y = e.xy(*c)
                S.circle(x, y, pt["d"] / 2 * sc, 0.42)
            S.cross(e, c, size=1.7)
    P = lambda pt, a: (pt["bc"] / 2 * math.cos(math.radians(a)), pt["bc"] / 2 * math.sin(math.radians(a)))
    S.leader(e, P(p16, 60), 20, 22, [f"{p16['n']} x M{p16['d']:.0f}-6H, {p16['x1'] - p16['x0']:.0f} deep, on Ø{p16['bc']:g},", "both sides, for balance plugs"], n)
    S.leader(e, P(p30, -45), 16, -28, [f"{p30['n']} x M{p30['d']:.0f}-6H, {p30['x1'] - p30['x0']:.0f} deep,", f"on Ø{p30['bc']:g}, both sides,", "for lifting eyes"], n)
    S.leader(e, P(p43, 202.5), -40, -76, [f"{p43['n']} x Ø{p43['d']:g} H12", f"on Ø{p43['bc']:g}"], n)
    S.section_marks(e, (0, 600), (0, -600), "A", (-1, 0))
    rot_arrow(S, e, 562, 146, 122, cw=True)
    S.text(*e.xy(-430, 520), "Rotation", n, "middle")
    # ================================================================ shaft alone
    w = Proj([s], "side", sc, at=(200, 418), smooth=False)
    S.view(w)
    S.heading(24, 318, "Wheel shaft", w, "Distances from the coupling flange face")
    S.centerline(w, (x_s, 0), (x_e, 0), 8)
    j1, j2 = L.WHEEL_BRG_X
    lab = lambda x, t, k=0.0: S.dia(w, x, dia(x) / 2, f"Ø{dia(x):g} {t}".strip(), size=n, at=k)
    lab(-700, "h8"); lab(j1 - 50, lim(dia(j1), "h5")); S.dia(w, -342, dia(-342) / 2, f"Ø{dia(-342):g}", size=n, at=13, right=True); lab(-120, f"{U} before the shrink fit"); lab(334, "", 13); lab(j2 + 40, lim(dia(j2), "h5")); lab(716, "")
    S.dim(w, (x_f + 5, -dia(x_f + 10) / 2), (x_f + 5, dia(x_f + 10) / 2), -13, f"Ø{dia(x_f + 10):g} h8", size=n, axis="v")
    xs = [near(x) for x in (x_f, x_f + gb.WHEEL_FLANGE_T, -615.0, -350.0, -311.0, -295.0, 292.0, 350.0, 611.5, *gb.COLLAR, x_e)]
    st = {x: -max([k["d"] for k in q if k["outside"] and (abs(k["x0"] - x) < 9.5 or abs(k["x1"] - x) < 9.5)] or [280.0]) / 2 for x in xs}
    S.ordinate(w, xs, w.xy(0, -335)[1] + 22, zero=x_f, start=st, size=n)
    lo = lambda x: -dia(x) / 2
    S.datum(w, (j1 + 70, lo(j1)), "A", 0, -12); S.datum(w, (j2 - 60, lo(j2)), "B", 0, -12)
    hi = lambda x: dia(x) / 2
    S.fcf(w, (j1 + 20, hi(j1)), 0, 58, ("cylindrical", "0.006"), n); S.fcf(w, (j2 + 20, hi(j2)), 0, 58, ("cylindrical", "0.006"), n)
    S.fcf(w, (-180, hi(0)), 0, 12, ("cylindrical", "0.015"), n); S.fcf(w, (60, hi(0)), 0, 12, ("runout", "0.015", "A-B"), n)
    S.fcf(w, (-650, hi(-700)), 0, 26, ("runout", "0.020", "A-B"), n)
    for p, dx, dy in (((-752 - 14, 176), -6, 44), ((-352, 148), -11, 40), ((-321, 212), -5, 37), ((322, 212), 8, 37), ((352, 148), 14, 38), ((609, 122), 6, 41)):
        fillet_note(S, w, s, *p, dx, dy, n)
    # ================================================================ flange and collar details
    d = Proj([cut(s, box(-770, 800, -400, 400, -400, 400))], "side", 1 / 2, at=(376 - x_s / 2, 486), cut=0.0, smooth=False)
    clip_view(d, (x_s - 1, 130, -771, 300))
    S.view(d)
    S.heading(372, 318, "Detail C, coupling face", d)
    break_line(S, *d.xy(x_s, 130), *d.xy(-771, 130)); break_line(S, *d.xy(-771, 130), *d.xy(-771, 172))
    S.dim(d, (x_f, dia(x_f + 10) / 2), (x_f + gb.WHEEL_FLANGE_T, dia(x_f + 10) / 2), 7, size=n)
    sp = dia(x_s + 4)
    S.text(372, 436, f"Spigot Ø{sp:g} {lim(sp, 'm5')},", n); S.text(372, 436 + n * 1.35, f"{x_f - x_s:.0f} long, run-out 0.010 to A-B.", n)
    S.text(372, 436 + n * 2.7, "Face: run-out 0.015 to A-B, flat", n); S.text(372, 436 + n * 4.05, "within 0.010, Ra 1.6, dry when bolted.", n)
    c = Proj([cut(s, box(-900, 600, -400, 400, -400, 400))], "side", 1 / 2, at=(520 - 600 / 2, 454), cut=0.0, smooth=False)
    clip_view(c, (600, 20, x_e + 1, 210))
    S.view(c)
    S.heading(500, 318, "Detail D, thrust collar and pump drive", c)
    a_, b_ = near(gb.COLLAR[0]), near(gb.COLLAR[1])
    S.dim(c, (a_, dia(655) / 2), (b_, dia(655) / 2), 7, f"{b_ - a_:g} \u00b1 0.02", size=n, inside=False)
    S.leader(c, (a_ + 12, dia(655) / 2), -14, 12, [f"Ø{dia(655):g} h7"], n)
    S.leader(c, (624, dia(624) / 2), -7, 24, [f"Ø{dia(624):g}"], n)
    S.fcf(c, (b_, 165), 14, 0, ("runout", "0.010", "A-B"), n)
    S.fcf(c, (b_, 148), 14, 0, ("flat", "0.005"), n)
    S.leader(c, (b_, 182), 14, 0, ["Ra 0.4, both faces"], n)
    sp_ = [k for k in q if not k["outside"] and k["x0"] > 600][0]
    S.leader(c, (x_e - 8, sp_["d"] / 2), 8, 10, [f"Bore Ø{sp_['d']:g} H7, {sp_['x1'] - sp_['x0']:.0f} deep,", "splined for the oil pump", "quill (pump maker's data)"], n)
    S.detail_mark(w, (x_f + 26, 235), 82, "C", 8, 16); S.detail_mark(w, (668, 118), 100, "D", 21, 8)
    # ================================================================ data
    x0, _ = S.block_box()
    y = S.table(x0, 24, gear_rows(G, "Wheel rim", "GB-201", [["Tip relief on both flanks", f"{g.ca:g} \u00b5m, from Ø{G.relief_d:.1f} to the tip"], ["Helix relief", "None, all of it is on the pinion"]]), [88, 136.5], size=n * 0.98, head=True)
    a, b, pa, pb = shrink()
    ck = lambda t: check("gearbox", t)
    heat, slip, bore = ck("Heating the rim"), ck("Shrunk rim: torque"), ck("Shrunk rim: stress")
    rows = [["Shrink fit", ""], ["Rim bore", f"Ø{gb.SEAT:g} {H}"], ["Shaft seat", f"Ø{gb.SEAT:g} {U}"], ["Interference, least and greatest", f"{a:.3f} and {b:.3f}"], ["Pressure at rest", f"{pa:.0f} to {pb:.0f} MPa"],
            ["Grip against the short circuit peak", f"{slip['value']:.1f} times, hot rim at trip speed"], ["Greatest stress at the bore", f"{bore['value']:.0f} MPa, {bore['limit']:.0f} allowed"],
            ["Heat the rim to", f"{heat['value']:.0f} °C, never above {heat['limit']:.0f} °C"]]
    S.table(x0, y + 7, rows, [88, 136.5], size=n * 0.98, head=True)
    rpm = B["speeds"]["gen"]
    U_ = 2.5 / (rpm * math.pi / 30) * mass * 1000 / 2
    S.notes = ["Measure rim bore and shaft seat at 20 °C and record the interference before heating. Heat evenly in an oven, drop the rim against the shoulder and hold it there until it grips.",
               "Grind the teeth after the shrink fit, on journals A and B. Etch for grinding burn (ISO 14104) and test for cracks with magnetic particles.",
               f"Balance to ISO 21940-11 G2.5 at {rpm:,.0f} rpm: {U_:,.0f} g mm for each plane, {U_ / (p16['bc'] / 2):.0f} g at the plug circle. Plugs M16, locked and staked.",
               "Probe tracks: Ø330 at X \u2212679 to \u2212653 and the rim of the collar, run-out 0.006 together. Phase notch 14 x 12 x 3.5 deep at X \u2212690 to \u2212676.",
               f"Fillets Ra 0.8, polished. Edges x 45°: flange {chamfer_at(solid('gearbox', 'Wheel shaft'), L.LS_FLANGE_X + 1):g}, rim seat {chamfer_at(solid('gearbox', 'Wheel shaft'), 290.5):g}, thrust collar {chamfer_at(solid('gearbox', 'Wheel shaft'), 635.5):g}, pump end {chamfer_at(solid('gearbox', 'Wheel shaft'), 740.5):g}, rim bore {chamfer_at(solid('gearbox', 'Wheel rim'), 293, 322):g}, tooth ends {chamfer_at(solid('gearbox', 'Wheel rim'), 293.5, 522.5):g}."]
    return S


def hole_like(l, pats):
    p = np.array(l)
    c, w = p.mean(0), np.ptp(p, 0).max()
    return any(w < k["d"] * 1.15 and abs(np.hypot(*c) - k["bc"] / 2) < k["d"] * 0.6 for k in pats)


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("wheel", sys.argv[1:])

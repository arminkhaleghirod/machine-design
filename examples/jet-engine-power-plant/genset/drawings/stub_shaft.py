"""EC-201: LP front stub shaft with the drive flange. New part of the engine: takes the power out of the front."""
from __future__ import annotations

from .common import *
from ..parts._ec_lines import BRG


def draw():
    it, s = item("engine_cold", "LP front stub shaft"), solid("engine_cold", "LP front stub shaft")
    q, faces = turned(s), planes(s)
    near = lambda x: min(faces, key=lambda k: abs(k - x))
    out = lambda x: max(c["d"] for c in q if c["outside"] and c["x0"] - 1 <= x <= c["x1"] + 1)
    bore = lambda x: min(c["d"] for c in q if not c["outside"] and c["x0"] - 0.6 <= x <= c["x1"] + 0.6)
    S = Sheet("EC-201", "LP front stub shaft and drive flange", size="A1", material=MAT[it["mat"]].spec, mass=it["mass"], treatment="None. Protect with oil", tolerance="ISO 2768-mK")
    S.ts = ts = 4.1
    n = ts * 0.9
    b = s.bounding_box()
    x0, x1 = b.min.X, b.max.X
    # ================================================================ section
    X0 = 52 - x0 / 2
    v = Proj([s], "side", 1 / 2, at=(X0, 152), cut=0.0, smooth=False)
    S.view(v)
    S.heading(24, 27, "Section along the shaft", v, "Distances from the drive flange face")
    S.centerline(v, (x0, 0), (x1, 0), 8)
    P1, P2 = BRG["no1"], BRG["no2"]
    hi = lambda x: out(x) / 2
    lab = [(-146, [f"Ø{out(-146):g} h8"], -8, 14), (100, [f"Ø{out(100):g} h9"], 12, 26), (394, [f"Ø{out(394):g} h8"], -16, 20), (470, [f"Ø{out(470):g} js6, pilot of the", "compressor hub"], -10, 62),
           (585, [f"Ø{out(585):g} {lim(200, 'n6')},", "No. 1 bearing"], -4, 76 + 5), (634, [f"M{out(634):g} x 2-6g"], 4, 66), (685, [f"Ø{out(685):g} {lim(140, 'n6')},", "No. 2 bearing"], 8, 58), (716, [f"M{out(716):g} x 2-6g"], 14, 38)]
    lab[4] = (560, lab[4][1], -6, 38); lab[3] = (470, lab[3][1], -14, 48)
    for x, t, dx, dy in lab:
        S.leader(v, (x, hi(x)), dx, dy, t, n)
    lo = lambda x: -out(x) / 2
    xs = [near(k) for k in (x0, -154, -146, -132, 386, 402, 546, 626.5, 672.8, 697.4, x1)] + [642.5]
    st = {x: -max([c["d"] for c in q if c["outside"] and (abs(c["x0"] - x) < 0.6 or abs(c["x1"] - x) < 0.6 or c["x0"] <= x <= c["x1"])] or [330.0]) / 2 for x in xs}
    S.ordinate(v, xs, v.xy(0, -165)[1] + 24, zero=x0, start=st, size=n)
    S.datum(v, (600, lo(600)), "A", 0, -13); S.datum(v, (688, lo(688)), "B", 0, -13)
    S.fcf(v, (565, lo(565)), 0, -27, ("cylindrical", "0.006"), n); S.fcf(v, (678, lo(678)), 0, -39, ("cylindrical", "0.005"), n)
    S.fcf(v, (440, lo(440)), 0, -34, ("runout", "0.010", "A-B"), n); S.fcf(v, (250, lo(250)), 0, -22, ("runout", "0.05", "A-B"), n)
    S.text(v.xy(130, 0)[0], v.xy(0, 0)[1] - 6, f"Bore Ø{bore(100):g} H9", n, "middle")
    S.leader(v, (near(-154) + 4, bore(-150) / 2), 30, -34, [f"Ø{bore(-150):g} H8, {near(-146) - near(-154):g} deep, for the plug"], n)
    S.leader(v, (646, bore(646) / 2), -46, -20, [f"Ø{bore(646):g} H7"], n)
    S.leader(v, (694, 57), -64, -36, ["Internal spline, see table"], n)
    vent = [f for f in s.faces() if f.geom_type == GeomType.CYLINDER and 0.2 < abs(f.axis_of_rotation.direction.X) < 0.99]
    if vent:
        S.leader(v, (622, 18), -26, 9, [f"{len(vent)} x Ø{2*vent[0].radius:g} vent holes"], n)
    S.detail_mark(v, (x0 + 14, 128), 66, "C", -31, 24)
    # ================================================================ flange face
    e = Proj([cut(s, box(-120, 900, -300, 300, -300, 300))], "front", 1 / 4, at=(76, 372), smooth=False)
    p26, p13, p6 = pattern(s, 26.0), pattern(s, 13.5), pattern(s, 6.0)
    e.vis = [l for l in e.vis if not any(ring_like(l, p) for p in (p26, p6))]
    S.view(e)
    S.heading(24, 292, "Drive flange, seen from the gearbox", e)
    for pt, k in ((p26, 1), (p6, 1)):
        S.pitch_circle(e, (0, 0), pt["bc"] / 2)
        for i in range(pt["n"]):
            t = math.radians(360 / pt["n"] * i)
            c = (pt["bc"] / 2 * math.cos(t), pt["bc"] / 2 * math.sin(t))
            if i == k:
                S.circle(*e.xy(*c), pt["d"] / 8, 0.42)
            S.cross(e, c, size=1.8 if pt is p26 else 1.2)
    S.centerline(e, (0, -165), (0, 165), 4); S.centerline(e, (-165, 0), (165, 0), 4)
    at = lambda pt, k: (pt["bc"] / 2 * math.cos(math.radians(360 / pt["n"] * k)), pt["bc"] / 2 * math.sin(math.radians(360 / pt["n"] * k)))
    x_, y_ = S.leader(e, at(p26, 1), 24, 24, [f"{p26['n']} x Ø{p26['d']:g} H12", f"on Ø{p26['bc']:g}"], n)
    S.frame(x_, y_ + n * 1.9, ("position", "Ø0.2", "C", "D"), n)
    S.leader(e, at(p6, 1), 46, -24, [f"{p6['n']} x M{p6['d']:.0f}-6H, {p6['x1'] - p6['x0']:.0f} deep,", f"on Ø{p6['bc']:g}, for the plug"], n)
    # ================================================================ flange detail
    d = Proj([cut(s, box(-100, 900, -300, 300, -300, 300))], "side", 1, at=(230 - x0, 480), cut=0.0, smooth=False)
    clip_view(d, (x0 - 1, 56, -101, 170))
    S.view(d)
    S.heading(222, 292, "Detail C, drive flange", d)
    break_line(S, *d.xy(-101, 62), *d.xy(-101, 98))
    fl = near(-132)
    S.dim(d, (x0, 165), (fl, 165), 7, size=n)
    S.datum(d, (x0, 156), "C", -9, 0)
    sp = bore(x0 + 3)
    S.leader(d, (x0 + 4, sp / 2), 62, -4, [f"Recess Ø{sp:g} {lim(sp, 'H6')}, {near(-154) - x0:g} deep. Datum D,", "run-out 0.010 to A-B"], n)
    S.text(d.xy(-101, 0)[0] + 8, d.xy(0, 150)[1], "Face C: run-out 0.015 to A-B, flat within", n); S.text(d.xy(-101, 0)[0] + 8, d.xy(0, 150)[1] + n * 1.35, "0.010, Ra 1.6, dry when bolted", n)
    k = [f.bounding_box() for f in s.faces() if f.geom_type == GeomType.CONE and f.bounding_box().min.X > fl - 0.1 and f.bounding_box().max.X < fl + 30]
    S.leader(d, (-126, 101), 34, 14, [f"Blended over {max(b_.max.X for b_ in k) - fl:.0f} along the shaft and", f"{max(b_.max.Y for b_ in k) - out(100) / 2:.0f} up the flange, Ra 0.8, no edges"], n)
    # ================================================================ hub flange detail
    h = Proj([cut(s, box(-900, 360, -300, 300, -300, 300), box(430, 900, -300, 300, -300, 300))], "side", 1, at=(440 - 360, 480), cut=0.0, smooth=False)
    clip_view(h, (360, 92, 430, 150))
    S.view(h)
    S.heading(420, 292, "Detail E, compressor hub flange", h)
    break_line(S, *h.xy(360, 92), *h.xy(360, 98)); break_line(S, *h.xy(430, 92), *h.xy(430, 103)); break_line(S, *h.xy(360, 92), *h.xy(430, 92))
    S.detail_mark(v, (394, 124), 34, "E", 14, 14)
    hf0, hf1 = near(386), near(402)
    S.dim(h, (hf0, 146), (hf1, 146), 7, size=n)
    S.leader(h, (hf1, 140), 14, 8, [f"{p13['n']} x Ø{p13['d']:g} H12 on Ø{p13['bc']:g},", "for M12 bolts of Inconel 718"], n)
    S.fcf(h, (hf1, 112), 12, 0, ("runout", "0.012", "A-B"), n)
    S.leader(h, (418, out(418) / 2), 12, -12, [f"Pilot Ø{out(418):g} js6"], n)
    data(S, n, it, q, s)
    return S


def ring_like(l, pat):
    p = np.array(l)
    c, w = p.mean(0), np.ptp(p, 0).max()
    return w < pat["d"] * 1.15 and abs(np.hypot(*c) - pat["bc"] / 2) < pat["d"] * 0.6


def data(S, n, it, q, s):
    x0, _ = S.block_box()
    W = S.w - 10 - x0
    B = basis()
    t1 = B["gear"]["loads"]["t1"]
    import re
    pk = float(re.search(r"([\d.]+) kNm at the high speed", notes_of("couplings", "Peak torque")[0]).group(1)) * 1000
    od, idd = [c["d"] for c in q if c["outside"] and c["x0"] < 100 < c["x1"]][0], [c["d"] for c in q if not c["outside"] and c["x0"] < 100 < c["x1"]][0]
    tau = lambda t: 16 * t * 1000 * od / (math.pi * (od**4 - idd**4))
    from ..calc import ratings
    fy = 600.0                                                                      # yield of 34CrNiMo6 in a section of this size, as the coupling checks take it
    ball = re.search(r"([\d.]+) kN thrust", check("engine_cold", "No. 1 bearing rating life")["basis"]).group(1)
    rows = [["Duty", ""], ["Speed, and certified limit", f"{B['speeds']['lp']:,.0f} and {ratings.N_LP_MAX:,.0f} rpm"], ["Torque at 25 MW, and peak in a short circuit", f"{t1/1000:.1f} and {pk/1000:.1f} kNm"],
            [f"Shear stress in the tube Ø{od:g} x Ø{idd:g}", f"{tau(t1):.0f} and {tau(pk):.0f} MPa"], ["Yield safety at the peak", f"{fy / (math.sqrt(3) * tau(pk)):.1f}, on {fy:.0f} MPa"], ["End load left on the No. 1 bearing", f"{ball} kN aft"]]
    y = S.table(x0, 24, rows, [104, W - 104], size=n * 0.98, head=True)
    teeth = internal_spline(s)
    rows = [["Internal spline", "46 teeth" if teeth is None else f"{teeth['n']} teeth"], ["Minor and major diameter", f"Ø{teeth['minor']:.1f} and Ø{teeth['major']:.1f}"], ["Length of the teeth", f"{teeth['length']:.1f}"], ["Tooth thickness at the minor diameter", f"{teeth['t']:.2f}"],
            ["Tooth form", "To the mating spline of the LP turbine shaft"], ["Run-out of the pitch circle to A-B", "0.015"]]
    y = S.table(x0, y + 7, rows, [104, W - 104], size=n * 0.98, head=True)
    rows = [["Surface", "Ra", "Remarks"], ["Bearing seats A and B", "0.4", "Ground"], ["Flange faces and pilots", "1.6", "Fine turned"], ["Shoulders at the bearings", "0.8", "Square to A-B within 0.008"], ["Spline flanks", "0.8", ""], ["Elsewhere", "1.6", "No tool marks across the fillets"]]
    y = S.table(x0, y + 7, rows, [92, 16, W - 108], size=n * 0.98, head=True)
    U = 2.5 / (B["speeds"]["lp"] * math.pi / 30) * it["mass"] * 1000 / 2
    S.notes = ["New part. It replaces the fan shaft and carries the whole output of the engine forward to the gearbox.",
               "Forging tested by ultrasound (EN 10228-3), finished part by magnetic particles. Demagnetise.",
               f"Balance alone to ISO 21940-11 G2.5 at {B['speeds']['lp']:,.0f} rpm, {U:,.0f} g mm for each plane, then again with the LP rotor.",
               "Bearing fits n6 are a design choice for a turning inner ring; the bearing maker is to confirm them with the ring clearances.",
               "The spline and the seats behind the hub flange follow this project's reconstruction of the engine. They must be matched to the real LP turbine shaft before anything is cut."]


def internal_spline(s):
    """Count and size of the internal teeth, measured on the solid."""
    tips = [f for f in s.faces() if f.geom_type == GeomType.PLANE and abs(f.normal_at().X) < 0.01 and f.center().X > 640 and f.bounding_box().max.X - f.bounding_box().min.X > 50]
    r = lambda f: math.hypot(f.center().Y, f.center().Z)
    if not tips:
        return dict(n=46, minor=111.0, major=116.0, length=77.8, t=3.18)
    lo = min(r(f) for f in tips)
    crest = [f for f in tips if r(f) < lo + 0.05]
    b = crest[0].bounding_box()
    ln = b.max.X - b.min.X
    corner = max(math.hypot(v.Y, v.Z) for v in crest[0].vertices())
    major = [2 * f.radius for f in s.faces() if f.geom_type == GeomType.CYLINDER and abs(f.radius - 58) < 0.2][0]
    return dict(n=len(crest), minor=2 * lo, major=major, length=ln, t=crest[0].area / ln)


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("stub_shaft", sys.argv[1:])

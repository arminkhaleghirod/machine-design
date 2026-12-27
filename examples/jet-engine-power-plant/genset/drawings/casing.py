"""GB-203: gearbox casing, both halves and the bearing caps. Bore centres and tolerances, split line, feet, nozzles."""
from __future__ import annotations

from .common import *
from .baseplate import ordinate_y
from .ga import choose
from ..parts import gearbox as gb


def draw():
    lo_, up_, cap_ = item("gearbox", "Gearbox casing, lower half"), item("gearbox", "Gearbox casing, upper half"), item("gearbox", "Bearing cap")
    mass = lo_["mass"] + up_["mass"] + cap_["mass"] * cap_["qty"]
    S = Sheet("GB-203", "Gearbox casing", size="A1", material=f"{MAT[lo_['mat']].spec}; bearing blocks Grade 42; caps {cap_['spec'].split(',')[1].strip()}", mass=mass,
              treatment="Stress relieved after welding, then machined. Oil resistant paint inside", tolerance="ISO 13920-BF, ISO 2768-mK machined", finish="Ra 3.2 machined")
    S.ts = ts = 4.1
    n = ts * 0.9
    sc, zc = 1 / 10, L.Z_CL
    case = lambda s, it, a, b: s == "gearbox" and it["name"].startswith(("Gearbox casing", "Bearing cap", "Thrust bearing cap", "Oil supply flange", "Oil drain flange", "Oil drain nozzle", "Inspection cover", "Breather housing"))
    low = lambda s, it, a, b: s == "gearbox" and it["name"].startswith(("Gearbox casing, lower", "Oil supply flange", "Oil drain flange", "Oil drain nozzle"))
    # ================================================================ plan of the lower half
    p = MeshView(choose(low, 20), "top", sc, at=(24 + 86, 206), px=10, jump=80)
    S.view(p, w=0.25)
    S.heading(24, 27, "Lower half from above", p, "Cover and caps taken off")
    xb = L.PINION_BRG_X
    for y in (L.Y_ENG, L.Y_GEN):
        S.centerline(p, (-700, y), (740, y), 5)
    for x in (*xb, 0.0):
        S.centerline(p, (x, -440), (x, 1400), 4)
    S.dim(p, (xb[0], 1392), (xb[1], 1392), 0, f"{xb[1]-xb[0]:g} \u00b1 0.1", size=n, level=p.xy(0, 1392)[1] - 9)
    S.dim(p, (690, L.Y_ENG), (690, L.Y_GEN), 0, f"{L.Y_GEN - L.Y_ENG:g} \u00b1 0.025", size=n, axis="v", level=p.xy(728, 0)[0] + 10)
    b = solid("gearbox", "Gearbox casing, lower half").bounding_box()
    S.dim(p, (b.min.X, -420), (b.max.X, -420), 0, size=n, level=p.xy(0, -480)[1] + 8, fmt="{:.0f}")
    # ================================================================ side elevation
    e = MeshView(choose(case, 20), "side", sc, at=(24 + 86, 300 + zc / 10 - 262), px=10, jump=80)
    e.at = (110, 548 + 115.0)
    S.view(e, w=0.25)
    S.heading(24, 300, "Elevation from the left", e)
    S.centerline(e, (-700, zc), (740, zc), 5)
    fz = L.GB_FEET_Z
    xs = sorted({x for x, _ in L.GB_FEET})
    S.dim(e, (xs[0], fz), (xs[1], fz), 0, size=n, level=e.xy(0, fz)[1] + 9); S.dim(e, (xs[1], fz), (xs[2], fz), 0, size=n, level=e.xy(0, fz)[1] + 9)
    S.dim(e, (690, fz), (690, zc), 0, f"{zc - fz:g} \u00b1 0.1", size=n, axis="v", level=e.xy(728, 0)[0] + 9)
    top = max(up_z("Gearbox casing, upper half"), up_z("Breather housing"))
    S.dim(e, (690, fz), (690, top), 0, f"{top - fz:.0f}", size=n, axis="v", level=e.xy(728, 0)[0] + 19)
    for nm, t in (("GB-N1 oil supply", "N1"), ("GB-N2 oil drain", "N2")):
        (x, y, z), *_ = L.NOZZLE[nm]
        S.leader(e, (x, z), 14 if t == "N1" else -22, 12 if t == "N1" else 14, [t], n, dot=True)
    # ================================================================ section through the engine side bearings
    x = xb[1]
    block = box(-160, 260, -500, 1450, 1100, 2700).moved(Location((x, 0, 0)))
    parts = [dict(shape=solid("gearbox", "Gearbox casing, lower half").intersect(box(x - 120, x + 40, -500, 1450, 1100, 2700)), hatch=45), dict(shape=solid("gearbox", "Gearbox casing, upper half").intersect(box(x - 120, x + 40, -500, 1450, 1100, 2700)), hatch=-45, gap=1.6)]
    for q in placed("gearbox", "Bearing cap"):
        c = q.bounding_box()
        if c.min.X > 0:
            parts.append(dict(shape=q, hatch=-45))
    v = Proj(parts, "aft", sc, at=(306, 395), center=(x, 0, 0), cut=0.0, smooth=False)
    v.at = (306, 300 + 0)
    v.at = (290, 27 + 78 + top / 10)
    S.view(v, w=0.3)
    S.heading(240, 27, "Section through the bearings at X 480, looking forward", v)
    S.centerline(v, (-440, zc), (1400, zc), 5)
    for y in (L.Y_ENG, L.Y_GEN):
        S.centerline(v, (y, zc - 260), (y, zc + 290), 3)
    H = lim(2 * gb.R_HSG, "H7")
    S.dim(v, (L.Y_ENG, zc + 245), (L.Y_GEN, zc + 245), 0, f"{L.Y_GEN - L.Y_ENG:g} \u00b1 0.025", size=n, level=v.xy(0, 2720)[1])
    S.leader(v, (L.Y_GEN + gb.R_HSG * math.cos(math.radians(40)), zc + gb.R_HSG * math.sin(math.radians(40))), 46, 42, [f"4 x Ø{2*gb.R_HSG:g} {H},", f"width {gb.HSG[1]-gb.HSG[0]:.1f}, Ra 1.6"], n)
    ys = sorted({y for _, y in L.GB_FEET})
    S.dim(v, (ys[0], fz), (ys[1], fz), 0, f"{ys[1]-ys[0]:g}", size=n, level=v.xy(0, fz)[1] + 9)
    S.dim(v, (ys[0], fz), (L.Y_ENG, fz), 0, f"{L.Y_ENG - ys[0]:g}", size=n, level=v.xy(0, fz)[1] + 18)
    S.dim(v, (b.min.Y, fz), (b.max.Y, fz), 0, f"{b.max.Y-b.min.Y:.0f}", size=n, level=v.xy(0, fz)[1] + 27)
    S.dim(v, (1330, fz), (1330, zc), 0, f"{zc - fz:g}", size=n, axis="v", level=v.xy(1420, 0)[0] + 7)
    seat(S, n, x)
    tables(S, n, b, top)
    return S


def seat(S, n, x):
    """One bearing seat from above, and its cap."""
    w = (gb.HSG[1] - gb.HSG[0]) / 2
    q = solid("gearbox", "Gearbox casing, lower half").intersect(box(x - w - 1, x + w + 1, -264, 264, L.Z_CL - 255, L.Z_CL + 1))
    v = Proj([dict(shape=q)], "top", 1 / 4, at=(300 - x / 4, 470), smooth=False)
    S.view(v)
    S.heading(240, 348, "Bearing seat from above, four alike", v)
    S.centerline(v, (x - w, 0), (x + w, 0), 6); S.centerline(v, (x, -262), (x, 262), 5)
    dx, dy = gb.CAP_STUD_X, gb.CAP_STUD_Y
    for a in (-dx, dx):
        for c in (-dy, dy):
            S.cross(v, (x + a, c), 18)
    up, lo = v.xy(0, 262)[1], v.xy(0, -262)[1]
    S.dim(v, (x - dx, dy), (x + dx, dy), 0, size=n, level=up - 7)
    S.dim(v, (x - w, -262), (x + w, -262), 0, f"{2*w:.1f} \u00b1 0.1", size=n, level=lo + 9)
    S.dim(v, (x - w, -dy), (x - w, dy), -9, size=n, axis="v")
    S.leader(v, (x + dx, dy), 34, 4, [f"4 x M36-6H, {gb.CAP_EMBED:.0f} of full thread,", f"drill {gb.CAP_HOLE:.0f} deep"], n)
    S.leader(v, (x, 232), 48, -16, ["2 x Ø20 H7, 25 deep, for dowels", "464 apart"], n)
    S.leader(v, (x, 0), 48, 8, ["Ø30 oil way to the bearing groove"], n)
    c = solid("gearbox", "Bearing cap")
    k = Proj([c], "aft", 1 / 5, at=(500, 470), smooth=False)
    S.view(k)
    S.heading(440, 348, "Bearing cap, four alike", k)
    S.centerline(k, (0, -10), (0, 250), 5); S.centerline(k, (-265, 0), (265, 0), 4)
    o = gb.CAP_OUT
    base = k.xy(0, 0)[1]
    S.dim(k, (-262, 0), (262, 0), 0, size=n, level=base + 20); S.dim(k, (-gb.CAP_STUD_Y, 0), (gb.CAP_STUD_Y, 0), 0, f"{2*gb.CAP_STUD_Y:g}, 4 x Ø39 through", size=n, level=base + 11)
    S.dim(k, (262, 0), (122, 245), 0, "245", size=n, axis="v", level=k.xy(262, 0)[0] + 17); S.dim(k, (262, 0), (262, 150), 0, "150", size=n, axis="v", level=k.xy(262, 0)[0] + 8)
    for y in (-gb.CAP_STUD_Y, gb.CAP_STUD_Y):
        S.centerline(k, (y, 0), (y, 150), 4)
    S.leader(k, (gb.R_HSG * math.cos(math.radians(120)), gb.R_HSG * math.sin(math.radians(120))), -12, 46, [f"Ø{2*gb.R_HSG:g}, bored in the casing"], n)


def up_z(nm):
    i = item("gearbox", nm)
    from .common import _brep
    return _brep("gearbox", i["pn"]).moved(loc(i["matrices"][0])).bounding_box().max.Z


def tables(S, n, b, top):
    x0, _ = S.block_box()
    W = S.w - 10 - x0
    s = solid("gearbox", "Gearbox casing, lower half")
    H = lim(2 * gb.R_HSG, "H7")
    rows = [["Bearing housings", "Limit"], ["Bores, all four in one setting", f"Ø{2*gb.R_HSG:g} {H}"], ["Centre distance", f"{L.Y_GEN:g} \u00b1 0.025"], ["Bores of one shaft on a common axis", "Ø0.015"], ["Shaft axes parallel over the 960 span", "0.020, both ways"],
            ["Bores round and straight", "0.012"], ["Housing faces square to the bores", "0.030"], ["Split line flat, no light with a 0.05 feeler", "0.050"], ["Feet in one plane, parallel to the split line", "0.10"]]
    y = S.table(x0, 24, rows, [140, W - 140], size=n * 0.98, head=True)
    rows = [["Nozzle", "Size", "X", "Y", "Z", "Faces"]]
    fc = {(0, -1, 0): "left", (0, 1, 0): "right", (0, 0, 1): "up", (0, 0, -1): "down"}
    for k, (p, d, nps, cls) in L.NOZZLE.items():
        if k.startswith("GB-"):
            rows.append([k[3:].split(" ", 1)[0] + "  " + k[3:].split(" ", 1)[1].capitalize(), f"NPS {nps:g} Cl. {cls}", *[f"{v:g}" for v in p], fc[d]])
    y = S.table(x0, y + 7, rows, [84, 44, 22, 22, 24, W - 196], size=n * 0.98, head=True, align="llrrrl")
    it = lambda *nm: sum(i["qty"] for i in items("gearbox")["items"] if i["name"].startswith(nm))
    kn = lambda d, g, k: f"{gb.preload(d, g, k) / 1000:.0f} kN"
    from .couplings import nut_torque
    nm = lambda d, g, k: f"{round(nut_torque(d, gb.preload(d, g, k)), -1):,.0f} Nm"
    rows = [["Bolting", "Off", "Preload", "Torque, oiled"], ["Bearing cap studs M36, 10.9", str(it("Stud M36")), kn(36, "10.9", 0.70), nm(36, "10.9", 0.70)], ["Split line, sides, M30, 8.8", str(it("Hex bolt M30")), kn(30, "8.8", 0.70), nm(30, "8.8", 0.70)],
            ["Split line, ends, cap screws M20, 8.8", str(it("Socket head cap screw M20")), kn(20, "8.8", 0.70), nm(20, "8.8", 0.70)], ["Hold-down studs M42, 8.8", str(it("Stud M42")), kn(42, "8.8", 0.60), nm(42, "8.8", 0.60)]]
    y = S.table(x0, y + 7, rows, [110, 16, 38, W - 164], size=n * 0.98, head=True, align="lcll")
    rows = [["Weights", ""], ["Lower half", f"{item('gearbox', 'Gearbox casing, lower half')['mass']:,.0f} kg"], ["Upper half", f"{item('gearbox', 'Gearbox casing, upper half')['mass']:,.0f} kg"], ["Four bearing caps, each", f"{item('gearbox', 'Bearing cap')['mass']:.0f} kg"]]
    y = S.table(x0, y + 7, rows, [110, W - 110], size=n * 0.98, head=True)
    S.notes = ["Weld to AWS D1.1, full penetration at the bearing blocks, tested by ultrasound. Prove the lower half oil tight with penetrant before painting.",
               "Fit and tighten the caps before boring, dowel and number each cap to its place. Bore all four seats and face the housings in one setting.",
               f"Feet: six pads 180 x 150 with holes Ø{gb.FOOT_HOLE:g} for M42 studs. Machine them in the same setting as the split line.",
               "The cover carries no bearing load. Seal the split line with compound, metal to metal; two taper pins 1:50 locate it.",
               f"Check tooth contact with marking blue before the cover goes on. Clearance, backlash and gear data: GB-201 and GB-202."]


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("casing", sys.argv[1:])

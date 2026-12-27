"""GB-204: pinion tilting pad bearing assembly. Cross section, section along the shaft, one pad, parts list, clearances."""
from __future__ import annotations

from .common import *
from ..parts import gearbox as gb


def members(x0):
    """Pieces of the bearing at X = x0, moved so that the shaft axis is X and the middle of the bearing is the origin: [(name, solid)]."""
    names = ("Pinion bearing pad", "Pad babbitt", "Pad pivot", "Pivot shim", "Pinion bearing carrier", "Pinion bearing end plate", "Pad spray bar", "Dowel pin 12 x 40", "Bearing locating pin", "Socket head cap screw M16 x 60", "Socket head cap screw M8 x 20")
    home = Location((-x0, -L.Y_ENG, -L.Z_CL))
    out = []
    from .common import _brep
    for it in items("gearbox")["items"]:
        if it["name"].startswith(names):
            for m in it["matrices"]:
                p = np.array(m)[:3, 3]
                if abs(p[0] - x0) < 160 and abs(p[1] - L.Y_ENG) < 260:
                    out.append((it["name"], _brep("gearbox", it["pn"]).moved(home * loc(m))))
    return out


WHOLE = ("Socket head", "Dowel", "Bearing locating pin")


def draw():
    x0 = L.PINION_BRG_X[1]
    P = members(x0)
    B = basis()["lateral"]["pinion"]["bearing"]
    mass = sum(it["mass"] * sum(1 for m in it["matrices"] if abs(m[0][3] - x0) < 160 and abs(m[1][3] - L.Y_ENG) < 260) for it in items("gearbox")["items"]
               if it["name"].startswith(("Pinion bearing pad", "Pad babbitt", "Pad pivot", "Pivot shim", "Pinion bearing carrier", "Pinion bearing end plate", "Pad spray bar", "Dowel pin 12 x 40", "Bearing locating pin", "Socket head cap screw M16 x 60", "Socket head cap screw M8 x 20")))
    S = Sheet("GB-204", "Pinion tilting pad bearing", size="A1", material="See parts list", mass=mass, treatment="Pads lined with tin babbitt ASTM B23 Grade 2, bond tested by ultrasound", tolerance="ISO 2768-mK", finish="Ra 1.6 unless noted")
    S.ts = ts = 4.1
    n = ts * 0.9
    hatch = lambda nm: dict(gap=1.3, hatch=-45) if "babbitt" in nm or "socket" in nm or "pivot" in nm.lower() else dict(gap=2.4, hatch=-45) if "carrier" in nm else dict(gap=2.0, hatch=45)
    num = {k: i + 1 for i, k in enumerate(("Pinion bearing pad", "Pad babbitt lining", "Pad pivot socket", "Pad pivot,", "Pivot shim", "Pinion bearing carrier", "Pinion bearing end plate", "Pad spray bar", "Socket head cap screw M16", "Socket head cap screw M8", "Dowel pin", "Bearing locating pin"))}
    shaft = tube(2 * gb.R_J, 60, 500).moved(frame_x(-250))
    # ================================================================ cross section through the pivots
    v = Proj([dict(shape=s, cut=not nm.startswith(WHOLE), **hatch(nm)) for nm, s in P if "end plate" not in nm and "M8" not in nm] + [dict(shape=shaft, hatch=30, gap=5.0)], "aft", 1 / 2, at=(150, 158), cut=0.0, smooth=False)
    S.view(v)
    S.heading(24, 27, "Section across the shaft at the pivots, looking forward", v, "End plates left out")
    S.centerline(v, (-205, 0), (205, 0), 4); S.centerline(v, (0, -205), (0, 205), 4)
    pol = lambda r, a: (r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))
    pv = [p % 360 for p in gb.PIVOTS]
    for a in pv:
        S.centerline(v, (0, 0), pol(200, a), 1)
    spots = [("Pinion bearing pad", pol(128, pv[0] + 12), -46, 12), ("Pad babbitt lining", pol(gb.R_J + 1.6, pv[0] - 14), -78, 40), ("Pad pivot socket", pol(136, pv[1] + 3), -52, -6), ("Pad pivot,", pol(146, pv[1] - 2), -44, -24),
             ("Pivot shim", pol(gb.R_BORE + 13, pv[2] + 3), 10, -34), ("Pinion bearing carrier", pol(176, 30), 26, 24), ("Pad spray bar", pol(128, gb.GAPS[3] % 360), 78, -30)]
    for k, p, dx, dy in spots:
        S.balloon(v, p, num[k], dx, dy)
    # rotation and load
    q = v.xy(0, 0)
    S.path(f"M{q[0]-22:.2f} {q[1]-10:.2f}A24 24 0 0 1 {q[0]+22:.2f} {q[1]-10:.2f}", 0.4); S.arrow(q[0] + 22, q[1] - 10, -115, 4)
    S.text(q[0], q[1] - 27, "Rotation", n, "middle", halo=True)
    a = gb.A_PIN
    (xa, ya), (xb, yb) = v.xy(0, 0), v.xy(*pol(95, a))
    S.line(xa, ya, xb, yb, 0.6); S.arrow(xb, yb, math.degrees(math.atan2(ya - yb, xa - xb)), 4)
    ld = B["unit_load"] * 220 * 220 / 1000
    S.text(xb - 3, yb + 11, f"{ld:.0f} kN", n, "end", halo=True); S.text(xb - 3, yb + 11 + n * 1.35, "at 25 MW", n, "end", halo=True)
    S.leader(v, pol(gb.R_HSG, 62), 20, 24, [f"Ø{2*gb.R_HSG:g} {lim(2*gb.R_HSG, 'h6')} in the", "casing bore H7"], n)
    S.section_marks(v, (0, 222), (0, -222), "A", (1, 0))
    ang = lambda i: f"{pv[i]:.0f}°"
    S.text(24, 280, "Pivots at " + ", ".join(f"{p:.0f}°" for p in sorted(pv)) + ", measured from the wheel side (right) turning up. Joint at " + f"{gb.SPLIT_P % 180:.0f}°.", n)
    # ================================================================ section along the shaft
    parts = []
    for nm, s in P:
        b = s.bounding_box()
        if b.max.Y < -1 and "carrier" not in nm:
            continue
        parts.append(dict(shape=s, cut=not nm.startswith(WHOLE), **hatch(nm)))
    j = tube(2 * gb.R_J, 60, 250).moved(frame_x(-125))
    w = Proj(parts + [dict(shape=j, hatch=30, gap=5.0)], "side", 1 / 2, at=(430, 158), cut=0.0, smooth=False)
    S.view(w)
    S.heading(330, 27, "Section A-A along the shaft", w)
    S.centerline(w, (-130, 0), (130, 0), 5)
    e = gb.CAR + gb.PLATE + 0.05
    S.dim(w, (-e, 205), (e, 205), 0, f"{2*e:.1f}", size=n, level=w.xy(0, 205)[1] - 16); S.dim(w, (-gb.CAR, 190), (gb.CAR, 190), 0, f"{2*gb.CAR:g} \u00b1 0.1", size=n, level=w.xy(0, 205)[1] - 7)
    S.dim(w, (-110, -205), (110, -205), 0, "220 pad length", size=n, level=w.xy(0, -205)[1] + 9)
    S.dim(w, (e, -205), (e, 205), 9, "Ø410", size=n, axis="v")
    S.balloon(w, (-gb.CAR - 7, 180), num["Pinion bearing end plate"], -16, 26)
    pad(S, n)
    data(S, n, num, B)
    return S


def frame_x(x):
    from ..kit import frame
    return frame((x, 0, 0), (1, 0, 0))


def pad(S, n):
    """One pad across the shaft, with its pivot upright."""
    lin, back, socket = gb.pad_parts(gb.R_J, gb.CB_P, gb.CP_P, gb.R_BACK, gb.LEAD, gb.TRAIL, gb.R_TOUCH, gb.R_CUP).solids()
    up = Location((0, 0, 0), (90, 0, 0))                                          # pivot from +Y to +Z
    v = Proj([dict(shape=lin.moved(up), hatch=-45, gap=1.2), dict(shape=back.moved(up), hatch=45, gap=2.4), dict(shape=socket.moved(up), hatch=-45, gap=1.4)], "aft", 1, at=(110, 532), cut=0.0, smooth=False)
    S.view(v)
    S.heading(24, 306, "One pad, across the shaft at the pivot", v)
    pol = lambda r, a: (r * math.sin(math.radians(a)), r * math.cos(math.radians(a)))
    rp = gb.R_J + gb.CP_P
    S.centerline(v, (0, 60), (0, 158), 3)
    for a in (-gb.LEAD, -gb.TRAIL):
        S.line(*v.xy(*pol(rp - 4, a)), *v.xy(*pol(72, a)), 0.15)
    r = 80.0
    for a0, a1, t in ((-gb.LEAD, 0.0, f"{gb.LEAD:.1f}°"), (0.0, -gb.TRAIL, f"{-gb.TRAIL:.1f}°")):
        (xa, ya), (xb, yb) = v.xy(*pol(r, a0)), v.xy(*pol(r, a1))
        S.path(f"M{xa:.2f} {ya:.2f}A{r:.2f} {r:.2f} 0 0 1 {xb:.2f} {yb:.2f}", 0.18)
        xm, ym = v.xy(*pol(r - 4.5, (a0 + a1) / 2))
        S.text(xm, ym + 2, t, n, "middle", halo=True)
        S.log.append((v, "angle", (a0, 0), (a1, 0), abs(a1 - a0), t))
    S.leader(v, pol(rp, 12), 40, -28, [f"Pad bore R{rp:.2f} \u00b1 0.005,", "babbitt 2.5 thick, Ra 0.4"], n)
    S.leader(v, pol(gb.R_BACK, 17), 26, 6, [f"R{gb.R_BACK:g} back, free in the carrier"], n)
    S.leader(v, pol(gb.R_BACK - 8, 1.5), 60, 34, [f"Hard socket R{gb.R_CUP:g} for the ball end R{gb.R_BALL:g},", "60 HRC. The pad rocks both ways on it"], n)
    x, y = v.xy(*pol(rp + 14, -gb.LEAD))
    S.text(x - 4, y - 2, "Leading", n, "end"); S.text(x - 4, y - 2 + n * 1.35, "edge", n, "end")
    S.text(110, 556, f"Preload {1 - gb.CB_P / gb.CP_P:.2f}. Pivot at {gb.PAD_PIV * 100:.0f} % of the {gb.PAD_ARC:g}° arc from the leading edge.", n, "middle")
    # ------------------------------------------------ clearance diagram
    S.text(330, 306, "How the clearance is set", S.ts * 1.3, bold=True)
    j_hi, j_lo = fit(2 * gb.R_J, "h5")
    c = 2 * gb.CB_P
    rows = [["On diameter", "mm"], ["Journal Ø220 h5", f"{220 + j_lo/1000:.3f} to {220 + j_hi/1000:.3f}"], ["Circle through the pads at the pivots, set with a mandrel", f"{220 + c:.3f} to {220 + c + 0.020:.3f}"], ["Running clearance, least and greatest", f"{c + (0 - j_hi)/1000:.3f} to {c + 0.020 - j_lo/1000:.3f}"],
            ["Clearance the oil film was solved with", f"{c:.3f}"], ["Pad bored for", f"{2 * gb.CP_P:.3f} larger than the shaft"]]
    S.table(330, 318, rows, [104, 66], size=n * 0.98, head=True)
    for i, t in enumerate(("Bolt the empty bearing up in a ring gauge of the casing bore. Grind each", "shim (5) until a mandrel turns freely at the lower limit and no feeler", "of 0.02 enters at any pivot at the upper one. Mark shims and pads.")):
        S.text(330, 376 + i * n * 1.4, t, n)


def data(S, n, num, B):
    x0, _ = S.block_box()
    W = S.w - 10 - x0
    its = items("gearbox")["items"]
    at = lambda it: sum(1 for m in it["matrices"] if abs(m[0][3] - L.PINION_BRG_X[1]) < 160 and abs(m[1][3] - L.Y_ENG) < 260)
    rows = [["No.", "Part, for one bearing", "Off", "Material", "kg each"]]
    title = {"Pad pivot,": "Pad pivot, ball end", "Socket head cap screw M16": "Joint screw M16 x 60, 10.9", "Socket head cap screw M8": "End plate screw M8 x 20, 10.9", "Dowel pin": "Dowel 12 x 40", "Bearing locating pin": "Locating pin 20 x 55", "Pinion bearing carrier": "Carrier, two halves",
             "Pinion bearing end plate": "End plate, two halves at each end", "Pinion bearing pad": "Pad, steel back"}
    from .couplings import re as _re                                                # noqa: F401
    for k, i in num.items():
        a = [t for t in its if t["name"].startswith(k + (" x 60" if k.endswith("M16") else " x 20" if k.endswith("M8") else " 12 x 40" if k == "Dowel pin" else "")) and at(t)]
        m = MAT[a[0]["mat"]].spec.split(",")[0]
        rows.append([str(i), title.get(k, k), str(sum(at(t) for t in a)), "Tool steel, 60 HRC" if a[0]["mat"] == "M50" else m, f"{a[0]['mass']:.2f}"])
    y = S.table(x0, 24, rows, [12, 84, 14, W - 132, 22], size=n * 0.94, head=True, align="clclr")
    ck = lambda t: check("gearbox", t)
    rows = [["Duty at 25 MW", ""], ["Load on the bearing, up and away from the wheel", f"{B['unit_load'] * 48.4:.0f} kN, {B['unit_load']:.2f} MPa"], ["Journal speed", f"{B['speed']:.0f} m/s"], ["Least oil film", f"{B['hmin']:.0f} \u00b5m"], ["Greatest film pressure", f"{B['pmax']:.1f} MPa"],
            ["Hottest oil in the film, oil in at 50 °C", f"{B['tmax']:.0f} °C, 115 allowed"], ["Oil flow, ISO VG 32", f"{B['oil_lpm']:.0f} L/min"], ["Power lost", f"{B['loss']:.0f} kW"], ["Contact stress at the pivots", f"{ck('Pad pivot contact')['value']:.0f} MPa, {ck('Pad pivot contact')['limit']:,.0f} allowed"]]
    y = S.table(x0, y + 7, rows, [124, W - 124], size=n * 0.94, head=True)
    pb = solid("gearbox", "Pinion bearing pad")
    te = [k for k in holes(pb) if abs(k[0] - 6.5) < 0.1][0]                         # temperature holes and jets are measured, not typed
    wall = te[1] / 2 - te[0] / 2 - (gb.R_J + gb.CP_P + 2.5)
    bar = solid("gearbox", "Pad spray bar")
    jets = {round(f.axis_of_rotation.position.X, 1) for f in bar.faces() if f.geom_type == GeomType.CYLINDER and abs(2 * f.radius - 2.5) < 0.05}
    b0 = pb.bounding_box()
    slack = 2 * (gb.CAR + 0.05) - (b0.max.X - b0.min.X)
    S.notes = ["The split carrier is bolted up round the journal and lowered into the casing with the pinion. The joint sits clear of every pivot.",
               f"The pads must rock freely by hand on their pivots after assembly. End float of the pads {slack:.1f} in all.",
               f"Oil enters the groove round the carrier and leaves through the spray bars ({num['Pad spray bar']}) onto the shaft ahead of each pad, {len(jets)} holes Ø2.5 in each.",
               f"Two loaded pads carry temperature elements in holes Ø{te[0]:g}, {wall:.1f} behind the babbitt at 75 % of the arc.",
               "Test the babbitt bond by ultrasound to ISO 4386-1 and with penetrant at the edges to ISO 4386-3.",
               "Film thickness, stiffness and temperature are calculated. The bearing maker is to confirm them for the finished clearances."]


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("pad_bearing", sys.argv[1:])

"""BP-201: common baseplate. Plan, elevation, splice joint, anchor chair, machined pads, anchor pattern and lifting points."""
from __future__ import annotations

from .common import *
from .ga import choose, halves, pieces, sling, weight
from ..calc import skid as D

COVER = ("rating", "eck plate", "pan", "Pan", "Manway", "roof plate", "Weld seam", "ameplate", "Drip lip", "drip", "ledge", "Oil return box, spill", "Countersunk", "Flange widening", "support angle")


def bare(it):
    return not any(k in it["name"] for k in COVER)


def ordinate_y(S, v, vs, level, zero=0.0, start=None, size=None, labels=None):
    """Running dimensions up a view, lettered in a column at sheet x = level."""
    size = size or S.ts
    ys = [v.xy(0, q)[1] for q in vs]
    pos = spread(ys, size * 1.32)
    for q, y, p in zip(vs, ys, pos):
        x0 = v.xy((start or {}).get(q, 0.0), 0)[0]
        S.line(x0 + 1, y, level - 6, y, 0.15); S.line(level - 6, y, level - 1.5, p, 0.15); S.line(level - 1.5, p, level, p, 0.15)
        t = f"{abs(q - zero):g}" if abs(q - zero) > 1e-6 else "0"
        S.log.append((v, "ordinate", (0, zero), (0, q), abs(q - zero), t))
        S.text(level + 1, p + size * 0.35, (labels or {}).get(q, t), size)


def draw():
    S = Sheet("BP-201", "Baseplate, two halves with built-in oil tank", size="A1", material=MAT["A572-50"].spec, mass=items("baseplate")["mass"],
              treatment="Stress relieved before machining. Blasted and painted, machined faces left bare", tolerance="ISO 13920-BF, pads as noted", finish="Pads Ra 3.2")
    S.ts = ts = 4.1
    n = ts * 0.9
    sc, X0 = 1 / 25, 294.0
    x0, x1 = L.BASE_X
    on = lambda s, it, a, b: s == "baseplate" and bare(it)
    # ================================================================ elevation
    ev = MeshView(choose(lambda s, it, a, b: s == "baseplate" and "ameplate" not in it["name"], 60), "side", sc, at=(X0, 92), px=9, jump=120)
    S.view(ev, w=0.2)
    S.heading(24, 27, "Elevation from the left", ev)
    up = ev.xy(0, L.GB_FEET_Z)[1]
    S.dim(ev, (x0, L.BASE_TOP), (L.BASE_SPLIT_X, L.BASE_TOP), 0, f"{L.BASE_SPLIT_X - x0:g}, driven half", size=n, level=up - 7, shift=-40)
    S.dim(ev, (L.BASE_SPLIT_X, L.BASE_TOP), (x1, L.BASE_TOP), 0, f"{x1 - L.BASE_SPLIT_X:g}, turbine half", size=n, level=up - 7)
    lv = ev.xy(0, 0)[1]
    for xs in (D.LIFT_A, D.LIFT_B):
        S.dim(ev, (xs[0], L.BASE_BOT), (xs[1], L.BASE_BOT), 0, f"{xs[1] - xs[0]:g} between trunnions", size=n, level=lv + 7)
        for x in xs:
            S.cross(ev, (x, 400), 150)
    S.dim(ev, (x1, L.BASE_BOT), (x1, L.BASE_TOP), 9, size=n, axis="v")
    # ================================================================ plan
    pl = MeshView(choose(on, 60), "top", sc, at=(X0, 226), px=9, jump=120)
    S.view(pl, w=0.2)
    S.heading(24, 118, "Plan, covers and gratings removed", pl, "Distances from the middle of the gear mesh, X 0, and from the engine axis, Y 0")
    ya, yb = D.ANCHOR_Y[1], D.ANCHOR_Y[4]
    for x in D.ANCHOR_A + D.ANCHOR_B:
        for y in (ya, yb):
            S.cross(pl, (x, y), size=2.4)
    S.centerline(pl, (x0, 0), (x1, 0), 4); S.centerline(pl, (x0, L.Y_GEN), (L.BASE_SPLIT_X, L.Y_GEN), 4)
    xs = [x0, *D.ANCHOR_A, L.BASE_SPLIT_X, *D.ANCHOR_B, x1, 0.0]
    b0 = L.BASE_Y[0] - 100
    S.ordinate(pl, xs, pl.xy(0, -1550)[1] + 19, zero=0.0, start=b0, size=n * 0.94, sign=True, fmt="{:.0f}")
    ordinate_y(S, pl, [L.BASE_Y[0], ya, D.GIRDER[1][0], D.GIRDER[2][0], 0.0, L.Y_GEN, D.GIRDER[3][0], D.GIRDER[4][0], yb, L.BASE_Y[1]], 589, start={q: x1 + 60 for q in (0,)} | {q: x1 for q in (L.BASE_Y[0], ya, D.GIRDER[1][0], D.GIRDER[2][0], L.Y_GEN, D.GIRDER[3][0], D.GIRDER[4][0], yb, L.BASE_Y[1])}, size=n * 0.94)
    rows, spots = pads_table(S, pl)
    # ================================================================ splice
    sp = item("baseplate", "Splice plate, driven skid")
    s = solid("baseplate", "Splice plate, driven skid")
    v = Proj([s], "aft", 1 / 10, at=(24 + 136, 430), smooth=False)
    S.view(v)
    S.heading(24, 330, "Splice plate, seen from the turbine half", v, "Both plates alike, 40 thick")
    q = {}
    for (d, bc, a_, b_), c in holes(s).items():
        q.setdefault(d, 0); q[d] += c
    pts = splice_holes(s)
    for d, y, z in pts:
        S.cross(v, (y, z), d / 2)
    ys = sorted({round(y, 1) for d, y, z in pts})
    zs = sorted({round(z, 1) for d, y, z in pts})
    S.ordinate(v, [L.BASE_Y[0], *ys, L.BASE_Y[1]], v.xy(0, 50)[1] + 19, zero=L.BASE_Y[0], start=L.BASE_BOT, size=n * 0.94, fmt="{:.0f}")
    ordinate_y(S, v, [L.BASE_BOT, *zs, L.BASE_TOP], v.xy(L.BASE_Y[1], 0)[0] + 11, zero=L.BASE_BOT, start={z: L.BASE_Y[1] for z in [L.BASE_BOT, *zs, L.BASE_TOP]}, size=n * 0.94)
    big = [p for p in pts if p[0] > 45][0]
    mid = [p for p in pts if abs(p[0] - 36) < 0.6][2]
    cl = [p for p in pts if abs(p[0] - 39) < 0.6 and p[2] > 600][5]
    top = v.xy(0, L.BASE_TOP)[1]
    count = lambda d: sum(1 for p in pts if abs(p[0] - d) < 0.6)
    S.leader(v, big[1:], 9, 46.5, [f"{count(big[0])} x Ø{big[0]:g} H7", "dowels, m6"], n)
    S.leader(v, mid[1:], 9, 46.5, [f"{count(36)} x Ø36 H7 for", "fitted bolts M36"], n)
    S.leader(v, cl[1:], 9, 20, [f"{count(39)} x Ø{cl[0]:g} for bolts M36"], n)
    # ================================================================ anchor chair
    chair(S, n)
    pad_details(S, n)
    data(S, n, rows)
    return S


def splice_holes(s):
    out = {}
    for f in s.faces():
        if f.geom_type == GeomType.CYLINDER and abs(f.axis_of_rotation.direction.X) > 0.999:
            p = f.axis_of_rotation.position
            out[(round(2 * f.radius, 1), round(p.Y, 2), round(p.Z, 2))] = 1
    return sorted(out)


def pads_table(S, pl):
    """Machined pads, measured on the solids."""
    rows = [["No.", "Machined pads", "Each", "Off", "Top at Z", "Tapped holes"]]
    spots = []
    for k, (nm, title) in enumerate((("Generator sole plate, middle foot", "Generator, middle feet"), ("Generator sole plate, end foot and leg", "Generator, end feet and end legs"), ("Gearbox machined pad", "Gearbox feet"),
                                     ("Engine tower pad", "Engine mount towers")), 1):
        its = [i for i in items("baseplate")["items"] if i["name"] == nm]
        q = sum(i["qty"] for i in its)
        s = solid("baseplate", nm)
        b = s.moved(loc(its[0]["matrices"][0])).bounding_box()
        hs = {}
        for f in s.faces():
            if f.geom_type == GeomType.CYLINDER:
                hs.setdefault(round(2 * f.radius), set()).add((round(f.axis_of_rotation.position.X, 1), round(f.axis_of_rotation.position.Y, 1)))
        th = ", ".join(f"{len(c)} x M{d}" for d, c in sorted(hs.items()) if d > 24)
        sz = sorted((round(b.max.X - b.min.X), round(b.max.Y - b.min.Y)), reverse=True)
        rows.append([str(k), title, f"{sz[0]} x {sz[1]}", str(q), f"{b.max.Z:.0f}", th])
        spots.append((k, ((b.min.X + b.max.X) / 2, (b.min.Y + b.max.Y) / 2)))
    for k, p in spots:
        S.balloon(pl, p, k, {1: -20, 2: 20, 3: 16, 4: 22}[k], {1: 24, 2: 24, 3: 24, 4: 24}[k])
    return rows, spots


def pad_details(S, n):
    """The four pads from above, with their tapped holes."""
    S.text(24, 466, "Machined pads from above", S.ts * 1.3, bold=True)
    S.text(24, 466 + S.ts * 1.5, "Scale 1:10. Hole positions from the pad edges; holes centred across the pad unless dimensioned", S.ts)
    x = 40.0
    for k, nm in enumerate(("Generator sole plate, middle foot", "Generator sole plate, end foot and leg", "Gearbox machined pad", "Engine tower pad"), 1):
        s = solid("baseplate", nm)
        b = s.bounding_box()
        v = View([s], "top", 1 / 10, at=(x - b.min.X / 10, 524 + (b.min.Y + b.max.Y) / 20))
        S.view(v)
        hs = sorted({(round(f.axis_of_rotation.position.X, 1), round(f.axis_of_rotation.position.Y, 1), round(2 * f.radius, 1)) for f in s.faces() if f.geom_type == GeomType.CYLINDER})
        for a, c, d in hs:
            S.cross(v, (a, c), d / 2)
        h = (b.max.Y - b.min.Y) / 20
        top, low = 524 - h - 7, 524 + h + 11
        S.dim(v, (b.min.X, b.max.Y), (b.max.X, b.max.Y), 0, size=n, level=top)
        S.dim(v, (b.min.X, b.min.Y), (b.min.X, b.max.Y), -7, size=n, axis="v")
        S.ordinate(v, sorted({a for a, c, d in hs}), low, zero=b.min.X, start=b.min.Y, size=n, fmt="{:.0f}")
        vs = sorted({c for a, c, d in hs})
        if len(vs) > 1:
            ordinate_y(S, v, [b.min.Y, *vs], v.xy(b.max.X, 0)[0] + 10, zero=b.min.Y, start={q: b.max.X for q in [b.min.Y, *vs]}, size=n)
        S.text(x + (b.max.X - b.min.X) / 20, low + 12, f"Pad {k}", n, "middle", bold=True)
        x += (b.max.X - b.min.X) / 10 + 34


def chair(S, n):
    """Anchor chair of girder 1 cut through the bolt."""
    x, y0 = -2500.0, D.ANCHOR_Y[1]
    w = (x - 260, x + 260)
    win = box(x - 230, x + 0.0, -1420, -800, -400, 760)
    parts = []
    for sub in ("baseplate", "structure"):
        for s, it, k, a, b in pieces():
            if s != sub or b[0] < x - 220 or a[0] > x + 1 or b[1] < -1420 or a[1] > -900 or a[2] > 760 or b[2] < -60:
                continue
            if it["mat"] == "CONCRETE" or it["name"].startswith(("Reinforcing", "Isolation", "Weld seam", "Drip lip", "Outrigger", "Girder stiffener above", "Cable", "Earth")):
                continue
            q = _p(s, it["pn"]).moved(loc(it["matrices"][k])).intersect(win)
            bolt = it["name"].startswith(("Anchor bolt M", "Hex nut", "Jacking"))
            for t in (q.solids() if q is not None else []):
                parts.append(dict(shape=t if not bolt else _p(s, it["pn"]).moved(loc(it["matrices"][k])).intersect(box(x - 300, x + 300, -1420, -800, -400, 760)).solids()[0], cut=not bolt,
                                  hatch=45 if "chair" in it["name"] or "sole" in it["name"] else -45, gap=1.6 if "grout" in it["name"].lower() or "shim" in it["name"] else 2.6))
    con = cut(box(x - 230, x, -1420, -800, -400, 0), rod(110, 500).moved(Location((x, y0, -450))))
    parts.append(dict(shape=con, hatch=20, gap=6.0))
    v = Proj(parts, "aft", 1 / 5, at=(720, 502), cut=0.0, center=(x, 0, 0), smooth=False)
    clip_view(v, (-1420, -330, -870, 760))
    S.view(v)
    S.heading(432, 330, "Anchor chair, cut through the bolt", v)
    break_line(S, *v.xy(-1420, -330), *v.xy(-870, -330))
    S.text(*v.xy(-1395, -250), "Concrete", n, halo=True)
    b = lambda nm: [(a, c) for s, i, k, a, c in pieces() if i["name"].startswith(nm) and a[0] <= x + 1 and x - 1 <= c[0] and a[1] <= y0 <= c[1]]
    th = lambda nm: sum(c[2] - a[2] for a, c in b(nm))
    tp = b("Anchor chair top plate")[0]
    lab = [(D.GIRDER[1][0], 690, f"Girder web {D.TW:g}"), (-1000, 735, f"Flange {D.TF:g}"), (y0 - 20, 440, "Anchor bolt M42"), (y0 + 34, 410, "Washer plate and nut"), (y0 + 110, tp[0][2] + 20, f"Chair top plate {th('Anchor chair top plate'):.0f}"),
           (-985, 47, f"Shims {th('Slide shim'):.0f}, slide faced"), (-985, 35, f"Sole plate {th('Foundation sole plate'):.0f}"), (-985, 12, f"Epoxy grout {th('Epoxy grout'):.0f}"), (y0 + 55, -120, "Sleeve in the block")]
    X = v.xy(-870, 0)[0] + 9
    ys = spread([v.xy(0, z)[1] for _, z, _ in lab], n * 1.7)
    for (yy, z, t), py in zip(lab, ys):
        px, pz = v.xy(yy, z)
        S.line(px, pz, X - 1.5, py, 0.15)
        S.el.append(f'<circle cx="{px:.2f}" cy="{pz:.2f}" r="0.7" fill="#111"/>')
        S.text(X, py + n * 0.35, t, n)
    S.dim(v, (y0, 760), (D.GIRDER[1][0], 760), 7, size=n)
    S.dim(v, (-1340, 0), (-1340, tp[1][2]), -9, f"{tp[1][2]:.0f}", size=n, axis="v")
    return v


def _p(sub, pn):
    from .common import _brep
    return _brep(sub, pn)


def data(S, n, rows):
    x0, y0 = S.block_box()
    W = S.w - 10 - x0
    y = S.table(x0, 24, rows, [12, 78, 38, 14, 24, W - 166], size=n * 0.94, head=True, align="cllccl")
    it = lambda nm: item("structure", nm)
    ab = [i for i in items("structure")["items"] if i["name"].startswith("Anchor bolt M42")]
    from ..kit import ISO
    f36 = 0.7 * 817.0
    from .couplings import nut_torque
    rows = [["Bolted joints", "Off", "Preload", "Tightening"], ["Splice bolts M36, class 10.9, 8 of them fitted", str(sum(i["qty"] for i in items("baseplate")["items"] if i["name"].startswith("Hex bolt M36"))), f"{f36:.0f} kN", f"{round(nut_torque(36, f36*1000), -1):,.0f} Nm, oiled"],
            [f"{ab[0]['name'].split(',')[0]}, class 8.8", str(sum(i["qty"] for i in ab)), f"{D.PRELOAD/1000:.0f} kN", "Hydraulic tensioner"]]
    y = S.table(x0, y + 7, rows, [92, 16, 36, W - 144], size=n * 0.94, head=True, align="lcll")
    rows = [["Lifting", "Weight", "Greatest sling load"]]
    h = json.loads((BUILD / "baseplate_halves.json").read_text(encoding="utf-8"))
    rows.append(["Driven half, bare", f"{h['A']['mass']/1000:.1f} t", "As fabricated, before the machines go on"])
    for tag, m, cg, xs in halves():
        rows.append([tag, f"{m/1000:.1f} t", f"{max(sling(m, cg, xs).values()):.0f} kN, factor 1.35"])
    y = S.table(x0, y + 7, rows, [104, 34, W - 138], size=n * 0.94, head=True)
    rows = [["Plate, Grade 50", "Webs", "Flanges", "Depth"], ["Main girders, four", f"{D.TW:g}", f"{D.TF:g} x {D.GIRDER[1][1] + D.GIRDER[1][2]:g} and {D.GIRDER[2][1] + D.GIRDER[2][2]:g}", f"{D.Z1 - D.Z0:g}"], ["Cross members", f"{D.TC:g}", f"{D.TF:g} x {D.W_CROSS:g}", f"{D.Z1 - D.Z0:g}"],
            [f"Box cross girders under the engine towers, X {' and '.join(f'{x:g}' for x in D.BOXES)}", f"2 x {D.TB:g}, {2 * D.BOX_WEB:g} apart", f"{D.TF:g} x {D.W_BOX:g}", f"{D.Z1 - D.Z0:g}"], ["End plates at the splice", f"{D.T_SPLICE:g}", "", f"{D.Z1 - D.Z0:g}"]]
    y = S.table(x0, y + 7, rows, [92, 40, 60, W - 192], size=n * 0.94, head=True)
    S.notes = ["Weld to AWS D1.1. Girder webs to flanges 10 mm continuous fillets; flange butts, cross member flanges and pad inserts full penetration, tested by ultrasound.",
               "Stress relieve each half, then machine all of its pads in one setting. Hole patterns are to ±0.5, position Ø1.",
               "Each pad flat within 0.05. Gearbox pads in one plane within 0.05, generator pads within 0.10, engine tower pads within 0.10. Ra 3.2.",
               "Drill and ream the splice plates together. On site fit the dowels first, then the fitted bolts, then the rest.",
               f"The skid is fixed lengthwise at X {D.X_FIX:g} by dowels and slides on graphite faced shims everywhere else; anchor holes are slots 48 x 72.",
               "Test the oil tank by filling it to 600 above its roof in the breather pipe; no leak is allowed at any weld."]


if __name__ == "__main__":
    import sys
    from .build_all import single
    single("baseplate", sys.argv[1:])
